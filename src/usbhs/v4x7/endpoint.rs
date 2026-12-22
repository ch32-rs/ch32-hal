use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_usb_driver::{EndpointError, EndpointInfo, EndpointType};

use super::{
    is_endpoint_enabled, is_endpoint_stalled, set_endpoint_stalled, slot, Inner, Instance, Registers, ACK, NAK,
    PRESERVE_FLAGS,
};

/// What a packet transfer belongs to, which decides what ends it early.
#[derive(Clone, Copy)]
pub(super) enum TransferScope {
    /// A data endpoint, ended when the endpoint is disabled or reconfigured.
    Data,
    /// The control transfer started at `generation` of endpoint 0, also ended by a suspend.
    Control { generation: u32 },
}

impl TransferScope {
    /// A suspend ends a control transfer, but a stage that completed before it still counts: the
    /// status stage of a SET_ADDRESS sets the address.
    fn aborted(self, inner: &Inner) -> bool {
        matches!(self, Self::Control { .. }) && inner.control_suspended
    }

    /// The pinned endpoint generation, or `None` to pin it on the first poll.
    fn generation(self) -> Option<u32> {
        match self {
            Self::Data => None,
            Self::Control { generation } => Some(generation),
        }
    }
}

pub struct Endpoint<'d, T: Instance, const IN: bool> {
    info: EndpointInfo,
    _lifetime: PhantomData<&'d mut T>,
}

impl<'d, T: Instance, const IN: bool> Endpoint<'d, T, IN> {
    pub(super) fn new(info: EndpointInfo) -> Self {
        Self {
            info,
            _lifetime: PhantomData,
        }
    }
}

impl<T: Instance, const IN: bool> embassy_usb_driver::Endpoint for Endpoint<'_, T, IN> {
    fn info(&self) -> EndpointInfo {
        // Report the max packet size in use now: the endpoints follow the negotiated speed.
        let mut info = self.info;
        T::state().inner.lock(|inner| {
            let inner = inner.borrow();
            info.max_packet_size = inner.packet_size(&info);
        });
        info
    }

    async fn wait_enabled(&mut self) {
        let index = slot(self.info.addr.index(), IN);
        poll_fn(|context| {
            T::state().endpoint_wakers[index].register(context.waker());
            T::state().inner.lock(|inner| {
                let inner = inner.borrow();
                if inner.powered && inner.endpoints[index].enabled {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
        })
        .await
    }

    async fn set_stalled(&mut self, stalled: bool) {
        set_endpoint_stalled::<T>(self.info.addr, stalled);
    }

    fn is_stalled(&self) -> bool {
        is_endpoint_stalled::<T>(self.info.addr)
    }

    fn is_enabled(&self) -> bool {
        is_endpoint_enabled::<T>(self.info.addr)
    }
}

impl<T: Instance> embassy_usb_driver::EndpointOut for Endpoint<'_, T, false> {
    async fn read_transfer(&mut self, buffer: &mut [u8]) -> Result<usize, EndpointError> {
        let index = self.info.addr.index();
        if self.info.ep_type == EndpointType::Isochronous {
            // One packet per service interval, never merged with the next one.
            return read_packet::<T>(index, buffer, TransferScope::Data).await;
        }

        if buffer.is_empty() {
            return read_packet::<T>(index, &mut [], TransferScope::Data).await;
        }

        let max_packet_size = super::packet_size_of::<T>(self.info.addr);
        let mut total = 0;
        for chunk in buffer.chunks_mut(max_packet_size) {
            let n = read_packet::<T>(index, chunk, TransferScope::Data).await?;
            total += n;
            if n < max_packet_size {
                break;
            }
        }
        Ok(total)
    }
}

impl<T: Instance> embassy_usb_driver::EndpointIn for Endpoint<'_, T, true> {
    async fn write_transfer(&mut self, buffer: &[u8], needs_zlp: bool) -> Result<(), EndpointError> {
        let index = self.info.addr.index();
        let max_packet_size = super::packet_size_of::<T>(self.info.addr);

        if self.info.ep_type == EndpointType::Isochronous {
            // One packet per service interval, which `buffer` must fit in. `needs_zlp` doesn't apply.
            if buffer.len() > max_packet_size {
                return Err(EndpointError::BufferOverflow);
            }
            return write_packet::<T>(index, buffer, TransferScope::Data).await;
        }

        for packet in crate::usb::in_packets(buffer, max_packet_size, needs_zlp) {
            write_packet::<T>(index, packet, TransferScope::Data).await?;
        }

        Ok(())
    }
}

pub(super) async fn read_packet<T: Instance>(
    index: usize,
    buffer: &mut [u8],
    scope: TransferScope,
) -> Result<usize, EndpointError> {
    let mut generation = scope.generation();
    poll_fn(|context| {
        T::state().endpoint_wakers[slot(index, false)].register(context.waker());
        T::state().inner.lock(|inner| {
            let mut inner = inner.borrow_mut();
            if !inner.powered {
                return Poll::Ready(Err(EndpointError::Disabled));
            }
            let aborted = scope.aborted(&inner);
            let endpoint = &mut inner.endpoints[slot(index, false)];
            let expected = *generation.get_or_insert(endpoint.generation);
            if !endpoint.enabled || endpoint.stalled || expected != endpoint.generation {
                return Poll::Ready(Err(EndpointError::Disabled));
            }
            let regs = Registers(T::REGS);
            if index == 0 && regs.control(0, false).read() & 0x88 == 0x88 {
                return Poll::Ready(Err(EndpointError::Disabled));
            }
            if endpoint.overflow {
                endpoint.overflow = false;
                return Poll::Ready(Err(EndpointError::BufferOverflow));
            }
            let config = endpoint.config.unwrap();
            let bulk = index > 0 && config.info.ep_type == embassy_usb_driver::EndpointType::Bulk;
            if !endpoint.rx_ready {
                if aborted {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                // Preserve hardware TOG and the write-zero-to-clear status flags.
                // Only RES changes when the consumer re-arms the OUT endpoint.
                regs.control(index, false)
                    .modify(|value| *value = (*value & !0x03) | ACK | PRESERVE_FLAGS);
                return Poll::Pending;
            }
            let length = usize::from(endpoint.rx_length);
            endpoint.rx_ready = false;
            let result = if length > buffer.len() || length > usize::from(config.buffer.size) {
                Err(EndpointError::BufferOverflow)
            } else {
                unsafe { config.buffer.read(&mut buffer[..length]) };
                Ok(length)
            };
            // Bulk OUT stays at NAK until the consumer asks for another packet.
            if !bulk {
                regs.control(index, false).modify(|value| {
                    *value = (*value & 0x0c) | if index == 0 { NAK } else { ACK } | PRESERVE_FLAGS;
                });
            }
            Poll::Ready(result)
        })
    })
    .await
}

pub(super) async fn write_packet<T: Instance>(
    index: usize,
    buffer: &[u8],
    scope: TransferScope,
) -> Result<(), EndpointError> {
    let mut generation = scope.generation();
    let mut submitted = false;
    poll_fn(|context| {
        T::state().endpoint_wakers[slot(index, true)].register(context.waker());
        T::state().inner.lock(|inner| {
            let mut inner = inner.borrow_mut();
            if !inner.powered {
                return Poll::Ready(Err(EndpointError::Disabled));
            }
            let aborted = scope.aborted(&inner);
            let full_speed = inner.full_speed;
            let endpoint = &mut inner.endpoints[slot(index, true)];
            let expected = *generation.get_or_insert(endpoint.generation);
            if !endpoint.enabled || endpoint.stalled || expected != endpoint.generation {
                return Poll::Ready(Err(EndpointError::Disabled));
            }
            let regs = Registers(T::REGS);
            if index == 0 && regs.control(0, false).read() & 0x88 == 0x88 {
                return Poll::Ready(Err(EndpointError::Disabled));
            }
            if !submitted {
                if aborted {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                if endpoint.tx_busy {
                    return Poll::Pending;
                }
                let config = endpoint.config.unwrap();
                let packet_size = if full_speed {
                    config.info.full_speed_max_packet_size
                } else {
                    config.info.max_packet_size
                };
                if buffer.len() > usize::from(packet_size) {
                    return Poll::Ready(Err(EndpointError::BufferOverflow));
                }
                unsafe { config.buffer.write(buffer) };
                endpoint.tx_done = false;
                endpoint.tx_busy = true;
                regs.tx_length(index).write_value(buffer.len() as u16);
                regs.control(index, true)
                    .modify(|value| *value = (*value & 0x0c) | ACK | PRESERVE_FLAGS);
                submitted = true;
            }
            if endpoint.tx_done {
                endpoint.tx_done = false;
                Poll::Ready(Ok(()))
            } else if aborted {
                Poll::Ready(Err(EndpointError::Disabled))
            } else {
                Poll::Pending
            }
        })
    })
    .await
}
