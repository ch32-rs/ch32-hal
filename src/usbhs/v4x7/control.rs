use core::marker::PhantomData;
use core::task::{Context, Poll};

use embassy_usb_driver::{EndpointDisabledError, EndpointError};

use super::endpoint::{read_packet, write_packet, TransferScope};
use super::{Instance, Registers, ACK, PRESERVE_FLAGS, STALL};

/// The control pipe, which `Bus` drives with its `control_*` methods.
pub(super) struct ControlPipe<'d, T: Instance> {
    max_packet_size: u16,
    generation: u32,
    _lifetime: PhantomData<&'d mut T>,
}

impl<T: Instance> ControlPipe<'_, T> {
    pub(super) fn new(max_packet_size: u16) -> Self {
        Self {
            max_packet_size,
            generation: 0,
            _lifetime: PhantomData,
        }
    }

    fn scope(&self) -> TransferScope {
        TransferScope::Control {
            generation: self.generation,
        }
    }

    fn prepare(&self, incoming: bool, first: bool) -> Result<(), EndpointError> {
        T::state().inner.lock(|inner| {
            let inner = inner.borrow();
            let endpoint = &inner.endpoints[incoming as usize];
            if !inner.powered || inner.control_suspended || !endpoint.enabled || endpoint.generation != self.generation {
                return Err(EndpointError::Disabled);
            }
            let regs = Registers(T::REGS);
            if regs.control(0, false).read() & 0x88 == 0x88 {
                return Err(EndpointError::Disabled);
            }
            if first {
                regs.control(0, incoming)
                    .modify(|value| *value = (*value & 3) | 4 | PRESERVE_FLAGS);
            }
            if !incoming {
                regs.control(0, false)
                    .modify(|value| *value = (*value & 4) | ACK | PRESERVE_FLAGS);
            }
            Ok(())
        })
    }

    async fn status_in(&mut self) -> Result<(), EndpointError> {
        self.prepare(true, true)?;
        write_packet::<T>(0, &[], self.scope()).await
    }
}

impl<T: Instance> ControlPipe<'_, T> {
    pub(super) fn max_packet_size(&self) -> usize {
        usize::from(self.max_packet_size)
    }

    /// Takes a pending SETUP packet.
    pub(super) fn poll_setup(&mut self, context: &mut Context<'_>) -> Poll<[u8; 8]> {
        T::state().endpoint_wakers[0].register(context.waker());
        T::state().inner.lock(|inner| {
            let mut inner = inner.borrow_mut();
            if let Some(setup) = inner.setup.take() {
                self.generation = inner.endpoints[0].generation;
                inner.control_suspended = false;
                return Poll::Ready(setup);
            }
            if inner.powered {
                Registers(T::REGS)
                    .control(0, false)
                    .modify(|value| *value = (*value & 4) | ACK | PRESERVE_FLAGS);
            }
            Poll::Pending
        })
    }

    async fn data_out(&mut self, buffer: &mut [u8], first: bool) -> Result<usize, EndpointError> {
        self.prepare(false, first)?;
        read_packet::<T>(0, buffer, self.scope()).await
    }

    async fn data_in(&mut self, data: &[u8], first: bool, last: bool) -> Result<(), EndpointError> {
        if data.len() > usize::from(self.max_packet_size) {
            return Err(EndpointError::BufferOverflow);
        }
        self.prepare(true, first)?;
        if last {
            self.prepare(false, true)?;
        }
        write_packet::<T>(0, data, self.scope()).await?;
        if last {
            read_packet::<T>(0, &mut [], self.scope()).await?;
        }
        Ok(())
    }

    pub(super) async fn data_out_transfer(&mut self, buffer: &mut [u8]) -> Result<usize, EndpointError> {
        if buffer.len() == 0 {
            return self.data_out(&mut [], true).await;
        }

        let mut total = 0;
        for (i, chunk) in buffer.chunks_mut(self.max_packet_size()).enumerate() {
            let n = self.data_out(chunk, i == 0).await?;
            total += n;

            if n < chunk.len() {
                break;
            }
        }
        Ok(total)
    }

    pub(super) async fn data_in_transfer(&mut self, data: &[u8], needs_zlp: bool) -> Result<(), EndpointDisabledError> {
        let mut packets = crate::usb::in_packets(data, self.max_packet_size(), needs_zlp)
            .enumerate()
            .peekable();
        while let Some((i, chunk)) = packets.next() {
            // The only other error is a status stage with data, which aborts the request too.
            self.data_in(chunk, i == 0, packets.peek().is_none())
                .await
                .map_err(|_| EndpointDisabledError)?;
        }

        Ok(())
    }

    pub(super) async fn accept(&mut self) {
        let _ = self.status_in().await;
    }

    pub(super) async fn reject(&mut self) {
        T::state().inner.lock(|inner| {
            let mut inner = inner.borrow_mut();
            if inner.powered
                && inner.endpoints[0].generation == self.generation
                && Registers(T::REGS).control(0, false).read() & 0x88 != 0x88
            {
                for incoming in [false, true] {
                    inner.endpoints[incoming as usize].stalled = true;
                    Registers(T::REGS).control(0, incoming).write_value(STALL);
                }
            }
        });
    }

    pub(super) async fn accept_set_address(&mut self, address: u8) {
        if address > 127 || self.status_in().await.is_err() {
            return;
        }
        T::state().inner.lock(|inner| {
            let inner = inner.borrow();
            if inner.powered
                && inner.endpoints[0].generation == self.generation
                && Registers(T::REGS).control(0, false).read() & 0x88 != 0x88
            {
                T::REGS.usb_dev_ad().write(|reg| reg.set_mask_usb_addr(address));
            }
        });
    }
}
