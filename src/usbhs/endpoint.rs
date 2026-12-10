use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::Ordering;
use core::task::Poll;

use ch32_metapac::usbhs::vals::{EpRxResponse, EpTxResponse};
use embassy_usb_driver::{
    Direction, EndpointDisabledError, EndpointError, EndpointIn, EndpointInfo, EndpointOut, EndpointType,
};

use super::{is_endpoint_stalled, iso_in_enqueue, set_endpoint_stalled, state, EpState, Instance};
use crate::usb::{Dir, EndpointData, In, Out};

pub struct Endpoint<'d, T: Instance, D: Dir, const SIZE: usize> {
    _phantom: PhantomData<(&'d mut T, D)>,
    info: EndpointInfo,
    pub(crate) data: EndpointData<'d, SIZE>,
}

impl<'d, T: Instance, D: Dir, const SIZE: usize> Endpoint<'d, T, D, SIZE> {
    pub(crate) fn new(info: EndpointInfo, data: EndpointData<'d, SIZE>) -> Self {
        let index = info.addr.index();
        // UEPn_MAX_LEN is the most endpoint n receives: an IN endpoint's size must not replace the
        // OUT endpoint's of the same number
        if info.addr.direction() == Direction::Out {
            T::dregs().ep_max_len(index).write(|v| v.set_len(info.max_packet_size));
        }
        if info.ep_type != EndpointType::Control {
            match info.addr.direction() {
                Direction::Out => {
                    T::dregs().ep_rx_dma(index - 1).write_value(data.buffer.addr() as u32);
                }
                Direction::In => {
                    T::dregs().ep_tx_dma(index - 1).write_value(data.buffer.addr() as u32);
                }
            }
        }
        Self {
            _phantom: PhantomData,
            info,
            data,
        }
    }

    fn state(&self) -> &'static EpState {
        state(self.info.addr)
    }

    async fn wait_enabled_internal(&mut self) {
        poll_fn(|ctx| {
            self.state().waker.register(ctx.waker());
            if self.enabled() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
    }

    fn enabled(&self) -> bool {
        match self.info.addr.direction() {
            Direction::Out => T::dregs().ep_config().read().r_en(self.info.addr.index() - 1),
            Direction::In => T::dregs().ep_config().read().t_en(self.info.addr.index() - 1),
        }
    }
}

impl<'d, T: Instance, D: Dir, const SIZE: usize> embassy_usb_driver::Endpoint for Endpoint<'d, T, D, SIZE> {
    fn info(&self) -> EndpointInfo {
        self.info
    }

    async fn wait_enabled(&mut self) {
        self.wait_enabled_internal().await
    }

    async fn set_stalled(&mut self, stalled: bool) {
        set_endpoint_stalled::<T>(self.info.addr, stalled);
    }

    fn is_stalled(&self) -> bool {
        is_endpoint_stalled(self.info.addr)
    }

    fn is_enabled(&self) -> bool {
        self.enabled()
    }
}

impl<'d, T: Instance, const SIZE: usize> Endpoint<'d, T, Out, SIZE> {
    /// Receives one packet. A packet larger than `buf` is dropped with `BufferOverflow`.
    async fn read_packet(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        if !self.enabled() {
            return Err(EndpointError::Disabled);
        }

        let s = self.state();
        let index = self.info.addr.index();

        if s.iso.load(Ordering::Relaxed) {
            // drain the ring the interrupt fills
            return poll_fn(|ctx| {
                s.waker.register(ctx.waker());
                if !self.enabled() {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                // a packet that doesn't fit is dropped
                match super::iso_out_take(index, |p| {
                    let dst = buf.get_mut(..p.len()).ok_or(EndpointError::BufferOverflow)?;
                    dst.copy_from_slice(p);
                    Ok(p.len())
                }) {
                    Some(result) => Poll::Ready(result),
                    None => Poll::Pending,
                }
            })
            .await;
        }

        // arm: ACK until the interrupt has one packet, then NAK until the next read. halted: the
        // read waits for the clear
        critical_section::with(|_| {
            if !s.ready.load(Ordering::Acquire) {
                s.armed.store(true, Ordering::Relaxed);
                if !s.stalled.load(Ordering::Relaxed) {
                    T::dregs()
                        .ep_rx_ctrl(index)
                        .modify(|v| v.set_mask_uep_r_res(EpRxResponse::ACK));
                }
            }
        });

        poll_fn(|ctx| {
            s.waker.register(ctx.waker());
            if s.ready.load(Ordering::Acquire) {
                s.ready.store(false, Ordering::Relaxed);
                let len = s.len.load(Ordering::Relaxed) as usize;
                if len > buf.len() {
                    return Poll::Ready(Err(EndpointError::BufferOverflow));
                }
                self.data.buffer.read_volatile(&mut buf[..len]);
                Poll::Ready(Ok(len))
            } else if !self.enabled() {
                Poll::Ready(Err(EndpointError::Disabled))
            } else {
                Poll::Pending
            }
        })
        .await
    }
}

impl<'d, T: Instance, const SIZE: usize> EndpointOut for Endpoint<'d, T, Out, SIZE> {
    async fn read_transfer(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        if self.info.ep_type == EndpointType::Isochronous {
            // One packet per service interval, never merged with the next one.
            return self.read_packet(buf).await;
        }

        let max_packet_size = self.info.max_packet_size as usize;
        let mut total = 0;
        loop {
            let chunk_len = (buf.len() - total).min(max_packet_size);
            let n = self.read_packet(&mut buf[total..total + chunk_len]).await?;
            total += n;
            if n < max_packet_size || total == buf.len() {
                break;
            }
        }
        Ok(total)
    }
}

impl<'d, T: Instance, const SIZE: usize> Endpoint<'d, T, In, SIZE> {
    /// Sends one packet of at most `max_packet_size` bytes.
    async fn write_packet(&mut self, buf: &[u8]) -> Result<(), EndpointDisabledError> {
        if !self.enabled() {
            return Err(EndpointDisabledError);
        }

        let s = self.state();
        let index = self.info.addr.index();

        if s.iso.load(Ordering::Relaxed) {
            // queue it; wait while the ring is full
            return poll_fn(|ctx| {
                s.waker.register(ctx.waker());
                if !self.enabled() {
                    return Poll::Ready(Err(EndpointDisabledError));
                }
                if iso_in_enqueue(index, buf) {
                    Poll::Ready(Ok(()))
                } else {
                    Poll::Pending
                }
            })
            .await;
        }

        s.ready.store(false, Ordering::Relaxed);
        self.data.buffer.write_volatile(buf);
        let d = T::dregs();
        critical_section::with(|_| {
            s.armed.store(true, Ordering::Relaxed);
            d.ep_t_len(index).write(|v| v.set_len(buf.len() as u16));
            // halted: the packet goes out once the halt is cleared
            if !s.stalled.load(Ordering::Relaxed) {
                d.ep_tx_ctrl(index).modify(|v| v.set_mask_uep_t_res(EpTxResponse::ACK));
            }
        });

        poll_fn(|ctx| {
            s.waker.register(ctx.waker());
            if s.ready.load(Ordering::Acquire) {
                s.ready.store(false, Ordering::Relaxed);
                Poll::Ready(Ok(()))
            } else if !self.enabled() {
                Poll::Ready(Err(EndpointDisabledError))
            } else {
                Poll::Pending
            }
        })
        .await
    }
}

impl<'d, T: Instance, const SIZE: usize> EndpointIn for Endpoint<'d, T, In, SIZE> {
    async fn write_transfer(&mut self, buf: &[u8], needs_zlp: bool) -> Result<(), EndpointError> {
        let max_packet_size = self.info.max_packet_size as usize;
        if self.info.ep_type == EndpointType::Isochronous {
            // One packet per service interval, which `buf` must fit in. `needs_zlp` doesn't apply.
            if buf.len() > max_packet_size {
                return Err(EndpointError::BufferOverflow);
            }
            return Ok(self.write_packet(buf).await?);
        }
        if buf.is_empty() {
            return Ok(self.write_packet(&[]).await?);
        }
        for chunk in buf.chunks(max_packet_size) {
            self.write_packet(chunk).await?;
        }
        if needs_zlp && buf.len() % max_packet_size == 0 {
            self.write_packet(&[]).await?;
        }
        Ok(())
    }
}
