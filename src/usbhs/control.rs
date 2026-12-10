use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::Ordering;
use core::task::{Context, Poll};

use ch32_metapac::usbhs::vals::{EpRxResponse, EpTog, EpTxResponse};
use embassy_usb_driver::{EndpointDisabledError, EndpointError};

use super::endpoint::Endpoint;
use super::{control_aborted, take_setup, EpState, Instance, IN_STATE, OUT_STATE};
use crate::usb::InOut;

/// The control pipe, which `Bus` drives with its `control_*` methods.
pub(crate) struct ControlPipe<'d, T: Instance, const SIZE: usize> {
    _phantom: PhantomData<&'d mut T>,
    ep0: Endpoint<'d, T, InOut, SIZE>,
}

impl<'d, T: Instance, const SIZE: usize> ControlPipe<'d, T, SIZE> {
    pub(crate) fn new(ep0: Endpoint<'d, T, InOut, SIZE>) -> Self {
        Self {
            _phantom: PhantomData,
            ep0,
        }
    }

    /// Runs the zero-length IN status stage. Returns false if the control transfer was aborted.
    async fn status_in(&self) -> bool {
        let d = T::dregs();

        if control_aborted::<T>() {
            return false;
        }
        IN_STATE[0].ready.store(false, Ordering::Relaxed);
        critical_section::with(|_| {
            d.ep_t_len(0).write(|w| w.set_len(0));
            d.ep_tx_ctrl(0).modify(|w| {
                // status stage starts with DATA1
                w.set_mask_uep_t_tog(EpTog::DATA1);
                w.set_mask_uep_t_res(EpTxResponse::ACK);
            });
        });

        complete::<T>(&IN_STATE[0]).await.is_ok()
    }
}

/// Wait for the interrupt to complete an EP0 stage; a new setup packet, bus reset or suspend aborts it.
async fn complete<T: Instance>(s: &EpState) -> Result<usize, EndpointError> {
    poll_fn(|ctx| {
        s.waker.register(ctx.waker());
        if s.ready.load(Ordering::Acquire) {
            s.ready.store(false, Ordering::Relaxed);
            Poll::Ready(Ok(s.len.load(Ordering::Relaxed) as usize))
        } else if control_aborted::<T>() {
            Poll::Ready(Err(EndpointError::Disabled))
        } else {
            Poll::Pending
        }
    })
    .await
}

impl<'d, T: Instance, const SIZE: usize> ControlPipe<'d, T, SIZE> {
    pub(crate) fn max_packet_size(&self) -> usize {
        self.ep0.data.max_packet_size as usize
    }

    /// Takes a pending SETUP packet. The interrupt copied it and set EP0 to NAK both ways.
    pub(crate) fn poll_setup(&mut self, ctx: &mut Context<'_>) -> Poll<[u8; 8]> {
        OUT_STATE[0].waker.register(ctx.waker());
        match take_setup() {
            Some(p) => Poll::Ready(p),
            None => Poll::Pending,
        }
    }

    async fn data_out(&mut self, buf: &mut [u8], first: bool, _last: bool) -> Result<usize, EndpointError> {
        let d = T::dregs();

        if buf.len() > self.ep0.data.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }
        if control_aborted::<T>() {
            return Err(EndpointError::Disabled);
        }

        OUT_STATE[0].ready.store(false, Ordering::Relaxed);
        critical_section::with(|_| {
            // the chunks embassy-usb asks for are the host's packets: the length if the
            // interrupt only sees the host move on
            OUT_STATE[0].len.store(buf.len() as u16, Ordering::Relaxed);
            OUT_STATE[0].armed.store(true, Ordering::Relaxed);
            if first {
                d.ep_rx_ctrl(0).write(|v| {
                    v.set_mask_uep_r_tog(EpTog::DATA1);
                    v.set_mask_uep_r_res(EpRxResponse::ACK);
                })
            } else {
                // the interrupt flipped the toggle after the last packet
                d.ep_rx_ctrl(0).modify(|v| v.set_mask_uep_r_res(EpRxResponse::ACK))
            }
        });

        let len = complete::<T>(&OUT_STATE[0]).await?;
        if len > buf.len() {
            return Err(EndpointError::BufferOverflow);
        }
        self.ep0.data.buffer.read_volatile(&mut buf[..len]);
        Ok(len)
    }

    async fn data_in(&mut self, data: &[u8], first: bool, last: bool) -> Result<(), EndpointError> {
        let d = T::dregs();

        if data.len() > self.ep0.data.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }
        if control_aborted::<T>() {
            return Err(EndpointError::Disabled);
        }

        self.ep0.data.buffer.write_volatile(data);
        IN_STATE[0].ready.store(false, Ordering::Relaxed);
        critical_section::with(|_| {
            if last {
                // the status stage (a zero-length OUT, DATA1) right away: the host gets through
                // even if no entry sees the data packet's completion (its OUT stands for it)
                OUT_STATE[0].ready.store(false, Ordering::Relaxed);
                OUT_STATE[0].len.store(0, Ordering::Relaxed);
                d.ep_rx_ctrl(0).write(|w| {
                    w.set_mask_uep_r_tog(EpTog::DATA1);
                    w.set_mask_uep_r_res(EpRxResponse::ACK);
                });
            }
            IN_STATE[0].armed.store(true, Ordering::Relaxed);
            d.ep_t_len(0).write(|v| v.set_len(data.len() as u16));
            if first {
                d.ep_tx_ctrl(0).write(|v| {
                    v.set_mask_uep_t_res(EpTxResponse::ACK);
                    v.set_mask_uep_t_tog(EpTog::DATA1);
                })
            } else {
                d.ep_tx_ctrl(0).modify(|v| v.set_mask_uep_t_res(EpTxResponse::ACK));
            }
        });

        complete::<T>(&IN_STATE[0]).await?;

        if last {
            if complete::<T>(&OUT_STATE[0]).await? != 0 {
                error!("Expected 0 len OUT stage, found non-zero len, aborting");
                return Err(EndpointError::BufferOverflow);
            }
        }
        Ok(())
    }

    pub(crate) async fn data_out_transfer(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let max_packet_size = self.max_packet_size();
        let mut total = 0;
        let mut first = true;
        loop {
            let chunk = &mut buf[total..];
            let chunk_len = chunk.len().min(max_packet_size);
            let last = chunk.len() == chunk_len;
            let n = self.data_out(&mut chunk[..chunk_len], first, last).await?;
            total += n;
            first = false;
            if n < chunk_len || last {
                break;
            }
        }
        Ok(total)
    }

    pub(crate) async fn data_in_transfer(&mut self, data: &[u8], needs_zlp: bool) -> Result<(), EndpointDisabledError> {
        let max_packet_size = self.max_packet_size();
        let mut packets = data.len().div_ceil(max_packet_size).max(1);
        if needs_zlp && !data.is_empty() && data.len() % max_packet_size == 0 {
            packets += 1;
        }
        let mut chunks = data.chunks(max_packet_size);
        for i in 0..packets {
            // Past the end of `data`, the ZLP.
            let chunk = chunks.next().unwrap_or(&[]);
            // The only other error is a status stage with data, which aborts the request too.
            self.data_in(chunk, i == 0, i == packets - 1)
                .await
                .map_err(|_| EndpointDisabledError)?;
        }
        Ok(())
    }

    pub(crate) async fn accept(&mut self) {
        // the host may send a new setup packet instead of the status stage: nothing left to do then
        let _ = self.status_in().await;
    }

    pub(crate) async fn reject(&mut self) {
        let d = T::dregs();

        critical_section::with(|_| {
            // A new SETUP must not get the STALL. One that arrives after this check is still
            // handled by the interrupt afterwards, which NAKs EP0.
            if control_aborted::<T>() {
                return;
            }
            OUT_STATE[0].armed.store(false, Ordering::Relaxed);
            IN_STATE[0].armed.store(false, Ordering::Relaxed);
            d.ep_tx_ctrl(0).modify(|v| v.set_mask_uep_t_res(EpTxResponse::STALL));
            d.ep_rx_ctrl(0).modify(|v| v.set_mask_uep_r_res(EpRxResponse::STALL));
        });
    }

    pub(crate) async fn accept_set_address(&mut self, addr: u8) {
        trace!("accepting address: {}", addr);
        // USB 2.0 §9.4.6: the address changes only after the status stage completes.
        if self.status_in().await {
            T::regs().dev_ad().write(|w| w.set_addr(addr));
        }
    }
}
