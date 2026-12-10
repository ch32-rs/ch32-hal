use core::marker::PhantomData;
use core::sync::atomic::{fence, AtomicBool, Ordering};
use core::task::{Context, Poll};

use embassy_usb_driver::{Direction, EndpointAddress, EndpointDisabledError, EndpointError, EndpointInfo, EndpointType};
use futures::future::poll_fn;

use super::regs::{self, EpRxResponse, EpTxResponse};
use super::{
    ack_stale_end, bus_rst_pending, control_aborted, ep_buf_addr, ep_is_bidir, is_endpoint_stalled,
    set_endpoint_stalled, take_setup, Instance, EP0_WAKER, EP_MAX_PACKET_SIZE, IN_STATE, OUT_STATE,
};
use crate::usb::{Dir, EndpointDataBuffer, In, Out};

static OUT_LOGICALLY_ENABLED: [AtomicBool; super::MAX_NR_EP] = [const { AtomicBool::new(false) }; super::MAX_NR_EP];

pub(crate) fn set_out_logically_enabled(ep: usize, enabled: bool) {
    OUT_LOGICALLY_ENABLED[ep].store(enabled, Ordering::Release);
}

pub(crate) fn is_out_logically_enabled(ep: usize) -> bool {
    OUT_LOGICALLY_ENABLED[ep].load(Ordering::Acquire)
}

pub(crate) fn is_endpoint_enabled<T: Instance>(addr: EndpointAddress) -> bool {
    let ep = addr.index();
    match addr.direction() {
        Direction::In => regs::ep_is_enabled(T::regs(), ep, Direction::In),
        Direction::Out => {
            if ep_is_bidir(ep) {
                OUT_LOGICALLY_ENABLED[ep].load(Ordering::Acquire)
            } else {
                regs::ep_is_enabled(T::regs(), ep, Direction::Out)
            }
        }
    }
}

#[inline]
unsafe fn dma_read_volatile(base: usize, buf: &mut [u8]) {
    assert!(base != 0, "USBFS endpoint DMA buffer not initialized");
    fence(Ordering::Acquire);
    let src = base as *const u8;
    for (i, dst) in buf.iter_mut().enumerate() {
        *dst = core::ptr::read_volatile(src.add(i));
    }
}

#[inline]
unsafe fn dma_write_volatile(base: usize, buf: &[u8]) {
    assert!(base != 0, "USBFS endpoint DMA buffer not initialized");
    let dst = base as *mut u8;
    for (i, &byte) in buf.iter().enumerate() {
        core::ptr::write_volatile(dst.add(i), byte);
    }
    fence(Ordering::Release);
}

/// Disarms EP0 when a control stage ends early (new SETUP, bus reset). Endpoints 1 to 7 have no
/// such guard: a cancelled `read` or `write` leaves its packet armed, and the next transfer of
/// that direction takes it over.
struct TxDropGuard<T: Instance> {
    ep: usize,
    completed: bool,
    _phantom: PhantomData<T>,
}

impl<T: Instance> Drop for TxDropGuard<T> {
    fn drop(&mut self) {
        if !self.completed {
            // Cancelled or failed: disarm, but leave a halt in place.
            critical_section::with(|_| {
                let st = &IN_STATE[self.ep];
                st.armed.store(false, Ordering::Relaxed);
                if !st.stalled.load(Ordering::Relaxed) {
                    regs::ep_tx_ctrl_set_res(T::regs(), self.ep, EpTxResponse::NAK);
                }
                st.ready.store(false, Ordering::Relaxed);
            });
        }
    }
}

struct RxDropGuard<T: Instance> {
    ep: usize,
    completed: bool,
    _phantom: PhantomData<T>,
}

impl<T: Instance> Drop for RxDropGuard<T> {
    fn drop(&mut self) {
        if !self.completed {
            // Cancelled or failed: disarm, but leave a halt in place.
            critical_section::with(|_| {
                let st = &OUT_STATE[self.ep];
                st.armed.store(false, Ordering::Relaxed);
                if !st.stalled.load(Ordering::Relaxed) {
                    regs::ep_rx_ctrl_set_res(T::regs(), self.ep, EpRxResponse::NAK);
                }
                st.ready.store(false, Ordering::Relaxed);
            });
        }
    }
}

/// USB endpoint.
pub struct Endpoint<'d, T, D, const SIZE: usize> {
    _phantom: PhantomData<&'d mut (T, D, EndpointDataBuffer<SIZE>)>,
    info: EndpointInfo,
}

impl<'d, T: Instance, D: Dir, const SIZE: usize> Endpoint<'d, T, D, SIZE> {
    pub(crate) fn new(info: EndpointInfo) -> Self {
        Self {
            _phantom: PhantomData,
            info,
        }
    }

    async fn wait_enabled_internal(&mut self) {
        let ep = self.info.addr.index();
        let waker = match self.info.addr.direction() {
            Direction::In => &IN_STATE[ep].waker,
            Direction::Out => &OUT_STATE[ep].waker,
        };
        poll_fn(|ctx| {
            waker.register(ctx.waker());
            if self.enabled() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
        trace!("endpoint {} enabled", ep);
    }

    fn enabled(&self) -> bool {
        is_endpoint_enabled::<T>(self.info.addr)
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
        // Control endpoints have no halt feature (USB 2.0, 9.4.5): ignored.
        if self.info.ep_type != EndpointType::Control {
            set_endpoint_stalled::<T>(self.info.addr, stalled);
        }
    }

    fn is_stalled(&self) -> bool {
        self.info.ep_type != EndpointType::Control && is_endpoint_stalled(self.info.addr)
    }

    fn is_enabled(&self) -> bool {
        self.enabled()
    }
}

impl<'d, T: Instance, const SIZE: usize> Endpoint<'d, T, In, SIZE> {
    /// Sends one packet of at most `max_packet_size` bytes.
    async fn write_packet(&mut self, buf: &[u8]) -> Result<(), EndpointDisabledError> {
        let ep = self.info.addr.index();
        trace!("endpoint {} IN", ep);

        let regs = T::regs();
        let base = ep_buf_addr(ep);
        if base == 0 {
            return Err(EndpointDisabledError);
        }
        let st = &IN_STATE[ep];

        // The enabled check and the start in one go: from here on, a reconfiguration ends this
        // write with `Disabled`.
        let started = critical_section::with(|_| {
            if !self.enabled() || bus_rst_pending() {
                return false;
            }
            st.invalidated.store(false, Ordering::Relaxed);
            true
        });
        if !started {
            error!("write to disabled ep {}", ep);
            return Err(EndpointDisabledError);
        }

        // A write cancelled earlier left its packet armed: it still goes out when the host reads
        // it. Wait for that end before touching the buffer, which the hardware may be reading.
        poll_fn(|ctx| {
            st.waker.register(ctx.waker());
            critical_section::with(|_| {
                if st.invalidated.load(Ordering::Relaxed) || !self.enabled() || bus_rst_pending() {
                    Poll::Ready(Err(EndpointDisabledError))
                } else if st.armed.load(Ordering::Relaxed) {
                    Poll::Pending
                } else {
                    Poll::Ready(Ok(()))
                }
            })
        })
        .await?;

        // Hardware layout (`BUF_MOD = 0`): bidirectional endpoint numbers keep
        // `RX_EN = 1` whenever `TX_EN = 1`, so `IN` always lives at `base + 64`
        // and `OUT` at `base + 0`. Unidirectional `IN` endpoints have `RX_EN = 0`
        // and live at `base + 0`.
        let tx_offset = if ep_is_bidir(ep) {
            usize::from(EP_MAX_PACKET_SIZE)
        } else {
            0
        };
        unsafe { dma_write_volatile(base + tx_offset, buf) };

        // The checks and the arming in one go: the bus task may reconfigure in between.
        let armed = critical_section::with(|_| {
            if st.invalidated.load(Ordering::Relaxed) || !self.enabled() || bus_rst_pending() {
                return false;
            }
            ack_stale_end(regs, ep, Direction::In);
            st.ready.store(false, Ordering::Relaxed);
            st.armed.store(true, Ordering::Relaxed);
            regs::set_ep_t_len(regs, ep, buf.len() as u16);
            // Halted: the packet waits for the halt to be cleared.
            if !st.stalled.load(Ordering::Relaxed) {
                regs::ep_tx_ctrl_set_res(regs, ep, EpTxResponse::ACK);
            }
            true
        });
        if !armed {
            return Err(EndpointDisabledError);
        }

        // Cancelling from here leaves the packet armed (see the wait above).
        poll_fn(|ctx| {
            st.waker.register(ctx.waker());

            // A reconfiguration or a bus reset since this write started wins over its end.
            critical_section::with(|_| {
                if st.invalidated.load(Ordering::Relaxed) || !self.enabled() || bus_rst_pending() {
                    Poll::Ready(Err(EndpointDisabledError))
                } else if st.ready.load(Ordering::Acquire) {
                    st.ready.store(false, Ordering::Relaxed);
                    Poll::Ready(Ok(()))
                } else {
                    Poll::Pending
                }
            })
        })
        .await
    }
}

impl<'d, T: Instance, const SIZE: usize> embassy_usb_driver::EndpointIn for Endpoint<'d, T, In, SIZE> {
    async fn write_transfer(&mut self, buf: &[u8], needs_zlp: bool) -> Result<(), EndpointError> {
        let max_packet_size = usize::from(self.info.max_packet_size);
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

impl<'d, T: Instance, const SIZE: usize> Endpoint<'d, T, Out, SIZE> {
    /// Receives one packet. A packet larger than `buf` is dropped with `BufferOverflow`.
    async fn read_packet(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let ep = self.info.addr.index();
        trace!("endpoint {} OUT", ep);

        let regs = T::regs();
        let rx_addr = ep_buf_addr(ep);
        if rx_addr == 0 {
            return Err(EndpointError::Disabled);
        }
        let st = &OUT_STATE[ep];

        // The start and the decision in one go: a packet received for a read cancelled earlier is
        // returned, a reception that read left armed is waited for, otherwise this read arms. From
        // here on, a reconfiguration ends this read with `Disabled`.
        let kept = critical_section::with(|_| {
            if !self.enabled() || bus_rst_pending() {
                return Err(EndpointError::Disabled);
            }
            st.invalidated.store(false, Ordering::Relaxed);
            if st.ready.load(Ordering::Acquire) {
                st.ready.store(false, Ordering::Relaxed);
                return Ok(Some(st.len.load(Ordering::Relaxed) as usize));
            }
            if !st.armed.load(Ordering::Relaxed) {
                ack_stale_end(regs, ep, Direction::Out);
                st.armed.store(true, Ordering::Relaxed);
                // Halted: the read waits for the halt to be cleared.
                if !st.stalled.load(Ordering::Relaxed) {
                    regs::ep_rx_ctrl_set_res(regs, ep, EpRxResponse::ACK);
                }
            }
            Ok(None)
        });
        let kept = match kept {
            Ok(kept) => kept,
            Err(e) => {
                error!("OUT disabled EP");
                return Err(e);
            }
        };

        // Cancelling from here leaves the reception armed: a packet the board acknowledges goes to
        // the next read.
        let len = match kept {
            Some(len) => len,
            None => {
                poll_fn(|ctx| {
                    st.waker.register(ctx.waker());

                    // Invalidation, completion and length together, so a reconfiguration cannot slip in.
                    // A reconfiguration or a bus reset since this read started wins over its end.
                    critical_section::with(|_| {
                        if st.invalidated.load(Ordering::Relaxed) || !self.enabled() || bus_rst_pending() {
                            Poll::Ready(Err(EndpointError::Disabled))
                        } else if st.ready.load(Ordering::Acquire) {
                            st.ready.store(false, Ordering::Relaxed);
                            Poll::Ready(Ok(st.len.load(Ordering::Relaxed) as usize))
                        } else {
                            Poll::Pending
                        }
                    })
                })
                .await?
            }
        };
        if len > usize::from(EP_MAX_PACKET_SIZE) || len > buf.len() {
            return Err(EndpointError::BufferOverflow);
        }
        unsafe { dma_read_volatile(rx_addr, &mut buf[..len]) };
        Ok(len)
    }
}

impl<'d, T: Instance, const SIZE: usize> embassy_usb_driver::EndpointOut for Endpoint<'d, T, Out, SIZE> {
    async fn read_transfer(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let max_packet_size = usize::from(self.info.max_packet_size);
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

/// The control pipe, which `Bus` drives with its `control_*` methods.
pub(crate) struct ControlPipe<'d, T, const SIZE: usize> {
    max_packet_size: u16,
    _phantom: PhantomData<&'d mut (T, EndpointDataBuffer<SIZE>)>,
}

impl<'d, T: Instance, const SIZE: usize> ControlPipe<'d, T, SIZE> {
    pub(crate) fn new(max_packet_size: u16) -> Self {
        Self {
            max_packet_size,
            _phantom: PhantomData,
        }
    }

    async fn wait_ep0_in(&self) -> Result<(), EndpointError> {
        poll_fn(|ctx| {
            EP0_WAKER.register(ctx.waker());
            // A stage that completed counts, even when an abort followed: a new SETUP clears
            // `ready` before it is flagged, and `Bus::poll` undoes a SET_ADDRESS on a reset.
            if IN_STATE[0].ready.load(Ordering::Acquire) {
                IN_STATE[0].ready.store(false, Ordering::Relaxed);
                Poll::Ready(Ok(()))
            } else if control_aborted() {
                Poll::Ready(Err(EndpointError::Disabled))
            } else {
                Poll::Pending
            }
        })
        .await
    }

    async fn wait_ep0_out(&self) -> Result<usize, EndpointError> {
        poll_fn(|ctx| {
            EP0_WAKER.register(ctx.waker());
            // see `wait_ep0_in`
            if OUT_STATE[0].ready.load(Ordering::Acquire) {
                OUT_STATE[0].ready.store(false, Ordering::Relaxed);
                Poll::Ready(Ok(OUT_STATE[0].len.load(Ordering::Relaxed) as usize))
            } else if control_aborted() {
                Poll::Ready(Err(EndpointError::Disabled))
            } else {
                Poll::Pending
            }
        })
        .await
    }

    /// Runs the zero-length IN status stage; returns `false` if aborted by a new SETUP or bus reset.
    async fn status_in(&self) -> bool {
        if control_aborted() {
            return false;
        }
        let regs = T::regs();
        let mut guard = TxDropGuard::<T> {
            ep: 0,
            completed: false,
            _phantom: PhantomData,
        };
        critical_section::with(|_| {
            IN_STATE[0].ready.store(false, Ordering::Relaxed);
            regs::set_ep_t_len(regs, 0, 0);
            regs::ep_tx_ctrl_write(regs, 0, true, EpTxResponse::ACK);
        });
        let ok = self.wait_ep0_in().await.is_ok();
        if ok {
            guard.completed = true;
            regs::ep_tx_ctrl_write(regs, 0, false, EpTxResponse::NAK);
        }
        ok
    }
}

impl<'d, T: Instance, const SIZE: usize> ControlPipe<'d, T, SIZE> {
    pub(crate) fn max_packet_size(&self) -> usize {
        usize::from(self.max_packet_size)
    }

    /// Takes a pending SETUP packet.
    pub(crate) fn poll_setup(&mut self, ctx: &mut Context<'_>) -> Poll<[u8; 8]> {
        EP0_WAKER.register(ctx.waker());
        match take_setup() {
            Some(data) => Poll::Ready(data),
            None => Poll::Pending,
        }
    }

    async fn data_out(&mut self, buf: &mut [u8], first: bool, _last: bool) -> Result<usize, EndpointError> {
        let regs = T::regs();

        if buf.len() > usize::from(self.max_packet_size) {
            return Err(EndpointError::BufferOverflow);
        }
        if control_aborted() {
            return Err(EndpointError::Disabled);
        }

        let mut guard = RxDropGuard::<T> {
            ep: 0,
            completed: false,
            _phantom: PhantomData,
        };
        critical_section::with(|_| {
            OUT_STATE[0].ready.store(false, Ordering::Relaxed);
            if first {
                regs::ep_rx_ctrl_write(regs, 0, true, EpRxResponse::ACK);
            } else {
                regs::ep_rx_ctrl_flip_tog(regs, 0, EpRxResponse::ACK);
            }
        });

        let len = self.wait_ep0_out().await?;
        guard.completed = true;
        if len > usize::from(EP_MAX_PACKET_SIZE) || len > buf.len() {
            return Err(EndpointError::BufferOverflow);
        }
        unsafe { dma_read_volatile(ep_buf_addr(0), &mut buf[..len]) };
        Ok(len)
    }

    async fn data_in(&mut self, data: &[u8], first: bool, last: bool) -> Result<(), EndpointError> {
        let regs = T::regs();

        if data.len() > usize::from(self.max_packet_size) {
            return Err(EndpointError::BufferOverflow);
        }
        if control_aborted() {
            return Err(EndpointError::Disabled);
        }

        unsafe { dma_write_volatile(ep_buf_addr(0), data) };

        let mut tx_guard = TxDropGuard::<T> {
            ep: 0,
            completed: false,
            _phantom: PhantomData,
        };
        critical_section::with(|_| {
            IN_STATE[0].ready.store(false, Ordering::Relaxed);
            regs::set_ep_t_len(regs, 0, data.len() as u16);
            if first {
                regs::ep_tx_ctrl_write(regs, 0, true, EpTxResponse::ACK);
            } else {
                regs::ep_tx_ctrl_flip_tog(regs, 0, EpTxResponse::ACK);
            }
        });

        self.wait_ep0_in().await?;
        tx_guard.completed = true;

        if last {
            if control_aborted() {
                return Err(EndpointError::Disabled);
            }
            let mut rx_guard = RxDropGuard::<T> {
                ep: 0,
                completed: false,
                _phantom: PhantomData,
            };
            critical_section::with(|_| {
                OUT_STATE[0].ready.store(false, Ordering::Relaxed);
                regs::ep_rx_ctrl_write(regs, 0, true, EpRxResponse::ACK);
            });

            let len = self.wait_ep0_out().await?;
            rx_guard.completed = true;
            if len != 0 {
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
        let _ = self.status_in().await;
    }

    pub(crate) async fn reject(&mut self) {
        let regs = T::regs();
        critical_section::with(|_| {
            // A new SETUP must not get the STALL. One that arrives after this check is still
            // handled by the interrupt afterwards, which NAKs EP0.
            if control_aborted() {
                return;
            }
            IN_STATE[0].reset();
            OUT_STATE[0].reset();
            regs::ep_rx_ctrl_write(regs, 0, false, EpRxResponse::STALL);
            regs::ep_tx_ctrl_write(regs, 0, false, EpTxResponse::STALL);
        });
    }

    pub(crate) async fn accept_set_address(&mut self, addr: u8) {
        if self.status_in().await {
            regs::set_device_address(T::regs(), addr);
        }
    }
}
