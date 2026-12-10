use core::marker::PhantomData;
use core::task::{Context, Poll};

use embassy_usb_driver::{Direction, EndpointDisabledError, EndpointError, EndpointInfo};
use futures::future::poll_fn;

use super::{
    control_aborted, endpoint_is_enabled, is_setup, endpoint_is_stalled, endpoint_set_stalled, set_ep_dma, set_ep_tx_len,
    Instance, EP_MAX_PACKET_SIZE, EP_WAKERS,
};
use crate::interrupt::typelevel::Interrupt;
use crate::pac::usb::vals::{EpRxResponse, EpTxResponse, UsbToken};
use crate::usb::{Dir, EndpointData, In, Out};

/// USB endpoint.
pub struct Endpoint<'d, T, D, const SIZE: usize> {
    _phantom: PhantomData<&'d (T, D)>,
    info: EndpointInfo,
    data: EndpointData<'d, SIZE>,
}

impl<'d, T: Instance, D: Dir, const SIZE: usize> Endpoint<'d, T, D, SIZE> {
    pub(crate) fn new(info: EndpointInfo, data: EndpointData<'d, SIZE>) -> Self {
        set_ep_dma(T::regs(), info.addr.index() as usize, data.buffer.addr());
        Self {
            _phantom: PhantomData,
            info,
            data,
        }
    }

    async fn wait_enabled_internal(&mut self) {
        poll_fn(|ctx| {
            EP_WAKERS[self.info.addr.index() as usize].register(ctx.waker());
            if self.is_enabled() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
        trace!("endpoint {} enabled", self.info.addr.index());
    }

    fn is_enabled(&self) -> bool {
        endpoint_is_enabled(T::regs(), self.info.addr.index(), self.info.addr.direction())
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
        endpoint_set_stalled(T::regs(), self.info.addr, stalled);
    }

    fn is_stalled(&self) -> bool {
        endpoint_is_stalled(T::regs(), self.info.addr)
    }

    fn is_enabled(&self) -> bool {
        Endpoint::is_enabled(self)
    }
}

impl<'d, T: Instance, const SIZE: usize> Endpoint<'d, T, In, SIZE> {
    /// Sends one packet of at most `max_packet_size` bytes.
    async fn write_packet(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        trace!("endpoint {} IN", self.info.addr.index());
        if !self.is_enabled() {
            error!("write to disabled ep {}", self.info.addr.index());
            return Err(EndpointError::Disabled);
        }

        let ep = self.info.addr.index();
        let regs = T::regs();

        self.data.buffer.write_volatile(buf);
        set_ep_tx_len(regs, ep, buf.len());
        // T_TOG is the PID this packet goes out with; it flips once the host has it.
        regs.uep_ctrl(ep).modify(|v| v.set_mask_t_res(EpTxResponse::ACK));

        poll_fn(|ctx| {
            super::EP_WAKERS[ep].register(ctx.waker());

            let ret = if regs.int_fg().read().transfer() {
                let status = regs.int_st().read();
                if status.mask_uis_endp() as usize == ep && !is_setup(status) {
                    let token = status.mask_token();
                    let ret = match token {
                        UsbToken::IN => {
                            regs.uep_ctrl(ep).modify(|v| {
                                v.set_mask_t_res(EpTxResponse::NAK);
                                v.set_t_tog(!v.t_tog());
                            });
                            Poll::Ready(Ok(()))
                        }
                        token => {
                            error!("Unexpected USB Token {}", token.to_bits());
                            Poll::Ready(Err(EndpointError::Disabled))
                        }
                    };
                    regs.int_fg().write(|v| v.set_transfer(true));
                    ret
                } else {
                    Poll::Pending
                }
            } else {
                Poll::Pending
            };
            let ret = if ret.is_pending() && !endpoint_is_enabled(regs, ep, Direction::In) {
                // a bus reset or the configuration ended the transfer
                Poll::Ready(Err(EndpointError::Disabled))
            } else {
                ret
            };
            if ret.is_pending() {
                // a cleared halt left the packet at NAK
                regs.uep_ctrl(ep).modify(|v| {
                    if v.mask_t_res() == EpTxResponse::NAK {
                        v.set_mask_t_res(EpTxResponse::ACK);
                    }
                });
            }
            unsafe { T::Interrupt::enable() }
            ret
        })
        .await
    }
}

impl<'d, T: Instance, const SIZE: usize> embassy_usb_driver::EndpointIn for Endpoint<'d, T, In, SIZE> {
    async fn write_transfer(&mut self, buf: &[u8], needs_zlp: bool) -> Result<(), EndpointError> {
        let max_packet_size = usize::from(self.info.max_packet_size);
        if buf.is_empty() {
            return self.write_packet(&[]).await;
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
        trace!("endpoint {} OUT", self.info.addr.index());
        if !self.is_enabled() {
            error!("OUT disabled EP");
            return Err(EndpointError::Disabled);
        }

        let ep = self.info.addr.index();
        let regs = T::regs();

        // MASK_R_TOG is the PID the next packet must have; it flips once one arrives.
        regs.uep_ctrl(ep).modify(|v| v.set_mask_r_res(EpRxResponse::ACK));

        let bytes_read = poll_fn(|ctx| {
            super::EP_WAKERS[ep].register(ctx.waker());

            let ret = if regs.int_fg().read().transfer() {
                let status = regs.int_st().read();
                if status.mask_uis_endp() as usize == ep && !is_setup(status) {
                    let ret = match status.mask_token() {
                        // A resent packet whose ACK the host missed: drop it and wait for the next.
                        UsbToken::OUT if !status.tog_ok() => {
                            regs.int_fg().write(|v| v.set_transfer(true));
                            unsafe { T::Interrupt::enable() };
                            return Poll::Pending;
                        }
                        UsbToken::OUT => {
                            regs.uep_ctrl(ep).modify(|v| v.set_mask_r_tog(!v.mask_r_tog()));
                            let len = regs.rx_len().read().0 as usize;
                            if len > buf.len() {
                                Poll::Ready(Err(EndpointError::BufferOverflow))
                            } else {
                                self.data.buffer.read_volatile(&mut buf[..len]);
                                Poll::Ready(Ok(len))
                            }
                        }
                        token => {
                            error!("Unexpected USB Token {}", token.to_bits());
                            Poll::Ready(Err(EndpointError::Disabled))
                        }
                    };

                    regs.uep_ctrl(ep).modify(|v| {
                        v.set_mask_r_res(EpRxResponse::NAK);
                    });
                    regs.int_fg().write(|v| v.set_transfer(true));
                    ret
                } else {
                    Poll::Pending
                }
            } else {
                Poll::Pending
            };
            let ret = if ret.is_pending() && !endpoint_is_enabled(regs, ep, Direction::Out) {
                // see `write_packet`
                Poll::Ready(Err(EndpointError::Disabled))
            } else {
                ret
            };
            if ret.is_pending() {
                // a cleared halt left the endpoint at NAK
                regs.uep_ctrl(ep).modify(|v| {
                    if v.mask_r_res() == EpRxResponse::NAK {
                        v.set_mask_r_res(EpRxResponse::ACK);
                    }
                });
            }
            unsafe { T::Interrupt::enable() };
            ret
        })
        .await?;

        Ok(bytes_read)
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

/// Whether the transfer flag is for an EP0 data or status stage. A SETUP is left to `poll_setup`.
fn is_ep0_stage(status: crate::pac::usb::regs::UsbIntSt) -> bool {
    status.mask_uis_endp() == 0 && !is_setup(status)
}

/// The control pipe, which `Bus` drives with its `control_*` methods.
pub(crate) struct ControlPipe<'d, T, const SIZE: usize> {
    ep0_buf: EndpointData<'d, SIZE>,
    _phantom: PhantomData<T>,
}

impl<'d, T: Instance, const SIZE: usize> ControlPipe<'d, T, SIZE> {
    pub(crate) fn new(ep0_buf: EndpointData<'d, SIZE>) -> Self {
        Self {
            ep0_buf,
            _phantom: PhantomData,
        }
    }
}

impl<'d, T: Instance, const SIZE: usize> ControlPipe<'d, T, SIZE> {
    pub(crate) fn max_packet_size(&self) -> usize {
        usize::from(EP_MAX_PACKET_SIZE)
    }

    /// Takes a pending SETUP packet.
    pub(crate) fn poll_setup(&mut self, ctx: &mut Context<'_>) -> Poll<[u8; 8]> {
        super::EP_WAKERS[0].register(ctx.waker());
        let poll_result = {
            let regs = T::regs();
            if regs.int_fg().read().transfer() {
                let int_status = regs.int_st().read();

                // A SETUP is always for EP0: MASK_UIS_ENDP may still name another endpoint.
                match int_status.mask_token() {
                    _ if is_setup(int_status) => {
                        regs.uep_ctrl(0).write(|w| {
                            w.set_mask_t_res(EpTxResponse::NAK);
                            w.set_mask_r_res(EpRxResponse::NAK);
                        });

                        let mut data = [0u8; 8];
                        self.ep0_buf.buffer.read_volatile(&mut data[..8]);

                        regs.int_fg().write(|v| v.set_transfer(true));
                        Poll::Ready(data)
                    }
                    // A stage of an aborted control transfer: nothing waits for it, and with
                    // INT_BUSY the flag NAKs everything until it is cleared.
                    _ if int_status.mask_uis_endp() == 0 => {
                        regs.uep_ctrl(0).write(|w| {
                            w.set_mask_t_res(EpTxResponse::NAK);
                            w.set_mask_r_res(EpRxResponse::NAK);
                        });
                        regs.int_fg().write(|v| v.set_transfer(true));
                        Poll::Pending
                    }
                    _ => Poll::Pending,
                }
            } else {
                Poll::Pending
            }
        };
        unsafe { T::Interrupt::enable() };
        poll_result
    }

    async fn data_out(&mut self, buf: &mut [u8], first: bool, _last: bool) -> Result<usize, EndpointError> {
        let regs = T::regs();

        if control_aborted(regs) {
            return Err(EndpointError::Disabled);
        }

        if buf.len() > self.ep0_buf.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }

        if first {
            regs.uep_ctrl(0).modify(|v| {
                v.set_mask_r_tog(true);
                v.set_mask_r_res(EpRxResponse::ACK);
            });
        } else {
            regs.uep_ctrl(0).modify(|v| {
                v.set_mask_r_tog(!v.mask_r_tog());
                v.set_mask_r_res(EpRxResponse::ACK);
            });
        }

        let bytes_read = poll_fn(|ctx| {
            super::EP_WAKERS[0].register(ctx.waker());

            let ret = if regs.int_fg().read().transfer() {
                let status = regs.int_st().read();
                if is_ep0_stage(status) {
                    let res = match status.mask_token() {
                        UsbToken::OUT => {
                            let len = regs.rx_len().read().0 as usize;
                            self.ep0_buf.buffer.read_volatile(&mut buf[..len]);
                            regs.uep_ctrl(0).modify(|v| {
                                v.set_mask_r_res(EpRxResponse::NAK);
                            });
                            Poll::Ready(Ok(len))
                        }
                        UsbToken::RSVD | UsbToken::IN | UsbToken::SETUP => unreachable!(),
                    };

                    regs.int_fg().write(|v| v.set_transfer(true));
                    res
                } else {
                    Poll::Pending
                }
            } else {
                Poll::Pending
            };
            // a stage that completed counts: its transfer flag must be cleared either way
            let ret = if ret.is_pending() && control_aborted(regs) {
                Poll::Ready(Err(EndpointError::Disabled))
            } else {
                ret
            };
            unsafe { T::Interrupt::enable() };
            ret
        })
        .await?;

        Ok(bytes_read)
    }

    async fn data_in(&mut self, data: &[u8], first: bool, last: bool) -> Result<(), EndpointError> {
        let regs = T::regs();

        if control_aborted(regs) {
            return Err(EndpointError::Disabled);
        }

        if data.len() > self.ep0_buf.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }

        self.ep0_buf.buffer.write_volatile(data);
        set_ep_tx_len(regs, 0, data.len());

        if first {
            regs.uep_ctrl(0).modify(|v| {
                v.set_mask_t_res(EpTxResponse::ACK);
                v.set_t_tog(true);
            });
        } else {
            regs.uep_ctrl(0).modify(|v| {
                v.set_mask_t_res(EpTxResponse::ACK);
                v.set_t_tog(!v.t_tog());
            });
        }

        poll_fn(|ctx| {
            super::EP_WAKERS[0].register(ctx.waker());
            let poll_result = {
                let interrupt_flags = regs.int_fg().read();
                if interrupt_flags.transfer() {
                    let status = regs.int_st().read();
                    if is_ep0_stage(status) {
                        let res = match status.mask_token() {
                            UsbToken::IN => {
                                regs.uep_ctrl(0).modify(|v| {
                                    v.set_mask_t_res(EpTxResponse::NAK);
                                });
                                Poll::Ready(Ok(()))
                            }
                            token => {
                                error!("unexpected USB Token {}, aborting", token.to_bits());
                                Poll::Ready(Err(EndpointError::Disabled))
                            }
                        };

                        regs.int_fg().write(|v| v.set_transfer(true));
                        res
                    } else {
                        Poll::Pending
                    }
                } else {
                    Poll::Pending
                }
            };
            // see `data_out`
            let poll_result = if poll_result.is_pending() && control_aborted(regs) {
                Poll::Ready(Err(EndpointError::Disabled))
            } else {
                poll_result
            };
            unsafe { T::Interrupt::enable() };
            poll_result
        })
        .await?;

        if last {
            regs.uep_ctrl(0).modify(|v| {
                v.set_mask_r_res(EpRxResponse::ACK);
                v.set_mask_r_tog(true);
            });

            poll_fn(|ctx| {
                super::EP_WAKERS[0].register(ctx.waker());

                let poll_res = if regs.int_fg().read().transfer() {
                    let status = regs.int_st().read();
                    if is_ep0_stage(status) {
                        let res = match status.mask_token() {
                            UsbToken::OUT => {
                                if regs.rx_len().read().0 != 0 {
                                    error!("Expected 0 len OUT stage, found non-zero len, aborting");
                                    Poll::Ready(Err(EndpointError::BufferOverflow))
                                } else {
                                    regs.uep_ctrl(0).modify(|v| {
                                        v.set_mask_r_res(EpRxResponse::NAK);
                                    });
                                    Poll::Ready(Ok(()))
                                }
                            }
                            _ => {
                                error!("Got {} instead of OUT token", status.mask_token().to_bits());
                                Poll::Ready(Err(EndpointError::Disabled))
                            }
                        };
                        regs.int_fg().write(|v| v.set_transfer(true));

                        res
                    } else {
                        Poll::Pending
                    }
                } else {
                    Poll::Pending
                };

                // see `data_out`
                let poll_res = if poll_res.is_pending() && control_aborted(regs) {
                    Poll::Ready(Err(EndpointError::Disabled))
                } else {
                    poll_res
                };
                unsafe { T::Interrupt::enable() };

                poll_res
            })
            .await?;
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

    /// Returns whether the status stage completed.
    pub(crate) async fn accept(&mut self) -> bool {
        let regs = T::regs();

        if control_aborted(regs) {
            return false;
        }

        set_ep_tx_len(regs, 0, 0);
        regs.uep_ctrl(0).modify(|v| {
            v.set_t_tog(true);
            v.set_mask_t_res(EpTxResponse::ACK);
        });

        poll_fn(|ctx| {
            super::EP_WAKERS[0].register(ctx.waker());

            let res = if regs.int_fg().read().transfer() {
                let status = regs.int_st().read();
                if is_ep0_stage(status) {
                    match status.mask_token() {
                        UsbToken::IN => {
                            regs.uep_ctrl(0).modify(|v| {
                                v.set_mask_t_res(EpTxResponse::NAK);
                            });
                            regs.int_fg().write(|v| v.set_transfer(true));
                        }
                        token => panic!("Token = {}", token.to_bits()),
                    }
                    Poll::Ready(true)
                } else {
                    Poll::Pending
                }
            } else {
                Poll::Pending
            };
            // see `data_out`
            let res = if res.is_pending() && control_aborted(regs) {
                Poll::Ready(false)
            } else {
                res
            };
            unsafe { T::Interrupt::enable() };
            res
        })
        .await
    }

    pub(crate) async fn reject(&mut self) {
        let regs = T::regs();
        regs.uep_ctrl(0).write(|v| {
            v.set_mask_r_res(EpRxResponse::STALL);
            v.set_mask_t_res(EpTxResponse::STALL);
        });
    }

    pub(crate) async fn accept_set_address(&mut self, addr: u8) {
        // USB 2.0 §9.4.6: the address changes only after the status stage completes.
        if self.accept().await {
            T::regs().dev_ad().write(|v| {
                v.set_mask_usb_addr(addr);
            });
        }
    }
}
