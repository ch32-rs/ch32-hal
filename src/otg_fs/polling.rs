//! Polled CH32X035 device controller for `usb-device`.
//! Supports control EP0 and dedicated interrupt or bulk endpoints.
//! EP4 shares EP0's DMA base and is not allocated.
//! Non-control endpoint numbers are allocated in one direction only.
//!
//! Provide a 48 MHz USB clock and call `UsbDevice::poll` continuously in the main loop.
//! The USB stack requires polling at least every 10 ms while connected.
//! The driver does not enable the USB interrupt or switch to a low-power mode on suspend.
//! Isochronous transfers, remote wakeup, and software-triggered bus reset are not supported.
//! The `usb-device` bus API has no endpoint-enable callback; non-control data toggles
//! are reset on bus reset and clear halt, not on a repeated SET_CONFIGURATION/SET_INTERFACE.
//!
//! Hardware reference: [CH32X035 reference manual](https://www.wch-ic.com/downloads/CH32X035RM_PDF.html), USBFS chapter.

use core::cell::RefCell;
use core::marker::PhantomData;
use core::sync::atomic::{fence, Ordering};

use critical_section::Mutex;
use usb_device::bus::{PollResult, UsbBus};
use usb_device::endpoint::{EndpointAddress, EndpointType};
use usb_device::{UsbDirection, UsbError};

use super::{
    regs, validate_dma_region, Config, EndpointDataBuffer, EpRxResponse, EpTxResponse, Instance, SealedInstance,
    UsbToken,
};
use crate::gpio::{Pin, Pull};
use crate::interrupt::typelevel::Interrupt;
use crate::peripheral::SealedRccPeripheral;
use crate::peripherals::USBFS;
use crate::Peri;

// CH32X035RM v2.0, §18.2.2: EP0 shares a 64-byte send/receive buffer;
// each enabled non-control direction uses its own 64-byte buffer.
const DMA_BUFFER_SIZE: usize = super::EP_MAX_PACKET_SIZE as usize;
const SETUP_PACKET_SIZE: usize = 8;

// CH32X035RM v2.0, §18.2.1.8, Table 18-2 (UEP4_1_MOD):
// EP4's buffers are addressed relative to UEP0_DMA, not an independent DMA register.
// See also the WCH SDK's ch32x035_usb.h (R8_UEP4_1_MOD).
const SHARED_DMA_EP: usize = 4;

#[derive(Clone, Copy)]
enum PendingEp0 {
    Setup,
    Out(usize),
}

impl PendingEp0 {
    fn len(self) -> usize {
        match self {
            Self::Setup => SETUP_PACKET_SIZE,
            Self::Out(len) => len,
        }
    }
}

/// Software state for the polled USB controller.
///
/// `NR_EP` counts DMA slots indexed by endpoint number, including EP0 and the unused EP4 slot when present.
struct State<const NR_EP: usize> {
    /// Start of the contiguous, statically allocated DMA buffer pool.
    dma_base: usize,
    /// An IN packet is armed in hardware, awaiting successful transmission.
    in_busy: [bool; NR_EP],
    in_toggle: [bool; NR_EP],
    out_toggle: [bool; NR_EP],
    /// A halt was cleared while a completed transaction was still pending.
    /// Account for that completion before restarting the toggle at DATA0.
    in_toggle_reset: [bool; NR_EP],
    out_toggle_reset: [bool; NR_EP],
    in_stall: [bool; NR_EP],
    out_stall: [bool; NR_EP],
    /// EP0 receive snapshot, separate from its shared IN/OUT DMA buffer.
    ep0_rx: [u8; DMA_BUFFER_SIZE],
    pending_ep0: Option<PendingEp0>,
    /// Length of an accepted OUT packet awaiting `read()`, excluding EP0.
    pending_out: [Option<usize>; NR_EP],
}

impl<const NR_EP: usize> State<NR_EP> {
    fn new(dma_base: usize) -> Self {
        Self {
            dma_base,
            in_busy: [false; NR_EP],
            in_toggle: [false; NR_EP],
            out_toggle: [false; NR_EP],
            in_toggle_reset: [false; NR_EP],
            out_toggle_reset: [false; NR_EP],
            in_stall: [false; NR_EP],
            out_stall: [false; NR_EP],
            ep0_rx: [0; DMA_BUFFER_SIZE],
            pending_ep0: None,
            pending_out: [None; NR_EP],
        }
    }

    /// Start of endpoint `ep`'s 64-byte DMA slot.
    ///
    /// The caller must use an endpoint number below `NR_EP`.
    /// Access through this pointer must respect DMA ownership of the slot.
    fn dma_ptr(&self, ep: usize) -> *mut u8 {
        (self.dma_base + ep * DMA_BUFFER_SIZE) as *mut u8
    }
}

/// A polled full-speed USB device bus for the CH32X035.
///
/// `NR_EP` is the number of DMA slots (1 to 8), indexed by endpoint number.
/// The controller's EP4 slot is reserved because its DMA base is shared with EP0.
pub struct Bus<'d, const NR_EP: usize = 3> {
    _owner: PhantomData<&'d mut USBFS>,
    state: Mutex<RefCell<State<NR_EP>>>,
    in_max: [u16; NR_EP],
    out_max: [u16; NR_EP],
    config: Config,
}

impl<'d, const NR_EP: usize> Bus<'d, NR_EP> {
    /// Create a USB device bus for a 3.3 V MCU supply.
    ///
    /// Uses [`Config::default()`] for the PHY output and D+ pull-up settings.
    pub fn new(
        usb: Peri<'d, USBFS>,
        dp: Peri<'d, impl Pin>,
        dm: Peri<'d, impl Pin>,
        buffers: &'static mut [EndpointDataBuffer<DMA_BUFFER_SIZE>; NR_EP],
    ) -> Self {
        Self::new_with_config(usb, dp, dm, buffers, Config::default())
    }

    /// Create a USB device bus with board-specific PHY settings.
    ///
    /// Each endpoint number reserves a 64-byte DMA buffer, including EP0 and
    /// the unused EP4 slot if `NR_EP` exceeds four.
    /// Buffers must remain valid even if the bus is forgotten.
    pub fn new_with_config(
        _usb: Peri<'d, USBFS>,
        dp: Peri<'d, impl Pin>,
        dm: Peri<'d, impl Pin>,
        buffers: &'static mut [EndpointDataBuffer<DMA_BUFFER_SIZE>; NR_EP],
        config: Config,
    ) -> Self {
        const { assert!(NR_EP >= 1 && NR_EP <= super::MAX_NR_EP) };
        <USBFS as Instance>::Interrupt::disable();
        USBFS::enable_and_reset();

        dp.set_as_input(Pull::Up);
        dm.set_as_input(Pull::None);

        let (base, size) = EndpointDataBuffer::slice_as_mut_ptr(buffers);
        validate_dma_region(base as usize, size);

        Self {
            _owner: PhantomData,
            state: Mutex::new(RefCell::new(State::new(base as usize))),
            in_max: [0; NR_EP],
            out_max: [0; NR_EP],
            config,
        }
    }

    fn with_state<R>(&self, f: impl FnOnce(&mut State<NR_EP>) -> R) -> R {
        critical_section::with(|cs| f(&mut self.state.borrow_ref_mut(cs)))
    }
}

impl<const NR_EP: usize> Drop for Bus<'_, NR_EP> {
    fn drop(&mut self) {
        let regs = USBFS::regs();
        regs::set_pull_up(regs, false);
        regs::reset_sie(regs);
        regs::clear_ctrl(regs);
    }
}

impl<const NR_EP: usize> UsbBus for Bus<'_, NR_EP> {
    fn alloc_ep(
        &mut self,
        dir: UsbDirection,
        addr: Option<EndpointAddress>,
        kind: EndpointType,
        max: u16,
        _interval: u8,
    ) -> usb_device::Result<EndpointAddress> {
        if max == 0 || max > DMA_BUFFER_SIZE as u16 {
            return Err(UsbError::EndpointOverflow);
        }

        // Each non-control endpoint has a single 64-byte DMA slot, so it can
        // be allocated for IN or OUT, but not both.
        let is_free =
            |ep: usize| ep != 0 && ep != SHARED_DMA_EP && ep < NR_EP && self.in_max[ep] == 0 && self.out_max[ep] == 0;

        let index = match (kind, addr) {
            (EndpointType::Control, Some(a)) if a.index() == 0 && a.direction() == dir => 0,
            (EndpointType::Interrupt | EndpointType::Bulk, Some(a)) if a.direction() == dir && is_free(a.index()) => {
                a.index()
            }
            (EndpointType::Interrupt | EndpointType::Bulk, None) => {
                (1..NR_EP).find(|&i| is_free(i)).ok_or(UsbError::EndpointOverflow)?
            }
            _ => return Err(UsbError::InvalidEndpoint),
        };

        let slot = match dir {
            UsbDirection::In => &mut self.in_max[index],
            UsbDirection::Out => &mut self.out_max[index],
        };
        if *slot != 0 {
            return Err(UsbError::InvalidEndpoint);
        }
        *slot = max;

        Ok(EndpointAddress::from_parts(index, dir))
    }

    fn enable(&mut self) {
        let regs = USBFS::regs();
        regs::reset_sie(regs);
        crate::internal::delay::block_for_us(10);
        regs::clear_ctrl(regs);

        crate::pac::AFIO.ctlr().modify(|w| {
            w.set_usb_phy_v33(self.config.usb_phy_v33);
            w.set_udp_pue(0);
            w.set_udm_pue(0);
            w.set_usb_ioen(true);
        });
        regs::save_pull_up(self.config.udp_pue);

        // CH32X035RM v2.0, §18.2.2: the controller sets interrupt flags
        // independently of interrupt enable, so the main loop can poll them.
        regs::enter_device_mode(regs);
        self.reset();
        regs::enable_port(regs);
        regs::set_pull_up(regs, true);
    }

    fn reset(&self) {
        self.with_state(|state| {
            *state = State::new(state.dma_base);
            let regs = USBFS::regs();
            regs::set_device_address(regs, 0);

            // Reset restores DATA0 and the configured DMA addresses.
            // OUT accepts packets immediately; IN waits for a write().
            for ep in (0..NR_EP).filter(|&ep| ep != SHARED_DMA_EP) {
                regs::set_ep_dma(regs, ep, state.dma_ptr(ep) as u32);
                regs::ep_tx_ctrl_write(regs, ep, false, EpTxResponse::NAK);
                regs::ep_rx_ctrl_write(
                    regs,
                    ep,
                    false,
                    if self.out_max[ep] != 0 {
                        EpRxResponse::ACK
                    } else {
                        EpRxResponse::NAK
                    },
                );

                if ep != 0 {
                    regs::ep_set_enabled(regs, ep, embassy_usb_driver::Direction::Out, self.out_max[ep] != 0);
                    regs::ep_set_enabled(regs, ep, embassy_usb_driver::Direction::In, self.in_max[ep] != 0);
                }
            }

            regs::clear_transfer(regs);
            regs::clear_bus_rst(regs);
        });
    }

    fn set_device_address(&self, addr: u8) {
        regs::set_device_address(USBFS::regs(), addr);
    }

    fn write(&self, addr: EndpointAddress, data: &[u8]) -> usb_device::Result<usize> {
        let ep = addr.index();
        if !addr.is_in() || ep >= NR_EP || self.in_max[ep] == 0 {
            return Err(UsbError::InvalidEndpoint);
        }
        if data.len() > usize::from(self.in_max[ep]) {
            return Err(UsbError::BufferOverflow);
        }

        self.with_state(|state| {
            let regs = USBFS::regs();
            // Do not reuse this DMA slot before poll() accounts for its completed transfer.
            // A transfer on another endpoint does not make this slot busy.
            let transfer_pending = regs::int_fg(regs).transfer && usize::from(regs::int_st(regs).ep) == ep;
            if state.in_busy[ep] || state.in_stall[ep] || transfer_pending {
                return Err(UsbError::WouldBlock);
            }

            // The endpoint stays NAK until the copy and length write are complete.
            for (i, b) in data.iter().copied().enumerate() {
                // SAFETY: ep and length were validated; the IN slot is not armed.
                unsafe { state.dma_ptr(ep).add(i).write_volatile(b) };
            }

            fence(Ordering::Release);
            state.in_busy[ep] = true;
            regs::set_ep_t_len(regs, ep, data.len() as u16);
            regs::ep_tx_ctrl_write(regs, ep, state.in_toggle[ep], EpTxResponse::ACK);

            Ok(data.len())
        })
    }

    fn read(&self, addr: EndpointAddress, data: &mut [u8]) -> usb_device::Result<usize> {
        let ep = addr.index();
        if addr.is_in() || ep >= NR_EP || self.out_max[ep] == 0 {
            return Err(UsbError::InvalidEndpoint);
        }

        self.with_state(|state| {
            let len = if ep == 0 {
                state.pending_ep0.map(PendingEp0::len)
            } else {
                state.pending_out[ep]
            }
            .ok_or(UsbError::WouldBlock)?;

            if len > data.len() {
                return Err(UsbError::BufferOverflow);
            }

            if ep == 0 {
                data[..len].copy_from_slice(&state.ep0_rx[..len]);
                state.pending_ep0 = None;
            } else {
                // OUT owns this buffer; the endpoint stays NAK or STALL until it is consumed.
                fence(Ordering::Acquire);
                for (i, byte) in data[..len].iter_mut().enumerate() {
                    // SAFETY: the accepted packet fits this slot and the endpoint is NAK or STALL.
                    *byte = unsafe { state.dma_ptr(ep).add(i).read_volatile() };
                }
                state.pending_out[ep] = None;
            }

            // Reading a packet does not clear a halt.
            let response = if state.out_stall[ep] {
                EpRxResponse::STALL
            } else {
                EpRxResponse::ACK
            };
            regs::ep_rx_ctrl_write(USBFS::regs(), ep, state.out_toggle[ep], response);

            Ok(len)
        })
    }

    fn set_stalled(&self, addr: EndpointAddress, stalled: bool) {
        let ep = addr.index();
        if ep >= NR_EP || ep == SHARED_DMA_EP {
            return;
        }

        self.with_state(|state| {
            let regs = USBFS::regs();

            if addr.is_in() {
                if self.in_max[ep] == 0 {
                    return;
                }

                state.in_stall[ep] = stalled;
                if stalled {
                    // A control stall aborts the current control transfer.
                    // Other endpoints keep their armed packets until the halt is cleared.
                    if ep == 0 {
                        state.in_busy[ep] = false;
                    }
                    regs::ep_tx_ctrl_set_res(regs, ep, EpTxResponse::STALL);
                    return;
                }

                if ep != 0 {
                    // Clearing a non-control halt restarts at DATA0 (USB 2.0 §9.4.5).
                    // Stop new transactions before checking for a previous completion.
                    regs::ep_tx_ctrl_set_res(regs, ep, EpTxResponse::NAK);
                    if super::transaction_pending(regs, ep, embassy_usb_driver::Direction::In) && state.in_busy[ep] {
                        state.in_toggle_reset[ep] = true;
                        return;
                    }
                    state.in_toggle[ep] = false;
                    state.in_toggle_reset[ep] = false;
                }

                let response = if state.in_busy[ep] {
                    EpTxResponse::ACK
                } else {
                    EpTxResponse::NAK
                };
                regs::ep_tx_ctrl_write(regs, ep, state.in_toggle[ep], response);
            } else if self.out_max[ep] != 0 {
                state.out_stall[ep] = stalled;
                if stalled {
                    if ep == 0 {
                        state.pending_ep0 = None;
                    }
                    regs::ep_rx_ctrl_set_res(regs, ep, EpRxResponse::STALL);
                    return;
                }

                if ep != 0 {
                    regs::ep_rx_ctrl_set_res(regs, ep, EpRxResponse::NAK);
                    if super::transaction_pending(regs, ep, embassy_usb_driver::Direction::Out) {
                        state.out_toggle_reset[ep] = true;
                        return;
                    }
                    state.out_toggle[ep] = false;
                    state.out_toggle_reset[ep] = false;
                }

                // Preserve an accepted OUT packet across a halt.
                // Do not accept another until read() consumes it.
                let pending = if ep == 0 {
                    state.pending_ep0.is_some()
                } else {
                    state.pending_out[ep].is_some()
                };
                let response = if pending { EpRxResponse::NAK } else { EpRxResponse::ACK };
                regs::ep_rx_ctrl_write(regs, ep, state.out_toggle[ep], response);
            }
        });
    }

    fn is_stalled(&self, addr: EndpointAddress) -> bool {
        self.with_state(|state| {
            if addr.is_in() {
                state.in_stall.get(addr.index()).copied().unwrap_or(false)
            } else {
                state.out_stall.get(addr.index()).copied().unwrap_or(false)
            }
        })
    }

    // The controller remains clocked while the host suspends or resumes.
    fn suspend(&self) {}
    fn resume(&self) {}

    fn poll(&self) -> PollResult {
        self.with_state(|state| {
            let regs = USBFS::regs();
            let flags = regs::int_fg(regs);

            if flags.fifo_ov {
                regs::clear_fifo_ov(regs);
            }
            if flags.hst_sof {
                regs::clear_hst_sof(regs);
            }

            // Reset takes precedence because any earlier transfer is now stale.
            // usb-device calls reset(), which clears the reset and transfer flags.
            if flags.bus_rst {
                return PollResult::Reset;
            }

            let mut ep_in_complete = 0;
            if flags.transfer {
                let status = regs::int_st(regs);
                let ep = usize::from(status.ep);
                match status.token {
                    UsbToken::SETUP => {
                        // The WCH SDK dispatches SETUP by token alone, unlike IN/OUT.
                        // All control SETUP packets are delivered through EP0's DMA slot.
                        // SETUP aborts any previous control transfer and starts
                        // the next data/status stage at DATA1.
                        regs::ep_tx_ctrl_write(regs, 0, true, EpTxResponse::NAK);
                        regs::ep_rx_ctrl_write(regs, 0, true, EpRxResponse::NAK);
                        state.in_busy[0] = false;
                        state.in_stall[0] = false;
                        state.out_stall[0] = false;
                        state.in_toggle[0] = true;
                        state.out_toggle[0] = true;

                        // Snapshot the SETUP packet before allowing another
                        // transaction to reuse EP0's shared IN/OUT DMA slot.
                        fence(Ordering::Acquire);
                        for i in 0..SETUP_PACKET_SIZE {
                            // SAFETY: the completed SETUP occupies 8 bytes of EP0's slot.
                            state.ep0_rx[i] = unsafe { state.dma_ptr(0).add(i).read_volatile() };
                        }
                        state.pending_ep0 = Some(PendingEp0::Setup);
                    }
                    UsbToken::OUT if ep == 0 && status.tog_ok && !state.out_stall[0] => {
                        // As with SETUP, preserve the bytes before EP0 DMA is reused.
                        let len = usize::from(regs::rx_len(regs)).min(DMA_BUFFER_SIZE);
                        regs::ep_rx_ctrl_set_res(regs, 0, EpRxResponse::NAK);
                        state.out_toggle[0] = !state.out_toggle[0];

                        fence(Ordering::Acquire);
                        for i in 0..len {
                            // SAFETY: len is bounded by the completed EP0 DMA slot.
                            state.ep0_rx[i] = unsafe { state.dma_ptr(0).add(i).read_volatile() };
                        }
                        state.pending_ep0 = Some(PendingEp0::Out(len));
                    }
                    UsbToken::OUT if ep != 0 && ep < NR_EP && self.out_max[ep] != 0 && status.tog_ok => {
                        // Leave the completed packet in its dedicated DMA slot.
                        // Preserve STALL, otherwise NAK until read() consumes it.
                        let response = if state.out_stall[ep] {
                            EpRxResponse::STALL
                        } else {
                            EpRxResponse::NAK
                        };
                        state.out_toggle[ep] = if state.out_toggle_reset[ep] {
                            false
                        } else {
                            !state.out_toggle[ep]
                        };
                        state.out_toggle_reset[ep] = false;
                        regs::ep_rx_ctrl_write(regs, ep, state.out_toggle[ep], response);
                        state.pending_out[ep] = Some(usize::from(regs::rx_len(regs)).min(DMA_BUFFER_SIZE));
                    }
                    UsbToken::IN if ep < NR_EP && state.in_busy[ep] => {
                        // Account for the completed packet even if the host has since halted the endpoint.
                        let response = if state.in_stall[ep] {
                            EpTxResponse::STALL
                        } else {
                            EpTxResponse::NAK
                        };
                        state.in_busy[ep] = false;
                        state.in_toggle[ep] = if state.in_toggle_reset[ep] {
                            false
                        } else {
                            !state.in_toggle[ep]
                        };
                        state.in_toggle_reset[ep] = false;
                        regs::ep_tx_ctrl_write(regs, ep, state.in_toggle[ep], response);
                        ep_in_complete = 1 << ep;
                    }
                    // A retransmitted OUT packet with a nonmatching data toggle
                    // must not advance the expected toggle or replace pending data.
                    _ => {}
                }

                // CH32X035RM v2.0, §18.2.1.1: INT_BUSY holds off new transactions while TRANSFER is set.
                // Release it only after recording the event and updating endpoint responses.
                regs::clear_transfer(regs);
            }

            // Report unread OUT/SETUP data on every poll until read() consumes it.
            // An IN completion is reported only once.
            let ep_out = state.pending_out.iter().enumerate().fold(
                u16::from(matches!(state.pending_ep0, Some(PendingEp0::Out(_)))),
                |bits, (ep, pending)| bits | (u16::from(pending.is_some()) << ep),
            );
            if state.pending_ep0.is_some() || ep_out != 0 || ep_in_complete != 0 {
                PollResult::Data {
                    ep_out,
                    ep_in_complete,
                    ep_setup: u16::from(matches!(state.pending_ep0, Some(PendingEp0::Setup))),
                }
            } else if flags.suspend {
                // The suspend flag signals either transition; MIS_ST gives the current state.
                regs::clear_suspend(regs);
                if regs::is_suspended(regs) {
                    PollResult::Suspend
                } else {
                    PollResult::Resume
                }
            } else {
                PollResult::None
            }
        })
    }
}
