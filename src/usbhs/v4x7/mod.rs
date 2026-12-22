//! CH32V407/CH32V467 and CH32H417 USBHS device driver for Embassy.
//!
//! The H4 block keeps the V4x7 register layout, so one driver covers both.
//! Endpoints 1–7 support independent IN and OUT allocations. A pair shares its
//! maximum packet length register and therefore must use the same packet size.
//! Endpoint memory stays borrowed for the lifetime of the bus and endpoints;
//! DMA never accesses a caller's temporary read/write slice. Canceling an IN
//! write may leave its owned packet queued until the host consumes it or the
//! endpoint is disabled. A subsequent write drains that packet before reuse.
//! Bulk OUT uses one pending packet per endpoint and stays at NAK until the
//! consumer requests another packet. The DMA buffer is copied directly into
//! the caller's read buffer; there is no additional IRQ copy or backup buffer.
//!
//! Configure the shared 480 MHz USBHS PLL through RCC before constructing the
//! driver. Full speed is the default. High-speed descriptors and full-speed
//! fallback must be handled by the USB stack/application. No VBUS input is
//! sampled: the bus reports power available and cannot report cable removal.

use core::cell::RefCell;
use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::{fence, Ordering};
use core::task::Poll;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::waitqueue::AtomicWaker;
use embassy_usb_driver::{
    Direction, EndpointAddress, EndpointAllocError, EndpointDisabledError, EndpointError, EndpointInfo,
    EndpointInterval, EndpointType, Event, Unsupported,
};

use crate::gpio::AnyPin;
#[cfg(not(usbhs_h4))]
use crate::gpio::{Pull, SealedPin};
use crate::interrupt::typelevel::Interrupt;
use crate::{interrupt, pac, peripherals, Peri, RccPeripheral};

mod control;
mod endpoint;
mod regs;

use control::ControlPipe;
pub use embassy_usb_driver::Speed;
pub use endpoint::Endpoint;
use regs::Registers;

/// Common and device-mode registers share one base. V4x7 names the block
/// `Usb`, H4 names it `Usbhs`; the layout is identical.
#[cfg(usbhs_v4x7)]
type UsbRegs = pac::usbhs::Usb;
#[cfg(usbhs_h4)]
type UsbRegs = pac::usbhs::Usbhs;

const ENDPOINTS: usize = 8;
const SLOTS: usize = ENDPOINTS * 2;
const NAK: u8 = 0;
const STALL: u8 = 1;
const ACK: u8 = 2;
const DONE: u8 = 0x80;
const PRESERVE_FLAGS: u8 = 0xc0;
const RESET: u8 = 1;
const SUSPEND: u8 = 2;
const RESUME: u8 = 4;
const POWER: u8 = 8;
const INTERRUPTS: u8 = 0xd7;
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Config {
    pub speed: Speed,
}

impl Default for Config {
    fn default() -> Self {
        Self { speed: Speed::Full }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    ClockNotReady,
    UnsupportedSpeed,
    InvalidMemory,
    BufferTooSmall,
}

#[derive(Clone, Copy)]
struct Buffer {
    address: usize,
    size: u16,
}

impl Buffer {
    unsafe fn read(self, target: &mut [u8]) {
        fence(Ordering::Acquire);
        core::ptr::copy_nonoverlapping(self.address as *const u8, target.as_mut_ptr(), target.len());
    }

    unsafe fn write(self, source: &[u8]) {
        core::ptr::copy_nonoverlapping(source.as_ptr(), self.address as *mut u8, source.len());
        fence(Ordering::Release);
    }
}

#[derive(Clone, Copy)]
struct EndpointConfig {
    info: EndpointInfo,
    buffer: Buffer,
}

#[derive(Clone, Copy)]
struct EndpointState {
    config: Option<EndpointConfig>,
    enabled: bool,
    stalled: bool,
    generation: u32,
    rx_ready: bool,
    rx_length: u16,
    tx_busy: bool,
    tx_done: bool,
    overflow: bool,
}

impl EndpointState {
    const fn new() -> Self {
        Self {
            config: None,
            enabled: false,
            stalled: false,
            generation: 0,
            rx_ready: false,
            rx_length: 0,
            tx_busy: false,
            tx_done: false,
            overflow: false,
        }
    }

    fn invalidate(&mut self) {
        let config = self.config;
        let generation = self.generation.wrapping_add(1);
        *self = Self::new();
        self.config = config;
        self.generation = generation;
    }
}

pub(super) struct Inner {
    endpoints: [EndpointState; SLOTS],
    powered: bool,
    suspended: bool,
    /// A suspend ended the control transfer in progress. A resume leaves it set, the next SETUP
    /// clears it.
    control_suspended: bool,
    /// The bus negotiated full speed at the last reset. Until the first reset, endpoints use the
    /// size they were allocated with.
    full_speed: bool,
    events: u8,
    setup: Option<[u8; 8]>,
}

impl Inner {
    const fn new() -> Self {
        Self {
            endpoints: [EndpointState::new(); SLOTS],
            powered: false,
            suspended: false,
            control_suspended: false,
            full_speed: false,
            events: 0,
            setup: None,
        }
    }

    /// The max packet size an endpoint uses right now: `full_speed_max_packet_size` after a reset
    /// that negotiated full speed, `max_packet_size` otherwise.
    fn packet_size(&self, info: &EndpointInfo) -> u16 {
        if self.full_speed {
            info.full_speed_max_packet_size
        } else {
            info.max_packet_size
        }
    }
}

struct State {
    inner: Mutex<CriticalSectionRawMutex, RefCell<Inner>>,
    bus_waker: AtomicWaker,
    endpoint_wakers: [AtomicWaker; SLOTS],
}

impl State {
    const fn new() -> Self {
        Self {
            inner: Mutex::new(RefCell::new(Inner::new())),
            bus_waker: AtomicWaker::new(),
            endpoint_wakers: [const { AtomicWaker::new() }; SLOTS],
        }
    }
}

fn slot(index: usize, incoming: bool) -> usize {
    index * 2 + incoming as usize
}

fn packet_size_valid(speed: Speed, kind: EndpointType, size: u16, interval: EndpointInterval) -> bool {
    let interval = match speed {
        Speed::High => interval.high_speed_b_interval(kind),
        _ => interval.full_speed_b_interval(kind),
    };
    match (speed, kind) {
        (Speed::Full, EndpointType::Bulk) => matches!(size, 8 | 16 | 32 | 64),
        (Speed::High, EndpointType::Bulk) => size == 512,
        (Speed::Full, EndpointType::Interrupt) => (1..=64).contains(&size) && interval != 0,
        (Speed::High, EndpointType::Interrupt) => (1..=1024).contains(&size) && (1..=16).contains(&interval),
        (Speed::Full, EndpointType::Isochronous) => (1..=1023).contains(&size) && (1..=16).contains(&interval),
        (Speed::High, EndpointType::Isochronous) => (1..=1024).contains(&size) && (1..=16).contains(&interval),
        _ => false,
    }
}

#[cfg(target_arch = "riscv32")]
fn memory_valid(address: usize, length: usize) -> bool {
    #[cfg(usbhs_h4)]
    let valid = {
        // The USBHS DMA address registers keep bits 23:0 and the engine adds
        // `0x2000_0000` on its own (RM §25.2.1.22–25.2.1.24), so a buffer must
        // lie in the first 16 MB of the memory region. All three H4 RAM blocks
        // — ITCM at `0x200A_0000`, DTCM at `0x200C_0000`, shared SRAM at
        // `0x2010_0000` — do.
        const RAM_START: usize = 0x200A_0000;
        const WINDOW_END: usize = 0x2100_0000;
        address >= RAM_START && address.checked_add(length).is_some_and(|end| end <= WINDOW_END)
    };
    #[cfg(not(usbhs_h4))]
    let valid = {
        // V2/V3 can trade flash for RAM through `RAM_CODE_MOD`; the USB DMA
        // can only reach the configured amount.
        let ram_size = if pac::FLASH.obr().read().ram_code_mod().to_bits() == 0 {
            200 * 1024
        } else {
            136 * 1024
        };
        address >= 0x2000_0000
            && address
                .checked_add(length)
                .is_some_and(|end| end <= 0x2000_0000 + ram_size)
    };
    valid
}

pub struct Driver<'d, T: Instance> {
    peri: Peri<'d, T>,
    dp: Peri<'d, AnyPin>,
    dm: Peri<'d, AnyPin>,
    config: Config,
    memory: usize,
    capacity: usize,
    used: usize,
    endpoints: [Option<EndpointConfig>; SLOTS],
    _memory: PhantomData<&'d mut [u8]>,
}

impl<'d, T: Instance> Driver<'d, T> {
    pub fn new(
        peri: Peri<'d, T>,
        dp: Peri<'d, impl DpPin<T>>,
        dm: Peri<'d, impl DmPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        endpoint_memory: &'d mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        if config.speed == Speed::Low {
            return Err(Error::UnsupportedSpeed);
        }
        if !pac::RCC.ctlr().read().usbhs_pllrdy() {
            return Err(Error::ClockNotReady);
        }
        let address = endpoint_memory.as_mut_ptr() as usize;
        #[cfg(target_arch = "riscv32")]
        {
            if !memory_valid(address, endpoint_memory.len()) {
                return Err(Error::InvalidMemory);
            }
        }
        let aligned = address.checked_add(3).ok_or(Error::InvalidMemory)? & !3;
        let capacity = endpoint_memory
            .len()
            .checked_sub(aligned - address)
            .ok_or(Error::BufferTooSmall)?;
        if capacity < 64 {
            return Err(Error::BufferTooSmall);
        }
        Ok(Self {
            peri,
            dp: dp.into(),
            dm: dm.into(),
            config,
            memory: aligned,
            capacity,
            used: 64,
            endpoints: [None; SLOTS],
            _memory: PhantomData,
        })
    }

    fn allocate<const IN: bool>(
        &mut self,
        ep_type: EndpointType,
        requested: Option<EndpointAddress>,
        max_packet_size: u16,
        full_speed_max_packet_size: u16,
        interval: EndpointInterval,
    ) -> Result<Endpoint<'d, T, IN>, EndpointAllocError> {
        if !packet_size_valid(self.config.speed, ep_type, max_packet_size, interval) {
            return Err(EndpointAllocError);
        }
        // The full-speed size must be valid at full speed; a full-speed-only device has none.
        if self.config.speed == Speed::High
            && !packet_size_valid(Speed::Full, ep_type, full_speed_max_packet_size, interval)
        {
            return Err(EndpointAllocError);
        }
        let direction = if IN { Direction::In } else { Direction::Out };
        if requested.is_some_and(|address| address.direction() != direction) {
            return Err(EndpointAllocError);
        }
        let index = (1..ENDPOINTS)
            .find(|index| {
                requested.is_none_or(|address| address.index() == *index)
                    && self.endpoints[slot(*index, IN)].is_none()
                    && self.endpoints[slot(*index, !IN)]
                        .is_none_or(|other| other.info.max_packet_size == max_packet_size)
            })
            .ok_or(EndpointAllocError)?;
        let start = (self.used + 3) & !3;
        // Packet memory is sized for the larger of the two speeds.
        let buffer_size = if self.config.speed == Speed::High {
            max_packet_size.max(full_speed_max_packet_size)
        } else {
            max_packet_size
        };
        let end = start.checked_add(usize::from(buffer_size)).ok_or(EndpointAllocError)?;
        if end > self.capacity {
            return Err(EndpointAllocError);
        }
        let mut info = EndpointInfo::new(
            EndpointAddress::from_parts(index, direction),
            ep_type,
            max_packet_size,
            interval,
        );
        if self.config.speed == Speed::High {
            info.full_speed_max_packet_size = full_speed_max_packet_size;
        }
        self.endpoints[slot(index, IN)] = Some(EndpointConfig {
            info,
            buffer: Buffer {
                address: self.memory + start,
                size: buffer_size,
            },
        });
        self.used = end;
        Ok(Endpoint::new(info))
    }
}

impl<'d, T: Instance> embassy_usb_driver::Driver<'d> for Driver<'d, T> {
    type EndpointOut = Endpoint<'d, T, false>;
    type EndpointIn = Endpoint<'d, T, true>;
    type Bus = Bus<'d, T>;

    fn max_speed(&self) -> Speed {
        self.config.speed
    }

    fn alloc_endpoint_out(
        &mut self,
        config: &embassy_usb_driver::EndpointConfig,
    ) -> Result<Self::EndpointOut, EndpointAllocError> {
        self.allocate(
            config.ep_type,
            config.addr,
            config.max_packet_size,
            config.full_speed_max_packet_size,
            config.interval,
        )
    }

    fn alloc_endpoint_in(
        &mut self,
        config: &embassy_usb_driver::EndpointConfig,
    ) -> Result<Self::EndpointIn, EndpointAllocError> {
        self.allocate(
            config.ep_type,
            config.addr,
            config.max_packet_size,
            config.full_speed_max_packet_size,
            config.interval,
        )
    }

    fn start(mut self, control_max_packet_size: u16) -> Self::Bus {
        assert!(
            matches!(control_max_packet_size, 8 | 16 | 32 | 64)
                && (self.config.speed != Speed::High || control_max_packet_size == 64)
        );
        for incoming in [false, true] {
            self.endpoints[slot(0, incoming)] = Some(EndpointConfig {
                info: EndpointInfo::new(
                    EndpointAddress::from_parts(0, if incoming { Direction::In } else { Direction::Out }),
                    EndpointType::Control,
                    control_max_packet_size,
                    EndpointInterval::NONE,
                ),
                buffer: Buffer {
                    address: self.memory,
                    size: 64,
                },
            });
        }
        T::state().inner.lock(|inner| {
            let mut inner = inner.borrow_mut();
            for (state, config) in inner.endpoints.iter_mut().zip(self.endpoints) {
                state.invalidate();
                state.config = config;
            }
            inner.powered = false;
            inner.events = POWER;
            inner.setup = None;
        });
        Bus {
            _peri: self.peri,
            dp: self.dp,
            dm: self.dm,
            config: self.config,
            control: ControlPipe::new(control_max_packet_size),
            reset_frame: None,
            _memory: PhantomData,
        }
    }
}

pub struct Bus<'d, T: Instance> {
    _peri: Peri<'d, T>,
    // Held for ownership only on H4, where the pins connect to the internal
    // PHY without any GPIO configuration.
    #[cfg_attr(usbhs_h4, allow(dead_code))]
    dp: Peri<'d, AnyPin>,
    #[cfg_attr(usbhs_h4, allow(dead_code))]
    dm: Peri<'d, AnyPin>,
    config: Config,
    control: ControlPipe<'d, T>,
    /// The frame number when a bus reset was reported by the interrupt, until the next SOF.
    reset_frame: Option<u16>,
    _memory: PhantomData<&'d mut [u8]>,
}

impl<T: Instance> Bus<'_, T> {
    fn power_on(&mut self) {
        assert!(pac::RCC.ctlr().read().usbhs_pllrdy(), "USBHS PLL is not ready");
        critical_section::with(|_| {
            T::state().inner.lock(|inner| {
                let mut inner = inner.borrow_mut();
                if inner.powered {
                    return;
                }
                T::set_utmi(true);
                T::enable_and_reset();
                // On H4 the muxed USB pins connect to the internal 480 MHz PHY
                // as soon as the block is clocked (RM table 9-11), so they must
                // be left alone. V4x7 drives them from the UTMI PHY and needs
                // them released to the function.
                #[cfg(not(usbhs_h4))]
                {
                    self.dp.set_as_input(Pull::None);
                    self.dm.set_as_input(Pull::None);
                }
                let regs = Registers(T::REGS);
                T::REGS.usb_ctrl().write_value(pac::usbhs::regs::UsbCtrl(9));
                regs.initialize();
                for index in 0..ENDPOINTS {
                    for incoming in [false, true] {
                        if let Some(config) = inner.endpoints[slot(index, incoming)].config {
                            regs.dma(index, incoming).write_value(config.buffer.address as u32);
                            regs.max_length(index)
                                .write_value(u32::from(inner.packet_size(&config.info)));
                            if config.info.ep_type == EndpointType::Isochronous {
                                regs.iso(incoming).modify(|value| *value |= 1 << index);
                            }
                        }
                    }
                }
                T::REGS
                    .usb_base_mode()
                    .write(|reg| reg.set_ud_speed_type(if self.config.speed == Speed::High { 1 } else { 0 }));
                inner.powered = true;
                inner.suspended = false;
                reset_endpoints::<T>(&mut inner);
                T::REGS.usb_int_fg().write_value(pac::usbhs::regs::UsbIntFg(0xef));
                T::REGS.usb_int_en().write_value(pac::usbhs::regs::UsbIntEn(INTERRUPTS));
                fence(Ordering::SeqCst);
                T::REGS.usb_ctrl().write_value(pac::usbhs::regs::UsbCtrl(0x38));
                T::Interrupt::unpend();
                unsafe { T::Interrupt::enable() };
            });
        });
        wake_all::<T>();
    }

    fn power_off(&mut self) {
        self.reset_frame = None;
        critical_section::with(|_| {
            T::state().inner.lock(|inner| {
                let mut inner = inner.borrow_mut();
                if inner.powered {
                    T::REGS.usb_int_en().write_value(pac::usbhs::regs::UsbIntEn(0));
                    T::REGS.usb_ctrl().write_value(pac::usbhs::regs::UsbCtrl(3));
                    T::Interrupt::disable();
                    T::Interrupt::unpend();
                    T::disable();
                    T::set_utmi(false);
                    #[cfg(not(usbhs_h4))]
                    {
                        self.dp.set_as_disconnected();
                        self.dm.set_as_disconnected();
                    }
                }
                inner.powered = false;
                inner.suspended = false;
                inner.setup = None;
                for endpoint in &mut inner.endpoints {
                    endpoint.invalidate();
                }
            });
        });
        wake_all::<T>();
    }
}

impl<T: Instance> Drop for Bus<'_, T> {
    fn drop(&mut self) {
        self.power_off();
    }
}

/// The outcome of checking the pending bus events in `Bus::poll`.
enum BusState {
    Event(Event),
    /// A bus reset is pending until the next SOF.
    WaitingForSof,
    Idle,
}

impl<T: Instance> embassy_usb_driver::Bus for Bus<'_, T> {
    async fn enable(&mut self) {
        self.power_on();
    }

    async fn disable(&mut self) {
        self.power_off();
    }

    async fn poll(&mut self) -> Event {
        poll_fn(|context| {
            T::state().bus_waker.register(context.waker());
            let state = T::state().inner.lock(|inner| {
                let mut inner = inner.borrow_mut();
                if inner.events & POWER != 0 {
                    inner.events &= !POWER;
                    return BusState::Event(Event::PowerDetected);
                }
                if inner.events & RESET != 0 {
                    let speed = if self.config.speed == Speed::High {
                        // The negotiated speed is known from the first SOF after the reset, which
                        // raises no interrupt: wait for the frame number to change. A host that
                        // stops signalling sends no SOF: the suspend ends the wait.
                        let frame = T::REGS.usb_fram_no().read().0;
                        match self.reset_frame {
                            Some(start) if start != frame || inner.suspended => {}
                            _ => {
                                self.reset_frame.get_or_insert(frame);
                                context.waker().wake_by_ref();
                                return BusState::WaitingForSof;
                            }
                        }
                        self.reset_frame = None;
                        if T::REGS.usb_mis_st().read().udms_hs_mod() {
                            Speed::High
                        } else {
                            Speed::Full
                        }
                    } else {
                        Speed::Full
                    };
                    inner.events &= !RESET;
                    // The endpoints' packet size follows the negotiated speed: full_speed_max_packet_size
                    // at full speed, max_packet_size at high speed (embassy-usb-driver 0.3 contract).
                    let full_speed = speed == Speed::Full;
                    if inner.full_speed != full_speed {
                        inner.full_speed = full_speed;
                        for index in 1..ENDPOINTS {
                            for incoming in [false, true] {
                                if let Some(config) = inner.endpoints[slot(index, incoming)].config {
                                    Registers(T::REGS)
                                        .max_length(index)
                                        .write_value(u32::from(inner.packet_size(&config.info)));
                                }
                            }
                        }
                    }
                    return BusState::Event(Event::Reset(speed));
                }
                for (flag, event) in [(SUSPEND, Event::Suspend), (RESUME, Event::Resume)] {
                    if inner.events & flag != 0 {
                        inner.events &= !flag;
                        return BusState::Event(event);
                    }
                }
                BusState::Idle
            });
            match state {
                BusState::Event(event) => Poll::Ready(event),
                // A bus event goes first: it makes a SETUP received before it stale.
                BusState::WaitingForSof => Poll::Pending,
                BusState::Idle => self.control.poll_setup(context).map(Event::Setup),
            }
        })
        .await
    }

    fn control_max_packet_size(&self) -> usize {
        self.control.max_packet_size()
    }

    async fn control_data_out(&mut self, buffer: &mut [u8]) -> Result<usize, EndpointError> {
        self.control.data_out_transfer(buffer).await
    }

    async fn control_data_in(&mut self, data: &[u8], needs_zlp: bool) -> Result<(), EndpointDisabledError> {
        self.control.data_in_transfer(data, needs_zlp).await
    }

    async fn control_accept(&mut self) {
        self.control.accept().await
    }

    async fn control_reject(&mut self) {
        self.control.reject().await
    }

    async fn control_accept_set_address(&mut self, address: u8) {
        self.control.accept_set_address(address).await
    }

    async fn endpoint_set_enabled(&mut self, address: EndpointAddress, enabled: bool) {
        change_endpoint::<T>(address, enabled, false);
    }

    fn endpoint_is_enabled(&mut self, address: EndpointAddress) -> bool {
        is_endpoint_enabled::<T>(address)
    }

    async fn endpoint_set_stalled(&mut self, address: EndpointAddress, stalled: bool) {
        set_endpoint_stalled::<T>(address, stalled);
    }

    fn endpoint_is_stalled(&mut self, address: EndpointAddress) -> bool {
        is_endpoint_stalled::<T>(address)
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        #[cfg(feature = "embassy")]
        {
            embassy_time::Timer::after_millis(5).await;
            T::state().inner.lock(|inner| {
                let inner = inner.borrow();
                if !inner.powered || !inner.suspended {
                    return Err(Unsupported);
                }
                T::REGS.usb_wake_ctrl().write(|reg| reg.set_ud_remote_wkup(true));
                Ok(())
            })
        }
        #[cfg(not(feature = "embassy"))]
        Err(Unsupported)
    }
}

/// Sets or clears the STALL handshake of an endpoint, for the bus and the
/// endpoint alike.
fn set_endpoint_stalled<T: Instance>(address: EndpointAddress, stalled: bool) {
    let index = address.index();
    if index >= ENDPOINTS {
        return;
    }
    let incoming = address.is_in();
    T::state().inner.lock(|inner| {
        let mut inner = inner.borrow_mut();
        if !inner.powered {
            return;
        }
        let endpoint = &mut inner.endpoints[slot(index, incoming)];
        if endpoint.config.is_none() || !endpoint.enabled {
            return;
        }
        endpoint.generation = endpoint.generation.wrapping_add(1);
        endpoint.stalled = stalled;
        endpoint.rx_ready = false;
        endpoint.tx_busy = false;
        endpoint.tx_done = false;
        endpoint.overflow = false;
        let regs = Registers(T::REGS);
        let auto = !incoming && endpoint.config.is_some_and(|c| c.info.ep_type == EndpointType::Bulk);
        if auto {
            // Reset the expected PID with automatic toggling temporarily disabled.
            regs.control(index, false).write_value(NAK);
            regs.rx_auto_toggle().modify(|mask| *mask &= !(1 << index));
            regs.control(index, false).write_value(NAK);
            regs.rx_auto_toggle().modify(|mask| *mask |= 1 << index);
        }
        regs.control(index, incoming).write_value(if stalled {
            STALL
        } else if incoming {
            NAK
        } else {
            ACK
        });
    });
    T::state().endpoint_wakers[slot(index, incoming)].wake();
}

/// The max packet size an endpoint uses at the negotiated speed.
pub(super) fn packet_size_of<T: Instance>(address: EndpointAddress) -> usize {
    let index = address.index();
    if index >= ENDPOINTS {
        return 0;
    }
    T::state().inner.lock(|inner| {
        let inner = inner.borrow();
        inner.endpoints[slot(index, address.is_in())]
            .config
            .map(|config| usize::from(inner.packet_size(&config.info)))
            .unwrap_or(0)
    })
}

fn is_endpoint_enabled<T: Instance>(address: EndpointAddress) -> bool {
    address.index() < ENDPOINTS
        && T::state().inner.lock(|inner| {
            let inner = inner.borrow();
            inner.powered && inner.endpoints[slot(address.index(), address.is_in())].enabled
        })
}

fn is_endpoint_stalled<T: Instance>(address: EndpointAddress) -> bool {
    address.index() < ENDPOINTS
        && T::state()
            .inner
            .lock(|inner| inner.borrow().endpoints[slot(address.index(), address.is_in())].stalled)
}

fn change_endpoint<T: Instance>(address: EndpointAddress, enabled: bool, stalled: bool) {
    let index = address.index();
    if index >= ENDPOINTS || index == 0 {
        return;
    }
    let incoming = address.is_in();
    T::state().inner.lock(|inner| {
        let mut inner = inner.borrow_mut();
        if !inner.powered {
            return;
        }
        let endpoint = &mut inner.endpoints[slot(index, incoming)];
        if endpoint.config.is_none() {
            return;
        }
        let regs = Registers(T::REGS);
        regs.enables(incoming).modify(|value| *value &= !(1 << index));
        if !incoming {
            // In manual mode the PID stays writable while the endpoint is disabled.
            regs.rx_auto_toggle().modify(|mask| *mask &= !(1 << index));
        }
        endpoint.invalidate();
        endpoint.enabled = enabled;
        endpoint.stalled = stalled;
        regs.control(index, incoming)
            .write_value(if !enabled || incoming { NAK } else { ACK });
        if enabled {
            if !incoming && endpoint.config.is_some_and(|c| c.info.ep_type == EndpointType::Bulk) {
                regs.rx_auto_toggle().modify(|mask| *mask |= 1 << index);
            }
            regs.enables(incoming).modify(|value| *value |= 1 << index);
        }
    });
    T::state().endpoint_wakers[slot(index, incoming)].wake();
}

fn reset_endpoints<T: Instance>(inner: &mut Inner) {
    let regs = Registers(T::REGS);
    regs.enables(true).write_value(1);
    regs.enables(false).write_value(1);
    regs.rx_auto_toggle().write_value(0);
    T::REGS.usb_dev_ad().write_value(pac::usbhs::regs::UsbDevAd(0));
    inner.setup = None;
    inner.suspended = false;
    for index in 0..ENDPOINTS {
        for incoming in [false, true] {
            let endpoint = &mut inner.endpoints[slot(index, incoming)];
            endpoint.invalidate();
            endpoint.enabled = index == 0;
            regs.control(index, incoming)
                .write_value(if index == 0 && !incoming { ACK } else { NAK });
        }
        regs.tx_length(index).write_value(0);
    }
}

fn wake_all<T: Instance>() {
    T::state().bus_waker.wake();
    for waker in &T::state().endpoint_wakers {
        waker.wake();
    }
}

pub struct InterruptHandler<T: Instance>(PhantomData<T>);

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let mut wake = 0u16;
        let mut bus = false;
        T::state().inner.lock(|inner| {
            let mut inner = inner.borrow_mut();
            if !inner.powered {
                return;
            }
            let regs = Registers(T::REGS);
            let flags = T::REGS.usb_int_fg().read().0;
            if flags & 1 != 0 {
                reset_endpoints::<T>(&mut inner);
                T::REGS.usb_int_fg().write_value(pac::usbhs::regs::UsbIntFg(1));
                inner.events |= RESET;
                wake = u16::MAX;
                bus = true;
                return;
            }
            if flags & 0x80 != 0 {
                // A received packet overflowed: it says nothing about IN endpoints, and bulk IN
                // writes must not fail with BufferOverflow.
                for index in 0..ENDPOINTS {
                    let endpoint = &mut inner.endpoints[slot(index, false)];
                    if endpoint.enabled {
                        endpoint.overflow = true;
                        wake |= 1 << slot(index, false);
                    }
                }
            }
            if flags & 0x10 != 0 {
                // INT_ST identifies the transaction owning this DONE flag.
                // Leave the handshake on every other endpoint untouched.
                let transaction = T::REGS.usb_int_st().read().0;
                let index = usize::from(transaction & 7);
                let incoming = transaction & 0x10 != 0;
                let ctrl = regs.control(index, incoming);
                let control = ctrl.read();
                if control & DONE != 0 {
                    let endpoint = &mut inner.endpoints[slot(index, incoming)];
                    if index == 0 && !incoming && control & 8 != 0 {
                        let mut bytes = [0; 8];
                        let length = regs.rx_length(0).read();
                        if let Some(config) = inner.endpoints[0].config {
                            config.buffer.read(&mut bytes);
                        }
                        for incoming in [false, true] {
                            let endpoint = &mut inner.endpoints[slot(0, incoming)];
                            endpoint.invalidate();
                            endpoint.enabled = true;
                            regs.control(0, incoming).write_value(4);
                        }
                        inner.setup = if length == 8 { Some(bytes) } else { None };
                        if length != 8 {
                            regs.control(0, true).write_value(STALL);
                            regs.control(0, false).write_value(STALL);
                        }
                        wake |= 3;
                    } else if !endpoint.enabled || endpoint.stalled {
                        ctrl.modify(|value| {
                            *value = (*value & !(DONE | 0x03)) | if endpoint.stalled { STALL } else { NAK };
                        });
                    } else if incoming {
                        let iso = endpoint.config.unwrap().info.ep_type == EndpointType::Isochronous;
                        if endpoint.tx_busy {
                            endpoint.tx_busy = false;
                            endpoint.tx_done = true;
                        }
                        ctrl.write_value(if iso { 0 } else { (control ^ 4) & 0x0c });
                    } else {
                        let config = endpoint.config.unwrap();
                        let bulk = config.info.ep_type == EndpointType::Bulk;
                        let iso = config.info.ep_type == EndpointType::Isochronous;
                        if bulk {
                            // Close reception before clearing DONE, so the single DMA
                            // buffer cannot be reused between the two register writes.
                            // DONE/NAK_ACT are write-zero-to-clear; preserve both while
                            // changing only RES, then acknowledge DONE separately.
                            ctrl.modify(|value| *value = (*value & !0x03) | NAK | PRESERVE_FLAGS);
                            ctrl.modify(|value| *value &= !DONE);
                            if control & 0x10 != 0 {
                                let length = regs.rx_length(index).read();
                                if endpoint.rx_ready || length > config.buffer.size {
                                    endpoint.overflow = true;
                                } else {
                                    endpoint.rx_length = length;
                                    endpoint.rx_ready = true;
                                }
                            } else if !endpoint.rx_ready && !endpoint.overflow {
                                // Re-read CTRL after clearing DONE. Automatic TOG is
                                // hardware-owned; only change the response field.
                                ctrl.modify(|value| *value = (*value & !0x03) | ACK | PRESERVE_FLAGS);
                            }
                        } else if control & 0x10 != 0 || iso {
                            endpoint.rx_length = regs.rx_length(index).read();
                            endpoint.rx_ready = true;
                            ctrl.write_value(if iso { NAK } else { ((control ^ 4) & 0x0c) | NAK });
                        } else {
                            ctrl.write_value((control & 0x0c) | ACK);
                        }
                    }
                    wake |= 1 << slot(index, incoming);
                }
            }
            let clear = flags & 0xee;
            if clear & 0x46 != 0 {
                let status = T::REGS.usb_mis_st().read();
                let suspended = status.udms_suspend() || status.udms_sleep();
                if suspended != inner.suspended {
                    inner.suspended = suspended;
                    inner.events |= if suspended { SUSPEND } else { RESUME };
                    if suspended {
                        // The host abandoned a SETUP received before the suspend.
                        inner.setup = None;
                        inner.control_suspended = true;
                    }
                    bus = true;
                    // a suspend ends a control transfer in progress
                    wake |= 3;
                }
            }
            if clear != 0 {
                T::REGS.usb_int_fg().write_value(pac::usbhs::regs::UsbIntFg(clear));
            }
        });
        if bus {
            T::state().bus_waker.wake();
        }
        for index in 0..SLOTS {
            if wake & (1 << index) != 0 {
                T::state().endpoint_wakers[index].wake();
            }
        }
    }
}

trait SealedInstance {
    const REGS: UsbRegs;
    fn state() -> &'static State;
    fn set_utmi(enabled: bool);
}

#[allow(private_bounds)]
pub trait Instance: SealedInstance + RccPeripheral + embassy_hal_internal::PeripheralType {
    type Interrupt: Interrupt;
}

// On V4x7 each instance has its own UTMI gate (`UTMI1ON`/`UTMI2ON` in
// `CFGR2`); H4 has a single one (`UTMION` in `CFGR0`) for the whole block.
macro_rules! instance {
    ($name:ident, $set_utmi:ident) => {
        impl SealedInstance for peripherals::$name {
            const REGS: UsbRegs = pac::$name;
            fn state() -> &'static State {
                static STATE: State = State::new();
                &STATE
            }
            fn set_utmi(enabled: bool) {
                #[cfg(usbhs_v4x7)]
                pac::RCC.cfgr2().modify(|reg| reg.$set_utmi(enabled));
                #[cfg(usbhs_h4)]
                pac::RCC.cfgr0().modify(|reg| reg.set_utmion(enabled));
            }
        }
        impl Instance for peripherals::$name {
            type Interrupt = crate::_generated::peripheral_interrupts::$name::GLOBAL;
        }
    };
}

#[cfg(peri_usbhs1)]
instance!(USBHS1, set_utmi1on);
#[cfg(peri_usbhs2)]
instance!(USBHS2, set_utmi2on);
// The second macro argument only feeds the V4x7 branch above.
#[cfg(peri_usbhs)]
instance!(USBHS, set_utmion);

pin_trait!(DpPin, Instance);
pin_trait!(DmPin, Instance);
