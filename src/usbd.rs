//! Universal Serial Bus Device(USBD)
//!
//! This peripheral is almost the same as usb_v1 in embassy-stm32.

#![macro_use]

use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use core::task::{Context, Poll};

use embassy_sync::waitqueue::AtomicWaker;
use embassy_usb_driver as driver;
use embassy_usb_driver::{
    Direction, EndpointAddress, EndpointAllocError, EndpointConfig, EndpointDisabledError, EndpointError, EndpointInfo,
    EndpointInterval, EndpointType, Event, Unsupported,
};

use crate::gpio::Speed;
use crate::interrupt::typelevel::Interrupt;
use crate::pac::usbd::regs;
use crate::pac::usbd::vals::{EpType, Stat};
use crate::pac::{EXTEND, USBRAM};
use crate::peripheral::RccPeripheral;
use crate::{interrupt, Peri, PeripheralType};

/// Interrupt handler.
pub struct InterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let regs = T::regs();

        let istr = regs.istr().read();

        if istr.susp() {
            IRQ_SUSPEND.store(true, Ordering::Relaxed);
            EP0_SUSPENDED.store(true, Ordering::Relaxed);
            regs.cntr().modify(|w| {
                w.set_fsusp(true);
                w.set_lpmode(true);
            });

            // Write 0 to clear.
            let mut clear = regs::Istr(!0);
            clear.set_susp(false);
            regs.istr().write_value(clear);

            // Wake main thread.
            BUS_WAKER.wake();
        }

        if istr.wkup() {
            IRQ_RESUME.store(true, Ordering::Relaxed);
            // A suspend that this resume ends is over. Left set, it is reported after the resume.
            IRQ_SUSPEND.store(false, Ordering::Relaxed);
            regs.cntr().modify(|w| {
                w.set_fsusp(false);
                w.set_lpmode(false);
            });

            // Write 0 to clear.
            let mut clear = regs::Istr(!0);
            clear.set_wkup(false);
            regs.istr().write_value(clear);

            // Wake main thread.
            BUS_WAKER.wake();
        }

        if istr.reset() {
            IRQ_RESET.store(true, Ordering::Relaxed);

            // Write 0 to clear.
            let mut clear = regs::Istr(!0);
            clear.set_reset(false);
            regs.istr().write_value(clear);

            // Wake main thread.
            BUS_WAKER.wake();
        }

        if istr.ctr() {
            let index = istr.ep_id() as usize;
            let mut epr = regs.epr(index).read();
            if epr.ctr_rx() {
                // The next OUT to this endpoint overwrites COUNT_RX, even when NAKed.
                EP_RX_COUNT[index].store(btable::read_out_len::<T>(index) & 0x3FF, Ordering::Release);
                if index == 0 && epr.setup() {
                    EP0_SETUP.store(true, Ordering::Relaxed);
                    // CH32FV2x_V3xRM v2.5 Page 356:
                    //    During the status phase of a control transfer, if an OUT transaction sent by the host to the device is being
                    // performed, then the STATUS_OUT bit (EP_KIND in the USBD_EPRx register) should be set, only then if a
                    // non-zero length of the transfer is received during the status phase data packets, will generate transmission
                    // errors. After completing the status phase transfer, the application should clear the STATUS_OUT bit, and set
                    // STAT_RX to ACK to indicate that it is ready to receive a new command request, and set STAT_TX to NAK
                    // to not accept any data upload requests.

                    // When handling a SETUP IN transaction, STATUS_OUT is set in data_in,
                    // but it is not cleared after the STATUS transfer ends.
                    // So if a SETUP OUT transaction immediately follows a SETUP IN transaction,
                    // since STATUS_OUT remains set after the SETUP IN transaction completes,
                    // the hardware will treat the subsequent OUT packet as a STATUS packet,
                    // causing communication errors.
                    epr.set_ep_kind(false);
                }
                EP_OUT_WAKERS[index].wake();
            }
            if epr.ctr_tx() {
                EP_IN_WAKERS[index].wake();
            }
            epr.set_dtog_rx(false);
            epr.set_dtog_tx(false);
            epr.set_stat_rx(Stat::from_bits(0));
            epr.set_stat_tx(Stat::from_bits(0));
            epr.set_ctr_rx(!epr.ctr_rx());
            epr.set_ctr_tx(!epr.ctr_tx());
            regs.epr(index).write_value(epr);
        }

        if istr.susp() && !istr.wkup() {
            // The host abandoned a SETUP received before the suspend.
            EP0_SETUP.store(false, Ordering::Relaxed);
        }
    }
}

const EP_COUNT: usize = 8;

// for usbram_16x1_512
const USBRAM_SIZE: usize = 512;
const USBRAM_ALIGN: usize = 2;

const NEW_AW: AtomicWaker = AtomicWaker::new();
static BUS_WAKER: AtomicWaker = NEW_AW;
static EP0_SETUP: AtomicBool = AtomicBool::new(false);
static EP_IN_WAKERS: [AtomicWaker; EP_COUNT] = [NEW_AW; EP_COUNT];
static EP_OUT_WAKERS: [AtomicWaker; EP_COUNT] = [NEW_AW; EP_COUNT];
static EP_RX_COUNT: [AtomicU16; EP_COUNT] = [const { AtomicU16::new(0) }; EP_COUNT];
static IRQ_RESET: AtomicBool = AtomicBool::new(false);
static IRQ_SUSPEND: AtomicBool = AtomicBool::new(false);
/// A suspend ended the control transfer in progress. Unlike `IRQ_SUSPEND`, a resume leaves it set.
static EP0_SUSPENDED: AtomicBool = AtomicBool::new(false);
static IRQ_RESUME: AtomicBool = AtomicBool::new(false);

fn convert_type(t: EndpointType) -> EpType {
    match t {
        EndpointType::Bulk => EpType::BULK,
        EndpointType::Control => EpType::CONTROL,
        EndpointType::Interrupt => EpType::INTERRUPT,
        EndpointType::Isochronous => EpType::ISO,
    }
}

fn invariant(mut r: regs::Epr) -> regs::Epr {
    r.set_ctr_rx(true); // don't clear
    r.set_ctr_tx(true); // don't clear
    r.set_dtog_rx(false); // don't toggle
    r.set_dtog_tx(false); // don't toggle
    r.set_stat_rx(Stat::from_bits(0));
    r.set_stat_tx(Stat::from_bits(0));
    r
}

fn align_len_up(len: u16) -> u16 {
    ((len as usize + USBRAM_ALIGN - 1) / USBRAM_ALIGN * USBRAM_ALIGN) as u16
}

// Returns (actual_len, len_bits)
fn calc_out_len(len: u16) -> (u16, u16) {
    match len {
        // NOTE: this could be 2..=62 with 16bit USBRAM, but not with 32bit. Limit it to 60 for simplicity.
        2..=60 => (align_len_up(len), align_len_up(len) / 2 << 10),
        61..=1024 => ((len + 31) / 32 * 32, (((len + 31) / 32 - 1) << 10) | 0x8000),
        _ => panic!("invalid OUT length {}", len),
    }
}

mod btable {
    use super::*;

    // Format: [ADDR0_TX, COUNT0_TX, ADDR0_RX, COUNT0_RX]

    pub(super) fn write_in<T: Instance>(index: usize, addr: u16) {
        USBRAM.mem(index * 4 + 0).write_value(addr);
    }

    pub(super) fn write_in_len<T: Instance>(index: usize, _addr: u16, len: u16) {
        USBRAM.mem(index * 4 + 1).write_value(len);
    }

    pub(super) fn write_out<T: Instance>(index: usize, addr: u16, max_len_bits: u16) {
        USBRAM.mem(index * 4 + 2).write_value(addr);
        USBRAM.mem(index * 4 + 3).write_value(max_len_bits);
    }

    pub(super) fn read_out_len<T: Instance>(index: usize) -> u16 {
        USBRAM.mem(index * 4 + 3).read()
    }
}

struct EndpointBuffer<T: Instance> {
    addr: u16,
    len: u16,
    _phantom: PhantomData<T>,
}

impl<T: Instance> EndpointBuffer<T> {
    fn read(&mut self, buf: &mut [u8]) {
        assert!(buf.len() <= self.len as usize);
        let base = self.addr as usize / USBRAM_ALIGN;
        for (i, chunk) in buf.chunks_mut(USBRAM_ALIGN).enumerate() {
            let val = USBRAM.mem(base + i).read();
            chunk.copy_from_slice(&val.to_le_bytes()[..chunk.len()]);
        }
    }

    fn write(&mut self, buf: &[u8]) {
        assert!(buf.len() <= self.len as usize);
        let base = self.addr as usize / USBRAM_ALIGN;
        for (i, chunk) in buf.chunks(USBRAM_ALIGN).enumerate() {
            let mut val = [0u8; USBRAM_ALIGN];
            val[..chunk.len()].copy_from_slice(chunk);
            USBRAM.mem(base + i).write_value(u16::from_le_bytes(val));
        }
    }
}

#[derive(Debug, Clone, Copy)]
enum Dirs {
    In,
    Out,
    Both,
}

impl Dirs {
    fn from_dir(dir: Direction) -> Self {
        match dir {
            Direction::In => Self::In,
            Direction::Out => Self::Out,
        }
    }

    fn contains(self, dir: Direction) -> bool {
        matches!(
            (self, dir),
            (Self::Both, _) | (Self::In, Direction::In) | (Self::Out, Direction::Out)
        )
    }

    fn add(self, dir: Direction) -> Self {
        assert!(!self.contains(dir));
        Self::Both
    }
}

#[derive(Debug, Clone, Copy)]
enum EndpointSlot {
    Unused,
    /// Isochronous endpoints are double-buffered and forced unidirectional.
    Iso,
    Shared { ep_type: EndpointType, dirs: Dirs },
}

impl EndpointSlot {
    fn is_available(&self, dir: Direction, ep_type: EndpointType) -> bool {
        match *self {
            Self::Unused => true,
            Self::Iso => false,
            Self::Shared {
                ep_type: existing,
                dirs,
            } => existing == ep_type && !dirs.contains(dir),
        }
    }

    fn allocate(&mut self, dir: Direction, ep_type: EndpointType) {
        *self = match *self {
            Self::Unused if ep_type == EndpointType::Isochronous => Self::Iso,
            Self::Unused => Self::Shared {
                ep_type,
                dirs: Dirs::from_dir(dir),
            },
            Self::Shared {
                ep_type: existing,
                dirs,
            } => {
                assert_eq!(existing, ep_type);
                Self::Shared {
                    ep_type: existing,
                    dirs: dirs.add(dir),
                }
            }
            Self::Iso => panic!("isochronous endpoint slot already allocated"),
        };
    }

    fn ep_type(&self) -> Option<EndpointType> {
        match *self {
            Self::Unused => None,
            Self::Iso => Some(EndpointType::Isochronous),
            Self::Shared { ep_type, .. } => Some(ep_type),
        }
    }
}

/// USB driver.
pub struct Driver<'d, T: Instance> {
    phantom: PhantomData<&'d mut T>,
    alloc: [EndpointSlot; EP_COUNT],
    ep_mem_free: u16, // first free address in EP mem, in bytes.
}

impl<'d, T: Instance> Driver<'d, T> {
    /// Create a new USB driver.
    pub fn new(
        _usb: Peri<'d, T>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        dp: Peri<'d, impl DpPin<T, 0>>,
        dm: Peri<'d, impl DmPin<T, 0>>,
    ) -> Self {
        {
            //dp.set_as_af_output(crate::gpio::AFType::OutputPushPull, Speed::High);
            //dm.set_as_af_output(crate::gpio::AFType::OutputPushPull, Speed::High);
            // 一旦使能了 USBD 模块，作为 UDP 和 UPM 的 GPIO 口会自动连接到内部 USB 收发器，而断开其 GPIO 外设的端口设置。
            // 所以推荐 GPIO 口配置为推挽方式输出低电平，防止在未开启 USBD 功能前，出现 端口不确定状态或连接 PC 主机时，提前通知有 USB 设备接入。
            dp.set_as_output(Speed::High);
            dp.set_low();
            dm.set_as_output(Speed::High);
            dm.set_low();
        }

        // init
        {
            // FV2x_V3x
            EXTEND.ctr().modify(|w| {
                w.set_usbdpu(true);
                w.set_usbdls(false); // full speed
            });

            T::enable_and_reset();
        }

        let regs = T::regs();

        regs.cntr().write(|w| {
            w.set_pdwn(false);
            w.set_fres(true);
        });

        crate::internal::delay::block_for_us(100_000);

        regs.btable().write(|w| w.set_btable(0));

        // Initialize the bus so that it signals that power is available
        BUS_WAKER.wake();

        Self {
            phantom: PhantomData,
            alloc: [EndpointSlot::Unused; EP_COUNT],
            ep_mem_free: EP_COUNT as u16 * 8, // for each EP, 4 regs, so 8 bytes
        }
    }

    fn alloc_ep_mem(&mut self, len: u16) -> u16 {
        assert!(len as usize % USBRAM_ALIGN == 0);
        let addr = self.ep_mem_free;
        if addr + len > USBRAM_SIZE as _ {
            panic!("Endpoint memory full");
        }
        self.ep_mem_free += len;
        addr
    }

    fn is_endpoint_available<D: Dir>(&self, index: usize, ep_type: EndpointType) -> bool {
        if index == 0 && ep_type != EndpointType::Control {
            return false; // EP0 is reserved for control
        }

        self.alloc
            .get(index)
            .is_some_and(|ep| ep.is_available(D::dir(), ep_type))
    }

    fn alloc_endpoint<D: Dir>(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval: EndpointInterval,
    ) -> Result<Endpoint<'d, T, D>, driver::EndpointAllocError> {
        let index = if let Some(addr) = ep_addr {
            // Use the specified endpoint address
            self.is_endpoint_available::<D>(addr.index(), ep_type)
                .then_some(addr.index())
        } else {
            // Find any available endpoint
            (0..self.alloc.len()).find(|&i| self.is_endpoint_available::<D>(i, ep_type))
        };

        let index = index.ok_or(EndpointAllocError)?;
        self.alloc[index].allocate(D::dir(), ep_type);

        let buf = match D::dir() {
            Direction::Out => {
                let (len, len_bits) = calc_out_len(max_packet_size);
                let addr = self.alloc_ep_mem(len);

                btable::write_out::<T>(index, addr, len_bits);

                EndpointBuffer {
                    addr,
                    len,
                    _phantom: PhantomData,
                }
            }
            Direction::In => {
                let len = align_len_up(max_packet_size);
                let addr = self.alloc_ep_mem(len);

                // ep_in_len is written when actually TXing packets.
                btable::write_in::<T>(index, addr);

                EndpointBuffer {
                    addr,
                    len,
                    _phantom: PhantomData,
                }
            }
        };

        Ok(Endpoint {
            _phantom: PhantomData,
            info: EndpointInfo::new(
                EndpointAddress::from_parts(index, D::dir()),
                ep_type,
                max_packet_size,
                interval,
            ),
            buf,
        })
    }
}

impl<'d, T: Instance> driver::Driver<'d> for Driver<'d, T> {
    type EndpointOut = Endpoint<'d, T, Out>;
    type EndpointIn = Endpoint<'d, T, In>;
    type Bus = Bus<'d, T>;

    fn max_speed(&self) -> driver::Speed {
        driver::Speed::Full
    }

    fn alloc_endpoint_in(&mut self, config: &EndpointConfig) -> Result<Self::EndpointIn, driver::EndpointAllocError> {
        self.alloc_endpoint(config.ep_type, config.addr, config.max_packet_size, config.interval)
    }

    fn alloc_endpoint_out(&mut self, config: &EndpointConfig) -> Result<Self::EndpointOut, driver::EndpointAllocError> {
        self.alloc_endpoint(config.ep_type, config.addr, config.max_packet_size, config.interval)
    }

    fn start(mut self, control_max_packet_size: u16) -> Self::Bus {
        let ep_out = self
            .alloc_endpoint(
                EndpointType::Control,
                None,
                control_max_packet_size,
                EndpointInterval::NONE,
            )
            .unwrap();
        let ep_in = self
            .alloc_endpoint(
                EndpointType::Control,
                None,
                control_max_packet_size,
                EndpointInterval::NONE,
            )
            .unwrap();
        assert_eq!(ep_out.info.addr.index(), 0);
        assert_eq!(ep_in.info.addr.index(), 0);

        let regs = T::regs();

        regs.cntr().write(|w| {
            w.set_pdwn(false);
            w.set_fres(false);
            w.set_resetm(true);
            w.set_suspm(true);
            w.set_wkupm(true);
            w.set_ctrm(true);
        });

        unsafe {
            T::Interrupt::unpend();
            T::Interrupt::enable();
        }

        let ep_types =
            core::array::from_fn(|i| convert_type(self.alloc[i + 1].ep_type().unwrap_or(EndpointType::Bulk)));

        Bus {
            phantom: PhantomData,
            ep_types,
            inited: false,
            control: ControlPipe {
                _phantom: PhantomData,
                max_packet_size: control_max_packet_size,
                ep_out,
                ep_in,
            },
        }
    }
}

/// USB bus.
pub struct Bus<'d, T: Instance> {
    phantom: PhantomData<&'d mut T>,
    ep_types: [EpType; EP_COUNT - 1],
    inited: bool,
    control: ControlPipe<'d, T>,
}

impl<'d, T: Instance> Bus<'d, T> {
    /// Checks for bus events, without a pending SETUP packet.
    fn poll_bus(&mut self, cx: &mut Context<'_>) -> Poll<Event> {
        BUS_WAKER.register(cx.waker());

        // TODO: implement VBUS detection.
        if !self.inited {
            self.inited = true;
            return Poll::Ready(Event::PowerDetected);
        }

        let regs = T::regs();

        if IRQ_RESUME.load(Ordering::Acquire) {
            IRQ_RESUME.store(false, Ordering::Relaxed);
            return Poll::Ready(Event::Resume);
        }

        if IRQ_RESET.load(Ordering::Acquire) {
            IRQ_RESET.store(false, Ordering::Relaxed);
            // A SETUP received before the reset belongs to a transfer the host abandoned.
            EP0_SETUP.store(false, Ordering::Relaxed);
            // A suspend from before the reset no longer applies: the reset ends the suspend
            // state. When a control transfer held up this poll, both flags can be pending, and
            // reporting the suspend after the reset makes embassy-usb wait for a resume
            // instead of answering SETUPs.
            IRQ_SUSPEND.store(false, Ordering::Relaxed);

            regs.daddr().write(|w| {
                w.set_ef(true);
                w.set_add(0);
            });

            // The reset zeroed EP0, but a control transfer that the reset aborted may have
            // written STAT since. Toggle to NAK from whatever STAT holds now.
            let epr0 = regs.epr(0).read();
            regs.epr(0).write(|w| {
                w.set_ep_type(EpType::CONTROL);
                w.set_stat_rx(Stat::from_bits(epr0.stat_rx().to_bits() ^ Stat::NAK.to_bits()));
                w.set_stat_tx(Stat::from_bits(epr0.stat_tx().to_bits() ^ Stat::NAK.to_bits()));
            });

            for i in 1..EP_COUNT {
                regs.epr(i).write(|w| {
                    w.set_ea(i as _);
                    w.set_ep_type(self.ep_types[i - 1]);
                })
            }

            for w in &EP_IN_WAKERS {
                w.wake()
            }
            for w in &EP_OUT_WAKERS {
                w.wake()
            }

            return Poll::Ready(Event::Reset(driver::Speed::Full));
        }

        if IRQ_SUSPEND.load(Ordering::Acquire) {
            IRQ_SUSPEND.store(false, Ordering::Relaxed);
            return Poll::Ready(Event::Suspend);
        }

        Poll::Pending
    }
}

impl<'d, T: Instance> driver::Bus for Bus<'d, T> {
    async fn poll(&mut self) -> Event {
        poll_fn(|cx| match self.poll_bus(cx) {
            Poll::Ready(evt) => Poll::Ready(evt),
            // A bus event goes first: it makes a SETUP received before it stale.
            Poll::Pending => self.control.poll_setup(cx).map(Event::Setup),
        })
        .await
    }

    fn control_max_packet_size(&self) -> usize {
        usize::from(self.control.max_packet_size)
    }

    async fn control_data_out(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        self.control.data_out_transfer(buf).await
    }

    async fn control_data_in(&mut self, data: &[u8], needs_zlp: bool) -> Result<(), EndpointDisabledError> {
        self.control.data_in_transfer(data, needs_zlp).await
    }

    async fn control_accept(&mut self) {
        self.control.accept().await;
    }

    async fn control_reject(&mut self) {
        self.control.reject()
    }

    async fn control_accept_set_address(&mut self, addr: u8) {
        self.control.accept_set_address(addr).await
    }

    async fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool) {
        set_endpoint_stalled::<T>(ep_addr, stalled);
    }

    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool {
        is_endpoint_stalled::<T>(ep_addr)
    }

    async fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool) {
        // This can race, so do a retry loop.
        // Enabling also resets the data toggle, except on isochronous endpoints, where it selects
        // the buffer. Writing DTOG's current value clears it.
        let reg = T::regs().epr(ep_addr.index() as _);
        match ep_addr.direction() {
            Direction::In => {
                loop {
                    let want_stat = match enabled {
                        false => Stat::DISABLED,
                        true => Stat::NAK,
                    };
                    let r = reg.read();
                    let reset_dtog = enabled && r.ep_type() != EpType::ISO && r.dtog_tx();
                    if r.stat_tx() == want_stat && !reset_dtog {
                        break;
                    }
                    let mut w = invariant(r);
                    w.set_stat_tx(Stat::from_bits(r.stat_tx().to_bits() ^ want_stat.to_bits()));
                    w.set_dtog_tx(reset_dtog);
                    reg.write_value(w);
                }
                EP_IN_WAKERS[ep_addr.index()].wake();
            }
            Direction::Out => {
                loop {
                    let want_stat = match enabled {
                        false => Stat::DISABLED,
                        true => Stat::VALID,
                    };
                    let r = reg.read();
                    let reset_dtog = enabled && r.ep_type() != EpType::ISO && r.dtog_rx();
                    if r.stat_rx() == want_stat && !reset_dtog {
                        break;
                    }
                    let mut w = invariant(r);
                    w.set_stat_rx(Stat::from_bits(r.stat_rx().to_bits() ^ want_stat.to_bits()));
                    w.set_dtog_rx(reset_dtog);
                    reg.write_value(w);
                }
                EP_OUT_WAKERS[ep_addr.index()].wake();
            }
        }
    }

    fn endpoint_is_enabled(&mut self, ep_addr: EndpointAddress) -> bool {
        is_endpoint_enabled::<T>(ep_addr)
    }

    async fn enable(&mut self) {
        // `new` already set the pull-up for the first enable; set it again after a `disable`.
        // `EXTEND.CTR` also holds other peripherals' settings (the V208's Ethernet PHY).
        critical_section::with(|_| EXTEND.ctr().modify(|w| w.set_usbdpu(true)));
    }

    async fn disable(&mut self) {
        // Detach from the bus: drop the D+ pull-up, the bit WCH's `USB_Port_Set(DISABLE, DISABLE)` clears.
        critical_section::with(|_| EXTEND.ctr().modify(|w| w.set_usbdpu(false)));
        // embassy-usb enables the bus again only on `PowerDetected`, which `poll` fakes once.
        self.inited = false;
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        Err(Unsupported)
    }
}

/// Sets or clears the STALL handshake of an endpoint, for the bus and the
/// endpoint alike.
fn set_endpoint_stalled<T: Instance>(ep_addr: EndpointAddress, stalled: bool) {
    // This can race, so do a retry loop.
    // Only bulk and interrupt endpoints have a halt. Clearing it also resets the data toggle.
    // If disabled, stall does nothing. Checked once: a racing toggle can land on DISABLED.
    let reg = T::regs().epr(ep_addr.index() as _);
    let r = reg.read();
    let stat = match ep_addr.direction() {
        Direction::In => r.stat_tx(),
        Direction::Out => r.stat_rx(),
    };
    if !matches!(r.ep_type(), EpType::BULK | EpType::INTERRUPT) || stat == Stat::DISABLED {
        return;
    }
    match ep_addr.direction() {
        Direction::In => {
            loop {
                let r = reg.read();
                let stat = r.stat_tx();
                let want_stat = match (stalled, stat) {
                    (true, _) => Stat::STALL,
                    (false, Stat::STALL) => Stat::NAK,
                    (false, stat) => stat,
                };
                let reset_dtog = !stalled && r.dtog_tx();
                if stat == want_stat && !reset_dtog {
                    break;
                }
                let mut w = invariant(r);
                w.set_stat_tx(Stat::from_bits(stat.to_bits() ^ want_stat.to_bits()));
                w.set_dtog_tx(reset_dtog);
                reg.write_value(w);
            }
            EP_IN_WAKERS[ep_addr.index()].wake();
        }
        Direction::Out => {
            loop {
                let r = reg.read();
                let stat = r.stat_rx();
                let want_stat = match (stalled, stat) {
                    (true, _) => Stat::STALL,
                    (false, Stat::STALL) => Stat::VALID,
                    (false, stat) => stat,
                };
                let reset_dtog = !stalled && r.dtog_rx();
                if stat == want_stat && !reset_dtog {
                    break;
                }
                let mut w = invariant(r);
                w.set_stat_rx(Stat::from_bits(stat.to_bits() ^ want_stat.to_bits()));
                w.set_dtog_rx(reset_dtog);
                reg.write_value(w);
            }
            EP_OUT_WAKERS[ep_addr.index()].wake();
        }
    }
}

fn is_endpoint_stalled<T: Instance>(ep_addr: EndpointAddress) -> bool {
    let regs = T::regs();
    let epr = regs.epr(ep_addr.index() as _).read();
    match ep_addr.direction() {
        Direction::In => epr.stat_tx() == Stat::STALL,
        Direction::Out => epr.stat_rx() == Stat::STALL,
    }
}

fn is_endpoint_enabled<T: Instance>(ep_addr: EndpointAddress) -> bool {
    let epr = T::regs().epr(ep_addr.index() as _).read();
    match ep_addr.direction() {
        Direction::In => epr.stat_tx() != Stat::DISABLED,
        Direction::Out => epr.stat_rx() != Stat::DISABLED,
    }
}

trait Dir {
    fn dir() -> Direction;
}

/// Marker type for the "IN" direction.
pub enum In {}
impl Dir for In {
    fn dir() -> Direction {
        Direction::In
    }
}

/// Marker type for the "OUT" direction.
pub enum Out {}
impl Dir for Out {
    fn dir() -> Direction {
        Direction::Out
    }
}

/// USB endpoint.
pub struct Endpoint<'d, T: Instance, D> {
    _phantom: PhantomData<(&'d mut T, D)>,
    info: EndpointInfo,
    buf: EndpointBuffer<T>,
}

impl<'d, T: Instance, D> Endpoint<'d, T, D> {
    fn write_data(&mut self, buf: &[u8]) {
        let index = self.info.addr.index();
        self.buf.write(buf);
        btable::write_in_len::<T>(index, self.buf.addr, buf.len() as _);
    }

    fn read_data(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let index = self.info.addr.index();
        let rx_len = EP_RX_COUNT[index].load(Ordering::Acquire) as usize;
        if rx_len > buf.len() {
            return Err(EndpointError::BufferOverflow);
        }
        self.buf.read(&mut buf[..rx_len]);
        Ok(rx_len)
    }
}

impl<'d, T: Instance> driver::Endpoint for Endpoint<'d, T, In> {
    fn info(&self) -> EndpointInfo {
        self.info
    }

    async fn wait_enabled(&mut self) {
        let index = self.info.addr.index();
        poll_fn(|cx| {
            EP_IN_WAKERS[index].register(cx.waker());
            let regs = T::regs();
            if regs.epr(index).read().stat_tx() == Stat::DISABLED {
                Poll::Pending
            } else {
                Poll::Ready(())
            }
        })
        .await;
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

impl<'d, T: Instance> driver::Endpoint for Endpoint<'d, T, Out> {
    fn info(&self) -> EndpointInfo {
        self.info
    }

    async fn wait_enabled(&mut self) {
        let index = self.info.addr.index();
        poll_fn(|cx| {
            EP_OUT_WAKERS[index].register(cx.waker());
            let regs = T::regs();
            if regs.epr(index).read().stat_rx() == Stat::DISABLED {
                Poll::Pending
            } else {
                Poll::Ready(())
            }
        })
        .await;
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

impl<'d, T: Instance> Endpoint<'d, T, Out> {
    async fn read_packet(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let index = self.info.addr.index();
        let stat = poll_fn(|cx| {
            EP_OUT_WAKERS[index].register(cx.waker());
            let regs = T::regs();
            let epr = regs.epr(index).read();
            let stat = epr.stat_rx();
            // wait for the interrupt to store the length
            if stat == Stat::DISABLED || (stat == Stat::NAK && !epr.ctr_rx()) {
                Poll::Ready(stat)
            } else {
                Poll::Pending
            }
        })
        .await;

        if stat == Stat::DISABLED {
            return Err(EndpointError::Disabled);
        }

        let rx_len = self.read_data(buf)?;

        let regs = T::regs();
        regs.epr(index).write(|w| {
            w.set_ep_type(convert_type(self.info.ep_type));
            w.set_ea(self.info.addr.index() as _);
            w.set_stat_rx(Stat::from_bits(Stat::NAK.to_bits() ^ Stat::VALID.to_bits()));
            w.set_stat_tx(Stat::from_bits(0));
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });

        Ok(rx_len)
    }
}

impl<'d, T: Instance> driver::EndpointOut for Endpoint<'d, T, Out> {
    async fn read_transfer(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        if self.info.ep_type == EndpointType::Isochronous {
            // One packet per service interval, never merged with the next one.
            return self.read_packet(buf).await;
        }

        if buf.is_empty() {
            return self.read_packet(&mut []).await;
        }

        let max_packet_size = self.info.max_packet_size as usize;
        let mut total = 0;
        for chunk in buf.chunks_mut(max_packet_size) {
            let n = self.read_packet(chunk).await?;
            total += n;
            if n < max_packet_size {
                break;
            }
        }
        Ok(total)
    }
}

impl<'d, T: Instance> Endpoint<'d, T, In> {
    async fn write_packet(&mut self, buf: &[u8]) -> Result<(), EndpointDisabledError> {
        let index = self.info.addr.index();

        let stat = poll_fn(|cx| {
            EP_IN_WAKERS[index].register(cx.waker());
            let regs = T::regs();
            let stat = regs.epr(index).read().stat_tx();
            if matches!(stat, Stat::NAK | Stat::DISABLED) {
                Poll::Ready(stat)
            } else {
                Poll::Pending
            }
        })
        .await;

        if stat == Stat::DISABLED {
            return Err(EndpointDisabledError);
        }

        self.write_data(buf);

        let regs = T::regs();
        regs.epr(index).write(|w| {
            w.set_ep_type(convert_type(self.info.ep_type));
            w.set_ea(self.info.addr.index() as _);
            w.set_stat_tx(Stat::from_bits(Stat::NAK.to_bits() ^ Stat::VALID.to_bits()));
            w.set_stat_rx(Stat::from_bits(0));
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });

        Ok(())
    }
}

impl<'d, T: Instance> driver::EndpointIn for Endpoint<'d, T, In> {
    async fn write_transfer(&mut self, buf: &[u8], needs_zlp: bool) -> Result<(), EndpointError> {
        let max_packet_size = self.info.max_packet_size as usize;

        if self.info.ep_type == EndpointType::Isochronous {
            // One packet per service interval, which `buf` must fit in. `needs_zlp` doesn't apply.
            if buf.len() > max_packet_size {
                return Err(EndpointError::BufferOverflow);
            }

            return Ok(self.write_packet(buf).await?);
        }

        for packet in crate::usb::in_packets(buf, max_packet_size, needs_zlp) {
            self.write_packet(packet).await?;
        }

        Ok(())
    }
}

/// The control pipe, which `Bus` drives with its `control_*` methods.
struct ControlPipe<'d, T: Instance> {
    _phantom: PhantomData<&'d mut T>,
    max_packet_size: u16,
    ep_in: Endpoint<'d, T, In>,
    ep_out: Endpoint<'d, T, Out>,
}

/// Tells if the control transfer in progress can no longer complete, because the host abandoned
/// it with a new SETUP, reset the bus, or the bus got suspended. A reset zeroes EP0's STAT, so
/// without this a stage waits forever, and the event is never handled: embassy-usb doesn't poll
/// the bus during a control transfer.
fn control_aborted() -> bool {
    // Leave the flags set: `Bus::poll` consumes them (`poll_setup` clears EP0_SUSPENDED).
    control_restarted() || EP0_SUSPENDED.load(Ordering::Acquire)
}

/// Tells if the host restarted the control transfer with a new SETUP, or reset the bus. Unlike a
/// suspend, this means that a status stage that completed before it did not count.
fn control_restarted() -> bool {
    EP0_SETUP.load(Ordering::Relaxed) || IRQ_RESET.load(Ordering::Acquire)
}

/// Wake on the stage completing, a new SETUP, or a bus event.
fn register_ep0_wakers(cx: &mut Context) {
    EP_IN_WAKERS[0].register(cx.waker());
    EP_OUT_WAKERS[0].register(cx.waker());
    BUS_WAKER.register(cx.waker());
}

impl<'d, T: Instance> ControlPipe<'d, T> {
    /// Takes a pending SETUP packet.
    fn poll_setup(&mut self, cx: &mut Context<'_>) -> Poll<[u8; 8]> {
        loop {
            EP_OUT_WAKERS[0].register(cx.waker());
            if !EP0_SETUP.load(Ordering::Relaxed) {
                return Poll::Pending;
            }

            let mut buf = [0; 8];
            let rx_len = self.ep_out.read_data(&mut buf);
            if rx_len != Ok(8) {
                continue;
            }

            EP0_SETUP.store(false, Ordering::Relaxed);
            // a new control transfer, after any suspend
            EP0_SUSPENDED.store(false, Ordering::Relaxed);

            return Poll::Ready(buf);
        }
    }

    async fn data_out_packet(&mut self, buf: &mut [u8], first: bool, last: bool) -> Result<usize, EndpointError> {
        let regs = T::regs();

        // A new SETUP set STAT to NAK: the toggles below would set it to this stage's values.
        if control_aborted() {
            return Err(EndpointError::Disabled);
        }

        // When a SETUP is received, Stat/Stat is set to NAK.
        // On first transfer, we must set Stat=VALID, to get the OUT data stage.
        // We want Stat=STALL so that the host gets a STALL if it switches to the status
        // stage too soon, except in the last transfer we set Stat=NAK so that it waits
        // for the status stage, which we will ACK or STALL later.
        if first || last {
            let mut stat_rx = 0;
            let mut stat_tx = 0;
            if first {
                // change NAK -> VALID
                stat_rx ^= Stat::NAK.to_bits() ^ Stat::VALID.to_bits();
                stat_tx ^= Stat::NAK.to_bits() ^ Stat::STALL.to_bits();
            }
            if last {
                // change STALL -> VALID
                stat_tx ^= Stat::STALL.to_bits() ^ Stat::NAK.to_bits();
            }
            // Note: if this is the first AND last transfer, the above effectively
            // changes stat_tx like NAK -> NAK, so noop.
            regs.epr(0).write(|w| {
                w.set_ep_type(EpType::CONTROL);
                w.set_stat_rx(Stat::from_bits(stat_rx));
                w.set_stat_tx(Stat::from_bits(stat_tx));
                w.set_ctr_rx(true); // don't clear
                w.set_ctr_tx(true); // don't clear
            });
        }

        poll_fn(|cx| {
            register_ep0_wakers(cx);
            let regs = T::regs();
            let epr = regs.epr(0).read();
            // wait for the interrupt to store the length
            if control_aborted() || (epr.stat_rx() == Stat::NAK && !epr.ctr_rx()) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;

        if control_aborted() {
            return Err(EndpointError::Disabled);
        }

        let rx_len = self.ep_out.read_data(buf)?;

        regs.epr(0).write(|w| {
            w.set_ep_type(EpType::CONTROL);
            w.set_stat_rx(Stat::from_bits(match last {
                // If last, set STAT_RX=STALL.
                true => Stat::NAK.to_bits() ^ Stat::STALL.to_bits(),
                // Otherwise, set STAT_RX=VALID, to allow the host to send the next packet.
                false => Stat::NAK.to_bits() ^ Stat::VALID.to_bits(),
            }));
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });

        Ok(rx_len)
    }

    async fn data_in_packet(&mut self, data: &[u8], first: bool, last: bool) -> Result<(), EndpointDisabledError> {
        let regs = T::regs();

        // see `data_out_packet`
        if control_aborted() {
            return Err(EndpointDisabledError);
        }

        // When a SETUP is received, Stat is set to NAK.
        // We want it to be STALL in non-last transfers.
        // We want it to be VALID in last transfer, so the HW does the status stage.
        if first || last {
            let mut stat_rx = 0;
            if first {
                // change NAK -> STALL
                stat_rx ^= Stat::NAK.to_bits() ^ Stat::STALL.to_bits();
            }
            if last {
                // change STALL -> VALID
                stat_rx ^= Stat::STALL.to_bits() ^ Stat::VALID.to_bits();
            }
            // Note: if this is the first AND last transfer, the above effectively
            // does a change of NAK -> VALID.
            regs.epr(0).write(|w| {
                w.set_ep_type(EpType::CONTROL);
                w.set_stat_rx(Stat::from_bits(stat_rx));
                w.set_ep_kind(last); // set OUT_STATUS if last.
                w.set_ctr_rx(true); // don't clear
                w.set_ctr_tx(true); // don't clear
            });
        }

        poll_fn(|cx| {
            register_ep0_wakers(cx);
            let regs = T::regs();
            if control_aborted() || regs.epr(0).read().stat_tx() == Stat::NAK {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;

        if control_aborted() {
            return Err(EndpointDisabledError);
        }

        self.ep_in.write_data(data);

        let regs = T::regs();
        regs.epr(0).write(|w| {
            w.set_ep_type(EpType::CONTROL);
            w.set_stat_tx(Stat::from_bits(Stat::NAK.to_bits() ^ Stat::VALID.to_bits()));
            w.set_ep_kind(last); // set OUT_STATUS if last.
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });

        Ok(())
    }

    async fn data_out_transfer(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        if buf.len() == 0 {
            return self.data_out_packet(&mut [], true, true).await;
        }

        let mut total = 0;
        let mut chunks = buf.chunks_mut(self.max_packet_size as usize).enumerate().peekable();
        while let Some((i, chunk)) = chunks.next() {
            let last = chunks.peek().is_none();
            let rx_len = self.data_out_packet(chunk, i == 0, last).await?;
            total += rx_len;

            if !last && rx_len < chunk.len() {
                // The host ended the data stage early: prepare for the status stage.
                let regs = T::regs();
                let epr = regs.epr(0).read();
                regs.epr(0).write(|w| {
                    w.set_ep_type(EpType::CONTROL);
                    w.set_stat_rx(Stat::from_bits(epr.stat_rx().to_bits() ^ Stat::STALL.to_bits()));
                    w.set_stat_tx(Stat::from_bits(epr.stat_tx().to_bits() ^ Stat::NAK.to_bits()));
                    w.set_ctr_rx(true); // don't clear
                    w.set_ctr_tx(true); // don't clear
                });
                break;
            }
        }

        Ok(total)
    }

    async fn data_in_transfer(&mut self, data: &[u8], needs_zlp: bool) -> Result<(), EndpointDisabledError> {
        let max_packet_size = self.max_packet_size as usize;

        let mut packets = crate::usb::in_packets(data, max_packet_size, needs_zlp)
            .enumerate()
            .peekable();
        while let Some((i, chunk)) = packets.next() {
            self.data_in_packet(chunk, i == 0, packets.peek().is_none()).await?;
        }

        Ok(())
    }

    /// Returns whether the status stage completed.
    async fn accept(&mut self) -> bool {
        let regs = T::regs();

        // Armed after a new SETUP, the status ZLP would answer that request's data stage.
        if control_aborted() {
            return false;
        }

        self.ep_in.write_data(&[]);

        // Set OUT=stall, IN=accept
        let epr = regs.epr(0).read();
        regs.epr(0).write(|w| {
            w.set_ep_type(EpType::CONTROL);
            w.set_stat_rx(Stat::from_bits(epr.stat_rx().to_bits() ^ Stat::STALL.to_bits()));
            w.set_stat_tx(Stat::from_bits(epr.stat_tx().to_bits() ^ Stat::VALID.to_bits()));
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });

        // Wait is needed, so that we don't set the address too soon, breaking the status stage.
        // (embassy-usb sets the address after accept() returns)
        poll_fn(|cx| {
            register_ep0_wakers(cx);
            let regs = T::regs();
            // A new SETUP sets STAT_TX to NAK as well. A suspend does not undo a completed stage.
            if control_restarted() {
                Poll::Ready(false)
            } else if regs.epr(0).read().stat_tx() == Stat::NAK {
                Poll::Ready(true)
            } else if control_aborted() {
                Poll::Ready(false)
            } else {
                Poll::Pending
            }
        })
        .await
    }

    fn reject(&mut self) {
        let regs = T::regs();

        // A new SETUP must not get the STALL.
        if control_aborted() {
            return;
        }

        // Set IN+OUT to stall
        let epr = regs.epr(0).read();
        regs.epr(0).write(|w| {
            w.set_ep_type(EpType::CONTROL);
            w.set_stat_rx(Stat::from_bits(epr.stat_rx().to_bits() ^ Stat::STALL.to_bits()));
            w.set_stat_tx(Stat::from_bits(epr.stat_tx().to_bits() ^ Stat::STALL.to_bits()));
            w.set_ctr_rx(true); // don't clear
            w.set_ctr_tx(true); // don't clear
        });
    }

    async fn accept_set_address(&mut self, addr: u8) {
        // The address changes only after a completed status stage (USB 2.0 §9.4.6). After a bus
        // reset, Bus::poll sets address 0.
        if !self.accept().await {
            return;
        }

        let regs = T::regs();
        regs.daddr().write(|w| {
            w.set_ef(true);
            w.set_add(addr);
        });
    }
}

trait SealedInstance {
    fn regs() -> crate::pac::usbd::Usb;
}

/// USB instance trait.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + RccPeripheral + PeripheralType + 'static {
    /// Interrupt for this USB instance.
    type Interrupt: interrupt::typelevel::Interrupt;
}

// Internal PHY pins
pin_trait!(DpPin, Instance);
pin_trait!(DmPin, Instance);

foreach_interrupt!(
    ($inst:ident, usbd, $block:ident, LP, $irq:ident) => {
        impl SealedInstance for crate::peripherals::$inst {
            fn regs() -> crate::pac::usbd::Usb {
                crate::pac::$inst
            }
        }

        impl Instance for crate::peripherals::$inst {
            type Interrupt = crate::interrupt::typelevel::$irq;
        }
    };
);
