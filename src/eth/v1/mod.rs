//! Synopsys DWC Ethernet MAC driver for CH32V305/V307.
//!
//! This driver supports the 10/100M Ethernet MAC found on CH32V305 and CH32V307
//! microcontrollers. The MAC uses the Synopsys DesignWare Cores (DWC) IP, which
//! is register-compatible with STM32's ETH v1a peripheral.
//!
//! The driver uses DMA descriptor rings for zero-copy TX/RX and implements
//! the `embassy-net-driver` traits for integration with `embassy-net`.
//!
//! # Hardware
//!
//! Use [`Ethernet::new_internal`] for the built-in PHY, or
//! [`Ethernet::new_rmii`] for an external PHY. RMII pins are configured and
//! retained by the driver.
//!
//! With the built-in PHY the driver retries the receive-pair polarity while the
//! link stays down (with the `embassy` feature), as WCH's driver does. The
//! PHY's automatic detection does not catch every cable, and a forced polarity
//! that does not link would otherwise keep the link down until a power cycle.
//!
//! ## RMII mode pins (default mapping)
//!
//! | Signal           | Pin  | Direction |
//! |------------------|------|-----------|
//! | RMII_REF_CLK     | PA1  | Input     |
//! | MDIO             | PA2  | Bidir     |
//! | RMII_CRS_DV      | PA7  | Input     |
//! | MDC              | PC1  | Output    |
//! | RMII_RXD0        | PC4  | Input     |
//! | RMII_RXD1        | PC5  | Input     |
//! | RMII_TX_EN       | PB11 | Output    |
//! | RMII_TXD0        | PB12 | Output    |
//! | RMII_TXD1        | PB13 | Output    |

use core::marker::PhantomData;
use core::sync::atomic::{fence, Ordering};
use core::task::Context;

use embassy_net_driver::{Capabilities, HardwareAddress, LinkState};
use embassy_sync::waitqueue::AtomicWaker;

use crate::{pac, Peri};

mod dma;
mod phy;
mod pins;
mod smi;

use dma::MTU;

/// Time the driver waits before retrying the opposite receive polarity while
/// the link is down: long enough for one auto-negotiation to complete.
#[cfg(feature = "embassy")]
const POLARITY_RETRY: embassy_time::Duration = embassy_time::Duration::from_millis(2000);
pub use dma::{PacketQueue, RDes, RDesRing, RxToken, TDes, TDesRing, TxToken};
pub use phy::{GenericPhy, InternalPhy, Phy};
use pins::HeldPins;
pub use pins::{
    CrsDvPin, MdcPin, MdioPin, RefClkPin, RmiiDataPins, RmiiPins, Rxd0Pin, Rxd1Pin, TxEnPin, Txd0Pin, Txd1Pin,
};
pub use smi::{Smi, SmiError};

struct State {
    waker: AtomicWaker,
}

impl State {
    const fn new() -> Self {
        Self {
            waker: AtomicWaker::new(),
        }
    }
}

// ============================================================================
// Driver
// ============================================================================

// Internal setup and shutdown selection; callers select a constructor.
#[derive(Clone, Copy, PartialEq, Eq)]
enum PhyInterface {
    Rmii,
    Internal10M,
}

/// Maximum RCC_CTLR reads while waiting for PLL3 to lock.
const PLL3_POLL_LIMIT: u32 = 1_000_000;

/// Counts kept by the driver since initialization, wrapping.
///
/// Each receive or transmit call reads and clears DMAMFBOCR, adding each of its
/// frame counts to the matching field. Counts beyond what the hardware counters
/// hold between two calls are lost.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// Frames the MAC dropped for want of a free receive descriptor.
    pub missed_frames: u32,
    /// Frames the MAC dropped because its receive FIFO overflowed.
    pub overflow_frames: u32,
    /// Completed MAC/DMA recovery resets.
    pub resets: u32,
}

/// An error while initializing the Ethernet MAC or PHY.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InitError {
    /// The DMA software reset did not complete within the polling budget.
    DmaResetTimeout,
    /// PLL3, which clocks the built-in PHY from the HSE, did not lock within
    /// the polling budget.
    Pll3Timeout,
    /// A PHY management transaction failed.
    Smi(SmiError),
}

impl From<SmiError> for InitError {
    fn from(error: SmiError) -> Self {
        Self::Smi(error)
    }
}

/// Ethernet MAC driver.
///
/// `TX` and `RX` are the number of DMA descriptors (and buffers) in each ring.
pub struct Ethernet<'d, T: Instance, const TX: usize, const RX: usize, P: Phy> {
    tx: TDesRing<'d, T, TX>,
    rx: RDesRing<'d, T, RX>,
    phy: P,
    smi: Smi,
    mac_addr: [u8; 6],
    phy_interface: PhyInterface,
    /// A MAC/DMA recovery did not complete and must be retried.
    recovery_pending: bool,
    /// Link state at the last `link_state()` poll.
    link_up: bool,
    /// MAC duplex mode, from the PHY at link-up.
    full_duplex: bool,
    /// MAC speed, from the PHY at link-up.
    speed_100m: bool,
    /// Frames for every destination are received (`set_promiscuous`).
    promiscuous: bool,
    /// Counts for the application (`stats`).
    stats: Stats,
    /// The link dropped at this time, if it is down.
    #[cfg(feature = "embassy")]
    down_since: Option<embassy_time::Instant>,
    /// Time of the last receive-polarity retry while the link was down.
    #[cfg(feature = "embassy")]
    polarity_changed_at: Option<embassy_time::Instant>,
    _pins: Option<HeldPins<'d>>,
    _phantom: PhantomData<T>,
}

impl<'d, T: Instance, const TX: usize, const RX: usize> Ethernet<'d, T, TX, RX, InternalPhy> {
    /// Initialize Ethernet using the built-in 10M PHY at its fixed SMI address.
    /// No external MII/RMII pins are needed. The PHY is clocked from the HSE
    /// through PLL3, at 60 MHz. Without `rcc::Config::pllx`, the driver sets
    /// PREDIV2 /2 and PLL3 x15, 60 MHz from an 8 MHz HSE. With it, the RCC
    /// owns PLL3: `pllx.prediv2` and `pllx.pll3` must give 60 MHz.
    ///
    /// # Errors
    ///
    /// Returns an error if PLL3 does not lock, or if DMA reset or a PHY
    /// management transaction times out.
    ///
    /// # Panics
    ///
    /// Panics, before writing any register, if `rcc::Config::pllx` was set
    /// without PLL3 at 60 MHz.
    pub fn new_internal(
        peri: Peri<'d, T>,
        irqs: impl crate::interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        queue: &'d mut PacketQueue<TX, RX>,
        mac_addr: [u8; 6],
    ) -> Result<Self, InitError> {
        assert!(
            crate::rcc::phy_pll3() != crate::rcc::PhyPll3::Missing,
            "Ethernet: the built-in PHY needs PLL3 at 60 MHz: set rcc::Config::pllx.prediv2 and pllx.pll3 for it"
        );
        Self::new_inner(
            peri,
            irqs,
            queue,
            InternalPhy::new(),
            mac_addr,
            PhyInterface::Internal10M,
            None,
        )
    }
}

impl<'d, T: Instance, const TX: usize, const RX: usize, P: Phy> Ethernet<'d, T, TX, RX, P> {
    /// Initialize Ethernet using an external PHY connected through RMII.
    /// The driver configures and retains the supplied pins using the default mapping.
    ///
    /// # Errors
    ///
    /// Returns an error if DMA reset or a PHY management transaction times out.
    pub fn new_rmii(
        peri: Peri<'d, T>,
        irqs: impl crate::interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        queue: &'d mut PacketQueue<TX, RX>,
        pins: RmiiPins<
            'd,
            impl RefClkPin<T>,
            impl MdioPin<T>,
            impl MdcPin<T>,
            impl CrsDvPin<T>,
            impl Rxd0Pin<T>,
            impl Rxd1Pin<T>,
            impl TxEnPin<T>,
            impl Txd0Pin<T>,
            impl Txd1Pin<T>,
        >,
        phy: P,
        mac_addr: [u8; 6],
    ) -> Result<Self, InitError> {
        Self::new_inner(
            peri,
            irqs,
            queue,
            phy,
            mac_addr,
            PhyInterface::Rmii,
            Some(HeldPins::Rmii(pins.configure())),
        )
    }

    /// Initialize Ethernet using an external PHY connected through RMII, without MDIO and
    /// MDC: the application manages the PHY on a bus of its own (for example MDIO driven
    /// by GPIO, as it may need to keep managing the PHY across a MAC reset). The driver
    /// configures and retains the seven data pins using the default mapping.
    ///
    /// The driver does not configure or retain MDIO and MDC, but still calls every
    /// [`Phy`] method: the implementation must ignore the [`Smi`] it gets and report
    /// what the application learnt from the PHY. [`GenericPhy`] and [`InternalPhy`]
    /// are not suitable.
    ///
    /// # Errors
    ///
    /// Returns an error if DMA reset times out or a `phy` method returns an error.
    pub fn new_rmii_without_smi(
        peri: Peri<'d, T>,
        irqs: impl crate::interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        queue: &'d mut PacketQueue<TX, RX>,
        pins: RmiiDataPins<
            'd,
            impl RefClkPin<T>,
            impl CrsDvPin<T>,
            impl Rxd0Pin<T>,
            impl Rxd1Pin<T>,
            impl TxEnPin<T>,
            impl Txd0Pin<T>,
            impl Txd1Pin<T>,
        >,
        phy: P,
        mac_addr: [u8; 6],
    ) -> Result<Self, InitError> {
        Self::new_inner(
            peri,
            irqs,
            queue,
            phy,
            mac_addr,
            PhyInterface::Rmii,
            Some(HeldPins::RmiiData(pins.configure())),
        )
    }

    fn new_inner(
        _peri: Peri<'d, T>,
        _irqs: impl crate::interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        queue: &'d mut PacketQueue<TX, RX>,
        mut phy: P,
        mac_addr: [u8; 6],
        phy_interface: PhyInterface,
        pins: Option<HeldPins<'d>>,
    ) -> Result<Self, InitError> {
        // ETH needs separate MAC, TX, and RX clocks.
        critical_section::with(|_| {
            pac::RCC.ahbpcenr().modify(|w| {
                w.set_ethmacen(true);
                w.set_ethmactxen(true);
                w.set_ethmacrxen(true);
            });
        });

        // 2. Interface-specific setup
        if phy_interface == PhyInterface::Internal10M {
            // With `rcc::Config::pllx`, the RCC has set PLL3 to 60 MHz (`new_internal` checked it).
            if crate::rcc::phy_pll3() == crate::rcc::PhyPll3::Driver {
                // Configure PLL3 to 60MHz for the 10M PHY clock.
                // HSE=8MHz → PREDIV2=/2 → 4MHz → PLL3*15 → 60MHz.
                // This clock is required for the built-in 10M PHY to operate.
                pac::RCC.ctlr().modify(|w| w.set_pll3on(false));
                pac::RCC.cfgr2().modify(|w| {
                    w.set_prediv2(pac::rcc::vals::Prediv::DIV2);
                    w.set_pll3mul(pac::rcc::vals::PllxMul::MUL15);
                });
                pac::RCC.ctlr().modify(|w| w.set_pll3on(true));
            }
            // PLL3 runs from the HSE: it never locks if the HSE is not running.
            if !(0..PLL3_POLL_LIMIT).any(|_| pac::RCC.ctlr().read().pll3rdy()) {
                return Err(InitError::Pll3Timeout);
            }

            // Enable the built-in 10M PHY via EXTEND register
            pac::EXTEND.ctr().modify(|w| w.set_eth_10m_en(true));

            // Reset the MAC while the PHY is on, as WCH's `ETH_DeInit()` does.
            // The reset also makes the internal PHY advertise 10BASE-T full
            // duplex (0x0c61); without it the PHY powers up advertising half
            // duplex only (0x0c21), so every cold boot links half duplex. No
            // MAC register is configured yet, so the reset undoes nothing.
            pac::RCC.ahbrstr().modify(|w| w.set_ethmacrst(true));
            pac::RCC.ahbrstr().modify(|w| w.set_ethmacrst(false));
        } else {
            // Select RMII via AFIO for the external PHY.
            #[cfg(afio_v3)]
            {
                pac::AFIO.pcfr1().modify(|w| {
                    w.set_mii_rmii_sel(true);
                });
            }
        }

        // 3.-11. Soft reset and MAC/DMA configuration
        // Start at 100M for RMII and adjust to the link after negotiation.
        let speed_100m = phy_interface == PhyInterface::Rmii;
        let clock_range = configure_mac_dma::<T>(phy_interface, mac_addr, true, speed_100m, false)?;
        let mut smi = Smi::new(T::regs(), clock_range);

        // Complete fallible PHY setup before DMA can access the packet queue.
        phy.phy_reset(&mut smi)?;
        phy.phy_init(&mut smi)?;

        // 12. Initialize DMA descriptor rings
        let tx = TDesRing::new(&mut queue.tx_desc, &mut queue.tx_buf);
        let rx = RDesRing::new(&mut queue.rx_desc, &mut queue.rx_buf);

        fence(Ordering::SeqCst);

        // 13.-15. Start MAC, DMA and interrupts
        start_mac_dma::<T>();

        // 17. Enable ETH interrupt in PFIC
        unsafe {
            qingke::pfic::enable_interrupt(pac::Interrupt::ETH as u8);
        }

        Ok(Self {
            tx,
            rx,
            phy,
            smi,
            mac_addr,
            phy_interface,
            recovery_pending: false,
            link_up: false,
            full_duplex: true,
            speed_100m,
            promiscuous: false,
            stats: Stats::default(),
            #[cfg(feature = "embassy")]
            down_since: None,
            #[cfg(feature = "embassy")]
            polarity_changed_at: None,
            _pins: pins,
            _phantom: PhantomData,
        })
    }

    /// Apply the speed and duplex of the new link.
    fn on_link_up(&mut self) {
        let e = T::regs();
        let full = self.phy.full_duplex(&mut self.smi).unwrap_or(true);
        let speed_100m = self.phy.speed_100m(&mut self.smi).unwrap_or(self.speed_100m);
        if full != self.full_duplex || speed_100m != self.speed_100m {
            e.maccr().modify(|w| {
                w.set_dm(full);
                w.set_fes(if speed_100m { 1 } else { 0 });
            });
            self.full_duplex = full;
            self.speed_100m = speed_100m;
        }
    }

    /// Retry the receive polarity while the link stays down.
    ///
    /// The built-in PHY's automatic detection does not cover every cable. A
    /// forced polarity that does not link drops the link and leaves it there,
    /// so the only safe moment to try another one is while the link is down:
    /// each attempt restarts auto-negotiation, and the PHY either links with
    /// the new polarity or stays down for the next attempt. Pacing needs a
    /// clock, so this only runs with the `embassy` feature; without it the PHY
    /// keeps its automatic polarity.
    fn retry_polarity_while_down(&mut self) {
        #[cfg(feature = "embassy")]
        {
            let now = embassy_time::Instant::now();
            let down_since = *self.down_since.get_or_insert(now);
            let last = self.polarity_changed_at.unwrap_or(down_since);
            if now - down_since < POLARITY_RETRY || now - last < POLARITY_RETRY {
                return;
            }
            self.polarity_changed_at = Some(now);
            let _ = self.phy.next_polarity(&mut self.smi);
        }
    }

    /// Reset and reconfigure the MAC and DMA after an RX FIFO overflow, or when
    /// the TX DMA left its ring (see `TDesRing::derailed`).
    ///
    /// On the CH32V307 (seen with the built-in 10M PHY), an RX FIFO overflow
    /// leaves the MAC reporting a stale frame length (the previous frame's) for
    /// every later frame whose length including FCS is a multiple of 4, so those
    /// frames are truncated. Only a MAC/DMA software reset clears it; toggling the
    /// receiver, restarting DMA or resetting the PHY does not.
    ///
    /// After the reset both descriptor rings restart from scratch, so the DMA
    /// and driver agree on their positions. Queued frames and FIFO contents
    /// are lost.
    fn recover_dma(&mut self, cx: &mut Context) {
        // The CH32V307 does not set DMASR.ROS on an RX FIFO overflow; it only
        // counts the dropped frames in DMAMFBOCR (cleared on read).
        let e = T::regs();
        let missed = e.dmamfbocr().read();
        // The read cleared both counters: keep them for `stats`.
        self.stats.missed_frames = self.stats.missed_frames.wrapping_add(u32::from(missed.mfc()));
        self.stats.overflow_frames = self.stats.overflow_frames.wrapping_add(u32::from(missed.mfa()));
        if missed.mfa() == 0 && !missed.ofoc() && !self.recovery_pending && !self.tx.derailed() {
            return;
        }
        self.recovery_pending = false;

        // Stop TX DMA, then MAC TX/RX, then RX DMA.
        e.dmaomr().modify(|w| w.set_st(false));
        e.maccr().modify(|w| {
            w.set_te(false);
            w.set_re(false);
        });
        e.dmaomr().modify(|w| w.set_sr(false));

        if configure_mac_dma::<T>(
            self.phy_interface,
            self.mac_addr,
            self.full_duplex,
            self.speed_100m,
            self.promiscuous,
        )
        .is_err()
        {
            // Do not touch descriptors or issue tokens until reset completes.
            // Poll again instead of waiting for an interrupt that cannot come.
            self.recovery_pending = true;
            cx.waker().wake_by_ref();
            return;
        }
        // Clearing ST/SR only asks DMA to stop after its current frame; its
        // cursors can still advance before the soft reset takes effect. Start
        // both rings afresh only after reset has completed, rather than
        // restoring cursors that may point at an already completed descriptor.
        self.tx.reset();
        self.rx.reset();
        fence(Ordering::SeqCst);
        start_mac_dma::<T>();
        self.stats.resets = self.stats.resets.wrapping_add(1);
    }

    /// Get the SMI interface for direct PHY register access.
    pub fn smi(&mut self) -> &mut Smi {
        &mut self.smi
    }

    /// Get the configured MAC address.
    pub fn mac_addr(&self) -> [u8; 6] {
        self.mac_addr
    }

    /// Receive frames for every destination address, not only this MAC's, its
    /// multicast and broadcast: what a bridge needs. The setting survives the
    /// driver's own MAC/DMA resets.
    pub fn set_promiscuous(&mut self, on: bool) {
        self.promiscuous = on;
        T::regs().macffr().modify(|w| w.set_pm(on));
    }

    /// Receive one frame whatever the transmit ring holds.
    ///
    /// `receive()` of `embassy_net_driver::Driver` also needs a free transmit
    /// descriptor, as the stack may answer at once. A bridge forwards frames to
    /// another interface instead: it must keep receiving while its own transmit
    /// ring is full. The token tells the frame's length before it is consumed,
    /// so a frame with nowhere to go yet can be left in the ring.
    pub fn receive_frame(&mut self, cx: &mut Context) -> Option<RxToken<'_, 'd, T, RX>> {
        T::state().waker.register(cx.waker());
        self.recover_dma(cx);
        if self.recovery_pending {
            return None;
        }
        let len = self.rx.available()?.len();
        Some(RxToken { rx: &mut self.rx, len })
    }

    /// Counts since initialization, wrapping. This does not read the hardware:
    /// the counts are as of the last receive or transmit call.
    pub fn stats(&self) -> Stats {
        self.stats
    }
}

/// DMA soft reset and MAC/DMA configuration (steps 3-11). Shared by
/// initialization and recovery. Returns the SMI clock range.
fn configure_mac_dma<T: Instance>(
    phy_interface: PhyInterface,
    mac_addr: [u8; 6],
    full_duplex: bool,
    speed_100m: bool,
    promiscuous: bool,
) -> Result<u8, InitError> {
    let e = T::regs();

    // 3. DMA soft reset
    e.dmabmr().write(|w| w.set_sr(true));
    let mut timeout = 10_000u32;
    while e.dmabmr().read().sr() {
        for _ in 0..1000 {
            qingke::riscv::asm::nop();
        }
        timeout -= 1;
        if timeout == 0 {
            return Err(InitError::DmaResetTimeout);
        }
    }

    // MMC counters raise ETH interrupts at half range. We do not service
    // those sources, so mask them after every reset (including recovery) to
    // prevent a persistent interrupt from starving the executor.
    // TODO: use PAC accessors once emac_v1 describes the MMC registers.
    // SAFETY: these aligned offsets from the MAC base are MMCRIMR and
    // MMCTIMR, documented in the CH32V307 reference manual, section 27.1.8.2.
    unsafe {
        let mac = e.as_ptr().cast::<u8>();
        core::ptr::write_volatile(mac.add(0x10c).cast::<u32>(), (1 << 17) | (1 << 5));
        core::ptr::write_volatile(mac.add(0x110).cast::<u32>(), 1 << 21);
    }

    // 4. Select SMI clock divider — 0b000 divides by 58 on a CH32V307 (measured; the RM says 42),
    // so MDC is 2.48 MHz at 144 MHz
    let hclk = crate::rcc::clocks().hclk.0;
    let clock_range: u8 = if hclk < 35_000_000 {
        0b010 // div16
    } else if hclk < 60_000_000 {
        0b011 // div26
    } else {
        0b000 // div58
    };
    e.macmiiar().write(|w| w.set_cr(clock_range));

    // 5. Configure MAC
    //
    // IPv4 checksum offload stays off: nothing reads the per-frame checksum
    // status, and while it is on the DMA drops frames whose header fails the
    // check unless `DMAOMR.DTCEFD` is set. WCH's reference driver leaves it
    // off too.
    e.maccr().write(|w| {
        w.set_dm(full_duplex);

        if phy_interface == PhyInterface::Internal10M {
            w.set_ire(true); // Internal 50-ohm pull-up (10M PHY only)
        } else {
            w.set_fes(if speed_100m { 1 } else { 0 }); // Link speed

            // `RDesRing` takes the FCS off every frame. With APCS set, the MAC
            // already strips pad and FCS from frames with a length field, so
            // their end would be cut.
            w.set_apcs(false);
            w.set_rd(true); // Retry disable
        }
    });

    // 6. Frame filter
    // No receive-all mode: the built-in PHY handles the cable polarity itself
    // (automatic PN polarity, see `InternalPhy`). Frames for other hosts are
    // only received when asked for (`set_promiscuous`).
    e.macffr().write(|w| {
        w.set_pam(true); // Pass all multicast (needed for ARP/DHCP)
        w.set_pm(promiscuous);
    });

    // 7. Hash table (unused, zero)
    e.machthr().write(|w| w.set_hth(0));
    e.machtlr().write(|w| w.set_htl(0));

    // 8. Flow control: pause time 0x100
    e.macfcr().write(|w| w.set_pt(0x100));

    // 9. Set MAC address
    // MACA0HR: bytes [5:4], MACA0LR: bytes [3:0]
    let mac_high = ((mac_addr[5] as u16) << 8) | (mac_addr[4] as u16);
    let mac_low = ((mac_addr[3] as u32) << 24)
        | ((mac_addr[2] as u32) << 16)
        | ((mac_addr[1] as u32) << 8)
        | (mac_addr[0] as u32);
    e.maca0hr().write(|w| w.set_maca0h(mac_high));
    e.maca0lr().write(|w| w.set_maca0l(mac_low)); // LR write triggers sync

    // 10. DMA bus mode: 32-beat burst length
    e.dmabmr().write(|w| w.set_pbl(32));

    // 11. DMA operation mode
    //
    // Store-and-forward in both directions: a frame only reaches memory once it
    // is complete, so a receive overrun truncates at a frame boundary and the
    // recovery below sees whole frames. Unlike WCH's reference driver, error
    // frames are not forwarded (`FEF`/`FUGF` clear): they cost descriptors and
    // the stack would drop them anyway.
    e.dmaomr().write(|w| {
        w.set_rsf(true);
        w.set_tsf(true);
    });

    Ok(clock_range)
}

/// Enable MAC RX/TX, start DMA and enable DMA interrupts (steps 13-15).
fn start_mac_dma<T: Instance>() {
    let e = T::regs();

    // 13. Enable MAC receiver and transmitter
    e.maccr().modify(|w| {
        w.set_re(true);
        w.set_te(true);
    });

    // 14. Start DMA: flush TX FIFO, then start TX and RX
    e.dmaomr().modify(|w| w.set_ftf(true));
    e.dmaomr().modify(|w| {
        w.set_st(true);
        w.set_sr(true);
    });

    // Demand poll RX to start receiving
    e.dmarpdr().write(|w| w.set_rpd(0));

    // 15. Enable DMA interrupts
    e.dmaier().write(|w| {
        w.set_tie(true); // TX complete
        w.set_rie(true); // RX complete
        w.set_nise(true); // Normal interrupt summary
        w.set_aise(true); // Abnormal interrupt summary
        w.set_rbuie(true); // RX buffer unavailable
    });
}

impl<'d, T: Instance, const TX: usize, const RX: usize, P: Phy> Drop for Ethernet<'d, T, TX, RX, P> {
    fn drop(&mut self) {
        let e = T::regs();

        // Stop DMA TX
        e.dmaomr().modify(|w| w.set_st(false));
        // Disable MAC TX/RX
        e.maccr().modify(|w| {
            w.set_te(false);
            w.set_re(false);
        });
        // Stop DMA RX
        e.dmaomr().modify(|w| w.set_sr(false));

        // Disable ETH interrupt
        unsafe {
            qingke::pfic::disable_interrupt(pac::Interrupt::ETH as u8);
        }

        // Disable built-in 10M PHY if it was enabled
        if self.phy_interface == PhyInterface::Internal10M {
            pac::EXTEND.ctr().modify(|w| w.set_eth_10m_en(false));
        }

        // Disable RCC clocks
        critical_section::with(|_| {
            pac::RCC.ahbpcenr().modify(|w| {
                w.set_ethmacen(false);
                w.set_ethmactxen(false);
                w.set_ethmacrxen(false);
            });
        });
    }
}

trait SealedInstance {
    fn regs() -> pac::emac::Eth;
    fn state() -> &'static State;
}

#[allow(private_bounds)]
pub trait Instance: SealedInstance + embassy_hal_internal::PeripheralType + 'static {
    /// Interrupt for this instance
    type Interrupt: crate::interrupt::typelevel::Interrupt;
}

foreach_peripheral!(
    (emac, $inst:ident) => {
        impl SealedInstance for crate::peripherals::$inst {
            fn regs() -> pac::emac::Eth {
                pac::$inst
            }

            fn state() -> &'static State {
                static STATE: State = State::new();
                &STATE
            }
        }

        impl Instance for crate::peripherals::$inst {
            type Interrupt = crate::_generated::peripheral_interrupts::$inst::GLOBAL;
        }
    };
);

pub struct InterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> crate::interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let r = T::regs();
        let s = T::state();
        let status = r.dmasr().read();
        // Descriptor processing and RX recovery run in the executor.
        let wake = status.ts() || status.rs() || status.rbus();

        // Acknowledge observed sources and their summaries (W1C).
        // These correspond to the DMA interrupt sources enabled during setup.
        r.dmasr().write(|w| {
            w.set_ts(status.ts());
            w.set_rs(status.rs());
            w.set_rbus(status.rbus());
            w.set_nis(status.nis());
            w.set_ais(status.ais());
        });

        // Two dummy reads for peripheral clock sync (per reference manual)
        r.dmasr().read();
        r.dmasr().read();

        if wake {
            s.waker.wake();
        }
    }
}

// ============================================================================
// embassy-net-driver integration
// ============================================================================

impl<'d, T: Instance, const TX: usize, const RX: usize, P: Phy> embassy_net_driver::Driver
    for Ethernet<'d, T, TX, RX, P>
{
    type RxToken<'a>
        = RxToken<'a, 'd, T, RX>
    where
        Self: 'a;
    type TxToken<'a>
        = TxToken<'a, 'd, T, TX>
    where
        Self: 'a;

    fn receive(&mut self, cx: &mut Context) -> Option<(Self::RxToken<'_>, Self::TxToken<'_>)> {
        let s = T::state();
        s.waker.register(cx.waker());
        self.recover_dma(cx);
        if self.recovery_pending {
            return None;
        }
        // RX first, as before: `available()` also resumes a suspended RX DMA.
        let len = self.rx.available()?.len();
        self.tx.available()?;
        // rx and tx are disjoint struct fields, Rust permits simultaneous &mut borrows.
        Some((RxToken { rx: &mut self.rx, len }, TxToken { tx: &mut self.tx }))
    }

    fn transmit(&mut self, cx: &mut Context) -> Option<Self::TxToken<'_>> {
        let s = T::state();
        s.waker.register(cx.waker());
        self.recover_dma(cx);
        if !self.recovery_pending && self.tx.available().is_some() {
            Some(TxToken { tx: &mut self.tx })
        } else {
            None
        }
    }

    fn capabilities(&self) -> Capabilities {
        let mut caps = Capabilities::default();
        caps.max_transmission_unit = MTU;
        caps.max_burst_size = Some(self.tx.len());
        caps
    }

    fn link_state(&mut self, cx: &mut Context) -> LinkState {
        let up = self.phy.poll_link(&mut self.smi, cx).unwrap_or(false);
        if up && !self.link_up {
            self.on_link_up();
        }
        self.link_up = up;
        if up {
            #[cfg(feature = "embassy")]
            {
                self.down_since = None;
                self.polarity_changed_at = None;
            }
            LinkState::Up
        } else {
            self.retry_polarity_while_down();
            LinkState::Down
        }
    }

    fn hardware_address(&self) -> HardwareAddress {
        HardwareAddress::Ethernet(self.mac_addr)
    }
}
