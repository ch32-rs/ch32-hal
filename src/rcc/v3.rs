//! CH32V2, CH32V3
use core::ops::{self, Div};
#[cfg(d8c)]
use core::sync::atomic::{AtomicU32, Ordering};

pub use crate::pac::rcc::vals::{
    Hpre as AHBPrescaler, PllMul, PllxMul, Ppre as APBPrescaler, Prediv as PllPreDiv, Sw as Sysclk, Usbpre,
};
use crate::pac::{EXTEND, FLASH, RCC};
use crate::time::Hertz;

pub const HSI_FREQUENCY: Hertz = Hertz(8_000_000);

#[derive(Clone, Copy)]
pub struct Pll {
    /// PLL pre-divider
    pub prediv: PllPreDiv,

    /// PLL multiplication factor.
    pub mul: PllMul,
}

// PLLSRC, the div ratio is set in Pll.prediv
#[derive(Clone, Copy, PartialEq)]
pub enum PllSource {
    /// HSI or HSI div 2
    HSI,
    // HSE or HSE div (2 or Prediv)
    HSE,

    // PLL2 or not, selected by PREDIV1SRC
    #[cfg(d8c)]
    PLL2,
}

/// PLL2, PLL3 and the I2S clock sources, on chips that have PLL2 and PLL3 (CH32V305, CH32V307,
/// CH32V317). Other chips ignore it.
///
/// PLL2 and PLL3 run from the HSE through PREDIV2. With `Some(Pllx)` in [`Config::pllx`], `init`
/// owns them: it switches SYSCLK to HSI, stops the main PLL, PLL2 and PLL3 (not the USBHS PLL),
/// then starts the ones set here. Peripherals that a bootloader left running on these clocks must
/// be stopped first.
#[derive(Clone, Copy)]
pub struct Pllx {
    /// HSE divider in front of PLL2 and PLL3. Their input must be 3 to 25 MHz.
    pub prediv2: PllPreDiv,
    /// PLL2 multiplier, or `None` to leave PLL2 off. PLL2 output: 30 to 75 MHz.
    pub pll2: Option<PllxMul>,
    /// PLL3 multiplier, or `None` to leave PLL3 off. PLL3 output: 30 to 100 MHz.
    pub pll3: Option<PllxMul>,
    /// Clock of I2S2.
    pub i2s2_src: I2sClockSource,
    /// Clock of I2S3.
    pub i2s3_src: I2sClockSource,
}

impl Default for Pllx {
    fn default() -> Self {
        Self {
            prediv2: PllPreDiv::DIV1,
            pll2: None,
            pll3: None,
            i2s2_src: I2sClockSource::Sysclk,
            i2s3_src: I2sClockSource::Sysclk,
        }
    }
}

/// Clock of an I2S interface (I2S2SRC, I2S3SRC).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum I2sClockSource {
    /// SYSCLK, the reset value.
    #[default]
    Sysclk,
    /// The PLL3 VCO, twice the PLL3 output. Needs [`Pllx::pll3`].
    Pll3Vco,
}

#[derive(Clone, Copy, PartialEq)]
// USBHSPLLSRC bits in rcc_cfgr2
pub enum HsPllSource {
    HSI,
    HSE,
}

// TODO: should be in PAC
// USBHSDIV bits in rcc_cfgr2
#[derive(Clone, Copy, PartialEq)]
pub enum HsPllPrescaler {
    DIV1 = 0b000,
    DIV2 = 0b001,
    DIV3 = 0b010,
    DIV4 = 0b011,
    DIV5 = 0b100,
    DIV6 = 0b101,
    DIV7 = 0b110,
    DIV8 = 0b111,
}

impl Div<HsPllPrescaler> for Hertz {
    type Output = Hertz;
    fn div(self, rhs: HsPllPrescaler) -> Hertz {
        Hertz(self.0 / (rhs as u32 + 1))
    }
}

#[derive(Clone, Copy, PartialEq)]
pub enum HsPllRef {
    _3M = 0b00,
    _4M = 0b01,
    _8M = 0b10,
    _5M = 0b11,
}

#[derive(Clone, Copy)]
pub struct HsPll {
    pub pre: HsPllPrescaler,
}

pub struct Config {
    // won't close hsi
    // pub hsi: bool,
    pub hse: Option<super::Hse>,
    pub sys: Sysclk,

    pub pll_src: PllSource,
    pub pll: Option<Pll>,

    /// PLL2, PLL3 and the I2S clock sources. `None` leaves their settings as they are; they run
    /// from the HSE, which `hse: None` turns off.
    pub pllx: Option<Pllx>,

    pub ahb_pre: AHBPrescaler,
    pub apb1_pre: APBPrescaler,
    pub apb2_pre: APBPrescaler,

    pub ls: super::LsConfig,

    pub hspll_src: HsPllSource,
    pub hspll: Option<HsPll>,
    // /// Per-peripheral kernel clock selection muxes
    // pub mux: super::mux::ClockMux,
}

impl Config {
    pub const SYSCLK_FREQ_96MHZ_HSE: Config = {
        Config {
            hse: Some(super::Hse {
                freq: Hertz(8_000_000),
                mode: super::HseMode::Oscillator,
            }),
            sys: Sysclk::PLL,
            pll_src: PllSource::HSE,
            pll: Some(Pll {
                prediv: PllPreDiv::DIV1,
                mul: PllMul::MUL12,
            }),

            pllx: None,
            ahb_pre: AHBPrescaler::DIV1,
            apb1_pre: APBPrescaler::DIV1,
            apb2_pre: APBPrescaler::DIV1,
            ls: super::LsConfig::default_lsi(),
            hspll_src: HsPllSource::HSE,
            hspll: Some(HsPll {
                pre: HsPllPrescaler::DIV2,
            }),
        }
    };
    pub const SYSCLK_FREQ_144MHZ_HSE: Config = {
        Config {
            hse: Some(super::Hse {
                freq: Hertz(8_000_000),
                mode: super::HseMode::Oscillator,
            }),
            sys: Sysclk::PLL,
            pll_src: PllSource::HSE,
            pll: Some(Pll {
                prediv: PllPreDiv::DIV1,
                mul: PllMul::MUL18,
            }),
            pllx: None,
            ahb_pre: AHBPrescaler::DIV1,
            apb1_pre: APBPrescaler::DIV1,
            apb2_pre: APBPrescaler::DIV1,
            ls: super::LsConfig::default_lsi(),
            hspll_src: HsPllSource::HSE,
            hspll: Some(HsPll {
                pre: HsPllPrescaler::DIV2,
            }),
        }
    };
    pub const SYSCLK_FREQ_144MHZ_HSI: Config = {
        Config {
            hse: None,
            sys: Sysclk::PLL,
            pll_src: PllSource::HSI,
            pll: Some(Pll {
                prediv: PllPreDiv::DIV1,
                mul: PllMul::MUL18,
            }),
            pllx: None,
            ahb_pre: AHBPrescaler::DIV1,
            apb1_pre: APBPrescaler::DIV1,
            apb2_pre: APBPrescaler::DIV1,
            ls: super::LsConfig::default_lsi(),
            hspll_src: HsPllSource::HSI,
            hspll: Some(HsPll {
                pre: HsPllPrescaler::DIV2,
            }),
        }
    };
    pub const SYSCLK_FREQ_96MHZ_HSI: Config = {
        Config {
            hse: None,
            sys: Sysclk::PLL,
            pll_src: PllSource::HSI,
            pll: Some(Pll {
                prediv: PllPreDiv::DIV1,
                mul: PllMul::MUL12,
            }),
            pllx: None,
            ahb_pre: AHBPrescaler::DIV1,
            apb1_pre: APBPrescaler::DIV4, // 24MHz
            apb2_pre: APBPrescaler::DIV4,
            ls: super::LsConfig::default_lsi(),
            hspll_src: HsPllSource::HSI,
            hspll: Some(HsPll {
                pre: HsPllPrescaler::DIV2,
            }),
        }
    };
}

impl Default for Config {
    fn default() -> Self {
        Self {
            // hsi: true,
            hse: None,
            sys: Sysclk::HSI,
            pll_src: PllSource::HSI,
            pll: None,
            pllx: None,
            ahb_pre: AHBPrescaler::DIV1,
            apb1_pre: APBPrescaler::DIV1,
            apb2_pre: APBPrescaler::DIV1,
            ls: super::LsConfig::default(),
            hspll_src: HsPllSource::HSE,
            hspll: None,
        }
    }
}

/// Polls a clock ready or switch flag, with the bound `rcc::v4x7` uses: a crystal that does not
/// start, or an HSE mode that does not match the board, panics instead of hanging `init`.
fn wait_for(mut ready: impl FnMut() -> bool) {
    for _attempt in 0..1_000_000 {
        if ready() {
            return;
        }
    }
    panic!("RCC: clock startup or switch timed out");
}

/// Runs the Flash at full speed, or at half speed as after a reset. FLASH_CTLR only takes a write
/// while unlocked; it is locked again afterwards.
unsafe fn set_flash_full_speed(full: bool) {
    if FLASH.ctlr().read().sckmode() != full {
        crate::flash::unlock();
        FLASH.ctlr().modify(|w| w.set_sckmode(full));
        crate::flash::lock();
    }
}

/// Rejects, before `init` writes any register, PLL2 and PLL3 settings that it cannot apply.
#[cfg(d8c)]
fn validate_pllx(hse: Option<Hertz>, pllx: Pllx) {
    // Limits from the datasheet: PLL inputs 3 to 25 MHz, PLL2 output 30 to 75 MHz, PLL3 output 30
    // to 100 MHz.
    if pllx.pll2.is_some() || pllx.pll3.is_some() {
        let hse = hse.expect("RCC: PLL2 and PLL3 run from the HSE, but no HSE is set");
        assert!(
            Rate::hz(hse)
                .div(prediv_value(pllx.prediv2))
                .within(3_000_000, 25_000_000),
            "RCC: the PLL2 and PLL3 input, HSE / pllx.prediv2, must be 3 to 25 MHz"
        );
        if let Some(mul) = pllx.pll2 {
            assert!(
                pllx_rate(hse, pllx.prediv2, mul).within(30_000_000, 75_000_000),
                "RCC: PLL2 must run at 30 to 75 MHz"
            );
        }
        if let Some(mul) = pllx.pll3 {
            assert!(
                pllx_rate(hse, pllx.prediv2, mul).within(30_000_000, 100_000_000),
                "RCC: PLL3 must run at 30 to 100 MHz"
            );
        }
    }
    if pllx.i2s2_src == I2sClockSource::Pll3Vco || pllx.i2s3_src == I2sClockSource::Pll3Vco {
        assert!(
            pllx.pll3.is_some(),
            "RCC: an I2S clock source is the PLL3 VCO, but pllx.pll3 is not set"
        );
    }
}

/// Rejects, before `init` writes any register, a main PLL fed by PLL2 that it cannot apply.
#[cfg(d8c)]
fn validate_pll2_source(config: &Config, pll: Pll) {
    // Limits from the datasheet: PLL input 3 to 25 MHz, main PLL output 18 to 144 MHz.
    let input = pll2_rate(config)
        .expect("RCC: the PLL source is PLL2, but pllx.pll2 is not set")
        .div(prediv_value(pll.prediv));
    assert!(
        input.within(3_000_000, 25_000_000),
        "RCC: the PLL input, PLL2 / pll.prediv, must be 3 to 25 MHz"
    );
    assert!(
        input.mul_x2(pll_mul_x2(pll.mul)).within(18_000_000, 144_000_000),
        "RCC: the PLL must run at 18 to 144 MHz"
    );
}

/// PLL2 output as `config` sets it, if it sets PLL2 and the HSE.
#[cfg(d8c)]
fn pll2_rate(config: &Config) -> Option<Rate> {
    let pllx = config.pllx?;
    Some(pllx_rate(config.hse?.freq, pllx.prediv2, pllx.pll2?))
}

/// The PLL3 output the built-in 10M Ethernet PHY needs (reference manual §27.1.4.5.1).
#[cfg(emac_v1)]
const PHY_PLL3_HZ: u32 = 60_000_000;

/// Who gives the built-in Ethernet PHY its 60 MHz PLL3 clock, as the last `init` left it.
#[cfg(emac_v1)]
#[derive(Clone, Copy, PartialEq)]
pub(crate) enum PhyPll3 {
    /// `init` had no `pllx`: the Ethernet driver sets PLL3 itself.
    Driver,
    /// `init` set PLL3 to 60 MHz from `pllx`.
    Ready,
    /// `init` had `pllx` without PLL3 at 60 MHz.
    Missing,
}

#[cfg(emac_v1)]
static PHY_PLL3: AtomicU32 = AtomicU32::new(PhyPll3::Driver as u32);

/// Whether `pllx` runs PLL3 at the 60 MHz the built-in Ethernet PHY needs.
#[cfg(emac_v1)]
fn pll3_for_phy(hse: Option<Hertz>, pllx: Pllx) -> bool {
    match (hse, pllx.pll3) {
        (Some(hse), Some(mul)) => pllx_rate(hse, pllx.prediv2, mul).within(PHY_PLL3_HZ, PHY_PLL3_HZ),
        _ => false,
    }
}

#[cfg(emac_v1)]
pub(crate) fn phy_pll3() -> PhyPll3 {
    match PHY_PLL3.load(Ordering::Relaxed) {
        x if x == PhyPll3::Ready as u32 => PhyPll3::Ready,
        x if x == PhyPll3::Missing as u32 => PhyPll3::Missing,
        _ => PhyPll3::Driver,
    }
}

#[allow(unused_variables)]
pub(crate) unsafe fn init(config: Config) {
    #[cfg(d8c)]
    if let Some(pllx) = config.pllx {
        validate_pllx(config.hse.map(|hse| hse.freq), pllx);
    }
    #[cfg(d8c)]
    if let (PllSource::PLL2, Some(pll)) = (config.pll_src, config.pll) {
        validate_pll2_source(&config, pll);
    }
    #[cfg(emac_v1)]
    let phy_pll3 = match config.pllx {
        None => PhyPll3::Driver,
        Some(pllx) if pll3_for_phy(config.hse.map(|hse| hse.freq), pllx) => PhyPll3::Ready,
        Some(_) => PhyPll3::Missing,
    };
    #[cfg(emac_v1)]
    PHY_PLL3.store(phy_pll3 as u32, Ordering::Relaxed);

    // Half speed while the clocks change: a program that started this one without a reset may have
    // left the Flash at full speed.
    set_flash_full_speed(false);

    // Configure HSI
    // With `pllx`, a bootloader may have turned HSI off: the wait below would then time out.
    #[cfg(d8c)]
    if config.pllx.is_some() {
        RCC.ctlr().modify(|w| w.set_hsion(true));
    }
    wait_for(|| RCC.ctlr().read().hsirdy());

    #[cfg(pwr_v3)]
    super::ls::init_ls(&config.ls);
    let hsi = Some(HSI_FREQUENCY);

    // With `pllx`, run from HSI and stop the main PLL, PLL2 and PLL3 before changing any of them. A
    // bootloader may have left SYSCLK on the main PLL, fed by the HSE or by PLL2, and a PLL's
    // dividers and multiplier (PREDIV2 for both PLL2 and PLL3) may only change while it is off. SW
    // is written even when SWS already reads HSI: a bootloader may have asked for the PLL while it
    // was still locking, and that switch would complete in the middle of the changes below.
    #[cfg(d8c)]
    if config.pllx.is_some() {
        RCC.cfgr0().modify(|w| w.set_sw(Sysclk::HSI));
        wait_for(|| RCC.cfgr0().read().sws() == Sysclk::HSI);
        RCC.ctlr().modify(|w| {
            w.set_pllon(false);
            w.set_pll2on(false);
            w.set_pll3on(false);
        });
        wait_for(|| {
            let ctlr = RCC.ctlr().read();
            !ctlr.pllrdy() && !ctlr.pll2rdy() && !ctlr.pll3rdy()
        });
    }

    // Configure HSE
    let hse = match config.hse {
        None => {
            RCC.ctlr().modify(|w| w.set_hseon(false));
            None
        }
        // With `pllx`, SYSCLK runs from HSI and every PLL is off. HSEBYP may only change while the
        // HSE is off: restart the HSE only to change its mode.
        #[cfg(d8c)]
        Some(hse) if config.pllx.is_some() => {
            let bypass = hse.mode != super::HseMode::Oscillator;
            let ctlr = RCC.ctlr().read();
            if !ctlr.hseon() || ctlr.hsebyp() != bypass {
                RCC.ctlr().modify(|w| w.set_hseon(false));
                wait_for(|| !RCC.ctlr().read().hserdy());
                RCC.ctlr().modify(|w| w.set_hsebyp(bypass));
                RCC.ctlr().modify(|w| w.set_hseon(true));
            }
            wait_for(|| RCC.ctlr().read().hserdy());
            Some(hse.freq)
        }
        Some(hse) => {
            RCC.ctlr().modify(|w| w.set_hsebyp(hse.mode != super::HseMode::Oscillator));
            RCC.ctlr().modify(|w| w.set_hseon(true));
            wait_for(|| RCC.ctlr().read().hserdy());
            Some(hse.freq)
        }
    };

    // Configure PLL2 and PLL3, all PLLs being off
    #[cfg(d8c)]
    if let Some(pllx) = config.pllx {
        RCC.cfgr2().modify(|w| {
            w.set_prediv2(pllx.prediv2);
            if let Some(mul) = pllx.pll2 {
                w.set_pll2mul(mul);
            }
            if let Some(mul) = pllx.pll3 {
                w.set_pll3mul(mul);
            }
        });
        if pllx.pll2.is_some() {
            RCC.ctlr().modify(|w| w.set_pll2on(true));
            wait_for(|| RCC.ctlr().read().pll2rdy());
        }
        if pllx.pll3.is_some() {
            RCC.ctlr().modify(|w| w.set_pll3on(true));
            wait_for(|| RCC.ctlr().read().pll3rdy());
        }
        RCC.cfgr2().modify(|w| {
            w.set_i2s2src(pllx.i2s2_src == I2sClockSource::Pll3Vco);
            w.set_i2s3src(pllx.i2s3_src == I2sClockSource::Pll3Vco);
        });
    }

    // Configure PLL
    let pll_clk = {
        // Disable PLL
        RCC.ctlr().modify(|w| w.set_pllon(false));
        if let Some(pll) = config.pll {
            // The PLL output, computed exactly and rounded down once, and whether it is exact
            let (vco_freq, vco_exact) = match config.pll_src {
                PllSource::HSI => pll_rate(hsi.unwrap(), pll).exact_hertz(),
                PllSource::HSE => pll_rate(hse.unwrap(), pll).exact_hertz(),
                // `validate_pll2_source` checked that PLL2 is set and the PLL runs at most at 144 MHz
                #[cfg(d8c)]
                PllSource::PLL2 => pll2_rate(&config)
                    .unwrap()
                    .div(prediv_value(pll.prediv))
                    .mul_x2(pll_mul_x2(pll.mul))
                    .exact_hertz(),
            };

            // Usb clock must be 48MHz
            let usb_pre = if vco_exact { calc_usbpre(vco_freq) } else { None };
            if let Some(usb_pre) = usb_pre {
                RCC.cfgr0().modify(|w| w.set_usbpre(usb_pre));
            }
            // TODO: handle USBHS clk

            RCC.cfgr0().modify(|w| w.set_pllmul(pll.mul));

            match config.pll_src {
                PllSource::HSI => {
                    RCC.cfgr0().modify(|w| w.set_pllsrc(false)); // use HSI or HSI/2
                    match pll.prediv {
                        PllPreDiv::DIV1 => EXTEND.ctr().modify(|w| w.set_pll_hsi_pre(true)), // set no divided
                        PllPreDiv::DIV2 => EXTEND.ctr().modify(|w| w.set_pll_hsi_pre(false)),
                        _ => panic!(
                            "If HSI is selected as the PLL source (PLLSRC), only dividers DIV1 and DIV2 are available"
                        ),
                    }
                }
                #[cfg(d8c)]
                PllSource::HSE => {
                    RCC.cfgr0().modify(|w| w.set_pllsrc(true));
                    RCC.cfgr2().modify(|w| {
                        w.set_prediv1src(false); // HSE
                        w.set_prediv1(pll.prediv);
                    });
                }
                #[cfg(d8c)]
                PllSource::PLL2 => {
                    RCC.cfgr0().modify(|w| w.set_pllsrc(true));
                    RCC.cfgr2().modify(|w| {
                        w.set_prediv1src(true); // PLL2
                        w.set_prediv1(pll.prediv);
                    });
                }
                // FV203/V303
                #[cfg(any(d6, all(d8, not(ch32v2))))]
                PllSource::HSE => {
                    RCC.cfgr0().modify(|w| w.set_pllsrc(true));
                    match pll.prediv {
                        PllPreDiv::DIV1 => RCC.cfgr0().modify(|w| w.set_pllxtpre(false)),
                        PllPreDiv::DIV2 => RCC.cfgr0().modify(|w| w.set_pllxtpre(true)),
                        _ => panic!(),
                    }
                }
                // CH32V20x_D8
                #[cfg(all(ch32v2, d8))]
                PllSource::HSE => {
                    RCC.cfgr0().modify(|w| w.set_pllsrc(true));
                    match pll.prediv {
                        PllPreDiv::DIV4 => RCC.cfgr0().modify(|w| w.set_pllxtpre(false)),
                        PllPreDiv::DIV8 => RCC.cfgr0().modify(|w| w.set_pllxtpre(true)),
                        _ => panic!(),
                    }
                }
                // CH32F20x_D8W、、CH32V20x_D8W
                #[cfg(d8w)]
                PllSource::HSE => {
                    RCC.cfgr0().modify(|w| w.set_pllsrc(true));
                    match pll.prediv {
                        // When using USB and ETH together, the HSE frequency must be 32MHz
                        PllPreDiv::DIV2 if usb_pre == Some(Usbpre::DIV5) => {}
                        PllPreDiv::DIV4 => RCC.cfgr0().modify(|w| w.set_pllxtpre(false)),
                        PllPreDiv::DIV8 => RCC.cfgr0().modify(|w| w.set_pllxtpre(true)),
                        _ => panic!(),
                    }
                }
            }

            // Enable PLL
            RCC.ctlr().modify(|w| w.set_pllon(true));
            wait_for(|| RCC.ctlr().read().pllrdy());

            Some(vco_freq)
        } else {
            None
        }
    };

    // Configure HSPLL for USBHS

    #[cfg(d8c)]
    if let Some(hspll) = config.hspll {
        // Disable HSPLL
        RCC.cfgr2().modify(|w| w.set_usbhs_pllalive(false));
        let hspll_src = match config.hspll_src {
            HsPllSource::HSI => hsi.unwrap(),
            HsPllSource::HSE => hse.unwrap(),
        };
        let in_freq = hspll_src / hspll.pre;
        let ref_clk = match in_freq {
            Hertz(3_000_000) => HsPllRef::_3M,
            Hertz(4_000_000) => HsPllRef::_4M,
            Hertz(8_000_000) => HsPllRef::_8M,
            Hertz(5_000_000) => HsPllRef::_5M,
            _ => panic!(),
        };

        RCC.cfgr2().modify(|w| {
            w.set_usbhs_prediy(hspll.pre as u8);
            w.set_usbhs_ckpef_sel(ref_clk as u8);
            w.set_usbhs_pll_src(if config.hspll_src == HsPllSource::HSI {
                true
            } else {
                false
            });
            w.set_usbhs_clk_src(true);
        });
        RCC.cfgr2().modify(|w| w.set_usbhs_pllalive(true));
    };

    // Configure sysclk
    let sys = match config.sys {
        Sysclk::HSI => hsi.unwrap(),
        Sysclk::HSE => hse.unwrap(),
        Sysclk::PLL => pll_clk.unwrap(),
        _ => unreachable!(),
    };
    let hclk = sys / config.ahb_pre;
    let (pclk1, pclk1_tim) = calc_pclk(hclk, config.apb1_pre);
    let (pclk2, pclk2_tim) = calc_pclk(hclk, config.apb2_pre);

    RCC.cfgr0().modify(|w| {
        w.set_sw(config.sys);
        w.set_hpre(config.ahb_pre);
        w.set_ppre1(config.apb1_pre);
        w.set_ppre2(config.apb2_pre);
    });
    wait_for(|| RCC.cfgr0().read().sws() == config.sys);

    refresh_clocks(config.hse.map(|h| h.freq));

    // The Flash clock is limited to 60 MHz (reference manual §32.4.4). SYSCLK is read back: a PLL
    // left running may have kept another setting. It is rounded down: 60 MHz must also be exact.
    let (sysclk, exact) = sysclk_rate(config.sys, config.hse.map(|h| h.freq)).exact_hertz();
    set_flash_full_speed(sysclk.0 < 60_000_000 || (sysclk.0 == 60_000_000 && exact));
}

/// HSE frequency last given to `init` or `refresh`, 0 when unknown. PLL3 runs only from the HSE:
/// its frequency cannot be read back without it.
#[cfg(all(d8c, any(i2s_spi2, i2s_spi3)))]
static HSE_HZ: AtomicU32 = AtomicU32::new(0);

pub(crate) unsafe fn refresh_clocks(hse: Option<Hertz>) {
    // Read first: a refusal (an HSE frequency needed but not given) changes nothing.
    let clocks = clocks_from_registers(hse);
    #[cfg(all(d8c, any(i2s_spi2, i2s_spi3)))]
    HSE_HZ.store(hse.map_or(0, |hse| hse.0), Ordering::Relaxed);
    super::set_clocks(clocks);
}

/// Clock of I2S2 (reference manual §3.3.5.8 and §20.3.3): SYSCLK, or on chips with PLL3 the PLL3
/// VCO (twice the PLL3 output) when [`Pllx::i2s2_src`] selects it. It is not PCLK1, the clock of
/// the SPI2 block.
///
/// `None` when I2S2 runs from PLL3 but PLL3 is not locked, or the HSE frequency is unknown: pass it
/// in [`Config::hse`] or to [`refresh`](super::refresh).
#[cfg(i2s_spi2)]
pub fn i2s2_frequency() -> Option<Hertz> {
    #[cfg(d8c)]
    if RCC.cfgr2().read().i2s2src() {
        return pll3_vco_frequency();
    }
    Some(super::clocks().sysclk)
}

/// Clock of I2S3 (reference manual §3.3.5.8 and §20.3.3): SYSCLK, or on chips with PLL3 the PLL3
/// VCO (twice the PLL3 output) when [`Pllx::i2s3_src`] selects it. It is not PCLK1, the clock of
/// the SPI3 block.
///
/// `None` when I2S3 runs from PLL3 but PLL3 is not locked, or the HSE frequency is unknown: pass it
/// in [`Config::hse`] or to [`refresh`](super::refresh).
#[cfg(i2s_spi3)]
pub fn i2s3_frequency() -> Option<Hertz> {
    #[cfg(d8c)]
    if RCC.cfgr2().read().i2s3src() {
        return pll3_vco_frequency();
    }
    Some(super::clocks().sysclk)
}

/// The PLL3 VCO, twice the PLL3 output, if PLL3 is locked and the HSE frequency is known.
#[cfg(all(d8c, any(i2s_spi2, i2s_spi3)))]
fn pll3_vco_frequency() -> Option<Hertz> {
    let hse = HSE_HZ.load(Ordering::Relaxed);
    if hse == 0 || !RCC.ctlr().read().pll3rdy() {
        return None;
    }
    let cfgr2 = RCC.cfgr2().read();
    let pll3 = pllx_rate(Hertz(hse), cfgr2.prediv2(), cfgr2.pll3mul());
    // Twice the PLL3 output, rounded down once
    Some(pll3.mul_x2(4).hertz())
}

fn clocks_from_registers(hse: Option<Hertz>) -> super::Clocks {
    let cfgr = RCC.cfgr0().read();
    let sys = sysclk_rate(cfgr.sws(), hse).hertz();
    let hclk = sys / cfgr.hpre();
    let (pclk1, pclk1_tim) = calc_pclk(hclk, cfgr.ppre1());
    let (pclk2, pclk2_tim) = calc_pclk(hclk, cfgr.ppre2());
    super::Clocks {
        sysclk: sys,
        hclk,
        pclk1,
        pclk2,
        pclk1_tim,
        pclk2_tim,
    }
}

fn sysclk_rate(sw: Sysclk, hse: Option<Hertz>) -> Rate {
    let cfgr = RCC.cfgr0().read();
    match sw {
        Sysclk::HSI => Rate::hz(HSI_FREQUENCY),
        Sysclk::HSE => Rate::hz(hse.expect("RCC: HSE frequency required")),
        Sysclk::PLL => {
            let pll_src = if cfgr.pllsrc() {
                // On chips with PLL2, PREDIV1SRC chooses the HSE or PLL2
                #[cfg(d8c)]
                if RCC.cfgr2().read().prediv1src() {
                    PllSource::PLL2
                } else {
                    PllSource::HSE
                }
                #[cfg(not(d8c))]
                PllSource::HSE
            } else {
                PllSource::HSI
            };
            let input = match pll_src {
                PllSource::HSI => {
                    if EXTEND.ctr().read().pll_hsi_pre() {
                        Rate::hz(HSI_FREQUENCY)
                    } else {
                        Rate::hz(HSI_FREQUENCY).div(2)
                    }
                }
                PllSource::HSE => {
                    let hse = Rate::hz(hse.expect("RCC: HSE frequency required"));
                    #[cfg(d8c)]
                    {
                        hse.div(prediv_value(RCC.cfgr2().read().prediv1()))
                    }
                    #[cfg(any(d6, all(d8, not(ch32v2))))]
                    {
                        if cfgr.pllxtpre() {
                            hse.div(2)
                        } else {
                            hse
                        }
                    }
                    #[cfg(all(ch32v2, d8))]
                    {
                        if cfgr.pllxtpre() {
                            hse.div(8)
                        } else {
                            hse.div(4)
                        }
                    }
                    #[cfg(d8w)]
                    {
                        // USBPRE = 0b11, set for a 240 MHz PLL, also feeds the PLL with HSE/2.
                        if cfgr.usbpre() == Usbpre::DIV5 {
                            hse.div(2)
                        } else if cfgr.pllxtpre() {
                            hse.div(8)
                        } else {
                            hse.div(4)
                        }
                    }
                }
                #[cfg(d8c)]
                PllSource::PLL2 => {
                    // HSE / PREDIV2 x PLL2MUL / PREDIV1 x PLLMUL
                    let cfgr2 = RCC.cfgr2().read();
                    let hse = hse.expect("RCC: HSE frequency required");
                    return pllx_rate(hse, cfgr2.prediv2(), cfgr2.pll2mul())
                        .div(prediv_value(cfgr2.prediv1()))
                        .mul_x2(pll_mul_x2(cfgr.pllmul()));
                }
            };
            // The PLL input x PLLMUL
            input.mul_x2(pll_mul_x2(cfgr.pllmul()))
        }
        _ => Rate::hz(HSI_FREQUENCY),
    }
}

fn calc_pclk<D>(hclk: Hertz, ppre: D) -> (Hertz, Hertz)
where
    Hertz: ops::Div<D, Output = Hertz>,
{
    let pclk = hclk / ppre;
    let pclk_tim = super::apb_timer_clk(hclk, pclk, true);
    (pclk, pclk_tim)
}

fn calc_usbpre(pllclk: Hertz) -> Option<Usbpre> {
    // output 48MHz
    match pllclk.0 {
        48_000_000 => Some(Usbpre::DIV1),
        96_000_000 => Some(Usbpre::DIV2),
        144_000_000 => Some(Usbpre::DIV3),
        #[cfg(d8w)]
        240_000_000 => Some(Usbpre::DIV5),
        _ => None,
    }
}

/// A PLL clock kept exactly as `hz * mul / den` Hz: dividers only multiply into `den`, so USBPRE,
/// the Flash mode and the range checks use the exact value. `mul` and `den` stay below 2048 (at
/// most two dividers up to 16 and two multipliers up to x20, kept times two), and no 64-bit
/// division is needed.
#[derive(Clone, Copy)]
struct Rate {
    hz: u32,
    mul: u32,
    den: u32,
}

impl Rate {
    fn hz(freq: Hertz) -> Self {
        Self {
            hz: freq.0,
            mul: 1,
            den: 1,
        }
    }

    fn div(self, divider: u32) -> Self {
        Self {
            den: self.den * divider,
            ..self
        }
    }

    /// Multiplies by `mul_x2 / 2`.
    fn mul_x2(self, mul_x2: u32) -> Self {
        Self {
            mul: self.mul * mul_x2,
            den: self.den * 2,
            ..self
        }
    }

    /// Whether `min_hz <= self <= max_hz`, compared exactly.
    #[cfg(d8c)]
    fn within(self, min_hz: u32, max_hz: u32) -> bool {
        let num = self.hz as u64 * self.mul as u64;
        min_hz as u64 * self.den as u64 <= num && num <= max_hz as u64 * self.den as u64
    }

    /// Rounded down to whole hertz, and whether that is exact; `None` above `u32::MAX` Hz.
    fn split(self) -> Option<(Hertz, bool)> {
        // hz * mul / den = (hz / den) * mul + (hz % den) * mul / den, the last product below 2^22
        let rem = (self.hz % self.den) * self.mul;
        let whole = (self.hz / self.den).checked_mul(self.mul)?;
        let whole = whole.checked_add(rem / self.den)?;
        Some((Hertz(whole), rem % self.den == 0))
    }

    /// Rounded down to whole hertz, and whether that is exact.
    fn exact_hertz(self) -> (Hertz, bool) {
        match self.split() {
            Some(rounded) => rounded,
            None => panic!("RCC: a clock above u32::MAX Hz: check the HSE frequency"),
        }
    }

    /// Rounded down to whole hertz.
    fn hertz(self) -> Hertz {
        self.exact_hertz().0
    }
}

fn prediv_value(prediv: PllPreDiv) -> u32 {
    prediv as u32 + 1
}

/// PLL2MUL and PLL3MUL times two, by field value: x2.5, x12.5, x4 to x16, x20.
#[cfg(d8c)]
const PLLX_MUL_X2: [u8; 16] = [5, 25, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30, 32, 40];

/// PLL2 or PLL3 output: HSE / PREDIV2 x multiplier.
#[cfg(d8c)]
fn pllx_rate(hse: Hertz, prediv2: PllPreDiv, mul: PllxMul) -> Rate {
    Rate::hz(hse)
        .div(prediv_value(prediv2))
        .mul_x2(PLLX_MUL_X2[mul as usize] as u32)
}

/// Main PLL output from the HSE or the HSI: `source / pll.prediv x pll.mul`.
fn pll_rate(source: Hertz, pll: Pll) -> Rate {
    Rate::hz(source)
        .div(prediv_value(pll.prediv))
        .mul_x2(pll_mul_x2(pll.mul))
}

/// Main PLL multiplier times two, so that x6.5 stays a whole number.
fn pll_mul_x2(mul: PllMul) -> u32 {
    match mul {
        PllMul::MUL15 => 30,
        PllMul::MUL16 => 32,
        PllMul::MUL18 => 36,
        #[cfg(d8c)]
        PllMul::MUL6_5 => 13,
        // All the others are covered by this case
        _ => (mul as u32 + 2) * 2,
    }
}

impl ops::Div<PllPreDiv> for Hertz {
    type Output = Hertz;
    fn div(self, rhs: PllPreDiv) -> Hertz {
        Hertz(self.0 / (rhs as u32 + 1))
    }
}

impl ops::Mul<PllMul> for Hertz {
    type Output = Hertz;
    fn mul(self, rhs: PllMul) -> Hertz {
        match rhs {
            PllMul::MUL15 => Hertz(self.0 * 15),
            PllMul::MUL16 => Hertz(self.0 * 16),
            PllMul::MUL18 => Hertz(self.0 * 18),
            #[cfg(d8c)]
            PllMul::MUL6_5 => Hertz(self.0 * 13 / 2),
            // All the others are covered by this case
            _ => Hertz(self.0 * (rhs as u32 + 2)),
        }
    }
}

impl ops::Div<AHBPrescaler> for Hertz {
    type Output = Hertz;
    fn div(self, rhs: AHBPrescaler) -> Hertz {
        match rhs {
            AHBPrescaler::DIV1 => self,
            AHBPrescaler::DIV2 => Hertz(self.0 >> 1),
            AHBPrescaler::DIV4 => Hertz(self.0 >> 2),
            AHBPrescaler::DIV8 => Hertz(self.0 >> 3),
            AHBPrescaler::DIV16 => Hertz(self.0 >> 4),
            AHBPrescaler::DIV64 => Hertz(self.0 >> 6),
            AHBPrescaler::DIV128 => Hertz(self.0 >> 7),
            AHBPrescaler::DIV256 => Hertz(self.0 >> 8),
            AHBPrescaler::DIV512 => Hertz(self.0 >> 9),
            _ => self,
        }
    }
}

impl ops::Div<APBPrescaler> for Hertz {
    type Output = Hertz;
    fn div(self, rhs: APBPrescaler) -> Hertz {
        let raw = rhs as u32;
        if raw >= 0b100 {
            // 2, 4, 8, 16
            let d = raw - 0b100 + 1;
            Hertz(self.0 >> d)
        } else {
            // DIV1
            self
        }
    }
}
