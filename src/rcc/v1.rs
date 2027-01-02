//! RCC init for CH32V1, CH32L1.
//!
//! Differences:
//!
//! - USBPre is 2bit in CH32L1, 1bit in CH32V1.
//! - PllMul is different.
//! - Flash latency is different.

use core::ops;

use crate::pac::rcc::vals::{
    Hpre as AHBPrescaler, PllMul, Pllsrc as PllSource, Ppre as APBPrescaler, Sw as Sysclk, Usbpre,
};
use crate::pac::{EXTEND, FLASH, RCC};
use crate::time::Hertz;

pub const HSI_FREQUENCY: Hertz = Hertz(8_000_000);
pub const LSI_FREQUENCY: Hertz = Hertz(40_000);

#[derive(Clone, Copy)]
pub enum PllPreDiv {
    DIV1 = 1,
    DIV2 = 2,
}

#[derive(Clone, Copy)]
pub struct Pll {
    /// PLL pre-divider
    pub prediv: PllPreDiv,

    /// PLL multiplication factor.
    pub mul: PllMul,
}

pub struct Config {
    pub hse: Option<super::Hse>,
    pub sys: Sysclk,

    pub pll_src: PllSource,
    pub pll: Option<Pll>,

    pub ahb_pre: AHBPrescaler,
    pub apb1_pre: APBPrescaler,
    pub apb2_pre: APBPrescaler,
}

impl Config {
    pub const SYSCLK_FREQ_48MHZ_HSE: Config = Self {
        hse: Some(super::Hse {
            freq: Hertz(8_000_000),
            mode: super::HseMode::Oscillator,
        }),
        sys: Sysclk::PLL,
        pll_src: PllSource::HSE,
        pll: Some(Pll {
            prediv: PllPreDiv::DIV1,
            mul: PllMul::MUL6,
        }),
        ahb_pre: AHBPrescaler::DIV1,
        apb1_pre: APBPrescaler::DIV1,
        apb2_pre: APBPrescaler::DIV1,
    };
    pub const SYSCLK_FREQ_72MHZ_HSE: Config = Self {
        hse: Some(super::Hse {
            freq: Hertz(8_000_000),
            mode: super::HseMode::Oscillator,
        }),
        sys: Sysclk::PLL,
        pll_src: PllSource::HSE,
        pll: Some(Pll {
            prediv: PllPreDiv::DIV1,
            mul: PllMul::MUL9,
        }),
        ahb_pre: AHBPrescaler::DIV1,
        apb1_pre: APBPrescaler::DIV2,
        apb2_pre: APBPrescaler::DIV2,
    };
    pub const SYSCLK_FREQ_96MHZ_HSE: Config = Self {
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
        ahb_pre: AHBPrescaler::DIV1,
        apb1_pre: APBPrescaler::DIV2,
        apb2_pre: APBPrescaler::DIV2,
    };
    pub const SYSCLK_FREQ_48MHZ_HSI: Config = Self {
        hse: None,
        sys: Sysclk::PLL,
        pll_src: PllSource::HSI,
        pll: Some(Pll {
            prediv: PllPreDiv::DIV1,
            mul: PllMul::MUL6,
        }),
        ahb_pre: AHBPrescaler::DIV1,
        apb1_pre: APBPrescaler::DIV1,
        apb2_pre: APBPrescaler::DIV1,
    };
    pub const SYSCLK_FREQ_72MHZ_HSI: Config = Self {
        hse: None,
        sys: Sysclk::PLL,
        pll_src: PllSource::HSI,
        pll: Some(Pll {
            prediv: PllPreDiv::DIV1,
            mul: PllMul::MUL9,
        }),
        ahb_pre: AHBPrescaler::DIV1,
        apb1_pre: APBPrescaler::DIV2,
        apb2_pre: APBPrescaler::DIV2,
    };
    pub const SYSCLK_FREQ_96MHZ_HSI: Config = Self {
        hse: None,
        sys: Sysclk::PLL,
        pll_src: PllSource::HSI,
        pll: Some(Pll {
            prediv: PllPreDiv::DIV1,
            mul: PllMul::MUL12,
        }),
        ahb_pre: AHBPrescaler::DIV1,
        apb1_pre: APBPrescaler::DIV2,
        apb2_pre: APBPrescaler::DIV2,
    };
}

impl Default for Config {
    fn default() -> Self {
        Self {
            hse: None,
            sys: Sysclk::HSI,
            pll_src: PllSource::HSI,
            pll: None,
            ahb_pre: AHBPrescaler::DIV1,
            apb1_pre: APBPrescaler::DIV1,
            apb2_pre: APBPrescaler::DIV1,
        }
    }
}

pub(crate) unsafe fn init(config: Config) {
    use super::handoff::{enable_hse, switch_to_hsi, wait_for};

    match config.sys {
        Sysclk::HSI => {}
        Sysclk::HSE => assert!(config.hse.is_some(), "RCC: HSE frequency required"),
        Sysclk::PLL => assert!(config.pll.is_some(), "RCC: PLL configuration required"),
        _ => panic!("RCC: invalid system clock source"),
    }

    if config.pll.is_some() && config.pll_src == PllSource::HSE {
        assert!(config.hse.is_some(), "RCC: HSE frequency required");
    }
    super::handoff::prepare_flash(2);
    switch_to_hsi();
    RCC.ctlr().modify(|w| w.set_pllon(false));
    wait_for(|| !RCC.ctlr().read().pllrdy());

    // L103 can inherit the 1 MHz HSI low-power mode and its separate
    // trim. Restore the normal 8 MHz setting before using HSI as PLL input.
    #[cfg(ch32l1)]
    if RCC.ctlr().read().hsilp() {
        RCC.ctlr().modify(|w| {
            w.set_hsilp(false);
            w.set_hsitrim(16);
        });
        wait_for(|| RCC.ctlr().read().hsirdy());
    }

    if let Some(hse) = config.hse {
        enable_hse(hse.mode);
    } else {
        RCC.ctlr().modify(|w| w.set_hseon(false));
    }

    let hse = config.hse.map(|h| h.freq);
    if let Some(pll) = config.pll {
        let pll_src = match config.pll_src {
            PllSource::HSI => HSI_FREQUENCY,
            PllSource::HSE => hse.unwrap(),
        };
        let numerator = pll_src * pll.mul;
        let divisor = pll.prediv as u32;

        // USB requires an exact PLL frequency.
        if let Some(usb_pre) = calc_usbpre(numerator / divisor).filter(|_| numerator.0 % divisor == 0) {
            RCC.cfgr0().modify(|w| w.set_usbpre(usb_pre));
        }

        RCC.cfgr0().modify(|w| w.set_pllmul(pll.mul));

        match config.pll_src {
            PllSource::HSI => {
                RCC.cfgr0().modify(|w| w.set_pllsrc(PllSource::HSI));
                match pll.prediv {
                    PllPreDiv::DIV1 => EXTEND.ctr().modify(|w| w.set_hsipre(true)),
                    PllPreDiv::DIV2 => EXTEND.ctr().modify(|w| w.set_hsipre(false)),
                }
            }
            PllSource::HSE => {
                RCC.cfgr0().modify(|w| w.set_pllsrc(PllSource::HSE));
                match pll.prediv {
                    PllPreDiv::DIV1 => RCC.cfgr0().modify(|w| w.set_pllxtpre(false)),
                    PllPreDiv::DIV2 => RCC.cfgr0().modify(|w| w.set_pllxtpre(true)),
                }
            }
        }

        RCC.ctlr().modify(|w| w.set_pllon(true));
        wait_for(|| RCC.ctlr().read().pllrdy());
    }

    RCC.cfgr0().modify(|w| {
        w.set_hpre(config.ahb_pre);
        w.set_ppre1(config.apb1_pre);
        w.set_ppre2(config.apb2_pre);
    });
    RCC.cfgr0().modify(|w| w.set_sw(config.sys));
    wait_for(|| RCC.cfgr0().read().sws() == config.sys);

    let (clocks, flash_hz) = clocks_from_registers(hse);
    // FLASH_ACTLR (both RMs §24.3.1): V103 uses SYSCLK, L103 uses HCLK.
    #[cfg(ch32v1)]
    let latency = match flash_hz {
        0..=24_000_000 => 0,
        24_000_001..=48_000_000 => 1,
        _ => 2,
    };
    #[cfg(ch32l1)]
    let latency = match flash_hz {
        0..=36_000_000 => 0,
        36_000_001..=64_000_000 => 1,
        _ => 2,
    };
    FLASH.actlr().modify(|w| w.set_latency(latency));
    super::set_clocks(clocks);
}

pub(crate) unsafe fn refresh_clocks(hse: Option<Hertz>) {
    super::set_clocks(clocks_from_registers(hse).0);
}

// Publish whole hertz, but round up for Flash. For example, a 6_857_143 Hz
// HSE divided by two and multiplied by seven exceeds 24 MHz by half a hertz.
fn clocks_from_registers(hse: Option<Hertz>) -> (super::Clocks, u32) {
    let cfgr = RCC.cfgr0().read();
    let (numerator, divisor) = match cfgr.sws() {
        Sysclk::HSI => (HSI_FREQUENCY, 1u32),
        Sysclk::HSE => (hse.expect("RCC: HSE frequency required"), 1),
        Sysclk::PLL => {
            let (input, div2) = match cfgr.pllsrc() {
                PllSource::HSI => (HSI_FREQUENCY, !EXTEND.ctr().read().hsipre()),
                PllSource::HSE => (hse.expect("RCC: HSE frequency required"), cfgr.pllxtpre()),
            };
            (input * cfgr.pllmul(), if div2 { 2 } else { 1 })
        }
        _ => unreachable!(),
    };
    let sys = numerator / divisor;
    let hclk = sys / cfgr.hpre();
    let (pclk1, pclk1_tim) = calc_pclk(hclk, cfgr.ppre1());
    let (pclk2, pclk2_tim) = calc_pclk(hclk, cfgr.ppre2());
    let clocks = super::Clocks {
        sysclk: sys,
        hclk,
        pclk1,
        pclk2,
        pclk1_tim,
        pclk2_tim,
    };
    #[cfg(ch32l1)]
    let divisor = divisor * ahb_divisor(cfgr.hpre());
    (clocks, numerator.0.div_ceil(divisor))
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
        #[cfg(ch32l1)]
        96_000_000 => Some(Usbpre::DIV2),
        72_000_000 => Some(Usbpre::DIV1_5),
        _ => None,
    }
}

impl ops::Div<PllPreDiv> for Hertz {
    type Output = Hertz;
    fn div(self, rhs: PllPreDiv) -> Hertz {
        match rhs {
            PllPreDiv::DIV1 => self,
            PllPreDiv::DIV2 => self / 2u32,
        }
    }
}

impl ops::Mul<PllMul> for Hertz {
    type Output = Hertz;
    fn mul(self, rhs: PllMul) -> Hertz {
        #[cfg(ch32v1)]
        match rhs {
            PllMul::MUL16_ALT => Hertz(self.0 * 16),
            _ => Hertz(self.0 * (rhs as u32 + 2)),
        }
        #[cfg(ch32l1)]
        match rhs {
            PllMul::MUL18 => Hertz(self.0 * 18),
            _ => Hertz(self.0 * (rhs as u32 + 2)),
        }
    }
}

fn ahb_divisor(pre: AHBPrescaler) -> u32 {
    match pre {
        AHBPrescaler::DIV2 => 2,
        AHBPrescaler::DIV4 => 4,
        AHBPrescaler::DIV8 => 8,
        AHBPrescaler::DIV16 => 16,
        AHBPrescaler::DIV64 => 64,
        AHBPrescaler::DIV128 => 128,
        AHBPrescaler::DIV256 => 256,
        AHBPrescaler::DIV512 => 512,
        _ => 1,
    }
}

impl ops::Div<AHBPrescaler> for Hertz {
    type Output = Hertz;
    fn div(self, rhs: AHBPrescaler) -> Hertz {
        self / ahb_divisor(rhs)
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
