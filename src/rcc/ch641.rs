//! RCC for CH641.
//!
//! - No HSE
//! - No PLLSRC selection, only HSI
//! - No PLLMUL selection, always *2
use core::ops;

use crate::pac::rcc::vals::{Hpre as AHBPrescaler, Ppre as APBPrescaler, Sw as Sysclk};
use crate::pac::{FLASH, RCC};
use crate::time::Hertz;

pub const HSI_FREQUENCY: Hertz = Hertz(24_000_000);

// Ref: CH641DS. Typical value: 400 kHz, min: 100 kHz, max: 700 kHz
pub const LSI_FREQUENCY: Hertz = Hertz(400_000);

pub struct Config {
    pub sys: Sysclk,
    // PLL is always HSI * 2
    pub ahb_pre: AHBPrescaler,
    // ADCPRE is actually splitted from APB2
    pub apb2_pre: APBPrescaler,
}
impl Config {
    pub const SYSCLK_FREQ_48MHZ_HSI: Config = Config {
        sys: Sysclk::PLL,
        ahb_pre: AHBPrescaler::DIV1,
        apb2_pre: APBPrescaler::DIV1,
    };
    pub const SYSCLK_FREQ_24MHZ_HSI: Config = Config {
        sys: Sysclk::HSI,
        ahb_pre: AHBPrescaler::DIV1,
        apb2_pre: APBPrescaler::DIV1,
    };
}
impl Default for Config {
    fn default() -> Self {
        Config {
            sys: Sysclk::HSI,
            ahb_pre: AHBPrescaler::DIV3,
            apb2_pre: APBPrescaler::DIV1,
        }
    }
}

pub(crate) unsafe fn init(config: Config) {
    use super::handoff::{switch_to_hsi, wait_for};

    assert!(
        matches!(config.sys, Sysclk::HSI | Sysclk::PLL),
        "RCC: invalid CH641 clock source"
    );

    // CH641RM §14.3.1 specifies latency against SYSCLK, before HPRE.
    super::handoff::prepare_flash(1);
    switch_to_hsi();
    RCC.ctlr().modify(|w| w.set_pllon(false));
    wait_for(|| !RCC.ctlr().read().pllrdy());

    if config.sys == Sysclk::PLL {
        RCC.ctlr().modify(|w| w.set_pllon(true));
        wait_for(|| RCC.ctlr().read().pllrdy());
    }

    RCC.cfgr0().modify(|w| {
        w.set_hpre(config.ahb_pre);
        w.set_ppre2(config.apb2_pre); // FIXME: this is undocumented, only for ADC2?
    });
    RCC.cfgr0().modify(|w| w.set_sw(config.sys));
    wait_for(|| RCC.cfgr0().read().sws() == config.sys);

    let clocks = clocks_from_registers();
    let latency = u8::from(clocks.sysclk.0 > 24_000_000);
    FLASH.actlr().modify(|w| w.set_latency(latency));
    super::set_clocks(clocks);
}

pub(crate) unsafe fn refresh_clocks(_hse: Option<Hertz>) {
    super::set_clocks(clocks_from_registers());
}

fn clocks_from_registers() -> super::Clocks {
    use crate::pac::rcc::vals::Sw as Sysclk;

    let cfgr = RCC.cfgr0().read();
    let sysclk = match cfgr.sws() {
        Sysclk::PLL => HSI_FREQUENCY.0 * 2,
        _ => HSI_FREQUENCY.0,
    };
    let hclk = hclk_hz(sysclk, cfgr.hpre());
    let pclk2 = Hertz(hclk) / cfgr.ppre2();
    super::Clocks {
        sysclk: Hertz(sysclk),
        hclk: Hertz(hclk),
        pclk1: Hertz(hclk),
        pclk2,
        pclk1_tim: Hertz(sysclk),
        pclk2_tim: Hertz(sysclk),
    }
}

fn hclk_hz(sysclk: u32, hpre: AHBPrescaler) -> u32 {
    match hpre {
        AHBPrescaler::DIV1 => sysclk,
        AHBPrescaler::DIV2 => sysclk / 2,
        AHBPrescaler::DIV3 => sysclk / 3,
        AHBPrescaler::DIV4 => sysclk / 4,
        AHBPrescaler::DIV5 => sysclk / 5,
        AHBPrescaler::DIV6 => sysclk / 6,
        AHBPrescaler::DIV7 => sysclk / 7,
        AHBPrescaler::DIV8 => sysclk / 8,
        AHBPrescaler::DIV16 => sysclk / 16,
        AHBPrescaler::DIV32 => sysclk / 32,
        AHBPrescaler::DIV64 => sysclk / 64,
        AHBPrescaler::DIV128 => sysclk / 128,
        AHBPrescaler::DIV256 => sysclk / 256,
        _ => sysclk,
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
