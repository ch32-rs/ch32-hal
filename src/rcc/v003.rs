use core::ops;

use crate::pac::rcc::vals::{Hpre as AHBPrescaler, Pllsrc as PllSource, Ppre as APBPrescaler, Sw as Sysclk};
use crate::pac::{AFIO, FLASH, RCC};
use crate::time::Hertz;

// CH32V003RM §3.4.2 and EVT RCC_PLLSRC use only bit 16. The PAC
// models a two-bit field with HSE = 3, but bit 17 is reserved.
const PLLSRC: u32 = 1 << 16;

pub const HSI_FREQUENCY: Hertz = Hertz(24_000_000);

pub const LSI_FREQUENCY: Hertz = Hertz(128_000);

pub struct Config {
    pub hse: Option<super::Hse>,
    pub sys: Sysclk,

    pub pll_src: PllSource,

    pub ahb_pre: AHBPrescaler,
    // ADCPRE is actually splitted from APB2
    pub apb2_pre: APBPrescaler,
}

impl Config {
    pub const SYSCLK_FREQ_48MHZ_HSI: Config = Config {
        hse: None,
        sys: Sysclk::PLL,
        pll_src: PllSource::HSI,
        ahb_pre: AHBPrescaler::DIV1,
        apb2_pre: APBPrescaler::DIV1,
    };

    pub const SYSCLK_FREQ_48MHZ_HSE: Config = Config {
        hse: Some(super::Hse {
            freq: Hertz(24_000_000),
            mode: super::HseMode::Oscillator,
        }),
        sys: Sysclk::PLL,
        pll_src: PllSource::HSE,
        ahb_pre: AHBPrescaler::DIV1,
        apb2_pre: APBPrescaler::DIV1,
    };

    pub const SYSCLK_FREQ_24MHZ_HSE: Config = Config {
        hse: Some(super::Hse {
            freq: Hertz(24_000_000),
            mode: super::HseMode::Oscillator,
        }),
        sys: Sysclk::HSE,
        pll_src: PllSource::HSE,
        ahb_pre: AHBPrescaler::DIV1,
        apb2_pre: APBPrescaler::DIV1,
    };
}

impl Default for Config {
    fn default() -> Self {
        Self {
            hse: None,
            sys: Sysclk::HSI,
            pll_src: PllSource::HSI,
            ahb_pre: AHBPrescaler::DIV3,
            apb2_pre: APBPrescaler::DIV1,
        }
    }
}

pub(crate) unsafe fn init(config: Config) {
    use super::handoff::{switch_to_hsi, wait_for};

    let needs_hse = match config.sys {
        Sysclk::HSI => false,
        Sysclk::HSE => true,
        Sysclk::PLL => match config.pll_src {
            PllSource::HSI => false,
            PllSource::HSE => true,
            _ => panic!("RCC: invalid PLL source"),
        },
        _ => panic!("RCC: invalid system clock source"),
    };
    let hse = needs_hse.then(|| config.hse.expect("RCC: HSE frequency required"));

    // CH32V003RM §16.3.1 specifies latency against SYSCLK, before HPRE.
    super::handoff::prepare_flash(1);
    switch_to_hsi();
    RCC.ctlr().modify(|w| w.set_pllon(false));
    wait_for(|| !RCC.ctlr().read().pllrdy());

    if let Some(hse) = hse {
        // Route the oscillator pins to HSE before enabling it.
        RCC.apb2pcenr().modify(|w| w.set_afioen(true));
        AFIO.pcfr1().modify(|w| w.set_pa12_rm(true));

        super::handoff::enable_hse(hse.mode);
    } else if config.hse.is_none() {
        RCC.ctlr().modify(|w| w.set_hseon(false));
    }

    if config.sys == Sysclk::PLL {
        let source = if needs_hse { PLLSRC } else { 0 };
        RCC.cfgr0().modify(|w| w.0 = (w.0 & !PLLSRC) | source);
        RCC.ctlr().modify(|w| w.set_pllon(true));
        wait_for(|| RCC.ctlr().read().pllrdy());
    }

    RCC.cfgr0().modify(|w| {
        w.set_hpre(config.ahb_pre);
        w.set_ppre2(config.apb2_pre); // FIXME: this is undocumented, only for ADC2?
    });
    RCC.cfgr0().modify(|w| w.set_sw(config.sys));
    wait_for(|| RCC.cfgr0().read().sws() == config.sys);

    let clocks = clocks_from_registers(config.hse.map(|h| h.freq));
    let latency = u8::from(clocks.sysclk.0 > 24_000_000);
    FLASH.actlr().modify(|w| w.set_latency(latency));
    super::set_clocks(clocks);
}

pub(crate) unsafe fn refresh_clocks(hse: Option<Hertz>) {
    super::set_clocks(clocks_from_registers(hse));
}

fn clocks_from_registers(hse: Option<Hertz>) -> super::Clocks {
    use crate::pac::rcc::vals::Sw as Sysclk;

    let cfgr = RCC.cfgr0().read();
    let sysclk = match cfgr.sws() {
        Sysclk::HSI => HSI_FREQUENCY.0,
        Sysclk::HSE => hse.expect("RCC: HSE frequency required").0,
        Sysclk::PLL if cfgr.0 & PLLSRC != 0 => hse.expect("RCC: HSE frequency required").0 * 2,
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
