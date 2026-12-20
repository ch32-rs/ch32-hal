#![no_std]
#![no_main]

//! PLL2 feeds the main PLL, PLL3 runs at 60 MHz (the built-in Ethernet PHY clock) and clocks I2S3.
//!
//! With the 8 MHz HSE: PREDIV2 /2 = 4 MHz; PLL2 x8 = 32 MHz; PREDIV1 /5 x18 = 115.2 MHz SYSCLK
//! (48 kHz exactly for 16-bit I2S without MCK); PLL3 x15 = 60 MHz. MCO (PA8) shows PLL3 / 2,
//! 30 MHz.
//!
//! Embassy's time, which this example does not use, runs about 3 % fast at this HCLK: its driver
//! counts SysTick at HCLK / 8 = 14.4 MHz in whole counts per 1 MHz tick, 14.

use ch32_hal as hal;
use hal::println;
use hal::rcc::{I2sClockSource, Mco, McoSource, Pll, PllMul, PllPreDiv, PllSource, Pllx, PllxMul, Sysclk};
use hal::time::Hertz;
use panic_halt as _;

#[ch32_hal::entry]
fn main() -> ! {
    hal::debug::SDIPrint::enable();
    let mut config = hal::Config::default();
    config.rcc = hal::rcc::Config {
        hse: Some(hal::rcc::Hse {
            freq: Hertz::mhz(8),
            mode: hal::rcc::HseMode::Oscillator,
        }),
        sys: Sysclk::PLL,
        pll_src: PllSource::PLL2,
        pll: Some(Pll {
            prediv: PllPreDiv::DIV5,
            mul: PllMul::MUL18,
        }),
        pllx: Some(Pllx {
            prediv2: PllPreDiv::DIV2,
            pll2: Some(PllxMul::MUL8),
            pll3: Some(PllxMul::MUL15),
            i2s2_src: I2sClockSource::Sysclk,
            i2s3_src: I2sClockSource::Pll3Vco,
        }),
        ..Default::default()
    };
    let p = hal::init(config);

    let _mco = Mco::new(p.PA8, McoSource::PLL3_DIV2);

    let clocks = hal::rcc::clocks();
    println!("SYSCLK: {} Hz", clocks.sysclk.0);
    println!("HCLK:   {} Hz", clocks.hclk.0);
    println!("PCLK1:  {} Hz", clocks.pclk1.0);
    println!("PCLK2:  {} Hz", clocks.pclk2.0);
    println!("I2S2:   {:?} Hz", hal::rcc::i2s2_frequency().map(|f| f.0));
    println!("I2S3:   {:?} Hz", hal::rcc::i2s3_frequency().map(|f| f.0));

    loop {}
}
