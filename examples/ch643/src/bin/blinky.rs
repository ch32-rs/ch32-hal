#![no_std]
#![no_main]
#![feature(type_alias_impl_trait)]
#![feature(impl_trait_in_assoc_type)]

use hal::delay::Delay;
use hal::gpio::{Level, Output};
use {ch32_hal as hal, panic_halt as _};

#[qingke_rt::entry]
fn main() -> ! {
    hal::debug::SDIPrint::enable();
    let p = hal::init(Default::default());

    let mut delay = Delay;

    let mut led = Output::new(p.PB17, Level::Low, Default::default());
    loop {
        led.toggle();

        delay.delay_ms(500);
        hal::println!("toggle!");
        let val = systick_cnt();
        hal::println!("systick: {}", val);
    }
}

/// Reads SysTick's 64-bit counter as two 32-bit words. The low word wraps every 2^32 ticks: if it wraps between the
/// two loads, the pair is off by 2^32. Reading the high word again catches that, and the read is retried.
fn systick_cnt() -> u64 {
    loop {
        let high = hal::pac::SYSTICK.cnth().read();
        let low = hal::pac::SYSTICK.cntl().read();
        if hal::pac::SYSTICK.cnth().read() == high {
            return (u64::from(high) << 32) | u64::from(low);
        }
    }
}
