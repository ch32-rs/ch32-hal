#![no_std]
#![no_main]



use ch32_hal as hal;
use hal::delay::Delay;
use hal::gpio::{Level, Output};
use hal::{pac, println};

#[qingke_rt::entry]
fn main() -> ! {
    hal::debug::SDIPrint::enable();
    let mut config = hal::Config::default();
    config.rcc = hal::rcc::Config::SYSCLK_FREQ_72MHZ_HSE;
    let p = hal::init(config);

    println!("SDI Print enabled");
    let mut led = Output::new(p.PC13, Level::Low, Default::default());

    loop {
        led.toggle();

        Delay.delay_ms(1000);

        let n = systick_cnt();
        println!("systick: {}", n); // should print in 9_000_000 cycles incrementally, 9*8 = 72MHz
    }
}

/// Reads SysTick's 64-bit counter as two 32-bit words. The low word wraps every 2^32 ticks: if it wraps between the
/// two loads, the pair is off by 2^32. Reading the high word again catches that, and the read is retried.
fn systick_cnt() -> u64 {
    loop {
        let high = pac::SYSTICK.cnth().read();
        let low = pac::SYSTICK.cntl().read();
        if pac::SYSTICK.cnth().read() == high {
            return (u64::from(high) << 32) | u64::from(low);
        }
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    let _ = println!("\n\n\n{}", info);

    loop {}
}
