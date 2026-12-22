#![no_std]
#![no_main]



use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use hal::gpio::{AnyPin, Level, Output};
use hal::println;
use hal::Peri;
use {ch32_hal as hal, panic_halt as _};

#[embassy_executor::task(pool_size = 3)]
async fn blink(pin: Peri<'static, AnyPin>, interval_ms: u64) {
    let mut led = Output::new(pin, Level::Low, Default::default());

    loop {
        led.set_high();
        Timer::after(Duration::from_millis(interval_ms)).await;
        led.set_low();
        Timer::after(Duration::from_millis(interval_ms)).await;
    }
}

#[embassy_executor::main(entry = "ch32_hal::entry")]
async fn main(spawner: Spawner) -> ! {
    hal::debug::SDIPrint::enable();
    let mut config = hal::Config::default();
    config.rcc = hal::rcc::Config::SYSCLK_FREQ_144MHZ_HSE;

    let p = hal::init(config);

    println!("SYS:   {}Hz", hal::rcc::clocks().sysclk.0);
    println!("HCLK:  {}Hz", hal::rcc::clocks().hclk.0);
    println!("PCLK1: {}Hz", hal::rcc::clocks().pclk1.0);
    println!("PCLK2: {}Hz", hal::rcc::clocks().pclk2.0);

    // GPIO
    spawner.spawn(blink(p.PA15.into(), 1000).unwrap());
    spawner.spawn(blink(p.PB4.into(), 100).unwrap());
    spawner.spawn(blink(p.PB8.into(), 100).unwrap());
    let mut tick = 0;
    loop {
        Timer::after_millis(1000).await;

        let t = systick_cnt();
        let dt = t.wrapping_sub(tick);
        println!("systick: {}", dt);
        tick = t;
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
