#![no_std]
#![no_main]



use ch32_hal as hal;
use hal::Peri;
use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use hal::gpio::{AnyPin, Level, Output};
use hal::{pac, println};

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

#[link_section = ".coldtext"]
#[inline(never)]
fn hello() {
    println!("hello world! from .coldtext");
}

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(spawner: Spawner) -> ! {
    let mut config = hal::Config::default();
    config.rcc = hal::rcc::Config::SYSCLK_FREQ_144MHZ_HSI;
    let p = hal::init(config);

    // GPIO
    spawner.spawn(blink(p.PA15.into(), 500).unwrap());
    let mut last = systick_cnt();
    loop {
        Timer::after_millis(1000).await;
        let cnt = systick_cnt();
        let elapsed = cnt.wrapping_sub(last);
        last = cnt;
        println!("tick");
        println!("systick: {}", elapsed);

        hello();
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
