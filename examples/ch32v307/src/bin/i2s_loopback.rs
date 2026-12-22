#![no_std]
#![no_main]

//! I2S loopback on one board: I2S2, master transmitter, into I2S3, slave receiver. 16-bit stereo,
//! Philips, 48 kHz asked for (47 872 Hz from SYSCLK 144 MHz). Wire PB12 to PA15 (WS), PB13 to PB3
//! (CK) and PB15 to PB5 (SD).
//!
//! The slave starts first, before the master's clock runs: it shifts from the master's first bit
//! clock edge. After a lap of silence, frame `n` carries `n + 1` (modulo 0x7FFF) on the left and
//! the same with bit 15 set on the right: every frame must come in order, left then right. The
//! count goes out over SDI about once a second; the first error or frame out of order stops both
//! directions and is printed.
//!
//! On the YD-CH32V307VCT6 board PB3 also reaches the USR button (5.1 kΩ) and PA15 LED1 (1 kΩ);
//! unplug any module that uses PB3.

use ch32_hal as hal;
use embassy_executor::Spawner;
use embassy_futures::select::select;
use embassy_time::Timer;
use hal::i2s::{self, Config, I2sRx, I2sTx};
use hal::time::Hertz;
use hal::{bind_interrupts, peripherals, println};
use panic_halt as _;
use static_cell::ConstStaticCell;

bind_interrupts!(struct Irqs {
    SPI2 => i2s::InterruptHandler<peripherals::SPI2>;
    SPI3 => i2s::InterruptHandler<peripherals::SPI3>;
});

/// Frames per write and per read.
const FRAMES: usize = 256;

fn left(n: u32) -> u16 {
    (n % 0x7FFF + 1) as u16
}

#[embassy_executor::main(entry = "ch32_hal::entry")]
async fn main(_spawner: Spawner) -> ! {
    hal::debug::SDIPrint::enable();
    let mut config = hal::Config::default();
    config.rcc = hal::rcc::Config::SYSCLK_FREQ_144MHZ_HSE;
    let p = hal::init(config);

    static TX_RING: ConstStaticCell<[u16; 2048]> = ConstStaticCell::new([0; 2048]);
    static RX_RING: ConstStaticCell<[u16; 2048]> = ConstStaticCell::new([0; 2048]);
    let cfg = Config::default();
    let mut tx = I2sTx::new_master_nomck(
        p.SPI2,
        p.PB15,
        p.PB12,
        p.PB13,
        Irqs,
        p.DMA1_CH5,
        TX_RING.take(),
        Hertz::khz(48),
        cfg,
    )
    .unwrap();
    let mut rx = I2sRx::new_slave(p.SPI3, p.PB5, p.PA15, p.PB3, Irqs, p.DMA2_CH1, RX_RING.take(), cfg).unwrap();
    println!("I2S at {} Hz", tx.sample_rate().map_or(0, |f| f.0));

    // The slave first: it starts with the master's first bit clock edge.
    rx.start();
    tx.start();

    let writer = async {
        let mut frames = [0u16; 2 * FRAMES];
        let mut n = 0u32;
        loop {
            for frame in frames.chunks_exact_mut(2) {
                frame[0] = left(n);
                frame[1] = left(n) | 0x8000;
                n = n.wrapping_add(1);
            }
            if let Err(e) = tx.write(&frames).await {
                println!("transmit: {:?}", e);
                return;
            }
        }
    };
    let reader = async {
        let mut frames = [0u16; 2 * FRAMES];
        // The next frame number, once the stream has begun after the silence.
        let mut next: Option<u32> = None;
        let mut since_print = 0u32;
        loop {
            if let Err(e) = rx.read(&mut frames).await {
                println!("receive: {:?}", e);
                return;
            }
            for frame in frames.chunks_exact(2) {
                let n = match next {
                    None if frame == [0, 0] => continue,
                    None => 0,
                    Some(n) => n,
                };
                if frame[0] != left(n) || frame[1] != left(n) | 0x8000 {
                    println!(
                        "frame {}: {:04x} {:04x}, expected {:04x} {:04x}",
                        n,
                        frame[0],
                        frame[1],
                        left(n),
                        left(n) | 0x8000
                    );
                    return;
                }
                next = Some(n.wrapping_add(1));
                since_print += 1;
            }
            if since_print >= 48_000 {
                since_print = 0;
                // Dropped rather than waited for if no console reads it: the streams go on.
                hal::try_println!("{} frames in order", next.unwrap_or(0));
            }
        }
    };
    // The first direction to stop ends both.
    select(writer, reader).await;
    tx.stop();
    rx.stop();
    loop {
        Timer::after_secs(1).await;
    }
}
