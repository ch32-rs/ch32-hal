#![no_std]
#![no_main]

//! A 400 Hz tone from I2S2, master transmitter, for instance into a MAX98357A amplifier board:
//! BCLK on PB13, LRC on PB12, DIN on PB15, no MCK. 16-bit stereo, Philips, 48 kHz asked for
//! (47 872 Hz from SYSCLK 144 MHz, so 399 Hz), a tenth of full scale on both channels.

use ch32_hal as hal;
use embassy_executor::Spawner;
use hal::i2s::{self, Config, I2sTx};
use hal::time::Hertz;
use hal::{bind_interrupts, peripherals};
use panic_halt as _;
use static_cell::ConstStaticCell;

bind_interrupts!(struct Irqs {
    SPI2 => i2s::InterruptHandler<peripherals::SPI2>;
});

/// Frames in one period of the tone: 48 kHz / 400 Hz.
const PERIOD: usize = 120;

/// sin(x) for x in [-π, π], to a few 1e-6.
fn sin(x: f32) -> f32 {
    let x2 = x * x;
    x * (1.0 - x2 / 6.0 * (1.0 - x2 / 20.0 * (1.0 - x2 / 42.0 * (1.0 - x2 / 72.0 * (1.0 - x2 / 110.0)))))
}

#[embassy_executor::main(entry = "ch32_hal::entry")]
async fn main(_spawner: Spawner) -> ! {
    let mut config = hal::Config::default();
    config.rcc = hal::rcc::Config::SYSCLK_FREQ_144MHZ_HSE;
    let p = hal::init(config);

    // One period, the left and right half-words of each frame in turn.
    let mut tone = [0u16; 2 * PERIOD];
    for (i, frame) in tone.chunks_exact_mut(2).enumerate() {
        let x = (i as f32 / PERIOD as f32 - 0.5) * 2.0 * core::f32::consts::PI;
        let sample = (sin(x) * 3277.0) as i16 as u16;
        frame[0] = sample;
        frame[1] = sample;
    }

    static RING: ConstStaticCell<[u16; 1024]> = ConstStaticCell::new([0; 1024]);
    let mut tx = I2sTx::new_master_nomck(
        p.SPI2,
        p.PB15,
        p.PB12,
        p.PB13,
        Irqs,
        p.DMA1_CH5,
        RING.take(),
        Hertz::khz(48),
        Config::default(),
    )
    .unwrap();
    tx.start();
    loop {
        // A write that came too late (the ring buffer went round without it) stopped the stream:
        // start again.
        if tx.write(&tone).await.is_err() {
            tx.start();
        }
    }
}
