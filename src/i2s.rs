//! Inter-IC Sound (I2S) on the SPI2 and SPI3 blocks of the CH32V30x.
//!
//! [`I2sTx`] sends and [`I2sRx`] receives, each as master (it makes CK and WS) or slave (it
//! follows them). Samples go through a DMA ring buffer of half-words, given to the constructor.
//!
//! # Data in memory
//!
//! The DMA moves 16-bit half-words, most significant bit first on the wire. For a sample `d`:
//!
//! | Format | Philips, left-justified, PCM | right-justified |
//! |---|---|---|
//! | 16 bits in 16 | `d` | `d` |
//! | 16 bits in 32 | `d` (16 zero bits follow) | `d` (16 zero bits come first) |
//! | 24 bits in 32 | `d[23:8]`, then `d[7:0] << 8` | `d[23:16]`, then `d[15:0]` |
//! | 32 bits in 32 | `d[31:16]`, then `d[15:0]` | the same |
//!
//! A frame is the left channel then the right one, or one sample in PCM. `write` and `read` take
//! whole frames, and the ring buffer holds a whole, even number of frames: a frame never splits
//! across a write, and left and right keep their places.
//!
//! # Start and stop
//!
//! [`start`](I2sTx::start) resets the block and the ring buffer, and starts at once. A transmitter
//! first sends one lap of the ring buffer of silence (zeros), then what is written.
//!
//! **Start a slave before its master's clock runs.** The slave block does not look at the word select
//! (WS) to start: it shifts from the first bit clock (CK) edge after `start`. Started before its
//! master, it begins with the master's first bit, the first of the left channel: its samples are
//! whole and, out of PCM, left comes first. Started while the master's clock runs, it begins at
//! whatever bit comes next and stays that many bits off for the whole stream, which the driver
//! cannot see.
//!
//! [`stop`](I2sTx::stop) stops at once, in the middle of a frame if it comes to that: a master's
//! clocks stop there.
//!
//! # Faults
//!
//! A fault stops the stream: the `write` or `read` that sees it stops the block and the DMA, as
//! [`stop`](I2sTx::stop) does, and returns it; later calls return [`Error::NotStarted`] until
//! [`start`](I2sTx::start). A fault the block reports while no `write` or `read` waits is returned
//! by the next one: until then the stream runs on, and a transmitter plays its ring buffer again.
//!
//! [`Error::RingOverrun`] is the application late on the ring buffer; [`Error::Overrun`] and
//! [`Error::Underrun`] are the block's OVR and UDR flags. A master transmitter has no flag for a
//! DMA late on the data register: that case, a delay of more than one half-word, is not reported.
//!
//! The ring buffer's laps are counted by its DMA channel's transfer-complete interrupt, which must
//! run once per lap (see [`WritableRingBuffer`]).
//!
//! # Clock
//!
//! A master divides the I2S clock of its instance, SYSCLK or PLL3's VCO ([`crate::rcc`]), by
//! `k × n`, with `n` from 4 to 511 and `k` the bit clocks per frame: 32 (16-bit channels) or 64
//! (32-bit channels), 256 with the master clock output (MCK); in PCM, one channel per frame, 16
//! or 32, 128 with MCK. `n` is the one that comes nearest the frequency asked for.
//!
//! # Clock edges
//!
//! Out of PCM, the block changes WS and SD on CK's falling edge: a receiver reads them
//! on the rising edge. In PCM it changes them on CK's rising edge: a receiver reads them on the
//! falling edge, and a PCM (DSP) device that reads on the rising edge needs its bit clock inverted.
//! [`ClockPolarity`] sets CK's idle level only: these edges stay the same.
//!
//! # Pins
//!
//! While the stream is stopped, the pins the driver drives (a master's CK, WS and MCK, a
//! transmitter's SD) are held at their idle levels: CK at its idle level, WS at the level of the
//! stream's first channel (low in Philips and PCM, high when left- or right-justified), SD and MCK
//! low. [`stop`](I2sTx::stop) cuts the last word, and each line then returns to its idle level.
//! Dropping the driver lets the pins go.
//!
//! On the CH32V307 with the built-in Ethernet PHY, PC6 and PC7 (I2S2 and I2S3 MCK) are the PHY's
//! receive pair: do not use them as MCK then. With the 10M Ethernet, I2S3 is not supported. The pin
//! types also take PA8 and PA9 as I2S3's MCK and SD: they carry I2S3 only with the 10M Ethernet on,
//! and on some chip batches only; use PC7, and PB5 or PC12.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::{fence, AtomicU8, Ordering};
use core::task::Poll;

use embassy_futures::select::{select, Either};
use embassy_sync::waitqueue::AtomicWaker;
use pac::gpio::vals::Cnf;
use pac::gpio::Gpio;
use pac::spi::vals::{Chlen, I2scfg, I2sdatlen, I2sstd};
use pac::spi::Spi as Regs;

use crate::dma::{ReadableRingBuffer, TransferOptions, WritableRingBuffer};
use crate::gpio::{AfType, AnyPin, Pull, SealedPin, Speed};
use crate::interrupt::typelevel::{Binding, Interrupt as _};
pub use crate::spi::{RxDma, TxDma};
use crate::time::Hertz;
use crate::{interrupt, pac, peripherals, Peri};

/// The I2S standard, as named by the reference manual (I2SSTD and PCMSYNC).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Standard {
    /// I2S Philips: data one bit clock after WS changes, left channel while WS is low.
    Philips,
    /// MSB (left) justified: left channel while WS is high.
    LeftJustified,
    /// LSB (right) justified: left channel while WS is high.
    RightJustified,
    /// PCM, a one-bit-clock frame synchronization pulse.
    PcmShortSync,
    /// PCM, a 13-bit-clock frame synchronization pulse.
    PcmLongSync,
}

impl Standard {
    fn is_pcm(self) -> bool {
        matches!(self, Self::PcmShortSync | Self::PcmLongSync)
    }

    fn bits(self) -> I2sstd {
        match self {
            Self::Philips => I2sstd::PHILIPS,
            Self::LeftJustified => I2sstd::MSB,
            Self::RightJustified => I2sstd::LSB,
            Self::PcmShortSync | Self::PcmLongSync => I2sstd::PCM,
        }
    }
}

/// Sample size in a channel's slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Format {
    /// 16-bit samples in 16-bit channels.
    Data16Channel16,
    /// 16-bit samples in 32-bit channels.
    Data16Channel32,
    /// 24-bit samples in 32-bit channels.
    Data24Channel32,
    /// 32-bit samples in 32-bit channels.
    Data32Channel32,
}

impl Format {
    fn channel_32(self) -> bool {
        !matches!(self, Self::Data16Channel16)
    }

    /// Half-words per sample in memory.
    fn sample_half_words(self) -> usize {
        match self {
            Self::Data16Channel16 | Self::Data16Channel32 => 1,
            Self::Data24Channel32 | Self::Data32Channel32 => 2,
        }
    }

    fn datlen(self) -> I2sdatlen {
        match self {
            Self::Data16Channel16 | Self::Data16Channel32 => I2sdatlen::BIT16,
            Self::Data24Channel32 => I2sdatlen::BIT24,
            Self::Data32Channel32 => I2sdatlen::BIT32,
        }
    }
}

/// Level of the bit clock (CK) when idle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockPolarity {
    /// Low when idle (CKPOL = 0). The edges data change on do not depend on it (see the module
    /// documentation).
    IdleLow,
    /// High when idle (CKPOL = 1).
    IdleHigh,
}

/// I2S configuration.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The standard.
    pub standard: Standard,
    /// Sample and channel sizes.
    pub format: Format,
    /// Bit clock idle level.
    pub clock_polarity: ClockPolarity,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            standard: Standard::Philips,
            format: Format::Data16Channel16,
            clock_polarity: ClockPolarity::IdleLow,
        }
    }
}

impl Config {
    /// Half-words per frame: two samples, or one in PCM.
    fn frame_half_words(&self) -> usize {
        self.format.sample_half_words() * if self.standard.is_pcm() { 1 } else { 2 }
    }

    /// Bit clocks per WS frame, the `k` of the divider.
    fn frame_clocks(&self, mck: bool) -> u32 {
        let pcm = self.standard.is_pcm();
        if mck {
            return if pcm { 128 } else { 256 };
        }
        let channel = if self.format.channel_32() { 32 } else { 16 };
        if pcm {
            channel
        } else {
            2 * channel
        }
    }
}

/// Why a `write` or `read` failed. The first three are faults, which stop the stream (see the
/// module documentation).
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The application was late: the DMA reached data not yet written, or overwrote data not
    /// yet read.
    RingOverrun,
    /// The block received a half-word before the DMA took the previous one (OVR).
    Overrun,
    /// A slave transmitter had to send before the DMA gave it data (UDR).
    Underrun,
    /// The stream is not started, or a fault stopped it.
    NotStarted,
}

/// Why a constructor refused its arguments.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConfigError {
    /// The I2S clock is unavailable: PLL3 chosen but not locked, or the HSE frequency unknown.
    ClockUnavailable,
    /// The frequency needs a divider below 4 (§ Clock in the module documentation).
    FrequencyTooHigh,
    /// The frequency is 0, or needs a divider above 511.
    FrequencyTooLow,
    /// The buffer is not a whole, even number of frames, or is longer than 0xFFFF half-words.
    InvalidBufferLength,
}

const UDR: u8 = 1;
const OVR: u8 = 2;

struct State {
    waker: AtomicWaker,
    /// UDR and OVR seen since the last `start`: a read of STATR clears UDR.
    faults: AtomicU8,
}

impl State {
    const fn new() -> Self {
        Self {
            waker: AtomicWaker::new(),
            faults: AtomicU8::new(0),
        }
    }
}

/// Read STATR, the only place it is read, and add its UDR and OVR to those seen.
fn faults<T: Instance>() -> u8 {
    let state = T::stream_state();
    // No atomic read-modify-write on this core: a critical section around load and store.
    critical_section::with(|_| {
        let sr = T::REGISTERS.statr().read();
        let mut seen = state.faults.load(Ordering::Relaxed);
        if sr.udr() {
            seen |= UDR;
        }
        if sr.ovr() {
            seen |= OVR;
        }
        state.faults.store(seen, Ordering::Relaxed);
        seen
    })
}

fn fault_error(seen: u8) -> Option<Error> {
    if seen & OVR != 0 {
        Some(Error::Overrun)
    } else if seen & UDR != 0 {
        Some(Error::Underrun)
    } else {
        None
    }
}

/// Wait until the block reports a fault.
async fn fault<T: Instance>() -> Error {
    poll_fn(|cx| {
        T::stream_state().waker.register(cx.waker());
        match fault_error(faults::<T>()) {
            Some(e) => Poll::Ready(e),
            None => Poll::Pending,
        }
    })
    .await
}

/// I2S interrupt handler: wakes the stream's wait on a fault.
pub struct InterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        faults::<T>();
        // OVR clears only on a read of DATAR, which the DMA serves: without this the interrupt
        // would come back at once. `start` sets ERRIE again.
        T::REGISTERS.ctlr2().modify(|w| w.set_errie(false));
        T::stream_state().waker.wake();
    }
}

trait SealedInstance {
    const REGISTERS: Regs;
    fn stream_state() -> &'static State;
    fn clock() -> Option<Hertz>;
}

/// An SPI block that also works as I2S.
#[allow(private_bounds)]
pub trait Instance: crate::spi::Instance + SealedInstance {}

macro_rules! impl_instance {
    ($inst:ident, $clock:path) => {
        impl SealedInstance for peripherals::$inst {
            const REGISTERS: Regs = pac::$inst;
            fn stream_state() -> &'static State {
                static STATE: State = State::new();
                &STATE
            }
            fn clock() -> Option<Hertz> {
                $clock()
            }
        }

        impl Instance for peripherals::$inst {}
    };
}

#[cfg(i2s_spi2)]
impl_instance!(SPI2, crate::rcc::i2s2_frequency);
#[cfg(i2s_spi3)]
impl_instance!(SPI3, crate::rcc::i2s3_frequency);

pin_trait!(WsPin, Instance);
pin_trait!(CkPin, Instance);
pin_trait!(SdPin, Instance);
pin_trait!(MckPin, Instance);

/// The divider `n` that brings `clock / (k × n)` nearest `frequency`.
fn divider(clock: Hertz, frequency: Hertz, k: u32) -> Result<u16, ConfigError> {
    if frequency.0 == 0 {
        return Err(ConfigError::FrequencyTooLow);
    }
    // Past `u32`, k·Fs is above any clock: only a divider under 1 would do.
    let Some(step) = k.checked_mul(frequency.0) else {
        return Err(ConfigError::FrequencyTooHigh);
    };
    let (low, rem) = (clock.0 / step, clock.0 % step);
    let high = low + 1;
    // Relative error of each: |clock − k·n·Fs| / (k·n), compared crosswise.
    let n = if low == 0 || u64::from(rem) * u64::from(high) > u64::from(step - rem) * u64::from(low) {
        high
    } else {
        low
    };
    match n {
        0..=3 => Err(ConfigError::FrequencyTooHigh),
        4..=511 => Ok(n as u16),
        _ => Err(ConfigError::FrequencyTooLow),
    }
}

/// A master's divider, kept from the constructor.
#[derive(Clone, Copy)]
struct Divider {
    n: u16,
    mck: bool,
}

/// What a transmitter and a receiver share: the block, its pins and the stream's state.
///
/// The block does not drive its outputs while I2SE is 0: while the stream is stopped the driver's own
/// outputs (a master's CK, WS and MCK, a transmitter's SD) are GPIO outputs at their idle levels, and
/// are handed to the block just before I2SE is set, taken back just before it is cleared.
struct Stream<'d, T: Instance> {
    _peri: Peri<'d, T>,
    sd: Peri<'d, AnyPin>,
    ws: Peri<'d, AnyPin>,
    ck: Peri<'d, AnyPin>,
    mck: Option<Peri<'d, AnyPin>>,
    config: Config,
    master: Option<Divider>,
    transmit: bool,
    running: bool,
}

impl<'d, T: Instance> Stream<'d, T> {
    #[allow(clippy::too_many_arguments)]
    fn new(
        peri: Peri<'d, T>,
        sd: Peri<'d, AnyPin>,
        ws: Peri<'d, AnyPin>,
        ck: Peri<'d, AnyPin>,
        mck: Option<Peri<'d, AnyPin>>,
        frequency: Option<Hertz>,
        config: Config,
        ring_len: usize,
        transmit: bool,
        remap: impl FnOnce(),
    ) -> Result<Self, ConfigError> {
        let frame = config.frame_half_words();
        if ring_len < 2 * frame || ring_len % (2 * frame) != 0 || ring_len > 0xFFFF {
            return Err(ConfigError::InvalidBufferLength);
        }
        let master = match frequency {
            Some(frequency) => {
                let clock = T::clock().ok_or(ConfigError::ClockUnavailable)?;
                let mck = mck.is_some();
                Some(Divider {
                    n: divider(clock, frequency, config.frame_clocks(mck))?,
                    mck,
                })
            }
            None => None,
        };
        // The remap and the pins only once everything above is checked: an error leaves them as they were.
        remap();
        T::enable_and_reset();
        let stream = Self {
            _peri: peri,
            sd,
            ws,
            ck,
            mck,
            config,
            master,
            transmit,
            running: false,
        };
        critical_section::with(|_| {
            for (pin, idle_high) in stream.outputs() {
                // The level first, then the mode: never a moment at the old level.
                if idle_high {
                    pin.set_high();
                } else {
                    pin.set_low();
                }
                pin.set_as_output(Speed::High);
            }
            let input = AfType::input(Pull::None);
            if stream.master.is_none() {
                stream.ws.set_as_af(input);
                stream.ck.set_as_af(input);
            }
            if !stream.transmit {
                stream.sd.set_as_af(input);
            }
        });
        Ok(stream)
    }

    /// The pins the driver drives, with their idle levels, CK last: SD (transmitter), then WS, MCK and CK
    /// (master). The idle WS level is the stream's first one (low in Philips and PCM, high when left- or
    /// right-justified), so that WS does not move before the stream.
    fn outputs(&self) -> impl Iterator<Item = (&Peri<'d, AnyPin>, bool)> {
        let master = self.master.is_some();
        let ws_high = matches!(self.config.standard, Standard::LeftJustified | Standard::RightJustified);
        let ck_high = self.config.clock_polarity == ClockPolarity::IdleHigh;
        [
            self.transmit.then_some((&self.sd, false)),
            master.then_some((&self.ws, ws_high)),
            self.mck.as_ref().filter(|_| master).map(|mck| (mck, false)),
            master.then_some((&self.ck, ck_high)),
        ]
        .into_iter()
        .flatten()
    }

    /// Hand the outputs to the block (`to_block`), or take them back as GPIO outputs: only CNF changes,
    /// MODE stays an output, and their idle levels are in OUTDR. One CFGLR/CFGHR write per register, all
    /// computed first, CK's register written last to the block and first back. In a critical section.
    fn switch_outputs(&self, to_block: bool) {
        let cnf = u32::from(
            if to_block {
                Cnf::PULL_IN__AF_PUSH_PULL_OUT
            } else {
                Cnf::ANALOG_IN__PUSH_PULL_OUT
            }
            .to_bits(),
        );
        let mut writes: [(Option<Gpio>, bool, u32); 4] = [(None, false, 0); 4];
        let mut count = 0;
        let mut ck_write = None;
        for (pin, _) in self.outputs() {
            let (block, n) = (pin.block(), usize::from(pin._pin()));
            let high = n >= 8;
            let i = match writes[..count]
                .iter()
                .position(|w| w.0.is_some_and(|b| b.as_ptr() == block.as_ptr()) && w.1 == high)
            {
                Some(i) => i,
                None => {
                    let value = if high {
                        block.cfghr().read().0
                    } else {
                        block.cfglr().read().0
                    };
                    writes[count] = (Some(block), high, value);
                    count += 1;
                    count - 1
                }
            };
            let shift = 4 * (n % 8) + 2;
            writes[i].2 = (writes[i].2 & !(0b11 << shift)) | (cnf << shift);
            if self.master.is_some() && core::ptr::eq(pin, &self.ck) {
                ck_write = Some(i);
            }
        }
        if let Some(i) = ck_write {
            if to_block {
                writes[i..count].rotate_left(1);
            } else {
                writes[..=i].rotate_right(1);
            }
        }
        for &(block, high, value) in &writes[..count] {
            let block = block.unwrap();
            if high {
                block.cfghr().write_value(pac::gpio::regs::Cfghr(value));
            } else {
                block.cfglr().write_value(pac::gpio::regs::Cfglr(value));
            }
        }
    }

    /// Start step 1: the block back to its reset values, its faults forgotten.
    fn reset_block(&self) {
        T::enable_and_reset();
        // An error interrupt left pending by the last stop would run after the reset and bring
        // its fault back into the new stream.
        T::Interrupt::unpend();
        critical_section::with(|_| T::stream_state().faults.store(0, Ordering::Relaxed));
        unsafe { T::Interrupt::enable() };
    }

    /// Start steps 3 to 5: the block configured, I2SE still 0.
    fn configure(&self, i2scfg: I2scfg, transmit: bool) {
        let r = T::REGISTERS;
        if let Some(d) = self.master {
            r.i2spr().write(|w| {
                w.set_i2sdiv((d.n / 2) as u8);
                w.set_odd(d.n % 2 == 1);
                w.set_mckoe(d.mck);
            });
        }
        let c = self.config;
        r.i2s_cfgr().write(|w| {
            w.set_i2smod(true);
            w.set_i2sstd(c.standard.bits());
            w.set_pcmsync(c.standard == Standard::PcmLongSync);
            w.set_datlen(c.format.datlen());
            w.set_chlen(if c.format.channel_32() {
                Chlen::BIT32
            } else {
                Chlen::BIT16
            });
            w.set_ckpol(c.clock_polarity == ClockPolarity::IdleHigh);
            w.set_i2scfg(i2scfg);
            w.set_i2se(false);
        });
        r.ctlr2().write(|w| {
            if transmit {
                w.set_txdmaen(true);
            } else {
                w.set_rxdmaen(true);
            }
            w.set_errie(true);
        });
    }

    /// Start step 6: the outputs handed to the block, then I2SE, at once for master and slave.
    fn enable(&self) {
        critical_section::with(|_| {
            // Computed first: between the outputs handed to the block and I2SE, only two stores.
            let mut cfgr = T::REGISTERS.i2s_cfgr().read();
            cfgr.set_i2se(true);
            self.switch_outputs(true);
            T::REGISTERS.i2s_cfgr().write_value(cfgr);
        });
    }

    /// Stop steps 1 and 2: the outputs back to their idle levels, then I2SE, the DMA requests and the error
    /// interrupt; the caller stops its ring buffer.
    fn halt(&mut self) {
        critical_section::with(|_| {
            self.switch_outputs(false);
            T::REGISTERS.i2s_cfgr().modify(|w| w.set_i2se(false));
        });
        T::REGISTERS.ctlr2().write(|_| {});
        self.running = false;
    }

    fn sample_rate(&self) -> Option<Hertz> {
        let d = self.master?;
        let k = self.config.frame_clocks(d.mck);
        T::clock().map(|clock| Hertz(clock.0 / (k * u32::from(d.n))))
    }

    /// The state for `write` or `read`: `Ok` when running.
    fn check_running(&self) -> Result<(), Error> {
        if self.running {
            Ok(())
        } else {
            Err(Error::NotStarted)
        }
    }

    fn check_frames(&self, len: usize, what: &str) {
        let frame = self.config.frame_half_words();
        assert!(
            len % frame == 0,
            "I2S {} of {} half-words, not whole frames of {}",
            what,
            len,
            frame
        );
    }

    /// The outcome of a `write` or `read`: a fault seen meanwhile wins over `Ok`.
    fn settle(&self, outcome: Result<(), Error>) -> Result<(), Error> {
        outcome.and_then(|()| fault_error(faults::<T>()).map_or(Ok(()), Err))
    }
}

impl<'d, T: Instance> Drop for Stream<'d, T> {
    fn drop(&mut self) {
        self.halt();
        T::Interrupt::disable();
        T::disable();
        self.sd.set_as_disconnected();
        self.ws.set_as_disconnected();
        self.ck.set_as_disconnected();
        if let Some(mck) = &self.mck {
            mck.set_as_disconnected();
        }
    }
}

/// I2S transmitter.
pub struct I2sTx<'d, T: Instance> {
    // Dropped first: the stream stops the block, then the ring buffer stops its channel.
    stream: Stream<'d, T>,
    ring: WritableRingBuffer<'d, u16>,
}

impl<'d, T: Instance> I2sTx<'d, T> {
    /// Create a master transmitter with the master clock output (MCK = 256 × Fs, 128 × Fs in PCM).
    ///
    /// Fails if `frequency` cannot be made (§ Clock in the module documentation), if the I2S clock
    /// is unavailable, or if `buffer` is not a whole, even number of frames.
    /// `buffer` is `'static`: a stream forgotten with `core::mem::forget` would leave its DMA running on it.
    #[allow(clippy::too_many_arguments)]
    pub fn new_master<#[cfg(not(afio_h4))] const REMAP: u8>(
        peri: Peri<'d, T>,
        sd: Peri<'d, if_remap!(impl SdPin<T, REMAP>)>,
        ws: Peri<'d, if_remap!(impl WsPin<T, REMAP>)>,
        ck: Peri<'d, if_remap!(impl CkPin<T, REMAP>)>,
        mck: Peri<'d, if_remap!(impl MckPin<T, REMAP>)>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        dma: Peri<'d, impl TxDma<T>>,
        buffer: &'static mut [u16],
        frequency: Hertz,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let mck = Some(mck.into());
        Self::new_inner(peri, sd, ws, ck, mck, dma, buffer, Some(frequency), config, || {
            apply_remap!();
        })
    }

    /// Create a master transmitter without the master clock output.
    ///
    /// Fails as [`new_master`](Self::new_master) does.
    /// `buffer` is `'static`: a stream forgotten with `core::mem::forget` would leave its DMA running on it.
    #[allow(clippy::too_many_arguments)]
    pub fn new_master_nomck<#[cfg(not(afio_h4))] const REMAP: u8>(
        peri: Peri<'d, T>,
        sd: Peri<'d, if_remap!(impl SdPin<T, REMAP>)>,
        ws: Peri<'d, if_remap!(impl WsPin<T, REMAP>)>,
        ck: Peri<'d, if_remap!(impl CkPin<T, REMAP>)>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        dma: Peri<'d, impl TxDma<T>>,
        buffer: &'static mut [u16],
        frequency: Hertz,
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::new_inner(peri, sd, ws, ck, None, dma, buffer, Some(frequency), config, || {
            apply_remap!();
        })
    }

    /// Create a slave transmitter, clocked by its master's CK and WS.
    ///
    /// Fails if `buffer` is not a whole, even number of frames.
    /// `buffer` is `'static`: a stream forgotten with `core::mem::forget` would leave its DMA running on it.
    #[allow(clippy::too_many_arguments)]
    pub fn new_slave<#[cfg(not(afio_h4))] const REMAP: u8>(
        peri: Peri<'d, T>,
        sd: Peri<'d, if_remap!(impl SdPin<T, REMAP>)>,
        ws: Peri<'d, if_remap!(impl WsPin<T, REMAP>)>,
        ck: Peri<'d, if_remap!(impl CkPin<T, REMAP>)>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        dma: Peri<'d, impl TxDma<T>>,
        buffer: &'static mut [u16],
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::new_inner(peri, sd, ws, ck, None, dma, buffer, None, config, || {
            apply_remap!();
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn new_inner(
        peri: Peri<'d, T>,
        sd: Peri<'d, impl crate::gpio::Pin>,
        ws: Peri<'d, impl crate::gpio::Pin>,
        ck: Peri<'d, impl crate::gpio::Pin>,
        mck: Option<Peri<'d, AnyPin>>,
        dma: Peri<'d, impl TxDma<T>>,
        buffer: &'d mut [u16],
        frequency: Option<Hertz>,
        config: Config,
        remap: impl FnOnce(),
    ) -> Result<Self, ConfigError> {
        let stream = Stream::new(
            peri,
            sd.into(),
            ws.into(),
            ck.into(),
            mck,
            frequency,
            config,
            buffer.len(),
            true,
            remap,
        )?;
        let request = dma.request();
        let peri_addr = T::REGISTERS.datar().as_ptr() as *mut u16;
        // SAFETY: DATAR of this block, which the driver owns.
        let mut ring = unsafe { WritableRingBuffer::new(dma, request, peri_addr, buffer, TransferOptions::default()) };
        ring.set_alignment(config.frame_half_words());
        Ok(Self { stream, ring })
    }

    /// Start the stream at once (see the module documentation): one lap of the ring buffer of
    /// silence first, then what is written. Start a slave before its master's clock runs.
    ///
    /// Running already: nothing done.
    pub fn start(&mut self) {
        if self.stream.running {
            return;
        }
        self.stream.reset_block();
        self.ring.request_stop();
        self.ring.reset();
        // Reset just above: the buffer takes the silence.
        let _ = self.ring.fill(0);
        self.ring.start();
        let i2scfg = if self.stream.master.is_some() {
            I2scfg::MASTERTX
        } else {
            I2scfg::SLAVETX
        };
        self.stream.configure(i2scfg, true);
        self.stream.enable();
        self.stream.running = true;
    }

    /// Write whole frames, waiting for room. Returns once all of `data` is in the ring buffer.
    ///
    /// On a fault, stops the stream and returns the fault; fails with [`Error::NotStarted`] while
    /// the stream is stopped. Dropped before it completes, it has written whole frames, but how many
    /// is lost: writing `data` again sends those frames twice.
    ///
    /// Panics if `data` is not whole frames.
    pub async fn write(&mut self, data: &[u16]) -> Result<(), Error> {
        self.stream.check_frames(data.len(), "write");
        self.stream.check_running()?;
        let outcome = match select(self.ring.write_exact(data), fault::<T>()).await {
            Either::First(Ok(_)) => Ok(()),
            Either::First(Err(_)) => Err(Error::RingOverrun),
            Either::Second(e) => Err(e),
        };
        let outcome = self.stream.settle(outcome);
        if outcome.is_err() {
            self.stop();
        }
        outcome
    }

    /// Stop at once, in the middle of a frame if it comes to that.
    pub fn stop(&mut self) {
        self.stream.halt();
        self.ring.request_stop();
    }

    /// The frame (WS) rate a master makes from its I2S clock now; `None` for a slave, or if that
    /// clock is unavailable.
    pub fn sample_rate(&self) -> Option<Hertz> {
        self.stream.sample_rate()
    }
}

impl<'d, T: Instance> Drop for I2sTx<'d, T> {
    fn drop(&mut self) {
        // The DMA stopped before the block's clock goes off (the stream's own drop, next).
        self.stop();
        while self.ring.is_running() {}
        fence(Ordering::SeqCst);
    }
}

/// I2S receiver.
pub struct I2sRx<'d, T: Instance> {
    // Dropped first: the stream stops the block, then the ring buffer stops its channel.
    stream: Stream<'d, T>,
    ring: ReadableRingBuffer<'d, u16>,
}

impl<'d, T: Instance> I2sRx<'d, T> {
    /// Create a master receiver with the master clock output (MCK = 256 × Fs, 128 × Fs in PCM).
    ///
    /// Fails if `frequency` cannot be made (§ Clock in the module documentation), if the I2S clock
    /// is unavailable, or if `buffer` is not a whole, even number of frames.
    /// `buffer` is `'static`: a stream forgotten with `core::mem::forget` would leave its DMA running on it.
    #[allow(clippy::too_many_arguments)]
    pub fn new_master<#[cfg(not(afio_h4))] const REMAP: u8>(
        peri: Peri<'d, T>,
        sd: Peri<'d, if_remap!(impl SdPin<T, REMAP>)>,
        ws: Peri<'d, if_remap!(impl WsPin<T, REMAP>)>,
        ck: Peri<'d, if_remap!(impl CkPin<T, REMAP>)>,
        mck: Peri<'d, if_remap!(impl MckPin<T, REMAP>)>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        dma: Peri<'d, impl RxDma<T>>,
        buffer: &'static mut [u16],
        frequency: Hertz,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let mck = Some(mck.into());
        Self::new_inner(peri, sd, ws, ck, mck, dma, buffer, Some(frequency), config, || {
            apply_remap!();
        })
    }

    /// Create a master receiver without the master clock output.
    ///
    /// Fails as [`new_master`](Self::new_master) does.
    /// `buffer` is `'static`: a stream forgotten with `core::mem::forget` would leave its DMA running on it.
    #[allow(clippy::too_many_arguments)]
    pub fn new_master_nomck<#[cfg(not(afio_h4))] const REMAP: u8>(
        peri: Peri<'d, T>,
        sd: Peri<'d, if_remap!(impl SdPin<T, REMAP>)>,
        ws: Peri<'d, if_remap!(impl WsPin<T, REMAP>)>,
        ck: Peri<'d, if_remap!(impl CkPin<T, REMAP>)>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        dma: Peri<'d, impl RxDma<T>>,
        buffer: &'static mut [u16],
        frequency: Hertz,
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::new_inner(peri, sd, ws, ck, None, dma, buffer, Some(frequency), config, || {
            apply_remap!();
        })
    }

    /// Create a slave receiver, clocked by its master's CK and WS.
    ///
    /// Fails if `buffer` is not a whole, even number of frames.
    /// `buffer` is `'static`: a stream forgotten with `core::mem::forget` would leave its DMA running on it.
    #[allow(clippy::too_many_arguments)]
    pub fn new_slave<#[cfg(not(afio_h4))] const REMAP: u8>(
        peri: Peri<'d, T>,
        sd: Peri<'d, if_remap!(impl SdPin<T, REMAP>)>,
        ws: Peri<'d, if_remap!(impl WsPin<T, REMAP>)>,
        ck: Peri<'d, if_remap!(impl CkPin<T, REMAP>)>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        dma: Peri<'d, impl RxDma<T>>,
        buffer: &'static mut [u16],
        config: Config,
    ) -> Result<Self, ConfigError> {
        Self::new_inner(peri, sd, ws, ck, None, dma, buffer, None, config, || {
            apply_remap!();
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn new_inner(
        peri: Peri<'d, T>,
        sd: Peri<'d, impl crate::gpio::Pin>,
        ws: Peri<'d, impl crate::gpio::Pin>,
        ck: Peri<'d, impl crate::gpio::Pin>,
        mck: Option<Peri<'d, AnyPin>>,
        dma: Peri<'d, impl RxDma<T>>,
        buffer: &'d mut [u16],
        frequency: Option<Hertz>,
        config: Config,
        remap: impl FnOnce(),
    ) -> Result<Self, ConfigError> {
        let stream = Stream::new(
            peri,
            sd.into(),
            ws.into(),
            ck.into(),
            mck,
            frequency,
            config,
            buffer.len(),
            false,
            remap,
        )?;
        let request = dma.request();
        let peri_addr = T::REGISTERS.datar().as_ptr() as *mut u16;
        // Woken at half transfer too, not only once per lap.
        let mut options = TransferOptions::default();
        options.half_transfer_ir = true;
        // SAFETY: DATAR of this block, which the driver owns.
        let mut ring = unsafe { ReadableRingBuffer::new(dma, request, peri_addr, buffer, options) };
        ring.set_alignment(config.frame_half_words());
        Ok(Self { stream, ring })
    }

    /// Start the stream at once (see the module documentation). Start a slave before its master's
    /// clock runs.
    ///
    /// Running already: nothing done.
    pub fn start(&mut self) {
        if self.stream.running {
            return;
        }
        self.stream.reset_block();
        self.ring.request_pause();
        self.ring.reset();
        self.ring.start();
        let i2scfg = if self.stream.master.is_some() {
            I2scfg::MASTERRX
        } else {
            I2scfg::SLAVERX
        };
        self.stream.configure(i2scfg, false);
        self.stream.enable();
        self.stream.running = true;
    }

    /// Read whole frames into `data`, waiting until it is full.
    ///
    /// On a fault, stops the stream and returns the fault; fails with [`Error::NotStarted`] while
    /// the stream is stopped. Dropped before it completes, it has taken whole frames, but how many
    /// is lost: the next read starts after them.
    ///
    /// Panics if `data` is not whole frames.
    pub async fn read(&mut self, data: &mut [u16]) -> Result<(), Error> {
        self.stream.check_frames(data.len(), "read");
        self.stream.check_running()?;
        let outcome = match select(self.ring.read_exact(data), fault::<T>()).await {
            Either::First(Ok(_)) => Ok(()),
            Either::First(Err(_)) => Err(Error::RingOverrun),
            Either::Second(e) => Err(e),
        };
        let outcome = self.stream.settle(outcome);
        if outcome.is_err() {
            self.stop();
        }
        outcome
    }

    /// Stop at once.
    pub fn stop(&mut self) {
        self.stream.halt();
        self.ring.request_pause();
    }

    /// The frame (WS) rate a master makes from its I2S clock now; `None` for a slave, or if that
    /// clock is unavailable.
    pub fn sample_rate(&self) -> Option<Hertz> {
        self.stream.sample_rate()
    }
}

impl<'d, T: Instance> Drop for I2sRx<'d, T> {
    fn drop(&mut self) {
        // The DMA stopped before the block's clock goes off (the stream's own drop, next).
        self.stop();
        while self.ring.is_running() {}
        fence(Ordering::SeqCst);
    }
}
