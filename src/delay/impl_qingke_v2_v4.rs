//! SYSTICK based delay implementation for Qingke V2 and V4

use pac::systick::vals;

use crate::pac;
use crate::pac::SYSTICK;

/// A delay provided by the SysTick core peripheral
///
/// This requires SysTick to be set up and running.
/// Assumes conditions: upcount, hclk.
/// hclk/8 is not accurate enough for ns delays.
pub struct Delay;

static mut P_US: u32 = 0;
static mut P_MS: u32 = 0;
/// Longest wait in microseconds whose tick count fits the 32-bit compare value (any wait while `P_US` is 0).
#[cfg(systick_rv2)]
static mut MAX_US: u32 = u32::MAX;

// QingKe V4 counts and compares in 64 bits, QingKe V2 in 32.
#[cfg(systick_rv4)]
type Ticks = u64;
#[cfg(systick_rv2)]
type Ticks = u32;

impl Delay {
    /// Init Systick.
    ///
    /// # Safety
    ///
    /// This function is unsafe because it conflicts with embassy's systick time dirver.
    /// Only one of them can be used.
    pub(crate) unsafe fn init() {
        let sysclk = crate::rcc::clocks().hclk.0;

        unsafe {
            P_US = sysclk / 1_000_000;
            P_MS = sysclk / 1_000;
            #[cfg(systick_rv2)]
            {
                MAX_US = u32::MAX / P_US.max(1);
            }
        }
    }

    #[cfg(systick_rv4)]
    pub fn delay_us(&mut self, us: u32) {
        Self::wait(u64::from(us) * u64::from(unsafe { P_US }));
    }

    #[cfg(systick_rv2)]
    pub fn delay_us(&mut self, mut us: u32) {
        let (p_us, max_us) = unsafe { (P_US, MAX_US) };

        // Wait in chunks of at most `MAX_US`: their tick counts add up to `us * P_US` exactly.
        loop {
            let chunk = us.min(max_us);
            us -= chunk;
            Self::wait(chunk * p_us);
            if us == 0 {
                break;
            }
        }
    }

    /// Counts `ticks` HCLK cycles from 0, then stops the counter.
    #[inline(always)]
    fn wait(ticks: Ticks) {
        SYSTICK.sr().modify(|w| w.set_cntif(false));

        // On QingKe V4, the high words too: a high word left over, by an earlier wait that ran past its compare
        // value before it was stopped, would put the counter past the compare value, which then never matches.
        #[cfg(systick_rv4)]
        SYSTICK.cmph().write_value((ticks >> 32) as u32);
        SYSTICK.cmpl().write_value(ticks as u32);
        #[cfg(systick_rv4)]
        SYSTICK.cnth().write_value(0);
        SYSTICK.cntl().write_value(0);
        SYSTICK.ctlr().modify(|w| {
            w.set_stclk(vals::Stclk::HCLK);
            w.set_ste(true);
        });

        while SYSTICK.sr().read().cntif() == false {}
        SYSTICK.ctlr().modify(|w| w.set_ste(false));
    }

    #[inline]
    pub fn delay_ms(&mut self, mut ms: u32) {
        // 4294967 is the highest u32 value which you can multiply by 1000 without overflow
        while ms > 4294967 {
            self.delay_us(4294967000u32);
            ms -= 4294967;
        }
        self.delay_us(ms * 1_000);
    }
}

impl embedded_hal::delay::DelayNs for Delay {
    #[inline]
    fn delay_ns(&mut self, ns: u32) {
        // from the rp2040-hal:
        let us = ns / 1000 + if ns % 1000 == 0 { 0 } else { 1 };
        // With rustc 1.73, this can be replaced by:
        // let us = ns.div_ceil(1000);
        Delay::delay_us(self, us)
    }

    #[inline]
    fn delay_us(&mut self, us: u32) {
        Delay::delay_us(self, us)
    }

    #[inline]
    fn delay_ms(&mut self, ms: u32) {
        Delay::delay_ms(self, ms)
    }
}
