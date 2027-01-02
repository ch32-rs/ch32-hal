//! SysTick counter.
//!
//! [`Delay`](crate::delay::Delay) or the Embassy time driver runs the counter. This module only reads it.

#[cfg(systick_v3f_v5f)]
use qingke::pfic::HartId;

use crate::pac::SYSTICK;

/// A counter value. The counter is 64-bit on this chip.
#[cfg(any(systick_rv3, systick_rv4))]
pub type Count = u64;
/// A counter value. The counter is 32-bit on this chip.
#[cfg(not(any(systick_rv3, systick_rv4)))]
pub type Count = u32;

/// Reads the counter: returns a value it held during the call, unless an interrupt restarted it meanwhile.
///
/// This is a raw count, not a time: for time, use `embassy_time`. What the counter does depends on the program:
///
/// - The Embassy time driver, when it uses SysTick, runs the counter at HCLK/8 from `init` on.
/// - [`Delay`](crate::delay::Delay) restarts the counter from 0 for each wait, at HCLK, then stops it. On the
///   CH32V103, it runs the counter at HCLK/8 from `init` on.
/// - Without either, the counter is stopped, unless the program starts it.
///
/// The counter counts up, unless the program changes its mode. `counter().wrapping_sub(start)` is then the number of
/// counts since `start`, if that number fits in [`Count`] and the counter was not stopped or restarted in between. So do
/// not use it across a `Delay`, except on the CH32V103.
///
/// On the CH32H4, each core has its own counter, clocked by the V3F's HCLK. This reads the calling core's, the one
/// `Delay` uses there.
// `always`: at `opt-level = "z"`, a plain `#[inline]` leaves a call for a few loads.
#[inline(always)]
pub fn counter() -> Count {
    // The low word wraps every 2^32 counts. If it wraps between the two loads, the pair is off by 2^32: reading the
    // high word again catches that, and the read is retried.
    #[cfg(any(systick_rv3, systick_rv4))]
    loop {
        let high = SYSTICK.cnth().read();
        let low = SYSTICK.cntl().read();
        if SYSTICK.cnth().read() == high {
            return (u64::from(high) << 32) | u64::from(low);
        }
    }

    #[cfg(any(systick_rv2, systick_v4x7))]
    {
        SYSTICK.cntl().read()
    }

    #[cfg(systick_v3f_v5f)]
    {
        SYSTICK.cnt(HartId::current().to_index()).read()
    }
}
