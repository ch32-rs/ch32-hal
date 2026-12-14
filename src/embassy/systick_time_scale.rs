// Exact conversion between SysTick counts and embassy-time ticks.
//
// RV32 has no 64-bit division: a `/` or `%` on `u64` calls compiler-builtins' routine, which is
// large and whose run time grows with the value divided. `now()` converts on every call, so the
// divisions are done once, in `new`, and each conversion is a few multiplications.

/// C counter counts for T embassy ticks, in lowest terms.
pub(super) struct TimeScale {
    /// Count to ticks: × T / C, rounded down.
    to_ticks: Ratio,
    /// Ticks to count: × C / T, rounded up.
    to_counter: Ratio,
}

impl TimeScale {
    pub(super) const fn new(clock_hz: u32, counter_divisor: u32) -> Self {
        assert!(clock_hz != 0 && counter_divisor != 0);
        let tick_units = embassy_time_driver::TICK_HZ * counter_divisor as u64;
        let common = gcd(clock_hz as u64, tick_units);
        // C divides `clock_hz`, so it fits in 32 bits; T can be any width.
        let counts = long_div(0, clock_hz as u64, common).0;
        let ticks = long_div(0, tick_units, common).0;
        Self {
            to_ticks: Ratio::new(ticks, counts),
            to_counter: Ratio::new(counts, ticks),
        }
    }

    pub(super) fn ticks_from_counter(&self, count: u64) -> u64 {
        self.to_ticks.apply(count, false)
    }

    pub(super) fn counter_from_ticks(&self, ticks: u64) -> u64 {
        if ticks == u64::MAX {
            return u64::MAX;
        }
        self.to_counter.apply(ticks, true)
    }
}

/// Multiplication by numerator / denominator, saturating at `u64::MAX`.
///
/// The numerator is split as `whole × denominator + part`, so x × numerator / denominator is
/// x × whole plus x × part / denominator, which is at most x. Its quotient comes from
/// `reciprocal` = floor(2^64 × part / denominator): the high half of x × reciprocal is the
/// quotient or one less, and the exact remainder says which.
struct Ratio {
    whole: u64,
    /// Below the denominator and at most C (see `TimeScale::new`), so 32 bits are enough.
    part: u32,
    denominator: u64,
    reciprocal: u64,
}

impl Ratio {
    const fn new(numerator: u64, denominator: u64) -> Self {
        let (whole, part) = long_div(0, numerator, denominator);
        Self {
            whole,
            part: part as u32,
            denominator,
            reciprocal: long_div(part, 0, denominator).0,
        }
    }

    fn apply(&self, x: u64, round_up: bool) -> u64 {
        let mut fraction = mul_wide(x, self.reciprocal).0;
        // x × part − fraction × denominator is the remainder, or the remainder plus one
        // denominator: below 2^65, so its high word is 0 or 1.
        let (part_high, part_low) = mul_wide(x, u64::from(self.part));
        let (used_high, used_low) = mul_wide(fraction, self.denominator);
        let mut remainder = part_low.wrapping_sub(used_low);
        let high = part_high.wrapping_sub(used_high).wrapping_sub(u64::from(part_low < used_low));
        if high != 0 || remainder >= self.denominator {
            fraction += 1;
            remainder = remainder.wrapping_sub(self.denominator);
        }
        if round_up && remainder != 0 {
            fraction += 1;
        }
        if self.whole == 0 {
            return fraction;
        }
        match mul_wide(x, self.whole) {
            (0, low) => low.saturating_add(fraction),
            _ => u64::MAX,
        }
    }
}

/// The 128-bit product as (high, low) words, from 32 × 32-bit products.
fn mul_wide(a: u64, b: u64) -> (u64, u64) {
    let (a1, a0) = (a >> 32, a & 0xffff_ffff);
    let (b1, b0) = (b >> 32, b & 0xffff_ffff);
    let (low, cross_a, cross_b, high) = (a0 * b0, a1 * b0, a0 * b1, a1 * b1);
    let middle = (low >> 32) + (cross_a & 0xffff_ffff) + (cross_b & 0xffff_ffff);
    (
        high + (cross_a >> 32) + (cross_b >> 32) + (middle >> 32),
        (middle << 32) | (low & 0xffff_ffff),
    )
}

/// (high × 2^64 + low) / divisor and the remainder, one bit at a time; `high < divisor`, so
/// the quotient fits. Only `TimeScale::new` uses it, several times: one copy keeps the code small.
#[inline(never)]
const fn long_div(high: u64, low: u64, divisor: u64) -> (u64, u64) {
    let (mut quotient, mut remainder) = (0u64, high);
    let mut bit = 64;
    while bit > 0 {
        bit -= 1;
        // The shifted remainder can need 65 bits when the divisor is above 2^63.
        let carry = remainder >> 63;
        remainder = remainder << 1 | (low >> bit) & 1;
        quotient <<= 1;
        if carry != 0 || remainder >= divisor {
            remainder = remainder.wrapping_sub(divisor);
            quotient |= 1;
        }
    }
    (quotient, remainder)
}

const fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        (a, b) = (b, long_div(0, a, b).1);
    }
    a
}
