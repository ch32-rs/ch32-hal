//! Clock-source handoff from an application or bootloader.

#[cfg(not(any(ch32x0, ch643)))]
use crate::pac::{rcc::vals::Sw, RCC};

pub(super) fn wait_for(mut ready: impl FnMut() -> bool) {
    for _ in 0..1_000_000 {
        if ready() {
            return;
        }
    }
    panic!("RCC: clock or Flash configuration timed out");
}

/// Confirm the guard latency has reached Flash before changing RCC.
#[cfg(any(ch32x0, ch643, ch32v0, ch32m0, ch641, ch32v1, ch32l1))]
pub(super) fn prepare_flash(latency: u8) {
    use crate::pac::FLASH;

    FLASH.actlr().modify(|w| w.set_latency(latency));
    wait_for(|| FLASH.actlr().read().latency() == latency);
}

/// Call with Flash timing safe for both the incoming clock and HSI.
#[cfg(not(any(ch32x0, ch643)))]
pub(super) fn switch_to_hsi() {
    RCC.ctlr().modify(|w| w.set_hsion(true));
    wait_for(|| RCC.ctlr().read().hsirdy());

    // Always write SW, even if SWS is already HSI. This cancels any
    // pending request to switch to a PLL that is still locking.
    RCC.cfgr0().modify(|w| w.set_sw(Sw::HSI));
    wait_for(|| RCC.cfgr0().read().sws() == Sw::HSI);
}

/// HSEBYP can only change while HSE is off.
#[cfg(not(any(ch641, ch32x0, ch643)))]
pub(super) fn enable_hse(mode: super::HseMode) {
    let bypass = mode == super::HseMode::Bypass;
    if RCC.ctlr().read().hsebyp() != bypass {
        RCC.ctlr().modify(|w| w.set_hseon(false));
        wait_for(|| !RCC.ctlr().read().hserdy());
        RCC.ctlr().modify(|w| w.set_hsebyp(bypass));
    }
    RCC.ctlr().modify(|w| w.set_hseon(true));
    wait_for(|| RCC.ctlr().read().hserdy());
}
