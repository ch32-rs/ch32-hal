//! Clock-source handoff from an application or bootloader.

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
