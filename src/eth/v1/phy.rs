use core::task::Context;

use super::{Smi, SmiError};

// ============================================================================
// PHY trait
// ============================================================================

/// Trait for Ethernet PHY drivers.
///
/// Methods propagate errors from PHY management transactions.
pub trait Phy {
    /// Reset the PHY and wait for it to come out of reset.
    fn phy_reset(&mut self, smi: &mut Smi) -> Result<(), SmiError>;
    /// Initialize the PHY (enable autonegotiation, etc).
    fn phy_init(&mut self, smi: &mut Smi) -> Result<(), SmiError>;
    /// Poll the link state. Returns true if link is up.
    ///
    /// An idle network stack may not poll again when the link changes:
    /// implementations ask through `cx` to be polled again.
    fn poll_link(&mut self, smi: &mut Smi, cx: &mut Context) -> Result<bool, SmiError>;
    /// Duplex mode of the established link (called on each link-up).
    /// Returns true for full duplex. The default keeps the MAC in full duplex.
    fn full_duplex(&mut self, _smi: &mut Smi) -> Result<bool, SmiError> {
        Ok(true)
    }
    /// Speed of the established link (called on each link-up).
    /// Returns true for 100 Mbit/s. The default keeps the MAC at 100 Mbit/s.
    fn speed_100m(&mut self, _smi: &mut Smi) -> Result<bool, SmiError> {
        Ok(true)
    }
    /// Switch to the next receive-pair polarity and restart auto-negotiation.
    ///
    /// Called while the link is down, so a polarity that does not link is
    /// retried on a later poll instead of leaving the link unusable. Returns
    /// true if the PHY reconfigured itself. The default leaves the PHY alone.
    fn next_polarity(&mut self, _smi: &mut Smi) -> Result<bool, SmiError> {
        Ok(false)
    }
}

/// Reads of BCR while waiting for a PHY reset to complete. A PHY finishes its
/// reset within 0.5 s (IEEE 802.3 22.2.4.1.1). Over external SMI, at the fastest
/// configured MDC (144 MHz / 58), 30 000 reads of 64 cycles take at least 770 ms.
const RESET_POLL_LIMIT: usize = 30_000;

/// Interval between link polls, as embassy-stm32 does for its PHYs and as the
/// CH32V20x driver (`eth::v10m`) already does.
#[cfg(feature = "embassy")]
const LINK_POLL_INTERVAL: embassy_time::Duration = embassy_time::Duration::from_millis(500);

/// Ask to be polled again after `LINK_POLL_INTERVAL`. Without the `embassy`
/// feature there is no timer: the caller reads the link at its own pace.
fn poll_again(cx: &mut Context) {
    #[cfg(feature = "embassy")]
    {
        use core::future::Future;
        let mut timer = embassy_time::Timer::after(LINK_POLL_INTERVAL);
        // The time queue keeps the waker after the timer is dropped.
        let _ = core::pin::Pin::new(&mut timer).poll(cx);
    }
    #[cfg(not(feature = "embassy"))]
    let _ = cx;
}

/// MII PHY register constants.
mod phy_regs {
    pub const BCR: u8 = 0x00;
    pub const BSR: u8 = 0x01;
    pub const ANLPAR: u8 = 0x05;
    pub const ANLPAR_SELECTOR: u16 = 0x1F;
    pub const ANLPAR_SELECTOR_IEEE802_3: u16 = 0x01;

    pub const BCR_RESET: u16 = 1 << 15;
    pub const BCR_AUTONEG: u16 = 1 << 12;
    pub const BCR_AUTONEG_RESTART: u16 = 1 << 9;

    pub const BSR_LINK_UP: u16 = 1 << 2;
}

/// Generic PHY driver that works with IEEE 802.3 compliant PHYs.
///
/// With the `embassy` feature, the link is polled again every 500 ms through the
/// `Context` given to `link_state`. Without it, call `link_state` regularly to
/// see the link change.
///
/// For the CH32V307 built-in 10M PHY, use [`InternalPhy`] instead.
pub struct GenericPhy {
    phy_addr: u8,
}

impl GenericPhy {
    /// Create a new generic PHY driver.
    ///
    /// `phy_addr` is the SMI address of the PHY (0-31).
    pub fn new(phy_addr: u8) -> Self {
        Self { phy_addr }
    }
}

impl Phy for GenericPhy {
    fn phy_reset(&mut self, smi: &mut Smi) -> Result<(), SmiError> {
        smi.write(self.phy_addr, phy_regs::BCR, phy_regs::BCR_RESET)?;
        // Wait for the reset bit to self-clear. Without a PHY at this address
        // MDIO reads all ones, so the bit never clears: bound the wait.
        for _ in 0..RESET_POLL_LIMIT {
            if smi.read(self.phy_addr, phy_regs::BCR)? & phy_regs::BCR_RESET == 0 {
                return Ok(());
            }
        }
        Err(SmiError::Timeout)
    }

    fn phy_init(&mut self, smi: &mut Smi) -> Result<(), SmiError> {
        // Start auto-negotiation
        smi.write(
            self.phy_addr,
            phy_regs::BCR,
            phy_regs::BCR_AUTONEG | phy_regs::BCR_AUTONEG_RESTART,
        )
    }

    fn poll_link(&mut self, smi: &mut Smi, cx: &mut Context) -> Result<bool, SmiError> {
        poll_again(cx);
        let bsr = smi.read(self.phy_addr, phy_regs::BSR)?;
        Ok(bsr & phy_regs::BSR_LINK_UP != 0)
    }
}

/// Driver for the CH32V307 built-in 10M PHY at SMI address 1.
///
/// The link is polled as by [`GenericPhy`].
pub struct InternalPhy {
    phy: GenericPhy,
}

impl InternalPhy {
    const PHY_ADDR: u8 = 1;
    /// WCH internal 10M PHY MDIX/polarity control register.
    const MDIX: u8 = 0x1E;
    /// WCH internal 10M PHY status register; bit 2 = full duplex.
    const STATUS: u8 = 0x10;
    const STATUS_FULL_DUPLEX: u16 = 1 << 2;
    /// Auto PN polarity detection (bits 3:2 = 0b10).
    const MDIX_PN_AUTO: u16 = 2 << 2;
    /// Receive polarity field (bits 3:2): 0b00 normal, 0b01 reversed.
    const MDIX_PN_MASK: u16 = 3 << 2;
    const MDIX_PN_REVERSED: u16 = 1 << 2;

    /// Create a driver for the built-in PHY.
    pub fn new() -> Self {
        Self {
            phy: GenericPhy::new(Self::PHY_ADDR),
        }
    }
}

impl Phy for InternalPhy {
    fn phy_reset(&mut self, smi: &mut Smi) -> Result<(), SmiError> {
        self.phy.phy_reset(smi)
    }

    fn phy_init(&mut self, smi: &mut Smi) -> Result<(), SmiError> {
        // Auto PN polarity detection is required for reliable link establishment.
        smi.write(Self::PHY_ADDR, Self::MDIX, Self::MDIX_PN_AUTO)?;
        self.phy.phy_init(smi)
    }

    fn poll_link(&mut self, smi: &mut Smi, cx: &mut Context) -> Result<bool, SmiError> {
        self.phy.poll_link(smi, cx)
    }

    fn full_duplex(&mut self, smi: &mut Smi) -> Result<bool, SmiError> {
        // As in WCH's driver (ETH_PHYLink): full duplex if the PHY reports it.
        // Otherwise half duplex if the partner auto-negotiated, full duplex if
        // it did not (no valid base page).
        if smi.read(Self::PHY_ADDR, Self::STATUS)? & Self::STATUS_FULL_DUPLEX != 0 {
            return Ok(true);
        }
        let anlpar = smi.read(Self::PHY_ADDR, phy_regs::ANLPAR)?;
        Ok(anlpar & phy_regs::ANLPAR_SELECTOR != phy_regs::ANLPAR_SELECTOR_IEEE802_3)
    }

    fn speed_100m(&mut self, _smi: &mut Smi) -> Result<bool, SmiError> {
        // The built-in PHY is 10BASE-T only.
        Ok(false)
    }

    fn next_polarity(&mut self, smi: &mut Smi) -> Result<bool, SmiError> {
        // Toggle between forced normal (00) and forced reversed (01), as WCH
        // does in `WCHNET_PhyPNProcess`. Automatic detection (10) is treated
        // as "try reversed next": if it failed, that is the other setting.
        let mdix = smi.read(Self::PHY_ADDR, Self::MDIX)?;
        let mdix = if mdix & Self::MDIX_PN_REVERSED != 0 {
            mdix & !Self::MDIX_PN_MASK
        } else {
            (mdix & !Self::MDIX_PN_MASK) | Self::MDIX_PN_REVERSED
        };
        smi.write(Self::PHY_ADDR, Self::MDIX, mdix)?;
        // The PHY only applies the new polarity when it negotiates again.
        self.phy.phy_init(smi)?;
        Ok(true)
    }
}
