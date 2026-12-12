use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::sync::atomic::{fence, Ordering};

use super::Instance;

// ============================================================================
// DMA descriptors
// ============================================================================

pub(super) const MTU: usize = 1514;
// A VLAN-tagged frame is up to 1518 bytes without its FCS (IEEE 802.3, 3.2.7): a bridge
// forwards them. The IP stack still sends at most MTU.
const TX_BUF_SIZE: usize = 1518;
const RX_BUF_SIZE: usize = 1536;

/// `DMASR.RPS` value when RX DMA is suspended waiting for free descriptors.
const RPS_SUSPENDED: u8 = 0b100;

/// Volatile 32-bit DMA descriptor word shared with the Ethernet MAC.
#[repr(transparent)]
struct DmaWord(UnsafeCell<u32>);

// Safety: descriptors are owned by `TDesRing`/`RDesRing` (not shared across
// threads without synchronization), and hardware access is synchronized by
// the OWN bit plus memory fences.
unsafe impl Sync for DmaWord {}

impl DmaWord {
    const fn new(val: u32) -> Self {
        Self(UnsafeCell::new(val))
    }

    #[inline]
    fn read(&self) -> u32 {
        unsafe { core::ptr::read_volatile(self.0.get()) }
    }

    #[inline]
    fn write(&mut self, val: u32) {
        unsafe { core::ptr::write_volatile(self.0.get(), val) }
    }
}

/// TX descriptor word 0 (`TDES0`) bitfields.
#[derive(Clone, Copy)]
struct TDes0(u32);

impl TDes0 {
    const OWN: u32 = 1 << 31;
    const IC: u32 = 1 << 30; // Interrupt on completion
    const LS: u32 = 1 << 29; // Last segment
    const FS: u32 = 1 << 28; // First segment
    const TCH: u32 = 1 << 20; // Second address chained

    const CHAINED_SINGLE_FRAME: Self = Self(Self::TCH | Self::IC | Self::FS | Self::LS);

    #[inline]
    fn is_owned_by_dma(self) -> bool {
        self.0 & Self::OWN != 0
    }

    #[inline]
    fn with_dma_owner(self) -> Self {
        Self(self.0 | Self::OWN)
    }
}

/// RX descriptor word 0 (`RDES0`) bitfields.
#[derive(Clone, Copy)]
struct RDes0(u32);

impl RDes0 {
    const OWN: u32 = 1 << 31;
    const ES: u32 = 1 << 15; // Error summary
    const FS: u32 = 1 << 9; // First descriptor
    const LS: u32 = 1 << 8; // Last descriptor
    const FL_MASK: u32 = 0x3FFF;
    const FL_SHIFT: u32 = 16;

    const DMA_OWNED: Self = Self(Self::OWN);

    #[inline]
    fn is_owned_by_dma(self) -> bool {
        self.0 & Self::OWN != 0
    }

    #[inline]
    fn is_single_segment(self) -> bool {
        self.0 & (Self::FS | Self::LS) == (Self::FS | Self::LS)
    }

    #[inline]
    fn has_error(self) -> bool {
        self.0 & Self::ES != 0
    }

    /// Frame length reported by hardware (includes 4-byte FCS).
    #[inline]
    fn frame_len(self) -> usize {
        ((self.0 >> Self::FL_SHIFT) & Self::FL_MASK) as usize
    }
}

/// RX descriptor word 1 (`RDES1`) bitfields.
#[derive(Clone, Copy)]
struct RDes1(u32);

impl RDes1 {
    const RCH: u32 = 1 << 14; // Second address chained
    const RBS1_MASK: u32 = 0x1FFF;

    const fn chained(buf_size: usize) -> Self {
        assert!(buf_size <= Self::RBS1_MASK as usize);
        Self(Self::RCH | buf_size as u32)
    }
}

/// A single TX DMA descriptor (4 x 32-bit words).
#[repr(C, align(4))]
pub struct TDes {
    tdes0: DmaWord,
    tdes1: DmaWord,
    tdes2: DmaWord,
    tdes3: DmaWord,
}

impl TDes {
    pub const fn new() -> Self {
        Self {
            tdes0: DmaWord::new(0),
            tdes1: DmaWord::new(0),
            tdes2: DmaWord::new(0),
            tdes3: DmaWord::new(0),
        }
    }

    #[inline]
    fn status(&self) -> TDes0 {
        TDes0(self.tdes0.read())
    }

    #[inline]
    fn init_cpu_owned(&mut self) {
        self.tdes0.write(TDes0::CHAINED_SINGLE_FRAME.0);
        self.tdes1.write(0);
    }

    #[inline]
    fn set_chain(&mut self, buf_addr: u32, next_desc: u32) {
        self.tdes2.write(buf_addr);
        self.tdes3.write(next_desc);
    }

    #[inline]
    fn submit(&mut self, buf_addr: u32, len: usize) {
        self.tdes2.write(buf_addr);
        self.tdes1.write(len as u32);
        fence(Ordering::Release);
        let status = self.status().with_dma_owner();
        self.tdes0.write(status.0);
    }
}

/// A single RX DMA descriptor (4 x 32-bit words).
#[repr(C, align(4))]
pub struct RDes {
    rdes0: DmaWord,
    rdes1: DmaWord,
    rdes2: DmaWord,
    rdes3: DmaWord,
}

impl RDes {
    pub const fn new() -> Self {
        Self {
            rdes0: DmaWord::new(0),
            rdes1: DmaWord::new(0),
            rdes2: DmaWord::new(0),
            rdes3: DmaWord::new(0),
        }
    }

    #[inline]
    fn status(&self) -> RDes0 {
        RDes0(self.rdes0.read())
    }

    #[inline]
    fn give_to_dma(&mut self) {
        self.rdes0.write(RDes0::DMA_OWNED.0);
    }

    #[inline]
    fn set_chain(&mut self, buf_size: usize, buf_addr: u32, next_desc: u32) {
        self.rdes1.write(RDes1::chained(buf_size).0);
        self.rdes2.write(buf_addr);
        self.rdes3.write(next_desc);
    }
}

// ============================================================================
// DMA descriptor rings
// ============================================================================

/// A TX DMA descriptor ring.
pub struct TDesRing<'d, T: Instance, const N: usize> {
    desc: &'d mut [TDes; N],
    buf: &'d mut [[u8; TX_BUF_SIZE]; N],
    index: usize,
    _phantom: PhantomData<T>,
}

impl<'d, T: Instance, const N: usize> TDesRing<'d, T, N> {
    pub(super) fn new(desc: &'d mut [TDes; N], buf: &'d mut [[u8; TX_BUF_SIZE]; N]) -> Self {
        for i in 0..N {
            let next = &desc[(i + 1) % N] as *const TDes as u32;
            desc[i].set_chain(buf[i].as_ptr() as u32, next);
        }

        let mut ring = Self {
            desc,
            buf,
            index: 0,
            _phantom: PhantomData,
        };
        ring.reset();
        ring
    }

    /// Discard pending frames and restart the ring. DMA must be stopped, either
    /// before its first start or after a completed MAC/DMA software reset.
    pub(super) fn reset(&mut self) {
        for d in self.desc.iter_mut() {
            d.init_cpu_owned();
        }
        self.index = 0;
        T::regs()
            .dmatdlar()
            .write(|w| w.set_stl(&self.desc[0] as *const TDes as u32));
    }

    /// Returns a mutable slice of the next available TX buffer, or None if DMA owns it.
    pub fn available(&mut self) -> Option<&mut [u8]> {
        (!self.desc[self.index].status().is_owned_by_dma()).then_some(&mut self.buf[self.index][..])
    }

    /// Submit the current TX buffer to the DMA for transmission.
    pub fn transmit(&mut self, len: usize) {
        let buf_addr = self.buf[self.index].as_ptr() as u32;
        self.desc[self.index].submit(buf_addr, len);

        // Advance ring index
        self.index = (self.index + 1) % N;

        // Poll transmit demand
        T::regs().dmatpdr().write(|w| w.set_tpd(0));
    }

    /// Number of descriptors in the ring.
    pub fn len(&self) -> usize {
        N
    }

    /// Whether the TX DMA left its ring.
    ///
    /// On the CH32V307, after a frame is aborted for excessive collisions
    /// (half duplex), the TX DMA can take the start of a TX buffer for its next
    /// descriptor. Reading frame bytes as descriptors then leaves it suspended
    /// or stuck reading data, and TX stops. Writing DMATDLAR while it is
    /// stopped does not bring it back: it resumes from the position it kept. A
    /// DMA software reset restarts it from the ring.
    pub(super) fn derailed(&self) -> bool {
        let regs = T::regs();
        // Any state but stopped: it was seen suspended (TPS 6) and reading (TPS 3).
        regs.dmasr().read().tps() != 0 && {
            let current = regs.dmachtdr().read().htdap() as usize;
            let offset = current.wrapping_sub(self.desc.as_ptr() as usize);
            offset >= core::mem::size_of::<[TDes; N]>() || offset % core::mem::size_of::<TDes>() != 0
        }
    }
}

/// An RX DMA descriptor ring.
pub struct RDesRing<'d, T: Instance, const N: usize> {
    desc: &'d mut [RDes; N],
    buf: &'d mut [[u8; RX_BUF_SIZE]; N],
    index: usize,
    _phantom: PhantomData<T>,
}

impl<'d, T: Instance, const N: usize> RDesRing<'d, T, N> {
    pub(super) fn new(desc: &'d mut [RDes; N], buf: &'d mut [[u8; RX_BUF_SIZE]; N]) -> Self {
        for i in 0..N {
            let next = &desc[(i + 1) % N] as *const RDes as u32;
            desc[i].set_chain(RX_BUF_SIZE, buf[i].as_ptr() as u32, next);
        }

        let mut ring = Self {
            desc,
            buf,
            index: 0,
            _phantom: PhantomData,
        };
        ring.reset();
        ring
    }

    /// Discard received frames and restart the ring. DMA must be stopped,
    /// either before its first start or after a completed MAC/DMA software reset.
    pub(super) fn reset(&mut self) {
        for d in self.desc.iter_mut() {
            d.give_to_dma();
        }
        self.index = 0;
        T::regs()
            .dmardlar()
            .write(|w| w.set_srl(&self.desc[0] as *const RDes as u32));
    }

    /// Returns a reference to the received frame data if a complete frame is available.
    pub fn available(&mut self) -> Option<&mut [u8]> {
        // A buffer released just before DMA suspended needs a demand poll.
        // On a full ring that would only raise RBUS again, waking the driver
        // in a loop until a buffer is released.
        if T::regs().dmasr().read().rps() == RPS_SUSPENDED && self.dma_owns_current() {
            self.resume_rx();
        }

        // Skip frames spanning several descriptors and erroneous frames, so
        // that good frames queued behind them are not delayed until the next
        // interrupt. Ends at a good frame or at a descriptor the DMA owns
        // (every skipped descriptor is given back to the DMA).
        let status = loop {
            let status = self.desc[self.index].status();
            if status.is_owned_by_dma() {
                self.release_stuck_descriptor();
                return None;
            }
            if status.is_single_segment() && !status.has_error() {
                break status;
            }
            self.pop_packet();
        };

        // Extract frame length (includes CRC, subtract 4)
        let len = status.frame_len();
        let len = if len >= 4 { len - 4 } else { len };
        let len = len.min(RX_BUF_SIZE);

        fence(Ordering::Acquire);

        Some(&mut self.buf[self.index][..len])
    }

    /// Release the current RX descriptor back to DMA ownership.
    pub fn pop_packet(&mut self) {
        fence(Ordering::Release);
        self.desc[self.index].give_to_dma();

        // Publish ownership before notifying DMA that buffers are available.
        fence(Ordering::SeqCst);
        self.resume_rx();
        self.index = (self.index + 1) % N;
    }

    /// Recover the CH32V307 rev 0x10 RX stall after the DMA runs out of
    /// descriptors (`RBUS`).
    ///
    /// On that silicon the DMA can stop with `DMACHRDR` on a descriptor it
    /// owns while the next one stays with the CPU, and a demand poll does not
    /// move it. Giving that next descriptor back to the DMA loses its frame
    /// but lets reception continue. In a healthy ring a DMA-owned descriptor
    /// is never followed by a CPU-owned one, so this cannot fire elsewhere.
    fn release_stuck_descriptor(&mut self) {
        let next = (self.index + 1) % N;
        if next == self.index {
            return;
        }
        let d = &mut self.desc[next];
        if d.status().is_owned_by_dma() {
            return;
        }
        fence(Ordering::Release);
        d.give_to_dma();
        fence(Ordering::SeqCst);
        self.demand_poll();
    }

    fn resume_rx(&self) {
        let r = T::regs();
        let status = r.dmasr().read();

        // The interrupt handler may already have cleared RBUS. The process
        // state still tells us whether RX DMA is suspended waiting for buffers.
        if status.rps() == RPS_SUSPENDED {
            r.dmasr().write(|w| w.set_rbus(status.rbus()));
            self.demand_poll();
        }
    }

    /// Whether the descriptor at the DMA's cursor belongs to DMA. An off-ring
    /// cursor does not prevent a demand poll, so recovery can still proceed.
    fn dma_owns_current(&self) -> bool {
        let current = T::regs().dmachrdr().read().hrdap();
        self.desc
            .iter()
            .find(|d| *d as *const RDes as u32 == current)
            .map_or(true, |d| d.status().is_owned_by_dma())
    }

    fn demand_poll(&self) {
        T::regs().dmarpdr().write(|w| w.set_rpd(0));
    }
}

// ============================================================================
// Packet buffer queue (static allocation)
// ============================================================================

/// Static storage for DMA descriptors and packet buffers.
///
/// `TX` and `RX` are the number of descriptors (and buffers) in each ring.
/// Typical values: 2-4 for TX, 4-8 for RX.
///
/// # Usage
///
/// ```ignore
/// static QUEUE: StaticCell<PacketQueue<4, 4>> = StaticCell::new();
/// let queue = QUEUE.init(PacketQueue::new());
/// ```
pub struct PacketQueue<const TX: usize, const RX: usize> {
    pub(super) tx_desc: [TDes; TX],
    pub(super) rx_desc: [RDes; RX],
    pub(super) tx_buf: [[u8; TX_BUF_SIZE]; TX],
    pub(super) rx_buf: [[u8; RX_BUF_SIZE]; RX],
}

impl<const TX: usize, const RX: usize> PacketQueue<TX, RX> {
    /// Create a new zeroed packet queue.
    pub const fn new() -> Self {
        Self {
            tx_desc: [const { TDes::new() }; TX],
            rx_desc: [const { RDes::new() }; RX],
            tx_buf: [[0u8; TX_BUF_SIZE]; TX],
            rx_buf: [[0u8; RX_BUF_SIZE]; RX],
        }
    }
}

/// Token for receiving a single packet from the DMA ring.
///
/// Dropped without `consume()`, it leaves the frame in its descriptor, unless a
/// later recovery reset discards it.
pub struct RxToken<'a, 'd, T: Instance, const N: usize> {
    pub(super) rx: &'a mut RDesRing<'d, T, N>,
    pub(super) len: usize,
}

impl<T: Instance, const N: usize> RxToken<'_, '_, T, N> {
    /// Length of the frame, without its FCS.
    pub fn len(&self) -> usize {
        self.len
    }
}

/// Token for transmitting a single packet via the DMA ring.
pub struct TxToken<'a, 'd, T: Instance, const N: usize> {
    pub(super) tx: &'a mut TDesRing<'d, T, N>,
}

impl<'a, 'd, T: Instance, const N: usize> embassy_net_driver::RxToken for RxToken<'a, 'd, T, N> {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, f: F) -> R {
        let pkt = self.rx.available().expect("RxToken created without available packet");
        let r = f(pkt);
        self.rx.pop_packet();
        r
    }
}

impl<'a, 'd, T: Instance, const N: usize> embassy_net_driver::TxToken for TxToken<'a, 'd, T, N> {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let pkt = self.tx.available().expect("TxToken created without available buffer");
        let r = f(&mut pkt[..len]);
        self.tx.transmit(len);
        r
    }
}
