use core::future::poll_fn;
use core::sync::atomic::{compiler_fence, fence, Ordering};
use core::task::{Poll, Waker};

use super::word::Word;

#[derive(Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OverrunError;

pub trait DmaCtrl {
    /// A failed transfer invalidates the data just like a missed lap.
    fn has_error(&self) -> bool {
        false
    }

    /// Get the NDTR register value, i.e. the space left in the underlying
    /// buffer until the dma writer wraps.
    fn get_remaining_transfers(&self) -> usize;

    /// Get the transfer completed counter.
    /// This counter is incremented by the dma controller when NDTR is reloaded,
    /// i.e. when the writing wraps.
    fn get_complete_count(&self) -> usize;

    /// Reset the transfer completed counter to 0 and return the value just prior to the reset.
    fn reset_complete_count(&mut self) -> usize;

    /// Set the waker for a running poll_fn
    fn set_waker(&mut self, waker: &Waker);

    /// Whether the transfer-complete flag is set, i.e. its interrupt has not counted that lap yet.
    fn complete_pending(&self) -> bool;

    /// Clear the transfer-complete flag, so that its interrupt does not count that lap.
    fn clear_complete(&mut self);
}

/// A position in the ring buffer, counted in laps (`complete_count`) and words into the current
/// lap (`pos`). The read side of this file follows embassy-stm32's ring buffer
/// (embassy-rs/embassy@62622d7d2d998574d02d385694729bc0ba3a3fcc, `embassy-stm32/src/dma/ringbuffer.rs`).
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct DmaIndex {
    complete_count: usize,
    pos: usize,
}

impl DmaIndex {
    /// Reset the index to the start of the buffer (position 0, lap 0).
    fn reset(&mut self) {
        self.pos = 0;
        self.complete_count = 0;
    }

    /// Synchronise the index against the live DMA hardware state.
    fn dma_sync(&mut self, cap: usize, dma: &mut impl DmaCtrl) {
        // The ordering of the these lines matters.
        // FIRST reset complete count, THEN read remaining transfers.
        //
        // With this order when DMA wraps between these two reads,
        // `laps_completed` will be 0 while `pos` appears to go
        // backwards comparing to the previous value in `self.pos`.
        // This ensures that the approximated position never goes ahead of
        // the real DMA position.
        //
        // If the order was reversed and DMA wrapped between these two reads,
        // `laps_completed` will be 1 while `pos` has a value before wrap.
        // This is not acceptable since the approximated position will jump
        // ahead of the real DMA position.
        let laps_completed = dma.reset_complete_count();
        let remaining = dma.get_remaining_transfers();
        self.sync_raw(cap, laps_completed, remaining);
    }

    /// Synchronise the index from a lap count taken from the interrupt and an NDTR value read
    /// after it (see [`dma_sync`](Self::dma_sync) for why in that order).
    fn sync_raw(&mut self, cap: usize, laps_completed: usize, remaining: usize) {
        let pos = cap - remaining;
        // It is not acceptable for approximated position to go backward, so it
        // must be modified such that it is at least not behind previous position.
        // This also happens when the DMA wrapped but the transfer complete interrupt
        // has not run yet. Compare against the previous position including the laps
        // just counted because `self.pos` may still be extended from a previous wrap.
        //
        // It is possible for the following condition to be true in two cases:
        // - This function is called when DMA wraps and complete count is not yet recorded.
        //   So `laps_completed` is 0 and `pos < self.pos`. It is like `pos < prev_pos`
        //   which indicating going backward, therefore the condition detects it.
        // - The case above happens twice (or more) in a row.
        //   After the first call `self.pos` is already extended. During the second call
        //   DMA wraps again, but is not recorded in complete count, only the previous wrap is.
        //   So `laps_completed` is 1 and `cap + pos < self.pos`. It is like `cap + pos < cap + prev_pos`
        //   since `prev_pos` is already extended, so it is equivalent to `pos < prev_pos`
        //   which indicating going backward, therefore the condition detects it.
        //
        // `self.pos` is below `2 * cap`, so two laps or more never take this branch; testing that
        // first keeps `laps_completed * cap` from overflowing after a long time without reads.
        self.pos = if laps_completed < 2 && laps_completed * cap + pos < self.pos {
            // `self.complete_count` cannot be manually incremented here because in
            // next call to this function `laps_completed` will be 1, so it would
            // be applied twice. However `self.pos` can temporarily be extended
            // beyond normal range. The next call will set it back to normal value
            // and increment `self.complete_count` compensating `cap` added here.
            pos + cap
        } else {
            pos
        };
        // The interrupt's count wraps: fewer than 2^32 laps must end between two looks. The sum
        // saturates, which the overrun checks then catch before any multiplication.
        self.complete_count = self.complete_count.saturating_add(laps_completed);
    }

    /// Advance the index by `steps` words, incrementing `complete_count` for
    /// each full lap completed.
    fn advance(&mut self, cap: usize, steps: usize) {
        let next = self.pos + steps;
        // The reads advance by at most a lap from within a lap: no division then (a hardware
        // divide takes tens of cycles on these cores).
        if next < cap {
            self.pos = next;
        } else if next < 2 * cap {
            self.complete_count = self.complete_count.saturating_add(1);
            self.pos = next - cap;
        } else {
            self.complete_count = self.complete_count.saturating_add(next / cap);
            self.pos = next % cap;
        }
    }

    /// Subtract the smaller `complete_count` from both indices so that the
    /// absolute lap counts stay small. This prevents overflow in [`diff`] after
    /// many laps while leaving the relative difference unchanged.
    fn normalize(lhs: &mut DmaIndex, rhs: &mut DmaIndex) {
        let min_count = lhs.complete_count.min(rhs.complete_count);
        lhs.complete_count -= min_count;
        rhs.complete_count -= min_count;
    }

    /// Return how many words `self` is ahead of `rhs` in linear (unwrapped)
    /// space. A negative result means `self` is behind `rhs`: for the reader
    /// (`self` the DMA's index), a driver bug or an out-of-band DMA reset; for
    /// the writer (`self` the writer's index), the DMA has passed it.
    fn diff(&self, cap: usize, rhs: &DmaIndex) -> isize {
        self.total(cap) as isize - rhs.total(cap) as isize
    }

    fn total(&self, cap: usize) -> usize {
        self.complete_count * cap + self.pos
    }
}

/// A "read-only" ring-buffer to be used together with the DMA controller which
/// writes in a circular way, "uncontrolled" to the buffer.
///
/// The DMA's position is tracked as a lap count plus a position in the lap, so that the buffer
/// can tell how far the DMA is ahead of the reader, wrap included.
pub struct ReadableDmaRingBuffer<'a, W: Word> {
    pub(crate) dma_buf: &'a mut [W],
    write_index: DmaIndex,
    read_index: DmaIndex,
    /// Words are read by whole multiples of this (a frame of the peripheral); 1 by default.
    align: usize,
}

impl<'a, W: Word> ReadableDmaRingBuffer<'a, W> {
    /// Construct an empty buffer.
    pub fn new(dma_buf: &'a mut [W]) -> Self {
        Self {
            dma_buf,
            write_index: Default::default(),
            read_index: Default::default(),
            align: 1,
        }
    }

    /// Read only whole groups of `words` (a peripheral's frame): each read takes the largest
    /// multiple of `words` available that fits. Kept across `reset`, which restarts the reader at a
    /// group boundary; `clear` while the DMA runs leaves the reader where the DMA is, possibly
    /// inside a group, so a reader with groups restarts with `reset`.
    ///
    /// Panics if `words` is 0, if the buffer is shorter than two groups or not a multiple of
    /// `words`, or if the reader is not at a group boundary.
    #[allow(dead_code)]
    pub(crate) fn set_alignment(&mut self, words: usize) {
        let cap = self.cap();
        assert!(words > 0, "ring buffer alignment of 0 words");
        assert!(
            cap >= 2 * words,
            "ring buffer shorter than two groups of {} words",
            words
        );
        assert!(cap % words == 0, "ring buffer length not a multiple of {} words", words);
        assert!(
            self.read_index.pos % words == 0,
            "ring buffer reader between two groups"
        );
        self.align = words;
    }

    /// Reset the ring buffer to its initial state: empty, from the DMA's current position.
    ///
    /// A lap that ended before that position goes with the dropped data: if its interrupt has not
    /// run yet, its transfer-complete flag is cleared, or that interrupt would count it as a lap
    /// of the new data.
    pub fn clear(&mut self, dma: &mut impl DmaCtrl) {
        loop {
            // The interrupt cannot run in this critical section. A lap that ended before goes with
            // the dropped data: its flag is cleared first. A lap that ends while the position is
            // read sets the flag again, and may have ended on either side of the position: try
            // again (the next attempt drops that lap too, whether its interrupt counted it in
            // between or its flag is still set).
            let cap = self.cap();
            let write_index = &mut self.write_index;
            let settled = critical_section::with(|_| {
                dma.clear_complete();
                dma.reset_complete_count();
                write_index.reset();
                write_index.dma_sync(cap, dma);
                !dma.complete_pending()
            });
            if settled {
                break;
            }
        }
        // The writer may stay at `cap` (NDTR read as 0, the reload's lap still to be counted),
        // which its next sync needs; the reader starts at 0 of the next lap, the same place.
        self.read_index = self.write_index;
        self.read_index.advance(self.cap(), 0);
    }

    /// The capacity of the ringbuffer
    pub const fn cap(&self) -> usize {
        self.dma_buf.len()
    }

    /// Sync against the DMA hardware and return the number of readable elements available.
    ///
    /// A DMA position behind the reader (only possible if the channel was reset behind this
    /// buffer's back) is reported as an overrun too: either way the data cannot be trusted.
    fn sync_len(&mut self, dma: &mut impl DmaCtrl) -> Result<usize, OverrunError> {
        self.write_index.dma_sync(self.cap(), dma);
        DmaIndex::normalize(&mut self.write_index, &mut self.read_index);
        // More than a lap apart is an overrun (or a DMA behind the reader) whatever the
        // positions. Checking it first keeps `complete_count * cap` in `diff` from overflowing
        // when the buffer goes unread for a long time.
        if self.write_index.complete_count > 1 || self.read_index.complete_count > 1 {
            return Err(OverrunError);
        }

        let diff = self.write_index.diff(self.cap(), &self.read_index);

        if diff < 0 || diff > self.cap() as isize {
            Err(OverrunError)
        } else {
            Ok(diff as usize)
        }
    }

    /// Read elements from the ring buffer
    /// Return a tuple of the length read and the length remaining in the buffer
    /// If not all of the elements were read, then there will be some elements in the buffer remaining
    /// The length remaining is the capacity, ring_buf.len(), less the elements remaining after the read
    /// OverrunError is returned if the portion to be read was overwritten by the DMA controller.
    pub fn read(&mut self, dma: &mut impl DmaCtrl, buf: &mut [W]) -> Result<(usize, usize), OverrunError> {
        let (len, unread) = self.read_raw(dma, buf)?;
        Ok((len, self.cap() - unread))
    }

    /// Read an exact number of elements from the ringbuffer.
    ///
    /// Returns the remaining number of elements available for immediate reading.
    /// OverrunError is returned if the portion to be read was overwritten by the DMA controller.
    ///
    /// Async/Wake Behavior:
    /// The underlying DMA peripheral only can wake us when its buffer pointer has reached the halfway point,
    /// and when it wraps around. This means that when called with a buffer of length 'M', when this
    /// ring buffer was created with a buffer of size 'N':
    /// - If M equals N/2 or N/2 divides evenly into M, this function will return every N/2 elements read on the DMA source.
    /// - Otherwise, this function may need up to N/2 extra elements to arrive before returning.
    pub async fn read_exact(&mut self, dma: &mut impl DmaCtrl, buffer: &mut [W]) -> Result<usize, OverrunError> {
        let mut read_data = 0;
        let buffer_len = buffer.len();
        assert!(
            buffer_len % self.align == 0,
            "read_exact of {} words, not a multiple of {}",
            buffer_len,
            self.align
        );

        poll_fn(|cx| {
            dma.set_waker(cx.waker());

            match self.read_raw(dma, &mut buffer[read_data..]) {
                Ok((len, unread)) => {
                    read_data += len;
                    if read_data == buffer_len {
                        Poll::Ready(Ok(unread))
                    } else {
                        Poll::Pending
                    }
                }
                Err(e) => Poll::Ready(Err(e)),
            }
        })
        .await
    }

    /// Read elements: the length read and the number of elements still unread after it.
    fn read_raw(&mut self, dma: &mut impl DmaCtrl, buf: &mut [W]) -> Result<(usize, usize), OverrunError> {
        fence(Ordering::Acquire);

        if dma.has_error() {
            return Err(OverrunError);
        }
        let available = self.sync_len(dma)?;
        // Whole groups only: the reader stays at a group boundary.
        let readable = available.min(buf.len());
        let readable = readable - readable % self.align;
        if readable == 0 {
            return Ok((0, available));
        }
        debug_assert!(self.read_index.pos % self.align == 0);

        let read_start = self.read_index;
        self.copy_from(read_start.pos, &mut buf[..readable]);

        // The DMA may have caught up with the read position and written into the
        // copied data meanwhile. All of it is intact if the DMA is still at most
        // one buffer length ahead of the first word copied. The copy has to
        // complete before the DMA position is read.
        fence(Ordering::SeqCst);
        self.write_index.dma_sync(self.cap(), dma);
        // A lap that ends between that sync's lap count and NDTR reads, with the DMA back at the
        // position of the previous sync, is invisible to it; its interrupt has counted it by now,
        // so sync again before trusting the copy.
        if dma.get_complete_count() != 0 {
            self.write_index.dma_sync(self.cap(), dma);
        }
        // More than a lap apart is an overrun before any multiplication (laps may have piled up
        // while the copy was preempted).
        if dma.has_error()
            || self.write_index.complete_count > read_start.complete_count + 1
            || self.write_index.diff(self.cap(), &read_start) > self.cap() as isize
        {
            return Err(OverrunError);
        }

        self.read_index = read_start;
        self.read_index.advance(self.cap(), readable);

        let remaining = self.write_index.diff(self.cap(), &self.read_index).max(0) as usize;
        Ok((readable, remaining))
    }

    /// Copy `buf.len()` words from the DMA buffer into `buf`, starting at buffer
    /// position `start` and wrapping at the end of the buffer.
    ///
    /// Copies in at most two contiguous runs, so there is no modulo per word.
    fn copy_from(&self, start: usize, buf: &mut [W]) {
        let cap = self.cap();
        assert!(start < cap && buf.len() <= cap);
        let src = self.dma_buf.as_ptr();
        let (head, tail) = buf.split_at_mut(buf.len().min(cap - start));
        for (i, w) in head.iter_mut().enumerate() {
            // SAFETY: `start + i < cap`. Volatile, because the DMA writes the buffer.
            *w = unsafe { core::ptr::read_volatile(src.add(start + i)) };
        }
        for (i, w) in tail.iter_mut().enumerate() {
            // SAFETY: `i < buf.len() - (cap - start) <= start < cap`.
            *w = unsafe { core::ptr::read_volatile(src.add(i)) };
        }
    }
}

/// A "write-only" ring buffer to be used together with the DMA controller which
/// reads it in a circular way, "uncontrolled".
///
/// The DMA's position and the writer's are each counted in laps and words into the lap, as on the
/// read side; the words between them wait for the DMA. The buffer's content when it is created or
/// cleared counts as one lap written: started as is, the DMA plays it once, then what is written
/// after it.
///
/// Once the DMA has reached the writer, it may play words that were not written for its lap, and
/// those cannot be taken back: every write fails from then on, until the buffer is cleared. The same goes
/// once the DMA's position is lost, seen behind where it was: two laps have then ended with their
/// interrupt held off.
///
/// Writes also fail once the DMA is stopped, until the buffer is cleared: a channel enabled again
/// starts from the start of the buffer, not where it stopped, so what was written for the rest of
/// the lap would not come next.
pub struct WritableDmaRingBuffer<'a, W: Word> {
    pub(crate) dma_buf: &'a mut [W],
    /// What the DMA has read, as last seen.
    read_index: DmaIndex,
    /// What has been written.
    write_index: DmaIndex,
    /// The DMA has reached the writer; cleared by `clear`.
    failed: bool,
    /// New or cleared, and not started since: the DMA stands at word 0.
    ready: bool,
    /// Started, then stopped: cleared by `clear`.
    stopped: bool,
    /// Words are written by whole multiples of this (a peripheral's frame); 1 by default.
    align: usize,
}

impl<'a, W: Word> WritableDmaRingBuffer<'a, W> {
    /// Construct a buffer whose content counts as one lap written, the DMA at word 0.
    pub fn new(dma_buf: &'a mut [W]) -> Self {
        let mut ringbuf = Self {
            dma_buf,
            read_index: Default::default(),
            write_index: Default::default(),
            failed: false,
            ready: true,
            stopped: false,
            align: 1,
        };
        ringbuf.write_index.advance(ringbuf.cap(), ringbuf.cap());
        ringbuf
    }

    /// Reset the ring buffer to its initial state, for a channel stopped with its count reloaded to
    /// the whole buffer: the content counts as one lap written, the DMA at word 0.
    ///
    /// A lap that ended before goes with the old data: its transfer-complete flag is cleared, or its
    /// interrupt would count it as a lap of the new data.
    pub fn clear(&mut self, dma: &mut impl DmaCtrl) {
        critical_section::with(|_| {
            dma.clear_complete();
            dma.reset_complete_count();
        });
        self.read_index.reset();
        self.write_index.reset();
        self.write_index.advance(self.cap(), self.cap());
        self.failed = false;
        self.ready = true;
        self.stopped = false;
    }

    /// Record that the DMA is started: its position moves from now on, so
    /// [`write_immediate`](Self::write_immediate) is refused until the next [`clear`](Self::clear)
    /// (the wrapper's `reset`, which its `clear` also runs).
    pub fn set_started(&mut self) {
        self.ready = false;
        self.stopped = false;
    }

    /// Record that the DMA was stopped after being started: writes are refused until the next
    /// [`clear`](Self::clear). Before the first start, nothing changes.
    pub fn set_stopped(&mut self) {
        if !self.ready {
            self.stopped = true;
        }
    }

    /// Whether the DMA was stopped after being started, and the buffer not cleared since.
    pub fn is_stopped(&self) -> bool {
        self.stopped
    }

    /// Whether the DMA is started and not stopped since.
    pub fn is_started(&self) -> bool {
        !self.ready && !self.stopped
    }

    /// Write only whole groups of `words` (a peripheral's frame): `write` takes the largest
    /// multiple of `words` that fits and reports the free space in whole groups; `write_exact` and
    /// `write_immediate` take a multiple of `words`. Kept across `clear` and `fill`.
    ///
    /// Panics if `words` is 0, if the buffer is shorter than two groups or not a multiple of
    /// `words`, or if the writer is not at a group boundary.
    #[allow(dead_code)]
    pub(crate) fn set_alignment(&mut self, words: usize) {
        let cap = self.cap();
        assert!(words > 0, "ring buffer alignment of 0 words");
        assert!(
            cap >= 2 * words,
            "ring buffer shorter than two groups of {} words",
            words
        );
        assert!(cap % words == 0, "ring buffer length not a multiple of {} words", words);
        assert!(
            self.write_index.pos % words == 0,
            "ring buffer writer between two groups"
        );
        self.align = words;
    }

    /// Set every word of a new or cleared buffer (not started since) to `value`: the DMA plays a
    /// lap of it, and the first word `write` adds is word 0 of the next lap.
    ///
    /// Refused once started (a panic in debug builds): the DMA's position would no longer be known.
    #[allow(dead_code)]
    pub(crate) fn fill(&mut self, value: W) -> Result<(), OverrunError> {
        debug_assert!(self.ready, "fill of a started ring buffer");
        if !self.ready {
            return Err(OverrunError);
        }
        let dst = self.dma_buf.as_mut_ptr();
        for i in 0..self.cap() {
            // SAFETY: `i < cap`. Volatile, because the DMA reads the buffer.
            unsafe { core::ptr::write_volatile(dst.add(i), value) };
        }
        let cap = self.cap();
        self.read_index.reset();
        self.write_index.reset();
        self.write_index.advance(cap, cap);
        Ok(())
    }

    /// The capacity of the ringbuffer
    pub const fn cap(&self) -> usize {
        self.dma_buf.len()
    }

    /// Write elements from the start of the buffer, before the DMA is started (after `new` or
    /// `clear`). They are then all that waits for the DMA: the rest of the buffer keeps its content
    /// but counts as free. An empty `buf` changes nothing; one longer than the buffer is cut to its
    /// length.
    ///
    /// Returns the number of elements written and the free space left.
    pub fn write_immediate(&mut self, buf: &[W]) -> Result<(usize, usize), OverrunError> {
        if !self.ready {
            return Err(OverrunError);
        }
        assert!(
            buf.len() % self.align == 0,
            "write_immediate of {} words, not a multiple of {}",
            buf.len(),
            self.align
        );
        let cap = self.cap();
        let len = buf.len().min(cap);
        if len > 0 {
            self.copy_to(0, &buf[..len]);
            self.write_index.reset();
            self.write_index.advance(cap, len);
        }
        // Not started: the DMA has read nothing, the free space is all but what waits.
        Ok((len, cap - self.write_index.diff(cap, &self.read_index) as usize))
    }

    /// Write an exact number of elements to the ringbuffer.
    ///
    /// Returns the free space left after the last write.
    ///
    /// If the future is dropped before it completes, the elements already written stay in the
    /// buffer and their number is lost; call [`write`](Self::write) in a loop to keep count.
    ///
    /// Before the DMA is started, nothing would free space: fails, writing nothing, if `buffer`
    /// does not fit in the free space.
    ///
    /// Between writes it waits for the DMA's half-transfer and transfer-complete interrupts, then
    /// looks again: a wake may find too little room, and it waits again. It writes twice at most per
    /// poll and asks to be polled again if room is left. If the peripheral stops asking for data,
    /// nothing wakes it, except on the CH32V003 and CH32V203: their DMA stops while the core
    /// sleeps, so it polls again at once for as long as it waits.
    pub async fn write_exact(&mut self, dma: &mut impl DmaCtrl, buffer: &[W]) -> Result<usize, OverrunError> {
        assert!(
            buffer.len() % self.align == 0,
            "write_exact of {} words, not a multiple of {}",
            buffer.len(),
            self.align
        );
        if self.ready {
            let cap = self.cap();
            let free = cap - self.write_index.diff(cap, &self.read_index) as usize;
            if buffer.len() > free {
                return Err(OverrunError);
            }
        }
        let mut written_data = 0;
        let buffer_len = buffer.len();

        poll_fn(|cx| {
            dma.set_waker(cx.waker());

            compiler_fence(Ordering::SeqCst);

            // Write again if there is room: the DMA may make some during a write, and the interrupts
            // that wake this task may not come before it has made more. Twice at most, then poll
            // again: a DMA that keeps making room must not keep the executor here.
            for _ in 0..2 {
                match self.write(dma, &buffer[written_data..buffer_len]) {
                    Ok((len, remaining)) => {
                        written_data += len;
                        if written_data == buffer_len {
                            return Poll::Ready(Ok(remaining));
                        }
                        if remaining == 0 {
                            // As in `Transfer::poll`: on the CH32V003 and CH32V203 the DMA makes
                            // no progress while the core sleeps, so poll again at once.
                            #[cfg(any(ch32v003, ch32v203))]
                            cx.waker().wake_by_ref();
                            return Poll::Pending;
                        }
                    }
                    Err(e) => return Poll::Ready(Err(e)),
                }
            }
            cx.waker().wake_by_ref();
            Poll::Pending
        })
        .await
    }

    /// Write elements after those waiting for the DMA, as many as there is free space for.
    ///
    /// Returns the number of elements written and the free space left after them.
    ///
    /// Fails once the DMA has reached the writer, as it may then have played a word not written for
    /// its lap, and from then on until [`clear`](Self::clear); the same once the DMA's position is
    /// lost (see the type's documentation). When that is seen before the copy, nothing is copied;
    /// when it is seen after the copy, the copied elements stay in the buffer and the DMA may play
    /// them. Fails also while the DMA is stopped, copying nothing.
    pub fn write(&mut self, dma: &mut impl DmaCtrl, buf: &[W]) -> Result<(usize, usize), OverrunError> {
        if self.failed || self.stopped {
            return Err(OverrunError);
        }
        // Whole groups only: the free space is counted, and written, in whole groups.
        let align = self.align;
        let free = self.sync_free(dma)?;
        let free = free - free % align;
        let len = free.min(buf.len());
        let len = len - len % align;
        if len == 0 {
            return Ok((0, free));
        }
        self.copy_to(self.write_index.pos, &buf[..len]);

        // The DMA may have reached the copied elements meanwhile and played the first one before
        // it was written. The copy has to complete before the DMA position is read again; the
        // write index has not moved yet, so the same check tells.
        fence(Ordering::SeqCst);
        let free = self.sync_free(dma)?;
        // No sequence of calls gets here with less room than the look before the copy found for
        // `len`: the DMA's position never goes back (`sync_free` fails if it seems to), and a look
        // that counts a pending lap for its check only (the lap it adds to `dma_index`) never finds
        // room, as the DMA is then a lap past a position at or beyond the last look's, so at or past
        // the writer. The check turns what would be an underflow into an error.
        if free < len {
            self.failed = true;
            return Err(OverrunError);
        }
        self.write_index.advance(self.cap(), len);
        let free = free - len;
        Ok((len, free - free % align))
    }

    /// Look at the DMA and return the free space, what it has read in the lap before the writer's
    /// position. Fails, and stays failed, once the DMA has reached the writer.
    fn sync_free(&mut self, dma: &mut impl DmaCtrl) -> Result<usize, OverrunError> {
        let cap = self.cap();
        // The interrupt cannot run in this critical section: the lap count is taken once (taking it
        // clears it) and no lap is added to it meanwhile. A lap that ends while NDTR is read sets
        // the transfer-complete flag between its two reads; NDTR may then be from before the
        // reload, and is read again (the flag stays set, its interrupt held off). A second lap
        // ending in here is outside the contract (`WritableRingBuffer`: a lap lasts longer than
        // this look).
        let (laps, remaining, lap_ended) = critical_section::with(|_| {
            let laps = dma.reset_complete_count();
            let before = dma.complete_pending();
            let mut remaining = dma.get_remaining_transfers();
            let lap_ended = dma.complete_pending();
            if lap_ended && !before {
                remaining = dma.get_remaining_transfers();
            }
            (laps, remaining, lap_ended)
        });
        let last_pos = self.read_index.pos;
        self.read_index.sync_raw(cap, laps, remaining);
        // `sync_raw` takes a position behind the last one for one lap whose interrupt has not run
        // yet. Still behind with no lap counted, two laps have ended uncounted, which the interrupt
        // running once a lap rules out: where the DMA stands is unknown. With a lap counted, the
        // position never goes back.
        let went_back = laps == 0 && self.read_index.pos < last_pos;
        DmaIndex::normalize(&mut self.read_index, &mut self.write_index);
        // The DMA's position may stand up to a lap past its lap count (NDTR read as 0, or a lap
        // whose interrupt has not run yet), and the writer up to a lap past that position: two laps
        // on the write side. Further apart is a failure whatever the positions; checking it first
        // keeps `complete_count * cap` in `diff` from overflowing after many laps without a write.
        if !went_back && self.read_index.complete_count <= 1 && self.write_index.complete_count <= 2 {
            // A lap ended with its flag still set while the position is within the lap: the DMA has
            // wrapped without the count or NDTR showing it. It counts for this check only: its
            // interrupt will count it, and the next look finds it. A position at `cap` or beyond
            // already shows the end of the lap (NDTR read as 0, or a position gone back).
            let mut dma_index = self.read_index;
            if lap_ended && dma_index.pos < cap {
                dma_index.complete_count += 1;
            }
            // Reached, not only passed: the DMA reads a word before NDTR counts it, so the word at
            // the writer's position may be gone already.
            let waiting = self.write_index.diff(cap, &dma_index);
            if waiting > 0 && waiting <= cap as isize {
                return Ok(cap - waiting as usize);
            }
        }
        self.failed = true;
        Err(OverrunError)
    }

    /// Copy `buf` into the DMA buffer from position `start`, wrapping at the end of the buffer.
    ///
    /// Copies in at most two contiguous runs, so there is no modulo per word.
    fn copy_to(&mut self, start: usize, buf: &[W]) {
        let cap = self.cap();
        assert!(start < cap && buf.len() <= cap);
        let (head, tail) = buf.split_at(buf.len().min(cap - start));
        let (front, back) = self.dma_buf.split_at_mut(start);
        // Volatile because the DMA controller may read this memory concurrently.
        for (slot, &word) in back.iter_mut().zip(head).chain(front.iter_mut().zip(tail)) {
            unsafe { core::ptr::write_volatile(slot, word) };
        }
    }
}
