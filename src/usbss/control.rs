use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::{Context, Poll};

use embassy_usb_driver::{EndpointDisabledError, EndpointError};

use super::device::{slot, state, Inner, Phase, EP0_SIZE};
use super::Instance;

/// EP0 in SETUP flow mode: the controller answers the host with NRDY until
/// the next stage is armed, then sends ERDY.
pub(super) struct ControlPipe<'d, T: Instance> {
    /// `Inner::control_generation` of the SETUP being served.
    generation: u32,
    _lifetime: PhantomData<&'d mut T>,
}

impl<T: Instance> ControlPipe<'_, T> {
    pub(super) fn new() -> Self {
        Self {
            generation: 0,
            _lifetime: PhantomData,
        }
    }

    /// Runs one stage of the control transfer: `start` hands it to the
    /// controller, then the interrupt handler completes the EP0 slot. An OUT
    /// stage copies the received data to `out` and returns its length.
    ///
    /// Fails once a newer SETUP, a bus reset or a suspend ends the control transfer.
    async fn stage(
        &mut self,
        incoming: bool,
        out: &mut [u8],
        mut start: impl FnMut(&mut Inner),
    ) -> Result<usize, EndpointError> {
        let slot = slot(0, incoming);
        let mut started = false;
        poll_fn(|context| {
            state::<T>().endpoint_wakers[0].register(context.waker());
            state::<T>().inner.lock(|inner| {
                let mut inner = inner.borrow_mut();
                if !inner.powered || inner.suspended || inner.control_generation != self.generation {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                if !started {
                    started = true;
                    inner.endpoints[slot].phase = Phase::Busy;
                    start(&mut inner);
                    return Poll::Pending;
                }
                if inner.endpoints[slot].phase != Phase::Done {
                    return Poll::Pending;
                }
                inner.endpoints[slot].phase = Phase::Idle;
                if incoming {
                    return Poll::Ready(Ok(0));
                }
                let length = inner.endpoints[slot].transfer.progress;
                if length > out.len() {
                    return Poll::Ready(Err(EndpointError::BufferOverflow));
                }
                unsafe { inner.ep0.read(&mut out[..length]) };
                Poll::Ready(Ok(length))
            })
        })
        .await
    }

    /// Completes the status stage with an IN acknowledgement.
    async fn status_in(&mut self, address: Option<u8>) {
        let _ = self
            .stage(true, &mut [], |inner| {
                inner.address = address;
                inner.in_last = true;
                inner.regs.ep0_tx_ready(0, 0);
                inner.regs.ep0_rx_ready();
            })
            .await;
    }
}

impl<T: Instance> ControlPipe<'_, T> {
    /// Takes a pending SETUP packet.
    pub(super) fn poll_setup(&mut self, context: &mut Context<'_>) -> Poll<[u8; 8]> {
        state::<T>().endpoint_wakers[0].register(context.waker());
        state::<T>().inner.lock(|inner| {
            let mut inner = inner.borrow_mut();
            match inner.setup.take() {
                Some(setup) => {
                    self.generation = inner.control_generation;
                    Poll::Ready(setup)
                }
                None => Poll::Pending,
            }
        })
    }

    async fn data_out(&mut self, buffer: &mut [u8], _first: bool, _last: bool) -> Result<usize, EndpointError> {
        self.stage(false, buffer, |inner| inner.regs.ep0_rx_ready()).await
    }

    async fn data_in(&mut self, data: &[u8], first: bool, last: bool) -> Result<(), EndpointError> {
        if data.len() > EP0_SIZE {
            return Err(EndpointError::BufferOverflow);
        }
        // The last packet's stage ends with the status stage.
        self.stage(true, &mut [], |inner| {
            unsafe { inner.ep0.write(data) };
            let seq = if first { 0 } else { (inner.tx_seq + 1) & 0x1f };
            inner.in_last = last;
            inner.regs.ep0_tx_ready(seq, data.len() as u16);
        })
        .await
        .map(drop)
    }

    pub(super) async fn data_out_transfer(&mut self, buffer: &mut [u8]) -> Result<usize, EndpointError> {
        let mut total = 0;
        let mut first = true;
        loop {
            let chunk = &mut buffer[total..];
            let chunk_len = chunk.len().min(EP0_SIZE);
            let last = chunk.len() == chunk_len;
            let n = self.data_out(&mut chunk[..chunk_len], first, last).await?;
            total += n;
            first = false;
            if n < chunk_len || last {
                break;
            }
        }
        Ok(total)
    }

    pub(super) async fn data_in_transfer(&mut self, data: &[u8], needs_zlp: bool) -> Result<(), EndpointDisabledError> {
        let mut packets = data.len().div_ceil(EP0_SIZE).max(1);
        if needs_zlp && !data.is_empty() && data.len() % EP0_SIZE == 0 {
            packets += 1;
        }
        let mut chunks = data.chunks(EP0_SIZE);
        for i in 0..packets {
            // Past the end of `data`, the ZLP.
            let chunk = chunks.next().unwrap_or(&[]);
            self.data_in(chunk, i == 0, i == packets - 1)
                .await
                .map_err(|_| EndpointDisabledError)?;
        }
        Ok(())
    }

    pub(super) async fn accept(&mut self) {
        self.status_in(None).await;
    }

    pub(super) async fn reject(&mut self) {
        state::<T>().inner.lock(|inner| {
            let inner = inner.borrow();
            if inner.powered && inner.control_generation == self.generation {
                inner.regs.ep0_stall();
            }
        });
    }

    pub(super) async fn accept_set_address(&mut self, address: u8) {
        if address <= 127 {
            self.status_in(Some(address)).await;
        }
    }
}
