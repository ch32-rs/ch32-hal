use core::marker::PhantomData;
use core::task::{Context, Poll};

use embassy_usb_driver::{EndpointDisabledError, EndpointError};

use super::endpoint::{read_packet, write_packet};
use super::{Instance, Registers, ACK, PRESERVE_FLAGS, STALL};

/// The control pipe, which `Bus` drives with its `control_*` methods.
pub(super) struct ControlPipe<'d, T: Instance> {
    max_packet_size: u16,
    generation: u32,
    _lifetime: PhantomData<&'d mut T>,
}

impl<T: Instance> ControlPipe<'_, T> {
    pub(super) fn new(max_packet_size: u16) -> Self {
        Self {
            max_packet_size,
            generation: 0,
            _lifetime: PhantomData,
        }
    }

    fn prepare(&self, incoming: bool, first: bool) -> Result<(), EndpointError> {
        T::state().inner.lock(|inner| {
            let inner = inner.borrow();
            let endpoint = &inner.endpoints[incoming as usize];
            if !inner.powered || inner.control_suspended || !endpoint.enabled || endpoint.generation != self.generation {
                return Err(EndpointError::Disabled);
            }
            let regs = Registers(T::REGS);
            if regs.control(0, false).read() & 0x88 == 0x88 {
                return Err(EndpointError::Disabled);
            }
            if first {
                regs.control(0, incoming)
                    .modify(|value| *value = (*value & 3) | 4 | PRESERVE_FLAGS);
            }
            if !incoming {
                regs.control(0, false)
                    .modify(|value| *value = (*value & 4) | ACK | PRESERVE_FLAGS);
            }
            Ok(())
        })
    }

    async fn status_in(&mut self) -> Result<(), EndpointError> {
        self.prepare(true, true)?;
        write_packet::<T>(0, &[], Some(self.generation)).await
    }
}

impl<T: Instance> ControlPipe<'_, T> {
    pub(super) fn max_packet_size(&self) -> usize {
        usize::from(self.max_packet_size)
    }

    /// Takes a pending SETUP packet.
    pub(super) fn poll_setup(&mut self, context: &mut Context<'_>) -> Poll<[u8; 8]> {
        T::state().endpoint_wakers[0].register(context.waker());
        T::state().inner.lock(|inner| {
            let mut inner = inner.borrow_mut();
            if let Some(setup) = inner.setup.take() {
                self.generation = inner.endpoints[0].generation;
                inner.control_suspended = false;
                return Poll::Ready(setup);
            }
            if inner.powered {
                Registers(T::REGS)
                    .control(0, false)
                    .modify(|value| *value = (*value & 4) | ACK | PRESERVE_FLAGS);
            }
            Poll::Pending
        })
    }

    async fn data_out(&mut self, buffer: &mut [u8], first: bool, _last: bool) -> Result<usize, EndpointError> {
        self.prepare(false, first)?;
        read_packet::<T>(0, buffer, Some(self.generation)).await
    }

    async fn data_in(&mut self, data: &[u8], first: bool, last: bool) -> Result<(), EndpointError> {
        if data.len() > usize::from(self.max_packet_size) {
            return Err(EndpointError::BufferOverflow);
        }
        self.prepare(true, first)?;
        if last {
            self.prepare(false, true)?;
        }
        write_packet::<T>(0, data, Some(self.generation)).await?;
        if last {
            read_packet::<T>(0, &mut [], Some(self.generation)).await?;
        }
        Ok(())
    }

    pub(super) async fn data_out_transfer(&mut self, buffer: &mut [u8]) -> Result<usize, EndpointError> {
        let max_packet_size = self.max_packet_size();
        let mut total = 0;
        let mut first = true;
        loop {
            let chunk = &mut buffer[total..];
            let chunk_len = chunk.len().min(max_packet_size);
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
        let max_packet_size = self.max_packet_size();
        let mut packets = data.len().div_ceil(max_packet_size).max(1);
        if needs_zlp && !data.is_empty() && data.len() % max_packet_size == 0 {
            packets += 1;
        }
        let mut chunks = data.chunks(max_packet_size);
        for i in 0..packets {
            // Past the end of `data`, the ZLP.
            let chunk = chunks.next().unwrap_or(&[]);
            // The only other error is a status stage with data, which aborts the request too.
            self.data_in(chunk, i == 0, i == packets - 1)
                .await
                .map_err(|_| EndpointDisabledError)?;
        }
        Ok(())
    }

    pub(super) async fn accept(&mut self) {
        let _ = self.status_in().await;
    }

    pub(super) async fn reject(&mut self) {
        T::state().inner.lock(|inner| {
            let mut inner = inner.borrow_mut();
            if inner.powered
                && inner.endpoints[0].generation == self.generation
                && Registers(T::REGS).control(0, false).read() & 0x88 != 0x88
            {
                for incoming in [false, true] {
                    inner.endpoints[incoming as usize].stalled = true;
                    Registers(T::REGS).control(0, incoming).write_value(STALL);
                }
            }
        });
    }

    pub(super) async fn accept_set_address(&mut self, address: u8) {
        if address > 127 || self.status_in().await.is_err() {
            return;
        }
        T::state().inner.lock(|inner| {
            let inner = inner.borrow();
            if inner.powered
                && inner.endpoints[0].generation == self.generation
                && Registers(T::REGS).control(0, false).read() & 0x88 != 0x88
            {
                T::REGS.usb_dev_ad().write(|reg| reg.set_mask_usb_addr(address));
            }
        });
    }
}
