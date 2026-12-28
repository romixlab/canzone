//! A prepared frame that hardware starts, not the CPU (FEATURES.md X2b).
//!
//! A timer's compare event can have a DMA channel write the request of a frame, so that the frame starts at a planned
//! count whatever the CPU does at that moment. The caller sets up the timer and the DMA, the driver keeps the books:
//!
//! 1. [FdCan::prepare_transmit] writes the frame, [FdCan::arm_transmit] reserves its element for the start.
//! 2. The DMA gets one word to write: [ArmedTx::request_bits] into [ArmedTx::request_register].
//! 3. The DMA has written: [FdCan::armed_transmit_started] returns the [TxRequest] of the frame.
//! 4. Or the caller stops the DMA before it writes: [FdCan::call_off_transmit] returns the [PreparedTx].
//!
//! While a frame is armed, nothing else goes into the TX FIFO: every other frame would take the same element, and the
//! DMA would request that one, or send it twice. [FdCan::transmit] fails with [Error::TxQueueFull] until step 3 or 4,
//! and the async calls wait. For a frame that can't wait, stop the DMA and call the armed one off first. The dedicated
//! TX buffers of the H7 are not affected.

use crate::fdcan::Transmit;
use crate::prepared_tx::{self, PreparedTx};
use crate::tx_completion::{self, TxRequest};
use crate::{Error, FdCan};

/// A frame in the TX FIFO whose request a DMA writes.
///
/// It has to go back to the driver, through [FdCan::armed_transmit_started] or [FdCan::call_off_transmit]: after a
/// drop, the TX FIFO takes no frame until the instance was in Config mode.
#[must_use = "the TX FIFO takes no other frame until this one started or was called off"]
#[derive(Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ArmedTx {
    prepared: PreparedTx,
}

impl ArmedTx {
    /// Where the DMA writes [ArmedTx::request_bits]: the TXBAR register, a 32-bit word.
    pub fn request_register(&self) -> *mut u32 {
        self.prepared
            .buffer()
            .instance
            .regs()
            .txbar()
            .as_ptr()
            .cast()
    }

    /// What the DMA writes, once. A second write would send the frame again.
    pub const fn request_bits(&self) -> u32 {
        1 << self.prepared.buffer().idx
    }
}

impl<M: Transmit> FdCan<M> {
    /// Reserves the TX FIFO for a prepared frame that a DMA requests, see [the module](crate::armed_tx).
    ///
    /// Fails with [Error::PreparedTxTaken] like [FdCan::start_transmit]. Frames that wait in the FIFO already go out
    /// first.
    ///
    /// Stop the DMA before the instance enters Config mode or its message RAM is cleared: both end the reservation, and
    /// a later write of the DMA requests whatever the element holds then.
    pub fn arm_transmit(&mut self, prepared: PreparedTx) -> Result<ArmedTx, Error> {
        let buffer = prepared.check(self.instance)?;
        tx_completion::before_request(self.can, buffer)?;
        prepared_tx::reserve_fifo(self.instance);
        Ok(ArmedTx { prepared })
    }

    /// Takes over the frame that the DMA requested, and frees the TX FIFO.
    ///
    /// Call it only after the DMA wrote the request, its transfer counter tells: the driver can't check it. The frame
    /// may have been sent by then.
    ///
    /// [Error::PreparedTxTaken] if the instance was in Config mode since or its message RAM was cleared.
    pub fn armed_transmit_started(&mut self, armed: ArmedTx) -> Result<TxRequest, Error> {
        let buffer = armed.prepared.check(self.instance)?;
        // The element holds a requested frame from here on.
        prepared_tx::forget(self.instance);
        let request = tx_completion::requested(buffer)?;
        tx_completion::wake_space(self.instance);
        Ok(request)
    }

    /// Frees the TX FIFO without a start. The frame is prepared as before: start it, arm it again, or drop it.
    ///
    /// Call it only after the DMA was stopped and had not written, its transfer counter tells: the driver can't check
    /// it.
    ///
    /// [Error::PreparedTxTaken] if the instance was in Config mode since or its message RAM was cleared.
    pub fn call_off_transmit(&mut self, armed: ArmedTx) -> Result<PreparedTx, Error> {
        armed.prepared.check(self.instance)?;
        prepared_tx::release_fifo(self.instance);
        tx_completion::wake_space(self.instance);
        Ok(armed.prepared)
    }
}
