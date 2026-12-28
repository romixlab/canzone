//! A frame in the TX FIFO that is started later, by a single register write (FEATURES.md X2a).
//!
//! [FdCan::prepare_transmit] does the slow part of [FdCan::transmit] ahead of time: it checks the frame and copies it
//! into the message RAM. [FdCan::start_transmit] then only requests it, so a frame that has to start at a given time
//! starts there, whatever its length.
//!
//! The element of a prepared frame is not reserved: the FIFO sends its elements in the order of the put index (RM0468
//! Rev 3, "Tx FIFO"), so the next frame that goes into the FIFO takes the same one. The start of the prepared frame
//! then fails with [Error::PreparedTxTaken] and sends nothing.

use crate::fdcan::Transmit;
use crate::message_ram_layout::TxBufferIdx;
use crate::tx_completion::{self, TxRequest};
use crate::tx_rx::fill_data;
use crate::{Error, FdCan, FdCanInstance, TxFrameHeader};
use portable_atomic::{AtomicBool, AtomicU32, Ordering};

/// Counts what each instance wrote into its TX FIFO, and what erased it. A prepared frame is in its element while the
/// count stays the same.
static FIFO_WRITES: [AtomicU32; FdCanInstance::COUNT] =
    [const { AtomicU32::new(0) }; FdCanInstance::COUNT];

/// Whether the next element of each instance's TX FIFO holds a frame that a DMA may request at any time.
static FIFO_RESERVED: [AtomicBool; FdCanInstance::COUNT] =
    [const { AtomicBool::new(false) }; FdCanInstance::COUNT];

/// Keeps other frames out of the TX FIFO of `instance`.
pub(crate) fn reserve_fifo(instance: FdCanInstance) {
    FIFO_RESERVED[instance as usize].store(true, Ordering::Relaxed);
}

/// Lets frames into the TX FIFO of `instance` again.
pub(crate) fn release_fifo(instance: FdCanInstance) {
    FIFO_RESERVED[instance as usize].store(false, Ordering::Relaxed);
}

/// Whether the TX FIFO of `instance` takes no frame because of an armed one.
pub(crate) fn fifo_is_reserved(instance: FdCanInstance) -> bool {
    FIFO_RESERVED[instance as usize].load(Ordering::Relaxed)
}

/// Forgets the prepared or armed frame of `instance`, if there is one, and returns the count that the next one has.
///
/// Call it only with the `FdCan` borrowed mutably: two calls for one instance must not overlap.
pub(crate) fn forget(instance: FdCanInstance) -> u32 {
    release_fifo(instance);
    let writes = &FIFO_WRITES[instance as usize];
    let count = writes.load(Ordering::Relaxed).wrapping_add(1);
    writes.store(count, Ordering::Relaxed);
    count
}

/// A frame that [FdCan::prepare_transmit] put into the TX FIFO and that nothing has requested yet.
///
/// Dropping it is fine: the frame is never sent, and the next one takes its element.
#[must_use = "the frame is sent only by `start_transmit`"]
#[derive(Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PreparedTx {
    buffer: TxBufferIdx,
    count: u32,
}

impl PreparedTx {
    /// The frame that was just written into `buffer`.
    pub(crate) fn written(buffer: TxBufferIdx) -> Self {
        PreparedTx {
            buffer,
            count: forget(buffer.instance),
        }
    }

    /// The element the frame was written into.
    pub(crate) const fn buffer(&self) -> TxBufferIdx {
        self.buffer
    }

    /// The element of the frame, [Error::PreparedTxTaken] if it holds another one by now.
    pub(crate) fn check(&self, instance: FdCanInstance) -> Result<TxBufferIdx, Error> {
        if self.buffer.instance != instance {
            return Err(Error::WrongInstance);
        }
        if FIFO_WRITES[instance as usize].load(Ordering::Relaxed) != self.count {
            return Err(Error::PreparedTxTaken);
        }
        Ok(self.buffer)
    }
}

impl<M: Transmit> FdCan<M> {
    /// Writes a frame into the TX FIFO without requesting it.
    ///
    /// [FdCan::start_transmit] sends it. Fails like [FdCan::transmit]. Only the last prepared frame can be started, and
    /// only until another one goes into the FIFO, see [the module](crate::prepared_tx).
    pub fn prepare_transmit(
        &mut self,
        tx_header: TxFrameHeader,
        data: &[u8],
    ) -> Result<PreparedTx, Error> {
        #[cfg(feature = "h7")]
        if self.config.layout.tx_fifo_or_queue_len == 0 {
            return Err(Error::NoTxFifo);
        }
        #[cfg(feature = "h7")]
        let max = self.config.layout.tx_buffers_data_size.max_len();
        #[cfg(not(feature = "h7"))]
        let max = 64;
        let dlc = tx_header.dlc(data.len(), max)?;
        #[cfg(feature = "h7")]
        self.check_marker(&tx_header)?;
        if self.mixed_fifo_is_pending() {
            return Err(Error::TxQueueFull);
        }
        let idx = tx_completion::free_fifo_element(self.can, self.instance)?;
        let mut tx_buffer = self.message_ram().tx_fifo_element(idx.idx)?;
        tx_buffer.fill(&tx_header, dlc);
        fill_data(tx_buffer.data, &tx_header, data);
        Ok(PreparedTx::written(idx))
    }

    /// Requests the transmission of a prepared frame.
    ///
    /// Fails with [Error::PreparedTxTaken] if another frame went into the TX FIFO since, or if the message RAM was
    /// cleared or the instance was in Config mode: nothing is sent then.
    #[inline]
    pub fn start_transmit(&mut self, prepared: PreparedTx) -> Result<TxRequest, Error> {
        let buffer = prepared.check(self.instance)?;
        tx_completion::request(self.can, buffer)
    }

    /// [FdCan::start_transmit] that doesn't wait until the controller took the request, for a caller that starts a frame
    /// on another instance next.
    ///
    /// The [TxRequest] is as good: whoever asks for its outcome first does the rest. Ask while the frame is on its way:
    /// the first look at one that was sent already can take several hundred register reads.
    #[inline]
    pub fn start_transmit_at_once(&mut self, prepared: PreparedTx) -> Result<TxRequest, Error> {
        let buffer = prepared.check(self.instance)?;
        tx_completion::request_at_once(self.can, buffer)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn element(instance: FdCanInstance, idx: u8) -> TxBufferIdx {
        TxBufferIdx { instance, idx }
    }

    #[test]
    fn a_later_frame_takes_the_element() {
        let _alone = crate::tx_completion::test_lock::alone();
        let instance = FdCanInstance::FdCan1;
        let first = PreparedTx::written(element(instance, 1));
        assert_eq!(first.check(instance), Ok(element(instance, 1)));
        // the same element: nothing was requested in between
        let second = PreparedTx::written(element(instance, 1));
        assert_eq!(first.check(instance), Err(Error::PreparedTxTaken));
        assert_eq!(second.check(instance), Ok(element(instance, 1)));
        forget(instance);
        assert_eq!(second.check(instance), Err(Error::PreparedTxTaken));
    }

    #[test]
    fn instances_do_not_disturb_each_other() {
        let _alone = crate::tx_completion::test_lock::alone();
        let prepared = PreparedTx::written(element(FdCanInstance::FdCan1, 0));
        forget(FdCanInstance::FdCan2);
        assert!(prepared.check(FdCanInstance::FdCan1).is_ok());
        assert_eq!(
            prepared.check(FdCanInstance::FdCan2),
            Err(Error::WrongInstance)
        );
    }
}
