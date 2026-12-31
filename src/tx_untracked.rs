//! Transmit requests without a record of how they ended: takes the place of `tx_completion` in a build without the
//! feature `tx-outcomes`, for a node short of flash that never asks.
//!
//! A buffer is free when it is in neither TXBAR nor TXBRP. A request moves from the first to the second once the core
//! has scanned it, so TXBAR is read first.

use core::marker::PhantomData;

use crate::message_ram_layout::TxBufferIdx;
use crate::pac::fdcan::Fdcan;
use crate::pac::fdcan::regs::Txbar;
use crate::{Error, FdCanInstance};

#[cfg(feature = "asynchronous")]
use crate::{FdCan, Interrupts, TxFrameHeader, fdcan::Transmit};
#[cfg(feature = "asynchronous")]
use core::{future::poll_fn, task::Poll};
#[cfg(feature = "asynchronous")]
use embassy_sync::waitqueue::AtomicWaker;

/// One transmit request. Without the feature `tx-outcomes` it only names the buffer.
#[derive(Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxRequest {
    buffer: TxBufferIdx,
}

impl TxRequest {
    /// The TX buffer or FIFO element that holds the frame.
    pub const fn buffer(&self) -> TxBufferIdx {
        self.buffer
    }
}

/// The requests that were pending at one look at the registers, from [FdCan::tx_pending].
///
/// No request can be made while it is held.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxPending<'a> {
    buffers: u32,
    _can: PhantomData<&'a ()>,
}

impl TxPending<'_> {
    pub(crate) fn read(can: Fdcan, _: FdCanInstance) -> Self {
        let added = can.txbar().read().0;
        Self {
            buffers: added | can.txbrp().read().0,
            _can: PhantomData,
        }
    }

    /// The TX buffers with a request, one bit each.
    pub(crate) const fn buffers(&self) -> u32 {
        self.buffers
    }

    /// How many there were, in the FIFO and in dedicated buffers, with the one on the bus.
    pub const fn count(&self) -> u32 {
        self.buffers.count_ones()
    }
}

/// Register reads for a put index that still points at a pending element, see [free_fifo_element].
const SETTLE_READS: u32 = 256;

/// [Error::TxBufferPending] unless `buffer` can take a new frame.
pub(crate) fn check_free(can: Fdcan, buffer: TxBufferIdx) -> Result<(), Error> {
    if TxPending::read(can, buffer.instance).buffers() & (1 << buffer.idx()) == 0 {
        Ok(())
    } else {
        Err(Error::TxBufferPending)
    }
}

/// The FIFO element to write next (TXFQS.TFQPI), [Error::TxQueueFull] without a free one.
///
/// A running Tx scan can delay the put index after a request (RM0468 Rev 3 p. 2596), so an index that still points
/// at a pending element is read again. An armed frame holds the element until it started or was called off.
pub(crate) fn free_fifo_element(can: Fdcan, instance: FdCanInstance) -> Result<TxBufferIdx, Error> {
    if crate::prepared_tx::fifo_is_reserved(instance) {
        return Err(Error::TxQueueFull);
    }
    for _ in 0..SETTLE_READS {
        let status = can.txfqs().read();
        if status.tfqf() {
            break;
        }
        let buffer = TxBufferIdx {
            instance,
            idx: status.tfqpi(),
        };
        if check_free(can, buffer).is_ok() {
            return Ok(buffer);
        }
    }
    Err(Error::TxQueueFull)
}

/// Requests the transmission of `buffer`, whose element is written.
///
/// Call it only with the `FdCan` borrowed mutably: two requests of one buffer must not overlap.
pub(crate) fn request(can: Fdcan, buffer: TxBufferIdx) -> Result<TxRequest, Error> {
    before_request(can, buffer)?;
    // Zeros have no effect, a read-modify-write could request a buffer again.
    can.txbar().write_value(Txbar(1 << buffer.idx()));
    requested(buffer)
}

/// The same as [request], which waits for nothing here.
pub(crate) fn request_at_once(can: Fdcan, buffer: TxBufferIdx) -> Result<TxRequest, Error> {
    request(can, buffer)
}

/// [Error::TxBufferPending] if the last request of `buffer` has not ended.
pub(crate) fn before_request(can: Fdcan, buffer: TxBufferIdx) -> Result<(), Error> {
    check_free(can, buffer)?;
    crate::stats::before_tx_request(buffer.instance, can, 1 << buffer.idx());
    Ok(())
}

/// Names the request that was just written to TXBAR, after [before_request].
pub(crate) fn requested(buffer: TxBufferIdx) -> Result<TxRequest, Error> {
    crate::stats::after_tx_request(buffer.instance, 1 << buffer.idx());
    Ok(TxRequest { buffer })
}

/// Call it with CCCR.INIT set and CCE still clear: CCE resets TXBRP, so what is pending is dropped.
pub(crate) fn on_config_mode(_: Fdcan, instance: FdCanInstance) {
    // the put index starts over
    crate::prepared_tx::forget(instance);
}

/// There is no outcome to save.
pub(crate) fn save_outcomes(_: Fdcan, _: FdCanInstance) {}

/// The tasks waiting to put a frame into a buffer or the FIFO.
#[cfg(feature = "asynchronous")]
static SPACE: [AtomicWaker; FdCanInstance::COUNT] =
    [const { AtomicWaker::new() }; FdCanInstance::COUNT];

/// Wakes the task that waits for a place in the FIFO.
#[cfg(feature = "asynchronous")]
pub(crate) fn wake_space(instance: FdCanInstance) {
    SPACE[instance as usize].wake();
}

/// Without async waits there is nobody to wake.
#[cfg(not(feature = "asynchronous"))]
pub(crate) fn wake_space(_: FdCanInstance) {}

/// Wakes the waiting task when a transmission completed or a cancellation finished.
#[cfg(feature = "asynchronous")]
pub(crate) fn on_flags(instance: FdCanInstance, flags: Interrupts) {
    if flags.intersects(TX_ENDED) {
        wake_space(instance);
    }
}

/// Without async waits there is nobody to wake.
#[cfg(not(feature = "asynchronous"))]
pub(crate) fn on_flags(_: FdCanInstance, _: crate::Interrupts) {}

/// Every pending request ends with one of these.
#[cfg(feature = "asynchronous")]
const TX_ENDED: Interrupts = Interrupts::TX_COMPLETED.union(Interrupts::TX_CANCELLATION_FINISHED);

#[cfg(feature = "asynchronous")]
impl<M: Transmit> FdCan<M> {
    /// Waits for a free TX FIFO element and queues the frame, see [FdCan::transmit].
    ///
    /// Returns when the frame is queued. Enables the interrupts it needs, they stay enabled. Nothing is queued if the
    /// future is dropped before it returns.
    pub async fn transmit_async(
        &mut self,
        header: TxFrameHeader,
        data: &[u8],
    ) -> Result<TxRequest, Error> {
        self.enable_interrupts(TX_ENDED);
        poll_fn(|cx| {
            // First the waker, then the attempt: an end between the two wakes this task again.
            SPACE[self.instance as usize].register(cx.waker());
            match self.transmit(header, data) {
                Err(Error::TxQueueFull) => Poll::Pending,
                result => Poll::Ready(result),
            }
        })
        .await
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_lock::alone;

    /// Registers in RAM. The tests play the core's part.
    fn registers(block: &mut [u32; 0x400 / 4]) -> Fdcan {
        // SAFETY: the block covers every FDCAN register, and each test keeps it until its end.
        unsafe { Fdcan::from_ptr(block.as_mut_ptr().cast()) }
    }

    /// The core takes the request written to TXBAR.
    fn core_takes(can: Fdcan) {
        let requested = can.txbar().read().0;
        can.txbar().write_value(Txbar(0));
        can.txbrp().modify(|w| w.0 |= requested);
    }

    #[test]
    fn a_buffer_is_taken_until_its_request_ended() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan1;
        let buffer = TxBufferIdx { instance, idx: 1 };
        assert_eq!(request(can, buffer).unwrap().buffer(), buffer);
        assert_eq!(can.txbar().read().0, 1 << 1);
        assert_eq!(request(can, buffer), Err(Error::TxBufferPending), "added");
        core_takes(can);
        assert_eq!(request(can, buffer), Err(Error::TxBufferPending), "pending");
        assert_eq!(TxPending::read(can, instance).count(), 1);
        can.txbrp().modify(|w| w.set_trp(1, false));
        assert_eq!(TxPending::read(can, instance).count(), 0);
        assert!(request(can, buffer).is_ok());
    }

    #[test]
    fn the_fifo_gives_a_free_element_only() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan1;
        on_config_mode(can, instance);
        can.txfqs().modify(|w| w.set_tfqpi(2));
        let element = free_fifo_element(can, instance).unwrap();
        assert_eq!(element, TxBufferIdx { instance, idx: 2 });
        request(can, element).unwrap();
        assert_eq!(
            free_fifo_element(can, instance),
            Err(Error::TxQueueFull),
            "the put index did not move on"
        );
        can.txfqs().modify(|w| w.set_tfqpi(0));
        assert!(free_fifo_element(can, instance).is_ok());
        can.txfqs().modify(|w| w.set_tfqf(true));
        assert_eq!(free_fifo_element(can, instance), Err(Error::TxQueueFull));
    }
}
