//! High-priority messages (FEATURES.md F4): an urgent frame is found and read before older ones in the same RX FIFO.
//!
//! A filter element with a [FilterAction](crate::FilterAction) `SetPriority*` marks its frames. Such a frame sets
//! [Interrupts::HIGH_PRIORITY_MESSAGE], which can go to the other interrupt line, and
//! [FdCan::take_high_priority_message] says where the controller put it. [FdCan::read_high_priority_message] copies it.
//!
//! - The frame stays in the FIFO: only the oldest frame can be taken out. [FdCan::receive_fifo] returns it again when
//!   its turn comes.
//! - The controller remembers one message only. Of two in a row the first may be missed here; it is still in the FIFO.
//! - A full FIFO has no room for it either. It is then lost, but still reported, with the filter element it matched.
//!   Frames that must not be lost behind others belong in the other FIFO.

use crate::fdcan::Receive;
use crate::pac::fdcan::Fdcan;
use crate::rx_fifo_config::holds;
use crate::{Error, FdCan, Interrupts, RxFifo, RxFrameHeader};

/// Where the controller put a high-priority message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum HighPriorityStorage {
    /// Nowhere: its filter element only reports it ([FilterAction::SetPriority](crate::FilterAction::SetPriority)).
    NotStored,
    /// Nowhere: the RX FIFO was full.
    Lost,
    /// In element `index` of `fifo`.
    Fifo {
        /// The RX FIFO.
        fifo: RxFifo,
        /// The element, counted from the start of the FIFO's memory, not from its oldest frame.
        index: u8,
    },
}

/// The latest high-priority message, from the register HPMS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct HighPriorityMessage {
    /// It matched an element of the list for extended IDs, not of the one for standard IDs.
    pub extended: bool,
    /// Index of the filter element it matched.
    pub filter_index: u8,
    /// Where the frame is.
    pub storage: HighPriorityStorage,
}

impl HighPriorityMessage {
    /// Reads HPMS (RM0468 Rev 3, 61.5.23; RM0444 Rev 6, 36.4.21).
    fn latest(can: Fdcan) -> Self {
        let status = can.hpms().read();
        #[cfg(feature = "h7")]
        let storage = status.msi();
        #[cfg(not(feature = "h7"))]
        let storage = status.msi().to_bits();
        let index = status.bidx();
        Self {
            extended: status.flst(),
            filter_index: status.fidx(),
            storage: match storage {
                0b00 => HighPriorityStorage::NotStored,
                0b01 => HighPriorityStorage::Lost,
                0b10 => HighPriorityStorage::Fifo {
                    fifo: RxFifo::Fifo0,
                    index,
                },
                _ => HighPriorityStorage::Fifo {
                    fifo: RxFifo::Fifo1,
                    index,
                },
            },
        }
    }
}

impl<M: Receive> FdCan<M> {
    /// The latest high-priority message, `None` if none arrived since the last call. Clears
    /// [Interrupts::HIGH_PRIORITY_MESSAGE].
    ///
    /// One that arrives during the call may be returned by this call and by the next.
    pub fn take_high_priority_message(&mut self) -> Option<HighPriorityMessage> {
        // The flag first: a message between the two steps sets it again and is not missed.
        if self
            .take_interrupt_flags(Interrupts::HIGH_PRIORITY_MESSAGE)
            .is_empty()
        {
            return None;
        }
        Some(HighPriorityMessage::latest(self.can))
    }

    /// Copies the data of `message` into `buf` and leaves the frame in its RX FIFO.
    ///
    /// Returns the header and the number of bytes written, as [FdCan::receive_fifo] does. `Ok(None)` if the frame was
    /// not stored or is no longer in the FIFO. Call it before other frames are taken: once the frame is out, a later
    /// frame may be in its place.
    ///
    /// [Error::BufferTooSmall] if `buf` is too short.
    pub fn read_high_priority_message(
        &self,
        message: &HighPriorityMessage,
        buf: &mut [u8],
    ) -> Result<Option<(RxFrameHeader, usize)>, Error> {
        let HighPriorityStorage::Fifo { fifo, index } = message.storage else {
            return Ok(None);
        };
        let Some(before) = holds(self.can, fifo, index) else {
            return Ok(None);
        };
        let (r0, r1, copied, truncated) =
            self.message_ram().read_rx_fifo_element(fifo, index, buf)?;
        // In overwrite mode the controller moves the get index before it writes over the oldest frame.
        if holds(self.can, fifo, index) != Some(before) {
            return Ok(None);
        }
        Ok(Some((
            RxFrameHeader::from_element(r0, r1, truncated),
            copied.into(),
        )))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::FdCanConfig;
    use crate::{FdCanInstance, InternalLoopbackMode};

    /// Byte offsets of IR and HPMS.
    #[cfg(feature = "h7")]
    const IR_AND_HPMS: (usize, usize) = (0x50, 0x94);
    #[cfg(not(feature = "h7"))]
    const IR_AND_HPMS: (usize, usize) = (0x50, 0x88);

    /// What the driver reads from HPMS with `bits` in it.
    fn latest(bits: u32) -> HighPriorityMessage {
        let mut block = [0u32; 0x400 / 4];
        block[IR_AND_HPMS.1 / 4] = bits;
        // SAFETY: the block covers every FDCAN register and outlives the call.
        HighPriorityMessage::latest(unsafe { Fdcan::from_ptr(block.as_mut_ptr().cast()) })
    }

    #[test]
    fn every_storage_is_told_apart() {
        for (msi, storage) in [
            (0, HighPriorityStorage::NotStored),
            (1, HighPriorityStorage::Lost),
            (
                2,
                HighPriorityStorage::Fifo {
                    fifo: RxFifo::Fifo0,
                    index: 2,
                },
            ),
            (
                3,
                HighPriorityStorage::Fifo {
                    fifo: RxFifo::Fifo1,
                    index: 2,
                },
            ),
        ] {
            // FLST, FIDX = 5, MSI, BIDX = 2
            assert_eq!(
                latest(1 << 15 | 5 << 8 | msi << 6 | 2),
                HighPriorityMessage {
                    extended: true,
                    filter_index: 5,
                    storage,
                }
            );
        }
        assert!(!latest(0).extended);
    }

    /// Only what does not touch the message RAM: it does not exist on the host.
    #[test]
    fn nothing_to_read_without_a_stored_frame() {
        let mut block = [0u32; 0x400 / 4];
        let can = FdCan::<InternalLoopbackMode> {
            // SAFETY: the block covers every FDCAN register and outlives `can`.
            can: unsafe { Fdcan::from_ptr(block.as_mut_ptr().cast()) },
            instance: FdCanInstance::FdCan2,
            config: FdCanConfig::default(),
            _mode: core::marker::PhantomData,
        };
        // The FIFO in the last one is empty.
        for msi in 0..4 {
            let read = can.read_high_priority_message(&latest(msi << 6), &mut [0; 8]);
            assert!(matches!(read, Ok(None)));
        }
    }
}
