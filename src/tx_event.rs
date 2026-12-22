//! TX events: when a marked frame went out (FEATURES.md X5, S3).
//!
//! The controller stores an event for every sent frame with a [marker](crate::TxFrameHeader::marker): the marker and
//! the timestamp of the frame's start. A frame that was repeated gives one event, of the attempt that succeeded.
//! The FIFO holds 3 events on the lite cores; on H7 the layout sets its size
//! (`MessageRamBuilder::allocate_tx_event_fifo_buffers`).

use crate::interrupt::Interrupts;
use crate::pac::FDCAN_MSGRAM_LEN_WORDS;
use crate::pac::message_ram::{FrameFormat, RxElementR0, TxEventElementE1, dlc_to_len};
use crate::{Error, FdCan, FdCanInstance, Id};

/// Words of a TX event element, on every core.
pub(crate) const TX_EVENT_WORDS: usize = 2;

/// A marked frame that was sent.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxEvent {
    /// The marker of the frame, from [TxFrameHeader::marker](crate::TxFrameHeader::marker).
    pub marker: u8,
    /// The timestamp counter at the start of the frame (TXTS), see [crate::timestamp].
    pub timestamp: u16,
    /// The identifier it was sent with.
    pub id: Id,
    /// Remote frame (classic CAN only).
    pub remote: bool,
    /// Classic CAN or CAN FD.
    pub frame_format: FrameFormat,
    /// The data phase was sent with bit rate switching.
    pub bit_rate_switching: bool,
    /// The frame was sent with a recessive ESI bit: this node was error passive, or the header asked for it.
    pub error_passive: bool,
    /// Data length from the DLC, in bytes.
    pub len: u8,
    /// The frame went out although its cancellation was requested. Always set without automatic retransmission
    /// (Bosch M_CAN user manual, "Tx Event FIFO Element", ET).
    pub despite_cancellation: bool,
}

impl TxEvent {
    fn from_element(e0: RxElementR0, e1: TxEventElementE1) -> Self {
        Self {
            marker: e1.message_marker(),
            timestamp: e1.txts(),
            id: e0.frame_id(),
            remote: e0.rtr(),
            frame_format: e1.edl(),
            bit_rate_switching: e1.brs(),
            error_passive: e0.esi(),
            len: dlc_to_len(e1.dlc(), e1.edl()),
            despite_cancellation: e1.event_type() == TxEventElementE1::DESPITE_CANCELLATION,
        }
    }
}

/// Reads the TX events of an instance from another context than the one that owns its [FdCan]: the interrupt handler,
/// for instance, before the timestamp counter wraps. Get it with [FdCan::tx_event_reader]; it stays valid in every
/// mode.
///
/// Use one reader per instance, or [FdCan::take_tx_event], never both: two that run at the same time may return an
/// event twice. The FDCAN clock must stay enabled while it is used.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxEventReader {
    instance: FdCanInstance,
}

impl TxEventReader {
    /// Takes the oldest event out of the FIFO, `None` when it is empty.
    ///
    /// Reads the element at TXEFS.EFGI and acknowledges it in TXEFA.EFAI, which frees it (RM0444 and RM0468, FDCAN
    /// "Tx event FIFO").
    pub fn take(&mut self) -> Result<Option<TxEvent>, Error> {
        let regs = self.instance.regs();
        let status = regs.txefs().read();
        if status.effl() == 0 {
            return Ok(None);
        }
        let index = status.efgi();
        let offset = self
            .element_offset(index)
            .ok_or(Error::TxEventIndexOutOfRange)?;
        // SAFETY: `element_offset` checked that both words lie in the message RAM.
        let (e0, e1) = unsafe {
            let element = crate::pac::FDCAN_MSGRAM_ADDR.add(offset);
            (element.read_volatile(), element.add(1).read_volatile())
        };
        regs.txefa().write(|w| w.set_efai(index));
        Ok(Some(TxEvent::from_element(
            RxElementR0::from_bits(e0),
            TxEventElementE1::from_bits(e1),
        )))
    }

    /// Whether an event was lost to a full FIFO since the last call (IR.TEFL); clears the flag. It doesn't say how
    /// many were lost.
    pub fn take_lost(&mut self) -> bool {
        !crate::interrupt::take_flags(self.instance, Interrupts::TX_EVENT_FIFO_ELEMENT_LOST)
            .is_empty()
    }

    /// Word offset of element `index` in the message RAM, from the layout in TXEFC.
    #[cfg(feature = "h7")]
    fn element_offset(&self, index: u8) -> Option<usize> {
        let config = self.instance.regs().txefc().read();
        event_offset(config.efsa().into(), config.efs(), index)
    }

    /// Word offset of element `index` in the message RAM, in the fixed layout.
    #[cfg(not(feature = "h7"))]
    fn element_offset(&self, index: u8) -> Option<usize> {
        use crate::message_ram_layout::{lite, lite_region};
        let start = lite_region(self.instance).start + lite::TX_EVENTS;
        event_offset(start, lite::TX_EVENT_ELEMENTS, index)
    }
}

/// Word offset of element `index` of a TX event FIFO with `len` elements at word `start`. `None` when the FIFO has no
/// such element or it lies outside the message RAM.
const fn event_offset(start: usize, len: u8, index: u8) -> Option<usize> {
    let offset = start + index as usize * TX_EVENT_WORDS;
    if index < len && offset + TX_EVENT_WORDS <= FDCAN_MSGRAM_LEN_WORDS {
        Some(offset)
    } else {
        None
    }
}

impl<M> FdCan<M> {
    /// A [TxEventReader] for this instance.
    pub fn tx_event_reader(&self) -> TxEventReader {
        TxEventReader {
            instance: self.instance,
        }
    }

    /// How many events the TX event FIFO holds: 3 on the lite cores, on H7 what the layout gave it. With 0 a frame
    /// with a marker is refused ([Error::NoTxEventFifo]).
    pub fn tx_event_capacity(&self) -> u8 {
        #[cfg(feature = "h7")]
        return self.config.layout.tx_event_fifo_len;
        #[cfg(not(feature = "h7"))]
        crate::message_ram_layout::lite::TX_EVENT_ELEMENTS
    }

    /// See [TxEventReader::take].
    pub fn take_tx_event(&mut self) -> Result<Option<TxEvent>, Error> {
        self.tx_event_reader().take()
    }

    /// See [TxEventReader::take_lost].
    pub fn take_tx_event_lost(&mut self) -> bool {
        self.tx_event_reader().take_lost()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{ExtendedId, StandardId};

    #[test]
    fn event_of_an_fd_frame() {
        let e0 = RxElementR0::from_bits(1 << 31 | 1 << 30 | 0x1234_5678);
        let e1 =
            TxEventElementE1::from_bits(0xA5 << 24 | 0b01 << 22 | 0b11 << 20 | 9 << 16 | 0xBEEF);
        let event = TxEvent::from_element(e0, e1);
        assert_eq!((event.marker, event.timestamp), (0xA5, 0xBEEF));
        assert_eq!(
            Some(event.id),
            ExtendedId::new(0x1234_5678).map(Id::Extended)
        );
        assert!(matches!(event.frame_format, FrameFormat::FD));
        assert!(event.bit_rate_switching);
        assert!(event.error_passive);
        assert!(!event.remote);
        assert!(!event.despite_cancellation);
        assert_eq!(event.len, 12);
    }

    #[test]
    fn event_of_a_cancelled_remote_frame() {
        let e0 = RxElementR0::from_bits(1 << 29 | 0x123 << 18);
        let e1 = TxEventElementE1::from_bits(0b10 << 22 | 8 << 16);
        let event = TxEvent::from_element(e0, e1);
        assert_eq!(Some(event.id), StandardId::new(0x123).map(Id::Standard));
        assert!(matches!(event.frame_format, FrameFormat::Classic));
        assert!(event.remote);
        assert!(event.despite_cancellation);
        assert_eq!(event.len, 8);
    }

    #[test]
    fn element_offsets() {
        assert_eq!(event_offset(100, 3, 0), Some(100));
        assert_eq!(event_offset(100, 3, 2), Some(104));
        assert_eq!(event_offset(100, 3, 3), None);
        assert_eq!(event_offset(100, 0, 0), None);
        let last = FDCAN_MSGRAM_LEN_WORDS - TX_EVENT_WORDS;
        assert_eq!(event_offset(last, 1, 0), Some(last));
        assert_eq!(event_offset(last, 2, 1), None);
    }
}
