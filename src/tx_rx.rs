use crate::Id;
use crate::fdcan::Receive;
use crate::fdcan::Transmit;
use crate::message_ram_layout::RxFifo;
use crate::message_ram_layout::TxBufferIdx;
use crate::pac::fdcan::Fdcan;
use crate::pac::message_ram::{Esi, FrameFormat};
use crate::pac::message_ram::{RxElementR0, RxElementR1, dlc_to_len};
use crate::rx_fifo_config::{always, take_element};
use crate::tx_completion;
use crate::tx_completion::TxRequest;
use crate::{Error, FdCan, FdCanInstance};
use exact_units::codec::{CanFdDlc, CanFdLengths, Coded};
use exact_units::prefix::One;
use exact_units::units::Byte;
use exact_units::{Fixed, OneOf, Rounding};

/// A data length a DLC can say: 0..=8, 12, 16, 20, 24, 32, 48 or 64 bytes.
type FrameLen = Fixed<Byte, One, u8, OneOf<CanFdLengths>>;

/// The data length code of a TX element: 0..=8 as themselves, 9..=15 for 12..=64 bytes (ISO 11898-1; RM0468
/// §61.4.1, Table 503).
pub(crate) type Dlc = Coded<CanFdDlc>;

/// Header of a transmit request
#[derive(Debug, Copy, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxFrameHeader {
    /// Type of message - Classical or FD.
    pub frame_format: FrameFormat,
    /// Id
    pub id: Id,
    /// Should bit rate switching be used
    ///
    /// Not that this is a request, and if the global frame_transmit is set to ClassicCanOnly
    /// this is ignored.
    pub bit_rate_switching: bool,
    /// Whether this node is error passive or not
    pub error_state: Esi,
    /// Remote frame (RTR): no data is sent, the data length passed to the transmit call becomes the DLC (0..=8).
    /// The M_CAN sends a classic remote frame even if `frame_format` is FD (Bosch M_CAN user manual, "Tx Buffer
    /// Element", RTR).
    pub remote: bool,
    /// Store a [TxEvent](crate::TxEvent) with this marker when the frame went out. The transmit call fails with
    /// [Error::NoTxEventFifo] when the layout has no TX event FIFO.
    pub marker: Option<u8>,
}

impl TxFrameHeader {
    /// Classic CAN data frame.
    pub fn classic(id: Id) -> Self {
        Self {
            frame_format: FrameFormat::Classic,
            id,
            bit_rate_switching: false,
            error_state: Esi::EsiDependsOnErrorPassive,
            remote: false,
            marker: None,
        }
    }

    /// CAN FD data frame with bit rate switching.
    pub fn fd_brs(id: Id) -> Self {
        Self {
            frame_format: FrameFormat::FD,
            id,
            bit_rate_switching: true,
            error_state: Esi::EsiDependsOnErrorPassive,
            remote: false,
            marker: None,
        }
    }

    /// Classic remote frame (RTR); pass the requested data length to the transmit call.
    pub fn remote(id: Id) -> Self {
        Self {
            remote: true,
            ..Self::classic(id)
        }
    }

    /// DLC for `len` data bytes, checked against the frame kind and the TX element's data size.
    pub(crate) fn dlc(&self, len: usize, element_data_size: u8) -> Result<Dlc, Error> {
        let len = u8::try_from(len)
            .ok()
            .and_then(|len| FrameLen::try_new(len).ok())
            .ok_or(Error::WrongDataSize)?;
        // Remote frames carry no data, so the element size doesn't matter, but their DLC is a classic one.
        let max = if self.remote { 8 } else { element_data_size };
        if len.get() > max {
            return Err(Error::WrongDataSize);
        }
        // every length of the set has its own code: the rounding never applies
        Dlc::try_new(len, Rounding::Ceil).map_err(|_| Error::WrongDataSize)
    }
}

/// Copies `data` into the data words of a TX element; the last word is padded with zeros. Remote frames send no
/// data, nothing is copied.
pub(crate) fn fill_data(words: &mut [u32], header: &TxFrameHeader, data: &[u8]) {
    if header.remote {
        return;
    }
    #[cfg(feature = "g0")]
    if let Some((whole, rest)) = aligned(data) {
        for (from, word) in whole.iter().zip(words.iter_mut()) {
            write_word(word, from.to_ne_bytes());
        }
        return fill_rest(words.get_mut(whole.len()), rest);
    }
    // Whole words first: a copy of a length that is known only at run time is a call for each word.
    let (whole, rest) = data.as_chunks::<4>();
    let mut words = words.iter_mut();
    // In this order: the end of `whole` must not take a word.
    for (bytes, word) in whole.iter().zip(words.by_ref()) {
        write_word(word, *bytes);
    }
    fill_rest(words.next(), rest);
}

/// `data` as whole words and up to 3 bytes behind them, `None` when it doesn't start at a word. A Cortex-M0+ can't load a
/// word from another address, and puts each one together from 4 loads.
#[cfg(feature = "g0")]
fn aligned(data: &[u8]) -> Option<(&[u32], &[u8])> {
    // SAFETY: every pattern of bits is a `u32`
    let (before, whole, rest) = unsafe { data.align_to::<u32>() };
    (before.is_empty() && rest.len() < 4).then_some((whole, rest))
}

/// The last word of a frame whose length is no multiple of 4.
fn fill_rest(word: Option<&mut u32>, rest: &[u8]) {
    if let (false, Some(word)) = (rest.is_empty(), word) {
        let mut bytes = [0; 4];
        bytes[..rest.len()].copy_from_slice(rest);
        write_word(word, bytes);
    }
}

/// Writes a word of the message RAM. Volatile, so that the compiler makes no `memcpy` of a loop: that one writes single
/// bytes when the source isn't aligned, and the message RAM takes whole words only.
fn write_word(word: &mut u32, bytes: [u8; 4]) {
    // SAFETY: a reference, so it is valid and aligned.
    unsafe { core::ptr::from_mut(word).write_volatile(u32::from_le_bytes(bytes)) }
}

/// Copies the data words of an element into `data`, the last one in part. `word` reads the word of an index.
pub(crate) fn read_data(data: &mut [u8], word: impl Fn(usize) -> u32) {
    #[cfg(feature = "g0")]
    if aligned(data).is_some() {
        // SAFETY: every pattern of bits is a `u32`, and every `u32` is 4 bytes
        let (_, whole, rest) = unsafe { data.align_to_mut::<u32>() };
        for (i, to) in whole.iter_mut().enumerate() {
            *to = word(i).to_le();
        }
        return read_rest(rest, || word(whole.len()));
    }
    let (whole, rest) = data.as_chunks_mut::<4>();
    let len = whole.len();
    for (i, bytes) in whole.iter_mut().enumerate() {
        *bytes = word(i).to_le_bytes();
    }
    read_rest(rest, || word(len));
}

/// The bytes behind the last whole word of a frame.
fn read_rest(rest: &mut [u8], word: impl FnOnce() -> u32) {
    if !rest.is_empty() {
        let last = word().to_le_bytes();
        rest.copy_from_slice(&last[..rest.len()]);
    }
}

impl<M: Transmit> FdCan<M> {
    /// Whether [FdCan::transmit] would fail with [Error::TxQueueFull].
    #[inline]
    pub fn tx_queue_is_full(&self) -> bool {
        self.can.txfqs().read().tfqf()
            || self.mixed_fifo_is_pending()
            || crate::prepared_tx::fifo_is_reserved(self.instance)
    }

    /// Whether a frame is pending in the FIFO of a layout that has dedicated buffers too.
    ///
    /// ES0491 Rev 9 section 2.22.2 (STM32H72x/73x) and ES0548 Rev 4 section 2.15.2 (STM32G0B1), "Tx FIFO messages
    /// inverted under specific buffer usage and priority setting", all revisions: with a dedicated buffer of higher
    /// priority in use, two consecutive FIFO frames may be sent in the wrong order. The workaround used here is to
    /// have only one FIFO element pending at any time.
    #[cfg(feature = "h7")]
    pub(crate) fn mixed_fifo_is_pending(&self) -> bool {
        if self.config.layout.tx_buffers_len == 0 {
            return false;
        }
        self.tx_pending().buffers() & self.tx_fifo_elements() != 0
    }

    /// The elements of the TX FIFO, one bit each.
    #[cfg(feature = "h7")]
    fn tx_fifo_elements(&self) -> u32 {
        let layout = &self.config.layout;
        // bits 0 to `n` - 1, of at most 32
        let below = |n: u8| 1u32.checked_shl(n.into()).unwrap_or(0).wrapping_sub(1);
        let first = layout.tx_buffers_len;
        below(first + layout.tx_fifo_or_queue_len) & !below(first)
    }

    /// The elements of the TX FIFO, one bit each.
    #[cfg(not(feature = "h7"))]
    fn tx_fifo_elements(&self) -> u32 {
        crate::pac::variant::TX_BUFFERS_ALL
    }

    /// The lite cores have no dedicated buffers in FIFO mode.
    #[cfg(not(feature = "h7"))]
    pub(crate) fn mixed_fifo_is_pending(&self) -> bool {
        false
    }

    /// Writes a frame into a dedicated TX buffer and requests its transmission.
    ///
    /// Fails with [Error::TxBufferPending] while the buffer's last frame is pending, and leaves that frame alone. The
    /// returned [TxRequest] tells what became of the frame.
    #[cfg(feature = "h7")]
    pub fn write_tx_buffer_pend(
        &mut self,
        idx: TxBufferIdx,
        tx_header: TxFrameHeader,
        data: &[u8],
    ) -> Result<TxRequest, Error> {
        if idx.instance != self.instance {
            return Err(Error::WrongInstance);
        }
        let mut tx_buffer = self.message_ram().tx_buffer(idx)?;
        let dlc = tx_header.dlc(
            data.len(),
            self.config.layout.tx_buffers_data_size.max_len(),
        )?;
        self.check_marker(&tx_header)?;
        // The core may be reading the element of a pending frame.
        tx_completion::check_free(self.can, idx)?;
        tx_buffer.fill(&tx_header, dlc);
        fill_data(tx_buffer.data, &tx_header, data);
        self.mark_tx_buffer_written(idx);
        tx_completion::request(self.can, idx)
    }

    /// A frame with a marker needs a TX event FIFO.
    #[cfg(feature = "h7")]
    pub(crate) fn check_marker(&self, tx_header: &TxFrameHeader) -> Result<(), Error> {
        if tx_header.marker.is_some() && self.config.layout.tx_event_fifo_len == 0 {
            return Err(Error::NoTxEventFifo);
        }
        Ok(())
    }

    /// Requests the transmission of a dedicated TX buffer again, with the frame it holds.
    ///
    /// Fails with [Error::TxBufferPending] while the buffer's last request is pending, and with
    /// [Error::TxBufferNotWritten] if [FdCan::write_tx_buffer_pend] wrote no frame to it since the layout changed or
    /// `rewrite_message_ram` was called.
    #[cfg(feature = "h7")]
    #[inline]
    pub fn tx_buffer_pend(&mut self, idx: TxBufferIdx) -> Result<TxRequest, Error> {
        if idx.instance != self.instance {
            return Err(Error::WrongInstance);
        }
        // A FIFO element is requested only by `transmit`, in the order of the put index.
        self.config
            .layout
            .tx_buffer_addr(idx.idx)
            .ok_or(Error::TxBufferIndexOutOfRange)?;
        tx_completion::check_free(self.can, idx)?;
        self.check_tx_buffer_written(idx)?;
        tx_completion::request(self.can, idx)
    }

    /// Returns `true` if no frame is pending for transmission.
    #[inline]
    pub fn is_idle(&self) -> bool {
        self.can.txbrp().read().0 == 0x0
    }
}

impl<M: Transmit> FdCan<M> {
    /// Queues a frame in the TX FIFO (elements are sent in the order they were put) and requests transmission.
    ///
    /// The returned [TxRequest] tells what became of the frame and can cancel it. [Error::TxQueueFull] if every FIFO
    /// element is pending (lite cores: 3 elements; H7: the FIFO size of the layout, [Error::NoTxFifo] without one).
    /// On an H7 layout with dedicated buffers too, the FIFO takes one frame at a time: the errata ES0491 2.22.2 can
    /// swap two pending ones.
    /// `data.len()` must be a valid CAN FD length (0..=8, 12, 16, 20, 24, 32, 48, 64) that fits the TX element.
    ///
    /// TXFQS.TFQPI is the index of the element to write next, counted from the start of the TX buffer section, so
    /// on H7 it lies behind the dedicated buffers (Bosch M_CAN user manual, "Tx FIFO"). The FIFO is used in FIFO
    /// mode (TXBC.TFQM = 0, the reset value); the queue mode isn't supported.
    pub fn transmit(&mut self, tx_header: TxFrameHeader, data: &[u8]) -> Result<TxRequest, Error> {
        let prepared = self.prepare_transmit(tx_header, data)?;
        self.start_transmit(prepared)
    }

    /// Frames the TX FIFO takes now: its free elements (TXFQS.TFFL), at most 1 on an H7 layout with dedicated
    /// buffers too, see [FdCan::transmit], and 0 while a frame is [armed](FdCan::arm_transmit).
    #[inline]
    pub fn tx_fifo_free_level(&self) -> u8 {
        if crate::prepared_tx::fifo_is_reserved(self.instance) {
            return 0;
        }
        let free = self.can.txfqs().read().tffl();
        #[cfg(feature = "h7")]
        if self.config.layout.tx_buffers_len != 0 {
            return if self.mixed_fifo_is_pending() {
                0
            } else {
                free.min(1)
            };
        }
        free
    }

    /// The longest data, in bytes, that a TX element of the message RAM holds: dedicated buffers and the FIFO have the
    /// same size. A longer frame fails with [Error::WrongDataSize]. 0 on a layout without TX elements.
    pub fn tx_data_len_max(&self) -> usize {
        #[cfg(feature = "h7")]
        {
            let layout = &self.config.layout;
            if layout.tx_buffers_len == 0 && layout.tx_fifo_or_queue_len == 0 {
                return 0;
            }
            layout.tx_buffers_data_size.max_len().into()
        }
        // fixed on the lite cores (RM0444, "Message RAM")
        #[cfg(not(feature = "h7"))]
        64
    }

    /// Whether every element of the TX FIFO is free, also on a layout with dedicated buffers, where
    /// [FdCan::tx_fifo_free_level] is at most 1. `true` without a FIFO.
    ///
    /// A cancelled element stays taken until those before it have left the FIFO (RM0444, "Tx FIFO"), so this can be
    /// `false` with nothing pending. A frame requested a moment ago counts, though the free level doesn't show it yet.
    pub fn tx_fifo_is_empty(&self) -> bool {
        let elements = self.tx_fifo_elements();
        // The requests first: one that ends in between has left the free level too.
        self.tx_pending().buffers() & elements == 0
            && u32::from(self.can.txfqs().read().tffl()) == elements.count_ones()
    }

    /// The element of the TX FIFO that the next frame is written to (TXFQS.TFQPI): [FdCan::transmit] and
    /// [FdCan::prepare_transmit] take this one. `None` when they would fail with [Error::TxQueueFull], as the index
    /// means nothing in a full FIFO (RM0444 Rev 6, "Tx queue").
    ///
    /// For a driver that [reads cancelled frames back](FdCan::read_tx_frame): only the frame in this element has to be
    /// read before the next one is written. Compare it with [TxRequest::buffer].
    ///
    /// It holds until the next request, also one of an [armed](FdCan::arm_transmit) frame: "an add request increments the
    /// put index to the next free Tx FIFO element" (RM0444 Rev 6, "Tx FIFO"). A cancellation moves the get index, and the
    /// manual names no effect on this one. Its effect on TXFQS can be delayed, so ask after the cancellations ended and
    /// [FdCan::tx_fifo_is_empty]. In the queue mode the index would move in the same way, but this driver doesn't use that
    /// mode.
    pub fn tx_fifo_put_index(&self) -> Option<TxBufferIdx> {
        if self.tx_queue_is_full() {
            return None;
        }
        tx_completion::free_fifo_element(self.can, self.instance).ok()
    }

    /// Frames requested and not finished yet, in the FIFO and in dedicated buffers, with the one on the bus.
    ///
    /// [FdCan::tx_fifo_free_level] can't tell it after a cancellation: cancelling an element that is not the next one
    /// to send leaves the free level unchanged (RM0444, "Tx FIFO").
    pub fn tx_pending_count(&self) -> u32 {
        self.tx_pending().count()
    }

    /// Which requests have not ended, by one look at the registers.
    pub fn tx_pending(&self) -> crate::TxPending<'_> {
        crate::TxPending::read(self.can, self.instance)
    }

    /// Requests cancellation of every pending transmission without waiting, and returns how many were pending, those
    /// requested a moment ago too. A frame already on the bus still completes (TXBTO) or fails (TXBCF). Each
    /// [TxRequest] tells its outcome; see `FdCan::abort_blocking` to cancel one frame and wait. Both need the feature
    /// `tx-outcomes`.
    pub fn cancel_pending(&mut self) -> u32 {
        let requested = self.tx_pending().buffers();
        if requested != 0 {
            self.can
                .txbcr()
                .write_value(crate::pac::fdcan::regs::Txbcr(requested));
        }
        requested.count_ones()
    }
}

/// Header of a received frame.
#[derive(Debug, Copy, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RxFrameHeader {
    pub id: Id,
    /// Remote frame (classic CAN only).
    pub rtr: bool,
    pub frame_format: FrameFormat,
    /// Data phase was sent with bit rate switching.
    pub bit_rate_switching: bool,
    /// The transmitter was error passive (ESI bit).
    pub error_passive: bool,
    /// Data length from the DLC, in bytes.
    pub len: u8,
    /// The RX element was smaller than `len`; only the configured data size was stored and copied.
    pub truncated: bool,
    /// The timestamp counter at the start of the frame (RXTS), see [crate::timestamp].
    pub timestamp: u16,
    /// Index of the matching filter element, `None` for accepted non-matching frames.
    pub filter_index: Option<u8>,
}

impl RxFrameHeader {
    pub(crate) fn from_element(r0: RxElementR0, r1: RxElementR1, truncated: bool) -> Self {
        Self {
            id: r0.frame_id(),
            rtr: r0.rtr(),
            frame_format: r1.fdf(),
            bit_rate_switching: r1.brs(),
            error_passive: r0.esi(),
            len: dlc_to_len(r1.dlc(), r1.fdf()),
            truncated,
            timestamp: r1.rxts(),
            filter_index: if r1.anmf() { None } else { Some(r1.fidx()) },
        }
    }
}

/// Takes one frame out of `fifo`, reading the element at an index with `read`. `None` when the FIFO is empty. If `read`
/// fails, the frame stays in the FIFO. See [take_element] for which frame it is, repeated reads and `finish`.
pub(crate) fn take_fifo_frame(
    instance: FdCanInstance,
    can: Fdcan,
    fifo: RxFifo,
    read: impl FnMut(u8) -> Result<(RxElementR0, RxElementR1, u8, bool), Error>,
    finish: impl FnMut(&dyn Fn()) -> bool,
) -> Result<Option<(RxFrameHeader, usize)>, Error> {
    let Some((r0, r1, copied, truncated)) = take_element(can, fifo, read, finish)? else {
        return Ok(None);
    };
    crate::stats::frame_received(instance);
    Ok(Some((
        RxFrameHeader::from_element(r0, r1, truncated),
        copied.into(),
    )))
}

impl<M: Receive> FdCan<M> {
    /// Takes the oldest frame out of an RX FIFO and copies its data into `buf`.
    ///
    /// Returns `Ok(None)` if the FIFO is empty, and the header plus the number of bytes written to `buf`
    /// otherwise (`min(len, element data size)`). If `buf` is too short, returns [Error::BufferTooSmall] and
    /// leaves the frame in the FIFO.
    ///
    /// Reads the element at RXFxS.FxGI and acknowledges it via RXFxA.FxAI, which frees it and advances the
    /// get index (RM0468 FDCAN "Rx FIFOs", Bosch M_CAN user manual "Rx FIFOs").
    ///
    /// In overwrite mode, a full FIFO gives its second-oldest frame and drops the oldest one, see
    /// [the module](crate::rx_fifo_config). If frames arrive faster than one can be read, returns
    /// [Error::RxFifoOverwritten]; the next call may succeed.
    pub fn receive_fifo(
        &mut self,
        fifo: RxFifo,
        buf: &mut [u8],
    ) -> Result<Option<(RxFrameHeader, usize)>, Error> {
        let (instance, can) = (self.instance, self.can);
        let ram = self.message_ram();
        let read = |idx| ram.read_rx_fifo_element(fifo, idx, buf);
        take_fifo_frame(instance, can, fifo, read, always)
    }

    /// Number of frames waiting in an RX FIFO.
    #[inline]
    pub fn rx_fifo_fill_level(&self, fifo: RxFifo) -> u8 {
        self.can.rxfs(fifo.nr()).read().ffl()
    }

    /// Returns whether a frame was lost because the RX FIFO was full (IR.RFxL) and clears the flag. Same as
    /// [FdCan::take_interrupt_flags] with [Interrupts::rx_fifo_message_lost](crate::Interrupts::rx_fifo_message_lost).
    #[inline]
    pub fn take_rx_fifo_message_lost(&mut self, fifo: RxFifo) -> bool {
        // Also sees the flag if the interrupt handler cleared it (RFxL enabled as an interrupt).
        !self
            .take_interrupt_flags(crate::Interrupts::rx_fifo_message_lost(fifo))
            .is_empty()
    }
}

#[cfg(all(test, feature = "h7"))]
mod tests {
    use super::*;
    use crate::config::FdCanConfig;
    use crate::pac::fdcan::regs::{Txbar, Txbrp};
    use crate::{ExtendedId, InternalLoopbackMode, StandardId};

    /// Only what is refused before the message RAM is touched: it does not exist on the host.
    #[test]
    fn pending_frames_are_not_overwritten() {
        let mut block = [0u32; 0x400 / 4];
        // SAFETY: the block covers every FDCAN register and outlives `can`.
        let registers = unsafe { Fdcan::from_ptr(block.as_mut_ptr().cast()) };
        let instance = FdCanInstance::FdCan1;
        let mut can = FdCan::<InternalLoopbackMode> {
            can: registers,
            instance,
            config: FdCanConfig::default(),
            _mode: core::marker::PhantomData,
        };
        can.config.layout.tx_fifo_or_queue_len = 3;
        let header = TxFrameHeader::classic(Id::Standard(StandardId::MAX));
        let buffer = |idx| TxBufferIdx { instance, idx };
        registers.txfqs().modify(|w| {
            w.set_tffl(2);
            w.set_tfqpi(6);
        });

        // Elements 0..3 are a FIFO alone: one pending frame leaves two places.
        registers.txbrp().write_value(Txbrp(1));
        assert!(!can.tx_queue_is_full());
        assert_eq!(can.tx_fifo_free_level(), 2);

        // Buffers 0..5 and the FIFO 5..8: one FIFO frame at a time (ES0491 2.22.2).
        can.config.layout.tx_buffers_len = 5;
        assert!(!can.tx_queue_is_full(), "buffer 0 is no FIFO element");
        assert_eq!(can.tx_fifo_free_level(), 1);
        registers.txbrp().write_value(Txbrp(1 << 4 | 1 << 5));
        assert!(can.tx_queue_is_full());
        assert_eq!(can.tx_fifo_free_level(), 0);
        assert_eq!(can.transmit(header, &[]), Err(Error::TxQueueFull));

        assert_eq!(
            can.write_tx_buffer_pend(buffer(4), header, &[]),
            Err(Error::TxBufferPending)
        );
        assert_eq!(can.tx_buffer_pend(buffer(4)), Err(Error::TxBufferPending));
        assert_eq!(
            can.tx_buffer_pend(buffer(5)),
            Err(Error::TxBufferIndexOutOfRange)
        );
        assert_eq!(registers.txbar().read().0, 0);
    }

    #[test]
    fn a_request_not_scanned_yet_is_pending_and_cancelled() {
        let mut block = [0u32; 0x400 / 4];
        // SAFETY: the block covers every FDCAN register and outlives `can`.
        let registers = unsafe { Fdcan::from_ptr(block.as_mut_ptr().cast()) };
        let mut can = FdCan::<InternalLoopbackMode> {
            can: registers,
            instance: FdCanInstance::FdCan1,
            config: FdCanConfig::default(),
            _mode: core::marker::PhantomData,
        };
        assert_eq!(can.tx_pending_count(), 0);
        assert_eq!(can.cancel_pending(), 0);
        assert_eq!(registers.txbcr().read().0, 0);

        registers.txbrp().write_value(Txbrp(0b001));
        registers.txbar().write_value(Txbar(0b110));
        assert_eq!(can.tx_pending_count(), 3);
        assert_eq!(can.cancel_pending(), 3);
        assert_eq!(registers.txbcr().read().0, 0b111);
    }

    #[test]
    fn rx_header_standard_id() {
        let r0 = RxElementR0::from_bits(0x125 << 18);
        let r1 = RxElementR1::from_bits(3 << 24 | 8 << 16 | 0x1234);
        let h = RxFrameHeader::from_element(r0, r1, false);
        assert_eq!(h.id, Id::Standard(StandardId::new(0x125).unwrap()));
        assert!(!h.rtr && !h.error_passive && !h.bit_rate_switching && !h.truncated);
        assert!(matches!(h.frame_format, FrameFormat::Classic));
        assert_eq!(h.len, 8);
        assert_eq!(h.timestamp, 0x1234);
        assert_eq!(h.filter_index, Some(3));
    }

    #[test]
    fn tx_dlc_checks() {
        let id = Id::Standard(StandardId::new(0x123).unwrap());
        let data = TxFrameHeader::classic(id);
        assert_eq!(data.dlc(8, 8).map(|d| d.raw()), Ok(8));
        assert_eq!(data.dlc(12, 8).map(|d| d.raw()), Err(Error::WrongDataSize));
        assert_eq!(data.dlc(9, 64).map(|d| d.raw()), Err(Error::WrongDataSize));
        assert_eq!(
            TxFrameHeader::fd_brs(id).dlc(64, 64).map(|d| d.raw()),
            Ok(15)
        );
        // remote frames: classic DLC 0..=8 whatever the element size
        let remote = TxFrameHeader::remote(id);
        assert!(remote.remote);
        assert_eq!(remote.dlc(8, 8).map(|d| d.raw()), Ok(8));
        assert_eq!(
            remote.dlc(12, 64).map(|d| d.raw()),
            Err(Error::WrongDataSize)
        );
    }

    /// The DLC of `len` data bytes, written out from ISO 11898-1's table (RM0468 §61.4.1, Table 503).
    fn dlc_code(len: usize) -> Option<u8> {
        Some(match len {
            0..=8 => len as u8,
            12 => 9,
            16 => 10,
            20 => 11,
            24 => 12,
            32 => 13,
            48 => 14,
            64 => 15,
            _ => return None,
        })
    }

    /// Every length 0..=300 (and `usize::MAX`) against every TX element size: data frames take a length the
    /// table has and the element holds, remote frames one of 0..=8 whatever the element.
    #[test]
    fn tx_dlc_every_length() {
        let id = Id::Standard(StandardId::new(0x123).unwrap());
        for max in [8u8, 12, 16, 20, 24, 32, 48, 64] {
            for len in (0..=300).chain([usize::MAX]) {
                let data = dlc_code(len)
                    .filter(|_| len <= max as usize)
                    .ok_or(Error::WrongDataSize);
                let remote = dlc_code(len)
                    .filter(|_| len <= 8)
                    .ok_or(Error::WrongDataSize);
                let code = |h: TxFrameHeader| h.dlc(len, max).map(|d| d.raw());
                assert_eq!(code(TxFrameHeader::fd_brs(id)), data, "fd {len} in {max}");
                assert_eq!(
                    code(TxFrameHeader::classic(id)),
                    data,
                    "classic {len} in {max}"
                );
                assert_eq!(
                    code(TxFrameHeader::remote(id)),
                    remote,
                    "remote {len} in {max}"
                );
            }
        }
    }

    #[test]
    fn remote_frames_send_no_data() {
        let id = Id::Standard(StandardId::new(0x123).unwrap());
        let mut words = [0xAAAA_AAAAu32; 2];
        fill_data(&mut words, &TxFrameHeader::remote(id), &[1, 2, 3, 4, 5]);
        assert_eq!(words, [0xAAAA_AAAA; 2]);
        fill_data(&mut words, &TxFrameHeader::classic(id), &[1, 2, 3, 4, 5]);
        assert_eq!(words, [0x0403_0201, 0x0000_0005]);
    }

    #[test]
    fn rx_header_extended_fd() {
        let r0 = RxElementR0::from_bits(1 << 31 | 1 << 30 | 0x1FFF_FFFF);
        let r1 = RxElementR1::from_bits(1 << 31 | 1 << 21 | 1 << 20 | 15 << 16);
        let h = RxFrameHeader::from_element(r0, r1, true);
        assert_eq!(h.id, Id::Extended(ExtendedId::MAX));
        assert!(h.error_passive && h.bit_rate_switching && h.truncated);
        assert!(matches!(h.frame_format, FrameFormat::FD));
        assert_eq!(h.len, 64);
        assert_eq!(h.filter_index, None);
    }

    #[test]
    fn every_length_copies_there_and_back() {
        let header = TxFrameHeader::fd_brs(crate::Id::Standard(StandardId::ZERO));
        /// Starts at a word, so that each address in a word is tried.
        #[repr(align(4))]
        struct Aligned([u8; 68]);

        let mut bytes = Aligned([0; 68]);
        let mut read_into = Aligned([0; 68]);
        for (len, offset) in (0..=64usize).flat_map(|len| (0..4).map(move |offset| (len, offset))) {
            let sent = &mut bytes.0[offset..][..64];
            for (i, byte) in sent.iter_mut().enumerate() {
                *byte = i as u8 ^ 0xA5;
            }
            let mut words = [u32::MAX; 16];
            fill_data(&mut words, &header, &sent[..len]);
            assert!(
                words[len.div_ceil(4)..]
                    .iter()
                    .all(|word| *word == u32::MAX)
            );
            if let (Some(last), 1..) = (len.checked_sub(1), len % 4) {
                assert_eq!(words[last / 4] >> (8 * (len % 4)), 0, "padded with zeros");
            }
            let read = &mut read_into.0[offset..][..64];
            read.fill(0xEE);
            read_data(&mut read[..len], |i| words[i]);
            assert_eq!(read[..len], sent[..len]);
            assert!(read[len..].iter().all(|byte| *byte == 0xEE));
        }
    }

    #[test]
    fn the_fifo_has_the_elements_behind_the_buffers() {
        let mut block = [0u32; 0x400 / 4];
        // SAFETY: the block covers every FDCAN register and outlives `can`.
        let registers = unsafe { Fdcan::from_ptr(block.as_mut_ptr().cast()) };
        let mut can: FdCan<InternalLoopbackMode> = FdCan {
            can: registers,
            instance: crate::FdCanInstance::FdCan1,
            config: FdCanConfig::default(),
            _mode: core::marker::PhantomData,
        };
        for (buffers, fifo, elements) in [
            (0, 0, 0),
            (32, 0, 0),
            (0, 3, 0b111),
            (2, 3, 0b11100),
            (0, 32, u32::MAX),
            (31, 1, 1 << 31),
        ] {
            can.config.layout.tx_buffers_len = buffers;
            can.config.layout.tx_fifo_or_queue_len = fifo;
            assert_eq!(can.tx_fifo_elements(), elements, "{buffers} and {fifo}");
        }
    }
}
