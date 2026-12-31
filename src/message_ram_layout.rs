#[cfg(feature = "h7")]
use crate::atomic::{AtomicU32, Ordering};
use crate::pac::common::{RW, Reg};
use crate::pac::message_ram::{
    BitRateSwitch, EventFIFOControl, Rtr, TimeStampCaptureEnable, TxBufferElementT0,
    TxBufferElementT1,
};
use crate::pac::message_ram::{RxElementR0, RxElementR1, dlc_to_len};
use crate::tx_rx::{Dlc, TxFrameHeader};
use crate::{Error, FdCan, FdCanInstance};
use core::ops::Range;

/// Message RAM layout containing location and sizes of various buffers.
///
/// Note: only if core supports it, for example, G0 and G4 have fixed layout.
#[cfg(feature = "h7")]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MessageRamLayout {
    /// Instance this layout was built for, `None` for the empty default layout.
    pub(crate) instance: Option<FdCanInstance>,
    /// Region of the message RAM owned by this layout, in words: `start_addr..end_addr`.
    pub(crate) start_addr: u16,
    pub(crate) end_addr: u16,

    pub(crate) eleven_bit_filters_addr: u16,
    pub(crate) eleven_bit_filters_len: u8,

    pub(crate) twenty_nine_bit_filters_addr: u16,
    pub(crate) twenty_nine_bit_filters_len: u8,

    pub(crate) rx_fifo0_addr: u16,
    pub(crate) rx_fifo0_len: u8,
    pub(crate) rx_fifo0_data_size: DataFieldSize,

    pub(crate) rx_fifo1_addr: u16,
    pub(crate) rx_fifo1_len: u8,
    pub(crate) rx_fifo1_data_size: DataFieldSize,

    pub(crate) rx_buffers_addr: u16,
    /// Only start address is used by the core, but len is used for bounds checks
    pub(crate) rx_buffers_len: u8,
    pub(crate) rx_buffers_data_size: DataFieldSize,

    pub(crate) tx_event_fifo_addr: u16,
    pub(crate) tx_event_fifo_len: u8,

    pub(crate) tx_buffers_addr: u16,
    /// Number of dedicated transmit buffers
    pub(crate) tx_buffers_len: u8,
    /// Transmit FIFO/Queue size
    pub(crate) tx_fifo_or_queue_len: u8,
    pub(crate) tx_buffers_data_size: DataFieldSize,

    pub(crate) trigger_memory_addr: u16,
    pub(crate) trigger_memory_len: u8,
}

#[cfg(feature = "h7")]
impl MessageRamLayout {
    pub(crate) const fn default() -> Self {
        Self {
            instance: None,
            start_addr: 0,
            end_addr: 0,
            eleven_bit_filters_addr: 0,
            eleven_bit_filters_len: 0,
            twenty_nine_bit_filters_addr: 0,
            twenty_nine_bit_filters_len: 0,
            rx_fifo0_addr: 0,
            rx_fifo0_len: 0,
            rx_fifo0_data_size: DataFieldSize::_8Bytes,
            rx_fifo1_addr: 0,
            rx_fifo1_len: 0,
            rx_fifo1_data_size: DataFieldSize::_8Bytes,

            rx_buffers_addr: 0,
            rx_buffers_len: 0,
            rx_buffers_data_size: DataFieldSize::_8Bytes,

            tx_event_fifo_addr: 0,
            tx_event_fifo_len: 0,
            tx_buffers_addr: 0,
            tx_buffers_len: 0,
            tx_fifo_or_queue_len: 0,
            tx_buffers_data_size: DataFieldSize::_8Bytes,

            trigger_memory_addr: 0,
            trigger_memory_len: 0,
        }
    }
}

#[cfg(feature = "h7")]
impl MessageRamLayout {
    /// Message RAM words owned by this layout, clamped to the message RAM.
    pub(crate) fn region(&self) -> Range<usize> {
        let end = (self.end_addr as usize).min(crate::pac::FDCAN_MSGRAM_LEN_WORDS);
        (self.start_addr as usize).min(end)..end
    }

    /// Word offset of element `idx` of an RX FIFO and its data size, `None` if it doesn't exist in this layout.
    pub(crate) const fn rx_fifo_element_addr(
        &self,
        fifo: RxFifo,
        idx: u8,
    ) -> Option<(u16, DataFieldSize)> {
        let (addr, len, size) = match fifo {
            RxFifo::Fifo0 => (
                self.rx_fifo0_addr,
                self.rx_fifo0_len,
                self.rx_fifo0_data_size,
            ),
            RxFifo::Fifo1 => (
                self.rx_fifo1_addr,
                self.rx_fifo1_len,
                self.rx_fifo1_data_size,
            ),
        };
        if idx >= len {
            return None;
        }
        // At most 64 elements of 18 words, no overflow.
        Some((addr + idx as u16 * size.element_words(), size))
    }

    /// Word offset of the dedicated RX buffer `idx` and its data size, `None` if it doesn't exist in this layout.
    pub(crate) const fn rx_buffer_addr(&self, idx: u8) -> Option<(u16, DataFieldSize)> {
        if idx >= self.rx_buffers_len {
            return None;
        }
        let size = self.rx_buffers_data_size;
        // At most 64 elements of 18 words, no overflow.
        Some((
            self.rx_buffers_addr + idx as u16 * size.element_words(),
            size,
        ))
    }

    /// The RX FIFOs and RX buffers of the layout set in the registers, the other sections empty. The core doesn't
    /// know the number of RX buffers: `rx_buffers_len` comes from the caller.
    #[cfg(feature = "asynchronous")]
    pub(crate) fn rx_from_registers(can: crate::pac::fdcan::Fdcan, rx_buffers_len: u8) -> Self {
        let (fifo0, fifo1) = (can.rxfc(0).read(), can.rxfc(1).read());
        let sizes = can.rxesc().read();
        Self {
            rx_fifo0_addr: fifo0.fsa(),
            rx_fifo0_len: fifo0.fs(),
            rx_fifo0_data_size: DataFieldSize::from_config_register(sizes.fds(0)),
            rx_fifo1_addr: fifo1.fsa(),
            rx_fifo1_len: fifo1.fs(),
            rx_fifo1_data_size: DataFieldSize::from_config_register(sizes.fds(1)),
            rx_buffers_addr: can.rxbc().read().rbsa(),
            rx_buffers_len,
            rx_buffers_data_size: DataFieldSize::from_config_register(sizes.rbds()),
            ..Self::default()
        }
    }

    /// Word offset of the dedicated TX buffer `idx`, `None` if it doesn't exist in this layout.
    pub(crate) const fn tx_buffer_addr(&self, idx: u8) -> Option<u16> {
        if idx >= self.tx_buffers_len {
            return None;
        }
        // At most 32 elements of 18 words, no overflow.
        Some(self.tx_buffers_addr + idx as u16 * self.tx_buffers_data_size.element_words())
    }

    /// Word offset of TX element `idx` of the TX FIFO, counted like TXFQS.TFQPI from the start of the TX buffer
    /// section (behind the dedicated buffers). `None` if it isn't a FIFO element of this layout.
    pub(crate) const fn tx_fifo_element_addr(&self, idx: u8) -> Option<u16> {
        // At most 32 elements in total.
        let first = self.tx_buffers_len as u16;
        let end = first + self.tx_fifo_or_queue_len as u16;
        if (idx as u16) < first || idx as u16 >= end {
            return None;
        }
        Some(self.tx_buffers_addr + idx as u16 * self.tx_buffers_data_size.element_words())
    }
}

/// The message RAM words each instance has set a layout for (FEATURES.md R3). Every layout passes [Self::claim] before
/// its words or its registers are written, so no two instances ever use the same word.
#[cfg(feature = "h7")]
pub(crate) struct Claims([AtomicU32; FdCanInstance::COUNT]);

/// A claim outlives its [FdCan], as the controller does: it may go on using its words after the driver is dropped.
#[cfg(feature = "h7")]
pub(crate) static CLAIMS: Claims = Claims::new();

#[cfg(feature = "h7")]
impl Claims {
    /// Every instance, in the order of `FdCanInstance as usize`.
    const INSTANCES: [FdCanInstance; FdCanInstance::COUNT] = [
        FdCanInstance::FdCan1,
        FdCanInstance::FdCan2,
        FdCanInstance::FdCan3,
    ];

    pub(crate) const fn new() -> Self {
        Self([const { AtomicU32::new(0) }; FdCanInstance::COUNT])
    }

    /// The words of `instance`, empty if it has none.
    fn get(&self, instance: FdCanInstance) -> Range<usize> {
        // Start in the high half, end in the low one: both at most 2560.
        let claim = self.0[instance as usize].load(Ordering::Relaxed) as usize;
        (claim >> 16)..(claim & 0xFFFF)
    }

    /// The words of the instances other than `instance` that have any.
    fn others(&self, instance: FdCanInstance) -> impl Iterator<Item = Range<usize>> + '_ {
        Self::INSTANCES
            .into_iter()
            .filter(move |other| *other != instance)
            .map(move |other| self.get(other))
            .filter(|held| !held.is_empty())
    }

    /// The instance that has `word`.
    pub(crate) fn owner(&self, word: usize) -> Option<FdCanInstance> {
        Self::INSTANCES
            .into_iter()
            .find(|instance| self.get(*instance).contains(&word))
    }

    /// Replaces the words of `instance` with `region`, a range inside the message RAM. If another instance has one of
    /// them, `instance` keeps what it had.
    pub(crate) fn claim(&self, instance: FdCanInstance, region: Range<usize>) -> Result<(), Error> {
        // An interrupt handler may set the layout of another instance: no claim between the check and the store.
        critical_section::with(|_| {
            let overlaps = |held: Range<usize>| held.start < region.end && region.start < held.end;
            if !region.is_empty() && self.others(instance).any(overlaps) {
                return Err(Error::LayoutOverlaps);
            }
            let claim = ((region.start << 16) | region.end) as u32;
            self.0[instance as usize].store(claim, Ordering::Relaxed);
            Ok(())
        })
    }

    /// The largest run of words that no instance other than `instance` has, the first one of equally long runs. Empty
    /// if the others have the whole RAM.
    pub(crate) fn largest_free(&self, instance: FdCanInstance) -> Range<usize> {
        critical_section::with(|_| {
            // A free run starts with the RAM or where a claim ends, and goes on to the next claim.
            let starts = core::iter::once(0).chain(self.others(instance).map(|held| held.end));
            let mut largest: Range<usize> = 0..0;
            for start in starts {
                if self.others(instance).any(|held| held.contains(&start)) {
                    continue;
                }
                let end = self
                    .others(instance)
                    .map(|held| held.start)
                    .filter(|claimed| *claimed >= start)
                    .min()
                    .unwrap_or(crate::pac::FDCAN_MSGRAM_LEN_WORDS);
                let run = start..end;
                if run.len() > largest.len()
                    || (run.len() == largest.len() && run.start < largest.start)
                {
                    largest = run;
                }
            }
            largest
        })
    }
}

/// The dedicated TX buffers of each instance that hold a frame, bit n for buffer n (FEATURES.md X1). The others are
/// zero, which the controller would send as a frame with the ID 0.
#[cfg(feature = "h7")]
static WRITTEN_TX_BUFFERS: [AtomicU32; FdCanInstance::COUNT] =
    [const { AtomicU32::new(0) }; FdCanInstance::COUNT];

#[cfg(feature = "h7")]
impl<M> FdCan<M> {
    /// Call it once a frame is in `buffer`, a buffer of this instance's layout.
    pub(crate) fn mark_tx_buffer_written(&mut self, buffer: TxBufferIdx) {
        // A layout has at most 32 TX buffers.
        WRITTEN_TX_BUFFERS[self.instance as usize].fetch_or(1 << buffer.idx, Ordering::Relaxed);
    }

    /// [Error::TxBufferNotWritten] unless `buffer`, a buffer of this instance's layout, holds a frame.
    pub(crate) fn check_tx_buffer_written(&self, buffer: TxBufferIdx) -> Result<(), Error> {
        let written = WRITTEN_TX_BUFFERS[self.instance as usize].load(Ordering::Relaxed);
        if written & 1 << buffer.idx == 0 {
            return Err(Error::TxBufferNotWritten);
        }
        Ok(())
    }
}

#[cfg(feature = "h7")]
impl FdCan<crate::ConfigMode> {
    /// Gives this instance's message RAM back, for the layouts of other instances (FEATURES.md R3).
    ///
    /// The instance then has no filters, FIFOs or buffers until its next [FdCan::set_layout], and frames still in its
    /// message RAM are lost. Free words next to each other join: [FdCan::layout_builder] offers them as one run.
    ///
    /// Fails like `set_layout` if an RX FIFO has a watermark, which needs elements ([FdCan::set_rx_fifo_config]). The
    /// layout stays in place then.
    pub fn release_layout(&mut self) -> Result<(), Error> {
        self.set_layout(MessageRamLayout::default())
    }

    /// Zeroes `words` of this instance and forgets the frames in them.
    pub(crate) fn clear_elements(&mut self, words: Range<usize>) {
        // Before the elements change: a receiver that interrupts this finds no frame, one that was interrupted looks
        // again.
        crate::rx_buffer::discard_all(self.can);
        #[cfg(feature = "asynchronous")]
        crate::asynchronous::on_reset(self.instance);
        WRITTEN_TX_BUFFERS[self.instance as usize].store(0, Ordering::Relaxed);
        self.zero_msg_ram(words);
    }
}

/// Words of the fixed per-instance message RAM block on FDCAN lite cores: 28 standard filters (1 word),
/// 8 extended filters (2), 2 RX FIFOs of 3 elements (18 each), 3 TX event elements (2) and 3 TX buffers (18).
/// Instance n starts at n * 212 words (RM0444 and RM0440, FDCAN message RAM; stm32-data: FDCAN2 RAM at +0x350).
#[cfg(not(feature = "h7"))]
pub(crate) const LITE_INSTANCE_WORDS: usize = 28 + 8 * 2 + 2 * 3 * 18 + 3 * 2 + 3 * 18;

/// Word offsets inside an instance's lite block, and the element size shared by RX FIFO and TX buffer elements
/// (2 header words + 16 data words, always 64 bytes of data).
#[cfg(not(feature = "h7"))]
pub(crate) mod lite {
    pub(crate) const ELEMENT_WORDS: usize = 18;
    pub(crate) const RX_FIFO_ELEMENTS: u8 = 3;
    pub(crate) const RX_FIFO0: usize = 28 + 8 * 2;
    pub(crate) const RX_FIFO1: usize = RX_FIFO0 + 3 * ELEMENT_WORDS;
    pub(crate) const TX_EVENTS: usize = RX_FIFO1 + 3 * ELEMENT_WORDS;
    pub(crate) const TX_EVENT_ELEMENTS: u8 = 3;
    pub(crate) const TX_BUFFERS: usize = TX_EVENTS + 3 * crate::tx_event::TX_EVENT_WORDS;
    pub(crate) const TX_BUFFER_ELEMENTS: u8 = 3;
}

/// Message RAM words owned by `instance` on FDCAN lite cores.
#[cfg(not(feature = "h7"))]
pub(crate) const fn lite_region(instance: FdCanInstance) -> Range<usize> {
    let start = instance as usize * LITE_INSTANCE_WORDS;
    start..start + LITE_INSTANCE_WORDS
}

/// Data size of RX FIFO0/1, RX buffer and TX buffer element, total element size is 8 bytes longer (2 words header).
/// Should probably be all the same, and either 8 bytes or 64 bytes, unless some very specific configuration is desired.
#[cfg(feature = "h7")]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum DataFieldSize {
    _8Bytes = 8,
    _12Bytes = 12,
    _16Bytes = 16,
    _20Bytes = 20,
    _24Bytes = 24,
    _32Bytes = 32,
    _48Bytes = 48,
    _64Bytes = 64,
}

#[cfg(feature = "h7")]
impl DataFieldSize {
    pub(crate) fn max_len(&self) -> u8 {
        *self as u8
    }
}

#[cfg(feature = "h7")]
impl DataFieldSize {
    pub(crate) const fn words(&self) -> u16 {
        match self {
            DataFieldSize::_8Bytes => 2,
            DataFieldSize::_12Bytes => 3,
            DataFieldSize::_16Bytes => 4,
            DataFieldSize::_20Bytes => 5,
            DataFieldSize::_24Bytes => 6,
            DataFieldSize::_32Bytes => 8,
            DataFieldSize::_48Bytes => 12,
            DataFieldSize::_64Bytes => 16,
        }
    }

    /// Size of a whole RX buffer / RX FIFO / TX buffer element: 2 header words plus data.
    pub(crate) const fn element_words(&self) -> u16 {
        2 + self.words()
    }

    pub(crate) const fn config_register(&self) -> u8 {
        match self {
            DataFieldSize::_8Bytes => 0b000,
            DataFieldSize::_12Bytes => 0b001,
            DataFieldSize::_16Bytes => 0b010,
            DataFieldSize::_20Bytes => 0b011,
            DataFieldSize::_24Bytes => 0b100,
            DataFieldSize::_32Bytes => 0b101,
            DataFieldSize::_48Bytes => 0b110,
            DataFieldSize::_64Bytes => 0b111,
        }
    }

    /// The size with the given [config_register](Self::config_register) value, of which only the 3 field bits count.
    #[cfg(feature = "asynchronous")]
    pub(crate) const fn from_config_register(bits: u8) -> Self {
        match bits & 0b111 {
            0b000 => DataFieldSize::_8Bytes,
            0b001 => DataFieldSize::_12Bytes,
            0b010 => DataFieldSize::_16Bytes,
            0b011 => DataFieldSize::_20Bytes,
            0b100 => DataFieldSize::_24Bytes,
            0b101 => DataFieldSize::_32Bytes,
            0b110 => DataFieldSize::_48Bytes,
            _ => DataFieldSize::_64Bytes,
        }
    }
}

#[cfg(feature = "h7")]
pub struct MessageRam<'a> {
    layout: &'a MessageRamLayout,
    instance: FdCanInstance,
}

#[cfg(not(feature = "h7"))]
pub struct MessageRam {
    instance: FdCanInstance,
}

/// Dedicated TX buffer index that can be obtained during RAM layout by calling allocate_dedicated_tx_buffer().
/// Not available on G0, G4 and L5, as there is no support for dedicated TX buffers on these MCUs.
///
/// Up to 32 buffers (dedicated or part of FIFO/Queue) could exist, but it depends on the particular peripheral
/// instance and RAM layout configuration. Contains an instance it belongs to as well, so trying to use an index from one CAN instance
/// with another will result in an Error::WrongInstance.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxBufferIdx {
    pub(crate) instance: FdCanInstance,
    pub(crate) idx: u8,
}

impl TxBufferIdx {
    pub(crate) fn idx(&self) -> usize {
        self.idx as usize
    }
}

/// One of the two RX FIFOs.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RxFifo {
    Fifo0,
    Fifo1,
}

impl RxFifo {
    /// Index into the RXFxS / RXFxA register arrays.
    pub(crate) const fn nr(&self) -> usize {
        match self {
            RxFifo::Fifo0 => 0,
            RxFifo::Fifo1 => 1,
        }
    }
}

pub(crate) struct TxBufferElement {
    pub(crate) t0: Reg<TxBufferElementT0, RW>,
    pub(crate) t1: Reg<TxBufferElementT1, RW>,
    pub(crate) data: &'static mut [u32],
}

impl TxBufferElement {
    /// The element at word `offset` of the message RAM with `data_words` data words.
    ///
    /// # Safety
    /// `offset .. offset + 2 + data_words` must lie inside the message RAM and belong to the caller's instance.
    unsafe fn at(offset: usize, data_words: usize) -> Self {
        unsafe {
            let t0 = crate::pac::FDCAN_MSGRAM_ADDR.add(offset);
            TxBufferElement {
                t0: Reg::from_ptr(t0 as *mut _),
                t1: Reg::from_ptr(t0.add(1) as *mut _),
                data: core::slice::from_raw_parts_mut(t0.add(2), data_words),
            }
        }
    }

    pub(crate) fn fill(&mut self, tx_header: &TxFrameHeader, dlc: Dlc) {
        self.t0.write(|w| {
            w.set_esi(tx_header.error_state);
            w.set_xtd(tx_header.id.into());
            w.set_rtr(if tx_header.remote {
                Rtr::TransmitRemoteFrame
            } else {
                Rtr::TransmitDataFrame
            });
            w.set_id(tx_header.id.reg_value());
        });
        self.t1.write(|w| {
            match tx_header.marker {
                Some(marker) => {
                    w.set_message_marker_low(marker);
                    w.set_efc(EventFIFOControl::StoreTxEvents);
                }
                None => w.set_efc(EventFIFOControl::DontStoreTxEvents),
            }
            // Only for the M_CAN's external timestamp unit; the event has a timestamp without it.
            w.set_tsce(TimeStampCaptureEnable::Disabled);
            w.set_fdf(tx_header.frame_format);
            w.set_brs(tx_header.bit_rate_switching.into());
            w.set_dlc(dlc.raw());
            w.set_message_marker_high(0);
        });
    }

    /// The frame that [Self::fill] and the data words hold: the header, and the data length that a transmit call takes.
    /// A remote frame leaves `data` alone.
    #[cfg_attr(
        not(any(feature = "tx-outcomes", test)),
        expect(dead_code, reason = "reads back a frame whose request ended")
    )]
    pub(crate) fn read(&self, data: &mut [u8]) -> Result<(TxFrameHeader, usize), Error> {
        let t0 = self.t0.read();
        let t1 = self.t1.read();
        let remote = matches!(t0.rtr(), Rtr::TransmitRemoteFrame);
        let len = usize::from(dlc_to_len(t1.dlc(), t1.fdf()));
        if !remote {
            let data = data.get_mut(..len).ok_or(Error::BufferTooSmall)?;
            // The frame was written into this element, so it has a word for all of them.
            let words = &self.data[..len.div_ceil(4)];
            crate::tx_rx::read_data(data, |i| {
                // SAFETY: a reference, so it is valid and aligned.
                unsafe { core::ptr::from_ref(&words[i]).read_volatile() }
            });
        }
        let stores_event = matches!(t1.efc(), EventFIFOControl::StoreTxEvents);
        let header = TxFrameHeader {
            frame_format: t1.fdf(),
            id: t0.frame_id(),
            bit_rate_switching: matches!(t1.brs(), BitRateSwitch::Switch),
            error_state: t0.esi(),
            remote,
            marker: stores_event.then(|| t1.message_marker_low()),
        };
        Ok((header, len))
    }
}

#[cfg(feature = "h7")]
impl<'a> MessageRam<'a> {
    pub(crate) fn tx_buffer(&self, idx: TxBufferIdx) -> Result<TxBufferElement, Error> {
        if idx.instance != self.instance {
            return Err(Error::WrongInstance);
        }
        let Some(offset) = self.layout.tx_buffer_addr(idx.idx) else {
            return Err(Error::TxBufferIndexOutOfRange);
        };
        // SAFETY: the buffer lies inside this instance's layout, which lies inside the message RAM.
        unsafe {
            Ok(TxBufferElement::at(
                offset as usize,
                self.layout.tx_buffers_data_size.words() as usize,
            ))
        }
    }

    /// TX FIFO element `idx` (TXFQS.TFQPI).
    pub(crate) fn tx_fifo_element(&self, idx: u8) -> Result<TxBufferElement, Error> {
        let Some(offset) = self.layout.tx_fifo_element_addr(idx) else {
            return Err(Error::TxBufferIndexOutOfRange);
        };
        // SAFETY: the element lies inside this instance's layout, which lies inside the message RAM.
        unsafe {
            Ok(TxBufferElement::at(
                offset as usize,
                self.layout.tx_buffers_data_size.words() as usize,
            ))
        }
    }

    /// Reads RX FIFO element `idx`: header words and up to `buf.len()` data bytes.
    /// Returns the two header words, the number of bytes copied and whether the element was too small for
    /// the frame (data truncated by the M_CAN).
    pub(crate) fn read_rx_fifo_element(
        &self,
        fifo: RxFifo,
        idx: u8,
        buf: &mut [u8],
    ) -> Result<(RxElementR0, RxElementR1, u8, bool), Error> {
        let Some((offset, data_size)) = self.layout.rx_fifo_element_addr(fifo, idx) else {
            return Err(Error::RxFifoIndexOutOfRange);
        };
        // SAFETY: the offset lies inside this instance's layout, which lies inside the message RAM.
        let element = unsafe { crate::pac::FDCAN_MSGRAM_ADDR.add(offset as usize) };
        unsafe { read_rx_element(element, data_size.max_len(), buf) }
    }

    /// Reads dedicated RX buffer `idx`, returns the same as [Self::read_rx_fifo_element].
    pub(crate) fn read_rx_buffer_element(
        &self,
        idx: u8,
        buf: &mut [u8],
    ) -> Result<(RxElementR0, RxElementR1, u8, bool), Error> {
        let Some((offset, data_size)) = self.layout.rx_buffer_addr(idx) else {
            return Err(Error::RxBufferIndexOutOfRange);
        };
        // SAFETY: the offset lies inside this instance's layout, which lies inside the message RAM.
        let element = unsafe { crate::pac::FDCAN_MSGRAM_ADDR.add(offset as usize) };
        // SAFETY: `element` points to a whole element with `data_size` of data.
        unsafe { read_rx_element(element, data_size.max_len(), buf) }
    }

    // pub(crate) tx_fifo_put()
    // pub(crate) tx_queue_put()
}

/// Reads element `idx` of an RX FIFO of `instance` like [MessageRam::read_rx_fifo_element], without its [FdCan]: the
/// layout comes from the registers.
#[cfg(feature = "asynchronous")]
pub(crate) fn read_rx_fifo_element(
    instance: FdCanInstance,
    fifo: RxFifo,
    idx: u8,
    buf: &mut [u8],
) -> Result<(RxElementR0, RxElementR1, u8, bool), Error> {
    #[cfg(feature = "h7")]
    let layout = MessageRamLayout::rx_from_registers(instance.regs(), 0);
    let ram = MessageRam {
        #[cfg(feature = "h7")]
        layout: &layout,
        instance,
    };
    ram.read_rx_fifo_element(fifo, idx, buf)
}

/// Reads dedicated RX buffer `idx` of the `count` of `instance`, see [read_rx_fifo_element].
#[cfg(all(feature = "asynchronous", feature = "h7"))]
pub(crate) fn read_rx_buffer_element(
    instance: FdCanInstance,
    count: u8,
    idx: u8,
    buf: &mut [u8],
) -> Result<(RxElementR0, RxElementR1, u8, bool), Error> {
    let layout = MessageRamLayout::rx_from_registers(instance.regs(), count);
    let ram = MessageRam {
        layout: &layout,
        instance,
    };
    ram.read_rx_buffer_element(idx, buf)
}

/// Reads an RX FIFO / buffer element: header words and the data bytes that fit in `buf`. Returns the two header
/// words, the number of bytes copied and whether the element was too small for the frame (data truncated by
/// the M_CAN).
///
/// # Safety
/// `element` must point to an RX element inside the message RAM, with at least `2 + max_data.div_ceil(4)` words.
unsafe fn read_rx_element(
    element: *const u32,
    max_data: u8,
    buf: &mut [u8],
) -> Result<(RxElementR0, RxElementR1, u8, bool), Error> {
    let r0 = RxElementR0::from_bits(unsafe { element.read_volatile() });
    let r1 = RxElementR1::from_bits(unsafe { element.add(1).read_volatile() });
    let len = dlc_to_len(r1.dlc(), r1.fdf());
    // If the element is smaller than the frame, the M_CAN stores only what fits.
    let stored = len.min(max_data);
    if buf.len() < stored as usize {
        return Err(Error::BufferTooSmall);
    }
    crate::tx_rx::read_data(&mut buf[..stored as usize], |i| {
        // SAFETY: `i` is below `stored.div_ceil(4)`, and `stored` is at most `max_data`.
        unsafe { element.add(2 + i).read_volatile() }
    });
    Ok((r0, r1, stored, stored < len))
}

#[cfg(not(feature = "h7"))]
impl MessageRam {
    /// Base of this instance's block in the message RAM.
    fn base(&self) -> *mut u32 {
        // SAFETY: lite_region lies inside the message RAM (host test `lite_regions_are_disjoint_and_fit`).
        unsafe { crate::pac::FDCAN_MSGRAM_ADDR.add(lite_region(self.instance).start) }
    }

    /// TX FIFO element `idx` (the 3 elements of the TX FIFO / queue).
    pub(crate) fn tx_fifo_element(&self, idx: u8) -> Result<TxBufferElement, Error> {
        if idx >= lite::TX_BUFFER_ELEMENTS {
            return Err(Error::TxBufferIndexOutOfRange);
        }
        let offset = lite_region(self.instance).start
            + lite::TX_BUFFERS
            + idx as usize * lite::ELEMENT_WORDS;
        // SAFETY: inside this instance's block.
        unsafe { Ok(TxBufferElement::at(offset, lite::ELEMENT_WORDS - 2)) }
    }

    /// Reads RX FIFO element `idx`, see the H7 variant.
    pub(crate) fn read_rx_fifo_element(
        &self,
        fifo: RxFifo,
        idx: u8,
        buf: &mut [u8],
    ) -> Result<(RxElementR0, RxElementR1, u8, bool), Error> {
        if idx >= lite::RX_FIFO_ELEMENTS {
            return Err(Error::RxFifoIndexOutOfRange);
        }
        let start = match fifo {
            RxFifo::Fifo0 => lite::RX_FIFO0,
            RxFifo::Fifo1 => lite::RX_FIFO1,
        };
        // SAFETY: inside this instance's block.
        unsafe {
            let element = self.base().add(start + idx as usize * lite::ELEMENT_WORDS);
            read_rx_element(element, 64, buf)
        }
    }
}

impl<M> FdCan<M> {
    #[cfg(feature = "h7")]
    pub(crate) fn message_ram(&self) -> MessageRam<'_> {
        MessageRam {
            layout: &self.config.layout,
            instance: self.instance,
        }
    }

    #[cfg(not(feature = "h7"))]
    pub(crate) fn message_ram(&self) -> MessageRam {
        MessageRam {
            instance: self.instance,
        }
    }
}

#[cfg(all(test, not(feature = "h7")))]
mod tests {
    use super::*;

    #[test]
    fn lite_regions_are_disjoint_and_fit() {
        assert_eq!(LITE_INSTANCE_WORDS, 212);
        // RM0444, FDCAN message RAM: TX event FIFO at 0x260, TX buffers at 0x278.
        assert_eq!(lite::TX_EVENTS, 0x260 / 4);
        assert_eq!(lite::TX_BUFFERS, 0x278 / 4);
        assert_eq!(lite_region(FdCanInstance::FdCan1), 0..212);
        // stm32-data: FDCAN2 message RAM at 0x4000_B750 = 0x4000_B400 + 0x350 bytes.
        assert_eq!(lite_region(FdCanInstance::FdCan2), 0x350 / 4..2 * 212);
        assert!(lite_region(FdCanInstance::FdCan2).end <= crate::pac::FDCAN_MSGRAM_LEN_WORDS);
    }

    /// RM0440 Rev 9 p. 1967: each block starts 0x350 bytes after the one before.
    #[cfg(feature = "g4")]
    #[test]
    fn g4_third_region_ends_the_message_ram() {
        assert_eq!(lite_region(FdCanInstance::FdCan3), 0x6A0 / 4..3 * 212);
        assert_eq!(
            lite_region(FdCanInstance::FdCan3).end,
            crate::pac::FDCAN_MSGRAM_LEN_WORDS
        );
    }
}

#[cfg(test)]
mod element_tests {
    use super::*;
    use crate::pac::message_ram::Esi;
    use crate::{Id, StandardId};

    /// T1 of an element filled for a frame with `marker` (EFC bit 23, marker bits 31:24).
    fn t1(marker: Option<u8>) -> u32 {
        let mut words = [0u32; 2];
        let t0 = words.as_mut_ptr();
        // SAFETY: both header words lie in `words`.
        let mut element = unsafe {
            TxBufferElement {
                t0: Reg::from_ptr(t0.cast()),
                t1: Reg::from_ptr(t0.add(1).cast()),
                data: &mut [],
            }
        };
        let mut header = TxFrameHeader::classic(Id::Standard(StandardId::MAX));
        header.marker = marker;
        element.fill(&header, header.dlc(8, 8).unwrap());
        element.t1.read().into_bits()
    }

    /// A frame written into an element comes back the same, whatever its kind and length.
    #[test]
    fn a_written_frame_reads_back() {
        let extended = Id::Extended(crate::ExtendedId::new(0x1ABC_DEF5).unwrap());
        let standard = Id::Standard(StandardId::new(0x5A5).unwrap());
        let mut marked = TxFrameHeader::fd_brs(extended);
        marked.marker = Some(0xA7);
        let mut passive = TxFrameHeader::fd_brs(standard);
        passive.bit_rate_switching = false;
        passive.error_state = Esi::EsiTransmittedRecessive;
        let cases = [
            (TxFrameHeader::classic(standard), 0),
            (TxFrameHeader::classic(extended), 7),
            (TxFrameHeader::remote(standard), 5),
            (marked, 64),
            (passive, 12),
        ];
        for (header, len) in cases {
            let sent: [u8; 64] = core::array::from_fn(|i| i as u8 ^ 0x5A);
            let mut words = [0u32; 18];
            let (head, body) = words.split_at_mut(2);
            crate::tx_rx::fill_data(body, &header, &sent[..len]);
            // SAFETY: the element is used in this block only, and `words` outlives it.
            let body = unsafe { core::slice::from_raw_parts_mut(body.as_mut_ptr(), body.len()) };
            let t0 = head.as_mut_ptr();
            // SAFETY: both header words lie in `words`.
            let mut element = unsafe {
                TxBufferElement {
                    t0: Reg::from_ptr(t0.cast()),
                    t1: Reg::from_ptr(t0.add(1).cast()),
                    data: body,
                }
            };
            element.fill(&header, header.dlc(len, 64).unwrap());

            let mut data = [0xEE; 64];
            let (read, read_len) = element.read(&mut data).expect("`data` is long enough");
            assert_eq!(read_len, len);
            assert_eq!(read.id, header.id);
            assert_eq!(read.frame_format, header.frame_format);
            assert_eq!(read.bit_rate_switching, header.bit_rate_switching);
            assert_eq!(read.error_state, header.error_state);
            assert_eq!(read.remote, header.remote);
            assert_eq!(read.marker, header.marker);
            let copied = if header.remote { 0 } else { len };
            if let Some(short) = copied.checked_sub(1) {
                let refused = element.read(&mut data[..short]);
                assert_eq!(refused.err(), Some(Error::BufferTooSmall));
            }
            assert_eq!(data[..copied], sent[..copied]);
            assert!(data[copied..].iter().all(|byte| *byte == 0xEE));
        }
    }

    #[test]
    fn a_marker_asks_for_a_tx_event() {
        assert_eq!(t1(None), 8 << 16);
        assert_eq!(t1(Some(0)), 1 << 23 | 8 << 16);
        assert_eq!(t1(Some(0xA5)), 0xA5 << 24 | 1 << 23 | 8 << 16);
    }
}

#[cfg(all(test, feature = "h7"))]
mod claim_tests {
    use super::*;
    use crate::FdCanInstance::{FdCan1, FdCan2, FdCan3};

    const RAM: usize = crate::pac::FDCAN_MSGRAM_LEN_WORDS;

    #[test]
    fn instances_are_in_index_order() {
        for (index, instance) in Claims::INSTANCES.into_iter().enumerate() {
            assert_eq!(instance as usize, index);
        }
    }

    /// Every way two regions can lie to each other, for every pair of instances.
    #[test]
    fn overlaps_are_refused() {
        let held = 100..200;
        let cases = [
            ("the same", 100..200, false),
            ("inside", 120..180, false),
            ("inside, same start", 100..101, false),
            ("inside, same end", 199..200, false),
            ("around", 50..250, false),
            ("around, same start", 100..250, false),
            ("around, same end", 50..200, false),
            ("over the start", 50..101, false),
            ("over the end", 199..250, false),
            ("whole RAM", 0..RAM, false),
            ("up to the start", 50..100, true),
            ("from the end", 200..250, true),
            ("before", 0..50, true),
            ("after", 300..RAM, true),
            ("empty, at 0", 0..0, true),
            ("empty, inside", 150..150, true),
        ];
        for holder in Claims::INSTANCES {
            for instance in Claims::INSTANCES.into_iter().filter(|i| *i != holder) {
                for (name, region, free) in cases.clone() {
                    let claims = Claims::new();
                    assert_eq!(claims.claim(holder, held.clone()), Ok(()));
                    let expected = if free {
                        Ok(())
                    } else {
                        Err(Error::LayoutOverlaps)
                    };
                    assert_eq!(claims.claim(instance, region.clone()), expected, "{name}");
                    assert_eq!(claims.get(holder), held, "{name}");
                    let own = if free { region } else { 0..0 };
                    assert_eq!(claims.get(instance), own, "{name}");
                }
            }
        }
    }

    #[test]
    fn both_other_instances_count() {
        let claims = Claims::new();
        assert_eq!(claims.claim(FdCan1, 0..100), Ok(()));
        assert_eq!(claims.claim(FdCan3, 200..300), Ok(()));
        for region in [99..150, 150..201, 0..RAM] {
            assert_eq!(claims.claim(FdCan2, region), Err(Error::LayoutOverlaps));
        }
        assert_eq!(claims.claim(FdCan2, 100..200), Ok(()));
    }

    /// The own old words are free for the new layout, and a refused one changes nothing.
    #[test]
    fn a_new_claim_replaces_the_old_one() {
        let claims = Claims::new();
        assert_eq!(claims.claim(FdCan1, 100..200), Ok(()));
        assert_eq!(claims.claim(FdCan2, 200..300), Ok(()));
        for region in [100..200, 150..200, 50..200, 0..120] {
            assert_eq!(claims.claim(FdCan1, region.clone()), Ok(()));
            assert_eq!(claims.get(FdCan1), region);
        }
        assert_eq!(claims.claim(FdCan1, 0..201), Err(Error::LayoutOverlaps));
        assert_eq!(claims.get(FdCan1), 0..120);
        // what the smaller layout gave up
        assert_eq!(claims.claim(FdCan3, 120..200), Ok(()));
        // FDCAN1 cannot take its old words back
        assert_eq!(claims.claim(FdCan1, 100..200), Err(Error::LayoutOverlaps));
    }

    #[test]
    fn every_word_has_one_owner() {
        let claims = Claims::new();
        assert_eq!(claims.owner(0), None);
        assert_eq!(claims.claim(FdCan1, 100..200), Ok(()));
        assert_eq!(claims.claim(FdCan3, 200..300), Ok(()));
        for (word, owner) in [
            (99, None),
            (100, Some(FdCan1)),
            (199, Some(FdCan1)),
            (200, Some(FdCan3)),
            (299, Some(FdCan3)),
            (300, None),
        ] {
            assert_eq!(claims.owner(word), owner, "{word}");
        }
    }

    #[test]
    fn an_empty_ram_is_one_run() {
        let claims = Claims::new();
        assert_eq!(claims.largest_free(FdCan1), 0..RAM);
        // the own words count as free
        assert_eq!(claims.claim(FdCan1, 1000..1500), Ok(()));
        assert_eq!(claims.largest_free(FdCan1), 0..RAM);
        assert_eq!(claims.largest_free(FdCan2), 1500..RAM);
    }

    #[test]
    fn the_largest_run_wins() {
        for (one, three, expected) in [
            // start, middle and end of the RAM
            (1000..1500, 2000..RAM, 0..1000),
            (0..100, 2000..RAM, 100..2000),
            (0..100, 200..300, 300..RAM),
            // in the other order
            (2000..RAM, 0..100, 100..2000),
            // claims without a gap
            (0..100, 100..200, 200..RAM),
            (100..RAM, 0..100, 0..0),
            // equally long: the first one
            (0..560, 1060..RAM - 500, 560..1060),
            (RAM - 500..RAM, 500..RAM - 1000, 0..500),
            // a full RAM
            (0..RAM, 0..0, 0..0),
        ] {
            let claims = Claims::new();
            assert_eq!(claims.claim(FdCan1, one.clone()), Ok(()));
            assert_eq!(claims.claim(FdCan3, three.clone()), Ok(()));
            let free = claims.largest_free(FdCan2);
            assert_eq!(free, expected, "{one:?} {three:?}");
            assert_eq!(claims.claim(FdCan2, free), Ok(()));
        }
    }

    /// Words given back by neighbours are one run, in whatever order they come back.
    #[test]
    fn freed_regions_join() {
        for [first, second] in [[FdCan1, FdCan2], [FdCan2, FdCan1]] {
            let claims = Claims::new();
            assert_eq!(claims.claim(FdCan1, 0..800), Ok(()));
            assert_eq!(claims.claim(FdCan2, 800..1600), Ok(()));
            assert_eq!(claims.claim(FdCan3, 1600..RAM), Ok(()));
            assert_eq!(claims.claim(first, 0..0), Ok(()));
            assert_eq!(claims.claim(second, 0..0), Ok(()));
            assert_eq!(claims.largest_free(first), 0..1600);
            assert_eq!(claims.claim(first, 0..1600), Ok(()));
            assert_eq!(claims.largest_free(second), 0..0);
            // FDCAN3's own words join the ones before them
            assert_eq!(claims.claim(first, 0..0), Ok(()));
            assert_eq!(claims.largest_free(FdCan3), 0..RAM);
        }
    }

    /// Uses the claims of the driver, for FDCAN1 and FDCAN3: other tests set layouts only on FDCAN2.
    #[test]
    fn a_refused_layout_changes_nothing() {
        let mut regs = [0u32; 0x400 / 4];
        let block = regs.as_mut_ptr();
        // SAFETY: the block covers every FDCAN register and outlives `can`.
        let registers = unsafe { crate::pac::fdcan::Fdcan::from_ptr(block.cast()) };
        // SAFETY: every index is inside the block, which outlives the closure.
        let written = || (0..0x400 / 4).any(|i| unsafe { block.add(i).read_volatile() } != 0);
        let mut can = FdCan::<crate::ConfigMode> {
            can: registers,
            instance: FdCan3,
            config: crate::config::FdCanConfig::default(),
            _mode: core::marker::PhantomData,
        };
        let layout = MessageRamLayout {
            instance: Some(FdCan3),
            start_addr: 2499,
            end_addr: 2520,
            rx_fifo0_addr: 2499,
            rx_fifo0_len: 1,
            rx_fifo0_data_size: DataFieldSize::_64Bytes,
            ..MessageRamLayout::default()
        };
        assert_eq!(CLAIMS.claim(FdCan1, 2400..2500), Ok(()));
        assert_eq!(can.set_layout(layout), Err(Error::LayoutOverlaps));
        assert_eq!(can.config.layout, MessageRamLayout::default());
        assert_eq!(CLAIMS.get(FdCan3), 0..0);

        // A whole configuration with this layout is refused before its other settings are written or stored.
        let mut config = crate::config::FdCanConfig::default()
            .set_timestamp_source(crate::config::TimestampSource::FromTIM3);
        config.layout = layout;
        config.rx_fifo0.watermark = core::num::NonZeroU8::new(1);
        assert_eq!(can.apply_config(config), Err(Error::LayoutOverlaps));
        config.rx_fifo0.watermark = core::num::NonZeroU8::new(2);
        assert_eq!(
            can.apply_config(config),
            Err(Error::RxFifoWatermarkOutOfRange)
        );
        assert_eq!(can.config.rx_fifo0.watermark, None);
        assert_eq!(
            can.config.timestamp_source,
            crate::config::TimestampSource::None
        );
        assert!(!written());
        assert_eq!(can.release_layout(), Ok(()));
        assert_eq!(CLAIMS.claim(FdCan1, 0..0), Ok(()));
        // Only an empty layout was written: no start address, no FIFO.
        assert_eq!(registers.rxfc(0).read().0, 0);
    }

    /// A dedicated TX buffer is requested again only with a frame in it. The layout has no words here, as the message
    /// RAM does not exist on the host. FDCAN3 because no other test clears its elements, buffer 20 because none
    /// requests it.
    #[test]
    fn an_empty_tx_buffer_is_not_sent() {
        let mut regs = [0u32; 0x400 / 4];
        // SAFETY: the block covers every FDCAN register and outlives the drivers.
        let registers = unsafe { crate::pac::fdcan::Fdcan::from_ptr(regs.as_mut_ptr().cast()) };
        let mut config = crate::config::FdCanConfig::default();
        config.layout.tx_buffers_len = 21;
        let mut can = FdCan::<crate::InternalLoopbackMode> {
            can: registers,
            instance: FdCan3,
            config,
            _mode: core::marker::PhantomData,
        };
        let buffer = |idx| TxBufferIdx {
            instance: FdCan3,
            idx,
        };
        let not_written = Err(Error::TxBufferNotWritten);
        assert_eq!(can.tx_buffer_pend(buffer(20)), not_written);
        assert_eq!(registers.txbar().read().0, 0);

        can.mark_tx_buffer_written(buffer(20));
        assert_eq!(can.tx_buffer_pend(buffer(19)), not_written);
        assert!(can.tx_buffer_pend(buffer(20)).is_ok());
        assert_eq!(registers.txbar().read().0, 1 << 20);
        // The controller has sent it.
        registers.txbar().modify(|w| w.0 = 0);
        registers.txbto().modify(|w| w.0 = 1 << 20);

        let mut can = can.into_mode::<crate::ConfigMode>();
        can.rewrite_message_ram();
        let mut can = can.into_mode::<crate::InternalLoopbackMode>();
        assert_eq!(can.tx_buffer_pend(buffer(20)), not_written);
        assert_eq!(registers.txbar().read().0, 0);
    }

    /// The watermark of a FIFO without elements would never be reached.
    #[test]
    fn a_watermark_keeps_the_layout() {
        let mut regs = [0u32; 0x400 / 4];
        // SAFETY: the block covers every FDCAN register and outlives `can`.
        let registers = unsafe { crate::pac::fdcan::Fdcan::from_ptr(regs.as_mut_ptr().cast()) };
        let mut can = FdCan::<crate::ConfigMode> {
            can: registers,
            instance: FdCan2,
            config: crate::config::FdCanConfig::default(),
            _mode: core::marker::PhantomData,
        };
        can.config.rx_fifo0.watermark = core::num::NonZeroU8::new(1);
        assert_eq!(can.release_layout(), Err(Error::RxFifoWatermarkOutOfRange));
        can.config.rx_fifo0.watermark = None;
        assert_eq!(can.release_layout(), Ok(()));
    }
}

#[cfg(all(test, feature = "h7"))]
mod rx_buffer_tests {
    use super::*;

    #[test]
    fn buffer_addresses() {
        let layout = MessageRamLayout {
            rx_buffers_addr: 100,
            rx_buffers_len: 3,
            rx_buffers_data_size: DataFieldSize::_12Bytes,
            ..MessageRamLayout::default()
        };
        let size = DataFieldSize::_12Bytes;
        assert_eq!(layout.rx_buffer_addr(0), Some((100, size)));
        assert_eq!(layout.rx_buffer_addr(2), Some((110, size)));
        assert_eq!(layout.rx_buffer_addr(3), None);
    }

    /// What `set_layout` writes is what a receiver reads back.
    #[cfg(feature = "asynchronous")]
    #[test]
    fn rx_sections_from_registers() {
        // The region is empty, so `set_layout` zeroes no message RAM.
        let layout = MessageRamLayout {
            rx_fifo0_addr: 7,
            rx_fifo0_len: 64,
            rx_fifo0_data_size: DataFieldSize::_64Bytes,
            rx_fifo1_addr: 1200,
            rx_fifo1_len: 3,
            rx_fifo1_data_size: DataFieldSize::_20Bytes,
            rx_buffers_addr: 2500,
            rx_buffers_len: 5,
            rx_buffers_data_size: DataFieldSize::_48Bytes,
            ..MessageRamLayout::default()
        };
        let mut regs = [0u32; 0x400 / 4];
        // SAFETY: the block covers every FDCAN register and outlives `can`.
        let registers = unsafe { crate::pac::fdcan::Fdcan::from_ptr(regs.as_mut_ptr().cast()) };
        let mut can = FdCan::<crate::ConfigMode> {
            can: registers,
            instance: FdCanInstance::FdCan2,
            config: crate::config::FdCanConfig::default(),
            _mode: core::marker::PhantomData,
        };
        assert_eq!(can.set_layout(layout), Ok(()));
        assert_eq!(MessageRamLayout::rx_from_registers(registers, 5), layout);
    }

    #[cfg(feature = "asynchronous")]
    #[test]
    fn data_sizes_round_trip() {
        for bits in 0..8 {
            assert_eq!(
                DataFieldSize::from_config_register(bits).config_register(),
                bits
            );
        }
    }
}
