use crate::pac::common::{RW, Reg};
use crate::pac::message_ram::{
    EventFIFOControl, Rtr, TimeStampCaptureEnable, TxBufferElementT0, TxBufferElementT1,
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
    for (i, chunk) in buf[..stored as usize].chunks_mut(4).enumerate() {
        let word = unsafe { element.add(2 + i).read_volatile() }.to_le_bytes();
        chunk.copy_from_slice(&word[..chunk.len()]);
    }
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
    pub(crate) fn message_ram(&mut self) -> MessageRam<'_> {
        MessageRam {
            layout: &self.config.layout,
            instance: self.instance,
        }
    }

    #[cfg(not(feature = "h7"))]
    pub(crate) fn message_ram(&mut self) -> MessageRam {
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

    #[test]
    fn a_marker_asks_for_a_tx_event() {
        assert_eq!(t1(None), 8 << 16);
        assert_eq!(t1(Some(0)), 1 << 23 | 8 << 16);
        assert_eq!(t1(Some(0xA5)), 0xA5 << 24 | 1 << 23 | 8 << 16);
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
