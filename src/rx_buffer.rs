//! Dedicated RX buffers (FEATURES.md Y2), on the full M_CAN of the H7 only.
//!
//! A buffer holds one frame of one ID. Give the layout buffers with
//! [allocate_rx_buffers](crate::MessageRamBuilder), point a filter element at each with
//! [FdCan::set_rx_buffer_filter] in Config mode, then take the frames with [FdCan::receive_buffer] or, waiting for
//! them, with an `RxBufferReceiver` (feature `asynchronous`).
//!
//! The core marks a stored frame in NDAT1 / NDAT2 and **locks the buffer** until the mark is cleared: a later frame
//! with the same ID doesn't overwrite it. Its filter element no longer matches and filtering goes on with the next
//! element (RM0468 Rev 3 p. 2522). So a buffer keeps the oldest unread frame. A second element for the same ID
//! further down the list says where frames go meanwhile, e.g. into a FIFO; without one, the
//! [GlobalFilter](crate::config::GlobalFilter) decides.
//!
//! Frames in the buffers survive [FdCan::into_config_mode], unlike those in the FIFOs: CCCR.CCE doesn't reset
//! NDAT1 / NDAT2 (RM0468 Rev 3 p. 2508). Applying a different layout drops them.

use crate::fdcan::{ConfigMode, Receive};
use crate::pac::fdcan::Fdcan;
use crate::pac::fdcan::regs::{Ndat1, Ndat2};
use crate::pac::message_ram::{
    ExtendedFilterElementF0, ExtendedFilterElementF1, RxElementR0, RxElementR1,
    StandardFilterConfiguration, StandardFilterElement,
};
use crate::rx_fifo_config::always;
use crate::{Error, ExtendedId, FdCan, FdCanInstance, Id, RxFrameHeader, StandardId};

/// Element that stores frames with exactly `id` in `buffer`: SFEC = 111, SFID2\[10:9\] = 00 for an RX buffer (01 to 11
/// are debug messages), SFID2\[8:6\] = 0 for no pulse on a filter event pin, SFID2\[5:0\] the buffer (RM0468 Rev 3
/// p. 2522 and 61.4.21).
fn standard_element(id: StandardId, buffer: u8) -> u32 {
    StandardFilterElement::new()
        .with_sfec(StandardFilterConfiguration::StoreAsDebugMessage)
        .with_sfid1(id.as_raw())
        .with_sfid2(buffer.into())
        .into_bits()
}

/// [standard_element] for an extended ID; EFID2 has the fields of SFID2 (RM0468 Rev 3, 61.4.22).
fn extended_element(id: ExtendedId, buffer: u8) -> [u32; 2] {
    [
        ExtendedFilterElementF0::new()
            .with_efec(StandardFilterConfiguration::StoreAsDebugMessage)
            .with_efid1(id.as_raw())
            .into_bits(),
        ExtendedFilterElementF1::new()
            .with_efid2(buffer.into())
            .into_bits(),
    ]
}

/// The buffers that hold an unread frame, bit n for buffer n.
pub(crate) fn new_data(can: Fdcan) -> u64 {
    u64::from(can.ndat1().read().0) | u64::from(can.ndat2().read().0) << 32
}

/// Frees the buffers whose bits are set in `buffers`: a 1 clears the flag, a 0 leaves it (RM0468 Rev 3 p. 2589).
fn clear_new_data(can: Fdcan, buffers: u64) {
    can.ndat1().write_value(Ndat1(buffers as u32));
    can.ndat2().write_value(Ndat2((buffers >> 32) as u32));
}

/// Drops the frames in all buffers. For a new layout, in which they would be found at the wrong place.
pub(crate) fn discard_all(can: Fdcan) {
    clear_new_data(can, u64::MAX);
}

/// The NDAT bit of `buffer`, [Error::RxBufferIndexOutOfRange] if the layout has only `count` buffers.
fn buffer_bit(buffer: u8, count: u8) -> Result<u64, Error> {
    if buffer >= count {
        return Err(Error::RxBufferIndexOutOfRange);
    }
    1u64.checked_shl(buffer.into())
        .ok_or(Error::RxBufferIndexOutOfRange)
}

/// Takes the frame out of `buffer`, one of `count`, reading its element with `read`. `None` without a new frame. If
/// `read` fails, the frame stays in the buffer. `finish` as in [take_element](crate::rx_fifo_config::take_element).
pub(crate) fn take_frame(
    instance: FdCanInstance,
    can: Fdcan,
    buffer: u8,
    count: u8,
    mut read: impl FnMut() -> Result<(RxElementR0, RxElementR1, u8, bool), Error>,
    mut finish: impl FnMut(&dyn Fn()) -> bool,
) -> Result<Option<(RxFrameHeader, usize)>, Error> {
    let bit = buffer_bit(buffer, count)?;
    let element = loop {
        if new_data(can) & bit == 0 {
            return Ok(None);
        }
        let element = read();
        let finished = finish(&|| {
            if element.is_ok() {
                clear_new_data(can, bit);
            }
        });
        // Runs again only if the layout changed during the read.
        if finished {
            break element;
        }
    };
    let (r0, r1, copied, truncated) = element?;
    crate::stats::frame_received(instance);
    Ok(Some((
        RxFrameHeader::from_element(r0, r1, truncated),
        copied.into(),
    )))
}

impl FdCan<ConfigMode> {
    /// Stores frames with exactly `id` in a dedicated RX buffer.
    ///
    /// Writes filter element `index` of the standard or the extended list, whichever `id` belongs to. Disable it
    /// with [FdCan::set_standard_filter] or [FdCan::set_extended_filter] and `None`. The first matching element of a
    /// list decides, so put it before wider filters. Apply the layout first, as for the other filters.
    ///
    /// [Error::RxBufferIndexOutOfRange] if the layout has no such buffer, [Error::FilterIndexOutOfRange] if it has no
    /// such filter element.
    pub fn set_rx_buffer_filter(&mut self, index: u8, id: Id, buffer: u8) -> Result<(), Error> {
        buffer_bit(buffer, self.config.layout.rx_buffers_len)?;
        match id {
            Id::Standard(id) => self.write_standard_element(index, standard_element(id, buffer)),
            Id::Extended(id) => self.write_extended_element(index, extended_element(id, buffer)),
        }
    }
}

impl<M: Receive> FdCan<M> {
    /// Takes the frame out of a dedicated RX buffer and copies its data into `buf`.
    ///
    /// Returns `Ok(None)` if no frame arrived since the last one was taken, and the header plus the number of bytes
    /// written to `buf` otherwise. The buffer is then free for the next frame. If `buf` is too short, returns
    /// [Error::BufferTooSmall] and leaves the frame in the buffer. [Error::RxBufferIndexOutOfRange] if the layout has
    /// no such buffer.
    pub fn receive_buffer(
        &mut self,
        buffer: u8,
        buf: &mut [u8],
    ) -> Result<Option<(RxFrameHeader, usize)>, Error> {
        let (instance, can) = (self.instance, self.can);
        let count = self.config.layout.rx_buffers_len;
        let ram = self.message_ram();
        let read = || ram.read_rx_buffer_element(buffer, buf);
        take_frame(instance, can, buffer, count, read, always)
    }

    /// Drops the frame in a dedicated RX buffer without reading it, which frees the buffer. Does nothing if it holds
    /// none. [Error::RxBufferIndexOutOfRange] if the layout has no such buffer.
    pub fn discard_buffer(&mut self, buffer: u8) -> Result<(), Error> {
        let bit = buffer_bit(buffer, self.config.layout.rx_buffers_len)?;
        clear_new_data(self.can, bit);
        Ok(())
    }

    /// The dedicated RX buffers that hold an unread frame: bit n is set for buffer n.
    pub fn rx_buffers_with_data(&self) -> u64 {
        new_data(self.can)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::MessageRamLayout;
    use crate::config::FdCanConfig;
    use crate::fdcan::InternalLoopbackMode;
    use core::marker::PhantomData;

    const NDAT1: usize = 0x98 / 4;
    const NDAT2: usize = 0x9C / 4;

    type Registers = [u32; 0x400 / 4];

    fn registers(regs: &mut Registers) -> Fdcan {
        // SAFETY: the block covers every FDCAN register; each test keeps it alive while it uses the pointer.
        unsafe { Fdcan::from_ptr(regs.as_mut_ptr().cast()) }
    }

    fn fdcan<M>(regs: &mut Registers, layout: MessageRamLayout) -> FdCan<M> {
        FdCan {
            can: registers(regs),
            instance: FdCanInstance::FdCan2,
            config: FdCanConfig {
                layout,
                ..FdCanConfig::default()
            },
            _mode: PhantomData,
        }
    }

    /// 40 buffers and one filter element in each list.
    fn layout() -> MessageRamLayout {
        MessageRamLayout {
            eleven_bit_filters_len: 1,
            twenty_nine_bit_filters_addr: 1,
            twenty_nine_bit_filters_len: 1,
            rx_buffers_addr: 3,
            rx_buffers_len: 40,
            ..MessageRamLayout::default()
        }
    }

    /// Standard ID 0x125 with 8 bytes, received by filter 0.
    fn element() -> (RxElementR0, RxElementR1, u8, bool) {
        (
            RxElementR0::from_bits(0x125 << 18),
            RxElementR1::from_bits(8 << 16),
            8,
            false,
        )
    }

    fn id(raw: u16) -> StandardId {
        StandardId::new(raw).unwrap()
    }

    /// RM0468 Rev 3 table 504: SFEC / EFEC = 111, ID 1 the message, ID 2 the buffer.
    #[test]
    fn filter_elements_name_id_and_buffer() {
        assert_eq!(standard_element(id(0x7FF), 0), 0b111 << 27 | 0x7FF << 16);
        assert_eq!(
            standard_element(id(0x123), 63),
            0b111 << 27 | 0x123 << 16 | 63
        );
        assert_eq!(
            extended_element(ExtendedId::new(0x1234_5678).unwrap(), 33),
            [0b111 << 29 | 0x1234_5678, 33]
        );
    }

    #[test]
    fn filter_indices_are_checked() {
        let mut regs = [0; 0x400 / 4];
        let mut can = fdcan::<ConfigMode>(&mut regs, layout());
        let standard = Id::Standard(id(1));
        let extended = Id::Extended(ExtendedId::MAX);
        for id in [standard, extended] {
            assert_eq!(
                can.set_rx_buffer_filter(0, id, 40),
                Err(Error::RxBufferIndexOutOfRange)
            );
            assert_eq!(
                can.set_rx_buffer_filter(1, id, 39),
                Err(Error::FilterIndexOutOfRange)
            );
        }
    }

    #[test]
    fn new_data_spans_both_registers() {
        let mut regs = [0; 0x400 / 4];
        regs[NDAT1] = 1 << 31 | 1;
        regs[NDAT2] = 1 << 31 | 1;
        let can = fdcan::<InternalLoopbackMode>(&mut regs, layout());
        let buffers = 1 << 63 | 1 << 32 | 1 << 31 | 1;
        assert_eq!(can.rx_buffers_with_data(), buffers);
    }

    /// Plain memory keeps what was written, so NDAT shows the bits a hardware write would clear.
    #[test]
    fn taking_a_frame_frees_only_its_buffer() {
        let cases = [
            (1, [0b10, 0]),
            (31, [1 << 31, 0]),
            (32, [0, 1]),
            (39, [0, 0x80]),
        ];
        for (buffer, written) in cases {
            let mut regs = [0; 0x400 / 4];
            regs[NDAT1] = u32::MAX;
            regs[NDAT2] = u32::MAX;
            let can = registers(&mut regs);
            let instance = FdCanInstance::FdCan2;
            let frame = take_frame(instance, can, buffer, 40, || Ok(element()), always);
            let (header, copied) = frame.unwrap().unwrap();
            assert_eq!(header.id, Id::Standard(id(0x125)));
            assert_eq!(copied, 8);
            assert_eq!([regs[NDAT1], regs[NDAT2]], written, "buffer {buffer}");
        }
    }

    #[test]
    fn a_failed_read_keeps_the_frame() {
        let mut regs = [0; 0x400 / 4];
        regs[NDAT1] = 0b11;
        let can = registers(&mut regs);
        let read = || Err(Error::BufferTooSmall);
        let result = take_frame(FdCanInstance::FdCan2, can, 1, 40, read, always);
        assert!(matches!(result, Err(Error::BufferTooSmall)));
        assert_eq!([regs[NDAT1], regs[NDAT2]], [0b11, 0]);
    }

    /// Neither reads the message RAM, which does not exist on the host.
    #[test]
    fn empty_and_missing_buffers() {
        let mut regs = [0; 0x400 / 4];
        regs[NDAT1] = 0b01;
        regs[NDAT2] = 1 << 8;
        let mut can = fdcan::<InternalLoopbackMode>(&mut regs, layout());
        assert!(matches!(can.receive_buffer(1, &mut []), Ok(None)));
        // Its flag is set, but the layout ends at buffer 39.
        assert!(matches!(
            can.receive_buffer(40, &mut []),
            Err(Error::RxBufferIndexOutOfRange)
        ));
        assert_eq!(can.discard_buffer(40), Err(Error::RxBufferIndexOutOfRange));
        assert_eq!(can.discard_buffer(64), Err(Error::RxBufferIndexOutOfRange));
        assert_eq!([regs[NDAT1], regs[NDAT2]], [0b01, 1 << 8]);
    }

    #[test]
    fn discard_frees_one_buffer() {
        let mut regs = [0; 0x400 / 4];
        let mut can = fdcan::<InternalLoopbackMode>(&mut regs, layout());
        assert_eq!(can.discard_buffer(33), Ok(()));
        assert_eq!([regs[NDAT1], regs[NDAT2]], [0, 0b10]);
    }

    /// A new layout drops frames stored under the old one, applying the same layout again keeps them.
    #[test]
    fn only_a_new_layout_discards() {
        let mut regs = [0; 0x400 / 4];
        // Its region is empty, so `set_layout` zeroes no message RAM.
        let mut can = fdcan::<ConfigMode>(&mut regs, MessageRamLayout::default());
        assert_eq!(can.set_layout(MessageRamLayout::default()), Ok(()));
        assert_eq!(new_data(can.can), 0);
        #[cfg(feature = "asynchronous")]
        let mut finish =
            crate::asynchronous::unless_reset(crate::asynchronous::resets(can.instance));
        assert_eq!(can.set_layout(layout()), Ok(()));
        // Receivers learn of it.
        #[cfg(feature = "asynchronous")]
        assert!(!finish(&|| panic!("acknowledged after a reset")));
        assert_eq!(new_data(can.can), u64::MAX);
    }
}
