//! Standard and extended ID filter elements (FEATURES.md F2, F3), written in Config mode into the filter lists of
//! the instance's message RAM.
//!
//! - H7: the lists of the instance's message RAM layout (SIDFC / XIDFC).
//! - Lite cores (G0, G4): the fixed lists at the start of the instance's block, 28 standard and 8 extended
//!   elements (RM0444 36.3.11, 36.3.12). Both lists are always used in full (RXGFC.LSS = 28, LSE = 8, see
//!   [FilterLists::LITE_STANDARD]); an element not written is disabled, because Config mode zeroes the block when
//!   it leaves power-down.
//!
//! Filters are checked in list order and the first enabled element that matches decides (Bosch M_CAN user
//! manual, "Acceptance Filtering"). Frames no element matches go where the [GlobalFilter](crate::config::GlobalFilter)
//! sends them. The index of the matching element is reported with each received frame
//! ([RxFrameHeader::filter_index](crate::RxFrameHeader)), counted in the standard or the extended list.

#[cfg(not(feature = "h7"))]
use crate::fdcan::FdCanInstance;
use crate::fdcan::{ConfigMode, Error, FdCan};
#[cfg(feature = "h7")]
use crate::message_ram_layout::MessageRamLayout;
use crate::pac::message_ram::{
    ExtendedFilterElementF0, ExtendedFilterElementF1, StandardFilterConfiguration,
    StandardFilterElement, StandardFilterType,
};
use crate::{ExtendedId, StandardId};

/// What a filter element does with a frame it matches (SFEC / EFEC).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FilterAction {
    StoreInFifo0,
    StoreInFifo1,
    Reject,
    /// Flag a high-priority message (IR.HPM, HPMS) without storing it.
    SetPriority,
    SetPriorityAndStoreInFifo0,
    SetPriorityAndStoreInFifo1,
}

impl FilterAction {
    const fn config(self) -> StandardFilterConfiguration {
        match self {
            FilterAction::StoreInFifo0 => StandardFilterConfiguration::StoreInFIFO0,
            FilterAction::StoreInFifo1 => StandardFilterConfiguration::StoreInFIFO1,
            FilterAction::Reject => StandardFilterConfiguration::Reject,
            FilterAction::SetPriority => StandardFilterConfiguration::SetPriority,
            FilterAction::SetPriorityAndStoreInFifo0 => {
                StandardFilterConfiguration::SetPriorityAndStoreInFIFO0
            }
            FilterAction::SetPriorityAndStoreInFifo1 => {
                StandardFilterConfiguration::SetPriorityAndStoreInFIFO1
            }
        }
    }
}

/// Which IDs a filter element matches (SFT / EFT).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FilterMatch<I> {
    /// Every ID in `from..=to`; `from` must not be above `to`. Extended ranges ignore XIDAM (EFT = 11).
    Range { from: I, to: I },
    /// One of two IDs (the same twice for one ID).
    Dual(I, I),
    /// IDs with `received & mask == id & mask` (the classic filter).
    Mask { id: I, mask: I },
}

/// A standard (11-bit) ID filter element.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StandardFilter {
    pub matching: FilterMatch<StandardId>,
    pub action: FilterAction,
}

/// An extended (29-bit) ID filter element.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ExtendedFilter {
    pub matching: FilterMatch<ExtendedId>,
    pub action: FilterAction,
}

impl StandardFilter {
    /// The element word, `None` for a disabled element (all zero: SFEC = 000).
    pub(crate) fn element(filter: Option<&StandardFilter>) -> Result<u32, Error> {
        let Some(f) = filter else {
            return Ok(0);
        };
        let (sft, a, b) = match f.matching {
            FilterMatch::Range { from, to } => {
                if from.as_raw() > to.as_raw() {
                    return Err(Error::InvalidFilter);
                }
                (StandardFilterType::Range, from, to)
            }
            FilterMatch::Dual(a, b) => (StandardFilterType::DualID, a, b),
            FilterMatch::Mask { id, mask } => (StandardFilterType::Classic, id, mask),
        };
        Ok(StandardFilterElement::new()
            .with_sft(sft)
            .with_sfec(f.action.config())
            .with_sfid1(a.as_raw())
            .with_sfid2(b.as_raw())
            .into_bits())
    }
}

impl ExtendedFilter {
    /// The two element words, `None` for a disabled element (EFEC = 000).
    pub(crate) fn element(filter: Option<&ExtendedFilter>) -> Result<[u32; 2], Error> {
        let Some(f) = filter else {
            return Ok([0, 0]);
        };
        let (eft, a, b) = match f.matching {
            FilterMatch::Range { from, to } => {
                if from.as_raw() > to.as_raw() {
                    return Err(Error::InvalidFilter);
                }
                (0b11, from, to)
            }
            FilterMatch::Dual(a, b) => (0b01, a, b),
            FilterMatch::Mask { id, mask } => (0b10, id, mask),
        };
        let f0 = ExtendedFilterElementF0::new()
            .with_efec(f.action.config())
            .with_efid1(a.as_raw());
        let f1 = ExtendedFilterElementF1::new()
            .with_eft(eft)
            .with_efid2(b.as_raw());
        Ok([f0.into_bits(), f1.into_bits()])
    }
}

/// Where the two filter lists of an instance lie in the message RAM (word offsets) and how many elements each holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct FilterLists {
    standard_addr: usize,
    standard_len: u8,
    extended_addr: usize,
    extended_len: u8,
}

impl FilterLists {
    /// Standard filter elements of a lite core (RXGFC.LSS: values above 28 read as 28).
    #[cfg(not(feature = "h7"))]
    pub(crate) const LITE_STANDARD: u8 = 28;
    /// Extended filter elements of a lite core (RXGFC.LSE: values above 8 read as 8).
    #[cfg(not(feature = "h7"))]
    pub(crate) const LITE_EXTENDED: u8 = 8;

    /// The lists of `layout`.
    #[cfg(feature = "h7")]
    pub(crate) const fn of_layout(layout: &MessageRamLayout) -> Self {
        Self {
            standard_addr: layout.eleven_bit_filters_addr as usize,
            standard_len: layout.eleven_bit_filters_len,
            extended_addr: layout.twenty_nine_bit_filters_addr as usize,
            extended_len: layout.twenty_nine_bit_filters_len,
        }
    }

    /// The fixed lists of `instance` on a lite core: the standard list at the start of its block (FLSSA), the
    /// extended list right after it (FLESA).
    #[cfg(not(feature = "h7"))]
    pub(crate) const fn lite(instance: FdCanInstance) -> Self {
        let start = crate::message_ram_layout::lite_region(instance).start;
        Self {
            standard_addr: start,
            standard_len: Self::LITE_STANDARD,
            extended_addr: start + Self::LITE_STANDARD as usize,
            extended_len: Self::LITE_EXTENDED,
        }
    }

    /// Word offset of standard element `index`.
    fn standard(&self, index: u8) -> Result<usize, Error> {
        if index >= self.standard_len {
            return Err(Error::FilterIndexOutOfRange);
        }
        Ok(self.standard_addr + index as usize)
    }

    /// Word offset of the first word of extended element `index` (two words each).
    fn extended(&self, index: u8) -> Result<usize, Error> {
        if index >= self.extended_len {
            return Err(Error::FilterIndexOutOfRange);
        }
        Ok(self.extended_addr + 2 * index as usize)
    }
}

impl FdCan<ConfigMode> {
    fn filter_lists(&self) -> FilterLists {
        #[cfg(feature = "h7")]
        return FilterLists::of_layout(&self.config.layout);
        #[cfg(not(feature = "h7"))]
        return FilterLists::lite(self.instance);
    }

    /// Writes standard filter element `index` (`None` disables it). [Error::FilterIndexOutOfRange] if the list
    /// has fewer elements ([FdCan::filter_counts]). On H7, apply the layout ([FdCan::set_layout] /
    /// [FdCan::apply_config]) first: a new layout zeroes its RAM, which disables every element.
    pub fn set_standard_filter(
        &mut self,
        index: u8,
        filter: Option<StandardFilter>,
    ) -> Result<(), Error> {
        let word = StandardFilter::element(filter.as_ref())?;
        self.write_standard_element(index, word)
    }

    pub(crate) fn write_standard_element(&mut self, index: u8, word: u32) -> Result<(), Error> {
        let offset = self.filter_lists().standard(index)?;
        // SAFETY: inside this instance's standard filter list, which lies inside the message RAM.
        unsafe {
            crate::pac::FDCAN_MSGRAM_ADDR
                .add(offset)
                .write_volatile(word)
        };
        Ok(())
    }

    /// Writes extended filter element `index` (`None` disables it), see [FdCan::set_standard_filter].
    pub fn set_extended_filter(
        &mut self,
        index: u8,
        filter: Option<ExtendedFilter>,
    ) -> Result<(), Error> {
        let words = ExtendedFilter::element(filter.as_ref())?;
        self.write_extended_element(index, words)
    }

    pub(crate) fn write_extended_element(
        &mut self,
        index: u8,
        words: [u32; 2],
    ) -> Result<(), Error> {
        let offset = self.filter_lists().extended(index)?;
        // SAFETY: inside this instance's extended filter list, which lies inside the message RAM.
        unsafe {
            let element = crate::pac::FDCAN_MSGRAM_ADDR.add(offset);
            element.write_volatile(words[0]);
            element.add(1).write_volatile(words[1]);
        }
        Ok(())
    }

    /// Number of standard and extended filter elements: those of the layout on H7, 28 and 8 on the lite cores.
    pub fn filter_counts(&self) -> (u8, u8) {
        let lists = self.filter_lists();
        (lists.standard_len, lists.extended_len)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn std_id(raw: u16) -> StandardId {
        StandardId::new(raw).unwrap()
    }
    fn ext_id(raw: u32) -> ExtendedId {
        ExtendedId::new(raw).unwrap()
    }

    /// Bosch M_CAN "Standard Message ID Filter Element": SFT [31:30], SFEC [29:27], SFID1 [26:16], SSYNC 15,
    /// SFID2 [10:0].
    #[test]
    fn standard_element() {
        assert_eq!(StandardFilter::element(None), Ok(0));
        let f = StandardFilter {
            matching: FilterMatch::Range {
                from: std_id(0x100),
                to: std_id(0x1FF),
            },
            action: FilterAction::StoreInFifo1,
        };
        assert_eq!(
            StandardFilter::element(Some(&f)),
            Ok(0b010 << 27 | 0x100 << 16 | 0x1FF)
        );
        let f = StandardFilter {
            matching: FilterMatch::Dual(std_id(0x7FF), std_id(0)),
            action: FilterAction::Reject,
        };
        assert_eq!(
            StandardFilter::element(Some(&f)),
            Ok(0b01 << 30 | 0b011 << 27 | 0x7FF << 16)
        );
        let f = StandardFilter {
            matching: FilterMatch::Mask {
                id: std_id(0x120),
                mask: std_id(0x7F0),
            },
            action: FilterAction::SetPriorityAndStoreInFifo0,
        };
        assert_eq!(
            StandardFilter::element(Some(&f)),
            Ok(0b10 << 30 | 0b101 << 27 | 0x120 << 16 | 0x7F0)
        );
        let f = StandardFilter {
            matching: FilterMatch::Range {
                from: std_id(2),
                to: std_id(1),
            },
            action: FilterAction::StoreInFifo0,
        };
        assert_eq!(StandardFilter::element(Some(&f)), Err(Error::InvalidFilter));
    }

    /// Bosch M_CAN "Extended Message ID Filter Element": F0 EFEC [31:29], EFID1 [28:0]; F1 EFT [31:30],
    /// EFID2 [28:0].
    #[test]
    fn extended_element() {
        assert_eq!(ExtendedFilter::element(None), Ok([0, 0]));
        let f = ExtendedFilter {
            matching: FilterMatch::Range {
                from: ext_id(0x1000),
                to: ext_id(0x1FFF_FFFF),
            },
            action: FilterAction::StoreInFifo0,
        };
        assert_eq!(
            ExtendedFilter::element(Some(&f)),
            Ok([0b001 << 29 | 0x1000, 0b11 << 30 | 0x1FFF_FFFF])
        );
        let f = ExtendedFilter {
            matching: FilterMatch::Dual(ext_id(1), ext_id(2)),
            action: FilterAction::SetPriority,
        };
        assert_eq!(
            ExtendedFilter::element(Some(&f)),
            Ok([0b100 << 29 | 1, 0b01 << 30 | 2])
        );
        let f = ExtendedFilter {
            matching: FilterMatch::Mask {
                id: ext_id(0x1234_5678),
                mask: ext_id(0x1FFF_FF00),
            },
            action: FilterAction::SetPriorityAndStoreInFifo1,
        };
        assert_eq!(
            ExtendedFilter::element(Some(&f)),
            Ok([0b110 << 29 | 0x1234_5678, 0b10 << 30 | 0x1FFF_FF00])
        );
        let f = ExtendedFilter {
            matching: FilterMatch::Range {
                from: ext_id(5),
                to: ext_id(4),
            },
            action: FilterAction::Reject,
        };
        assert_eq!(ExtendedFilter::element(Some(&f)), Err(Error::InvalidFilter));
    }

    /// H7: the lists come from the layout, bounded by its lengths.
    #[cfg(feature = "h7")]
    #[test]
    fn layout_lists() {
        let layout = MessageRamLayout {
            eleven_bit_filters_addr: 5,
            eleven_bit_filters_len: 2,
            twenty_nine_bit_filters_addr: 7,
            twenty_nine_bit_filters_len: 1,
            ..MessageRamLayout::default()
        };
        let lists = FilterLists::of_layout(&layout);
        assert_eq!(lists.standard(0), Ok(5));
        assert_eq!(lists.standard(1), Ok(6));
        assert_eq!(lists.standard(2), Err(Error::FilterIndexOutOfRange));
        assert_eq!(lists.extended(0), Ok(7));
        assert_eq!(lists.extended(1), Err(Error::FilterIndexOutOfRange));
    }

    /// Lite: 28 standard elements of 1 word at the start of the instance's block (FLSSA), 8 extended elements of 2
    /// words after them (FLESA), RX FIFO 0 right behind (RM0444 36.3.3, message RAM organisation).
    #[cfg(not(feature = "h7"))]
    #[test]
    fn lite_lists() {
        use crate::message_ram_layout::lite;
        let lists = FilterLists::lite(FdCanInstance::FdCan1);
        assert_eq!(lists.standard(0), Ok(0));
        assert_eq!(lists.standard(27), Ok(27));
        assert_eq!(lists.standard(28), Err(Error::FilterIndexOutOfRange));
        assert_eq!(lists.extended(0), Ok(0x070 / 4));
        assert_eq!(lists.extended(7), Ok(0x070 / 4 + 14));
        assert_eq!(lists.extended(8), Err(Error::FilterIndexOutOfRange));
        assert_eq!(lists.extended(7).map(|w| w + 2), Ok(lite::RX_FIFO0));
        // FDCAN2's block starts at 0x350 bytes.
        let lists = FilterLists::lite(FdCanInstance::FdCan2);
        assert_eq!(lists.standard(0), Ok(0x350 / 4));
        assert_eq!(lists.extended(0), Ok(0x350 / 4 + 28));
    }

    /// Lite: leaving Config mode applies the config, which sets both list sizes in RXGFC (LSS [20:16], LSE
    /// [27:24], RM0444 36.4.19); the driver reports the same counts.
    #[cfg(not(feature = "h7"))]
    #[test]
    fn lite_list_sizes_in_rxgfc() {
        use crate::fdcan::ConfigMode;
        let mut regs = [0u32; 0x400 / 4];
        let mut can: FdCan<ConfigMode> = FdCan {
            // SAFETY: a zeroed buffer as large as the register block, alive for the whole test.
            can: unsafe { crate::pac::fdcan::Fdcan::from_ptr(regs.as_mut_ptr() as *mut ()) },
            instance: FdCanInstance::FdCan2,
            config: crate::config::FdCanConfig::default(),
            _mode: core::marker::PhantomData,
        };
        assert_eq!(can.instance(), FdCanInstance::FdCan2);
        assert_eq!(can.filter_counts(), (28, 8));
        can.apply_config(can.config).unwrap();
        // the default global filter takes every non-matching frame into FIFO 0: ANFS = ANFE = 00
        assert_eq!(regs[0x80 / 4], 28 << 16 | 8 << 24);
    }
}
