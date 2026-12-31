use crate::{ExtendedId, Id, StandardId};
use bitfield_struct::bitfield;
use exact_units::codec::{CanFdDlc, Codec};

macro_rules! enum_bit {
    ($name:ident, $zero_name:ident, $one_name:ident) => {
        #[derive(Copy, Clone, Debug, PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub enum $name {
            /// 0 =
            $zero_name,
            /// 1 =
            $one_name,
        }

        impl $name {
            const fn into_bits(self) -> u8 {
                match self {
                    $name::$zero_name => 0,
                    $name::$one_name => 1,
                }
            }

            const fn from_bits(value: u8) -> Self {
                // Single-bit field, only bit 0 can be set.
                match value & 1 {
                    0 => $name::$zero_name,
                    _ => $name::$one_name,
                }
            }
        }
    };
}

/// Up to 128 filter elements can be configured for 11-bit IDs. When accessing a Standard Message ID
/// Filter element, its address is the Filter List Standard Start Address SIDFC.FLSSA plus the index of
/// the filter element (0…127).
#[bitfield(u32, order = Msb, debug = false, defmt = cfg(feature = "defmt"))]
pub struct StandardFilterElement {
    /// Standard Filter Type
    #[bits(2)]
    pub sft: StandardFilterType,

    /// Standard Filter Element Configuration
    ///
    /// All enabled filter elements are used for acceptance filtering of 11-bit ID frames. Acceptance filtering
    /// stops at the first matching enabled filter element or when the end of the filter list is reached. If SFEC
    /// = “100”, “101”, or “110” a match sets interrupt flag IR.HPM and, if enabled, an interrupt is generated.
    /// In this case register HPMS is updated with the status of the priority match.
    #[bits(3)]
    pub sfec: StandardFilterConfiguration,

    /// Standard Filter ID 1
    ///
    /// First ID of standard ID filter element. When filtering for Rx Buffers, Sync messages, or for debug
    /// messages this field defines the ID of the message to be stored. The received identifiers must match
    /// exactly, no masking mechanism is used
    #[bits(11)]
    pub sfid1: u16,

    /// Standard Sync Message
    ///
    /// Only evaluated when CCCR.UTSU = ‘1’. When this bit is set and a matching message is received,
    /// a pulse with the duration of one m_can_hclk period is generated at output m_can_tsrx to signal
    /// the reception of a Sync message to the Timestamping Unit (TSU) connected to the M_CAN.
    #[bits(1)]
    pub ssync: bool,

    #[bits(4)]
    _reserved: u8,

    /// Standard Filter ID 2
    ///
    /// This bit field has a different meaning depending on the configuration of SFEC:
    /// 1) SFEC = “001”...”110” Second ID of standard ID filter element
    /// 2) SFEC = “111” Filter for Rx Buffers or for debug messages
    /// SFID2 10:9  decides whether the received message is stored into an Rx Buffer or treated as
    /// message A, B, or C of the debug message sequence.
    ///
    /// 00= Store message into an Rx Buffer
    ///
    /// 01= Debug Message A
    ///
    /// 10= Debug Message B
    ///
    /// 11= Debug Message C
    ///
    /// SFID2 8:6 is used to control the filter event pins m_can_fe 2:0 at the Extension Interface. A one
    /// at the respective bit position enables generation of a pulse at the related filter event pin with the
    /// duration of one m_can_hclk period in case the filter matches.
    ///
    /// SFID2 5:0 defines the offset to the Rx Buffer Start Address RXBC.RBSA for storage of a matching
    /// message.
    #[bits(11)]
    pub sfid2: u16,
}

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum StandardFilterType {
    /// Range filter from SFID1 to SFID2 (SFID2 ≥ SFID1)
    Range = 0b00,
    /// Dual ID filter for SFID1 or SFID2
    DualID = 0b01,
    /// Classic filter: SFID1 = filter, SFID2 = mask
    Classic = 0b10,
    /// Filter element disabled
    Disabled = 0b11,
}

impl StandardFilterType {
    const fn into_bits(self) -> u8 {
        self as u8
    }

    const fn from_bits(value: u8) -> StandardFilterType {
        match value & 0b11 {
            0b00 => StandardFilterType::Range,
            0b01 => StandardFilterType::DualID,
            0b10 => StandardFilterType::Classic,
            _ => StandardFilterType::Disabled,
        }
    }
}

#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum StandardFilterConfiguration {
    /// Disable filter element
    Disable = 0b000,
    /// Store in Rx FIFO 0 if filter matches
    StoreInFIFO0 = 0b001,
    /// Store in Rx FIFO 1 if filter matches
    StoreInFIFO1 = 0b010,
    /// Reject ID if filter matches, not intended to be used with Sync messages
    Reject = 0b011,
    /// Set priority if filter matches, not intended to be used with Sync messages, no storage
    SetPriority = 0b100,
    /// Set priority and store in FIFO 0 if filter matches
    SetPriorityAndStoreInFIFO0 = 0b101,
    /// Set priority and store in FIFO 1 if filter matches
    SetPriorityAndStoreInFIFO1 = 0b110,
    /// Store into Rx Buffer or as debug message, configuration of SFT[1:0] ignored
    StoreAsDebugMessage = 0b111,
}

impl StandardFilterConfiguration {
    const fn into_bits(self) -> u8 {
        self as u8
    }

    const fn from_bits(value: u8) -> StandardFilterConfiguration {
        match value & 0b111 {
            0b000 => StandardFilterConfiguration::Disable,
            0b001 => StandardFilterConfiguration::StoreInFIFO0,
            0b010 => StandardFilterConfiguration::StoreInFIFO1,
            0b011 => StandardFilterConfiguration::Reject,
            0b100 => StandardFilterConfiguration::SetPriority,
            0b101 => StandardFilterConfiguration::SetPriorityAndStoreInFIFO0,
            0b110 => StandardFilterConfiguration::SetPriorityAndStoreInFIFO1,
            _ => StandardFilterConfiguration::StoreAsDebugMessage,
        }
    }
}

/// Extended Message ID Filter element, first word F0 (Bosch M_CAN user manual, "Extended Message ID Filter
/// Element"; RM0468 FDCAN "Extended message ID filter element"). Up to 64 elements of two words at
/// XIDFC.FLESA.
#[bitfield(u32, order = Msb, debug = false, defmt = cfg(feature = "defmt"))]
pub struct ExtendedFilterElementF0 {
    /// Extended Filter Element Configuration, same coding as SFEC.
    #[bits(3)]
    pub efec: StandardFilterConfiguration,
    /// Extended Filter ID 1.
    #[bits(29)]
    pub efid1: u32,
}

/// Extended Message ID Filter element, second word F1.
#[bitfield(u32, order = Msb, debug = false, defmt = cfg(feature = "defmt"))]
pub struct ExtendedFilterElementF1 {
    /// Extended Filter Type: 00 range EFID1..=EFID2 with XIDAM applied, 01 dual ID, 10 classic (EFID1 filter,
    /// EFID2 mask), 11 range without XIDAM.
    #[bits(2)]
    pub eft: u8,
    #[bits(1)]
    _reserved: u8,
    /// Extended Filter ID 2.
    #[bits(29)]
    pub efid2: u32,
}

/// The Tx Buffers section can be configured to hold dedicated Tx Buffers as well as a Tx FIFO / Tx Queue.
///
/// In case that the Tx Buffers section is shared by dedicated Tx buffers and a Tx FIFO / Tx Queue:
/// the dedicated Tx Buffers start at the beginning of the Tx Buffers section followed by the
/// buffers assigned to the Tx FIFO or Tx Queue.
///
/// The Tx Handler distinguishes between dedicated Tx Buffers and Tx FIFO / Tx Queue by evaluating the
/// Tx Buffer configuration TXBC. TFQS and TXBC.NDTB. The element size can be configured for storage of
/// CAN FD messages with up to 64  bytes data field via register TXESC.
#[bitfield(u32, order = Msb, debug = false, defmt = cfg(feature = "defmt"))]
pub(crate) struct TxBufferElementT0 {
    /// Error State Indicator
    ///
    /// The ESI bit of the transmit buffer is or’ed with the error passive flag to decide the value
    /// of the ESI bit in the transmitted FD frame. As required by the CAN FD protocol specification,
    /// an error active node may optionally transmit the ESI bit recessive, but an error
    /// passive node will always transmit the ESI bit recessive
    #[bits(1)]
    pub esi: Esi,

    /// Extended Identifier
    #[bits(1)]
    pub xtd: Xtd,

    /// Remote Transmission Request
    ///
    /// NOTE: When RTR = 1, the M_CAN transmits a remote frame according to ISO 11898-1:2015, even
    /// if CCCR.FDOE enables the transmission in CAN FD format.
    #[bits(1)]
    pub rtr: Rtr,

    /// Standard or extended identifier depending on bit XTD. A standard identifier has to be written to ID 28:18.
    #[bits(29)]
    pub id: u32,
}

impl TxBufferElementT0 {
    #[cfg_attr(
        not(any(feature = "tx-outcomes", test)),
        expect(dead_code, reason = "reads back a frame whose request ended")
    )]
    pub(crate) fn frame_id(self) -> Id {
        frame_id(self.xtd(), self.id())
    }
}

enum_bit!(Esi, EsiDependsOnErrorPassive, EsiTransmittedRecessive);
enum_bit!(Xtd, ElevenBits, TwentyNineBits);
enum_bit!(Rtr, TransmitDataFrame, TransmitRemoteFrame);

#[bitfield(u32, order = Msb, debug = false, defmt = cfg(feature = "defmt"))]
pub(crate) struct TxBufferElementT1 {
    /// Written by CPU during Tx Buffer configuration. Copied into Tx Event FIFO element for identification
    /// of Tx message status.
    #[bits(8)]
    pub message_marker_low: u8,

    /// Event FIFO Control
    #[bits(1)]
    pub efc: EventFIFOControl,

    #[bits(1)]
    pub tsce: TimeStampCaptureEnable,

    #[bits(1)]
    pub fdf: FrameFormat,

    #[bits(1)]
    pub brs: BitRateSwitch,

    /// Data Length Code
    ///
    /// 0-8= CAN + CAN FD: transmit frame has 0-8 data bytes
    ///
    /// 9-15= CAN: transmit frame has 8 data bytes
    ///
    /// 9-15=CAN FD: transmit frame has 12/16/20/24/32/48/64 data bytes
    #[bits(4)]
    pub dlc: u8,

    /// Message Marker
    ///
    /// High byte of Wide Message Marker, written by CPU during Tx Buffer configuration. Copied into Tx
    /// Event FIFO element for identification of Tx message status. Available only when CCCR.WMM = ‘1’
    /// or when CCCR.UTSU = ‘1’
    #[bits(8)]
    pub message_marker_high: u8,

    #[bits(8)]
    _reserved: u8,
}

enum_bit!(EventFIFOControl, DontStoreTxEvents, StoreTxEvents);
enum_bit!(TimeStampCaptureEnable, Disabled, Enabled);
enum_bit!(FrameFormat, Classic, FD);
enum_bit!(BitRateSwitch, Without, Switch);

impl From<bool> for BitRateSwitch {
    fn from(b: bool) -> Self {
        if b {
            BitRateSwitch::Switch
        } else {
            BitRateSwitch::Without
        }
    }
}

/// Rx Buffer and FIFO element, first word (Bosch M_CAN user manual, "Rx Buffer and FIFO Element";
/// RM0468 / RM0444 FDCAN "Rx buffer and FIFO element"). Same layout on full and lite cores.
#[bitfield(u32, order = Msb, debug = false, defmt = cfg(feature = "defmt"))]
pub(crate) struct RxElementR0 {
    /// Error State Indicator: 1 = transmitting node is error passive.
    #[bits(1)]
    pub esi: bool,
    #[bits(1)]
    pub xtd: Xtd,
    /// Remote frame (classic CAN only).
    #[bits(1)]
    pub rtr: bool,
    /// A standard identifier is stored in ID 28:18.
    #[bits(29)]
    pub id: u32,
}

impl RxElementR0 {
    /// The 11 or 29-bit identifier.
    pub(crate) fn frame_id(self) -> Id {
        frame_id(self.xtd(), self.id())
    }
}

/// The identifier in the 29 bits `id` of an element: a standard one is in the upper 11.
fn frame_id(xtd: Xtd, id: u32) -> Id {
    match xtd {
        // SAFETY: masked to 11 bits.
        Xtd::ElevenBits => {
            Id::Standard(unsafe { StandardId::new_unchecked(((id >> 18) & 0x7FF) as u16) })
        }
        // SAFETY: masked to 29 bits.
        Xtd::TwentyNineBits => Id::Extended(unsafe { ExtendedId::new_unchecked(id & 0x1FFF_FFFF) }),
    }
}

/// Rx Buffer and FIFO element, second word.
#[bitfield(u32, order = Msb, debug = false, defmt = cfg(feature = "defmt"))]
pub(crate) struct RxElementR1 {
    /// Accepted Non-matching Frame: 1 = no filter matched, FIDX is invalid.
    #[bits(1)]
    pub anmf: bool,
    /// Filter Index of the matching filter element.
    #[bits(7)]
    pub fidx: u8,
    #[bits(2)]
    _reserved: u8,
    #[bits(1)]
    pub fdf: FrameFormat,
    /// Frame received with bit rate switching.
    #[bits(1)]
    pub brs: bool,
    #[bits(4)]
    pub dlc: u8,
    /// Rx timestamp (TSCV at start of frame, or external timestamp).
    #[bits(16)]
    pub rxts: u16,
}

/// TX event FIFO element, second word (Bosch M_CAN user manual, "Tx Event FIFO Element"; RM0468 / RM0444 FDCAN "Tx event
/// FIFO element"). The first word has the layout of [RxElementR0].
#[bitfield(u32, order = Msb, debug = false, defmt = cfg(feature = "defmt"))]
pub(crate) struct TxEventElementE1 {
    /// Copied from the TX buffer element.
    #[bits(8)]
    pub message_marker: u8,
    /// 0b01 = sent, 0b10 = sent in spite of cancellation.
    #[bits(2)]
    pub event_type: u8,
    #[bits(1)]
    pub edl: FrameFormat,
    #[bits(1)]
    pub brs: bool,
    #[bits(4)]
    pub dlc: u8,
    /// Timestamp counter at the start of the frame.
    #[bits(16)]
    pub txts: u16,
}

impl TxEventElementE1 {
    /// `event_type` of a frame that was sent in spite of cancellation.
    pub(crate) const DESPITE_CANCELLATION: u8 = 0b10;
}

/// Data length in bytes for a DLC (its low 4 bits). Classic frames carry at most 8 bytes, DLC 9..=15 still means 8
/// (ISO 11898-1); CAN FD maps 9..=15 to 12, 16, 20, 24, 32, 48, 64 (exact_units' `CanFdDlc`).
pub(crate) fn dlc_to_len(dlc: u8, format: FrameFormat) -> u8 {
    match format {
        FrameFormat::Classic => (dlc & 0x0F).min(8),
        FrameFormat::FD => CanFdDlc::formula(dlc & 0x0F).get(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dlc_lengths() {
        for dlc in 0..=8 {
            assert_eq!(dlc_to_len(dlc, FrameFormat::Classic), dlc);
            assert_eq!(dlc_to_len(dlc, FrameFormat::FD), dlc);
        }
        for dlc in 9..=15 {
            assert_eq!(dlc_to_len(dlc, FrameFormat::Classic), 8);
        }
        let fd: [u8; 7] = core::array::from_fn(|i| dlc_to_len(9 + i as u8, FrameFormat::FD));
        assert_eq!(fd, [12, 16, 20, 24, 32, 48, 64]);
    }

    /// Every byte as a DLC field: only the low 4 bits count; ISO 11898-1's table (RM0468 §61.4.1, Table 503).
    #[test]
    fn dlc_lengths_every_byte() {
        const FD: [u8; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];
        for raw in 0..=u8::MAX {
            let dlc = raw & 0x0F;
            assert_eq!(dlc_to_len(raw, FrameFormat::Classic), dlc.min(8), "{raw}");
            assert_eq!(dlc_to_len(raw, FrameFormat::FD), FD[dlc as usize], "{raw}");
        }
    }

    /// Bit positions from the Bosch M_CAN "Rx Buffer and FIFO Element" table.
    #[test]
    fn rx_element_layout() {
        let r0 = RxElementR0::from_bits(0xE000_0000 | (0x123 << 18));
        assert!(r0.esi());
        assert!(matches!(r0.xtd(), Xtd::TwentyNineBits));
        assert!(r0.rtr());
        assert_eq!(r0.id(), 0x123 << 18);

        let r1 = RxElementR1::from_bits(
            0x80 << 24 | 0x05 << 24 | 1 << 21 | 1 << 20 | 0xF << 16 | 0xBEEF,
        );
        assert!(r1.anmf());
        assert_eq!(r1.fidx(), 5);
        assert!(matches!(r1.fdf(), FrameFormat::FD));
        assert!(r1.brs());
        assert_eq!(r1.dlc(), 15);
        assert_eq!(r1.rxts(), 0xBEEF);
    }

    /// TX event element E1 (Bosch M_CAN "Tx Event FIFO Element").
    #[test]
    fn tx_event_element_layout() {
        let e1 = TxEventElementE1::new()
            .with_message_marker(0xAB)
            .with_event_type(TxEventElementE1::DESPITE_CANCELLATION)
            .with_edl(FrameFormat::FD)
            .with_brs(true)
            .with_dlc(9)
            .with_txts(0x1234);
        assert_eq!(
            e1.into_bits(),
            0xAB << 24 | 1 << 23 | 1 << 21 | 1 << 20 | 9 << 16 | 0x1234
        );
    }

    /// TX element T0/T1 (Bosch M_CAN "Tx Buffer Element").
    #[test]
    fn tx_element_layout() {
        let t0 = TxBufferElementT0::new()
            .with_esi(Esi::EsiTransmittedRecessive)
            .with_xtd(Xtd::ElevenBits)
            .with_rtr(Rtr::TransmitDataFrame)
            .with_id(0x7FF << 18);
        assert_eq!(t0.into_bits(), 0x8000_0000 | 0x7FF << 18);
        let t1 = TxBufferElementT1::new()
            .with_message_marker_low(0xAB)
            .with_efc(EventFIFOControl::StoreTxEvents)
            .with_fdf(FrameFormat::FD)
            .with_brs(BitRateSwitch::Switch)
            .with_dlc(9)
            .with_message_marker_high(0xCD);
        assert_eq!(
            t1.into_bits(),
            0xAB << 24 | 1 << 23 | 1 << 21 | 1 << 20 | 9 << 16 | 0xCD << 8
        );
    }
}
