//! Time-triggered CAN (TTCAN, ISO 11898-4) in the hardware of FDCAN1 on H7 (FEATURES.md M9).
//!
//! **Experimental**, behind the feature `ttcan`: it exists to find out what the hardware can do, and changes without
//! notice. What the reference manual says about it is in `docs/ttcan.md`.
//!
//! It covers one case: this node is the only potential time master, strictly time-triggered. It sends the reference
//! message that starts every basic cycle, and frames of its own in exclusive windows at fixed times after it.
//!
//! - The layout needs [dedicated TX buffers](crate::TxBufferIdx) and trigger memory
//!   ([allocate_triggers](crate::MessageRamBuilder::allocate_triggers)), and no TX FIFO.
//! - [FdCan::into_time_triggered] checks the [TtSetup] and starts, `into_config_mode` stops.
//! - A frame written with [write_tx_buffer_pend](FdCan::write_tx_buffer_pend) waits for the next window of its buffer.
//!   Don't write or cancel it from the trigger before that window until the window is over: the controller may be
//!   reading it (RM0468 Rev 3 p. 2551).
//!
//! Page numbers are those of RM0468 Rev 3.

use crate::config::NominalBitTiming;
use crate::fdcan::{Receive, Transmit};
use crate::message_ram_layout::MessageRamLayout;
use crate::pac::FDCAN_MSGRAM_ADDR;
use crate::pac::fdcan::regs::{Ttir, Ttmlm, Ttocf, Ttrmc, Turcf};
use crate::{ConfigMode, Error, FdCan, FdCanInstance, Id, TxBufferIdx};

/// Words of a trigger memory element (p. 2564).
const TRIGGER_WORDS: usize = 2;

/// Elements the driver adds behind the triggers of a setup: Tx_Ref_Trigger, Watch_Trigger and one End_of_List.
const ADDED_TRIGGERS: usize = 3;

/// How far error level 2 delays the reference message, in NTU. Page 2541 says 0x127, page 2548 says 127: this is the
/// longer one.
const REFERENCE_DELAY_MAX: Ntu = Ntu(0x127);

/// The controller follows the schedule of a [TtSetup]: see [FdCan::into_time_triggered].
///
/// It doesn't implement [Operating](crate::Operating): the manual doesn't say what sleep does to a schedule.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TimeTriggeredMode;
impl Transmit for TimeTriggeredMode {}
impl Receive for TimeTriggeredMode {}

/// Why a [TtSetup] was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TtSetupError {
    /// Only FDCAN1 has TTCAN, and the layout and its TX buffers must be of FDCAN1.
    WrongInstance,
    /// The registers can't hold this time unit, or it is shorter than 8 kernel clock periods.
    TimeUnitOutOfRange,
    /// In level 1 the time unit is the nominal bit time (p. 2535).
    TimeUnitNotBitTime,
    /// There is no TX FIFO in time-triggered operation (p. 2550).
    TxFifoInLayout,
    /// The trigger memory of the layout needs an element for each trigger and 3 more.
    TooManyTriggers,
    /// The time marks don't rise, or two triggers share a time mark in the same basic cycle.
    TriggersOutOfOrder,
    /// A time mark lies before the end of the longest possible reference message: it would never be reached (p. 2539).
    TriggerDuringReference,
    /// A time mark lies in the TX enable window of the transmission before it (p. 2543).
    TriggerInTxEnableWindow,
    /// A trigger repeats less often than once per matrix.
    CycleCodeOutsideMatrix,
    /// The layout has no such dedicated TX buffer.
    TxBufferNotInLayout,
    /// The watch trigger could be reached before a reference message that error level 2 delays.
    WatchTriggerTooEarly,
}

/// Why [FdCan::into_time_triggered] failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TtError {
    /// The setup was refused, no register was written.
    Setup(TtSetupError),
    /// The controller could not be started.
    Can(Error),
}

impl From<TtSetupError> for TtError {
    fn from(error: TtSetupError) -> Self {
        Self::Setup(error)
    }
}

impl From<Error> for TtError {
    fn from(error: Error) -> Self {
        Self::Can(error)
    }
}

/// A time in network time units (NTU), the unit of all times in the schedule. [TimeUnit] sets how long one is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Ntu(u16);

impl Ntu {
    /// `count` network time units.
    pub const fn new(count: u16) -> Self {
        Self(count)
    }

    /// The number of network time units.
    pub const fn get(self) -> u16 {
        self.0
    }
}

/// The length of a network time unit, as the time unit ratio NC / DC of kernel clock periods (p. 2535, 2610).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TimeUnit {
    /// NC, 0x1_0000..=0x1_FFFF.
    numerator: u32,
    /// DC, 1..=0x3FFF.
    denominator: u16,
}

impl TimeUnit {
    const NUMERATOR_MIN: u32 = 0x1_0000;
    const NUMERATOR_MAX: u32 = 0x1_FFFF;
    const DENOMINATOR_MAX: u16 = 0x3FFF;

    /// `units` time units last exactly `clock_periods` periods of the FDCAN kernel clock.
    ///
    /// Takes the largest values the registers hold, which the manual asks for (p. 2536). A unit has at least 8 clock
    /// periods: level 2 requires it, and level 1 has extra rules for shorter ones (p. 2610, 2611).
    pub const fn new(clock_periods: u32, units: u16) -> Result<Self, TtSetupError> {
        if units == 0 || clock_periods < 8 * units as u32 {
            return Err(TtSetupError::TimeUnitOutOfRange);
        }
        let by_numerator = Self::NUMERATOR_MAX / clock_periods;
        let by_denominator = (Self::DENOMINATOR_MAX / units) as u32;
        let scale = if by_numerator < by_denominator {
            by_numerator
        } else {
            by_denominator
        };
        let numerator = clock_periods * scale;
        if scale == 0 || numerator < Self::NUMERATOR_MIN {
            return Err(TtSetupError::TimeUnitOutOfRange);
        }
        Ok(Self {
            numerator,
            denominator: units * scale as u16,
        })
    }

    /// One nominal bit time, which level 1 requires.
    pub const fn nominal_bit(timing: &NominalBitTiming) -> Result<Self, TtSetupError> {
        Self::new(bit_clock_periods(timing), 1)
    }

    const fn is_nominal_bit(&self, timing: &NominalBitTiming) -> bool {
        self.numerator as u64 == self.denominator as u64 * bit_clock_periods(timing) as u64
    }

    /// TURCF with the local time stopped. NCH is hard wired to 1, NCL holds the low 16 bits of NC.
    fn turcf(&self) -> Turcf {
        let mut r = Turcf(0);
        r.set_ncl(self.numerator as u16);
        r.set_dc(self.denominator);
        r
    }
}

/// Kernel clock periods of a nominal bit, at most 512 * 385.
const fn bit_clock_periods(timing: &NominalBitTiming) -> u32 {
    timing.prescaler() as u32 * timing.quanta_per_bit() as u32
}

/// The TTCAN level (TTOCF.OM, p. 2608). It decides what the reference message holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TtLevel {
    /// 1 byte: the cycle count. The time unit is the nominal bit time.
    Level1,
    /// 4 bytes: the cycle count and the time of the master. The time unit is a fraction of the second.
    Level2,
}

impl TtLevel {
    const fn operation_mode(self) -> u8 {
        match self {
            Self::Level1 => 0b01,
            Self::Level2 => 0b10,
        }
    }

    /// Data bytes of the reference message without additional payload (p. 2549).
    const fn reference_bytes(self) -> u32 {
        match self {
            Self::Level1 => 1,
            Self::Level2 => 4,
        }
    }
}

/// Basic cycles in the system matrix (TTMLM.CCM): the numbers ISO 11898-4 allows (p. 2609).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum MatrixCycles {
    /// 1
    _1 = 1,
    /// 2
    _2 = 2,
    /// 4
    _4 = 4,
    /// 8
    _8 = 8,
    /// 16
    _16 = 16,
    /// 32
    _32 = 32,
    /// 64
    _64 = 64,
}

/// How long after its time mark a transmission may still start, 1 to 16 NTU (TTMLM.TXEW, p. 2538).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxEnableWindow(u8);

impl TxEnableWindow {
    /// The longest window, 16 NTU.
    pub const MAX: Self = Self(16);

    /// A window of `length`, `None` unless it is 1 to 16 NTU.
    pub const fn new(length: Ntu) -> Option<Self> {
        if length.0 >= 1 && length.0 <= Self::MAX.0 as u16 {
            Some(Self(length.0 as u8))
        } else {
            None
        }
    }
}

/// The basic cycles of the matrix a trigger is active in (CC, p. 2564).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CycleCode {
    /// A power of two, 1..=64.
    repeat: u8,
    /// Below `repeat`.
    first: u8,
}

impl CycleCode {
    /// Active in every basic cycle.
    pub const EVERY: Self = Self {
        repeat: 1,
        first: 0,
    };

    /// Active in the cycle `first` and every `repeat` cycles after it. `None` unless `repeat` is a power of two up to
    /// 64 and `first` is below it.
    pub const fn new(repeat: u8, first: u8) -> Option<Self> {
        if repeat.is_power_of_two() && repeat <= 64 && first < repeat {
            Some(Self { repeat, first })
        } else {
            None
        }
    }

    /// The highest set bit is the repeat factor, the bits below it are the first cycle.
    const fn bits(self) -> u32 {
        (self.repeat | self.first) as u32
    }

    /// Whether both are active in a common cycle.
    const fn overlaps(self, other: Self) -> bool {
        let repeat = if self.repeat < other.repeat {
            self.repeat
        } else {
            other.repeat
        };
        self.first % repeat == other.first % repeat
    }
}

/// What a [Trigger] does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TriggerKind {
    /// Starts an exclusive window of this buffer: sends its frame once if one is requested (Tx_Trigger_Single). A frame
    /// that failed stays requested and is sent in the next window (p. 2551).
    TransmitOnce(TxBufferIdx),
    /// Only marks the time (Time_Base_Trigger). One before a transmission sets when the controller reads the frame.
    TimeBase,
}

impl TriggerKind {
    /// TYPE (p. 2565).
    const fn code(self) -> u32 {
        match self {
            Self::TransmitOnce(_) => 0b0010,
            Self::TimeBase => 0b1001,
        }
    }
}

/// Something that happens at a fixed time in the basic cycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Trigger {
    /// The cycle time it happens at, counted from the start of the reference message.
    pub time_mark: Ntu,
    /// The basic cycles it happens in.
    pub cycles: CycleCode,
    /// What happens.
    pub kind: TriggerKind,
    /// Also sets [TtInterrupts::TRIGGER_TIME_MARK] (TMIN).
    pub sets_flag: bool,
}

impl Trigger {
    const TX_REF: u32 = 0b0000;
    const WATCH: u32 = 0b0110;
    const END_OF_LIST: u32 = 0b1010;

    /// The two words of the element (p. 2564): TM [31:16], CC [14:8], TMIN [5], TMEX [4] and TYPE [3:0], then FTYPE
    /// [23], MNR [22:16] and MSC [2:0]. MSC starts at 0 (p. 2550).
    const fn element(&self) -> [u32; TRIGGER_WORDS] {
        let message = match self.kind {
            TriggerKind::TransmitOnce(buffer) => buffer.idx as u32,
            TriggerKind::TimeBase => 0,
        };
        let t0 = (self.time_mark.0 as u32) << 16
            | self.cycles.bits() << 8
            | (self.sets_flag as u32) << 5
            | self.kind.code();
        [t0, message << 16]
    }

    /// An element of a type that ignores the cycle code and the message number.
    const fn control_element(time_mark: Ntu, code: u32) -> [u32; TRIGGER_WORDS] {
        [(time_mark.0 as u32) << 16 | code, 0]
    }

    const fn transmits(&self) -> bool {
        matches!(self.kind, TriggerKind::TransmitOnce(_))
    }
}

/// The schedule of the only potential time master of a network, strictly time-triggered.
///
/// The bit timing comes from the settings of the driver. A frame must fit between its time mark and the next frame on
/// the bus, of any node: the driver doesn't know the lengths and doesn't check it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TtSetup<'a> {
    /// The TTCAN level.
    pub level: TtLevel,
    /// The length of a network time unit.
    pub time_unit: TimeUnit,
    /// The identifier of the reference message. Its three lowest bits are the priority of this time master, all other
    /// bits mark a reference message, so no other frame may use an identifier that differs only there (p. 2534).
    pub reference_id: Id,
    /// Basic cycles in the matrix.
    pub cycles: MatrixCycles,
    /// How late a transmission may start.
    pub tx_enable_window: TxEnableWindow,
    /// The triggers of the matrix, sorted by time mark.
    pub triggers: &'a [Trigger],
    /// The cycle time the next reference message is requested at (Tx_Ref_Trigger). A basic cycle takes this time plus
    /// 1 NTU plus 1 bit time (p. 2539).
    pub reference_mark: Ntu,
    /// The cycle time without a new reference message that ends all traffic of this node (Watch_Trigger), at least
    /// 0x127 NTU and one reference message after `reference_mark`.
    pub watch_mark: Ntu,
}

impl TtSetup<'_> {
    /// Checks everything the driver can know.
    fn check(&self, layout: &MessageRamLayout, bit: &NominalBitTiming) -> Result<(), TtSetupError> {
        if layout.instance != Some(FdCanInstance::FdCan1) {
            return Err(TtSetupError::WrongInstance);
        }
        if layout.tx_fifo_or_queue_len != 0 {
            return Err(TtSetupError::TxFifoInLayout);
        }
        if self.level == TtLevel::Level1 && !self.time_unit.is_nominal_bit(bit) {
            return Err(TtSetupError::TimeUnitNotBitTime);
        }
        if self.triggers.len() + ADDED_TRIGGERS > layout.trigger_memory_len.into() {
            return Err(TtSetupError::TooManyTriggers);
        }
        let reference_length = self.reference_length_max(bit);
        let is_during_reference = |mark: Ntu| u64::from(mark.0) <= reference_length;
        for (index, trigger) in self.triggers.iter().enumerate() {
            if is_during_reference(trigger.time_mark) {
                return Err(TtSetupError::TriggerDuringReference);
            }
            self.check_trigger(trigger, layout)?;
            for later in self.triggers.iter().skip(index + 1) {
                self.check_order(
                    trigger,
                    later.time_mark,
                    trigger.cycles.overlaps(later.cycles),
                )?;
            }
            self.check_order(trigger, self.reference_mark, true)?;
        }
        if is_during_reference(self.reference_mark) {
            return Err(TtSetupError::TriggerDuringReference);
        }
        let watch_min =
            u64::from(self.reference_mark.0) + u64::from(REFERENCE_DELAY_MAX.0) + reference_length;
        if u64::from(self.watch_mark.0) <= watch_min {
            return Err(TtSetupError::WatchTriggerTooEarly);
        }
        Ok(())
    }

    fn check_trigger(
        &self,
        trigger: &Trigger,
        layout: &MessageRamLayout,
    ) -> Result<(), TtSetupError> {
        if trigger.cycles.repeat > self.cycles as u8 {
            return Err(TtSetupError::CycleCodeOutsideMatrix);
        }
        if let TriggerKind::TransmitOnce(buffer) = trigger.kind {
            if buffer.instance != FdCanInstance::FdCan1 {
                return Err(TtSetupError::WrongInstance);
            }
            if layout.tx_buffer_addr(buffer.idx).is_none() {
                return Err(TtSetupError::TxBufferNotInLayout);
            }
        }
        Ok(())
    }

    /// Checks the time mark `next` of an element behind `trigger`; `overlaps` if both are active in a common cycle.
    fn check_order(
        &self,
        trigger: &Trigger,
        next: Ntu,
        overlaps: bool,
    ) -> Result<(), TtSetupError> {
        if next < trigger.time_mark || (overlaps && next == trigger.time_mark) {
            return Err(TtSetupError::TriggersOutOfOrder);
        }
        let distance = next.0 - trigger.time_mark.0;
        if overlaps && trigger.transmits() && distance < self.tx_enable_window.0.into() {
            return Err(TtSetupError::TriggerInTxEnableWindow);
        }
        Ok(())
    }

    /// The longest reference message in NTU, rounded up: a classic data frame with every possible stuff bit, up to and
    /// including the intermission.
    fn reference_length_max(&self, bit: &NominalBitTiming) -> u64 {
        // SOF to CRC can be stuffed, the 13 bits after it can't.
        let stuffed = match self.reference_id {
            Id::Standard(_) => 34,
            Id::Extended(_) => 54,
        } + 8 * self.level.reference_bytes();
        let bits = stuffed + (stuffed - 1) / 4 + 13;
        let clock_periods = u64::from(bits) * u64::from(bit_clock_periods(bit));
        (clock_periods * u64::from(self.time_unit.denominator))
            .div_ceil(self.time_unit.numerator.into())
    }

    /// The Tx_Triggers in one matrix without the reference message (p. 2538). At most 64 triggers in 64 cycles, of
    /// which the reference message and the watch trigger take two: it fits the 12 bits.
    fn expected_transmissions(&self) -> u16 {
        self.triggers
            .iter()
            .filter(|trigger| trigger.transmits())
            .map(|trigger| u16::from(self.cycles as u8 / trigger.cycles.repeat))
            .sum()
    }

    /// Element `index` of the trigger memory. All unused ones are End_of_List (p. 2540).
    fn element(&self, index: usize) -> [u32; TRIGGER_WORDS] {
        if let Some(trigger) = self.triggers.get(index) {
            return trigger.element();
        }
        match index - self.triggers.len() {
            0 => Trigger::control_element(self.reference_mark, Trigger::TX_REF),
            1 => Trigger::control_element(self.watch_mark, Trigger::WATCH),
            _ => Trigger::control_element(Ntu(0), Trigger::END_OF_LIST),
        }
    }

    /// TTRMC (p. 2606). A standard identifier is in bits 28:18. No additional payload: TX buffer 0 is not used.
    fn ttrmc(&self) -> Ttrmc {
        let mut r = Ttrmc(0);
        match self.reference_id {
            Id::Standard(id) => r.set_rid(u32::from(id.as_raw()) << 18),
            Id::Extended(id) => {
                r.set_rid(id.as_raw());
                r.set_xtd(true);
            }
        }
        r
    }

    /// TTMLM (p. 2609). TXEW holds the length minus 1, CCM the number of the last cycle.
    fn ttmlm(&self) -> Ttmlm {
        let mut r = Ttmlm(0);
        r.set_ccm(self.cycles as u8 - 1);
        r.set_txew(self.tx_enable_window.0 - 1);
        r.set_entt(self.expected_transmissions());
        r
    }

    /// TTOCF (p. 2607): potential time master, strictly time-triggered, no reference trigger offset. The application
    /// watchdog is off (AWL = 0; 1 after reset).
    fn ttocf(&self) -> Ttocf {
        let mut r = Ttocf(0);
        r.set_tm(true);
        r.set_om(self.level.operation_mode());
        r
    }
}

/// Whether the node follows the schedule (TTOST.SYS).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SyncState {
    /// Out of synchronization: only the reference message is sent.
    Off,
    /// One reference message was seen.
    Synchronizing,
    /// The schedule waits in a gap, which strictly time-triggered operation doesn't have.
    InGap,
    /// Synchronized: frames are sent in their windows.
    InSchedule,
}

/// The part the node has in the network (TTOST.MS).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MasterState {
    /// None yet.
    Off,
    /// It follows the reference messages of others.
    Slave,
    /// A potential time master, and another node sent the last reference message.
    Backup,
    /// It sent the last reference message.
    Current,
}

/// How severe the errors in the schedule are (TTOST.EL, p. 2548).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ErrorLevel {
    /// S0: no error.
    None,
    /// S1: a warning only.
    Warning,
    /// S2: only reference messages are sent.
    Error,
    /// S3: nothing is sent, not even an acknowledge, until the node is stopped and started again.
    Severe,
}

/// The state of the schedule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TtStatus {
    /// Whether the node follows the schedule.
    pub sync: SyncState,
    /// The part it has in the network.
    pub master: MasterState,
    /// How severe the errors are.
    pub error: ErrorLevel,
}

impl TtStatus {
    const fn from_bits(sys: u8, ms: u8, el: u8) -> Self {
        Self {
            sync: match sys & 0b11 {
                0b00 => SyncState::Off,
                0b01 => SyncState::Synchronizing,
                0b10 => SyncState::InGap,
                _ => SyncState::InSchedule,
            },
            master: match ms & 0b11 {
                0b00 => MasterState::Off,
                0b01 => MasterState::Slave,
                0b10 => MasterState::Backup,
                _ => MasterState::Current,
            },
            error: match el & 0b11 {
                0b00 => ErrorLevel::None,
                0b01 => ErrorLevel::Warning,
                0b10 => ErrorLevel::Error,
                _ => ErrorLevel::Severe,
            },
        }
    }
}

/// A set of TT interrupt flags (TTIR, p. 2615). The driver doesn't enable their interrupts, it only reads the flags.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TtInterrupts(u32);

impl TtInterrupts {
    /// SBC: a basic cycle started.
    pub const START_OF_BASIC_CYCLE: Self = Self(1 << 0);
    /// SMC: a matrix cycle started.
    pub const START_OF_MATRIX_CYCLE: Self = Self(1 << 1);
    /// CSM: the master state or the synchronization state changed.
    pub const CHANGE_OF_SYNC_MODE: Self = Self(1 << 2);
    /// SOG: a reference message announced a gap.
    pub const START_OF_GAP: Self = Self(1 << 3);
    /// RTMI: the time in the time mark register was reached.
    pub const REGISTER_TIME_MARK: Self = Self(1 << 4);
    /// TTMI: a trigger with [Trigger::sets_flag] became active.
    pub const TRIGGER_TIME_MARK: Self = Self(1 << 5);
    /// SWE: an edge at the stop watch input.
    pub const STOP_WATCH: Self = Self(1 << 6);
    /// GTW: the global time wrapped around.
    pub const GLOBAL_TIME_WRAP: Self = Self(1 << 7);
    /// GTD: the global time jumped.
    pub const GLOBAL_TIME_DISCONTINUITY: Self = Self(1 << 8);
    /// GTE: the clock deviates more from that of the master than allowed.
    pub const GLOBAL_TIME_ERROR: Self = Self(1 << 9);
    /// TXU: fewer transmit triggers than expected in a matrix cycle.
    pub const TX_COUNT_UNDERFLOW: Self = Self(1 << 10);
    /// TXO: more transmit triggers than expected in a matrix cycle.
    pub const TX_COUNT_OVERFLOW: Self = Self(1 << 11);
    /// SE1: scheduling error 1, a warning.
    pub const SCHEDULING_ERROR_1: Self = Self(1 << 12);
    /// SE2: scheduling error 2, a trigger failed 7 times more often than it succeeded.
    pub const SCHEDULING_ERROR_2: Self = Self(1 << 13);
    /// ELC: the error level changed.
    pub const ERROR_LEVEL_CHANGED: Self = Self(1 << 14);
    /// IWTG: no reference message within the longest cycle time after the start. Taking the flag starts anew.
    pub const INITIALIZATION_WATCH_TRIGGER: Self = Self(1 << 15);
    /// WT: a reference message is missing.
    pub const WATCH_TRIGGER: Self = Self(1 << 16);
    /// AW: the application watchdog was not served.
    pub const APPLICATION_WATCHDOG: Self = Self(1 << 17);
    /// CER: an error in the trigger list.
    pub const CONFIGURATION_ERROR: Self = Self(1 << 18);

    /// Whether every flag of `other` is in the set.
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }

    /// The flags as TTIR has them.
    pub const fn bits(self) -> u32 {
        self.0
    }
}

impl FdCan<ConfigMode> {
    /// Starts the schedule of `setup` (FEATURES.md M9). Only FDCAN1 can do it.
    ///
    /// The first reference message follows one basic cycle later. It repeats until a node acknowledges it; after the
    /// longest cycle time, 65535 NTU, the controller gives up and sets [TtInterrupts::INITIALIZATION_WATCH_TRIGGER],
    /// and taking that flag starts the attempts again (p. 2543, 2544). Frames go out from the second reference message on.
    ///
    /// Automatic retransmission can stay on: a frame that failed in an exclusive window waits for its next one.
    pub fn into_time_triggered(
        mut self,
        setup: &TtSetup,
    ) -> Result<FdCan<TimeTriggeredMode>, (TtError, Self)> {
        match self.start_schedule(setup) {
            Ok(()) => Ok(self.into_mode()),
            Err(e) => Err((e, self)),
        }
    }

    fn start_schedule(&mut self, setup: &TtSetup) -> Result<(), TtError> {
        if self.instance != FdCanInstance::FdCan1 {
            return Err(TtSetupError::WrongInstance.into());
        }
        setup.check(&self.config.layout, &self.config.nbtr)?;
        self.set_normal_operations(true);
        self.apply_config(self.config)?;
        self.write_triggers(setup);
        self.start_local_time(setup.time_unit)?;
        self.can.ttrmc().write_value(setup.ttrmc());
        self.can.ttmlm().write_value(setup.ttmlm());
        // flags of an earlier run
        self.can.ttir().write_value(Ttir(u32::MAX));
        // The operation mode is the last step of the setup (p. 2537).
        self.can.ttocf().write_value(setup.ttocf());
        if let Err(e) = self.clear_init() {
            // Back to event-driven operation. If that fails too, the first error says more.
            if self.enter_init_mode().is_ok() {
                self.leave_schedule();
            }
            return Err(e.into());
        }
        Ok(())
    }

    /// Fills the whole trigger memory. It may only be written with INIT set (p. 2565).
    fn write_triggers(&mut self, setup: &TtSetup) {
        let layout = &self.config.layout;
        for index in 0..usize::from(layout.trigger_memory_len) {
            let offset = usize::from(layout.trigger_memory_addr) + index * TRIGGER_WORDS;
            for (word, value) in setup.element(index).into_iter().enumerate() {
                // SAFETY: `set_layout` took a layout of this instance, whose sections lie in the message RAM.
                unsafe { FDCAN_MSGRAM_ADDR.add(offset + word).write_volatile(value) };
            }
        }
    }

    /// Sets the time unit and starts the local time. TURCF is locked while the local time runs, also for the time a
    /// stop takes to reach the CAN clock domain (p. 2610).
    fn start_local_time(&mut self, unit: TimeUnit) -> Result<(), Error> {
        let turcf = self.can.turcf();
        turcf.modify(|w| w.set_elt(false));
        crate::util::checked_wait(|| turcf.read().elt(), self.config.timeout_iterations_short)?;
        let mut value = unit.turcf();
        turcf.write_value(value);
        value.set_elt(true);
        turcf.write_value(value);
        Ok(())
    }
}

impl<M> FdCan<M> {
    /// Event-driven operation again. Needs CCE.
    fn leave_schedule(&mut self) {
        self.can.ttocf().modify(|w| w.set_om(0b00));
    }
}

impl FdCan<TimeTriggeredMode> {
    /// Stops the schedule and leaves for Config mode, also from [ErrorLevel::Severe].
    ///
    /// A frame on the bus is finished first, requested ones are dropped. On an error the node may still stop later:
    /// call it again.
    pub fn into_config_mode(mut self) -> Result<FdCan<ConfigMode>, (Error, Self)> {
        self.pause_bus_off_recovery();
        self.request_init(true);
        if let Err(e) = self.wait_init(true) {
            return Err((e, self));
        }
        self.unlock_config();
        self.clear_mode_bits();
        self.leave_schedule();
        Ok(self.into_mode())
    }

    /// The state of the schedule (TTOST).
    pub fn tt_status(&self) -> TtStatus {
        let status = self.can.ttost().read();
        TtStatus::from_bits(status.sys(), status.ms(), status.el())
    }

    /// The number of the basic cycle in the matrix (TTCTC.CC).
    pub fn tt_cycle_count(&self) -> u8 {
        self.can.ttctc().read().cc()
    }

    /// The time since the start of the last valid reference message (TTCTC.CT).
    ///
    /// It counts from the sample point of the start of frame bit, and goes on counting until the next reference message
    /// is complete (p. 2539).
    pub fn tt_cycle_time(&self) -> Ntu {
        Ntu(self.can.ttctc().read().ct())
    }

    /// The time between the starts of the last two valid reference messages (TTCSM). It is updated together with
    /// [TtInterrupts::START_OF_BASIC_CYCLE].
    pub fn tt_cycle_sync_mark(&self) -> Ntu {
        Ntu(self.can.ttcsm().read().csm())
    }

    /// Reads the TT interrupt flags and clears those that were set.
    pub fn take_tt_interrupts(&mut self) -> TtInterrupts {
        let flags = self.can.ttir().read();
        self.can.ttir().write_value(flags);
        TtInterrupts(flags.0)
    }

    /// The message status count (MSC) of trigger `index` of the setup, 0 to 7: one up for each window the frame failed
    /// in, one down for each success (p. 2551). `None` if the layout has no such trigger.
    pub fn tt_message_status_count(&self, index: u8) -> Option<u8> {
        let layout = &self.config.layout;
        if index >= layout.trigger_memory_len {
            return None;
        }
        let offset = usize::from(layout.trigger_memory_addr) + usize::from(index) * TRIGGER_WORDS;
        // SAFETY: the element is one of this instance's layout, which lies in the message RAM.
        let t1 = unsafe { FDCAN_MSGRAM_ADDR.add(offset + 1).read_volatile() };
        Some((t1 & 0b111) as u8)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::message_ram_builder::message_ram_builder;
    use crate::{DataFieldSize, ExtendedId, StandardId};

    /// 1 Mbit/s at 64 MHz.
    fn bit() -> NominalBitTiming {
        NominalBitTiming::new(1, 52, 11, 11).unwrap()
    }

    /// A layout of FDCAN1 with two dedicated TX buffers, a TX FIFO of `fifo` elements and `triggers` trigger elements.
    fn layout(fifo: u8, triggers: u8) -> (MessageRamLayout, TxBufferIdx) {
        let builder = message_ram_builder()
            .allocate_11bit_filters(0)
            .and_then(|b| b.allocate_29bit_filters(0))
            .and_then(|b| b.allocate_rx_fifo0_buffers(1, DataFieldSize::_8Bytes))
            .and_then(|b| b.allocate_rx_fifo1_buffers(0, DataFieldSize::_8Bytes))
            .and_then(|b| b.skip_dedicated_buffers().allocate_tx_event_fifo_buffers(1))
            .map(|b| b.tx_buffer_element_size(DataFieldSize::_8Bytes))
            .unwrap();
        let (_, builder) = builder.allocate_dedicated_tx_buffer().unwrap();
        let (buffer, builder) = builder.allocate_dedicated_tx_buffer().unwrap();
        let builder = builder.allocate_fifo_or_queue(fifo).unwrap();
        (builder.allocate_triggers(triggers).unwrap().0, buffer)
    }

    fn trigger(time_mark: u16, kind: TriggerKind) -> Trigger {
        Trigger {
            time_mark: Ntu::new(time_mark),
            cycles: CycleCode::EVERY,
            kind,
            sets_flag: false,
        }
    }

    fn setup(triggers: &[Trigger]) -> TtSetup<'_> {
        TtSetup {
            level: TtLevel::Level2,
            time_unit: TimeUnit::new(64, 1).unwrap(),
            reference_id: Id::Standard(StandardId::new(0x080).unwrap()),
            cycles: MatrixCycles::_1,
            tx_enable_window: TxEnableWindow::MAX,
            triggers,
            reference_mark: Ntu::new(4998),
            watch_mark: Ntu::new(7500),
        }
    }

    /// Checks `setup` against a layout with room for 8 trigger elements.
    fn check(setup: &TtSetup) -> Result<(), TtSetupError> {
        setup.check(&layout(0, 8).0, &bit())
    }

    /// RM0468 Rev 3 Table 511, all the integer ratios and 32.5.
    #[test]
    fn time_unit_ratios_of_the_manual() {
        let cases = [
            (8, 1, 0x1FFF8, 0x3FFF),
            (10, 1, 0x1FFFE, 0x3333),
            (24, 1, 0x1FFF8, 0x1555),
            (50, 1, 0x1FFEA, 0x0A3D),
            (510, 1, 0x1FFFE, 0x0101),
            (125_000, 1, 0x1E848, 0x0001),
            (65, 2, 0x1FFE0, 0x0FC0),
        ];
        for (clock_periods, units, numerator, denominator) in cases {
            let unit = TimeUnit::new(clock_periods, units).unwrap();
            assert_eq!((unit.numerator, unit.denominator), (numerator, denominator));
        }
    }

    #[test]
    fn time_units_out_of_range() {
        let refused = Err(TtSetupError::TimeUnitOutOfRange);
        assert_eq!(TimeUnit::new(64, 0), refused);
        assert_eq!(TimeUnit::new(0, 1), refused);
        assert_eq!(TimeUnit::new(7, 1), refused);
        assert_eq!(TimeUnit::new(0x2_0000, 1), refused);
        // the denominator holds no more
        assert_eq!(TimeUnit::new(0x2_0000, 0x4000), refused);
        assert!(TimeUnit::new(0x1_FFFF, 1).is_ok());
    }

    /// TURCF: ELT [31], DC [29:16], NCL [15:0] (p. 2610).
    #[test]
    fn time_unit_register() {
        let unit = TimeUnit::new(50, 1).unwrap();
        assert_eq!(unit.turcf().0, 0x0A3D << 16 | 0xFFEA);
    }

    /// Tables 525 and 526 (p. 2564).
    #[test]
    fn trigger_element_layout() {
        let (_, buffer) = layout(0, 8);
        assert_eq!(buffer.idx, 1);
        let transmit = Trigger {
            time_mark: Ntu::new(0xABCD),
            // the example of p. 2541: repeat factor 16, first cycle 3
            cycles: CycleCode::new(16, 3).unwrap(),
            kind: TriggerKind::TransmitOnce(buffer),
            sets_flag: true,
        };
        let t0: u32 = 0xABCD << 16 | 0b001_0011 << 8 | 1 << 5 | 0b0010;
        assert_eq!(transmit.element(), [t0, 1 << 16]);

        let time_base = trigger(500, TriggerKind::TimeBase);
        assert_eq!(time_base.element(), [500 << 16 | 1 << 8 | 0b1001, 0]);
        // the highest values reach the ends of their fields
        let last = Trigger {
            time_mark: Ntu::new(0xFFFF),
            cycles: CycleCode::new(64, 63).unwrap(),
            kind: TriggerKind::TransmitOnce(TxBufferIdx {
                instance: FdCanInstance::FdCan1,
                idx: 31,
            }),
            sets_flag: false,
        };
        assert_eq!(last.element(), [0xFFFF_7F02, 31 << 16]);
    }

    /// The triggers, then Tx_Ref_Trigger (0000), Watch_Trigger (0110) and End_of_List (1010) in all other elements.
    #[test]
    fn trigger_list_is_complete() {
        let (_, buffer) = layout(0, 8);
        let triggers = [trigger(1000, TriggerKind::TransmitOnce(buffer))];
        let setup = setup(&triggers);
        assert_eq!(setup.element(0), triggers[0].element());
        assert_eq!(setup.element(1), [4998 << 16, 0]);
        assert_eq!(setup.element(2), [7500 << 16 | 0b0110, 0]);
        for index in 3..64 {
            assert_eq!(setup.element(index), [0b1010, 0]);
        }
    }

    #[test]
    fn cycle_codes() {
        // Table 526: 1 is "every cycle", the highest set bit is the repeat factor.
        assert_eq!(CycleCode::EVERY.bits(), 1);
        assert_eq!(CycleCode::new(2, 1).unwrap().bits(), 0b11);
        for (repeat, first) in [(0, 0), (3, 0), (128, 0), (4, 4)] {
            assert_eq!(CycleCode::new(repeat, first), None);
        }
        let code = |repeat, first| CycleCode::new(repeat, first).unwrap();
        for (a, b) in [((2, 0), (4, 1)), ((4, 3), (64, 63)), ((8, 5), (1, 0))] {
            let (a, b) = (code(a.0, a.1), code(b.0, b.1));
            let common = (0..64).any(|c| c % a.repeat == a.first && c % b.repeat == b.first);
            assert_eq!(a.overlaps(b), common);
            assert_eq!(b.overlaps(a), common);
        }
    }

    /// TTRMC, TTMLM and TTOCF (p. 2606 to 2609).
    #[test]
    fn setup_registers() {
        let (_, buffer) = layout(0, 8);
        let send = |time_mark, repeat| Trigger {
            cycles: CycleCode::new(repeat, 0).unwrap(),
            ..trigger(time_mark, TriggerKind::TransmitOnce(buffer))
        };
        let triggers = [
            trigger(500, TriggerKind::TimeBase),
            send(1000, 1),
            send(2000, 4),
        ];
        let mut setup = setup(&triggers);
        setup.cycles = MatrixCycles::_8;
        // 8 + 2 transmissions, 16 NTU, last cycle 7
        assert_eq!(setup.ttmlm().0, 10 << 16 | 15 << 8 | 7);
        assert_eq!(setup.ttocf().0, 1 << 4 | 0b10);
        assert_eq!(setup.ttrmc().0, 0x080 << 18);

        setup.level = TtLevel::Level1;
        setup.reference_id = Id::Extended(ExtendedId::new(0x1234_5678).unwrap());
        assert_eq!(setup.ttocf().0, 1 << 4 | 0b01);
        assert_eq!(setup.ttrmc().0, 1 << 30 | 0x1234_5678);
    }

    #[test]
    fn valid_setups() {
        let (_, buffer) = layout(0, 8);
        let send = TriggerKind::TransmitOnce(buffer);
        assert_eq!(check(&setup(&[])), Ok(()));
        // the first mark after the TX enable window is free
        let triggers = [trigger(1000, send), trigger(1016, TriggerKind::TimeBase)];
        assert_eq!(check(&setup(&triggers)), Ok(()));
        // two triggers of different cycles share a time mark
        let mut triggers = [trigger(1000, send); 2];
        triggers[0].cycles = CycleCode::new(2, 0).unwrap();
        triggers[1].cycles = CycleCode::new(2, 1).unwrap();
        let mut shared = setup(&triggers);
        shared.cycles = MatrixCycles::_2;
        assert_eq!(check(&shared), Ok(()));

        let mut level_1 = setup(&[]);
        level_1.level = TtLevel::Level1;
        level_1.time_unit = TimeUnit::nominal_bit(&bit()).unwrap();
        assert_eq!(check(&level_1), Ok(()));
    }

    /// Before any register is written: `can` comes back as it was.
    #[test]
    fn other_instances_are_refused() {
        let mut regs = [0u32; 0x400 / 4];
        // SAFETY: the block covers every FDCAN register and outlives `can`.
        let registers = unsafe { crate::pac::fdcan::Fdcan::from_ptr(regs.as_mut_ptr().cast()) };
        let can = FdCan::<ConfigMode> {
            can: registers,
            instance: FdCanInstance::FdCan2,
            config: crate::config::FdCanConfig::default(),
            _mode: core::marker::PhantomData,
        };
        let refused = can.into_time_triggered(&setup(&[])).map(|_| ());
        let error = refused.map_err(|(e, _)| e);
        assert_eq!(error, Err(TtSetupError::WrongInstance.into()));
        assert_eq!(regs, [0; 0x400 / 4]);
    }

    #[test]
    fn invalid_layouts_are_refused() {
        let (_, buffer) = layout(0, 8);
        let triggers = [trigger(1000, TriggerKind::TransmitOnce(buffer))];
        let setup = setup(&triggers);
        let check = |layout: MessageRamLayout| setup.check(&layout, &bit());
        assert_eq!(check(layout(0, 4).0), Ok(()));
        assert_eq!(check(layout(0, 3).0), Err(TtSetupError::TooManyTriggers));
        assert_eq!(check(layout(1, 4).0), Err(TtSetupError::TxFifoInLayout));
        let empty = MessageRamLayout::default();
        assert_eq!(check(empty), Err(TtSetupError::WrongInstance));
    }

    #[test]
    fn invalid_triggers_are_refused() {
        let (_, buffer) = layout(0, 8);
        let send = TriggerKind::TransmitOnce(buffer);
        let refused = |triggers: &[Trigger]| check(&setup(triggers)).unwrap_err();
        let time_base = |mark| trigger(mark, TriggerKind::TimeBase);

        let order = TtSetupError::TriggersOutOfOrder;
        assert_eq!(refused(&[time_base(1000), time_base(999)]), order);
        assert_eq!(refused(&[time_base(1000), time_base(1000)]), order);
        assert_eq!(refused(&[time_base(4998)]), order);

        let window = TtSetupError::TriggerInTxEnableWindow;
        assert_eq!(refused(&[trigger(1000, send), time_base(1015)]), window);
        assert_eq!(refused(&[trigger(4990, send)]), window);

        // The longest classic frame with 4 bytes: 34 + 32 bits, 16 stuff bits and 13 more, at 1 µs each.
        let during = TtSetupError::TriggerDuringReference;
        assert_eq!(refused(&[time_base(95)]), during);
        assert_eq!(check(&setup(&[time_base(96)])), Ok(()));

        let mut rare = trigger(1000, send);
        rare.cycles = CycleCode::new(2, 0).unwrap();
        assert_eq!(refused(&[rare]), TtSetupError::CycleCodeOutsideMatrix);

        let other = |instance, idx| TriggerKind::TransmitOnce(TxBufferIdx { instance, idx });
        let missing = other(FdCanInstance::FdCan1, 2);
        assert_eq!(
            refused(&[trigger(1000, missing)]),
            TtSetupError::TxBufferNotInLayout
        );
        let foreign = other(FdCanInstance::FdCan2, 0);
        assert_eq!(
            refused(&[trigger(1000, foreign)]),
            TtSetupError::WrongInstance
        );
    }

    #[test]
    fn invalid_times_are_refused() {
        let mut level_1 = setup(&[]);
        level_1.level = TtLevel::Level1;
        level_1.time_unit = TimeUnit::new(128, 1).unwrap();
        assert_eq!(check(&level_1), Err(TtSetupError::TimeUnitNotBitTime));

        let mut short = setup(&[]);
        short.reference_mark = Ntu::new(95);
        assert_eq!(check(&short), Err(TtSetupError::TriggerDuringReference));

        // 4998 + 0x127 + 95
        let mut early = setup(&[]);
        early.watch_mark = Ntu::new(5388);
        assert_eq!(check(&early), Err(TtSetupError::WatchTriggerTooEarly));
        early.watch_mark = Ntu::new(5389);
        assert_eq!(check(&early), Ok(()));
    }

    /// A longer bit takes the reference message over more time units, a longer unit over fewer.
    #[test]
    fn reference_length_follows_bit_time_and_unit() {
        let slow = NominalBitTiming::new(2, 52, 11, 11).unwrap();
        let mut setup = setup(&[]);
        assert_eq!(setup.reference_length_max(&bit()), 95);
        assert_eq!(setup.reference_length_max(&slow), 190);
        setup.time_unit = TimeUnit::new(128, 1).unwrap();
        assert_eq!(setup.reference_length_max(&bit()), 48);
    }

    #[test]
    fn tx_enable_window_range() {
        assert_eq!(TxEnableWindow::new(Ntu::new(0)), None);
        assert_eq!(TxEnableWindow::new(Ntu::new(17)), None);
        assert_eq!(TxEnableWindow::new(Ntu::new(16)), Some(TxEnableWindow::MAX));
        let mut setup = setup(&[]);
        setup.tx_enable_window = TxEnableWindow::new(Ntu::new(1)).unwrap();
        assert_eq!(setup.ttmlm().txew(), 0);
    }

    /// TTOST: SYS [5:4], MS [3:2], EL [1:0] (p. 2620).
    #[test]
    fn status_from_register() {
        let status = |bits| {
            let r = crate::pac::fdcan::regs::Ttost(bits);
            TtStatus::from_bits(r.sys(), r.ms(), r.el())
        };
        assert_eq!(
            status(0b11_11_00),
            TtStatus {
                sync: SyncState::InSchedule,
                master: MasterState::Current,
                error: ErrorLevel::None,
            }
        );
        assert_eq!(
            status(0b01_10_11),
            TtStatus {
                sync: SyncState::Synchronizing,
                master: MasterState::Backup,
                error: ErrorLevel::Severe,
            }
        );
    }

    /// The flags are where the generated register has them.
    #[test]
    fn interrupt_flags_match_the_register() {
        let flags = |set: fn(&mut Ttir)| {
            let mut r = Ttir(0);
            set(&mut r);
            TtInterrupts(r.0)
        };
        assert_eq!(
            flags(|r| r.set_sbc(true)),
            TtInterrupts::START_OF_BASIC_CYCLE
        );
        assert_eq!(flags(|r| r.set_ttmi(true)), TtInterrupts::TRIGGER_TIME_MARK);
        assert_eq!(
            flags(|r| r.set_elc(true)),
            TtInterrupts::ERROR_LEVEL_CHANGED
        );
        assert_eq!(flags(|r| r.set_wt(true)), TtInterrupts::WATCH_TRIGGER);
        assert_eq!(
            flags(|r| r.set_cer(true)),
            TtInterrupts::CONFIGURATION_ERROR
        );
    }
}
