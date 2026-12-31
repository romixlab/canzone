#![no_std]

#[cfg(not(any(feature = "h7", feature = "g0", feature = "g4", feature = "l5")))]
compile_error!("canzone needs the chip family: enable one of the features `h7`, `g0` or `g4`");
#[cfg(any(
    all(feature = "h7", any(feature = "g0", feature = "g4", feature = "l5")),
    all(feature = "g0", any(feature = "g4", feature = "l5")),
    all(feature = "g4", feature = "l5"),
))]
compile_error!(
    "canzone supports one chip family per build: enable only one of `h7`, `g0`, `g4` and `l5`"
);
#[cfg(feature = "l5")]
compile_error!("canzone does not support STM32L5 yet (FEATURES.md P4): use `h7`, `g0` or `g4`");
#[cfg(all(feature = "ttcan", not(feature = "h7")))]
compile_error!("the feature `ttcan` needs `h7`: no other supported chip has TTCAN hardware");

pub mod armed_tx;
mod atomic;
pub mod bit_timing;
pub mod config;
#[cfg(feature = "h7")]
pub mod message_ram_builder;

pub mod fdcan;
pub mod filter;
pub mod high_priority;
pub mod pac;
pub mod util;

#[cfg(feature = "asynchronous")]
pub mod asynchronous;
#[cfg(feature = "embassy")]
pub mod embassy;
pub mod id;
pub mod interrupt;
mod message_ram_layout;
pub mod power;
pub mod prepared_tx;
#[cfg(feature = "h7")]
pub mod ram_errors;
#[cfg(feature = "h7")]
pub mod rx_buffer;
pub mod rx_fifo_config;
pub mod stats;
pub mod status;
#[cfg(test)]
mod test_lock;
pub mod timestamp;
#[cfg(all(feature = "ttcan", feature = "h7"))]
pub mod ttcan;
#[cfg(feature = "tx-outcomes")]
pub mod tx_completion;
#[cfg(not(feature = "tx-outcomes"))]
#[path = "tx_untracked.rs"]
pub mod tx_completion;
pub mod tx_event;
pub mod tx_queue_time;
pub mod tx_rx;

pub use armed_tx::ArmedTx;
#[cfg(all(feature = "asynchronous", feature = "h7"))]
pub use asynchronous::RxBufferReceiver;
#[cfg(feature = "asynchronous")]
pub use asynchronous::RxFifoReceiver;
pub use bit_timing::{
    BitRate, BitTimingCalculator, BitTimingTarget, BitTimingTolerance, DelayCompensation,
    FdBitTiming,
};
pub use config::{BitTimingError, DataBitTiming, NominalBitTiming, TransceiverDelayCompensation};
pub use fdcan::{
    BusMonitoringMode, ConfigMode, Error, ExternalLoopbackMode, FdCan, FdCanInstance,
    FdCanInstances, InternalLoopbackMode, NormalOperationMode, Operating, PoweredDownMode,
    RestrictedOperationMode, TestMode, TxPinControl,
};
pub use filter::{ExtendedFilter, FilterAction, FilterMatch, StandardFilter};
pub use high_priority::{HighPriorityMessage, HighPriorityStorage};
pub use id::{ExtendedId, Id, StandardId};
pub use interrupt::{InterruptLine, Interrupts, on_interrupt};
#[cfg(feature = "h7")]
pub use message_ram_builder::{MessageRamBuilder, MessageRamBuilderError, RamBuilderInitialState};
pub use message_ram_layout::RxFifo;
pub use message_ram_layout::TxBufferIdx;
#[cfg(feature = "h7")]
pub use message_ram_layout::{DataFieldSize, MessageRamLayout};
pub use power::SleepMode;
pub use prepared_tx::PreparedTx;
#[cfg(feature = "h7")]
pub use ram_errors::{RamError, RamErrorKind};
pub use rx_fifo_config::{RxFifoConfig, RxFifoMode};
#[cfg(feature = "stats")]
pub use stats::CanEvent;
pub use status::{
    Activity, BusOffState, ErrorCounters, ErrorState, LastErrorCode, ProtocolStatus, StatusReader,
};
pub use timestamp::TimestampExtender;
#[cfg(feature = "tx-outcomes")]
pub use tx_completion::TxOutcome;
pub use tx_completion::{TxPending, TxRequest};
pub use tx_event::{TxEvent, TxEventReader};
pub use tx_queue_time::TxQueueTimes;
pub use tx_rx::{RxFrameHeader, TxFrameHeader};

#[cfg(feature = "rcc")]
// we must wait two peripheral clock cycles before the clock is active
// http://efton.sk/STM32/gotcha/g183.html
const CLOCK_DOMAIN_SYNCHRONIZATION_DELAY: u32 = 100;

/// Compiles the examples of the README.
#[cfg(all(doctest, feature = "h7"))]
#[doc = include_str!("../README.md")]
struct Readme;
