#![no_std]

pub mod config;
#[cfg(feature = "h7")]
pub mod message_ram_builder;

pub mod fdcan;
pub mod filter;
pub mod pac;
pub mod util;

#[cfg(feature = "asynchronous")]
pub mod asynchronous;
#[cfg(feature = "embassy")]
pub mod embassy;
pub mod id;
pub mod interrupt;
mod message_ram_layout;
#[cfg(feature = "h7")]
pub mod rx_buffer;
pub mod status;
pub mod timestamp;
pub mod tx_event;
pub mod tx_rx;

#[cfg(all(feature = "asynchronous", feature = "h7"))]
pub use asynchronous::RxBufferReceiver;
#[cfg(feature = "asynchronous")]
pub use asynchronous::RxFifoReceiver;
pub use config::{BitTimingError, DataBitTiming, NominalBitTiming, TransceiverDelayCompensation};
pub use fdcan::{
    BusMonitoringMode, ConfigMode, Error, ExternalLoopbackMode, FdCan, FdCanInstance,
    FdCanInstances, InternalLoopbackMode, NormalOperationMode, Operating, PoweredDownMode,
    RestrictedOperationMode, TestMode, TxPinControl,
};
pub use filter::{ExtendedFilter, FilterAction, FilterMatch, StandardFilter};
pub use id::{ExtendedId, Id, StandardId};
pub use interrupt::{InterruptLine, Interrupts, on_interrupt};
#[cfg(feature = "h7")]
pub use message_ram_builder::{MessageRamBuilder, MessageRamBuilderError, RamBuilderInitialState};
pub use message_ram_layout::RxFifo;
pub use message_ram_layout::TxBufferIdx;
#[cfg(feature = "h7")]
pub use message_ram_layout::{DataFieldSize, MessageRamLayout};
pub use status::{
    Activity, ErrorCounters, ErrorState, LastErrorCode, ProtocolStatus, StatusReader,
};
pub use timestamp::TimestampExtender;
pub use tx_event::{TxEvent, TxEventReader};
pub use tx_rx::{RxFrameHeader, TxFrameHeader};

#[cfg(feature = "rcc")]
// we must wait two peripheral clock cycles before the clock is active
// http://efton.sk/STM32/gotcha/g183.html
const CLOCK_DOMAIN_SYNCHRONIZATION_DELAY: u32 = 100;
