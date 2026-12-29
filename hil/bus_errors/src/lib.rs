//! Checks of the error counters, the protocol status and the bus-off recovery on one instance (FEATURES.md E1, E2, E3),
//! run by the HIL crate of each board.
//!
//! Errors are provoked in internal loopback, so the bus is never driven: FD frames with bit rate switching and a wrong
//! transceiver delay compensation offset. The core then checks every data phase bit against one received a few bits
//! later; with alternating 0x00 / 0xFF bytes that is a bit error (DLEC, PED) in every frame. Internal loopback ignores
//! missing ACKs, so the ACK error exception doesn't cap the transmit error counter: each attempt adds 8, the node goes
//! error warning (96), error passive (128) and bus-off (> 255).
//!
//! Each check takes FDCAN1 in Config mode at 1 Mbit/s nominal, with a TX FIFO of 64 bytes per element and a data bit
//! timing whose compensation offset is some data bits too long. Both interrupt vectors call `canzone::on_interrupt`;
//! each check says whether they have to be masked.
#![no_std]

use canzone::config::FrameTransmissionConfig;
use canzone::{
    ConfigMode, ErrorState, FdCan, Id, InternalLoopbackMode, Interrupts, LastErrorCode, StandardId,
    TxFrameHeader, TxOutcome, TxRequest,
};
use embassy_time::{Duration, Instant, block_for};

type Config = FdCan<ConfigMode>;
type Can = FdCan<InternalLoopbackMode>;

/// Generous upper bound for one attempt.
const ATTEMPT_TIMEOUT: Duration = Duration::from_millis(10);

/// Generous upper bound for the attempts up to bus-off, and for a recovery: each takes a few milliseconds.
const BUS_OFF_TIMEOUT: Duration = Duration::from_millis(50);

/// Internal loopback with the error interrupts enabled on line 0, after `configure`.
fn start(mut can: Config, configure: impl FnOnce(&mut Config)) -> Can {
    can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
    can.set_interrupts(Interrupts::ERRORS);
    configure(&mut can);
    let mut can = defmt::unwrap!(can.into_internal_loopback());
    // Clean slate: nothing counted before the first frame.
    defmt::assert_eq!(can.error_counters().transmit, 0);
    can.protocol_status();
    can.take_interrupt_flags(Interrupts::ALL);
    can
}

/// Requests the failing frame.
fn request(can: &mut Can) -> TxRequest {
    let id = Id::Standard(defmt::unwrap!(StandardId::new(0x125)));
    let data: [u8; 64] = core::array::from_fn(|i| if i % 2 == 0 { 0x00 } else { 0xFF });
    defmt::unwrap!(can.transmit(TxFrameHeader::fd_brs(id), &data))
}

fn poll_until(timeout: Duration, mut f: impl FnMut() -> bool) -> bool {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if f() {
            return true;
        }
    }
    false
}

/// Requests the failing frame and waits for bus-off.
fn go_bus_off(can: &mut Can) -> TxRequest {
    let frame = request(can);
    defmt::assert!(
        poll_until(BUS_OFF_TIMEOUT, || can.is_bus_off()),
        "not bus-off: flags {} {}",
        can.interrupt_flags(),
        can.error_counters()
    );
    frame
}

/// Runs `fut`, polling it only after a wake. `None` if it takes too long.
fn block_on_woken<F: Future>(fut: F) -> Option<F::Output> {
    let deadline = Instant::now() + BUS_OFF_TIMEOUT;
    hil_common::block_on_woken(|| Instant::now() >= deadline, fut)
}

/// One attempt per request (automatic retransmission off): TEC grows by 8 per error, EW at 96, EP at 128, CEL counts
/// one error per read, DLEC reports the data phase bit error (E1, E2). Vectors masked.
pub fn bit_errors_count_up(can: Config) {
    let mut can = start(can, |c| c.set_automatic_retransmit(false));
    for attempt in 1..=16u8 {
        if attempt > 1 {
            // Re-requesting right after the failed attempt (TXBRP already clear, error frame still on the
            // bus) drops the request with IR.MRAF instead (B135B, FEATURES.md X8). Let the error frame end.
            block_for(Duration::from_micros(50));
        }
        request(&mut can);
        // Not `is_idle()`: TXBRP shows the request only a few cycles after the TXBAR write.
        defmt::assert!(
            poll_until(ATTEMPT_TIMEOUT, || can
                .interrupt_flags()
                .contains(Interrupts::PROTOCOL_ERROR_DATA)
                && can.is_idle()),
            "attempt {} not finished: flags {} {}",
            attempt,
            can.interrupt_flags(),
            can.error_counters()
        );
        let counters = can.error_counters();
        let status = can.protocol_status();
        defmt::debug!("attempt {}: {} {}", attempt, counters, status);
        defmt::assert_eq!(counters.transmit, 8 * attempt);
        defmt::assert_eq!(counters.receive, 0);
        defmt::assert!(!counters.receive_error_passive);
        defmt::assert_eq!(counters.error_logging, 1, "CEL is reset by every read");
        defmt::assert!(status.data_last_error.is_error());
        defmt::assert!(!status.last_error.is_error(), "arbitration phase is fine");
        defmt::assert_eq!(status.error_warning, attempt >= 12);
        defmt::assert_eq!(status.error_passive, attempt >= 16);
        defmt::assert_eq!(can.is_error_passive(), attempt >= 16);
        defmt::assert!(!status.bus_off);
        let flags = can.take_interrupt_flags(Interrupts::ERRORS);
        defmt::assert!(flags.contains(Interrupts::PROTOCOL_ERROR_DATA));
        defmt::assert!(!flags.contains(Interrupts::PROTOCOL_ERROR_ARBITRATION));
        defmt::assert_eq!(flags.contains(Interrupts::WARNING_STATUS), attempt == 12);
        defmt::assert_eq!(flags.contains(Interrupts::ERROR_PASSIVE), attempt == 16);
    }
    defmt::assert_eq!(can.protocol_status().error_state(), ErrorState::Passive);
}

/// Retransmission on: the node goes bus-off and stays there until told to recover (E2, E3). Vectors masked.
pub fn bus_off(can: Config) {
    let mut can = start(can, |_| {});
    let frame = go_bus_off(&mut can);
    let counters = can.error_counters();
    let status = can.protocol_status();
    defmt::info!("bus-off: {} {}", status, counters);
    defmt::assert_eq!(status.error_state(), ErrorState::BusOff);
    defmt::assert!(status.error_passive && status.error_warning);
    defmt::assert!(status.data_last_error.is_error());
    let flags = can.take_interrupt_flags(Interrupts::ERRORS);
    defmt::assert!(flags.contains(
        Interrupts::BUS_OFF
            | Interrupts::ERROR_PASSIVE
            | Interrupts::WARNING_STATUS
            | Interrupts::PROTOCOL_ERROR_DATA
    ));

    // Cancel the frame, or it fails again right after a recovery.
    defmt::assert_eq!(can.abort_blocking(&frame), Ok(TxOutcome::NotSent));
    defmt::assert!(can.is_idle());
    defmt::assert!(can.is_bus_off(), "stays bus-off until recovered");
    block_for(Duration::from_millis(5));
    defmt::assert!(can.is_bus_off(), "no recovery without clearing INIT");
}

/// Frames requested during bus-off go out after the recovery, unless `cancel_pending` drops them (E3, X3). Vectors
/// masked.
pub fn cancel_pending_in_bus_off(can: Config) {
    let mut can = start(can, |_| {});
    for cancel in [false, true] {
        let failing = go_bus_off(&mut can);
        defmt::assert_eq!(can.abort_blocking(&failing), Ok(TxOutcome::NotSent));
        let id = Id::Standard(defmt::unwrap!(StandardId::new(0x126)));
        let frames: [TxRequest; 2] = core::array::from_fn(|i| {
            defmt::unwrap!(can.transmit(TxFrameHeader::classic(id), &[i as u8; 8]))
        });
        defmt::assert_eq!(can.tx_pending_count(), 2);
        if cancel {
            defmt::assert_eq!(can.cancel_pending(), 2);
        }
        defmt::assert!(can.is_bus_off());
        defmt::unwrap!(can.recover_from_bus_off());
        defmt::assert!(
            poll_until(BUS_OFF_TIMEOUT, || !can.is_bus_off()
                && can.tx_pending_count() == 0),
            "cancel {}: {} still pending",
            cancel,
            can.tx_pending_count()
        );
        block_for(Duration::from_millis(2));
        let expected = if cancel {
            TxOutcome::NotSent
        } else {
            TxOutcome::Sent
        };
        for frame in &frames {
            defmt::assert_eq!(frame.outcome(), Ok(Some(expected)), "cancel {}", cancel);
        }
    }
}

/// The recovery: started by `recover_from_bus_off`, done after 129 × 11 recessive bits (E3). Vectors masked.
pub fn recovery_resets_counters(can: Config) {
    let mut can = start(can, |_| {});
    let frame = go_bus_off(&mut can);
    defmt::assert_eq!(can.abort_blocking(&frame), Ok(TxOutcome::NotSent));
    can.take_interrupt_flags(Interrupts::ALL);
    can.protocol_status();

    defmt::assert!(
        defmt::unwrap!(can.recover_from_bus_off()),
        "recovery started"
    );
    defmt::assert!(
        !defmt::unwrap!(can.recover_from_bus_off()),
        "already recovering"
    );
    // 129 × 11 bits at 1 Mbit/s = 1.4 ms.
    let start = Instant::now();
    defmt::assert!(poll_until(BUS_OFF_TIMEOUT, || !can.is_bus_off()));
    let took = start.elapsed();
    let counters = can.error_counters();
    let status = can.protocol_status();
    defmt::info!(
        "recovered after {} us: {} {}",
        took.as_micros(),
        status,
        counters
    );
    defmt::assert!(
        took >= Duration::from_micros(1400),
        "recovery sequence too short"
    );
    defmt::assert_eq!((counters.transmit, counters.receive), (0, 0));
    defmt::assert_eq!(status.error_state(), ErrorState::Active);
    defmt::assert!(!status.error_warning);
    // During the recovery LEC shows Bit0 for every 11 recessive bits (Bosch M_CAN user manual PSR.LEC).
    defmt::assert_eq!(status.last_error, LastErrorCode::Bit0);
    defmt::assert!(
        can.take_interrupt_flags(Interrupts::BUS_OFF)
            .contains(Interrupts::BUS_OFF),
        "Bus_Off fires when leaving bus-off too"
    );
    defmt::assert!(!defmt::unwrap!(can.recover_from_bus_off()), "not bus-off");
}

/// Automatic recovery when Bus_Off is taken before the interrupt handler sees it (E3). Vectors masked.
pub fn automatic_recovery_by_polling(can: Config) {
    let mut can = start(can, |c| c.set_automatic_bus_off_recovery(true));
    let frame = go_bus_off(&mut can);
    defmt::assert_eq!(can.abort_blocking(&frame), Ok(TxOutcome::NotSent));
    defmt::assert!(can.is_bus_off(), "no recovery before the flag is taken");
    let taken = can.take_interrupt_flags(Interrupts::BUS_OFF);
    defmt::assert!(taken.contains(Interrupts::BUS_OFF));
    defmt::assert!(
        poll_until(BUS_OFF_TIMEOUT, || !can.is_bus_off()),
        "no recovery"
    );
}

/// Turning the automatic recovery on in Config mode fires the old Bus_Off flag. The handler must not leave Config mode
/// then: the settings written after that would be lost (E3). Vectors unmasked; `in_config_mode` tells whether CCCR.INIT
/// and CCE are set, `flag_in_ir` whether IR.BO is.
pub fn recovery_waits_for_config_mode(
    can: Config,
    in_config_mode: impl Fn() -> bool,
    flag_in_ir: impl Fn() -> bool,
) {
    let mut can = start(can, |c| c.set_interrupts(Interrupts::NONE));
    go_bus_off(&mut can);
    let mut can = defmt::unwrap!(can.into_config_mode());
    defmt::assert!(in_config_mode());
    defmt::assert!(flag_in_ir());
    can.set_automatic_bus_off_recovery(true);
    block_for(Duration::from_millis(1));
    defmt::assert!(!flag_in_ir(), "the handler did not run");
    defmt::assert!(in_config_mode(), "left Config mode");
    let can = defmt::unwrap!(can.into_internal_loopback());
    defmt::assert!(
        poll_until(BUS_OFF_TIMEOUT, || !can.is_bus_off()),
        "no recovery"
    );
}

/// Automatic recovery from the interrupt handler, observed with the async waits (E3, I1, I3). Vectors unmasked.
pub fn automatic_recovery(can: Config) {
    let mut can = start(can, |c| c.set_automatic_bus_off_recovery(true));
    defmt::assert!(can.enabled_interrupts().contains(Interrupts::BUS_OFF));
    let frame = request(&mut can);
    defmt::unwrap!(block_on_woken(can.wait_bus_off()), "no bus-off");
    // Nobody calls recover_from_bus_off: the handler does.
    defmt::unwrap!(
        block_on_woken(can.wait_bus_off_recovered()),
        "no automatic recovery"
    );
    // The frame is still pending and fails again: the cycle repeats.
    defmt::unwrap!(block_on_woken(can.wait_bus_off()), "no second bus-off");
    defmt::assert_eq!(can.abort_blocking(&frame), Ok(TxOutcome::NotSent));
}
