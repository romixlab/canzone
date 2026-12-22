//! The driver's frame and error counters on FDCAN1 (FEATURES.md E6, Y6), in internal loopback. Needs only the board and
//! a probe: internal loopback doesn't drive the TX pin.
//!
//! Errors are provoked like in `errors`: a wrong transceiver delay compensation offset makes every frame with bit rate
//! switching fail in the data phase.
#![no_std]
#![no_main]

use canzone::{FdCanInstance, InterruptLine};
use embassy_stm32::interrupt;

#[interrupt]
fn FDCAN1_IT0() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line0);
}

#[interrupt]
fn FDCAN1_IT1() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line1);
}

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::config::FrameTransmissionConfig;
    use canzone::{
        CanEvent, DataBitTiming, DataFieldSize, FdCan, InternalLoopbackMode, Interrupts,
        MessageRamLayout, RxFifo, RxFifoConfig, RxFifoMode, TransceiverDelayCompensation,
        TxBufferIdx, TxFrameHeader, TxOutcome, TxRequest,
    };
    use cortex_m::peripheral::NVIC;
    use embassy_stm32::pac::Interrupt;
    use embassy_time::{Duration, Instant, block_for};
    use hil_b135::{
        Board, FRAME_TIMEOUT, IDS, classic, fdcan1_config, fifo_layout, layout, pattern, receive,
        send,
    };

    /// Zero at the start of every test: the target is reset before each.
    static COUNTERS: cnt::Counters<CanEvent> = cnt::counters!(CanEvent, fdcan1);

    /// Asserts the listed counts, and 0 for every other event.
    fn assert_counts(expected: &[(CanEvent, u64)]) {
        for event in CanEvent::ALL {
            let count = expected
                .iter()
                .find(|(e, _)| *e == event)
                .map_or(0, |(_, n)| *n);
            defmt::assert_eq!(COUNTERS.get(event), count, "{}", event);
        }
    }

    fn unmask() {
        // SAFETY: no critical section depends on these vectors being masked.
        unsafe {
            NVIC::unmask(Interrupt::FDCAN1_IT0);
            NVIC::unmask(Interrupt::FDCAN1_IT1);
        }
    }

    /// FDCAN1 in internal loopback, counting, with the counters' interrupts enabled and handled.
    fn counting(
        board: &mut Board,
        layout: MessageRamLayout,
        mode: RxFifoMode,
    ) -> FdCan<InternalLoopbackMode> {
        let mut can = fdcan1_config(board, layout);
        can.set_rx_fifo_config(RxFifo::Fifo0, RxFifoConfig::new(mode));
        can.count_events(&COUNTERS);
        can.set_interrupts(CanEvent::INTERRUPTS);
        unmask();
        defmt::unwrap!(can.into_internal_loopback())
    }

    /// One dedicated TX buffer and FIFO0 with 4 elements.
    fn small_layout(board: &mut Board) -> (MessageRamLayout, TxBufferIdx) {
        layout(
            board,
            (4, DataFieldSize::_8Bytes),
            (0, DataFieldSize::_8Bytes),
        )
    }

    /// Sends classic frame number `n` and waits until it was received and the interrupt handler ran.
    fn send_one(can: &mut FdCan<InternalLoopbackMode>, tx: TxBufferIdx, n: usize) {
        send(can, tx, classic(IDS[n % IDS.len()]), &pattern(n, 8)[..8]);
        block_for(Duration::from_micros(200));
    }

    /// Like [counting], but every frame with bit rate switching fails.
    fn failing(board: &mut Board, retransmit: bool) -> (FdCan<InternalLoopbackMode>, TxBufferIdx) {
        let (l, tx) = layout(
            board,
            (2, DataFieldSize::_64Bytes),
            (0, DataFieldSize::_8Bytes),
        );
        let mut can = fdcan1_config(board, l);
        let tdc = defmt::unwrap!(TransceiverDelayCompensation::new(127, 0));
        let data = defmt::unwrap!(DataBitTiming::new(1, 11, 4, 4));
        can.set_data_bit_timing(defmt::unwrap!(data.with_tdc(tdc)));
        can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
        can.set_automatic_retransmit(retransmit);
        can.count_events(&COUNTERS);
        can.set_interrupts(CanEvent::INTERRUPTS);
        unmask();
        (defmt::unwrap!(can.into_internal_loopback()), tx)
    }

    /// Requests the failing frame.
    fn request_failing(can: &mut FdCan<InternalLoopbackMode>, tx: TxBufferIdx) -> TxRequest {
        let data: [u8; 64] = core::array::from_fn(|i| if i % 2 == 0 { 0x00 } else { 0xFF });
        defmt::unwrap!(can.write_tx_buffer_pend(tx, TxFrameHeader::fd_brs(IDS[1]), &data))
    }

    fn wait_until(timeout: Duration, what: &str, mut f: impl FnMut() -> bool) {
        let deadline = Instant::now() + timeout;
        while !f() {
            defmt::assert!(Instant::now() < deadline, "timeout: {}", what);
        }
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// Every frame sent and received counts once, nothing else counts.
    #[test]
    fn frames(mut board: Board) {
        let (l, tx) = small_layout(&mut board);
        let mut can = counting(&mut board, l, RxFifoMode::Blocking);
        for n in 0..20 {
            send_one(&mut can, tx, n);
            receive(&mut can, RxFifo::Fifo0, &mut [0u8; 8]);
        }
        assert_counts(&[(CanEvent::FramesReceived, 20), (CanEvent::FramesSent, 20)]);
    }

    /// A burst in the TX FIFO: one interrupt may stand for several frames, each still counts.
    #[test]
    fn burst(mut board: Board) {
        let l = fifo_layout(&mut board, DataFieldSize::_8Bytes, 0);
        let mut can = counting(&mut board, l, RxFifoMode::Blocking);
        for round in 0..4u8 {
            cortex_m::interrupt::free(|_| {
                for n in 0..8u8 {
                    defmt::unwrap!(can.transmit(classic(IDS[1]), &[round, n]));
                }
                // the handler runs only after all 8 frames
                block_for(Duration::from_millis(2));
            });
            block_for(Duration::from_micros(100));
            defmt::assert_eq!(
                COUNTERS.get(CanEvent::FramesSent),
                8 * (u64::from(round) + 1)
            );
            for _ in 0..8 {
                receive(&mut can, RxFifo::Fifo0, &mut [0u8; 8]);
            }
        }
        assert_counts(&[(CanEvent::FramesReceived, 32), (CanEvent::FramesSent, 32)]);
    }

    /// Without interrupts, sent frames count when their buffer is used again or the flag is taken.
    #[test]
    fn frames_without_interrupts(mut board: Board) {
        let (l, tx) = small_layout(&mut board);
        let mut can = fdcan1_config(&mut board, l);
        can.count_events(&COUNTERS);
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        for n in 0..5 {
            send_one(&mut can, tx, n);
            receive(&mut can, RxFifo::Fifo0, &mut [0u8; 8]);
        }
        assert_counts(&[(CanEvent::FramesReceived, 5), (CanEvent::FramesSent, 4)]);
        can.take_interrupt_flags(Interrupts::ALL);
        assert_counts(&[(CanEvent::FramesReceived, 5), (CanEvent::FramesSent, 5)]);
        can.take_interrupt_flags(Interrupts::ALL);
        assert_counts(&[(CanEvent::FramesReceived, 5), (CanEvent::FramesSent, 5)]);
    }

    /// Frames past a full FIFO count as lost for that FIFO, and are still reported by the driver (Y6).
    #[test]
    fn lost_frames(mut board: Board) {
        let (l, tx) = small_layout(&mut board);
        let mut can = counting(&mut board, l, RxFifoMode::Blocking);
        for n in 0..6 {
            send_one(&mut can, tx, n);
        }
        assert_counts(&[(CanEvent::FramesSent, 6), (CanEvent::RxFifo0Lost, 2)]);
        defmt::assert!(can.take_rx_fifo_message_lost(RxFifo::Fifo0));
        while defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut [0u8; 8])).is_some() {}
        assert_counts(&[
            (CanEvent::FramesReceived, 4),
            (CanEvent::FramesSent, 6),
            (CanEvent::RxFifo0Lost, 2),
        ]);
    }

    /// In overwrite mode the controller drops frames without a flag: of 6 frames 3 are read, none counts as lost (Y6).
    /// Measured on a G0B1 only so far.
    #[test]
    fn overwritten_frames_do_not_count(mut board: Board) {
        let (l, tx) = small_layout(&mut board);
        let mut can = counting(&mut board, l, RxFifoMode::Overwrite);
        for n in 0..6 {
            send_one(&mut can, tx, n);
        }
        for _ in 0..3 {
            receive(&mut can, RxFifo::Fifo0, &mut [0u8; 8]);
        }
        defmt::assert_eq!(can.rx_fifo_fill_level(RxFifo::Fifo0), 0);
        assert_counts(&[(CanEvent::FramesReceived, 3), (CanEvent::FramesSent, 6)]);
    }

    /// TX events past a full TX event FIFO count as lost (X5).
    #[test]
    fn lost_tx_events(mut board: Board) {
        let l = fifo_layout(&mut board, DataFieldSize::_8Bytes, 2);
        let mut can = counting(&mut board, l, RxFifoMode::Blocking);
        for marker in 0..4u8 {
            let header = TxFrameHeader {
                marker: Some(marker),
                ..classic(IDS[1])
            };
            defmt::unwrap!(can.transmit(header, &[marker]));
            receive(&mut can, RxFifo::Fifo0, &mut [0u8; 8]);
            block_for(Duration::from_micros(200));
        }
        assert_counts(&[
            (CanEvent::FramesReceived, 4),
            (CanEvent::FramesSent, 4),
            (CanEvent::TxEventLost, 2),
        ]);
    }

    /// One failed attempt per request: each is a data phase error, the 16th makes the node error passive.
    #[test]
    fn protocol_errors_and_error_passive(mut board: Board) {
        let (mut can, tx) = failing(&mut board, false);
        for attempt in 1..=16u64 {
            request_failing(&mut can, tx);
            wait_until(FRAME_TIMEOUT, "attempt", || {
                COUNTERS.get(CanEvent::ProtocolErrorData) >= attempt && can.is_idle()
            });
            // Let the error frame end before the next request (FEATURES.md X8).
            block_for(Duration::from_micros(50));
            let passive = u64::from(attempt == 16);
            assert_counts(&[
                (CanEvent::ProtocolErrorData, attempt),
                (CanEvent::ErrorPassive, passive),
            ]);
        }
        // The handler read PSR, the driver still reports what that read reset.
        defmt::assert!(can.protocol_status().data_last_error.is_error());
    }

    /// Bus-off counts when entered, not again when it is left.
    #[test]
    fn bus_off(mut board: Board) {
        let (mut can, tx) = failing(&mut board, true);
        let frame = request_failing(&mut can, tx);
        let timeout = Duration::from_millis(50);
        wait_until(timeout, "bus-off", || can.is_bus_off());
        block_for(Duration::from_micros(100));
        defmt::assert_eq!(COUNTERS.get(CanEvent::BusOff), 1);
        defmt::assert_eq!(COUNTERS.get(CanEvent::ErrorPassive), 1);

        defmt::assert_eq!(can.abort_blocking(&frame), Ok(TxOutcome::NotSent));
        can.take_interrupt_flags(Interrupts::ALL);
        let errors = COUNTERS.get(CanEvent::ProtocolErrorArbitration);
        defmt::assert!(defmt::unwrap!(can.recover_from_bus_off()));
        wait_until(timeout, "recovery", || !can.is_bus_off());
        block_for(Duration::from_micros(100));
        defmt::assert!(
            can.take_interrupt_flags(Interrupts::BUS_OFF)
                .contains(Interrupts::BUS_OFF),
            "the flag fires on leaving too"
        );
        // PSR.LEC shows Bit0Error for every 11 recessive bits of the recovery (RM0468 Rev 3, FDCAN_PSR). Whether that
        // sets IR.PEA too is not documented and not measured yet (FEATURES.md E6), so no assert.
        defmt::info!(
            "arbitration errors: {} before the recovery, {} after it",
            errors,
            COUNTERS.get(CanEvent::ProtocolErrorArbitration)
        );
        defmt::assert_eq!(COUNTERS.get(CanEvent::BusOff), 1);
        defmt::assert_eq!(COUNTERS.get(CanEvent::ErrorPassive), 1);
        defmt::assert_eq!(COUNTERS.get(CanEvent::FramesSent), 0);
    }
}
