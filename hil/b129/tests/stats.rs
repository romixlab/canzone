//! The driver's frame and error counters on FDCAN1 (FEATURES.md E6, Y6), in internal loopback. Needs only the board and
//! a probe: internal loopback doesn't drive the TX pin.
#![no_std]
#![no_main]

use canzone::{FdCanInstance, InterruptLine};
use embassy_stm32::interrupt;

#[interrupt]
fn TIM16_FDCAN_IT0() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line0);
}

#[interrupt]
fn TIM17_FDCAN_IT1() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line1);
}

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::{
        CanEvent, FdCan, Id, InternalLoopbackMode, Interrupts, RxFifo, RxFifoConfig, RxFifoMode,
        StandardId, TxFrameHeader,
    };
    use cortex_m::peripheral::NVIC;
    use embassy_stm32::pac::Interrupt;
    use embassy_time::{Duration, block_for};
    use hil_b129::{Board, classic};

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

    /// FDCAN1 in internal loopback, counting, with the counters' interrupts enabled and handled.
    fn counting(board: &mut Board, mode: RxFifoMode) -> FdCan<InternalLoopbackMode> {
        let mut can = board.fdcan1_config();
        can.set_rx_fifo_config(RxFifo::Fifo0, RxFifoConfig::new(mode));
        can.count_events(&COUNTERS);
        can.set_interrupts(CanEvent::INTERRUPTS);
        // SAFETY: no critical section depends on these vectors being masked.
        unsafe {
            NVIC::unmask(Interrupt::TIM16_FDCAN_IT0);
            NVIC::unmask(Interrupt::TIM17_FDCAN_IT1);
        }
        defmt::unwrap!(can.into_internal_loopback())
    }

    fn header() -> TxFrameHeader {
        classic(Id::Standard(defmt::unwrap!(StandardId::new(0x123))))
    }

    /// Sends a frame and waits until it was received and the interrupt handler ran.
    fn send_one(can: &mut FdCan<InternalLoopbackMode>, header: TxFrameHeader) {
        defmt::unwrap!(can.transmit(header, &[1, 2, 3]));
        block_for(Duration::from_millis(1));
    }

    fn receive(can: &mut FdCan<InternalLoopbackMode>) {
        let frame = defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut [0u8; 8]));
        defmt::assert!(frame.is_some(), "no frame received");
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// Every frame sent and received counts once, nothing else counts.
    #[test]
    fn frames(mut board: Board) {
        let mut can = counting(&mut board, RxFifoMode::Blocking);
        for _ in 0..20 {
            send_one(&mut can, header());
            receive(&mut can);
        }
        assert_counts(&[(CanEvent::FramesReceived, 20), (CanEvent::FramesSent, 20)]);
    }

    /// Without interrupts, the last frame sent in each of the 3 buffers counts when the flag is taken.
    #[test]
    fn frames_without_interrupts(mut board: Board) {
        let mut can = board.fdcan1_config();
        can.count_events(&COUNTERS);
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        for _ in 0..5 {
            send_one(&mut can, header());
            receive(&mut can);
        }
        assert_counts(&[(CanEvent::FramesReceived, 5), (CanEvent::FramesSent, 2)]);
        can.take_interrupt_flags(Interrupts::ALL);
        assert_counts(&[(CanEvent::FramesReceived, 5), (CanEvent::FramesSent, 5)]);
    }

    /// Frames past the 3 elements of the FIFO count as lost, and are still reported by the driver (Y6).
    #[test]
    fn lost_frames(mut board: Board) {
        let mut can = counting(&mut board, RxFifoMode::Blocking);
        for _ in 0..5 {
            send_one(&mut can, header());
        }
        assert_counts(&[(CanEvent::FramesSent, 5), (CanEvent::RxFifo0Lost, 2)]);
        defmt::assert!(can.take_rx_fifo_message_lost(RxFifo::Fifo0));
        for _ in 0..3 {
            receive(&mut can);
        }
        assert_counts(&[
            (CanEvent::FramesReceived, 3),
            (CanEvent::FramesSent, 5),
            (CanEvent::RxFifo0Lost, 2),
        ]);
    }

    /// A loss from before the counters were given doesn't count, the next one does.
    #[test]
    fn flags_from_before_do_not_count(mut board: Board) {
        let can = board.fdcan1_config();
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        for _ in 0..5 {
            send_one(&mut can, header());
        }
        let lost = Interrupts::rx_fifo_message_lost(RxFifo::Fifo0);
        defmt::assert!(can.interrupt_flags().contains(lost));
        can.count_events(&COUNTERS);
        can.take_interrupt_flags(Interrupts::ALL);
        assert_counts(&[]);
        send_one(&mut can, header());
        can.take_interrupt_flags(Interrupts::ALL);
        assert_counts(&[(CanEvent::FramesSent, 1), (CanEvent::RxFifo0Lost, 1)]);
    }

    /// In overwrite mode the controller drops frames without a flag: of 5 frames 2 are read, none counts as lost (Y6).
    #[test]
    fn overwritten_frames_do_not_count(mut board: Board) {
        let mut can = counting(&mut board, RxFifoMode::Overwrite);
        for _ in 0..5 {
            send_one(&mut can, header());
        }
        for _ in 0..2 {
            receive(&mut can);
        }
        defmt::assert_eq!(can.rx_fifo_fill_level(RxFifo::Fifo0), 0);
        assert_counts(&[(CanEvent::FramesReceived, 2), (CanEvent::FramesSent, 5)]);
    }

    /// TX events past the 3 elements of the TX event FIFO count as lost (X5).
    #[test]
    fn lost_tx_events(mut board: Board) {
        let mut can = counting(&mut board, RxFifoMode::Blocking);
        for marker in 0..5u8 {
            let header = TxFrameHeader {
                marker: Some(marker),
                ..header()
            };
            send_one(&mut can, header);
            receive(&mut can);
        }
        assert_counts(&[
            (CanEvent::FramesReceived, 5),
            (CanEvent::FramesSent, 5),
            (CanEvent::TxEventLost, 2),
        ]);
    }
}
