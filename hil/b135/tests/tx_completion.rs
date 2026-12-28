//! Transmit requests and queue times on FDCAN1 (FEATURES.md X1 to X4, X6) in internal loopback, the checks of both
//! boards are in `hil/tx_completion`. Needs only the board and a probe: internal loopback doesn't drive the TX pin.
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
    use canzone::config::TimestampSource;
    use canzone::{
        DataFieldSize, Error, FdCan, Id, InternalLoopbackMode, MessageRamLayout, RxFifo,
        StandardId, TxBufferIdx, TxOutcome,
    };
    use cortex_m::peripheral::NVIC;
    use embassy_stm32::pac::Interrupt;
    use embassy_time::Duration;
    use hil_b135::{Board, block_on_woken, classic, fdcan1_config, receive, tx_fifo_layout};
    use hil_tx_completion as checks;

    /// FDCAN1 in internal loopback with a TX FIFO alone, see [start]. As long as B129A's: `transmit` takes 24 us here,
    /// so a FIFO of 8 is never full with frames of 111 us.
    fn loopback(board: &mut Board) -> FdCan<InternalLoopbackMode> {
        let layout = tx_fifo_layout(board, DataFieldSize::_8Bytes, checks::TX_EVENTS, 3);
        start(board, layout)
    }

    /// FDCAN1 in internal loopback with timestamps from TIM3 and both interrupt vectors unmasked.
    fn start(board: &mut Board, layout: MessageRamLayout) -> FdCan<InternalLoopbackMode> {
        board.start_tim3();
        let mut can = fdcan1_config(board, layout);
        can.set_timestamp_counter_source(TimestampSource::FromTIM3);
        // SAFETY: the handlers only touch atomics and the instance's own registers.
        unsafe {
            NVIC::unmask(Interrupt::FDCAN1_IT0);
            NVIC::unmask(Interrupt::FDCAN1_IT1);
        }
        defmt::unwrap!(can.into_internal_loopback())
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    #[test]
    fn sent_and_cancelled(mut board: Board) {
        checks::sent_and_cancelled(&mut loopback(&mut board));
    }

    #[test]
    fn cancel_all_and_read_back(mut board: Board) {
        checks::cancel_all_and_read_back(&mut loopback(&mut board));
    }

    #[test]
    fn prepared_frame(mut board: Board) {
        checks::prepared_frame(&mut loopback(&mut board));
    }

    #[test]
    fn old_bits_go(mut board: Board) {
        let registers = embassy_stm32::pac::FDCAN1;
        let look = || (registers.txbrp().read().0, registers.txbto().read().0);
        checks::old_bits_go(&mut loopback(&mut board), look);
    }

    #[test]
    fn prepared_frame_is_taken(mut board: Board) {
        checks::prepared_frame_is_taken(&mut loopback(&mut board));
    }

    #[test]
    fn cancelled_too_late(mut board: Board) {
        checks::cancelled_too_late(&mut loopback(&mut board));
    }

    #[test]
    fn handle_outlives_its_buffer(mut board: Board) {
        checks::handle_outlives_its_buffer(&mut loopback(&mut board));
    }

    #[test]
    fn end_of_a_request_wakes(mut board: Board) {
        checks::end_of_a_request_wakes(&mut loopback(&mut board));
    }

    #[test]
    fn transmit_waits_for_space(mut board: Board) {
        checks::transmit_waits_for_space(&mut loopback(&mut board));
    }

    #[test]
    fn dropped_wait_queues_nothing(mut board: Board) {
        checks::dropped_wait_queues_nothing(&mut loopback(&mut board));
    }

    #[test]
    fn abort_wakes(mut board: Board) {
        checks::abort_wakes(&mut loopback(&mut board));
    }

    #[test]
    fn queue_time_by_marker(mut board: Board) {
        checks::queue_time_by_marker(&mut loopback(&mut board));
    }

    #[test]
    fn config_mode_drops_the_queue(mut board: Board) {
        checks::config_mode_drops_the_queue(loopback(&mut board));
    }

    /// A layout with a dedicated TX buffer and a TX FIFO of 3 elements.
    fn mixed_layout(board: &mut Board) -> (MessageRamLayout, TxBufferIdx) {
        let builder = defmt::unwrap!(board.builder.take());
        let (buffer, builder) = defmt::unwrap!(
            builder
                .allocate_11bit_filters(0)
                .and_then(|b| b.allocate_29bit_filters(0))
                .and_then(|b| b.allocate_rx_fifo0_buffers(8, DataFieldSize::_8Bytes))
                .and_then(|b| b.allocate_rx_fifo1_buffers(0, DataFieldSize::_8Bytes))
                .map(|b| b.skip_dedicated_buffers())
                .and_then(|b| b.allocate_tx_event_fifo_buffers(0))
                .map(|b| b.tx_buffer_element_size(DataFieldSize::_8Bytes))
                .and_then(|b| b.allocate_dedicated_tx_buffer())
                .ok()
        );
        let (layout, _) = defmt::unwrap!(
            builder
                .allocate_fifo_or_queue(3)
                .and_then(|b| b.allocate_triggers(0))
                .ok()
        );
        (layout, buffer)
    }

    /// With a dedicated buffer of higher priority in use the FIFO keeps its order, because it takes one frame at a
    /// time (ES0491 2.22.2, FEATURES.md X2). Shows the driver's side only, not that the erratum would strike.
    #[test]
    fn mixed_layout_keeps_the_fifo_order(mut board: Board) {
        const TIMEOUT: Duration = Duration::from_millis(10);
        let (layout, buffer) = mixed_layout(&mut board);
        let mut can = start(&mut board, layout);
        let queued = classic(Id::Standard(StandardId::MAX));
        let urgent = classic(Id::Standard(StandardId::ZERO));

        defmt::assert_eq!(can.tx_fifo_free_level(), 1);
        let first = defmt::unwrap!(can.transmit(queued, &[0]));
        defmt::assert_eq!(can.tx_fifo_free_level(), 0);
        defmt::assert_eq!(can.transmit(queued, &[1]), Err(Error::TxQueueFull));
        defmt::unwrap!(can.write_tx_buffer_pend(buffer, urgent, &[0]));
        defmt::assert_eq!(
            can.write_tx_buffer_pend(buffer, urgent, &[1]),
            Err(Error::TxBufferPending)
        );

        // Next frame number of each kind, one frame of each per round.
        let (mut next_queued, mut next_urgent) = (0, 0);
        for number in 1..=20u8 {
            let put = block_on_woken(TIMEOUT, can.transmit_async(queued, &[number]));
            defmt::assert!(defmt::unwrap!(put).is_ok());
            let put = block_on_woken(
                TIMEOUT,
                can.write_tx_buffer_async(buffer, urgent, &[number]),
            );
            defmt::assert!(defmt::unwrap!(put).is_ok());
            for _ in 0..2 {
                let mut buf = [0; 8];
                let (header, _) = receive(&mut can, RxFifo::Fifo0, &mut buf);
                let next = if header.id == queued.id {
                    &mut next_queued
                } else {
                    &mut next_urgent
                };
                defmt::assert_eq!(buf[0], *next);
                *next += 1;
            }
        }
        defmt::assert_eq!(first.outcome(), Err(Error::TxRequestExpired));
    }

    /// A dedicated buffer is requested again with the frame it holds, each time under a handle of its own (X1, X4).
    #[test]
    fn dedicated_buffer_again(mut board: Board) {
        const TIMEOUT: Duration = Duration::from_millis(10);
        let (layout, buffer) = mixed_layout(&mut board);
        let mut can = start(&mut board, layout);
        let header = classic(Id::Standard(StandardId::MAX));
        let mut request =
            block_on_woken(TIMEOUT, can.write_tx_buffer_async(buffer, header, &[7; 8]));
        for _ in 0..5 {
            let mut current = defmt::unwrap!(defmt::unwrap!(request));
            defmt::assert_eq!(can.tx_buffer_pend(buffer), Err(Error::TxBufferPending));
            defmt::assert_eq!(
                block_on_woken(TIMEOUT, current.finished()),
                Some(Ok(TxOutcome::Sent))
            );
            let mut buf = [0; 8];
            receive(&mut can, RxFifo::Fifo0, &mut buf);
            defmt::assert_eq!(buf, [7; 8]);
            request = Some(can.tx_buffer_pend(buffer));
            defmt::assert_eq!(current.outcome(), Ok(Some(TxOutcome::Sent)));
        }
    }
}
