//! Transmit requests and queue times on FDCAN1 (FEATURES.md X3, X4, X6) in internal loopback, the checks are in
//! `hil/tx_completion`. Needs only the board and a probe: internal loopback doesn't drive the TX pin.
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
    use canzone::config::TimestampSource;
    use canzone::{FdCan, InternalLoopbackMode};
    use cortex_m::peripheral::NVIC;
    use embassy_stm32::pac::Interrupt;
    use hil_b129::Board;
    use hil_tx_completion as checks;

    /// FDCAN1 in internal loopback with timestamps from TIM3 and both interrupt vectors unmasked.
    fn loopback(board: &mut Board) -> FdCan<InternalLoopbackMode> {
        board.start_tim3();
        let mut can = board.fdcan1_config();
        can.set_timestamp_counter_source(TimestampSource::FromTIM3);
        // SAFETY: the handlers only touch atomics and the instance's own registers.
        unsafe {
            NVIC::unmask(Interrupt::TIM16_FDCAN_IT0);
            NVIC::unmask(Interrupt::TIM17_FDCAN_IT1);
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
}
