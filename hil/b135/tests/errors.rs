//! Error counters, protocol status and bus-off recovery on FDCAN1 (FEATURES.md E1, E2, E3) in internal loopback, the
//! checks are in `hil/bus_errors`. Needs only the board and a probe: internal loopback doesn't drive the TX pin.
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
    use canzone::{ConfigMode, DataBitTiming, DataFieldSize, FdCan, TransceiverDelayCompensation};
    use cortex_m::peripheral::NVIC;
    use embassy_stm32::pac::Interrupt;
    use hil_b135::{Board, fdcan1_config, fifo_layout};
    use hil_bus_errors as checks;

    /// 4 Mbit/s in the data phase, 16 quanta per bit, and a compensation offset of about 8 bits.
    fn config(board: &mut Board) -> FdCan<ConfigMode> {
        let layout = fifo_layout(board, DataFieldSize::_64Bytes, 0);
        let mut can = fdcan1_config(board, layout);
        let tdc = defmt::unwrap!(TransceiverDelayCompensation::new(127, 0));
        let data = defmt::unwrap!(DataBitTiming::new(1, 11, 4, 4));
        can.set_data_bit_timing(defmt::unwrap!(data.with_tdc(tdc)));
        can
    }

    fn unmask_vectors() {
        // SAFETY: the handlers only touch atomics and the instance's own registers.
        unsafe {
            NVIC::unmask(Interrupt::FDCAN1_IT0);
            NVIC::unmask(Interrupt::FDCAN1_IT1);
        }
    }

    /// CCCR.INIT and CCE.
    fn in_config_mode() -> bool {
        let cccr = embassy_stm32::pac::FDCAN1.cccr().read();
        cccr.init() && cccr.cce()
    }

    /// IR.BO, without the flags the handler has latched.
    fn flag_in_ir() -> bool {
        embassy_stm32::pac::FDCAN1.ir().read().bo()
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    #[test]
    fn bit_errors_count_up(mut board: Board) {
        checks::bit_errors_count_up(config(&mut board));
    }

    #[test]
    fn bus_off(mut board: Board) {
        checks::bus_off(config(&mut board));
    }

    #[test]
    fn cancel_pending_in_bus_off(mut board: Board) {
        checks::cancel_pending_in_bus_off(config(&mut board));
    }

    #[test]
    fn bus_off_recovery_resets_counters(mut board: Board) {
        checks::recovery_resets_counters(config(&mut board));
    }

    #[test]
    fn bus_off_automatic_recovery_by_polling(mut board: Board) {
        checks::automatic_recovery_by_polling(config(&mut board));
    }

    #[test]
    fn bus_off_recovery_waits_for_config_mode(mut board: Board) {
        let can = config(&mut board);
        unmask_vectors();
        checks::recovery_waits_for_config_mode(can, in_config_mode, flag_in_ir);
    }

    #[test]
    fn bus_off_automatic_recovery(mut board: Board) {
        let can = config(&mut board);
        unmask_vectors();
        checks::automatic_recovery(can);
    }
}
