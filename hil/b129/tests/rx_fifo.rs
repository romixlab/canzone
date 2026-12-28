//! A full RX FIFO on FDCAN1 (FEATURES.md Y5, Y6) in internal loopback, the checks are in `hil/rx_fifo`. Needs only the
//! board and a probe: internal loopback doesn't drive the TX pin.
#![no_std]
#![no_main]

use cortex_m::peripheral::{SCB, SYST};
use cortex_m_rt::exception;

/// Pauses the thread, once per start of the timer.
#[exception]
fn SysTick() {
    /// Core clock, interrupt on, counter stopped.
    const STOPPED: u32 = 0b110;
    // SAFETY: only stops the timer, which the test starts again after this handler ran.
    unsafe { (*SYST::PTR).csr.write(STOPPED) };
    // A short period may have ended again before the timer stopped.
    SCB::clear_pendst();
    hil_rx_fifo::pause();
}

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::config::FrameTransmissionConfig;
    use canzone::pac::fdcan::Fdcan;
    use canzone::{FdCan, InternalLoopbackMode, RxFifo, RxFifoConfig};
    use cortex_m::peripheral::syst::SystClkSource;
    use hil_b129::Board;
    use hil_rx_fifo as checks;

    /// Elements in each RX FIFO of the lite cores.
    const ELEMENTS: u8 = 3;

    /// FDCAN1 in internal loopback with `config` for RX FIFO 0.
    fn loopback(board: &mut Board, config: RxFifoConfig) -> FdCan<InternalLoopbackMode> {
        let mut can = board.fdcan1_config();
        can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
        can.set_rx_fifo_config(RxFifo::Fifo0, config);
        defmt::unwrap!(can.into_internal_loopback())
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    #[test]
    fn blocking_keeps_the_oldest(mut board: Board) {
        let mut can = loopback(&mut board, RxFifoConfig::default());
        checks::blocking_keeps_the_oldest(&mut can, ELEMENTS);
    }

    #[test]
    fn high_priority_is_read_first(mut board: Board) {
        let mut can = board.fdcan1_config();
        defmt::unwrap!(can.set_standard_filter(0, Some(checks::high_priority_filter())));
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        checks::high_priority_is_read_first(&mut can, ELEMENTS);
    }

    #[test]
    fn overwrite_returns_every_frame_until_full(mut board: Board) {
        let mut can = loopback(&mut board, checks::OVERWRITE);
        checks::overwrite_returns_every_frame_until_full(&mut can, ELEMENTS);
    }

    #[test]
    fn overwrite_keeps_the_newest(mut board: Board) {
        let mut can = loopback(&mut board, checks::OVERWRITE);
        let lost_flag = checks::overwrite_keeps_the_newest(&mut can, ELEMENTS);
        // measured on the STM32G0B1 of B129A on 2026-12-22
        defmt::assert!(!lost_flag);
    }

    #[test]
    fn overwrite_and_late_acknowledge(mut board: Board) {
        let mut can = loopback(&mut board, checks::OVERWRITE);
        // SAFETY: the address of FDCAN1, whose clock the driver enabled.
        let regs = unsafe { Fdcan::from_ptr(embassy_stm32::pac::FDCAN1.as_ptr()) };
        checks::overwrite_and_late_acknowledge(&mut can, regs, ELEMENTS);
    }

    #[test]
    fn overwrite_survives_a_pause(mut board: Board) {
        let mut can = loopback(&mut board, checks::OVERWRITE);
        // SAFETY: nothing else uses the SysTick timer, embassy-time runs on another one.
        let mut timer = unsafe { cortex_m::Peripherals::steal() }.SYST;
        timer.set_clock_source(SystClkSource::Core);
        timer.enable_interrupt();
        checks::overwrite_survives_a_pause(&mut can, ELEMENTS, |cycles| {
            timer.set_reload(cycles);
            timer.clear_current();
            timer.enable_counter();
        });
    }

    #[test]
    fn overwrite_never_returns_a_torn_frame(mut board: Board) {
        let mut can = loopback(&mut board, checks::OVERWRITE);
        checks::overwrite_never_returns_a_torn_frame(&mut can, ELEMENTS);
    }
}
