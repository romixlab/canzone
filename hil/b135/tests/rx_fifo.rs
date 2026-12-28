//! A full RX FIFO and its watermark on FDCAN1 (FEATURES.md Y4 to Y6) in internal loopback, the checks shared with the
//! lite cores are in `hil/rx_fifo`. Needs only the board and a probe: internal loopback doesn't drive the TX pin.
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
    use core::num::NonZeroU8;

    use canzone::config::FrameTransmissionConfig;
    use canzone::pac::fdcan::Fdcan;
    use canzone::{
        DataFieldSize, FdCan, InternalLoopbackMode, Interrupts, RxFifo, RxFifoConfig, RxFifoMode,
    };
    use cortex_m::peripheral::syst::SystClkSource;
    use hil_b135::{Board, fdcan1_config, fifo_layout, id_sweep_config};
    use hil_rx_fifo as checks;

    /// Elements of RX FIFO 0 in [fifo_layout].
    const ELEMENTS: u8 = 8;

    /// FDCAN1 in internal loopback with `config` for RX FIFO 0.
    fn loopback(board: &mut Board, config: RxFifoConfig) -> FdCan<InternalLoopbackMode> {
        let layout = fifo_layout(board, DataFieldSize::_64Bytes, 0);
        let mut can = fdcan1_config(board, layout);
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
        /// Elements of RX FIFO 0 in [id_sweep_config], which has room for filters.
        const ELEMENTS: u8 = 16;
        let mut can = id_sweep_config(&mut board);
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
        // Not measured on the H7 yet (FEATURES.md Y5), so no assert.
        defmt::info!("an overwrite sets the message lost flag: {}", lost_flag);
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

    /// Whether the watermark flag of FIFO 0 was set, clears it.
    fn take_watermark(can: &mut FdCan<InternalLoopbackMode>) -> bool {
        !can.take_interrupt_flags(Interrupts::rx_fifo_watermark(RxFifo::Fifo0))
            .is_empty()
    }

    /// RF0W comes with the frame that reaches the level, and again after the FIFO was emptied.
    fn watermark_at_its_level(board: &mut Board, mode: RxFifoMode) {
        const LEVEL: u8 = 5;
        let level = defmt::unwrap!(NonZeroU8::new(LEVEL));
        let mut can = loopback(board, RxFifoConfig::new(mode).with_watermark(level));
        for _ in 0..2 {
            for number in 0..LEVEL {
                defmt::assert!(!take_watermark(&mut can), "too early, at {}", number);
                checks::send(&mut can, number);
            }
            defmt::assert!(take_watermark(&mut can));
            checks::take_all(&mut can, 0..LEVEL);
            defmt::assert!(!take_watermark(&mut can));
        }
    }

    #[test]
    fn watermark_in_blocking_mode(mut board: Board) {
        watermark_at_its_level(&mut board, RxFifoMode::Blocking);
    }

    #[test]
    fn watermark_in_overwrite_mode(mut board: Board) {
        watermark_at_its_level(&mut board, RxFifoMode::Overwrite);
    }

    /// Without a watermark a full FIFO doesn't set RF0W.
    #[test]
    fn no_watermark_by_default(mut board: Board) {
        let mut can = loopback(&mut board, RxFifoConfig::default());
        for number in 0..ELEMENTS {
            checks::send(&mut can, number);
        }
        defmt::assert!(!take_watermark(&mut can));
    }
}
