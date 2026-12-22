//! Sleep, wake-up, async mode changes and the clock divider on FDCAN1 (FEATURES.md M7, M8, I6), the checks are in
//! `hil/power.rs` and `hil/bit_timing.rs`. They need only the board and a probe.
//!
//! `bus_activity_wakes` drives the bus: **isolate it from other nodes**. It needs no terminator and no second node.
#![no_std]
#![no_main]

#[cfg(test)]
#[path = "../../bit_timing.rs"]
mod bit_timing;
#[cfg(test)]
#[path = "../../power.rs"]
mod checks;

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::config::{ClockDivider, TimestampSource};
    use canzone::{ConfigMode, DataFieldSize, Error, FdBitTiming, FdCan};
    use embassy_stm32::gpio::{Input, Level, Output, Pull, Speed};
    use embassy_stm32::pac::{EXTI, RCC, SYSCFG};
    use embassy_time::{Duration, block_for};
    use hil_b135::{Board, FDCAN_KERNEL_CLOCK_HZ, fdcan1_config, fifo_layout};

    use crate::bit_timing::{self, timing};
    use crate::checks;

    /// The kernel clock divided by 2.
    const CLOCK: u32 = FDCAN_KERNEL_CLOCK_HZ / 2;
    const NOMINAL: [(u32, FdBitTiming); 2] = [
        (250_000, timing(CLOCK, 250_000, 1_000_000)),
        (500_000, timing(CLOCK, 500_000, 1_000_000)),
    ];
    const DATA: [(u32, FdBitTiming); 1] = [(1_000_000, timing(CLOCK, 500_000, 1_000_000))];

    /// The EXTI line of the RX pin, PB8.
    const RX_LINE: usize = 8;

    /// FDCAN1 in Config mode with a TX FIFO and RX FIFO0 of 8 elements each.
    fn config(board: &mut Board) -> FdCan<ConfigMode> {
        let layout = fifo_layout(board, DataFieldSize::_64Bytes, 0);
        fdcan1_config(board, layout)
    }

    /// FDCAN1 as in [config] on the divided clock, with timestamps from TIM3, which runs at 1 MHz.
    fn divided(board: &mut Board) -> FdCan<ConfigMode> {
        board.start_tim3();
        defmt::unwrap!(board.instances.set_clock_divider(ClockDivider::_2));
        let mut can = config(board);
        can.set_timestamp_counter_source(TimestampSource::FromTIM3);
        can
    }

    /// Watches PB8 for falling edges. No interrupt: its vector stays masked in the NVIC.
    fn watch_rx() {
        SYSCFG
            .exticr(RX_LINE / 4)
            .modify(|w| w.set_exti(RX_LINE % 4, 1)); // port B
        EXTI.ftsr(0).modify(|w| w.set_line(RX_LINE, true));
        EXTI.pr(0).write(|w| w.set_line(RX_LINE, true));
        EXTI.imr(0).modify(|w| w.set_line(RX_LINE, true));
    }

    fn rx_fell() -> bool {
        EXTI.pr(0).read().line(RX_LINE)
    }

    /// Resets all instances behind the driver's back.
    fn reset_fdcan() {
        RCC.apb1hrstr().modify(|w| w.set_fdcanrst(true));
        RCC.apb1hrstr().modify(|w| w.set_fdcanrst(false));
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    #[test]
    fn pending_frames_are_sent_first(mut board: Board) {
        checks::pending_frames_are_sent_first(config(&mut board));
    }

    #[test]
    fn cancelled_frames_are_not_sent(mut board: Board) {
        checks::cancelled_frames_are_not_sent(config(&mut board));
    }

    #[test]
    fn giving_up_keeps_it_awake(mut board: Board) {
        checks::giving_up_keeps_it_awake(config(&mut board));
    }

    #[test]
    fn config_mode_drops_pending_frames(mut board: Board) {
        checks::config_mode_drops_pending_frames(config(&mut board));
    }

    #[test]
    fn async_mode_changes(mut board: Board) {
        checks::async_mode_changes(config(&mut board));
    }

    #[test]
    fn reset_during_sleep(mut board: Board) {
        checks::reset_during_sleep(config(&mut board), reset_fdcan);
    }

    /// The divider is back after the reset.
    #[test]
    fn reset_during_sleep_on_the_divided_clock(mut board: Board) {
        let can = checks::reset_during_sleep(divided(&mut board), reset_fdcan);
        bit_timing::nominal_rates(can, &NOMINAL);
    }

    /// Frames take the time of the divided clock.
    #[test]
    fn divided_clock_nominal_rates(mut board: Board) {
        bit_timing::nominal_rates(divided(&mut board), &NOMINAL);
    }

    #[test]
    fn divided_clock_data_rates(mut board: Board) {
        bit_timing::data_rates(divided(&mut board), 500_000, &DATA);
    }

    /// The divider changes only while no instance is in use.
    #[test]
    fn divider_needs_all_instances(mut board: Board) {
        let can = config(&mut board);
        defmt::assert_eq!(
            board.instances.set_clock_divider(ClockDivider::_2),
            Err(Error::MissingInstance)
        );
        board
            .instances
            .put_back(defmt::unwrap!(can.into_powered_down()));
        defmt::assert_eq!(
            board.instances.set_clock_divider(ClockDivider::_2),
            Ok(())
        );
    }

    /// The steps of the [canzone::power] documentation. The TX pin as an output makes the bus dominant in place of
    /// another node, the transceiver shows it on RX.
    #[test]
    fn bus_activity_wakes(mut board: Board) {
        board.connect_fdcan1_pins();
        let can = config(&mut board);
        let can = defmt::unwrap!(can.into_external_loopback());
        block_for(Duration::from_millis(5));
        let sleeping = defmt::unwrap!(can.into_sleep());
        {
            let rx = Input::new(board.peripherals.PB8.reborrow(), Pull::None);
            let mut tx = Output::new(
                board.peripherals.PB9.reborrow(),
                Level::High,
                Speed::VeryHigh,
            );
            block_for(Duration::from_micros(100));
            watch_rx();
            defmt::assert!(rx.is_high(), "bus not idle");
            block_for(Duration::from_millis(1));
            defmt::assert!(!rx_fell(), "edge on an idle bus");

            tx.set_low();
            block_for(Duration::from_micros(100));
            tx.set_high();
            block_for(Duration::from_micros(100));
            defmt::assert!(rx_fell(), "no edge from the bus");
        }
        board.connect_fdcan1_pins();
        let mut can = defmt::unwrap!(sleeping.wake());
        checks::works(&mut can);
    }
}
