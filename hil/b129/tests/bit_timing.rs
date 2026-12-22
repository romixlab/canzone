//! Bit timings of the calculator on FDCAN1 (FEATURES.md T3, T4) in internal loopback, the checks are in
//! `hil/bit_timing.rs`. Needs only the board and a probe: internal loopback doesn't drive the TX pin.
#![no_std]
#![no_main]

#[cfg(test)]
#[path = "../../bit_timing.rs"]
mod checks;

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::config::TimestampSource;
    use canzone::{ConfigMode, FdBitTiming, FdCan};
    use hil_b129::{Board, FDCAN_KERNEL_CLOCK_HZ};

    use crate::checks::{self, timing};

    const CLOCK: u32 = FDCAN_KERNEL_CLOCK_HZ;
    const NOMINAL: [(u32, FdBitTiming); 4] = [
        (125_000, timing(CLOCK, 125_000, 1_000_000)),
        (250_000, timing(CLOCK, 250_000, 1_000_000)),
        (500_000, timing(CLOCK, 500_000, 1_000_000)),
        (1_000_000, timing(CLOCK, 1_000_000, 1_000_000)),
    ];
    const DATA: [(u32, FdBitTiming); 2] = [
        (1_000_000, timing(CLOCK, 500_000, 1_000_000)),
        (2_000_000, timing(CLOCK, 500_000, 2_000_000)),
    ];

    /// FDCAN1 in Config mode with timestamps from TIM3, which runs at 1 MHz.
    fn config(board: &mut Board) -> FdCan<ConfigMode> {
        board.start_tim3();
        let mut can = board.fdcan1_config();
        can.set_timestamp_counter_source(TimestampSource::FromTIM3);
        can
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    #[test]
    fn nominal_rates(mut board: Board) {
        checks::nominal_rates(config(&mut board), &NOMINAL);
    }

    #[test]
    fn data_rates(mut board: Board) {
        checks::data_rates(config(&mut board), 500_000, &DATA);
    }
}
