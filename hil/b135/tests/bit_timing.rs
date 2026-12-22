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
    use canzone::{ConfigMode, DataFieldSize, FdBitTiming, FdCan};
    use hil_b135::{Board, FDCAN_KERNEL_CLOCK_HZ, fdcan1_config, fifo_layout};

    use crate::checks::{self, timing};

    const CLOCK: u32 = FDCAN_KERNEL_CLOCK_HZ;
    const NOMINAL: [(u32, FdBitTiming); 4] = [
        (125_000, timing(CLOCK, 125_000, 1_000_000)),
        (250_000, timing(CLOCK, 250_000, 1_000_000)),
        (500_000, timing(CLOCK, 500_000, 1_000_000)),
        (1_000_000, timing(CLOCK, 1_000_000, 1_000_000)),
    ];
    const DATA: [(u32, FdBitTiming); 3] = [
        (1_000_000, timing(CLOCK, 500_000, 1_000_000)),
        (2_000_000, timing(CLOCK, 500_000, 2_000_000)),
        (4_000_000, timing(CLOCK, 500_000, 4_000_000)),
    ];

    /// FDCAN1 in Config mode with a TX FIFO and timestamps from TIM3, which runs at 1 MHz.
    fn config(board: &mut Board) -> FdCan<ConfigMode> {
        board.start_tim3();
        let layout = fifo_layout(board, DataFieldSize::_64Bytes, 0);
        let mut can = fdcan1_config(board, layout);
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
