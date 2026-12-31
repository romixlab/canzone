//! B135B sweeps the offset of its transceiver delay compensation on a real CAN bus (FEATURES.md T2), see
//! `hil/tdc_sweep.rs`. Not run by plain `cargo test`: B129A acknowledges the frames, run both sides with
//! `hil/run-bus.sh tdc_129 tdc_135`.
//!
//! It leaves the relay of the terminator as it is.
#![no_std]
#![no_main]

#[cfg(test)]
#[path = "../../tdc_sweep.rs"]
mod tdc_sweep;

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::{ConfigMode, DataFieldSize, FdCan};
    use hil_b135::{Board, fdcan1_config, fifo_layout};

    use crate::tdc_sweep::{RATES, listen, sweep};

    fn config(board: &mut Board) -> FdCan<ConfigMode> {
        board.connect_fdcan1_pins();
        let layout = fifo_layout(board, DataFieldSize::_64Bytes, 0);
        fdcan1_config(board, layout)
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    #[test]
    #[timeout(60)]
    fn sweep_2m(mut board: Board) {
        sweep(config(&mut board), RATES[0]);
    }

    #[test]
    #[timeout(60)]
    fn listen_2m(mut board: Board) {
        listen(config(&mut board), RATES[0]);
    }

    #[test]
    #[timeout(60)]
    fn sweep_4m(mut board: Board) {
        sweep(config(&mut board), RATES[1]);
    }

    #[test]
    #[timeout(60)]
    fn listen_4m(mut board: Board) {
        listen(config(&mut board), RATES[1]);
    }

    #[test]
    #[timeout(60)]
    fn sweep_8m(mut board: Board) {
        sweep(config(&mut board), RATES[2]);
    }

    #[test]
    #[timeout(60)]
    fn listen_8m(mut board: Board) {
        listen(config(&mut board), RATES[2]);
    }
}
