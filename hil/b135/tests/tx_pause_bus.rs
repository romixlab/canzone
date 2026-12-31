//! B135B and the transmit pause on a real CAN bus (FEATURES.md X7), see `hil/tx_pause.rs`. Not run by plain `cargo test`:
//! B129A is the other node, run both sides with `hil/run-bus.sh pause_129 pause_135`.
//!
//! It leaves the relay of the terminator as it is.
#![no_std]
#![no_main]

#[cfg(test)]
#[path = "../../tx_pause.rs"]
mod tx_pause;

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::{ConfigMode, DataFieldSize, FdCan};
    use hil_b135::{Board, fdcan1_config, fifo_layout};

    use crate::tx_pause::{flood, wait_for_turns};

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
    fn flood_without_pause(mut board: Board) {
        flood(config(&mut board), false);
    }

    #[test]
    fn flood_with_pause(mut board: Board) {
        flood(config(&mut board), true);
    }

    #[test]
    #[timeout(60)]
    fn wait(mut board: Board) {
        wait_for_turns(config(&mut board));
    }
}
