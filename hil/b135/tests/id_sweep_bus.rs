//! ID sweep of B135B on a real CAN bus with a second node (FEATURES.md Y7), the checks are in `hil/id_sweep`. Not run by
//! plain `cargo test`: the tests need the other node.
//!
//! Wiring: CAN_H, CAN_L and GND to the other node, 120 ohm at both ends (B135B has a relay, the test `terminate_on` of
//! `bus` closes it), no other node on the bus. Classic CAN at 1 Mbit/s. The other node is one of:
//!
//! - B129A: run both sides with `hil/run-bus.sh ids_129_to_135 ids_135_to_129 ids_129_to_135_filtered
//!   ids_135_to_129_filtered`.
//! - a USB-CAN adapter on the PC with `hil/host`, see there.
#![no_std]
#![no_main]

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::{FdCan, NormalOperationMode};
    use hil_b135::{Board, id_sweep_config};
    use hil_id_sweep::{Filters, receive, send, set_filters};

    /// FDCAN1 on the bus at 1 Mbit/s.
    fn start(board: &mut Board, filters: Filters) -> FdCan<NormalOperationMode> {
        defmt::info!("wiring: CAN_H, CAN_L, GND to the other node, 120 ohm at both ends");
        board.connect_fdcan1_pins();
        let mut can = id_sweep_config(board);
        set_filters(&mut can, filters);
        defmt::unwrap!(can.into_normal().map_err(|(e, _)| e))
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// Sends the sweep. The other node listens already.
    #[test]
    fn send_ids(mut board: Board) {
        send(&mut start(&mut board, Filters::Open));
    }

    /// Receives every ID of the sweep.
    #[test]
    #[timeout(60)]
    fn receive_every_id(mut board: Board) {
        receive(&mut start(&mut board, Filters::Open), Filters::Open);
    }

    /// Receives exactly the IDs the filters take, up to their edges.
    #[test]
    #[timeout(60)]
    fn receive_through_filters(mut board: Board) {
        receive(&mut start(&mut board, Filters::Sweep), Filters::Sweep);
    }
}
