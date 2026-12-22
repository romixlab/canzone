//! ID sweep on FDCAN1 (FEATURES.md Y7) in internal loopback, the checks are in `hil/id_sweep`. Needs only the board and
//! a probe: internal loopback doesn't drive the TX pin.
#![no_std]
#![no_main]

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::{FdCan, InternalLoopbackMode};
    use hil_b135::{Board, id_sweep_config};
    use hil_id_sweep::{Filters, loopback, set_filters};

    fn start(board: &mut Board, filters: Filters) -> FdCan<InternalLoopbackMode> {
        let mut can = id_sweep_config(board);
        set_filters(&mut can, filters);
        defmt::unwrap!(can.into_internal_loopback().map_err(|(e, _)| e))
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// Every ID of the sweep arrives without filters.
    #[test]
    fn every_id(mut board: Board) {
        loopback(&mut start(&mut board, Filters::Open), Filters::Open);
    }

    /// The filters take exactly their IDs, up to their edges.
    #[test]
    fn through_filters(mut board: Board) {
        loopback(&mut start(&mut board, Filters::Sweep), Filters::Sweep);
    }
}
