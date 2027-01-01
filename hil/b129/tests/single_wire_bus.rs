//! Known CAN FD frames on the second bus, one open-drain wire, see `hil/single_wire.rs`. Not run by plain `cargo test`.
#![no_std]
#![no_main]

#[cfg(test)]
#[path = "../../single_wire.rs"]
mod single_wire;

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::{ConfigMode, FdCan, FdCanInstance};
    use hil_b129::Board;

    use crate::single_wire::{listen, send};

    fn config(board: &mut Board) -> FdCan<ConfigMode> {
        canzone::embassy::configure_pins!(
            tx_open_drain: board.peripherals.PB6.reborrow(),
            rx: board.peripherals.PB5.reborrow()
        );
        let can = defmt::unwrap!(board.instances.take_enabled(FdCanInstance::FdCan2));
        defmt::unwrap!(can.into_config_mode())
    }

    #[init]
    fn init() -> Board {
        Board::init_pll()
    }

    #[test]
    #[timeout(90)]
    fn send_known(mut board: Board) {
        send(config(&mut board));
    }

    #[test]
    #[timeout(90)]
    fn listen_known(mut board: Board) {
        listen(config(&mut board));
    }
}
