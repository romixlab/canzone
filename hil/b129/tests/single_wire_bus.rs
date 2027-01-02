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

    use crate::single_wire::{contend, listen, listen_numbered, send, send_against, send_numbered};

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

    /// Against the other board's `contend_with_other`.
    #[test]
    #[timeout(90)]
    fn contend_with_other(mut board: Board) {
        contend(config(&mut board), 0x123, 0x122);
    }

    /// For an error injector on the wire, about 5 minutes.
    #[test]
    #[timeout(340)]
    fn send_for_injector(mut board: Board) {
        send_numbered(config(&mut board));
    }

    /// For an error injector on the wire, about 5 minutes.
    #[test]
    #[timeout(340)]
    fn listen_for_injector(mut board: Board) {
        listen_numbered(config(&mut board));
    }

    /// Two senders at once: an arbitration on most frames, about 5 minutes.
    #[test]
    #[timeout(340)]
    fn send_against_other(mut board: Board) {
        send_against(config(&mut board), true);
    }

    /// As [send_against_other], without the transmit pause: only a higher priority gets between the frames.
    #[test]
    #[timeout(340)]
    fn send_against_without_pause(mut board: Board) {
        send_against(config(&mut board), false);
    }
}
