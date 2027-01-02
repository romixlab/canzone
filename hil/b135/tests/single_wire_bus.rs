//! Known CAN FD frames on the second bus, one open-drain wire, see `hil/single_wire.rs`. Not run by plain `cargo test`.
#![no_std]
#![no_main]

#[cfg(test)]
#[path = "../../single_wire.rs"]
mod single_wire;

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::config::ClockDivider;
    use canzone::{ConfigMode, FdCan, FdCanInstance};
    use canzone::{DataFieldSize, MessageRamBuilder, MessageRamLayout, RamBuilderInitialState};
    use embassy_stm32::gpio::Flex;
    use hil_b135::Board;

    use crate::single_wire::{contend, listen, listen_numbered, send, send_against, send_numbered};

    fn config(board: &mut Board) -> FdCan<ConfigMode> {
        // the board ties PB3 to TX and PA7 to RX, and PB3 leaves the reset as an output of the debugger
        Flex::new(board.peripherals.PB3.reborrow()).set_as_analog();
        Flex::new(board.peripherals.PA7.reborrow()).set_as_analog();
        canzone::embassy::configure_pins!(
            tx_open_drain: board.peripherals.PG9.reborrow(),
            rx: board.peripherals.PD12.reborrow()
        );
        // the builder goes from one controller to the next, and the CCU is bypassed
        defmt::unwrap!(board.instances.set_clock_divider(ClockDivider::_1));
        let builder = defmt::unwrap!(board.builder.take());
        let (_, builder) = layout(builder, 0);
        let (_, builder) = layout(builder, 0);
        let (layout, _) = layout(builder, 8);
        let can = defmt::unwrap!(board.instances.take_enabled(FdCanInstance::FdCan3));
        let mut can = defmt::unwrap!(can.into_config_mode());
        defmt::unwrap!(can.set_layout(layout));
        can
    }

    /// The message RAM of the next controller: `elements` in FIFO 0 and in the TX FIFO.
    fn layout(
        builder: MessageRamBuilder<RamBuilderInitialState>,
        elements: u8,
    ) -> (MessageRamLayout, MessageRamBuilder<RamBuilderInitialState>) {
        let size = DataFieldSize::_64Bytes;
        defmt::unwrap!(
            builder
                .allocate_11bit_filters(0)
                .and_then(|b| b.allocate_29bit_filters(0))
                .and_then(|b| b.allocate_rx_fifo0_buffers(elements, size))
                .and_then(|b| b.allocate_rx_fifo1_buffers(0, size))
                .map(|b| b.skip_dedicated_buffers())
                .and_then(|b| b.allocate_tx_event_fifo_buffers(0))
                .map(|b| b.tx_buffer_element_size(size))
                .and_then(|b| b.allocate_fifo_or_queue(elements))
                .and_then(|b| b.allocate_triggers(0))
                .ok()
        )
    }

    #[init]
    fn init() -> Board {
        Board::init()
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
        contend(config(&mut board), 0x122, 0x123);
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
