//! A new message RAM layout for one instance while another one keeps running (FEATURES.md R3), in internal loopback.
//! Needs only the board and a probe: internal loopback doesn't use the pins.
#![no_std]
#![no_main]

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::config::FrameTransmissionConfig;
    use canzone::{
        ConfigMode, DataBitTiming, DataFieldSize, Error, FdCan, FdCanInstance,
        InternalLoopbackMode, MessageRamBuilder, MessageRamBuilderError, MessageRamLayout,
        NominalBitTiming, RamBuilderInitialState, RxFifo, TxFrameHeader,
    };
    use embassy_time::Instant;
    use hil_b135::{Board, FRAME_TIMEOUT, IDS, classic, pattern, receive};

    /// TX FIFO elements of every layout here.
    const TX_FIFO: u8 = 8;

    /// 4 standard filters, the RX FIFOs with the given lengths and a TX FIFO, elements of `size`.
    fn build(
        builder: MessageRamBuilder<RamBuilderInitialState>,
        fifo0: u8,
        fifo1: u8,
        size: DataFieldSize,
    ) -> Result<
        (MessageRamLayout, MessageRamBuilder<RamBuilderInitialState>),
        MessageRamBuilderError,
    > {
        builder
            .allocate_11bit_filters(4)
            .and_then(|b| b.allocate_29bit_filters(0))
            .and_then(|b| b.allocate_rx_fifo0_buffers(fifo0, size))
            .and_then(|b| b.allocate_rx_fifo1_buffers(fifo1, size))
            .map(|b| b.skip_dedicated_buffers())
            .and_then(|b| b.allocate_tx_event_fifo_buffers(0))
            .map(|b| b.tx_buffer_element_size(size))
            .and_then(|b| b.allocate_fifo_or_queue(TX_FIFO))
            .and_then(|b| b.allocate_triggers(0))
    }

    /// `instance` in Config mode at 1 Mbit/s nominal and 4 Mbit/s data, without a layout.
    fn configured(board: &mut Board, instance: FdCanInstance) -> FdCan<ConfigMode> {
        let can = defmt::unwrap!(board.instances.take_enabled(instance));
        let mut can = defmt::unwrap!(can.into_config_mode());
        can.set_nominal_bit_timing(defmt::unwrap!(NominalBitTiming::new(1, 47, 16, 16)));
        can.set_data_bit_timing(defmt::unwrap!(DataBitTiming::new(1, 11, 4, 4)));
        can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
        can
    }

    fn wait_idle(can: &FdCan<InternalLoopbackMode>) {
        let deadline = Instant::now() + FRAME_TIMEOUT * u32::from(TX_FIFO);
        while !can.is_idle() {
            defmt::assert!(Instant::now() < deadline, "TX did not complete");
        }
    }

    /// Takes classic frame number `n` out of FIFO0 and checks it.
    fn expect_frame(can: &mut FdCan<InternalLoopbackMode>, n: usize) {
        let mut buf = [0u8; 8];
        let (header, copied) = receive(can, RxFifo::Fifo0, &mut buf);
        defmt::assert_eq!((header.id, copied), (IDS[n % IDS.len()], 8), "frame {}", n);
        defmt::assert_eq!(buf[..], pattern(n, 8)[..8], "frame {}", n);
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// FDCAN2 gets a smaller and a larger layout in turn while FDCAN1 sends: every frame of both arrives intact.
    #[test]
    fn other_instance_keeps_running(mut board: Board) {
        let builder = defmt::unwrap!(board.builder.take());
        let (l1, builder) = defmt::unwrap!(build(builder, 8, 0, DataFieldSize::_8Bytes).ok());
        let (l2, _) = defmt::unwrap!(build(builder, 8, 0, DataFieldSize::_8Bytes).ok());
        let mut can1 = configured(&mut board, FdCanInstance::FdCan1);
        let mut can2 = configured(&mut board, FdCanInstance::FdCan2);
        defmt::unwrap!(can1.set_layout(l1));
        defmt::unwrap!(can2.set_layout(l2));
        let mut can1 = defmt::unwrap!(can1.into_internal_loopback());
        let mut can2 = defmt::unwrap!(can2.into_internal_loopback());

        for round in 0..20usize {
            let first = round * usize::from(TX_FIFO);
            for n in first..first + usize::from(TX_FIFO) {
                defmt::unwrap!(can1.transmit(classic(IDS[n % IDS.len()]), &pattern(n, 8)[..8]));
            }

            let mut config = defmt::unwrap!(can2.into_config_mode().map_err(|(e, _)| e));
            let (fifo0, size) = if round % 2 == 0 {
                (64, DataFieldSize::_64Bytes)
            } else {
                (4, DataFieldSize::_8Bytes)
            };
            let (layout, _) =
                defmt::unwrap!(build(config.layout_builder(), fifo0, 0, size).ok());
            defmt::unwrap!(config.set_layout(layout));
            can2 = defmt::unwrap!(config.into_internal_loopback());
            defmt::assert!(!can1.is_idle(), "FDCAN1 was done before the new layout");
            defmt::unwrap!(can2.transmit(classic(IDS[round % IDS.len()]), &pattern(round, 8)[..8]));
            expect_frame(&mut can2, round);

            for n in first..first + usize::from(TX_FIFO) {
                expect_frame(&mut can1, n);
            }
            wait_idle(&can1);
        }
        defmt::assert!(!can1.take_rx_fifo_message_lost(RxFifo::Fifo0));
    }

    /// Two instances build in the same free words: the second one to set its layout is refused, and frames waiting in
    /// the first one stay intact.
    #[test]
    fn overlapping_layout_is_refused(mut board: Board) {
        let mut can2 = configured(&mut board, FdCanInstance::FdCan2);
        let mut can3 = configured(&mut board, FdCanInstance::FdCan3);
        let (l2, _) =
            defmt::unwrap!(build(can2.layout_builder(), 8, 0, DataFieldSize::_8Bytes).ok());
        let (l3, _) =
            defmt::unwrap!(build(can3.layout_builder(), 8, 0, DataFieldSize::_8Bytes).ok());
        defmt::unwrap!(can2.set_layout(l2));
        let mut can2 = defmt::unwrap!(can2.into_internal_loopback());
        for n in 0..4 {
            defmt::unwrap!(can2.transmit(classic(IDS[n % IDS.len()]), &pattern(n, 8)[..8]));
        }
        wait_idle(&can2);

        defmt::assert_eq!(can3.set_layout(l3), Err(Error::LayoutOverlaps));
        // built again, it fits next to the other one
        let (l3, _) =
            defmt::unwrap!(build(can3.layout_builder(), 8, 0, DataFieldSize::_8Bytes).ok());
        defmt::unwrap!(can3.set_layout(l3));
        let mut can3 = defmt::unwrap!(can3.into_internal_loopback());
        defmt::unwrap!(can3.transmit(classic(IDS[5]), &pattern(5, 8)[..8]));
        expect_frame(&mut can3, 5);
        for n in 0..4 {
            expect_frame(&mut can2, n);
        }
    }

    /// The words of two instances, given back, hold one layout that is larger than either had, up to its last element.
    #[test]
    fn released_regions_join(mut board: Board) {
        let builder = defmt::unwrap!(board.builder.take());
        let (l1, builder) = defmt::unwrap!(build(builder, 48, 0, DataFieldSize::_64Bytes).ok());
        let (l2, _) = defmt::unwrap!(build(builder, 48, 0, DataFieldSize::_64Bytes).ok());
        let mut can1 = configured(&mut board, FdCanInstance::FdCan1);
        let mut can2 = configured(&mut board, FdCanInstance::FdCan2);
        defmt::unwrap!(can1.set_layout(l1));
        defmt::unwrap!(can2.set_layout(l2));

        let too_large = build(can2.layout_builder(), 64, 64, DataFieldSize::_64Bytes);
        defmt::assert!(matches!(
            too_large,
            Err(MessageRamBuilderError::OutOfMemory)
        ));
        defmt::unwrap!(can1.release_layout());
        let (large, _) =
            defmt::unwrap!(build(can2.layout_builder(), 64, 64, DataFieldSize::_64Bytes).ok());
        defmt::unwrap!(can2.set_layout(large));

        let mut can2 = defmt::unwrap!(can2.into_internal_loopback());
        for n in 0..64 {
            wait_idle(&can2);
            let header = TxFrameHeader::fd_brs(IDS[n % IDS.len()]);
            defmt::unwrap!(can2.transmit(header, &pattern(n, 64)));
        }
        for n in 0..64 {
            let mut buf = [0u8; 64];
            let (header, copied) = receive(&mut can2, RxFifo::Fifo0, &mut buf);
            defmt::assert_eq!((header.id, copied), (IDS[n % IDS.len()], 64));
            defmt::assert_eq!(buf, pattern(n, 64), "frame {}", n);
        }
    }
}
