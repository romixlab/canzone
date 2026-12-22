//! Single-wire CAN without transceivers (FEATURES.md Q4a, I4): FDCAN1 and FDCAN2 of one microcontroller as two nodes.
//! Not run by plain `cargo test`: `cargo test --test single_wire` needs jumpers.
//!
//! Wiring: join these pins of B129A on one short wire, nothing else on it:
//!
//! | Pin | Header | Function |
//! |---|---|---|
//! | PB9 | J1-5 | FDCAN1 TX, open drain |
//! | PD0 | J2-4 | FDCAN1 RX |
//! | PB13 | J2-17 | FDCAN2 TX, open drain |
//! | PB12 | J2-18 | FDCAN2 RX |
//! | +3V3 | J2-11 | through 1 kOhm |
//!
//! The transceiver stays in standby and its pins are not used, so the CAN connectors may stay connected.
#![no_std]
#![no_main]

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::config::FrameTransmissionConfig;
    use canzone::embassy::configure_pins;
    use canzone::{
        ConfigMode, DataBitTiming, FdCan, FdCanInstance, Id, NominalBitTiming, NormalOperationMode,
        RxFifo, StandardId, TxFrameHeader,
    };
    use embassy_time::{Duration, Instant, block_for};
    use hil_b129::{Board, pattern};

    const WIRING: &str = "PB9 (J1-5), PD0 (J2-4), PB13 (J2-17), PB12 (J2-18) on one wire, 1 kOhm to +3V3 (J2-11)";

    /// Frames in each direction at each bit rate.
    const FRAMES: usize = 50;

    /// Longer than any frame here, 1.1 ms for 8 bytes at 125 kbit/s.
    const FRAME_TIMEOUT: Duration = Duration::from_millis(10);

    /// Longer than the 11 recessive bits a node waits for before it takes part, 88 µs at 125 kbit/s, and than a recovery
    /// from bus-off, 1.4 ms at 1 Mbit/s, which a data rate that was too fast may cause.
    const JOIN_TIME: Duration = Duration::from_millis(5);

    type Node = FdCan<NormalOperationMode>;
    type Idle = FdCan<ConfigMode>;

    struct Rig {
        /// Keeps the transceiver in standby.
        _board: Board,
        one: Idle,
        two: Idle,
    }

    #[init]
    fn init() -> Rig {
        let mut board = Board::init();
        board.sleep();
        defmt::info!("wiring: {}", WIRING);
        let one = board.fdcan1_config();
        let two = defmt::unwrap!(board.instances.take_enabled(FdCanInstance::FdCan2));
        let two = defmt::unwrap!(two.into_config_mode());
        configure_pins!(
            tx_open_drain: board.peripherals.PB9.reborrow(),
            rx: board.peripherals.PD0.reborrow()
        );
        configure_pins!(
            tx_open_drain: board.peripherals.PB13.reborrow(),
            rx: board.peripherals.PB12.reborrow()
        );
        Rig {
            _board: board,
            one,
            two,
        }
    }

    /// 12 quanta per bit of the 12 MHz kernel clock and the prescaler, the sample point at 83 %.
    fn nominal(prescaler: u16) -> NominalBitTiming {
        defmt::unwrap!(NominalBitTiming::new(prescaler, 9, 2, 2))
    }

    /// Both nodes on the wire.
    fn join(
        mut one: Idle,
        mut two: Idle,
        nominal: NominalBitTiming,
        data: DataBitTiming,
    ) -> (Node, Node) {
        for can in [&mut one, &mut two] {
            can.set_nominal_bit_timing(nominal);
            can.set_data_bit_timing(data);
            can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
        }
        let mut one = defmt::unwrap!(one.into_normal().map_err(|(e, _)| e));
        let mut two = defmt::unwrap!(two.into_normal().map_err(|(e, _)| e));
        block_for(JOIN_TIME);
        // reading resets the count of errors, the transmit and receive error counters may still show an earlier rate
        one.error_counters();
        two.error_counters();
        (one, two)
    }

    fn leave(one: Node, two: Node) -> (Idle, Idle) {
        (
            defmt::unwrap!(one.into_config_mode().map_err(|(e, _)| e)),
            defmt::unwrap!(two.into_config_mode().map_err(|(e, _)| e)),
        )
    }

    fn id(raw: u16) -> Id {
        Id::Standard(defmt::unwrap!(StandardId::new(raw)))
    }

    /// Takes the next frame out of the RX FIFO, waits for it up to [FRAME_TIMEOUT].
    fn next_frame(can: &mut Node, data: &mut [u8; 64]) -> Option<(Id, usize)> {
        let deadline = Instant::now() + FRAME_TIMEOUT;
        while Instant::now() < deadline {
            if let Some((header, len)) = defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, data)) {
                return Some((header.id, len));
            }
        }
        None
    }

    /// Sends [FRAMES] frames one by one and returns how many arrived intact before the first that did not.
    fn transfer(from: &mut Node, to: &mut Node, header: fn(Id) -> TxFrameHeader, len: usize) -> usize {
        for n in 0..FRAMES {
            let id = id(n as u16 * 41);
            let sent = pattern(n, len);
            defmt::unwrap!(from.transmit(header(id), &sent[..len]));
            let mut data = [0; 64];
            if next_frame(to, &mut data) != Some((id, len)) || data != sent {
                return n;
            }
        }
        FRAMES
    }

    /// Frames that arrived in both directions, and whether neither node saw an error.
    fn exchange(
        one: &mut Node,
        two: &mut Node,
        header: fn(Id) -> TxFrameHeader,
        len: usize,
    ) -> (usize, bool) {
        let arrived = transfer(one, two, header, len) + transfer(two, one, header, len);
        // the last ACK and end of frame
        block_for(JOIN_TIME);
        let clean = [one, two].into_iter().all(|can| {
            let counters = can.error_counters();
            let status = can.protocol_status();
            defmt::debug!("{} {}", status, counters);
            counters.error_logging == 0
        });
        (arrived, clean)
    }

    /// Classic frames at up to 1 Mbit/s.
    #[test]
    fn nominal_rates(rig: Rig) {
        let Rig {
            _board,
            mut one,
            mut two,
        } = rig;
        let data = defmt::unwrap!(DataBitTiming::new(1, 9, 2, 2));
        for (kbps, prescaler) in [(125, 8), (250, 4), (500, 2), (1000, 1)] {
            let (mut node_1, mut node_2) = join(one, two, nominal(prescaler), data);
            let (arrived, clean) = exchange(&mut node_1, &mut node_2, TxFrameHeader::classic, 8);
            defmt::assert!(
                arrived == 2 * FRAMES && clean,
                "single wire FAIL: {} kbit/s, {} of {} frames, no errors: {}; wiring: {}",
                kbps,
                arrived,
                2 * FRAMES,
                clean,
                WIRING
            );
            defmt::info!("single wire PASS: {} kbit/s, {} frames", kbps, arrived);
            (one, two) = leave(node_1, node_2);
        }
    }

    /// FD frames with a data phase of 2 Mbit/s. Faster ones are only tried, their result is for boards/nucleo.md.
    #[test]
    fn data_rates(rig: Rig) {
        let Rig {
            _board,
            mut one,
            mut two,
        } = rig;
        // quanta before and after the sample point
        for (mbps, seg1, seg2, required) in [(2, 4, 1, true), (3, 2, 1, false), (4, 1, 1, false)] {
            let data = defmt::unwrap!(DataBitTiming::new(1, seg1, seg2, 1));
            let (mut node_1, mut node_2) = join(one, two, nominal(1), data);
            let (arrived, clean) = exchange(&mut node_1, &mut node_2, TxFrameHeader::fd_brs, 64);
            let passed = arrived == 2 * FRAMES && clean;
            defmt::assert!(
                passed || !required,
                "single wire FAIL: data at {} Mbit/s, {} of {} frames, no errors: {}; wiring: {}",
                mbps,
                arrived,
                2 * FRAMES,
                clean,
                WIRING
            );
            defmt::info!(
                "single wire {}: data at {} Mbit/s, {} of {} frames, no errors: {}",
                if passed { "PASS" } else { "too fast" },
                mbps,
                arrived,
                2 * FRAMES,
                clean
            );
            (one, two) = leave(node_1, node_2);
        }
    }

    /// Both nodes send at once: the lower IDs win and no frame is lost, which needs a wire that one node can pull low
    /// while the other lets it go.
    #[test]
    fn arbitration(rig: Rig) {
        let Rig { _board, one, two } = rig;
        let data = defmt::unwrap!(DataBitTiming::new(1, 9, 2, 2));
        // a frame of 8 bytes takes about 230 µs at 500 kbit/s, longer than it takes to queue the others
        let (mut low, mut high) = join(one, two, nominal(2), data);
        for n in 0..3 {
            defmt::unwrap!(low.transmit(TxFrameHeader::classic(id(0x200 + n)), &[0x55; 8]));
        }
        for n in 0..3 {
            defmt::unwrap!(high.transmit(TxFrameHeader::classic(id(0x100 + n)), &[0x55; 8]));
        }
        let deadline = Instant::now() + FRAME_TIMEOUT;
        while !high.is_idle() {
            defmt::assert!(
                Instant::now() < deadline,
                "single wire FAIL: the lower IDs were not sent; wiring: {}",
                WIRING
            );
        }
        defmt::assert!(
            !low.is_idle(),
            "single wire FAIL: the higher IDs were sent before the lower ones"
        );
        for n in 0..3 {
            for (can, first) in [(&mut low, 0x100), (&mut high, 0x200)] {
                let mut data = [0; 64];
                defmt::assert_eq!(
                    next_frame(can, &mut data),
                    Some((id(first + n), 8)),
                    "single wire FAIL: a frame was lost"
                );
            }
        }
        block_for(JOIN_TIME);
        for can in [&mut low, &mut high] {
            let counters = can.error_counters();
            defmt::assert_eq!(
                counters.error_logging,
                0,
                "single wire FAIL: bus errors"
            );
        }
        defmt::info!("single wire PASS: 6 frames, the lower IDs first");
    }
}
