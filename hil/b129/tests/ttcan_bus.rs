//! B129A as a node without TTCAN hardware in a time-triggered network (FEATURES.md M9, docs/ttcan.md). Not run by
//! plain `cargo test`: B135B is the time master, run both sides with `hil/run-bus.sh ttcan`.
//!
//! It takes the start of each cycle from the receive timestamp of the reference message and requests its frame a fixed
//! time later. It prints what it saw, and fails only if no reference message comes at all.
#![no_std]
#![no_main]

#[cfg(test)]
#[path = "../../ttcan.rs"]
mod report;

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::config::{FrameTransmissionConfig, TimestampSource};
    use canzone::fdcan::NormalOperationMode;
    use canzone::pac::message_ram::FrameFormat;
    use canzone::{FdCan, Id, RxFifo, StandardId, TimestampExtender, TxFrameHeader};
    use hil_b129::Board;
    use hil_common::FIRST_FRAME_TIMEOUT_MS;
    use hil_common::ttcan::{
        CycleStats, END_MS, MASTER_ID, NODE_ID, NODE_LATE_US_MAX, NODE_REQUEST_US, NODE_WINDOW_US,
        REFERENCE_ID, RESTARTS, STOP_US_MIN, Sender,
    };

    use crate::report::print_phases;

    /// A stop of the time master, as seen here. Times in µs.
    #[derive(Clone, Copy, Default)]
    struct Stop {
        /// From the last reference message before the stop to the first one after it.
        silence: u64,
        /// The first reference message after it.
        first_reference: u64,
        /// From that one to the first frame of B135B.
        master_back: Option<u64>,
        /// From that one to the first frame of this board.
        node_back: Option<u64>,
    }

    /// Room for a few unexpected ones.
    const STOPS_MAX: usize = RESTARTS + 11;

    /// The frame of this board in the cycle that runs.
    #[derive(Clone, Copy)]
    enum Own {
        /// Nothing more to do until the next reference message.
        Done,
        /// To be requested at this time.
        Due(u64),
        /// Requested, to be off the bus at this time.
        Requested(u64),
    }

    struct Node {
        can: FdCan<NormalOperationMode>,
        time: TimestampExtender,
        phases: [CycleStats; 2],
        /// The second phase begins with the first stop.
        phase: usize,
        last_reference: Option<u64>,
        own: Own,
        sent: u8,
        stops: [Stop; STOPS_MAX],
        stop_count: usize,
        /// Cycles without a request, because the loop came too late.
        skipped: u32,
        /// Requests that were still pending at the end of the window.
        cancelled: u32,
        /// Reference messages that were CAN FD frames, and with bit rate switching.
        fd_references: u32,
        brs_references: u32,
    }

    impl Node {
        fn start(board: &mut Board) -> Self {
            board.start_tim3();
            board.connect_fdcan1_pins();
            let mut can = board.fdcan1_config();
            can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
            can.set_timestamp_counter_source(TimestampSource::FromTIM3);
            // A repeated frame could leave its window.
            can.set_automatic_retransmit(false);
            let can = defmt::unwrap!(can.into_normal().map_err(|(e, _)| e));
            Self {
                time: TimestampExtender::new(can.timestamp_counter()),
                can,
                phases: [CycleStats::default(); 2],
                phase: 0,
                last_reference: None,
                own: Own::Done,
                sent: 0,
                stops: [Stop::default(); STOPS_MAX],
                stop_count: 0,
                skipped: 0,
                cancelled: 0,
                fd_references: 0,
                brs_references: 0,
            }
        }

        fn now(&mut self) -> u64 {
            self.time.now(self.can.timestamp_counter())
        }

        /// The time of a stamp of a frame that is complete.
        fn time_of(&mut self, stamp: u16) -> u64 {
            self.time.extend(self.can.timestamp_counter(), stamp)
        }

        fn receive(&mut self) {
            let mut data = [0; 64];
            let frame = self.can.receive_fifo(RxFifo::Fifo0, &mut data);
            let Some((header, copied)) = defmt::unwrap!(frame) else {
                return;
            };
            let at = self.time_of(header.timestamp);
            match header.id {
                Id::Standard(id) if id.as_raw() & !0b111 == REFERENCE_ID => {
                    if self.last_reference.is_none() {
                        defmt::info!(
                            "first reference message: {} {=[u8]}",
                            header,
                            data[..copied]
                        );
                    }
                    let is_fd = matches!(header.frame_format, FrameFormat::FD);
                    self.fd_references += u32::from(is_fd);
                    self.brs_references += u32::from(header.bit_rate_switching);
                    self.reference(at);
                }
                Id::Standard(id) if id.as_raw() == MASTER_ID => self.frame(Sender::Master, at),
                _ => self.phases[self.phase].foreign += 1,
            }
        }

        fn reference(&mut self, at: u64) {
            let period = self.last_reference.map(|last| at - last);
            self.last_reference = Some(at);
            self.own = Own::Due(at + u64::from(NODE_REQUEST_US));
            let period = match period {
                Some(period) if period > u64::from(STOP_US_MIN) => {
                    self.phases[self.phase].stop();
                    self.phase = 1;
                    if let Some(stop) = self.stops.get_mut(self.stop_count) {
                        stop.silence = period;
                        stop.first_reference = at;
                    }
                    self.stop_count += 1;
                    None
                }
                // it is at most STOP_US_MIN
                period => period.map(|period| period as u32),
            };
            self.phases[self.phase].reference(at, period);
        }

        fn frame(&mut self, sender: Sender, at: u64) {
            self.phases[self.phase].frame(sender, at);
            let last_stop = self
                .stop_count
                .checked_sub(1)
                .and_then(|index| self.stops.get_mut(index));
            if let Some(stop) = last_stop {
                let back = match sender {
                    Sender::Master => &mut stop.master_back,
                    Sender::Node => &mut stop.node_back,
                };
                _ = back.get_or_insert(at.saturating_sub(stop.first_reference));
            }
        }

        /// Sends the frame of this board once per reference message, in its window or not at all.
        fn send(&mut self) {
            let now = self.now();
            match self.own {
                Own::Due(due) if now >= due => {
                    if now - due > u64::from(NODE_LATE_US_MAX) {
                        self.skipped += 1;
                        self.own = Own::Done;
                        return;
                    }
                    let id = Id::Standard(defmt::unwrap!(StandardId::new(NODE_ID)));
                    let header = TxFrameHeader {
                        marker: Some(0),
                        ..TxFrameHeader::fd_brs(id)
                    };
                    self.sent = self.sent.wrapping_add(1);
                    defmt::unwrap!(self.can.transmit(header, &[self.sent; 8]));
                    let window_end = NODE_WINDOW_US.end - NODE_REQUEST_US;
                    self.own = Own::Requested(due + u64::from(window_end));
                }
                Own::Requested(end) if now >= end => {
                    self.cancelled += self.can.cancel_pending();
                    self.own = Own::Done;
                }
                _ => {}
            }
        }

        fn take_event(&mut self) {
            if let Some(event) = defmt::unwrap!(self.can.take_tx_event()) {
                let at = self.time_of(event.timestamp);
                self.frame(Sender::Node, at);
            }
        }

        fn print(&mut self) {
            defmt::info!(
                "reference messages as CAN FD: {}, with bit rate switching: {}",
                self.fd_references,
                self.brs_references
            );
            print_phases(&self.phases);
            defmt::info!(
                "own frame: {} cycles skipped, {} requests cancelled",
                self.skipped,
                self.cancelled
            );
            defmt::info!("stops of B135B: {}, times in us", self.stop_count);
            for stop in self.stops.iter().take(self.stop_count) {
                defmt::info!(
                    "  silent for {}, frame of B135B {} after the first reference message, own frame {}",
                    stop.silence,
                    stop.master_back,
                    stop.node_back
                );
            }
            let lost = self.can.take_rx_fifo_message_lost(RxFifo::Fifo0);
            defmt::info!("RX FIFO overrun: {}", lost);
            let status = self.can.protocol_status();
            defmt::info!("{} {}", status, self.can.error_counters());
        }
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// Follows the time master until it stays silent, then prints.
    #[test]
    #[timeout(180)]
    fn follow(mut board: Board) {
        let mut node = Node::start(&mut board);
        // run-bus.sh starts B135B when it sees this line.
        defmt::info!("RX READY");
        let start = node.now();
        loop {
            node.receive();
            node.take_event();
            node.send();
            let now = node.now();
            let (since, silence_ms) = match node.last_reference {
                Some(last) => (last, u64::from(END_MS)),
                None => (start, FIRST_FRAME_TIMEOUT_MS),
            };
            if now.saturating_sub(since) > silence_ms * 1000 {
                break;
            }
        }
        defmt::assert!(node.last_reference.is_some(), "no reference message");
        node.print();
    }
}
