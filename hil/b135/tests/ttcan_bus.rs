//! B135B as the only time master of a time-triggered network (FEATURES.md M9, docs/ttcan.md). Not run by plain
//! `cargo test`: B129A is the other node, run both sides with `hil/run-bus.sh ttcan`.
//!
//! The first phase runs without a stop. In the second one the time master stops and starts again. Strictly
//! time-triggered hardware can't leave out single reference messages, so a stop is a change to Config mode, which ends
//! all traffic of this node. The test prints what it saw, and fails only if the schedule never starts.
//!
//! It leaves the relay of the terminator as it is.
#![no_std]
#![no_main]

#[cfg(test)]
#[path = "../../ttcan.rs"]
mod report;

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::config::{FrameTransmissionConfig, TimestampSource};
    use canzone::ttcan::{
        CycleCode, ErrorLevel, MatrixCycles, Ntu, SyncState, TimeTriggeredMode, TimeUnit, Trigger,
        TriggerKind, TtInterrupts, TtLevel, TtSetup, TtStatus, TxEnableWindow,
    };
    use canzone::{
        ConfigMode, DataBitTiming, DataFieldSize, FdCan, Id, MessageRamLayout, NominalBitTiming,
        RxFifo, StandardId, TimestampExtender, TxBufferIdx, TxFrameHeader, TxRequest,
    };
    use embassy_stm32::pac::TIM3;
    use embassy_time::{Duration, block_for};
    use hil_b135::{Board, FDCAN_KERNEL_CLOCK_HZ, fdcan1_config};
    use hil_common::ttcan::{
        CYCLE_US, CycleStats, MASTER_ID, MASTER_WINDOW_US, NODE_ID, REFERENCE_ID, RESTARTED_MS,
        RESTARTS, STEADY_MS, STOPPED_MS, Sender,
    };

    use crate::report::print_phases;

    /// Name and flag, in the order of the register.
    const FLAGS: [(&str, TtInterrupts); 19] = [
        ("start of basic cycle", TtInterrupts::START_OF_BASIC_CYCLE),
        ("start of matrix cycle", TtInterrupts::START_OF_MATRIX_CYCLE),
        ("change of sync mode", TtInterrupts::CHANGE_OF_SYNC_MODE),
        ("start of gap", TtInterrupts::START_OF_GAP),
        ("register time mark", TtInterrupts::REGISTER_TIME_MARK),
        ("trigger time mark", TtInterrupts::TRIGGER_TIME_MARK),
        ("stop watch", TtInterrupts::STOP_WATCH),
        ("global time wrap", TtInterrupts::GLOBAL_TIME_WRAP),
        (
            "global time discontinuity",
            TtInterrupts::GLOBAL_TIME_DISCONTINUITY,
        ),
        ("global time error", TtInterrupts::GLOBAL_TIME_ERROR),
        ("TX count underflow", TtInterrupts::TX_COUNT_UNDERFLOW),
        ("TX count overflow", TtInterrupts::TX_COUNT_OVERFLOW),
        ("scheduling error 1", TtInterrupts::SCHEDULING_ERROR_1),
        ("scheduling error 2", TtInterrupts::SCHEDULING_ERROR_2),
        ("error level changed", TtInterrupts::ERROR_LEVEL_CHANGED),
        (
            "initialization watch trigger",
            TtInterrupts::INITIALIZATION_WATCH_TRIGGER,
        ),
        ("watch trigger", TtInterrupts::WATCH_TRIGGER),
        ("application watchdog", TtInterrupts::APPLICATION_WATCHDOG),
        ("configuration error", TtInterrupts::CONFIGURATION_ERROR),
    ];

    /// A change of the schedule's state, µs after the start of the test.
    #[derive(Clone, Copy)]
    struct Change {
        at: u64,
        status: TtStatus,
    }

    const CHANGES_MAX: usize = 128;

    /// Times of one start in µs, from the call that starts the schedule.
    #[derive(Clone, Copy, Default)]
    struct Start {
        first_cycle: Option<u64>,
        in_schedule: Option<u64>,
        master_frame: Option<u64>,
        node_frame: Option<u64>,
        /// The run ended early at error level 3.
        is_severe: bool,
    }

    /// What the test records, for as long as it runs.
    struct Record {
        time: TimestampExtender,
        phases: [CycleStats; 2],
        flags: [u32; FLAGS.len()],
        changes: [Option<Change>; CHANGES_MAX],
        change_count: usize,
        starts: [Start; 1 + RESTARTS],
        /// The highest message status count of the own frame's trigger.
        status_count_max: u8,
        sent: u8,
    }

    /// The counter the timestamps come from, 1 MHz. Read from the timer, so it also counts in Config mode.
    fn counter() -> u16 {
        TIM3.cnt().read().cnt()
    }

    /// One dedicated TX buffer stays free: buffer 0 can hold the payload of the reference message.
    fn layout(board: &mut Board) -> (MessageRamLayout, TxBufferIdx) {
        let builder = defmt::unwrap!(board.builder.take());
        let builder = defmt::unwrap!(
            builder
                .allocate_11bit_filters(0)
                .and_then(|b| b.allocate_29bit_filters(0))
                .and_then(|b| b.allocate_rx_fifo0_buffers(8, DataFieldSize::_64Bytes))
                .and_then(|b| b.allocate_rx_fifo1_buffers(0, DataFieldSize::_8Bytes))
                .map(|b| b.skip_dedicated_buffers())
                .and_then(|b| b.allocate_tx_event_fifo_buffers(4))
                .map(|b| b.tx_buffer_element_size(DataFieldSize::_64Bytes))
                .and_then(|b| b.allocate_dedicated_tx_buffer())
                .ok()
        );
        let (_, builder) = builder;
        let (own, builder) = defmt::unwrap!(builder.allocate_dedicated_tx_buffer().ok());
        let (layout, _) = defmt::unwrap!(
            builder
                .allocate_fifo_or_queue(0)
                .and_then(|b| b.allocate_triggers(8))
                .ok()
        );
        (layout, own)
    }

    /// Index of the own frame in [triggers].
    const OWN_TRIGGER: u8 = 1;

    fn triggers(own: TxBufferIdx) -> [Trigger; 2] {
        let trigger = |time_mark, kind| Trigger {
            time_mark: Ntu::new(time_mark),
            cycles: CycleCode::EVERY,
            kind,
            sets_flag: false,
        };
        let window = MASTER_WINDOW_US.start as u16;
        [
            // From here on the controller may read the frame.
            trigger(window / 2, TriggerKind::TimeBase),
            trigger(window, TriggerKind::TransmitOnce(own)),
        ]
    }

    /// Cycles of [CYCLE_US], counted in time units of 1 µs.
    fn setup(triggers: &[Trigger]) -> TtSetup<'_> {
        // A cycle takes 1 NTU and 1 bit time longer than this mark, 1 µs each.
        let reference_mark = CYCLE_US as u16 - 2;
        TtSetup {
            level: TtLevel::Level2,
            time_unit: defmt::unwrap!(TimeUnit::new(FDCAN_KERNEL_CLOCK_HZ / 1_000_000, 1)),
            reference_id: Id::Standard(defmt::unwrap!(StandardId::new(REFERENCE_ID))),
            cycles: MatrixCycles::_1,
            tx_enable_window: TxEnableWindow::MAX,
            triggers,
            reference_mark: Ntu::new(reference_mark),
            watch_mark: Ntu::new(reference_mark + CYCLE_US as u16 / 2),
        }
    }

    impl Record {
        fn new(time: TimestampExtender) -> Self {
            Self {
                time,
                phases: [CycleStats::default(); 2],
                flags: [0; FLAGS.len()],
                changes: [None; CHANGES_MAX],
                change_count: 0,
                starts: [Start::default(); 1 + RESTARTS],
                status_count_max: 0,
                sent: 0,
            }
        }

        /// Writes the next own frame, which waits for the window.
        fn load(&mut self, can: &mut FdCan<TimeTriggeredMode>, own: TxBufferIdx) -> TxRequest {
            let id = Id::Standard(defmt::unwrap!(StandardId::new(MASTER_ID)));
            let header = TxFrameHeader {
                marker: Some(0),
                ..TxFrameHeader::fd_brs(id)
            };
            self.sent = self.sent.wrapping_add(1);
            defmt::unwrap!(can.write_tx_buffer_pend(own, header, &[self.sent; 8]))
        }

        fn note_status(&mut self, at: u64, status: TtStatus) {
            if let Some(change) = self.changes.get_mut(self.change_count) {
                *change = Some(Change { at, status });
            }
            self.change_count += 1;
        }

        /// Runs the schedule for `length` as start number `number`, then stops it.
        fn run(
            &mut self,
            can: FdCan<ConfigMode>,
            own: TxBufferIdx,
            number: usize,
            length: Duration,
        ) -> FdCan<ConfigMode> {
            let phase = usize::from(number != 0);
            let start = self.time.now(counter());
            let end = start + length.as_micros();
            let triggers = triggers(own);
            let can = can.into_time_triggered(&setup(&triggers));
            let mut can = defmt::unwrap!(can.map_err(|(e, _)| e));
            let mut seen = Start::default();
            let mut request = self.load(&mut can, own);
            let mut status = can.tt_status();
            self.note_status(start, status);
            let mut has_cycle = false;
            loop {
                let now = self.time.now(counter());
                let flags = can.take_tt_interrupts();
                for (count, (_, flag)) in self.flags.iter_mut().zip(FLAGS) {
                    *count += u32::from(flags.contains(flag));
                }
                if flags.contains(TtInterrupts::START_OF_BASIC_CYCLE) {
                    let (now, cycle_time) =
                        cortex_m::interrupt::free(|_| (counter(), can.tt_cycle_time().get()));
                    let at = self.time.extend(now, now.wrapping_sub(cycle_time));
                    // The first cycle after a start has no reference message before it.
                    let period = has_cycle.then(|| u32::from(can.tt_cycle_sync_mark().get()));
                    has_cycle = true;
                    self.phases[phase].reference(at, period);
                    _ = seen.first_cycle.get_or_insert(at.saturating_sub(start));
                    let status_count = can.tt_message_status_count(OWN_TRIGGER);
                    self.status_count_max = self.status_count_max.max(defmt::unwrap!(status_count));
                }
                let new_status = can.tt_status();
                if new_status != status {
                    status = new_status;
                    self.note_status(now, status);
                    if status.sync == SyncState::InSchedule {
                        _ = seen.in_schedule.get_or_insert(now - start);
                    }
                }
                if let Some(event) = defmt::unwrap!(can.take_tx_event()) {
                    let at = self.time.extend(counter(), event.timestamp);
                    self.phases[phase].frame(Sender::Master, at);
                    _ = seen.master_frame.get_or_insert(at.saturating_sub(start));
                }
                // The window of a finished frame is over, so the buffer can take the next one.
                if defmt::unwrap!(request.outcome()).is_some() {
                    request = self.load(&mut can, own);
                }
                let mut data = [0; 64];
                let frame = can.receive_fifo(RxFifo::Fifo0, &mut data);
                if let Some((header, _)) = defmt::unwrap!(frame) {
                    let at = self.time.extend(counter(), header.timestamp);
                    match header.id {
                        Id::Standard(id) if id.as_raw() == NODE_ID => {
                            self.phases[phase].frame(Sender::Node, at);
                            _ = seen.node_frame.get_or_insert(at.saturating_sub(start));
                        }
                        _ => self.phases[phase].foreign += 1,
                    }
                }
                seen.is_severe = status.error == ErrorLevel::Severe;
                if now >= end || seen.is_severe {
                    break;
                }
            }
            self.phases[phase].stop();
            if let Some(start) = self.starts.get_mut(number) {
                *start = seen;
            }
            let lost = can.take_rx_fifo_message_lost(RxFifo::Fifo0);
            let (protocol, counters) = (can.protocol_status(), can.error_counters());
            defmt::info!("run {} ends, RX FIFO overrun {}", number, lost);
            defmt::info!("{} {}", protocol, counters);
            defmt::unwrap!(can.into_config_mode().map_err(|(e, _)| e))
        }

        fn print(&self) {
            print_phases(&self.phases);
            defmt::info!("starts, times in us after the call:");
            for (start, number) in self.starts.iter().zip(0..) {
                defmt::info!(
                    "  {=usize}: first cycle {}, in schedule {}, own frame {}, frame of B129A {}, severe error {}",
                    number,
                    start.first_cycle,
                    start.in_schedule,
                    start.master_frame,
                    start.node_frame,
                    start.is_severe
                );
            }
            defmt::info!("changes of the state: {}", self.change_count);
            for change in self.changes.iter().flatten() {
                defmt::info!("  {=u64} us: {}", change.at, change.status);
                block_for(Duration::from_millis(2));
            }
            defmt::info!("TT interrupt flags:");
            for ((name, _), count) in FLAGS.iter().zip(self.flags) {
                defmt::info!("  {=str}: {=u32}", *name, count);
            }
            defmt::info!("highest message status count: {}", self.status_count_max);
        }
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// Runs both phases, then prints.
    #[test]
    #[timeout(150)]
    fn lead(mut board: Board) {
        board.start_tim3();
        board.connect_fdcan1_pins();
        let (layout, own) = layout(&mut board);
        let mut can = fdcan1_config(&mut board, layout);
        can.set_nominal_bit_timing(defmt::unwrap!(NominalBitTiming::new(1, 52, 11, 11)));
        can.set_data_bit_timing(defmt::unwrap!(DataBitTiming::new(1, 26, 5, 5)));
        can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
        can.set_timestamp_counter_source(TimestampSource::FromTIM3);
        let mut record = Record::new(TimestampExtender::new(counter()));

        can = record.run(can, own, 0, Duration::from_millis(STEADY_MS.into()));
        for number in 1..=RESTARTS {
            wait_stopped(&mut record.time);
            can = record.run(can, own, number, Duration::from_millis(RESTARTED_MS.into()));
        }
        record.print();
        defmt::assert!(
            record
                .starts
                .iter()
                .all(|start| start.in_schedule.is_some()),
            "a start did not reach the schedule"
        );
    }

    /// Waits [STOPPED_MS], and follows the counter over its wrap.
    fn wait_stopped(time: &mut TimestampExtender) {
        let end = time.now(counter()) + u64::from(STOPPED_MS) * 1000;
        while time.now(counter()) < end {}
    }
}
