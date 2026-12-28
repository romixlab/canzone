//! Frame and error counters in the [`cnt`](https://crates.io/crates/cnt) crate (FEATURES.md E6), with the `stats`
//! feature.
//!
//! The firmware names and places one block of `CanEvent` counters per instance and hands it to `FdCan::count_events`:
//!
//! ```ignore
//! static FDCAN1: cnt::Counters<CanEvent> = cnt::counters!(CanEvent, fdcan1);
//!
//! can.count_events(&FDCAN1);
//! can.enable_interrupts(CanEvent::INTERRUPTS);
//! ```
//!
//! `cnt read` shows them over the debug probe, `Counters::get` reads them in the firmware. The firmware depends on the
//! same version of `cnt` and links with `-Tcnt.x`, see its README.
//!
//! On Armv6-M (G0) a count takes a short critical section, so the firmware provides a `critical-section`
//! implementation.
//!
//! An instance without counters costs one load and a branch per hook. Without the `stats` feature, or with the
//! `disabled` feature of `cnt`, nothing is left.

#[cfg(all(feature = "h7", not(feature = "stats")))]
pub(crate) use compiled_out::ram_error;
#[cfg(not(feature = "stats"))]
pub(crate) use compiled_out::{
    after_tx_request, before_tx_request, frame_received, on_flags, on_power_up,
};
#[cfg(feature = "stats")]
pub use counting::CanEvent;
#[cfg(all(feature = "h7", feature = "stats"))]
pub(crate) use counting::ram_error;
#[cfg(feature = "stats")]
pub(crate) use counting::{
    after_tx_request, before_tx_request, frame_received, on_flags, on_power_up,
};

/// The hooks of the driver without the `stats` feature.
#[cfg(not(feature = "stats"))]
mod compiled_out {
    use crate::pac::fdcan::Fdcan;
    use crate::{FdCanInstance, Interrupts};

    #[inline(always)]
    pub(crate) fn on_flags(_: FdCanInstance, _: Interrupts) {}

    #[inline(always)]
    pub(crate) fn on_power_up(_: FdCanInstance) {}

    #[inline(always)]
    pub(crate) fn frame_received(_: FdCanInstance) {}

    #[cfg(feature = "h7")]
    #[inline(always)]
    pub(crate) fn ram_error(_: FdCanInstance, _: crate::RamErrorKind) {}

    #[inline(always)]
    pub(crate) fn before_tx_request(_: FdCanInstance, _: Fdcan, _: u32) {}

    #[inline(always)]
    pub(crate) fn after_tx_request(_: FdCanInstance, _: u32) {}
}

#[cfg(feature = "stats")]
mod counting {
    use crate::pac::fdcan::Fdcan;
    use crate::pac::fdcan::regs::Psr;
    use crate::{FdCan, FdCanInstance, Interrupts};
    use cnt::Counters;
    use portable_atomic::{AtomicBool, AtomicPtr, AtomicU32, Ordering};

    /// What the driver counts per instance. See [FdCan::count_events].
    ///
    /// Frames are counted one by one. The other events come from interrupt flags, which don't say how often something
    /// happened: events between two runs of the interrupt handler count as one. In the other direction,
    /// [Self::ErrorPassive] and [Self::BusOff] may count twice when the state is left in the few cycles between
    /// clearing the flag and reading PSR.
    #[derive(Clone, Copy, Debug, PartialEq, Eq, cnt::Count)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub enum CanEvent {
        /// Frames taken out of the RX FIFOs and dedicated RX buffers.
        #[count(u64, unit = "frames")]
        FramesReceived,
        /// Frames sent successfully (TXBTO), retransmissions not included.
        ///
        /// If the thread is paused inside a transmit call until the frame has been sent, the frame counts late: with
        /// the next transmit completed interrupt, or when its buffer is requested again.
        #[count(u64, unit = "frames")]
        FramesSent,
        /// RX FIFO 0 was full and lost frames (IR.RF0L). Also flagged for a frame accepted into a FIFO of size 0.
        ///
        /// Counts in blocking mode only. In [overwrite mode](crate::RxFifoMode::Overwrite), the frames that a full FIFO
        /// gives up are **not counted anywhere**: the controller sets no flag for them (measured on a G0B1), and its
        /// indices don't tell how often it went around. There,
        /// [rx_fifo_full](crate::Interrupts::rx_fifo_full) is the sign that frames get lost.
        #[count(warn)]
        RxFifo0Lost,
        /// RX FIFO 1 lost frames (IR.RF1L), like [Self::RxFifo0Lost], and not in overwrite mode either.
        #[count(warn)]
        RxFifo1Lost,
        /// TX events were lost because their FIFO was full (IR.TEFL).
        #[count(warn)]
        TxEventLost,
        /// The node became error passive.
        #[count(warn)]
        ErrorPassive,
        /// The node went bus-off.
        #[count(error)]
        BusOff,
        /// Protocol errors in the arbitration phase or a classic frame (IR.PEA).
        #[count(warn)]
        ProtocolErrorArbitration,
        /// Protocol errors in the data phase of a frame with bit rate switching (IR.PED).
        #[count(warn)]
        ProtocolErrorData,
        /// ECC errors in the message RAM that were corrected. H7 only, see `canzone::ram_errors`; needs its `enable`.
        #[count(warn)]
        RamErrorCorrected,
        /// ECC errors in the message RAM that gave the reader wrong data, like [Self::RamErrorCorrected].
        #[count(error)]
        RamErrorUncorrected,
        /// The message RAM did not finish an access in time (IR.WDI), see
        /// [FdCanConfig::ram_watchdog](crate::config::FdCanConfig::ram_watchdog).
        #[count(error)]
        RamWatchdog,
    }

    impl CanEvent {
        /// Every event, for reading all counters.
        pub const ALL: [Self; 12] = [
            Self::FramesReceived,
            Self::FramesSent,
            Self::RxFifo0Lost,
            Self::RxFifo1Lost,
            Self::TxEventLost,
            Self::ErrorPassive,
            Self::BusOff,
            Self::ProtocolErrorArbitration,
            Self::ProtocolErrorData,
            Self::RamErrorCorrected,
            Self::RamErrorUncorrected,
            Self::RamWatchdog,
        ];

        /// The interrupts that feed the counters, all but [Self::FramesReceived] and the message RAM errors, which have
        /// a vector of their own.
        ///
        /// Enable them, or poll with [FdCan::take_interrupt_flags], which counts what it takes. Protocol errors
        /// interrupt at the frame rate while a frame is retransmitted without an acknowledge: leave them out if that
        /// is too much.
        pub const INTERRUPTS: Interrupts = {
            let mut all = Interrupts::TX_COMPLETED
                .union(Interrupts::ERROR_PASSIVE)
                .union(Interrupts::BUS_OFF);
            let mut i = 0;
            while i < FLAGGED.len() {
                all = all.union(FLAGGED[i].0);
                i += 1;
            }
            all
        };
    }

    /// Events counted once per flag.
    const FLAGGED: [(Interrupts, CanEvent); 6] = [
        (Interrupts::RX_FIFO0_MESSAGE_LOST, CanEvent::RxFifo0Lost),
        (Interrupts::RX_FIFO1_MESSAGE_LOST, CanEvent::RxFifo1Lost),
        (
            Interrupts::TX_EVENT_FIFO_ELEMENT_LOST,
            CanEvent::TxEventLost,
        ),
        (
            Interrupts::PROTOCOL_ERROR_ARBITRATION,
            CanEvent::ProtocolErrorArbitration,
        ),
        (Interrupts::PROTOCOL_ERROR_DATA, CanEvent::ProtocolErrorData),
        (Interrupts::WATCHDOG, CanEvent::RamWatchdog),
    ];

    /// Per-instance state: the counters and what is needed to count each frame and state change once.
    struct Stats {
        /// The firmware's counters, null until [FdCan::count_events].
        counters: AtomicPtr<Counters<CanEvent>>,
        /// TX buffers requested and not yet counted as sent.
        requested: AtomicU32,
        /// Interrupt flags that were already set when the counters were given: they stand for something earlier.
        stale: AtomicU32,
        /// PSR.EP and PSR.BO when last looked at.
        error_passive: AtomicBool,
        bus_off: AtomicBool,
    }

    static STATS: [Stats; FdCanInstance::COUNT] = [const { Stats::new() }; FdCanInstance::COUNT];

    impl Stats {
        const fn new() -> Self {
            Self {
                counters: AtomicPtr::new(core::ptr::null_mut()),
                requested: AtomicU32::new(0),
                stale: AtomicU32::new(0),
                error_passive: AtomicBool::new(false),
                bus_off: AtomicBool::new(false),
            }
        }

        #[inline]
        fn attach(
            &self,
            counters: &'static Counters<CanEvent>,
            flags: impl Fn() -> Interrupts,
            psr: impl FnOnce() -> Psr,
        ) {
            self.stale.store(flags().bits(), Ordering::Relaxed);
            let psr = psr();
            self.error_passive.store(psr.ep(), Ordering::Relaxed);
            self.bus_off.store(psr.bo(), Ordering::Relaxed);
            self.counters
                .store(core::ptr::from_ref(counters).cast_mut(), Ordering::Release);
            // The interrupt handler may have cleared some before it found the counters.
            self.stale.fetch_and(flags().bits(), Ordering::AcqRel);
        }

        /// Takes over the state of a controller that may have been reset, given its interrupt flags. A flag that is
        /// still set stands for a change not counted yet: the interrupt handler needs the old state for that.
        #[inline]
        fn power_up(&self, flags: Interrupts, psr: Psr) {
            self.stale.fetch_and(flags.bits(), Ordering::AcqRel);
            if !flags.intersects(Interrupts::ERROR_PASSIVE) {
                self.error_passive.store(psr.ep(), Ordering::Relaxed);
            }
            if !flags.intersects(Interrupts::BUS_OFF) {
                self.bus_off.store(psr.bo(), Ordering::Relaxed);
            }
        }

        #[inline]
        fn counters(&self) -> Option<&'static Counters<CanEvent>> {
            if cnt::DISABLED {
                return None;
            }
            // SAFETY: the pointer is null or was made from a `&'static Counters` in `attach`, and nothing writes
            // through it.
            unsafe { self.counters.load(Ordering::Acquire).as_ref() }
        }

        /// Counts `flags`. PSR and TXBTO are read only when a flag needs them.
        #[inline]
        fn count_flags(
            &self,
            counters: &Counters<CanEvent>,
            flags: Interrupts,
            psr: impl FnOnce() -> Psr,
            txbto: impl FnOnce() -> u32,
        ) {
            if !flags.intersects(CanEvent::INTERRUPTS) {
                return;
            }
            if flags.intersects(Interrupts::TX_COMPLETED) {
                self.count_sent(counters, txbto());
            }
            let stale = self.stale.fetch_and(!flags.bits(), Ordering::AcqRel);
            let stale = Interrupts::from_bits_truncate(stale);
            for (source, event) in FLAGGED {
                if flags.difference(stale).intersects(source) {
                    add(counters, event, 1);
                }
            }
            if flags.intersects(Interrupts::ERROR_PASSIVE.union(Interrupts::BUS_OFF)) {
                let psr = psr();
                if flags.intersects(Interrupts::ERROR_PASSIVE) {
                    let entered = entered(
                        &self.error_passive,
                        psr.ep(),
                        stale.intersects(Interrupts::ERROR_PASSIVE),
                    );
                    if entered {
                        add(counters, CanEvent::ErrorPassive, 1);
                    }
                }
                if flags.intersects(Interrupts::BUS_OFF) {
                    let entered = entered(
                        &self.bus_off,
                        psr.bo(),
                        stale.intersects(Interrupts::BUS_OFF),
                    );
                    if entered {
                        add(counters, CanEvent::BusOff, 1);
                    }
                }
            }
        }

        #[cfg(feature = "h7")]
        #[inline]
        fn count_ram_error(&self, kind: crate::RamErrorKind) {
            if let Some(counters) = self.counters() {
                let event = match kind {
                    crate::RamErrorKind::Corrected => CanEvent::RamErrorCorrected,
                    crate::RamErrorKind::Uncorrected => CanEvent::RamErrorUncorrected,
                };
                add(counters, event, 1);
            }
        }

        /// Counts the requested buffers among `transmitted`, each request once.
        #[inline]
        fn count_sent(&self, counters: &Counters<CanEvent>, transmitted: u32) {
            let sent = self.requested.fetch_and(!transmitted, Ordering::AcqRel) & transmitted;
            if sent != 0 {
                add(counters, CanEvent::FramesSent, sent.count_ones().into());
            }
        }
    }

    /// Adds `n` to a counter. Every count of the driver goes through here.
    ///
    /// The thread and an interrupt handler may add to the same counter. Without atomic read-modify-write instructions
    /// (Armv6-M: G0) `cnt` loads, adds and stores, so an interrupt in between would lose a count.
    #[inline]
    fn add(counters: &Counters<CanEvent>, event: CanEvent, n: u64) {
        #[cfg(target_has_atomic = "32")]
        counters.add(event, n);
        #[cfg(not(target_has_atomic = "32"))]
        critical_section::with(|_| counters.add(event, n));
    }

    /// Whether a state was entered, given that its "changed" flag is set. The flag fires on entering and on leaving, so
    /// "not set, and wasn't set before" means entered and left again. A `stale` flag may be about an earlier change,
    /// then only the states tell.
    #[inline]
    fn entered(before: &AtomicBool, now: bool, stale: bool) -> bool {
        let before = before.swap(now, Ordering::Relaxed);
        if stale {
            now && !before
        } else {
            now || !before
        }
    }

    #[inline]
    fn stats(instance: FdCanInstance) -> &'static Stats {
        &STATS[instance as usize]
    }

    /// Reads PSR and keeps its reset-on-read fields for [FdCan::protocol_status].
    #[inline]
    fn read_psr(instance: FdCanInstance) -> Psr {
        let psr = instance.regs().psr().read();
        crate::interrupt::state(instance).latch_psr(psr.0);
        psr
    }

    /// Counts interrupt flags that were just cleared in IR.
    #[inline]
    pub(crate) fn on_flags(instance: FdCanInstance, flags: Interrupts) {
        let stats = stats(instance);
        if let Some(counters) = stats.counters() {
            stats.count_flags(
                counters,
                flags,
                || read_psr(instance),
                || instance.regs().txbto().read().0,
            );
        }
    }

    /// Reads the interrupt flags that are set.
    #[inline]
    fn read_flags(instance: FdCanInstance) -> Interrupts {
        Interrupts::from_bits_truncate(instance.regs().ir().read().0)
    }

    /// Call when the instance left power down, before it takes part in bus traffic. The driver or a HAL may have reset
    /// it, which clears its flags and error states.
    #[inline]
    pub(crate) fn on_power_up(instance: FdCanInstance) {
        let stats = stats(instance);
        if stats.counters().is_some() {
            stats.power_up(read_flags(instance), read_psr(instance));
        }
    }

    /// Counts a frame handed to the caller.
    #[inline]
    pub(crate) fn frame_received(instance: FdCanInstance) {
        if let Some(counters) = stats(instance).counters() {
            add(counters, CanEvent::FramesReceived, 1);
        }
    }

    /// Counts an ECC error in the message RAM words of `instance`.
    #[cfg(feature = "h7")]
    #[inline]
    pub(crate) fn ram_error(instance: FdCanInstance, kind: crate::RamErrorKind) {
        stats(instance).count_ram_error(kind);
    }

    /// Call right before writing `buffers` to TXBAR of `can`, the registers of `instance`.
    ///
    /// The write resets their TXBTO bits (RM0468 Rev 3 p. 2599), so frames not counted yet are counted here. Other
    /// buffers are left alone: TXBTO of one requested a few kernel clock cycles ago may still show its last frame.
    #[inline]
    pub(crate) fn before_tx_request(instance: FdCanInstance, can: Fdcan, buffers: u32) {
        let stats = stats(instance);
        if let Some(counters) = stats.counters() {
            stats.count_sent(counters, can.txbto().read().0 & buffers);
        }
    }

    /// Call right after writing `buffers` to TXBAR.
    ///
    /// If the frame completes before this runs, the next transmit completed interrupt or request counts it.
    #[inline]
    pub(crate) fn after_tx_request(instance: FdCanInstance, buffers: u32) {
        let stats = stats(instance);
        if stats.counters().is_some() {
            stats.requested.fetch_or(buffers, Ordering::AcqRel);
        }
    }

    impl<M> FdCan<M> {
        /// Counts this instance's frames and errors in `counters` from now on. See [CanEvent]. Interrupt flags that are
        /// already set don't count.
        ///
        /// The counters stay with the instance across mode changes. Enable [CanEvent::INTERRUPTS] to feed them.
        ///
        /// Without the transmit completed interrupt, a sent frame counts when its buffer is requested again or the flag
        /// is taken. Entering Config mode drops the ones not counted yet.
        ///
        /// Poll a source or let [on_interrupt](crate::on_interrupt) handle it, not both: an event that falls between
        /// reading and clearing its flag may count twice.
        pub fn count_events(&mut self, counters: &'static Counters<CanEvent>) {
            let instance = self.instance;
            stats(instance).attach(counters, || read_flags(instance), || read_psr(instance));
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        fn psr(error_passive: bool, bus_off: bool) -> Psr {
            let mut psr = Psr(0);
            psr.set_ep(error_passive);
            psr.set_bo(bus_off);
            psr
        }

        /// Asserts the listed counts, and 0 for every other event.
        fn assert_counts(counters: &Counters<CanEvent>, expected: &[(CanEvent, u64)]) {
            for event in CanEvent::ALL {
                let count = expected
                    .iter()
                    .find(|(e, _)| *e == event)
                    .map_or(0, |(_, n)| *n);
                assert_eq!(counters.get(event), count, "{event:?}");
            }
        }

        /// Whether an interrupt flag of the FDCAN feeds the counter.
        fn has_flag(event: CanEvent) -> bool {
            !matches!(
                event,
                CanEvent::FramesReceived
                    | CanEvent::RamErrorCorrected
                    | CanEvent::RamErrorUncorrected
            )
        }

        fn no_psr() -> Psr {
            panic!("PSR read resets fields, not expected here")
        }

        fn no_txbto() -> u32 {
            panic!("TXBTO not expected here")
        }

        #[test]
        fn each_flag_counts_its_event() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, each_flag);
            let stats = Stats::new();
            for (source, event) in FLAGGED {
                CNT.clear();
                stats.count_flags(&CNT, source, no_psr, no_txbto);
                stats.count_flags(&CNT, source, no_psr, no_txbto);
                assert_counts(&CNT, &[(event, 2)]);
            }
        }

        #[test]
        fn flags_of_one_interrupt_all_count() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, all_flags);
            let stats = Stats::new();
            stats.requested.store(0b1, Ordering::Relaxed);
            stats.count_flags(&CNT, Interrupts::ALL, || psr(true, true), || 0b1);
            for event in CanEvent::ALL {
                let expected = u64::from(has_flag(event));
                assert_eq!(CNT.get(event), expected, "{event:?}");
            }
        }

        #[cfg(feature = "h7")]
        #[test]
        fn ram_errors_count_by_kind() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, ram_errors);
            let stats = Stats::new();
            stats.count_ram_error(crate::RamErrorKind::Corrected);
            stats.attach(&CNT, || Interrupts::NONE, || psr(false, false));
            stats.count_ram_error(crate::RamErrorKind::Corrected);
            assert_counts(&CNT, &[(CanEvent::RamErrorCorrected, 1)]);
            stats.count_ram_error(crate::RamErrorKind::Uncorrected);
            assert_counts(
                &CNT,
                &[
                    (CanEvent::RamErrorCorrected, 1),
                    (CanEvent::RamErrorUncorrected, 1),
                ],
            );
        }

        #[test]
        fn other_flags_count_nothing() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, other_flags);
            let others = Interrupts::ALL.difference(CanEvent::INTERRUPTS);
            assert!(others.contains(Interrupts::RX_FIFO0_NEW_MESSAGE));
            assert!(others.contains(Interrupts::WARNING_STATUS));
            Stats::new().count_flags(&CNT, others, no_psr, no_txbto);
            assert_counts(&CNT, &[]);
        }

        /// EP and BO fire on entering and on leaving, only entering counts.
        #[test]
        fn states_count_when_entered() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, states);
            let stats = Stats::new();
            let both = Interrupts::ERROR_PASSIVE | Interrupts::BUS_OFF;
            let run = |flags, ep, bo| stats.count_flags(&CNT, flags, || psr(ep, bo), no_txbto);

            run(Interrupts::ERROR_PASSIVE, true, false);
            assert_counts(&CNT, &[(CanEvent::ErrorPassive, 1)]);
            run(Interrupts::BUS_OFF, true, true);
            let once = [(CanEvent::ErrorPassive, 1), (CanEvent::BusOff, 1)];
            assert_counts(&CNT, &once);
            run(both, false, false);
            assert_counts(&CNT, &once);
            // entered and left before the handler ran
            run(both, false, false);
            assert_counts(&CNT, &[(CanEvent::ErrorPassive, 2), (CanEvent::BusOff, 2)]);
            // left and entered again before the handler ran
            run(both, true, true);
            run(both, true, true);
            assert_counts(&CNT, &[(CanEvent::ErrorPassive, 4), (CanEvent::BusOff, 4)]);
        }

        /// A state entered before the counters were given is not counted when it is left.
        #[test]
        fn attach_takes_the_current_state() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, attach);
            let stats = Stats::new();
            assert!(stats.counters().is_none());
            stats.attach(&CNT, || Interrupts::NONE, || psr(true, true));
            let counters = stats.counters().expect("attached");
            assert!(core::ptr::eq(counters, &CNT));
            let both = Interrupts::ERROR_PASSIVE | Interrupts::BUS_OFF;
            stats.count_flags(counters, both, || psr(false, false), no_txbto);
            assert_counts(&CNT, &[]);
        }

        /// Flags set before the counters were given are about earlier events, the next ones count.
        #[test]
        fn flags_from_before_attach_do_not_count() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, stale_flags);
            let once = |event| (event, u64::from(has_flag(event)));
            let flags = CanEvent::INTERRUPTS.difference(Interrupts::TX_COMPLETED);
            // the states were entered before, or entered and left
            for state in [true, false] {
                CNT.clear();
                let stats = Stats::new();
                stats.attach(&CNT, || flags, || psr(state, state));
                stats.count_flags(&CNT, flags, || psr(state, state), no_txbto);
                assert_counts(&CNT, &[]);
                stats.count_flags(&CNT, flags, || psr(true, true), no_txbto);
                let mut expected = CanEvent::ALL.map(once);
                expected[1] = (CanEvent::FramesSent, 0);
                assert_counts(&CNT, &expected);
            }
        }

        /// A state entered after the counters were given counts, even if its flag was still set from before.
        #[test]
        fn state_entered_behind_a_stale_flag_counts() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, stale_state);
            let stats = Stats::new();
            let both = Interrupts::ERROR_PASSIVE | Interrupts::BUS_OFF;
            stats.attach(&CNT, || both, || psr(false, false));
            stats.count_flags(&CNT, both, || psr(true, true), no_txbto);
            assert_counts(&CNT, &[(CanEvent::ErrorPassive, 1), (CanEvent::BusOff, 1)]);
        }

        /// The interrupt handler cleared the flag while the counters were being given: the next one is a new event.
        #[test]
        fn flag_cleared_during_attach_is_not_stale() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, cleared_flag);
            let stats = Stats::new();
            let lost = Interrupts::RX_FIFO0_MESSAGE_LOST;
            let ir = core::cell::Cell::new(lost);
            stats.attach(&CNT, || ir.replace(Interrupts::NONE), || psr(false, false));
            stats.count_flags(&CNT, lost, no_psr, no_txbto);
            assert_counts(&CNT, &[(CanEvent::RxFifo0Lost, 1)]);
        }

        /// A reset ends the error states and clears the flags: the states count again, also when they were left before
        /// the handler ran, and no flag is stale.
        #[test]
        fn reset_drops_the_old_state() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, reset);
            let stats = Stats::new();
            let both = Interrupts::ERROR_PASSIVE | Interrupts::BUS_OFF;
            let lost = Interrupts::RX_FIFO0_MESSAGE_LOST;
            stats.attach(&CNT, || lost, || psr(true, true));
            stats.power_up(Interrupts::NONE, psr(false, false));
            stats.count_flags(&CNT, both | lost, || psr(false, false), no_txbto);
            assert_counts(
                &CNT,
                &[
                    (CanEvent::ErrorPassive, 1),
                    (CanEvent::BusOff, 1),
                    (CanEvent::RxFifo0Lost, 1),
                ],
            );
        }

        /// Power down and up without a reset: a state left meanwhile, with its flag still set, doesn't count.
        #[test]
        fn power_up_keeps_a_pending_change() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, power_up);
            let stats = Stats::new();
            let both = Interrupts::ERROR_PASSIVE | Interrupts::BUS_OFF;
            stats.attach(&CNT, || Interrupts::NONE, || psr(true, true));
            stats.power_up(both, psr(false, false));
            stats.count_flags(&CNT, both, || psr(false, false), no_txbto);
            assert_counts(&CNT, &[]);
        }

        /// TXBTO keeps its bits until the buffer is requested again: every request counts once.
        #[test]
        fn sent_frames_count_once() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, sent);
            let stats = Stats::new();
            let completed = |txbto: u32| {
                stats.count_flags(&CNT, Interrupts::TX_COMPLETED, no_psr, || txbto);
            };
            stats.requested.fetch_or(0b111, Ordering::Relaxed);
            // one interrupt for two frames
            completed(0b011);
            assert_counts(&CNT, &[(CanEvent::FramesSent, 2)]);
            completed(0b011);
            assert_counts(&CNT, &[(CanEvent::FramesSent, 2)]);
            completed(0b111);
            assert_counts(&CNT, &[(CanEvent::FramesSent, 3)]);
            // buffer 0 again
            stats.requested.fetch_or(0b001, Ordering::Relaxed);
            completed(0b110);
            assert_counts(&CNT, &[(CanEvent::FramesSent, 3)]);
            completed(0b111);
            assert_counts(&CNT, &[(CanEvent::FramesSent, 4)]);
        }

        /// Frames requested before the counters were given are not counted, cancelled ones neither.
        #[test]
        fn only_requested_and_sent_frames_count() {
            static CNT: Counters<CanEvent> = cnt::counters!(CanEvent, not_sent);
            let stats = Stats::new();
            stats.count_sent(&CNT, 0b1000);
            assert_counts(&CNT, &[]);
            // cancelled: TXBTO stays 0, then the buffer sends another frame
            stats.requested.fetch_or(0b1, Ordering::Relaxed);
            stats.count_sent(&CNT, 0);
            stats.requested.fetch_or(0b1, Ordering::Relaxed);
            stats.count_sent(&CNT, 0b1);
            assert_counts(&CNT, &[(CanEvent::FramesSent, 1)]);
        }

        /// Attaches nothing: other tests use the instances' state in parallel.
        #[test]
        fn instances_have_their_own_state() {
            let one = stats(FdCanInstance::FdCan1);
            let two = stats(FdCanInstance::FdCan2);
            assert!(!core::ptr::eq(one, two));
        }
    }
}
