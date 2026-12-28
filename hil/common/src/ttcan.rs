//! Schedule and counting of the time-triggered bus test (FEATURES.md M9), the same on both boards. Times are in µs.

/// Identifier of the reference message. Its three lowest bits are the priority of the time master.
pub const REFERENCE_ID: u16 = 0x080;
/// The frame of the time master.
pub const MASTER_ID: u16 = 0x100;
/// The frame of the node without TTCAN hardware.
pub const NODE_ID: u16 = 0x200;

/// Start of one reference message to the start of the next.
pub const CYCLE_US: u32 = 5000;
/// The window of the time master, after the start of the reference message. The hardware starts at its beginning.
pub const MASTER_WINDOW_US: core::ops::Range<u32> = 1000..2000;
/// The window of the other node. Between the two nothing is sent.
pub const NODE_WINDOW_US: core::ops::Range<u32> = 2500..3500;
/// When the other node requests its frame.
pub const NODE_REQUEST_US: u32 = 2600;
/// How much later than [NODE_REQUEST_US] it may still request it. After that it skips the cycle.
pub const NODE_LATE_US_MAX: u32 = 200;
/// The longest frame of the test, 8 bytes of data at 1 Mbit/s with every stuff bit.
pub const FRAME_US_MAX: u32 = 150;
/// A reference message older than this doesn't count any more: nothing is sent after it.
pub const FRESH_US_MAX: u32 = CYCLE_US * 3 / 2;
/// A time without reference messages longer than this is a stop of the time master, not a few lost ones.
pub const STOP_US_MIN: u32 = 10 * CYCLE_US;

const _: () = {
    assert!(
        MASTER_WINDOW_US.start + FRAME_US_MAX < MASTER_WINDOW_US.end,
        "frame longer than its window"
    );
    assert!(
        MASTER_WINDOW_US.end < NODE_WINDOW_US.start,
        "no gap between the windows"
    );
    assert!(
        NODE_WINDOW_US.start < NODE_REQUEST_US,
        "request before the window"
    );
    let node_end = NODE_REQUEST_US + NODE_LATE_US_MAX + FRAME_US_MAX;
    assert!(
        node_end < NODE_WINDOW_US.end,
        "a late frame leaves its window"
    );
    assert!(
        NODE_WINDOW_US.end < CYCLE_US,
        "no gap before the reference message"
    );
    assert!(
        node_end < FRESH_US_MAX,
        "sent after a stale reference message"
    );
};

/// How long the first phase runs, without a stop.
pub const STEADY_MS: u32 = 60_000;
/// How often the time master stops and starts again in the second phase.
pub const RESTARTS: usize = 5;
/// How long it stays stopped.
pub const STOPPED_MS: u32 = 100;
/// How long it runs after each start.
pub const RESTARTED_MS: u32 = 1000;
/// Without reference messages for this long, the run is over.
pub const END_MS: u32 = 2000;

const _: () = assert!(STOP_US_MIN < STOPPED_MS * 1000, "stop not recognized");
const _: () = assert!(STOPPED_MS < END_MS, "a stop ends the run");

/// Bins of a [Histogram].
const BINS: usize = 128;

/// Counts values in bins of 1 µs around the first one.
#[derive(Clone, Copy, Debug)]
pub struct Histogram {
    /// Value of the first bin, `None` before the first value.
    first: Option<u32>,
    bins: [u32; BINS],
    /// Values without a bin.
    pub outside: u32,
    pub count: u32,
    pub min: u32,
    pub max: u32,
}

impl Histogram {
    pub const fn new() -> Self {
        Self {
            first: None,
            bins: [0; BINS],
            outside: 0,
            count: 0,
            min: u32::MAX,
            max: 0,
        }
    }

    pub fn add(&mut self, value: u32) {
        let first = *self
            .first
            .get_or_insert(value.saturating_sub(BINS as u32 / 2));
        let bin = value
            .checked_sub(first)
            .and_then(|bin| self.bins.get_mut(bin as usize));
        match bin {
            Some(bin) => *bin += 1,
            None => self.outside += 1,
        }
        self.count += 1;
        self.min = self.min.min(value);
        self.max = self.max.max(value);
    }

    /// Every value that was seen and has a bin, with its count.
    pub fn values(&self) -> impl Iterator<Item = (u32, u32)> + '_ {
        let first = self.first.unwrap_or(0);
        (first..).zip(self.bins).filter(|(_, count)| *count != 0)
    }
}

impl Default for Histogram {
    fn default() -> Self {
        Self::new()
    }
}

/// One frame that is due in every cycle.
#[derive(Clone, Copy, Debug, Default)]
pub struct DueFrame {
    /// Its start after the start of the reference message.
    pub offsets: Histogram,
    /// Cycles without it.
    pub missed: u32,
    /// Seen a second time in a cycle, or without a fresh reference message.
    pub extra: u32,
    is_seen: bool,
}

/// Whose frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sender {
    Master,
    Node,
}

/// What one board saw in one phase.
#[derive(Clone, Copy, Debug, Default)]
pub struct CycleStats {
    /// Start to start of the reference messages.
    pub periods: Histogram,
    pub master: DueFrame,
    pub node: DueFrame,
    /// Reference messages that did not come, without the stops.
    pub missed_references: u32,
    /// Frames with an identifier the test doesn't use.
    pub foreign: u32,
    /// Start of the cycle that runs, and whether both frames are due in it.
    cycle: Option<(u64, bool)>,
}

impl CycleStats {
    /// A reference message that started at `at`, `period` after the one before it. `None` if it is the first one after
    /// a start of the time master, which sends its own frame only from the second one on.
    pub fn reference(&mut self, at: u64, period: Option<u32>) {
        self.close_cycle();
        if let Some(period) = period {
            self.periods.add(period);
            self.missed_references += ((period + CYCLE_US / 2) / CYCLE_US).saturating_sub(1);
        }
        self.cycle = Some((at, period.is_some()));
    }

    /// A frame of `sender` that started at `at`.
    pub fn frame(&mut self, sender: Sender, at: u64) {
        let offset = self.cycle.and_then(|(start, _)| at.checked_sub(start));
        let frame = match sender {
            Sender::Master => &mut self.master,
            Sender::Node => &mut self.node,
        };
        match offset {
            Some(offset) if offset <= u64::from(FRESH_US_MAX) && !frame.is_seen => {
                frame.is_seen = true;
                frame.offsets.add(offset as u32);
            }
            _ => frame.extra += 1,
        }
    }

    /// The time master stops: what has not come in the last cycle doesn't count.
    pub fn stop(&mut self) {
        self.cycle = None;
        self.master.is_seen = false;
        self.node.is_seen = false;
    }

    fn close_cycle(&mut self) {
        if let Some((_, true)) = self.cycle {
            for frame in [&mut self.master, &mut self.node] {
                frame.missed += u32::from(!frame.is_seen);
            }
        }
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    #[test]
    fn histogram_bins() {
        let mut histogram = Histogram::new();
        for value in [5000, 5001, 5000, 4936, 5063, 5064, 4935] {
            histogram.add(value);
        }
        let values: Vec<_> = histogram.values().collect();
        assert_eq!(values, [(4936, 1), (5000, 2), (5001, 1), (5063, 1)]);
        assert_eq!((histogram.outside, histogram.count), (2, 7));
        assert_eq!((histogram.min, histogram.max), (4935, 5064));
    }

    #[test]
    fn missed_and_extra_frames() {
        let mut stats = CycleStats::default();
        stats.frame(Sender::Node, 10);
        // nothing is due after the first reference message
        stats.reference(1000, None);
        stats.reference(6000, Some(5000));
        stats.frame(Sender::Master, 7000);
        stats.frame(Sender::Master, 7200);
        stats.reference(11_000, Some(5000));
        stats.frame(Sender::Master, 12_001);
        stats.frame(Sender::Node, 13_600);
        // one reference message is lost, and a frame comes long after the last one
        stats.frame(Sender::Node, 18_600);
        stats.reference(21_000, Some(10_000));
        stats.stop();
        assert_eq!((stats.master.missed, stats.master.extra), (0, 1));
        assert_eq!((stats.node.missed, stats.node.extra), (1, 2));
        assert_eq!(stats.missed_references, 1);
        let offsets: Vec<_> = stats.master.offsets.values().collect();
        assert_eq!(offsets, [(1000, 1), (1001, 1)]);
    }
}
