//! The IDs of the sweep (FEATURES.md Y7), the filters it runs through and what a receiver makes of the frames.
//!
//! A sender transmits every frame of [frames] in order: all 2048 standard IDs, then the extended ones of
//! [EXTENDED_IDS]. A receiver feeds what arrives to a [Checker]. It works on numbers only, so the boards and a PC run
//! the same sweep. The frames are classic, as an ID is handled the same way in every frame format.

use core::fmt;

/// Highest 11-bit ID.
pub const STANDARD_MAX: u32 = 0x7FF;
/// Highest 29-bit ID.
pub const EXTENDED_MAX: u32 = 0x1FFF_FFFF;

/// Every standard ID is in the sweep.
pub const STANDARD_COUNT: usize = STANDARD_MAX as usize + 1;

/// Data bytes of a sweep frame.
pub const PAYLOAD_LEN: usize = 4;

/// The sweep is over when no new ID arrived for this long (milliseconds). A PC sends frame by frame over USB, and the
/// longest run of IDs that no filter stores has 319 frames.
pub const SWEEP_GAP_MS: u64 = 2_000;

/// How long a sender waits for one frame to be sent, after the first one (milliseconds).
pub const SEND_TIMEOUT_MS: u64 = 2_000;

/// An ID of the sweep.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SweepId {
    /// 11 or 29 bits, see `extended`.
    pub raw: u32,
    /// Whether it is a 29-bit ID.
    pub extended: bool,
}

impl fmt::Display for SweepId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.extended {
            write!(f, "extended {:#010x}", self.raw)
        } else {
            write!(f, "standard {:#05x}", self.raw)
        }
    }
}

/// The IDs a filter takes.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SweepMatch {
    /// From the first to the second ID, both included.
    Range(u32, u32),
    /// Either of two IDs.
    Dual(u32, u32),
    /// The IDs that equal `id` in the bits set in `mask`.
    Mask {
        /// The ID to compare with.
        id: u32,
        /// The bits to compare.
        mask: u32,
    },
}

impl SweepMatch {
    const fn takes(self, id: u32) -> bool {
        match self {
            Self::Range(from, to) => from <= id && id <= to,
            Self::Dual(a, b) => id == a || id == b,
            Self::Mask { id: wanted, mask } => id & mask == wanted & mask,
        }
    }
}

/// A receive FIFO of the controller.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Fifo {
    /// RX FIFO 0.
    Fifo0,
    /// RX FIFO 1.
    Fifo1,
}

/// One filter element.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct SweepFilter {
    /// The IDs it takes.
    pub matching: SweepMatch,
    /// Where it stores them, `None` to reject them.
    pub store: Option<Fifo>,
}

const fn filter(matching: SweepMatch, store: Option<Fifo>) -> SweepFilter {
    SweepFilter { matching, store }
}

/// The standard filters in list order. The first that takes an ID decides, no filter takes the others and they are
/// rejected. Later filters overlap earlier ones, so a wrong order shows.
pub const STANDARD_FILTERS: [SweepFilter; 8] = [
    filter(SweepMatch::Dual(0x125, 0x125), Some(Fifo::Fifo1)),
    filter(SweepMatch::Range(0x100, 0x17F), Some(Fifo::Fifo0)),
    filter(SweepMatch::Range(0x130, 0x190), Some(Fifo::Fifo1)),
    filter(
        SweepMatch::Mask {
            id: 0x2A5,
            mask: 0x7BB,
        },
        Some(Fifo::Fifo0),
    ),
    filter(SweepMatch::Range(0x300, 0x3FF), None),
    filter(SweepMatch::Range(0x380, 0x480), Some(Fifo::Fifo1)),
    filter(SweepMatch::Dual(0x000, STANDARD_MAX), Some(Fifo::Fifo1)),
    filter(SweepMatch::Dual(0x5C0, 0x6C0), Some(Fifo::Fifo0)),
];

/// The extended filters in list order, as many as a lite core has. See [STANDARD_FILTERS].
pub const EXTENDED_FILTERS: [SweepFilter; 8] = [
    filter(SweepMatch::Dual(0x125, EXTENDED_MAX), Some(Fifo::Fifo1)),
    filter(
        SweepMatch::Range(0x0010_0000, 0x0010_00FF),
        Some(Fifo::Fifo0),
    ),
    filter(
        SweepMatch::Range(0x0010_0080, 0x0010_0180),
        Some(Fifo::Fifo1),
    ),
    filter(
        SweepMatch::Mask {
            id: 0x0AAA_AAAA,
            mask: 0x1FFF_FFEF,
        },
        Some(Fifo::Fifo0),
    ),
    filter(SweepMatch::Range(0x1800_0000, 0x1800_000F), None),
    filter(
        SweepMatch::Mask {
            id: 0x1800_0000,
            mask: 0x1FFF_FF00,
        },
        Some(Fifo::Fifo1),
    ),
    filter(SweepMatch::Range(0, 0), Some(Fifo::Fifo0)),
    filter(
        SweepMatch::Range(0x1FFF_FFF0, EXTENDED_MAX),
        Some(Fifo::Fifo0),
    ),
];

/// IDs at the ends of the range, with alternating bits, and 0x125 and 0x7FF in the low and in the high 11 bits, which
/// a frame sends in different fields.
const PATTERNS: [u32; 9] = [
    0,
    EXTENDED_MAX,
    0x0AAA_AAAA,
    0x1555_5555,
    0x125,
    0x125 << 18,
    STANDARD_MAX,
    STANDARD_MAX << 18,
    0x3_FFFF,
];

/// Room for the extended IDs, the rest stays unused.
const EXTENDED_ROOM: usize = 256;

struct IdList {
    ids: [u32; EXTENDED_ROOM],
    len: usize,
}

impl IdList {
    /// Adds `id` unless it is there already or has more than 29 bits. Fails to compile when the room is too small.
    const fn with(mut self, id: u32) -> Self {
        let mut i = 0;
        while i < self.len {
            if self.ids[i] == id {
                return self;
            }
            i += 1;
        }
        if id <= EXTENDED_MAX {
            self.ids[self.len] = id;
            self.len += 1;
        }
        self
    }

    /// Adds `id`, and `id` with each of its 29 bits inverted.
    const fn with_each_bit(self, id: u32) -> Self {
        let mut list = self.with(id);
        let mut bit = 0;
        while bit < 29 {
            list = list.with(id ^ 1 << bit);
            bit += 1;
        }
        list
    }

    /// Adds the IDs a filter just takes and those it just doesn't take.
    const fn with_edges(self, matching: SweepMatch) -> Self {
        match matching {
            SweepMatch::Range(from, to) => self
                .with(from.saturating_sub(1))
                .with(from)
                .with(to)
                .with(to + 1),
            SweepMatch::Dual(a, b) => self
                .with(a.saturating_sub(1))
                .with(a)
                .with(a + 1)
                .with(b.saturating_sub(1))
                .with(b)
                .with(b + 1),
            SweepMatch::Mask { id, .. } => self.with_each_bit(id),
        }
    }
}

const fn extended_ids() -> IdList {
    let mut list = IdList {
        ids: [0; EXTENDED_ROOM],
        len: 0,
    };
    let mut i = 0;
    while i < PATTERNS.len() {
        list = list.with(PATTERNS[i]);
        i += 1;
    }
    // one bit set, then one bit clear
    list = list.with_each_bit(0).with_each_bit(EXTENDED_MAX);
    let mut i = 0;
    while i < EXTENDED_FILTERS.len() {
        list = list.with_edges(EXTENDED_FILTERS[i].matching);
        i += 1;
    }
    list
}

/// Extended IDs in the sweep.
pub const EXTENDED_COUNT: usize = extended_ids().len;

/// The extended IDs of the sweep, each once: every bit alone set and alone clear, bit patterns, and both sides of every
/// edge of [EXTENDED_FILTERS].
pub static EXTENDED_IDS: [u32; EXTENDED_COUNT] = {
    let list = extended_ids();
    let mut ids = [0; EXTENDED_COUNT];
    let mut i = 0;
    while i < EXTENDED_COUNT {
        ids[i] = list.ids[i];
        i += 1;
    }
    ids
};

/// Frames in the sweep.
pub const FRAME_COUNT: usize = STANDARD_COUNT + EXTENDED_COUNT;

/// The ID of frame `n`, `None` after the last one.
pub fn id(n: usize) -> Option<SweepId> {
    if n < STANDARD_COUNT {
        Some(SweepId {
            raw: n as u32,
            extended: false,
        })
    } else {
        let raw = *EXTENDED_IDS.get(n - STANDARD_COUNT)?;
        Some(SweepId {
            raw,
            extended: true,
        })
    }
}

/// The data of frame `n`: its number and the number inverted, to tell it from frames that don't belong to the sweep.
pub fn payload(n: usize) -> [u8; PAYLOAD_LEN] {
    let number = n as u16;
    let [a, b] = number.to_be_bytes();
    let [c, d] = (!number).to_be_bytes();
    [a, b, c, d]
}

/// The frame number in `data`, `None` when no sweep frame has this data.
pub fn number(data: &[u8]) -> Option<usize> {
    let [a, b, c, d] = *data else {
        return None;
    };
    let number = u16::from_be_bytes([a, b]);
    let n = usize::from(number);
    (number == !u16::from_be_bytes([c, d]) && n < FRAME_COUNT).then_some(n)
}

/// The IDs and data of the sweep in the order they are sent.
pub fn frames() -> impl Iterator<Item = (SweepId, [u8; PAYLOAD_LEN])> {
    (0..FRAME_COUNT).filter_map(|n| Some((id(n)?, payload(n))))
}

/// How the receiver's filters are set.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Filters {
    /// No filter elements, every frame goes to FIFO 0.
    Open,
    /// [STANDARD_FILTERS] and [EXTENDED_FILTERS], other frames are rejected.
    Sweep,
}

/// Where a frame ends up.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Route {
    /// The FIFO that stores it.
    pub fifo: Fifo,
    /// The filter element that took it, `None` without one.
    pub filter: Option<u8>,
}

impl Filters {
    /// Where a frame with this ID has to end up, `None` when it is rejected.
    pub fn route(self, id: SweepId) -> Option<Route> {
        if self == Self::Open {
            return Some(Route {
                fifo: Fifo::Fifo0,
                filter: None,
            });
        }
        let filters = if id.extended {
            &EXTENDED_FILTERS
        } else {
            &STANDARD_FILTERS
        };
        let (index, filter) = filters
            .iter()
            .enumerate()
            .find(|(_, filter)| filter.matching.takes(id.raw))?;
        Some(Route {
            fifo: filter.store?,
            filter: Some(index as u8),
        })
    }

    /// Frames of the sweep that must arrive.
    pub fn expected(self) -> usize {
        frames().filter(|(id, _)| self.route(*id).is_some()).count()
    }
}

/// Words of a set with one bit per frame.
const SEEN_WORDS: usize = FRAME_COUNT.div_ceil(32);

/// Checks the frames a receiver gets against the sweep.
pub struct Checker {
    filters: Filters,
    seen: [u32; SEEN_WORDS],
    /// Number of the latest frame out of each FIFO, which keep the order of the frames.
    latest: [Option<usize>; 2],
    received: usize,
    duplicated: usize,
    out_of_order: usize,
    misrouted: usize,
    foreign: usize,
    first_wrong: Option<SweepId>,
}

impl Checker {
    /// Nothing received yet, with the receiver's filters set as `filters`.
    pub const fn new(filters: Filters) -> Self {
        Self {
            filters,
            seen: [0; SEEN_WORDS],
            latest: [None; 2],
            received: 0,
            duplicated: 0,
            out_of_order: 0,
            misrouted: 0,
            foreign: 0,
            first_wrong: None,
        }
    }

    /// Takes a received frame. Returns whether an expected ID arrived for the first time, which restarts the wait for
    /// the next one.
    pub fn take(&mut self, received: SweepId, data: &[u8], route: Route) -> bool {
        let Some(n) = number(data).filter(|n| id(*n) == Some(received)) else {
            self.foreign += 1;
            self.wrong(received);
            return false;
        };
        if self.filters.route(received) != Some(route) {
            self.misrouted += 1;
            self.wrong(received);
            return false;
        }
        let bit = 1 << (n % 32);
        if self.seen[n / 32] & bit != 0 {
            self.duplicated += 1;
            self.wrong(received);
            return false;
        }
        self.seen[n / 32] |= bit;
        self.received += 1;
        let latest = &mut self.latest[route.fifo as usize];
        if latest.is_some_and(|latest| latest > n) {
            self.out_of_order += 1;
            self.wrong(received);
        } else {
            *latest = Some(n);
        }
        true
    }

    fn wrong(&mut self, id: SweepId) {
        self.first_wrong.get_or_insert(id);
    }

    /// What arrived and what did not.
    pub fn report(&self) -> Report {
        let first_missing = (0..FRAME_COUNT)
            .filter(|n| self.seen[n / 32] & 1 << (n % 32) == 0)
            .filter_map(id)
            .find(|id| self.filters.route(*id).is_some());
        Report {
            expected: self.filters.expected(),
            received: self.received,
            first_missing,
            duplicated: self.duplicated,
            out_of_order: self.out_of_order,
            misrouted: self.misrouted,
            foreign: self.foreign,
            first_wrong: self.first_wrong,
        }
    }
}

/// The result of a sweep. Its text is one line with every number.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Report {
    /// IDs that had to arrive.
    pub expected: usize,
    /// Those that did, each counted once.
    pub received: usize,
    /// The first ID that did not arrive.
    pub first_missing: Option<SweepId>,
    /// Frames that arrived again.
    pub duplicated: usize,
    /// Frames that left their FIFO after a later one.
    pub out_of_order: usize,
    /// Frames a filter had to reject, or in the wrong FIFO, or with the wrong filter index.
    pub misrouted: usize,
    /// Frames with an ID or data that is not of the sweep.
    pub foreign: usize,
    /// The ID of the first duplicated, disordered, misrouted or foreign frame.
    pub first_wrong: Option<SweepId>,
}

impl Report {
    /// Whether every ID arrived once, in order and where it belongs, and nothing else.
    pub fn passed(&self) -> bool {
        self.first_missing.is_none() && self.first_wrong.is_none()
    }
}

impl fmt::Display for Report {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} of {} IDs received, {} missing, {} duplicated, {} out of order, {} misrouted, {} foreign",
            self.received,
            self.expected,
            self.expected - self.received,
            self.duplicated,
            self.out_of_order,
            self.misrouted,
            self.foreign
        )?;
        if let Some(id) = self.first_missing {
            write!(f, "; first missing: {id}")?;
        }
        if let Some(id) = self.first_wrong {
            write!(f, "; first wrong: {id}")?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::collections::BTreeSet;
    use std::string::ToString;

    fn standard(raw: u32) -> SweepId {
        SweepId {
            raw,
            extended: false,
        }
    }

    fn extended(raw: u32) -> SweepId {
        SweepId {
            raw,
            extended: true,
        }
    }

    /// Receives every frame but those `lost`, each where it belongs.
    fn receive(filters: Filters, lost: &[usize]) -> Checker {
        let mut checker = Checker::new(filters);
        for (n, (id, data)) in frames().enumerate() {
            if let Some(route) = filters.route(id)
                && !lost.contains(&n)
            {
                assert!(checker.take(id, &data, route), "frame {n} is not new");
            }
        }
        checker
    }

    #[test]
    fn the_sweep_has_every_standard_id_once() {
        let ids: BTreeSet<u32> = frames()
            .filter(|(id, _)| !id.extended)
            .map(|(id, _)| id.raw)
            .collect();
        assert!(ids.iter().copied().eq(0..=STANDARD_MAX), "an ID is missing");
        assert_eq!(
            frames().filter(|(id, _)| !id.extended).count(),
            2048,
            "an ID is there twice"
        );
    }

    #[test]
    fn the_extended_ids_cover_every_bit_and_edge() {
        let ids: BTreeSet<u32> = EXTENDED_IDS.iter().copied().collect();
        assert_eq!(ids.len(), EXTENDED_COUNT, "an ID is there twice");
        assert!(ids.iter().all(|id| *id <= EXTENDED_MAX), "an ID is too big");
        for bit in 0..29 {
            assert!(ids.contains(&(1 << bit)), "bit {bit} alone set");
            assert!(
                ids.contains(&(EXTENDED_MAX ^ 1 << bit)),
                "bit {bit} alone clear"
            );
        }
        for id in [0x000F_FFFF, 0x0010_0000, 0x0010_00FF, 0x0010_0100] {
            assert!(ids.contains(&id), "edge {id:#x} of the first range");
        }
        for (index, filter) in EXTENDED_FILTERS.iter().enumerate() {
            assert!(
                ids.iter().any(|id| {
                    Filters::Sweep.route(extended(*id)).is_some_and(|route| {
                        route.filter == Some(index as u8)
                    })
                }) || filter.store.is_none(),
                "no ID reaches filter {index}"
            );
        }
    }

    #[test]
    fn the_first_filter_that_takes_an_id_decides() {
        let to = |fifo, filter| {
            Some(Route {
                fifo,
                filter: Some(filter),
            })
        };
        for (id, route) in [
            (standard(0x000), to(Fifo::Fifo1, 6)),
            (standard(0x001), None),
            (standard(0x0FF), None),
            (standard(0x100), to(Fifo::Fifo0, 1)),
            (standard(0x125), to(Fifo::Fifo1, 0)),
            (standard(0x17F), to(Fifo::Fifo0, 1)),
            (standard(0x180), to(Fifo::Fifo1, 2)),
            (standard(0x191), None),
            (standard(0x2A1), to(Fifo::Fifo0, 3)),
            (standard(0x2E5), to(Fifo::Fifo0, 3)),
            (standard(0x2A4), None),
            (standard(0x3FF), None),
            (standard(0x400), to(Fifo::Fifo1, 5)),
            (standard(0x481), None),
            (standard(0x7FF), to(Fifo::Fifo1, 6)),
            (extended(0), to(Fifo::Fifo0, 6)),
            (extended(0x125), to(Fifo::Fifo1, 0)),
            (extended(0x0010_0100), to(Fifo::Fifo1, 2)),
            (extended(0x0010_0181), None),
            (extended(0x0AAA_AABA), to(Fifo::Fifo0, 3)),
            (extended(0x0AAA_AAAB), None),
            (extended(0x1800_000F), None),
            (extended(0x1800_0010), to(Fifo::Fifo1, 5)),
            (extended(EXTENDED_MAX), to(Fifo::Fifo1, 0)),
            (extended(0x1FFF_FFFE), to(Fifo::Fifo0, 7)),
        ] {
            assert_eq!(Filters::Sweep.route(id), route, "{id}");
        }
    }

    #[test]
    fn the_gap_covers_the_longest_rejected_run() {
        let mut longest = 0;
        let mut run = 0;
        for (id, _) in frames() {
            run = if Filters::Sweep.route(id).is_none() {
                run + 1
            } else {
                0
            };
            longest = longest.max(run);
        }
        assert_eq!(longest, 319, "{longest} frames in a row are rejected");
    }

    #[test]
    fn a_payload_tells_its_number() {
        for n in 0..FRAME_COUNT {
            assert_eq!(number(&payload(n)), Some(n), "frame {n}");
        }
        assert_eq!(number(&payload(FRAME_COUNT)), None, "after the last frame");
        assert_eq!(number(&[0, 1, 0, 1]), None, "second half not inverted");
        assert_eq!(number(&payload(1)[..3]), None, "too short");
        assert_eq!(number(&[]), None, "empty");
    }

    #[test]
    fn a_complete_sweep_passes() {
        for filters in [Filters::Open, Filters::Sweep] {
            let report = receive(filters, &[]).report();
            assert!(report.passed(), "{filters:?}: {report}");
            assert_eq!(report.received, filters.expected(), "{filters:?}");
        }
        assert_eq!(Filters::Open.expected(), FRAME_COUNT, "all without filters");
        assert!(
            Filters::Sweep.expected() < FRAME_COUNT,
            "the filters reject some"
        );
    }

    #[test]
    fn a_lost_id_is_named() {
        let report = receive(Filters::Open, &[0x125, 0x300]).report();
        assert!(!report.passed(), "{report}");
        assert_eq!(report.first_missing, Some(standard(0x125)));
        assert_eq!(
            report.to_string(),
            std::format!(
                "{} of {FRAME_COUNT} IDs received, 2 missing, 0 duplicated, 0 out of order, 0 misrouted, 0 foreign; \
                 first missing: standard 0x125",
                FRAME_COUNT - 2
            )
        );
    }

    #[test]
    fn nothing_received_fails() {
        let report = Checker::new(Filters::Sweep).report();
        assert!(!report.passed(), "{report}");
        assert_eq!(report.received, 0);
        assert_eq!(report.first_missing, Some(standard(0)));
    }

    #[test]
    fn a_frame_that_arrives_twice_fails() {
        let mut checker = receive(Filters::Open, &[]);
        let route = Route {
            fifo: Fifo::Fifo0,
            filter: None,
        };
        assert!(
            !checker.take(standard(7), &payload(7), route),
            "not a new ID"
        );
        let report = checker.report();
        assert!(!report.passed(), "{report}");
        assert_eq!((report.duplicated, report.received), (1, FRAME_COUNT));
    }

    #[test]
    fn swapped_frames_fail() {
        let mut checker = Checker::new(Filters::Open);
        let route = Route {
            fifo: Fifo::Fifo0,
            filter: None,
        };
        for n in [1, 0, 2] {
            let id = standard(n as u32);
            assert!(checker.take(id, &payload(n), route), "frame {n} is new");
        }
        let report = checker.report();
        assert_eq!((report.received, report.out_of_order), (3, 1));
        assert_eq!(report.first_wrong, Some(standard(0)));
    }

    #[test]
    fn the_two_fifos_keep_their_own_order() {
        let mut checker = Checker::new(Filters::Sweep);
        // FIFO 1 is read before FIFO 0, which got its frame earlier
        for n in [0x125, 0x100] {
            let id = standard(n as u32);
            let route = Filters::Sweep.route(id).expect("both are stored");
            assert!(checker.take(id, &payload(n), route), "frame {n} is new");
        }
        assert_eq!(checker.report().out_of_order, 0);
    }

    #[test]
    fn a_wrong_route_fails() {
        let right = Filters::Sweep
            .route(standard(0x125))
            .expect("filter 0 takes it");
        for route in [
            Route {
                fifo: Fifo::Fifo0,
                ..right
            },
            Route {
                filter: Some(1),
                ..right
            },
            Route {
                filter: None,
                ..right
            },
        ] {
            let mut checker = Checker::new(Filters::Sweep);
            assert!(
                !checker.take(standard(0x125), &payload(0x125), route),
                "{route:?}"
            );
            assert_eq!(checker.report().misrouted, 1, "{route:?}");
        }
        // rejected by filter 4
        let mut checker = Checker::new(Filters::Sweep);
        assert!(!checker.take(standard(0x300), &payload(0x300), right));
        assert_eq!(checker.report().misrouted, 1);
    }

    #[test]
    fn a_wrong_id_or_other_data_is_foreign() {
        let route = Route {
            fifo: Fifo::Fifo0,
            filter: None,
        };
        for (id, data) in [
            (standard(6), payload(5)),
            (extended(5), payload(5)),
            (standard(5), [1, 2, 3, 4]),
        ] {
            let mut checker = Checker::new(Filters::Open);
            assert!(!checker.take(id, &data, route), "{id}");
            let report = checker.report();
            assert_eq!((report.foreign, report.received), (1, 0), "{id}");
            assert_eq!(report.first_wrong, Some(id));
        }
    }
}
