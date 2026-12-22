//! The ID sweep of `hil_common::id_sweep` (FEATURES.md Y7) on a controller, run by the HIL crate of each board: in
//! internal loopback, as the sender and as the receiver on a bus. The board provides a TX FIFO and, for
//! [Filters::Sweep], an RX FIFO 1 and 8 filter elements of each kind.
#![no_std]

use canzone::config::GlobalFilter;
use canzone::fdcan::{Receive, Transmit};
use canzone::{
    ConfigMode, Error, ExtendedFilter, ExtendedId, FdCan, FilterAction, FilterMatch, Id, RxFifo,
    StandardFilter, StandardId, TxFrameHeader,
};
use embassy_time::{Duration, Instant};
use hil_common::FIRST_FRAME_TIMEOUT_MS;
pub use hil_common::id_sweep::Filters;
use hil_common::id_sweep::{
    Checker, EXTENDED_FILTERS, FRAME_COUNT, Fifo, Report, Route, SEND_TIMEOUT_MS, STANDARD_FILTERS,
    SWEEP_GAP_MS, SweepFilter, SweepId, SweepMatch, frames,
};

/// Longer than the last frame needs from the end of its transmission to the RX FIFO.
const LOOPBACK_TIME: Duration = Duration::from_millis(1);

/// Sets the controller's filters. On H7 after the layout, as a new layout clears them.
pub fn set_filters(can: &mut FdCan<ConfigMode>, filters: Filters) {
    if filters == Filters::Open {
        return;
    }
    can.set_global_filter(GlobalFilter::reject_all());
    for (index, filter) in STANDARD_FILTERS.iter().enumerate() {
        let filter = StandardFilter {
            matching: matching(filter, |id| {
                defmt::unwrap!(StandardId::new(id as u16), "{} is no standard ID", id)
            }),
            action: action(filter),
        };
        defmt::unwrap!(can.set_standard_filter(index as u8, Some(filter)));
    }
    for (index, filter) in EXTENDED_FILTERS.iter().enumerate() {
        let filter = ExtendedFilter {
            matching: matching(filter, |id| {
                defmt::unwrap!(ExtendedId::new(id), "{} is no extended ID", id)
            }),
            action: action(filter),
        };
        defmt::unwrap!(can.set_extended_filter(index as u8, Some(filter)));
    }
}

fn matching<I>(filter: &SweepFilter, id: impl Fn(u32) -> I) -> FilterMatch<I> {
    match filter.matching {
        SweepMatch::Range(from, to) => FilterMatch::Range {
            from: id(from),
            to: id(to),
        },
        SweepMatch::Dual(a, b) => FilterMatch::Dual(id(a), id(b)),
        SweepMatch::Mask { id: wanted, mask } => FilterMatch::Mask {
            id: id(wanted),
            mask: id(mask),
        },
    }
}

fn action(filter: &SweepFilter) -> FilterAction {
    match filter.store {
        Some(Fifo::Fifo0) => FilterAction::StoreInFifo0,
        Some(Fifo::Fifo1) => FilterAction::StoreInFifo1,
        None => FilterAction::Reject,
    }
}

fn header(id: SweepId) -> TxFrameHeader {
    TxFrameHeader::classic(if id.extended {
        Id::Extended(defmt::unwrap!(ExtendedId::new(id.raw)))
    } else {
        Id::Standard(defmt::unwrap!(StandardId::new(id.raw as u16)))
    })
}

/// Queues a frame as soon as there is room.
fn queue<M: Transmit>(can: &mut FdCan<M>, id: SweepId, data: &[u8]) {
    let deadline = Instant::now() + Duration::from_millis(SEND_TIMEOUT_MS);
    loop {
        match can.transmit(header(id), data) {
            Ok(_) => return,
            Err(Error::TxQueueFull) => defmt::assert!(
                Instant::now() < deadline,
                "id sweep FAIL: no frame was sent for {} ms, does the other node acknowledge? next: {}, {} {}",
                SEND_TIMEOUT_MS,
                defmt::Display2Format(&id),
                can.protocol_status(),
                can.error_counters()
            ),
            Err(error) => defmt::panic!("id sweep FAIL: transmit returned {}", error),
        }
    }
}

fn wait_until_sent<M: Transmit>(can: &mut FdCan<M>) {
    let deadline = Instant::now() + Duration::from_millis(SEND_TIMEOUT_MS);
    while !can.is_idle() {
        defmt::assert!(
            Instant::now() < deadline,
            "id sweep FAIL: the last frames were not sent, {} {}",
            can.protocol_status(),
            can.error_counters()
        );
    }
}

/// Takes at most one frame out of each FIFO. Returns whether one of them was new.
fn take_frames<M: Receive>(can: &mut FdCan<M>, checker: &mut Checker) -> bool {
    let mut new = false;
    for (rx_fifo, fifo) in [
        (RxFifo::Fifo0, Fifo::Fifo0),
        (RxFifo::Fifo1, Fifo::Fifo1),
    ] {
        let mut data = [0; 64];
        let Some((header, len)) = defmt::unwrap!(can.receive_fifo(rx_fifo, &mut data)) else {
            continue;
        };
        let id = match header.id {
            Id::Standard(id) => SweepId {
                raw: u32::from(id.as_raw()),
                extended: false,
            },
            Id::Extended(id) => SweepId {
                raw: id.as_raw(),
                extended: true,
            },
        };
        let route = Route {
            fifo,
            filter: header.filter_index,
        };
        new |= checker.take(id, &data[..len], route);
    }
    new
}

/// No error since the start of the test, on either side of the bus.
fn assert_no_errors<M>(can: &mut FdCan<M>) {
    let counters = can.error_counters();
    let status = can.protocol_status();
    defmt::info!("{} {}", status, counters);
    defmt::assert_eq!(
        (counters.transmit, counters.receive, counters.error_logging),
        (0, 0, 0),
        "id sweep FAIL: bus errors"
    );
    defmt::assert!(
        !status.last_error.is_error() && !status.bus_off && !status.error_passive,
        "id sweep FAIL: bus errors"
    );
}

/// Prints PASS or FAIL with the numbers, and fails the test.
fn conclude<M: Receive>(can: &mut FdCan<M>, report: &Report) {
    let overrun = [RxFifo::Fifo0, RxFifo::Fifo1].map(|fifo| can.take_rx_fifo_message_lost(fifo));
    let text = defmt::Display2Format(report);
    defmt::assert!(
        report.passed(),
        "id sweep FAIL: {}; RX FIFO 0 and 1 overrun: {}",
        text,
        overrun
    );
    defmt::assert_eq!(overrun, [false, false], "id sweep FAIL: RX FIFO overrun");
    assert_no_errors(can);
    defmt::info!("id sweep PASS: {}", text);
}

/// Sends the sweep and receives it on the same controller, frame by frame.
pub fn loopback<M: Transmit + Receive>(can: &mut FdCan<M>, filters: Filters) {
    defmt::info!("wiring: none, internal loopback");
    let mut checker = Checker::new(filters);
    for (id, data) in frames() {
        queue(can, id, &data);
        wait_until_sent(can);
        take_frames(can, &mut checker);
    }
    let end = Instant::now() + LOOPBACK_TIME;
    while Instant::now() < end {
        take_frames(can, &mut checker);
    }
    conclude(can, &checker.report());
}

/// Sends the sweep to another node, as fast as the bus takes it.
pub fn send<M: Transmit>(can: &mut FdCan<M>) {
    for (id, data) in frames() {
        queue(can, id, &data);
    }
    wait_until_sent(can);
    assert_no_errors(can);
    defmt::info!("id sweep PASS: {} IDs sent and acknowledged", FRAME_COUNT);
}

/// Receives the sweep of another node. Logs `RX READY` when that one may start, within 30 s.
pub fn receive<M: Receive>(can: &mut FdCan<M>, filters: Filters) {
    let mut checker = Checker::new(filters);
    let mut deadline = Instant::now() + Duration::from_millis(FIRST_FRAME_TIMEOUT_MS);
    // run-bus.sh starts the sender when it sees this line.
    defmt::info!("RX READY");
    // No logs in here: the RX FIFO of a lite core holds three frames, about 250 µs of a full bus.
    while Instant::now() < deadline {
        if take_frames(can, &mut checker) {
            deadline = Instant::now() + Duration::from_millis(SWEEP_GAP_MS);
        }
    }
    conclude(can, &checker.report());
}
