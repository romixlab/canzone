//! Checks of a full RX FIFO 0 in blocking and in overwrite mode on one instance in internal loopback (FEATURES.md Y5,
//! Y6), run by the HIL crate of each board. The board sets FDCAN1 to 1 Mbit/s nominal with FD and BRS allowed, a TX
//! FIFO, and an RX FIFO 0 with 64 bytes per element that takes every frame.
#![no_std]

use canzone::pac::fdcan::Fdcan;
use canzone::{
    FdCan, FilterAction, FilterMatch, HighPriorityMessage, HighPriorityStorage, Id,
    InternalLoopbackMode, Interrupts, RxFifo, RxFifoConfig, RxFifoMode, StandardFilter, StandardId,
    TxFrameHeader,
};
use core::sync::atomic::{AtomicBool, Ordering};
use embassy_time::{Duration, Instant, block_for};

type Can = FdCan<InternalLoopbackMode>;

const FIFO: RxFifo = RxFifo::Fifo0;
/// Index of [FIFO] in the register arrays.
const FIFO_NR: usize = 0;

/// RX FIFO 0 in overwrite mode, for the checks named `overwrite_*`.
pub const OVERWRITE: RxFifoConfig = RxFifoConfig::new(RxFifoMode::Overwrite);

/// Longer than a frame of 1 byte at 1 Mbit/s, about 60 µs, and its loopback.
const FRAME_TIME: Duration = Duration::from_micros(500);

/// Longest wait for the FIFO to fill up with frames of 64 bytes, each below 1 ms.
const FILL_TIMEOUT: Duration = Duration::from_millis(100);

fn id() -> Id {
    Id::Standard(defmt::unwrap!(StandardId::new(0x123)))
}

/// Sends one frame with `number` as its data and waits until it was received.
pub fn send(can: &mut Can, number: u8) {
    defmt::unwrap!(can.transmit(TxFrameHeader::classic(id()), &[number]));
    block_for(FRAME_TIME);
    defmt::assert!(can.is_idle(), "frame {} was not sent", number);
}

/// Takes one frame out of FIFO 0 and returns its number, `None` when the FIFO is empty.
pub fn take(can: &mut Can) -> Option<u8> {
    let mut data = [0; 64];
    let (header, len) = defmt::unwrap!(can.receive_fifo(FIFO, &mut data))?;
    defmt::assert_eq!(header.id, id());
    defmt::assert_eq!(len, 1);
    Some(data[0])
}

/// Takes the frames `numbers` and finds the FIFO empty after them.
pub fn take_all(can: &mut Can, numbers: core::ops::Range<u8>) {
    for number in numbers {
        defmt::assert_eq!(take(can), Some(number));
    }
    defmt::assert_eq!(take(can), None);
    defmt::assert_eq!(can.rx_fifo_fill_level(FIFO), 0);
}

fn take_full_flag(can: &mut Can) -> bool {
    !can.take_interrupt_flags(Interrupts::rx_fifo_full(FIFO))
        .is_empty()
}

/// Blocking mode: a full FIFO of `elements` keeps its frames, and loses and flags the ones after them.
pub fn blocking_keeps_the_oldest(can: &mut Can, elements: u8) {
    for number in 0..elements {
        defmt::assert!(!take_full_flag(can));
        send(can, number);
        defmt::assert_eq!(can.rx_fifo_fill_level(FIFO), number + 1);
    }
    defmt::assert!(take_full_flag(can));
    defmt::assert!(!can.take_rx_fifo_message_lost(FIFO));
    for number in elements..elements + 2 {
        send(can, number);
        defmt::assert!(can.take_rx_fifo_message_lost(FIFO));
        defmt::assert_eq!(can.rx_fifo_fill_level(FIFO), elements);
    }
    take_all(can, 0..elements);
    // room again
    send(can, 100);
    take_all(can, 100..101);
    defmt::assert!(!can.take_rx_fifo_message_lost(FIFO));
}

/// Overwrite mode: a FIFO of `elements` that never fills up returns every frame, over several rounds of its indices.
pub fn overwrite_returns_every_frame_until_full(can: &mut Can, elements: u8) {
    let burst = elements - 1;
    for round in 0..2 * elements {
        let first = round * burst;
        for number in first..first + burst {
            send(can, number);
        }
        take_all(can, first..first + burst);
    }
    defmt::assert!(!can.take_rx_fifo_message_lost(FIFO));
}

/// Overwrite mode: a full FIFO of `elements` holds the newest frames. The oldest of them is skipped, because the
/// controller may be writing it.
///
/// Returns whether an overwrite set the message lost flag. The reference manuals don't say, so each board asserts what
/// was measured on its chip.
pub fn overwrite_keeps_the_newest(can: &mut Can, elements: u8) -> bool {
    let mut any_lost = false;
    // exactly full, then 1 and more frames too many, and more than a whole round of the indices
    for sent in [
        elements,
        elements + 1,
        elements + 2,
        2 * elements,
        3 * elements + 1,
    ] {
        for number in 0..sent {
            send(can, number);
        }
        defmt::assert_eq!(can.rx_fifo_fill_level(FIFO), elements);
        defmt::assert!(take_full_flag(can));
        let lost = can.take_rx_fifo_message_lost(FIFO);
        any_lost |= lost;
        defmt::info!(
            "{} frames into {} elements, message lost flag: {}",
            sent,
            elements,
            lost
        );
        take_all(can, sent - elements + 1..sent);
    }
    any_lost
}

/// Overwrite mode: what a late acknowledge does to a full FIFO of `elements`, `regs` are the registers of `can`.
///
/// Repeats by hand what the driver does when a read is paused right before its acknowledge: it looks at a full FIFO and
/// picks the second-oldest element, then 0 to 3 frames overwrite, then it acknowledges that element. The get index
/// moves behind that element in any case. After 2 frames it equals the put index, and the FIFO is empty: all its frames
/// are lost. The reference manuals don't say so, it was measured on the STM32G0B1 of B129A on 2026-12-22.
pub fn overwrite_and_late_acknowledge(can: &mut Can, regs: Fdcan, elements: u8) {
    let status = regs.rxfs(FIFO_NR);
    for late in 0..=3 {
        for number in 0..elements {
            send(can, number);
        }
        let before = status.read();
        defmt::assert!(before.ff());
        defmt::assert_eq!(before.fgi(), before.fpi());
        let index = (before.fgi() + 1) % elements;
        for number in elements..elements + late {
            send(can, number);
        }
        let overwritten = status.read();
        defmt::assert!(overwritten.ff());
        defmt::assert_eq!(overwritten.fgi(), (before.fgi() + late) % elements);
        defmt::assert_eq!(overwritten.fpi(), overwritten.fgi());

        regs.rxfa(FIFO_NR).write(|w| w.set_fai(index));
        // The driver looks at the level right after its acknowledge.
        let at_once = status.read();
        block_for(FRAME_TIME);
        let after = status.read();
        defmt::info!(
            "{} late frames, acknowledged {}: level {} -> {}, full {}, get {} -> {}, put {}",
            late,
            index,
            overwritten.ffl(),
            after.ffl(),
            after.ff(),
            overwritten.fgi(),
            after.fgi(),
            after.fpi()
        );
        // "sets the get index to the acknowledge index plus one" (RM0444 Rev 6, FIFO acknowledge handling)
        defmt::assert_eq!(after.fgi(), (index + 1) % elements);
        defmt::assert_eq!(after.fpi(), overwritten.fpi());
        // equal indices mean empty
        let left = (after.fpi() + elements - after.fgi()) % elements;
        defmt::assert_eq!(after.ffl(), left);
        defmt::assert!(!after.ff());
        defmt::assert_eq!(
            (at_once.ffl(), at_once.fgi()),
            (after.ffl(), after.fgi()),
            "the acknowledge takes effect late"
        );

        let sent = elements + late;
        take_all(can, sent - left..sent);
        send(can, 200);
        take_all(can, 200..201);
        _ = can.take_interrupt_flags(Interrupts::ALL);
    }
}

/// ID of the frames that [high_priority_filter] marks.
const URGENT: u16 = 0x010;

/// Marks the frames of one ID as high-priority messages and stores them in FIFO 0 like all others, for
/// [high_priority_is_read_first]. Filter element 0.
pub fn high_priority_filter() -> StandardFilter {
    let id = defmt::unwrap!(StandardId::new(URGENT));
    StandardFilter {
        matching: FilterMatch::Dual(id, id),
        action: FilterAction::SetPriorityAndStoreInFifo0,
    }
}

/// Blocking mode with [high_priority_filter]: a marked frame is found and read behind `elements - 1` older ones, stays
/// in its place, and is reported even when the FIFO has no room for it (FEATURES.md F4).
pub fn high_priority_is_read_first(can: &mut Can, elements: u8) {
    let urgent = Id::Standard(defmt::unwrap!(StandardId::new(URGENT)));
    let send_urgent = |can: &mut Can, number: u8| {
        defmt::unwrap!(can.transmit(TxFrameHeader::classic(urgent), &[number]));
        block_for(FRAME_TIME);
    };
    let found = |storage| HighPriorityMessage {
        extended: false,
        filter_index: 0,
        storage,
    };
    let last = elements - 1;
    for number in 0..last {
        send(can, number);
    }
    defmt::assert_eq!(can.take_high_priority_message(), None);
    send_urgent(can, 200);
    let message = defmt::unwrap!(can.take_high_priority_message());
    let stored = HighPriorityStorage::Fifo {
        fifo: FIFO,
        index: last,
    };
    defmt::assert_eq!(message, found(stored));
    defmt::assert_eq!(can.take_high_priority_message(), None);

    let mut data = [0; 64];
    let read = can.read_high_priority_message(&message, &mut data);
    let (header, len) = defmt::unwrap!(defmt::unwrap!(read));
    defmt::assert_eq!((header.id, len, data[0]), (urgent, 1, 200));
    defmt::assert_eq!(can.rx_fifo_fill_level(FIFO), elements);

    // full: reported, not stored
    send_urgent(can, 201);
    let lost = defmt::unwrap!(can.take_high_priority_message());
    defmt::assert_eq!(lost, found(HighPriorityStorage::Lost));
    defmt::assert!(can.take_rx_fifo_message_lost(FIFO));
    defmt::assert!(defmt::unwrap!(can.read_high_priority_message(&lost, &mut data)).is_none());

    // in its turn it comes out like any other frame
    for number in 0..last {
        defmt::assert_eq!(take(can), Some(number));
    }
    let (header, _) = defmt::unwrap!(defmt::unwrap!(can.receive_fifo(FIFO, &mut data)));
    defmt::assert_eq!((header.id, data[0]), (urgent, 200));
    defmt::assert!(defmt::unwrap!(can.read_high_priority_message(&message, &mut data)).is_none());
}

/// Whether [pause] ran.
static PAUSED: AtomicBool = AtomicBool::new(false);

/// Blocks for longer than 2 short frames take. The board calls it from the interrupt that
/// [overwrite_survives_a_pause] starts.
pub fn pause() {
    block_for(FRAME_TIME);
    PAUSED.store(true, Ordering::Relaxed);
}

/// Overwrite mode: 2 frames that arrive while an interrupt pauses the read of a full FIFO of `elements` cost no frame
/// but the ones they overwrite. The interrupt comes some cycles later each round until it comes after the read, so it
/// meets every step of it, the acknowledge included.
///
/// `start_interrupt` makes [pause] run once in an interrupt handler, after the number of CPU cycles it is given.
pub fn overwrite_survives_a_pause(
    can: &mut Can,
    elements: u8,
    mut start_interrupt: impl FnMut(u32),
) {
    const CYCLES_MAX: u32 = 20_000;
    /// Fewer than the driver needs from its last look at the FIFO to the acknowledge.
    const STEP: usize = 4;
    let sent = elements + 2;
    for cycles in (1..CYCLES_MAX).step_by(STEP) {
        for number in 0..elements {
            send(can, number);
        }
        for number in elements..sent {
            defmt::unwrap!(can.transmit(TxFrameHeader::classic(id()), &[number]));
        }
        PAUSED.store(false, Ordering::Relaxed);
        start_interrupt(cycles);
        let first = take(can);
        let paused = PAUSED.load(Ordering::Relaxed);
        let deadline = Instant::now() + FILL_TIMEOUT;
        while !(PAUSED.load(Ordering::Relaxed) && can.is_idle()) {
            defmt::assert!(
                Instant::now() < deadline,
                "no interrupt, or frames not sent"
            );
        }
        block_for(FRAME_TIME);

        // The 2 late frames overwrite 0 and 1, and a full FIFO skips its oldest one, 2. All others must come out.
        let mut next = 3;
        let mut check = |number: u8| {
            if number >= 3 {
                defmt::assert_eq!(number, next, "interrupt after {} cycles", cycles);
                next += 1;
            }
        };
        defmt::assert!(first.is_some());
        first.into_iter().for_each(&mut check);
        while let Some(number) = take(can) {
            check(number);
        }
        defmt::assert_eq!(next, sent, "frames lost, interrupt after {} cycles", cycles);
        if !paused {
            defmt::info!("the read takes less than {} cycles", cycles);
            return;
        }
    }
    defmt::panic!("the interrupt never came after the read");
}

/// Frames in [overwrite_never_returns_a_torn_frame].
const STREAM: u16 = 2000;

/// Data of frame `number` of the stream: its number in every pair of bytes, so a mix of two frames shows.
fn stream_data(number: u16) -> [u8; 64] {
    let [low, high] = number.to_le_bytes();
    core::array::from_fn(|i| if i % 2 == 0 { low } else { high })
}

/// Puts frames of the stream into the TX FIFO until it is full. `next` is the first one not sent yet.
fn feed(can: &mut Can, next: &mut u16) {
    while *next < STREAM {
        match can.transmit(TxFrameHeader::fd_brs(id()), &stream_data(*next)) {
            Ok(_) => *next += 1,
            Err(canzone::Error::TxQueueFull) => return,
            Err(error) => defmt::panic!("transmit: {}", error),
        }
    }
}

/// Takes a frame of the stream, which must be whole. `None` when the FIFO is empty.
fn take_stream(can: &mut Can) -> Option<u16> {
    let mut data = [0; 64];
    let (_, len) = defmt::unwrap!(can.receive_fifo(FIFO, &mut data))?;
    defmt::assert_eq!(len, 64);
    let number = u16::from_le_bytes([data[0], data[1]]);
    defmt::assert_eq!(data, stream_data(number), "torn frame");
    Some(number)
}

/// Overwrite mode: frames read out of a full FIFO of `elements` while the next ones arrive back to back are whole and
/// in order. The reads start at varying times after the FIFO filled up, so they meet the controller's writes.
pub fn overwrite_never_returns_a_torn_frame(can: &mut Can, elements: u8) {
    let mut next = 0;
    let mut last = None;
    let mut taken = 0u16;
    let mut check = |number: u16| {
        defmt::assert!(last < Some(number), "{} after {}", number, last);
        last = Some(number);
        taken += 1;
    };
    let mut round = 0u32;
    while next < STREAM {
        let deadline = Instant::now() + FILL_TIMEOUT;
        while next < STREAM && can.rx_fifo_fill_level(FIFO) < elements {
            feed(can, &mut next);
            defmt::assert!(Instant::now() < deadline, "the FIFO does not fill up");
        }
        // 0 to 19 ticks of 31 µs cover the time of a frame, the loop the time within a tick.
        let delayed = Instant::now() + Duration::from_ticks(u64::from(round % 20));
        while Instant::now() < delayed {
            feed(can, &mut next);
        }
        for _ in 0..round * 7 % 200 {
            core::hint::spin_loop();
        }
        round += 1;
        if let Some(number) = take_stream(can) {
            check(number);
        }
    }
    let deadline = Instant::now() + FILL_TIMEOUT;
    while !can.is_idle() {
        defmt::assert!(Instant::now() < deadline, "the last frames were not sent");
    }
    block_for(FRAME_TIME);
    while let Some(number) = take_stream(can) {
        check(number);
    }
    defmt::info!("{} of {} frames taken", taken, STREAM);
    defmt::assert_eq!(last, Some(STREAM - 1));
    // the reader was too slow on purpose
    defmt::assert!(taken < STREAM);
}
