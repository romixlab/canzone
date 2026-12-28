//! Timestamp and TX event checks on one instance in internal loopback (FEATURES.md S1 to S4, X5), run by the HIL crate
//! of each board. The board sets FDCAN1 to 1 Mbit/s nominal with FD and BRS allowed, timestamps from TIM3, room for 3
//! TX events, and starts TIM3 at 1 MHz over 16 bits.
#![no_std]

use core::cell::RefCell;

use canzone::config::TimestampPrescaler;
use canzone::pac::message_ram::FrameFormat;
use canzone::{
    ArmedTx, Error, ExtendedId, FdCan, FdCanInstance, Id, InternalLoopbackMode, InterruptLine,
    Interrupts, RxFifo, RxFrameHeader, StandardId, TimestampExtender, TxEvent, TxEventReader,
    TxFrameHeader, TxOutcome,
};
use critical_section::Mutex;
use embassy_time::{Duration, Instant, block_for};

type Can = FdCan<InternalLoopbackMode>;

/// Room in the TX event FIFO on every board.
pub const TX_EVENTS: u8 = 3;

/// Longer than any frame here: 64 bytes at 1 Mbit/s take about 0.7 ms.
const FRAME_TIMEOUT: Duration = Duration::from_millis(5);

fn id() -> Id {
    Id::Standard(defmt::unwrap!(StandardId::new(0x123)))
}

fn marked(mut header: TxFrameHeader, marker: u8) -> TxFrameHeader {
    header.marker = Some(marker);
    header
}

fn wait<T>(what: &str, mut poll: impl FnMut() -> Option<T>) -> T {
    let deadline = Instant::now() + FRAME_TIMEOUT;
    loop {
        if let Some(value) = poll() {
            return value;
        }
        defmt::assert!(Instant::now() < deadline, "no {}", what);
    }
}

fn receive(can: &mut Can) -> RxFrameHeader {
    let mut buf = [0; 64];
    wait("frame", || {
        defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut buf)).map(|(header, _)| header)
    })
}

fn event(can: &mut Can) -> TxEvent {
    wait("TX event", || defmt::unwrap!(can.take_tx_event()))
}

/// The RX and the TX stamp of one frame agree, for every kind of frame, and the event tells which frame it was.
pub fn rx_and_tx_stamps_agree(can: &mut Can) {
    let extended = Id::Extended(defmt::unwrap!(ExtendedId::new(0x1234_5678)));
    let slow_fd = TxFrameHeader {
        bit_rate_switching: false,
        ..TxFrameHeader::fd_brs(extended)
    };
    let cases = [
        (TxFrameHeader::classic(id()), 0),
        (TxFrameHeader::classic(extended), 8),
        (slow_fd, 64),
        (TxFrameHeader::fd_brs(id()), 12),
        (TxFrameHeader::fd_brs(extended), 64),
    ];
    for (marker, (header, len)) in (0xA0..).zip(cases) {
        let data = [0x55; 64];
        defmt::unwrap!(can.transmit(marked(header, marker), &data[..len]));
        let rx = receive(can);
        let tx = event(can);
        defmt::info!("{} rx {} tx {}", marker, rx.timestamp, tx.timestamp);
        defmt::assert_eq!(rx.timestamp, tx.timestamp);
        defmt::assert_eq!(tx.marker, marker);
        defmt::assert_eq!(tx.id, header.id);
        defmt::assert_eq!(usize::from(tx.len), len);
        defmt::assert_eq!(tx.bit_rate_switching, header.bit_rate_switching);
        defmt::assert_eq!(
            matches!(tx.frame_format, FrameFormat::FD),
            matches!(header.frame_format, FrameFormat::FD)
        );
        defmt::assert!(!tx.remote);
        defmt::assert!(!tx.despite_cancellation);
    }
    defmt::assert!(!can.take_tx_event_lost());
}

/// The stamp is of the start of the frame, not of its end: a frame of 0.6 ms is stamped within 100 µs of its request.
pub fn stamp_is_the_start_of_the_frame(can: &mut Can) {
    let header = TxFrameHeader {
        bit_rate_switching: false,
        ..TxFrameHeader::fd_brs(id())
    };
    let before = can.timestamp_counter();
    defmt::unwrap!(can.transmit(marked(header, 1), &[0x55; 64]));
    let rx = receive(can);
    let after = can.timestamp_counter();
    let started = rx.timestamp.wrapping_sub(before);
    let took = after.wrapping_sub(before);
    defmt::info!("started after {} us, read after {} us", started, took);
    defmt::assert!(started < 100);
    defmt::assert!(took > 500);
    defmt::assert_eq!(event(can).timestamp, rx.timestamp);
}

/// TSCV shows TIM3.
pub fn counter_is_tim3(can: &mut Can, tim3: impl Fn() -> u16) {
    for _ in 0..100 {
        let before = tim3();
        let counter = can.timestamp_counter();
        let after = tim3();
        // one tick of slack: the count crosses into the controller's clock domain
        let window = after.wrapping_sub(before) + 1;
        defmt::assert!(counter.wrapping_sub(before.wrapping_sub(1)) <= window);
        block_for(Duration::from_millis(1));
    }
}

/// Stamps extended over several wraps of the counter (65.5 ms each) follow the time of the firmware's own clock.
pub fn stamps_extend_over_wraps(can: &mut Can) {
    let mut time = TimestampExtender::new(can.timestamp_counter());
    let mut stamp = |can: &mut Can, marker| {
        defmt::unwrap!(can.transmit(marked(TxFrameHeader::classic(id()), marker), &[marker]));
        let sent = Instant::now();
        let rx = receive(can);
        let tx = event(can);
        defmt::assert_eq!(rx.timestamp, tx.timestamp);
        (sent, time.extend(can.timestamp_counter(), tx.timestamp))
    };
    let (first_sent, first) = stamp(can, 0);
    let mut last = first;
    for marker in 1..=30 {
        block_for(Duration::from_millis(10));
        let (sent, started) = stamp(can, marker);
        defmt::assert!(started > last);
        last = started;
        let expected = (sent - first_sent).as_micros();
        // both clocks tick from one oscillator; the time driver has ticks of 31 µs
        defmt::assert!((started - first).abs_diff(expected) < 100);
    }
    defmt::info!("{} us, from {}", last - first, first);
    defmt::assert!(last - first > 4 * 0x1_0000);
}

/// The internal counter ticks once per `prescaler` nominal bit times, at 1 Mbit/s: `can` was configured with
/// [PRESCALER].
pub fn internal_counter_divides(can: &mut Can) {
    let (start, before) = (Instant::now(), can.timestamp_counter());
    block_for(Duration::from_millis(100));
    let (end, after) = (Instant::now(), can.timestamp_counter());
    let expected = (end - start).as_micros() / PRESCALER as u64;
    let counted = u64::from(after.wrapping_sub(before));
    defmt::info!("counted {}, expected {}", counted, expected);
    // a divisor off by one is 20 % off
    defmt::assert!(counted.abs_diff(expected) < expected / 100);
}

/// Of [internal_counter_divides].
pub const PRESCALER: TimestampPrescaler = TimestampPrescaler::_4;

/// Frames without a marker give no event.
pub fn no_event_without_a_marker(can: &mut Can) {
    defmt::unwrap!(can.transmit(TxFrameHeader::classic(id()), &[1]));
    receive(can);
    block_for(Duration::from_millis(1));
    defmt::assert!(defmt::unwrap!(can.take_tx_event()).is_none());
    defmt::assert!(!can.take_tx_event_lost());
}

/// A full FIFO keeps its events and flags the one that found no room.
pub fn full_fifo_loses_the_newest_event(can: &mut Can) {
    defmt::assert_eq!(can.tx_event_capacity(), TX_EVENTS);
    for marker in 0..=TX_EVENTS {
        defmt::assert!(!can.take_tx_event_lost());
        defmt::unwrap!(can.transmit(marked(TxFrameHeader::classic(id()), marker), &[marker]));
        receive(can);
        block_for(Duration::from_millis(1));
    }
    defmt::assert!(can.take_tx_event_lost());
    defmt::assert!(!can.take_tx_event_lost());
    for marker in 0..TX_EVENTS {
        defmt::assert_eq!(event(can).marker, marker);
    }
    defmt::assert!(defmt::unwrap!(can.take_tx_event()).is_none());
    // room again
    defmt::unwrap!(can.transmit(marked(TxFrameHeader::classic(id()), 0x77), &[]));
    defmt::assert_eq!(event(can).marker, 0x77);
}

/// Starts a frame at a count of TIM3 without the CPU: the compare event makes a DMA write TXBAR.
pub trait TimedStart {
    /// The DMA writes the request of `frame` at the count `at` of TIM3.
    fn arm(&mut self, at: u16, frame: &ArmedTx);
    /// Stops the DMA and returns whether it had written.
    fn disarm(&mut self) -> bool;
}

/// How late frames started, in µs of TIM3.
#[derive(Default, defmt::Format)]
struct Late {
    max: u16,
    /// 0, 1, 2, 3 µs, and more.
    counts: [u32; 5],
}

impl Late {
    fn add(&mut self, late: u16) {
        self.max = self.max.max(late);
        self.counts[usize::from(late).min(4)] += 1;
    }
}

const TIMED_FRAMES: u32 = 500;

/// Frames that a DMA starts begin at the planned count, with interrupts off and the CPU busy on the controller's bus.
/// For comparison the CPU starts as many, with nothing else to do.
pub fn dma_starts_frames(can: &mut Can, start: &mut impl TimedStart) {
    let (mut by_dma, mut by_cpu) = (Late::default(), Late::default());
    for n in 0..TIMED_FRAMES {
        let header = marked(TxFrameHeader::classic(id()), n as u8);
        let prepared = defmt::unwrap!(can.prepare_transmit(header, &n.to_le_bytes()));
        let armed = defmt::unwrap!(can.arm_transmit(prepared));
        let at = can.timestamp_counter().wrapping_add(100 + (n % 7) as u16);
        critical_section::with(|_| {
            start.arm(at, &armed);
            while can.timestamp_counter().wrapping_sub(at) as i16 <= 20 {}
        });
        by_dma.add(event(can).timestamp.wrapping_sub(at));
        defmt::assert!(start.disarm(), "sent without the DMA");
        let request = defmt::unwrap!(can.armed_transmit_started(armed));
        receive(can);
        block_for(Duration::from_micros(200));
        defmt::assert_eq!(request.outcome(), Ok(Some(TxOutcome::Sent)));

        let prepared = defmt::unwrap!(can.prepare_transmit(header, &n.to_le_bytes()));
        let at = can.timestamp_counter().wrapping_add(100 + (n % 7) as u16);
        critical_section::with(|_| {
            while (can.timestamp_counter().wrapping_sub(at) as i16) < 0 {}
            defmt::unwrap!(can.start_transmit(prepared));
        });
        by_cpu.add(event(can).timestamp.wrapping_sub(at));
        receive(can);
        block_for(Duration::from_micros(200));
    }
    defmt::info!("started by the DMA {}, by the CPU {}", by_dma, by_cpu);
    defmt::assert!(by_dma.max <= 2);
}

/// A frame called off before its count is not sent, and its element takes the next frame.
pub fn dma_start_called_off(can: &mut Can, start: &mut impl TimedStart) {
    for n in 0..100u8 {
        let header = marked(TxFrameHeader::classic(id()), n);
        let prepared = defmt::unwrap!(can.prepare_transmit(header, &[0xEE]));
        let armed = defmt::unwrap!(can.arm_transmit(prepared));
        let at = can.timestamp_counter().wrapping_add(100);
        start.arm(at, &armed);
        // no other frame takes the element meanwhile
        defmt::assert_eq!(can.transmit(header, &[0xDD]), Err(Error::TxQueueFull));
        block_for(Duration::from_micros(40));
        defmt::assert!(!start.disarm(), "too late to call it off");
        let prepared = defmt::unwrap!(can.call_off_transmit(armed));
        block_for(Duration::from_micros(400));
        defmt::assert_eq!(can.tx_pending_count(), 0);
        defmt::assert!(defmt::unwrap!(can.take_tx_event()).is_none());
        // the CPU can still start it, or an urgent frame takes its element
        let marker = if n % 2 == 0 {
            defmt::unwrap!(can.start_transmit(prepared));
            n
        } else {
            defmt::unwrap!(can.transmit(marked(header, n ^ 0x80), &[n]));
            n ^ 0x80
        };
        defmt::assert_eq!(event(can).marker, marker);
        receive(can);
    }
}

/// What the interrupt handler reads events with, and the last one it read.
struct FromInterrupt {
    reader: Option<TxEventReader>,
    event: Option<TxEvent>,
}

static FROM_INTERRUPT: Mutex<RefCell<FromInterrupt>> = Mutex::new(RefCell::new(FromInterrupt {
    reader: None,
    event: None,
}));

/// FDCAN1's interrupt handler, for both lines.
pub fn on_interrupt(line: InterruptLine) {
    canzone::on_interrupt(FdCanInstance::FdCan1, line);
    critical_section::with(|cs| {
        let mut slot = FROM_INTERRUPT.borrow_ref_mut(cs);
        let event = match &mut slot.reader {
            Some(reader) => defmt::unwrap!(reader.take()),
            None => None,
        };
        if event.is_some() {
            slot.event = event;
        }
    });
}

/// The interrupt handler reads the event. FDCAN1's vectors are unmasked and call [on_interrupt].
pub fn event_read_in_the_interrupt(can: &mut Can) {
    critical_section::with(|cs| {
        FROM_INTERRUPT.borrow_ref_mut(cs).reader = Some(can.tx_event_reader());
    });
    can.enable_interrupts(Interrupts::TX_EVENT_FIFO_NEW_ENTRY);
    for marker in 1..=10 {
        defmt::unwrap!(can.transmit(marked(TxFrameHeader::classic(id()), marker), &[marker]));
        let rx = receive(can);
        let tx = wait("TX event from the interrupt", || {
            critical_section::with(|cs| FROM_INTERRUPT.borrow_ref_mut(cs).event.take())
        });
        defmt::assert_eq!(tx.marker, marker);
        defmt::assert_eq!(tx.timestamp, rx.timestamp);
    }
}
