//! Checks of transmit requests on one instance in internal loopback (FEATURES.md X3, X4, X6), run by the HIL crate of
//! each board. The board sets FDCAN1 to 1 Mbit/s nominal with timestamps from TIM3 at 1 MHz over 16 bits, a TX FIFO
//! alone (at most 8 elements), an RX FIFO 0 of the same length that takes every frame, and room for 3 TX events. Both
//! interrupt vectors are unmasked and call `canzone::on_interrupt`.
#![no_std]

use canzone::{
    Error, FdCan, Id, InternalLoopbackMode, Interrupts, RxFifo, StandardId, TimestampExtender,
    TxFrameHeader, TxOutcome, TxQueueTimes, TxRequest,
};
use embassy_time::{Duration, Instant, block_for};

type Can = FdCan<InternalLoopbackMode>;

/// Room in the TX event FIFO on every board.
pub const TX_EVENTS: u8 = 3;

const MAX_FIFO: usize = 8;

/// Bits of a classic frame with 8 data bytes and a standard identifier, from the start of frame to the next one:
/// without stuff bits, and with as many as there can be. One bit takes 1 us.
const FRAME_BITS: core::ops::RangeInclusive<u64> = 111..=135;

/// Longer than a full TX FIFO takes.
const TIMEOUT: Duration = Duration::from_millis(10);

const TX_ENDED: Interrupts = Interrupts::TX_COMPLETED.union(Interrupts::TX_CANCELLATION_FINISHED);

fn header() -> TxFrameHeader {
    TxFrameHeader::classic(Id::Standard(defmt::unwrap!(StandardId::new(0x123))))
}

/// Runs `fut`, polling it only after a wake.
fn block_on<F: Future>(fut: F) -> F::Output {
    let deadline = Instant::now() + TIMEOUT;
    defmt::unwrap!(
        hil_common::block_on_woken(|| Instant::now() >= deadline, fut),
        "not woken"
    )
}

/// Takes a received frame and returns its first data byte, the frame's number.
fn try_receive(can: &mut Can) -> Option<u8> {
    let mut buf = [0; 8];
    defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut buf)).map(|_| buf[0])
}

fn receive(can: &mut Can) -> u8 {
    let deadline = Instant::now() + TIMEOUT;
    loop {
        if let Some(number) = try_receive(can) {
            return number;
        }
        defmt::assert!(Instant::now() < deadline, "no frame received");
    }
}

fn wait_outcome(request: &TxRequest) -> TxOutcome {
    let deadline = Instant::now() + TIMEOUT;
    loop {
        if let Some(outcome) = defmt::unwrap!(request.outcome()) {
            return outcome;
        }
        defmt::assert!(Instant::now() < deadline, "request stays pending");
    }
}

/// Fills the TX FIFO with frames 0, 1, 2... and returns their requests and number.
fn fill(can: &mut Can) -> ([Option<TxRequest>; MAX_FIFO], usize) {
    let mut requests = [const { None }; MAX_FIFO];
    let len = usize::from(can.tx_fifo_free_level());
    defmt::assert!((1..=MAX_FIFO).contains(&len));
    for (number, request) in (0u8..).zip(requests.iter_mut().take(len)) {
        *request = Some(defmt::unwrap!(can.transmit(header(), &[number; 8])));
    }
    defmt::assert!(can.tx_queue_is_full());
    defmt::assert_eq!(
        can.transmit(header(), &[0; 8]),
        Err(Error::TxQueueFull),
        "one frame more than the FIFO holds"
    );
    (requests, len)
}

/// Each request reports its own end: the last one is cancelled, the ones before it are sent (X3, X4).
pub fn sent_and_cancelled(can: &mut Can) {
    let (requests, len) = fill(can);
    for request in requests.iter().flatten() {
        defmt::assert_eq!(request.outcome(), Ok(None));
    }
    let last = defmt::unwrap!(requests.get(len - 1).and_then(Option::as_ref));
    defmt::assert_eq!(can.abort_blocking(last), Ok(TxOutcome::NotSent));
    for (number, request) in (0u8..).zip(requests.iter().flatten().take(len - 1)) {
        defmt::assert_eq!(wait_outcome(request), TxOutcome::Sent);
        defmt::assert_eq!(receive(can), number);
    }
    // The cancelled element leaves no hole in the FIFO.
    block_for(Duration::from_millis(1));
    defmt::assert!(try_receive(can).is_none(), "the cancelled frame was sent");
    defmt::assert_eq!(usize::from(can.tx_fifo_free_level()), len);
    let next = defmt::unwrap!(can.transmit(header(), &[0x77; 8]));
    defmt::assert_eq!(wait_outcome(&next), TxOutcome::Sent);
    defmt::assert_eq!(receive(can), 0x77);
}

/// A prepared frame goes out when it is started, not before (X2a).
pub fn prepared_frame(can: &mut Can) {
    for number in 0..=can.tx_fifo_free_level() {
        let prepared = defmt::unwrap!(can.prepare_transmit(header(), &[number; 8]));
        block_for(Duration::from_millis(1));
        defmt::assert!(try_receive(can).is_none(), "sent before its start");
        let request = defmt::unwrap!(can.start_transmit(prepared));
        defmt::assert_eq!(wait_outcome(&request), TxOutcome::Sent);
        defmt::assert_eq!(receive(can), number);

        let prepared = defmt::unwrap!(can.prepare_transmit(header(), &[number; 8]));
        let request = defmt::unwrap!(can.start_transmit_at_once(prepared));
        if number % 2 == 0 {
            // The first look comes after the frame, whose outcome is that of the one before.
            block_for(Duration::from_millis(1));
        }
        defmt::assert_eq!(wait_outcome(&request), TxOutcome::Sent);
        defmt::assert_eq!(receive(can), number);
    }
}

/// The bits of the frame before are gone soon after a request, also while other frames wait. canzone takes the bits for
/// those of the new one after 16 looks (X2a).
///
/// `look` reads TXBRP and TXBTO.
pub fn old_bits_go(can: &mut Can, look: impl Fn() -> (u32, u32)) {
    // more frames than there are elements, so that each has old bits
    for _ in 0..2 * MAX_FIFO {
        let request = defmt::unwrap!(can.transmit(header(), &[0; 8]));
        defmt::assert_eq!(wait_outcome(&request), TxOutcome::Sent);
        receive(can);
    }
    let mut most = 0;
    for number in 0..1000 {
        for _ in 0..number % 3 {
            defmt::unwrap!(can.transmit(header(), &[0; 8]));
        }
        // another moment of the frame on the wire each time
        block_for(Duration::from_micros(number % 100));
        let prepared = defmt::unwrap!(can.prepare_transmit(header(), &[1; 8]));
        let (pending, sent) = look();
        let looks = critical_section::with(|_| {
            defmt::unwrap!(can.start_transmit_at_once(prepared));
            (0..100u32).find(|_| {
                let (now_pending, now_sent) = look();
                now_pending & !pending != 0 || sent & !now_sent != 0
            })
        });
        most = most.max(defmt::unwrap!(looks, "the old bits stay"));
        block_for(Duration::from_millis(1));
        while try_receive(can).is_some() {}
    }
    defmt::info!("looks that still showed old bits: {}", most);
    defmt::assert!(most <= 4, "{} looks", most);
}

/// A frame sent in between takes the element of the prepared one, which then can't be started (X2a).
pub fn prepared_frame_is_taken(can: &mut Can) {
    let prepared = defmt::unwrap!(can.prepare_transmit(header(), &[1; 8]));
    let urgent = defmt::unwrap!(can.transmit(header(), &[2; 8]));
    defmt::assert_eq!(can.start_transmit(prepared), Err(Error::PreparedTxTaken));
    defmt::assert_eq!(wait_outcome(&urgent), TxOutcome::Sent);
    defmt::assert_eq!(receive(can), 2);
    // Of two prepared frames only the last one is there.
    let first = defmt::unwrap!(can.prepare_transmit(header(), &[3; 8]));
    let second = defmt::unwrap!(can.prepare_transmit(header(), &[4; 8]));
    defmt::assert_eq!(can.start_transmit(first), Err(Error::PreparedTxTaken));
    let second = defmt::unwrap!(can.start_transmit(second));
    defmt::assert_eq!(wait_outcome(&second), TxOutcome::Sent);
    defmt::assert_eq!(receive(can), 4);
    defmt::assert!(try_receive(can).is_none(), "a frame too many");
}

/// One call cancels every frame that waits, and each frame reads back as it was queued (X3).
pub fn cancel_all_and_read_back(can: &mut Can) {
    let (requests, len) = fill(can);
    defmt::unwrap!(can.cancel_all(requests.iter().flatten()));
    for (number, request) in (0u8..).zip(requests.iter().flatten()) {
        let is_last = usize::from(number) == len - 1;
        match wait_outcome(request) {
            TxOutcome::NotSent => {}
            // The first ones may be out before the FIFO is full. The last one needs longer than the calls above.
            TxOutcome::Sent | TxOutcome::SentDespiteCancellation if !is_last => {
                defmt::assert_eq!(receive(can), number);
            }
            outcome => defmt::panic!("frame {}: {}", number, outcome),
        }
        let mut data = [0; 8];
        let (header, read) = defmt::unwrap!(can.read_tx_frame(request, &mut data));
        defmt::assert!(header.id == self::header().id && read == 8);
        defmt::assert_eq!(data, [number; 8]);
        defmt::assert_eq!(
            can.read_tx_frame(request, &mut data[..7]).err(),
            Some(Error::BufferTooSmall)
        );
    }
    block_for(Duration::from_millis(1));
    defmt::assert!(try_receive(can).is_none(), "a cancelled frame was sent");
    defmt::assert!(can.tx_fifo_is_empty());
}

/// A frame on the bus is sent although it is cancelled (X3).
pub fn cancelled_too_late(can: &mut Can) {
    let request = defmt::unwrap!(can.transmit(header(), &[1; 8]));
    // The frame takes at least 111 us.
    block_for(Duration::from_micros(20));
    defmt::assert_eq!(
        can.abort_blocking(&request),
        Ok(TxOutcome::SentDespiteCancellation)
    );
    defmt::assert_eq!(receive(can), 1);
    defmt::assert_eq!(
        can.abort_blocking(&request),
        Ok(TxOutcome::SentDespiteCancellation),
        "ended before"
    );
}

/// The handle of an old frame does not report or cancel a later frame in the same buffer (X4).
pub fn handle_outlives_its_buffer(can: &mut Can) {
    let len = can.tx_fifo_free_level();
    let first = defmt::unwrap!(can.transmit(header(), &[0; 8]));
    defmt::assert_eq!(wait_outcome(&first), TxOutcome::Sent);
    defmt::assert_eq!(receive(can), 0);

    // Once around the FIFO, up to the buffer of the first frame.
    for number in 1..=len {
        let request = defmt::unwrap!(can.transmit(header(), &[number; 8]));
        let same_buffer = request.buffer() == first.buffer();
        defmt::assert_eq!(same_buffer, number == len);
        if same_buffer {
            defmt::assert_eq!(first.outcome(), Ok(Some(TxOutcome::Sent)));
            defmt::assert_eq!(can.cancel(&first), Ok(()));
            defmt::assert_eq!(request.outcome(), Ok(None));
        }
        defmt::assert_eq!(wait_outcome(&request), TxOutcome::Sent);
        defmt::assert_eq!(receive(can), number);
    }
    defmt::assert_eq!(first.outcome(), Ok(Some(TxOutcome::Sent)));

    // And a second time.
    for number in 1..=len {
        let request = defmt::unwrap!(can.transmit(header(), &[number; 8]));
        defmt::assert_eq!(wait_outcome(&request), TxOutcome::Sent);
        defmt::assert_eq!(receive(can), number);
    }
    defmt::assert_eq!(first.outcome(), Err(Error::TxRequestExpired));
}

/// The interrupt handler wakes the task that waits for a frame, whenever the wait starts (X4).
pub fn end_of_a_request_wakes(can: &mut Can) {
    can.disable_interrupts(TX_ENDED);
    let mut request = defmt::unwrap!(can.transmit(header(), &[0; 8]));
    defmt::assert_eq!(
        block_on(request.finished()),
        Err(Error::InterruptDisabled),
        "nothing would end the wait"
    );
    defmt::assert_eq!(wait_outcome(&request), TxOutcome::Sent);
    defmt::assert_eq!(receive(can), 0);

    can.enable_interrupts(TX_ENDED);
    // From the request to well after the end of the frame, on the slowest and the fastest board.
    for turns in (0..60_000u32).step_by(240) {
        let mut request = defmt::unwrap!(can.transmit(header(), &[1; 8]));
        for _ in 0..turns {
            core::hint::spin_loop();
        }
        defmt::assert_eq!(block_on(request.finished()), Ok(TxOutcome::Sent));
        defmt::assert_eq!(receive(can), 1);
    }
}

/// `transmit_async` waits for a free element: more frames than the FIFO holds arrive in order, none is lost (X4).
pub fn transmit_waits_for_space(can: &mut Can) {
    let (_, len) = fill(can);
    let mut received = 0;
    for number in len as u8..40 {
        let request = block_on(can.transmit_async(header(), &[number; 8]));
        defmt::assert!(request.is_ok());
        while let Some(got) = try_receive(can) {
            defmt::assert_eq!(got, received);
            received += 1;
        }
    }
    while received < 40 {
        defmt::assert_eq!(receive(can), received);
        received += 1;
    }
    defmt::assert_eq!(usize::from(can.tx_fifo_free_level()), len);
}

/// A dropped `transmit_async` queues nothing (X4).
pub fn dropped_wait_queues_nothing(can: &mut Can) {
    let (_, len) = fill(can);
    let mut checks = 0;
    let given_up = hil_common::block_on_woken(
        || {
            checks += 1;
            // One poll, while the first frame is still on the bus.
            checks > 1
        },
        can.transmit_async(header(), &[0xEE; 8]),
    );
    defmt::assert!(given_up.is_none());
    for number in 0..len as u8 {
        defmt::assert_eq!(receive(can), number);
    }
    block_for(Duration::from_millis(1));
    defmt::assert!(try_receive(can).is_none());
}

/// `abort` waits for the cancellation, and returns at once for a request that has ended (X3).
pub fn abort_wakes(can: &mut Can) {
    let (mut requests, len) = fill(can);
    let last = defmt::unwrap!(requests.get_mut(len - 1).and_then(Option::as_mut));
    defmt::assert_eq!(block_on(can.abort(last)), Ok(TxOutcome::NotSent));
    defmt::assert_eq!(block_on(can.abort(last)), Ok(TxOutcome::NotSent));
    for number in 0..len as u8 - 1 {
        defmt::assert_eq!(receive(can), number);
    }
    let first = defmt::unwrap!(requests.get_mut(0).and_then(Option::as_mut));
    defmt::assert_eq!(block_on(can.abort(first)), Ok(TxOutcome::Sent));
}

/// Config mode ends the frames in the queue, and keeps the outcome of what was sent before (X4).
pub fn config_mode_drops_the_queue(mut can: Can) {
    let sent = defmt::unwrap!(can.transmit(header(), &[0xAA; 8]));
    block_for(Duration::from_millis(1));
    // Nobody asked for the outcome yet: the driver has to save it.
    let mut can = through_config_mode(can);
    defmt::assert_eq!(sent.outcome(), Ok(Some(TxOutcome::Sent)));

    let (requests, len) = fill(&mut can);
    let mut can = through_config_mode(can);
    let last = defmt::unwrap!(requests.get(len - 1).and_then(Option::as_ref));
    defmt::assert_eq!(last.outcome(), Ok(Some(TxOutcome::Dropped)));

    block_for(Duration::from_millis(1));
    while try_receive(&mut can).is_some() {}
    let next = defmt::unwrap!(can.transmit(header(), &[0xBB; 8]));
    defmt::assert_eq!(wait_outcome(&next), TxOutcome::Sent);
    defmt::assert_eq!(receive(&mut can), 0xBB);
}

fn through_config_mode(can: Can) -> Can {
    let can = defmt::unwrap!(can.into_config_mode().map_err(|(error, _)| error));
    defmt::unwrap!(can.into_internal_loopback().map_err(|(error, _)| error))
}

/// Frames requested together wait one frame longer each (X6).
pub fn queue_time_by_marker(can: &mut Can) {
    let mut time = TimestampExtender::new(can.timestamp_counter());
    let mut queue = TxQueueTimes::<{ TX_EVENTS as usize }>::new();
    let mut requested = [0; TX_EVENTS as usize];
    for (marker, requested) in (0x10..).zip(&mut requested) {
        *requested = time.now(can.timestamp_counter());
        defmt::unwrap!(queue.requested(marker, *requested));
        let mut header = header();
        header.marker = Some(marker);
        defmt::unwrap!(can.transmit(header, &[marker; 8]));
    }
    let deadline = Instant::now() + TIMEOUT;
    for (n, requested_at) in (0u64..).zip(requested) {
        let event = loop {
            if let Some(event) = defmt::unwrap!(can.take_tx_event()) {
                break event;
            }
            defmt::assert!(Instant::now() < deadline, "no TX event");
        };
        defmt::assert_eq!(u64::from(event.marker), 0x10 + n);
        let start = time.extend(can.timestamp_counter(), event.timestamp);
        let waited = defmt::unwrap!(queue.started(event.marker, start));
        defmt::info!("frame {} waited {} us", n, waited);
        // The first frame starts within 60 us, the others follow without a gap.
        let since_first = waited + requested_at - requested[0];
        defmt::assert!(since_first >= n * FRAME_BITS.start());
        defmt::assert!(since_first <= n * FRAME_BITS.end() + 60);
    }
    defmt::assert!(queue.is_empty());
}
