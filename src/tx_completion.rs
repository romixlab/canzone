//! What became of a transmit request, and waiting for it (FEATURES.md X4).
//!
//! Every request returns a [TxRequest]. It names one request, not just its buffer: when the buffer is used for a
//! later frame, the old handle still reports its own frame, and [Error::TxRequestExpired] once the buffer was used
//! a second time.
//!
//! The outcome comes from TXBRP, TXBTO and TXBCF, which keep it until the next request of the same buffer (RM0468
//! Rev 3 p. 2597-2600, RM0444 Rev 6 p. 1238-1241). It is saved before a buffer is used again. Asking for it needs
//! no interrupt. The async waits need [on_interrupt](crate::on_interrupt) to be called from the interrupt handlers.
//!
//! # Without automatic retransmission
//!
//! With `automatic_retransmit` off a frame that lost arbitration or failed is [TxOutcome::NotSent]. ES0491 Rev 9
//! section 2.22.3, "DAR mode transmission failure due to lost arbitration" (STM32H72x/73x, all revisions):
//! arbitration lost at the first two identifier bits can fail the transmission without ending the request. Such a
//! request looks like one that waits for the bus, so the driver cannot tell them apart. Give the wait a time limit
//! and call [FdCan::abort] or [FdCan::abort_blocking]: this clears the request as the erratum asks, and the frame
//! can be requested again.

use core::marker::PhantomData;

use crate::atomic::{AtomicU32, Ordering};
use crate::fdcan::Transmit;
use crate::message_ram_layout::TxBufferIdx;
use crate::pac::fdcan::Fdcan;
use crate::pac::fdcan::regs::{Txbar, Txbcr};
use crate::pac::variant::TX_BUFFERS_ALL;
use crate::util::checked_wait;
use crate::{Error, FdCan, FdCanInstance, TxFrameHeader};

#[cfg(feature = "asynchronous")]
use crate::Interrupts;
#[cfg(feature = "asynchronous")]
use core::{
    future::poll_fn,
    task::{Poll, Waker},
};
#[cfg(feature = "asynchronous")]
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, RawMutex};
#[cfg(feature = "asynchronous")]
use embassy_sync::waitqueue::AtomicWaker;

/// How a transmit request ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TxOutcome {
    /// The frame was sent and acknowledged.
    Sent,
    /// The frame was sent, a cancellation came too late.
    SentDespiteCancellation,
    /// The frame was cancelled, or its only attempt failed with automatic retransmission off.
    NotSent,
    /// The controller gave the request up without a result: Config mode was entered while it was pending, or the
    /// controller did not take it. A frame on the bus at that moment may still have been sent.
    Dropped,
}

impl TxOutcome {
    /// Whether the frame was sent and acknowledged.
    pub const fn is_sent(self) -> bool {
        matches!(self, Self::Sent | Self::SentDespiteCancellation)
    }

    /// `Dropped` is 0, so that a buffer without a request is, see [Slot::UNUSED].
    const fn code(self) -> u32 {
        match self {
            Self::Dropped => 0,
            Self::Sent => 1,
            Self::SentDespiteCancellation => 2,
            Self::NotSent => 3,
        }
    }

    /// Uses the two lowest bits of `code`.
    const fn from_code(code: u32) -> Self {
        match code & 0b11 {
            0 => Self::Dropped,
            1 => Self::Sent,
            2 => Self::SentDespiteCancellation,
            _ => Self::NotSent,
        }
    }
}

/// Where the latest request of a buffer stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Finished(TxOutcome),
    /// Written to TXBAR, not seen in TXBRP yet: TXBTO and TXBCF may still show the request before it.
    Requested,
    /// Seen in TXBRP: TXBTO and TXBCF belong to this request.
    Pending,
}

/// State of a buffer in one word: bits 0-2 the state of the latest request, bits 3-4 the outcome of the request
/// before it, bits 5-31 the number of the latest request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Slot(u32);

impl Slot {
    const REQUESTED: u32 = 4;
    const PENDING: u32 = 5;
    const STATE_MASK: u32 = 0b111;
    const PREVIOUS_SHIFT: u32 = 3;
    const GENERATION_SHIFT: u32 = 5;
    const GENERATION_MASK: u32 = u32::MAX >> Self::GENERATION_SHIFT;
    /// No request yet. All zeros, so that the static takes no flash and any memory that is zeroed can hold it.
    const UNUSED: Self = {
        let unused = Self::new(0, TxOutcome::Dropped, State::Finished(TxOutcome::Dropped));
        assert!(unused.0 == 0, "the static would need its values from flash");
        unused
    };

    const fn new(generation: u32, previous: TxOutcome, state: State) -> Self {
        let state = match state {
            State::Finished(outcome) => outcome.code(),
            State::Requested => Self::REQUESTED,
            State::Pending => Self::PENDING,
        };
        Self(
            state
                | previous.code() << Self::PREVIOUS_SHIFT
                | (generation & Self::GENERATION_MASK) << Self::GENERATION_SHIFT,
        )
    }

    const fn generation(self) -> u32 {
        self.0 >> Self::GENERATION_SHIFT
    }

    const fn previous(self) -> TxOutcome {
        TxOutcome::from_code(self.0 >> Self::PREVIOUS_SHIFT)
    }

    const fn state(self) -> State {
        match self.0 & Self::STATE_MASK {
            Self::REQUESTED => State::Requested,
            Self::PENDING => State::Pending,
            code => State::Finished(TxOutcome::from_code(code)),
        }
    }

    const fn with_state(self, state: State) -> Self {
        Self::new(self.generation(), self.previous(), state)
    }

    /// The buffer's next request. The current one must be finished.
    const fn next(self) -> Self {
        let previous = match self.state() {
            State::Finished(outcome) => outcome,
            State::Requested | State::Pending => TxOutcome::Dropped,
        };
        Self::new(
            self.generation().wrapping_add(1),
            previous,
            State::Requested,
        )
    }

    /// The outcome of request number `generation`, `None` while it is pending.
    const fn outcome_of(self, generation: u32) -> Result<Option<TxOutcome>, Error> {
        if generation == self.generation() {
            return Ok(match self.state() {
                State::Finished(outcome) => Some(outcome),
                State::Requested | State::Pending => None,
            });
        }
        if generation.wrapping_add(1) & Self::GENERATION_MASK == self.generation() {
            return Ok(Some(self.previous()));
        }
        Err(Error::TxRequestExpired)
    }
}

const TX_BUFFERS: usize = TX_BUFFERS_ALL.count_ones() as usize;

/// Requests of one instance.
struct Tracker {
    slots: [AtomicU32; TX_BUFFERS],
    /// Buffers with a task waiting for the outcome, one bit each.
    #[cfg(feature = "asynchronous")]
    waiting: AtomicU32,
    #[cfg(feature = "asynchronous")]
    finished: [AtomicWaker; TX_BUFFERS],
    /// The task waiting to put a frame into a buffer or the FIFO.
    #[cfg(feature = "asynchronous")]
    space: AtomicWaker,
}

impl Tracker {
    const fn new() -> Self {
        Self {
            slots: [const { AtomicU32::new(Slot::UNUSED.0) }; TX_BUFFERS],
            #[cfg(feature = "asynchronous")]
            waiting: AtomicU32::new(0),
            #[cfg(feature = "asynchronous")]
            finished: [const { AtomicWaker::new() }; TX_BUFFERS],
            #[cfg(feature = "asynchronous")]
            space: AtomicWaker::new(),
        }
    }

    /// Has `waker` woken when request number `generation` of buffer `idx` ends.
    ///
    /// Does nothing if the buffer was requested again: that request has ended, and the waker of the buffer belongs
    /// to the task that waits for the new one. Check the outcome afterwards.
    #[cfg(feature = "asynchronous")]
    fn wait_for(&self, idx: usize, generation: u32, waker: &Waker) {
        let (Some(slot), Some(finished)) = (self.slots.get(idx), self.finished.get(idx)) else {
            return;
        };
        // A task of higher priority must not request the buffer between the check and the registration.
        CriticalSectionRawMutex::new().lock(|| {
            if Slot(slot.load(Ordering::Acquire)).generation() == generation {
                finished.register(waker);
                self.waiting.fetch_or(1 << idx, Ordering::AcqRel);
            }
        });
    }

    /// Wakes the tasks waiting for an outcome of `buffers`, one bit each. They check it themselves and wait on if
    /// theirs is still open.
    #[cfg(feature = "asynchronous")]
    fn wake_finished(&self, buffers: u32) {
        // Mostly nobody waits: no critical section on Armv6-M then, and no walk over 32 wakers on the H7. A task that
        // registers later checks the outcome after that.
        if self.waiting.load(Ordering::Acquire) & buffers == 0 {
            return;
        }
        let waiting = self.waiting.fetch_and(!buffers, Ordering::AcqRel) & buffers;
        for (idx, waker) in self.finished.iter().enumerate() {
            if waiting & 1 << idx != 0 {
                waker.wake();
            }
        }
    }
}

static TRACKERS: [Tracker; FdCanInstance::COUNT] = [const { Tracker::new() }; FdCanInstance::COUNT];

fn tracker(instance: FdCanInstance) -> &'static Tracker {
    &TRACKERS[instance as usize]
}

/// The state word of `buffer`. `Ok` also means that the buffer number is a valid register bit.
fn slot(buffer: TxBufferIdx) -> Result<&'static AtomicU32, Error> {
    tracker(buffer.instance)
        .slots
        .get(buffer.idx())
        .ok_or(Error::TxBufferIndexOutOfRange)
}

/// What the registers say about one buffer.
#[derive(Clone, Copy, Debug, Default)]
struct Seen {
    /// TXBRP.TRPx
    pending: bool,
    /// TXBTO.TOx
    transmitted: bool,
    /// TXBCF.CFx
    cancelled: bool,
    /// The core may not have looked at the request yet: TXBAR.ARx is still set, or the core is stopped by INIT.
    waiting: bool,
}

impl Seen {
    /// TXBRP is read first: if it is clear, the bits read after it are those of the finished request. If it is set, the
    /// others tell nothing and are not read.
    fn read(can: Fdcan, idx: usize) -> Self {
        if can.txbrp().read().trp(idx) {
            return Self {
                pending: true,
                ..Self::default()
            };
        }
        Self {
            pending: false,
            cancelled: can.txbcf().read().cf(idx),
            transmitted: can.txbto().read().to(idx),
            waiting: can.txbar().read().ar(idx) || can.cccr().read().init(),
        }
    }

    const fn outcome(self) -> Option<TxOutcome> {
        match (self.transmitted, self.cancelled) {
            (true, false) => Some(TxOutcome::Sent),
            (true, true) => Some(TxOutcome::SentDespiteCancellation),
            (false, true) => Some(TxOutcome::NotSent),
            (false, false) => None,
        }
    }
}

/// Register reads after which a request that shows nowhere counts as not taken. TXBRP follows TXBAR within a few
/// kernel clock cycles (seen on STM32H725).
const SETTLE_READS: u32 = 256;

/// Looks at a request the core has taken, after which its bits can't be those of the request before it. On an STM32G0B1
/// and an STM32H725 they were gone at the first look (`hil/tx_completion`). Each look costs an interrupt about 1 us on
/// a Cortex-M0+ at 64 MHz.
const OWN_BITS_READS: u32 = 16;

/// The state after `state` (`Requested` or `Pending`) by what the registers show.
///
/// A new request resets TXBTO and TXBCF some clock cycles after the TXBAR write. Until they were seen clear, set
/// bits of a `Requested` one can be those of the request before it. It stays `Requested` while the core has not looked
/// at it, a `Pending` one never goes back.
fn settle(state: State, mut read: impl FnMut() -> Seen) -> State {
    let mut own_bits = state == State::Pending;
    let mut last = Seen::default();
    for _ in 0..OWN_BITS_READS {
        last = read();
        if last.pending {
            return State::Pending;
        }
        if state == State::Requested && last.waiting {
            return State::Requested;
        }
        match last.outcome() {
            Some(outcome) if own_bits => return State::Finished(outcome),
            Some(_) => {}
            None => own_bits = true,
        }
    }
    // Bits that stayed set all the time: the frame ended before the first read, with the outcome of the one before.
    State::Finished(last.outcome().unwrap_or(TxOutcome::Dropped))
}

/// Brings the state of `buffer` up to date with the registers and returns it.
fn refresh(can: Fdcan, buffer: TxBufferIdx) -> Result<Slot, Error> {
    let slot = slot(buffer)?;
    let mut current = slot.load(Ordering::Acquire);
    loop {
        let old = Slot(current);
        if let State::Finished(_) = old.state() {
            return Ok(old);
        }
        let new = old.with_state(settle(old.state(), || Seen::read(can, buffer.idx())));
        // Nothing to store, so no critical section on Armv6-M.
        if new == old && slot.load(Ordering::Acquire) == current {
            return Ok(old);
        }
        // Fails if an interrupt handler was faster, maybe with a newer request: then the reads may be about that one.
        match slot.compare_exchange(current, new.0, Ordering::AcqRel, Ordering::Acquire) {
            Ok(_) => return Ok(new),
            Err(changed) => current = changed,
        }
    }
}

/// Whether `buffer` can take a new frame.
fn is_free(can: Fdcan, buffer: TxBufferIdx) -> Result<bool, Error> {
    let finished = matches!(refresh(can, buffer)?.state(), State::Finished(_));
    Ok(finished && !can.txbrp().read().trp(buffer.idx()))
}

/// [Error::TxBufferPending] unless `buffer` can take a new frame.
#[cfg(feature = "h7")]
pub(crate) fn check_free(can: Fdcan, buffer: TxBufferIdx) -> Result<(), Error> {
    if is_free(can, buffer)? {
        Ok(())
    } else {
        Err(Error::TxBufferPending)
    }
}

/// The FIFO element to write next (TXFQS.TFQPI), [Error::TxQueueFull] without a free one.
///
/// A running Tx scan can delay the put index after a request (RM0468 Rev 3 p. 2596), so an index that still points
/// at a pending element is read again. An armed frame holds the element until it started or was called off.
pub(crate) fn free_fifo_element(can: Fdcan, instance: FdCanInstance) -> Result<TxBufferIdx, Error> {
    if crate::prepared_tx::fifo_is_reserved(instance) {
        return Err(Error::TxQueueFull);
    }
    for _ in 0..SETTLE_READS {
        let status = can.txfqs().read();
        if status.tfqf() {
            break;
        }
        let buffer = TxBufferIdx {
            instance,
            idx: status.tfqpi(),
        };
        if is_free(can, buffer)? {
            return Ok(buffer);
        }
    }
    Err(Error::TxQueueFull)
}

/// Requests the transmission of `buffer`, whose element is written.
///
/// Call it only with the `FdCan` borrowed mutably: two requests of one buffer must not overlap.
pub(crate) fn request(can: Fdcan, buffer: TxBufferIdx) -> Result<TxRequest, Error> {
    let request = request_at_once(can, buffer)?;
    let mask = 1u32 << buffer.idx();
    // Until the request shows in TXBRP, the bits of the one before it are in the way. A stopped core takes none.
    for _ in 0..SETTLE_READS {
        if can.txbrp().read().0 & mask != 0 {
            seen_pending(slot(buffer)?);
            return Ok(request);
        }
        if can.txbar().read().0 & mask == 0 || can.cccr().read().init() {
            break;
        }
    }
    refresh(can, buffer)?;
    Ok(request)
}

/// The request that was just written to TXBAR shows in TXBRP: [refresh] without another look at the registers.
fn seen_pending(slot: &AtomicU32) {
    let old = Slot(slot.load(Ordering::Acquire));
    if old.state() == State::Requested {
        let new = old.with_state(State::Pending);
        // Fails if an interrupt handler was faster: it knows more.
        _ = slot.compare_exchange(old.0, new.0, Ordering::AcqRel, Ordering::Acquire);
    }
}

/// [request] without a look at what the controller made of it. The state stays `Requested` until somebody asks, and
/// [settle] tells the bits of the request before it apart then.
///
/// The only place where the driver writes TXBAR. A DMA writes it for an [armed frame](crate::armed_tx).
pub(crate) fn request_at_once(can: Fdcan, buffer: TxBufferIdx) -> Result<TxRequest, Error> {
    before_request(can, buffer)?;
    // Zeros have no effect, a read-modify-write could request a buffer again.
    can.txbar().write_value(Txbar(1 << buffer.idx()));
    requested(buffer)
}

/// Saves what the registers say about the last request of `buffer`, which the next one resets.
/// [Error::TxBufferPending] if it has not ended.
pub(crate) fn before_request(can: Fdcan, buffer: TxBufferIdx) -> Result<(), Error> {
    if !is_free(can, buffer)? {
        return Err(Error::TxBufferPending);
    }
    crate::stats::before_tx_request(buffer.instance, can, 1 << buffer.idx());
    Ok(())
}

/// Numbers the request that was just written to TXBAR, after [before_request].
pub(crate) fn requested(buffer: TxBufferIdx) -> Result<TxRequest, Error> {
    let slot = slot(buffer)?;
    let next = Slot(slot.load(Ordering::Acquire)).next();
    let mask = 1u32 << buffer.idx();
    slot.store(next.0, Ordering::Release);
    // The interrupt of the request before this one may still be to come. Its task has to go before the task that waits
    // for this one takes the waker over.
    #[cfg(feature = "asynchronous")]
    tracker(buffer.instance).wake_finished(mask);
    crate::stats::after_tx_request(buffer.instance, mask);
    Ok(TxRequest {
        buffer,
        generation: next.generation(),
    })
}

/// Saves the outcomes before Config mode resets TXBRP, TXBTO and TXBCF (CCCR.CCE, RM0468 Rev 3 p. 2508) and drops
/// what is still pending. Call it with CCCR.INIT set and CCE still clear.
pub(crate) fn on_config_mode(can: Fdcan, instance: FdCanInstance) {
    // the put index starts over
    crate::prepared_tx::forget(instance);
    let tracker = tracker(instance);
    for (idx, slot) in tracker.slots.iter().enumerate() {
        let old = Slot(slot.load(Ordering::Acquire));
        let outcome = match old.state() {
            State::Finished(_) => continue,
            State::Requested => TxOutcome::Dropped,
            State::Pending => {
                let seen = Seen::read(can, idx);
                match seen.outcome() {
                    Some(outcome) if !seen.pending => outcome,
                    _ => TxOutcome::Dropped,
                }
            }
        };
        let new = old.with_state(State::Finished(outcome));
        // Fails only if an interrupt handler has just saved the outcome.
        _ = slot.compare_exchange(old.0, new.0, Ordering::AcqRel, Ordering::Acquire);
    }
    #[cfg(feature = "asynchronous")]
    tracker.wake_finished(TX_BUFFERS_ALL);
}

/// Saves the outcomes the registers show, before they may be lost with the registers. Pending requests stay pending.
pub(crate) fn save_outcomes(can: Fdcan, instance: FdCanInstance) {
    for idx in 0..TX_BUFFERS as u8 {
        _ = refresh(can, TxBufferIdx { instance, idx });
    }
}

/// Wakes the task that waits for a place in the FIFO.
#[cfg(feature = "asynchronous")]
pub(crate) fn wake_space(instance: FdCanInstance) {
    tracker(instance).space.wake();
}

/// Without async waits there is nobody to wake.
#[cfg(not(feature = "asynchronous"))]
pub(crate) fn wake_space(_: FdCanInstance) {}

/// Wakes the waiting tasks when a transmission completed or a cancellation finished.
#[cfg(feature = "asynchronous")]
pub(crate) fn on_flags(instance: FdCanInstance, flags: Interrupts) {
    if flags.intersects(TX_ENDED) {
        let tracker = tracker(instance);
        tracker.wake_finished(TX_BUFFERS_ALL);
        tracker.space.wake();
    }
}

/// Without async waits there is nobody to wake.
#[cfg(not(feature = "asynchronous"))]
pub(crate) fn on_flags(_: FdCanInstance, _: crate::Interrupts) {}

/// Every pending request ends with one of these.
#[cfg(feature = "asynchronous")]
const TX_ENDED: Interrupts = Interrupts::TX_COMPLETED.union(Interrupts::TX_CANCELLATION_FINISHED);

/// One transmit request.
///
/// It can be dropped at any time: the frame is sent anyway. To cancel it, pass it to [FdCan::cancel],
/// [FdCan::abort] or [FdCan::abort_blocking].
///
/// Requests are numbered per buffer with 27 bits. A handle kept for 2^27 further requests of its buffer would be
/// taken for a new one.
#[derive(Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxRequest {
    buffer: TxBufferIdx,
    generation: u32,
}

/// The requests that were pending at one look at the registers, from [FdCan::tx_pending].
///
/// It answers for all requests, where [TxRequest::outcome] reads up to five registers for each. No request can be made
/// while it is held.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxPending<'a> {
    instance: FdCanInstance,
    /// TXBAR: the controller may not have looked at them yet
    added: u32,
    /// TXBRP
    pending: u32,
    _can: PhantomData<&'a ()>,
}

impl TxPending<'_> {
    /// A request stays in TXBAR until the controller has scanned it, then it is in TXBRP: TXBAR is read first, so one that
    /// moves in between is seen.
    pub(crate) fn read(can: Fdcan, instance: FdCanInstance) -> Self {
        let added = can.txbar().read().0;
        Self {
            instance,
            added,
            pending: can.txbrp().read().0,
            _can: PhantomData,
        }
    }

    /// The TX buffers with a request, one bit each.
    pub(crate) const fn buffers(&self) -> u32 {
        self.added | self.pending
    }

    /// How many there were, in the FIFO and in dedicated buffers, with the one on the bus.
    pub const fn count(&self) -> u32 {
        self.buffers().count_ones()
    }

    /// Whether `request` was one of them. False when it had ended, and for a request of another controller. Then
    /// [TxRequest::outcome] tells more.
    pub fn contains(&self, request: &TxRequest) -> bool {
        let mask = 1u32 << request.buffer.idx();
        if request.buffer.instance != self.instance || self.buffers() & mask == 0 {
            return false;
        }
        let Ok(slot) = slot(request.buffer) else {
            return false;
        };
        if Slot(slot.load(Ordering::Acquire)).generation() != request.generation {
            return false;
        }
        if self.pending & mask != 0 {
            seen_pending(slot);
        }
        true
    }
}

impl TxRequest {
    /// The TX buffer or FIFO element that holds the frame.
    pub const fn buffer(&self) -> TxBufferIdx {
        self.buffer
    }

    /// How the request ended, `None` while it is pending.
    ///
    /// It never waits for the bus and can be called from anywhere, also without interrupts.
    /// [Error::TxRequestExpired] if the buffer was requested at least twice since.
    pub fn outcome(&self) -> Result<Option<TxOutcome>, Error> {
        self.outcome_in(self.buffer.instance.regs())
    }

    /// Whether the buffer was not requested again since.
    fn is_the_last(&self) -> Result<bool, Error> {
        let slot = Slot(slot(self.buffer)?.load(Ordering::Acquire));
        Ok(slot.generation() == self.generation)
    }

    fn outcome_in(&self, can: Fdcan) -> Result<Option<TxOutcome>, Error> {
        refresh(can, self.buffer)?.outcome_of(self.generation)
    }

    /// Waits until the request ends and returns how.
    ///
    /// Needs the interrupts `TX_COMPLETED` and `TX_CANCELLATION_FINISHED` enabled for as long as
    /// it waits, [Error::InterruptDisabled] otherwise. [FdCan::transmit_async] enables them, or
    /// [FdCan::enable_interrupts]. A frame that nobody acknowledges stays pending: put a time limit around the wait
    /// and [FdCan::abort] it.
    #[cfg(feature = "asynchronous")]
    pub async fn finished(&mut self) -> Result<TxOutcome, Error> {
        self.finished_in(self.buffer.instance.regs()).await
    }

    #[cfg(feature = "asynchronous")]
    async fn finished_in(&mut self, can: Fdcan) -> Result<TxOutcome, Error> {
        let tracker = tracker(self.buffer.instance);
        poll_fn(|cx| {
            // An ended request must not touch the waker: a later request of the buffer may use it.
            if let Some(result) = self.outcome_in(can).transpose() {
                return Poll::Ready(result);
            }
            let enabled = Interrupts::from_bits_truncate(can.ie().read().0);
            if !enabled.contains(TX_ENDED) {
                return Poll::Ready(Err(Error::InterruptDisabled));
            }
            tracker.wait_for(self.buffer.idx(), self.generation, cx.waker());
            // Again: an end before the registration woke nobody.
            match self.outcome_in(can).transpose() {
                Some(result) => Poll::Ready(result),
                None => Poll::Pending,
            }
        })
        .await
    }
}

impl<M: Transmit> FdCan<M> {
    /// Asks the controller to cancel `request` and does not wait; [TxRequest::outcome] tells how it ended.
    ///
    /// A frame already on the bus is not interrupted. Does nothing if the request has ended, so it never hits a later
    /// frame in the same buffer.
    pub fn cancel(&mut self, request: &TxRequest) -> Result<(), Error> {
        if request.buffer.instance != self.instance {
            return Err(Error::WrongInstance);
        }
        match request.outcome_in(self.can) {
            Ok(None) => {
                self.can
                    .txbcr()
                    .write_value(Txbcr(1 << request.buffer.idx()));
                Ok(())
            }
            // Two later requests of this buffer mean that this one has ended.
            Ok(Some(_)) | Err(Error::TxRequestExpired) => Ok(()),
            Err(error) => Err(error),
        }
    }

    /// Asks the controller to cancel all of `requests` at once and does not wait, see [FdCan::cancel].
    ///
    /// Requests that have ended are left out. With one of another instance nothing is cancelled, and it returns
    /// [Error::WrongInstance].
    pub fn cancel_all<'a>(
        &mut self,
        requests: impl IntoIterator<Item = &'a TxRequest>,
    ) -> Result<(), Error> {
        let mut pending = 0;
        for request in requests {
            if request.buffer.instance != self.instance {
                return Err(Error::WrongInstance);
            }
            match request.outcome_in(self.can) {
                Ok(None) => pending |= 1 << request.buffer.idx(),
                // Two later requests of this buffer mean that this one has ended.
                Ok(Some(_)) | Err(Error::TxRequestExpired) => {}
                Err(error) => return Err(error),
            }
        }
        if pending != 0 {
            self.can.txbcr().write_value(Txbcr(pending));
        }
        Ok(())
    }

    /// Reads the frame of `request` back from the message RAM: its header, and the length to pass with `data` to a
    /// transmit call. A remote frame has a length but no data.
    ///
    /// It works while the frame is pending and after it ended, until the buffer is requested again:
    /// [Error::TxRequestExpired] then. A new layout and `rewrite_message_ram` erase the frame, and this can't tell: read
    /// it before. [Error::BufferTooSmall] if `data` is shorter than the frame's data.
    pub fn read_tx_frame(
        &self,
        request: &TxRequest,
        data: &mut [u8],
    ) -> Result<(TxFrameHeader, usize), Error> {
        let buffer = request.buffer;
        if buffer.instance != self.instance {
            return Err(Error::WrongInstance);
        }
        if !request.is_the_last()? {
            return Err(Error::TxRequestExpired);
        }
        let ram = self.message_ram();
        #[cfg(feature = "h7")]
        if self.config.layout.tx_buffer_addr(buffer.idx).is_some() {
            return ram.tx_buffer(buffer)?.read(data);
        }
        ram.tx_fifo_element(buffer.idx)?.read(data)
    }

    /// Cancels `request` and waits until it has ended.
    ///
    /// Returns the outcome at once if it had already ended. [Error::Timeout] after `timeout_iterations_long` checks.
    pub fn abort_blocking(&mut self, request: &TxRequest) -> Result<TxOutcome, Error> {
        self.cancel(request)?;
        checked_wait(
            || matches!(request.outcome_in(self.can), Ok(None)),
            self.config.timeout_iterations_long,
        )?;
        request.outcome_in(self.can)?.ok_or(Error::Timeout)
    }

    /// Cancels `request` and waits until it has ended. The async variant of [FdCan::abort_blocking].
    ///
    /// Enables the interrupts it needs, they stay enabled. The cancellation goes on if the future is dropped.
    #[cfg(feature = "asynchronous")]
    pub async fn abort(&mut self, request: &mut TxRequest) -> Result<TxOutcome, Error> {
        self.enable_interrupts(TX_ENDED);
        self.cancel(request)?;
        request.finished_in(self.can).await
    }

    /// Waits for a free TX FIFO element and queues the frame, see [FdCan::transmit].
    ///
    /// Returns when the frame is queued, [TxRequest::finished] waits until it is sent. Enables the interrupts it
    /// needs, they stay enabled. Nothing is queued if the future is dropped before it returns.
    #[cfg(feature = "asynchronous")]
    pub async fn transmit_async(
        &mut self,
        header: TxFrameHeader,
        data: &[u8],
    ) -> Result<TxRequest, Error> {
        self.when_free(|can| can.transmit(header, data)).await
    }

    /// Waits until dedicated buffer `idx` is free, then writes and requests it, see [FdCan::write_tx_buffer_pend].
    ///
    /// Interrupts and dropping the future as in [FdCan::transmit_async].
    #[cfg(all(feature = "asynchronous", feature = "h7"))]
    pub async fn write_tx_buffer_async(
        &mut self,
        idx: TxBufferIdx,
        header: TxFrameHeader,
        data: &[u8],
    ) -> Result<TxRequest, Error> {
        self.when_free(|can| can.write_tx_buffer_pend(idx, header, data))
            .await
    }

    /// Repeats `attempt` on every ended transmission until it finds a free place.
    #[cfg(feature = "asynchronous")]
    async fn when_free(
        &mut self,
        mut attempt: impl FnMut(&mut Self) -> Result<TxRequest, Error>,
    ) -> Result<TxRequest, Error> {
        self.enable_interrupts(TX_ENDED);
        poll_fn(|cx| {
            // First the waker, then the attempt: an end between the two wakes this task again.
            tracker(self.instance).space.register(cx.waker());
            match attempt(self) {
                Err(Error::TxQueueFull | Error::TxBufferPending) => Poll::Pending,
                result => Poll::Ready(result),
            }
        })
        .await
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::InternalLoopbackMode;
    use crate::PreparedTx;
    use crate::config::FdCanConfig;
    use crate::test_lock::alone;
    use core::marker::PhantomData;

    type Block = [u32; 0x400 / 4];

    /// Registers in RAM. The tests play the core's part.
    fn registers(block: &mut Block) -> Fdcan {
        // SAFETY: the block covers every FDCAN register, and each test keeps it until its end.
        unsafe { Fdcan::from_ptr(block.as_mut_ptr().cast()) }
    }

    /// Host tests run in parallel and share the trackers: those on FDCAN1 hold [alone], the others use own buffers.
    fn buffer(instance: FdCanInstance, idx: u8) -> TxBufferIdx {
        TxBufferIdx { instance, idx }
    }

    /// The core takes the request written to TXBAR.
    fn core_takes(can: Fdcan) {
        let requested = can.txbar().read().0;
        can.txbar().write_value(Txbar(0));
        can.txbto().modify(|w| w.0 &= !requested);
        can.txbcf().modify(|w| w.0 &= !requested);
        can.txbrp().modify(|w| w.0 |= requested);
    }

    /// The core ends the pending request of buffer `idx`.
    fn core_ends(can: Fdcan, idx: usize, transmitted: bool, cancelled: bool) {
        can.txbrp().modify(|w| w.set_trp(idx, false));
        can.txbto().modify(|w| w.set_to(idx, transmitted));
        can.txbcf().modify(|w| w.set_cf(idx, cancelled));
    }

    const OUTCOMES: [TxOutcome; 4] = [
        TxOutcome::Sent,
        TxOutcome::SentDespiteCancellation,
        TxOutcome::NotSent,
        TxOutcome::Dropped,
    ];

    #[test]
    fn slot_keeps_its_fields() {
        for previous in OUTCOMES {
            for state in [State::Requested, State::Pending]
                .into_iter()
                .chain(OUTCOMES.map(State::Finished))
            {
                for generation in [0, 1, Slot::GENERATION_MASK] {
                    let slot = Slot::new(generation, previous, state);
                    assert_eq!(slot.generation(), generation);
                    assert_eq!(slot.previous(), previous);
                    assert_eq!(slot.state(), state);
                }
            }
        }
    }

    #[test]
    fn slot_answers_for_two_requests() {
        // Also over the wrap of the request number.
        for generation in [1, 7, Slot::GENERATION_MASK] {
            let first = Slot::new(generation, TxOutcome::Dropped, State::Pending);
            assert_eq!(first.outcome_of(generation), Ok(None));

            let first = first.with_state(State::Finished(TxOutcome::NotSent));
            assert_eq!(first.outcome_of(generation), Ok(Some(TxOutcome::NotSent)));

            let second = first.next();
            assert_eq!(second.state(), State::Requested);
            assert_eq!(second.outcome_of(second.generation()), Ok(None));
            assert_eq!(second.outcome_of(generation), Ok(Some(TxOutcome::NotSent)));

            let third = second.with_state(State::Finished(TxOutcome::Sent)).next();
            assert_eq!(third.outcome_of(generation), Err(Error::TxRequestExpired));
            assert_eq!(
                third.outcome_of(second.generation()),
                Ok(Some(TxOutcome::Sent))
            );
        }
    }

    #[test]
    fn one_look_tells_which_requests_are_pending() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan1;
        on_config_mode(can, instance);
        let [sent, on_bus, added] = [0, 1, 2].map(|idx| buffer(instance, idx));
        let sent = request_at_once(can, sent).unwrap();
        let on_bus = request_at_once(can, on_bus).unwrap();
        can.txbar().write_value(Txbar(0b011));
        core_takes(can);
        core_ends(can, 0, true, false);
        let added = request_at_once(can, added).unwrap();

        let pending = TxPending::read(can, instance);
        assert_eq!(pending.count(), 2);
        assert!(!pending.contains(&sent), "it ended");
        assert!(pending.contains(&on_bus) && pending.contains(&added));
        let state = |request: &TxRequest| {
            Slot(slot(request.buffer).unwrap().load(Ordering::Acquire)).state()
        };
        assert_eq!(
            state(&on_bus),
            State::Pending,
            "its bits are its own from now on"
        );
        assert_eq!(state(&added), State::Requested, "only in TXBAR");

        // a later request of the same buffer is another one
        core_ends(can, 1, true, false);
        let again = request_at_once(can, on_bus.buffer).unwrap();
        let pending = TxPending::read(can, instance);
        assert!(pending.contains(&again) && !pending.contains(&on_bus));
        on_config_mode(can, instance);
    }

    const PENDING: Seen = Seen {
        pending: true,
        transmitted: false,
        cancelled: false,
        waiting: false,
    };
    const NOTHING: Seen = Seen {
        pending: false,
        ..PENDING
    };
    const SENT: Seen = Seen {
        transmitted: true,
        ..NOTHING
    };
    const CANCELLED: Seen = Seen {
        cancelled: true,
        ..NOTHING
    };

    /// Settles on `reads`, the last one repeated.
    fn settle_on(state: State, reads: &[Seen]) -> State {
        let mut reads = reads.iter().copied();
        let mut last = NOTHING;
        settle(state, || {
            last = reads.next().unwrap_or(last);
            last
        })
    }

    #[test]
    fn settle_a_new_request() {
        use State::*;
        assert_eq!(settle_on(Requested, &[PENDING]), Pending);
        // The bits of the request before it are still there, then TXBRP follows.
        assert_eq!(settle_on(Requested, &[SENT, SENT, PENDING]), Pending);
        assert_eq!(settle_on(Requested, &[SENT, NOTHING, PENDING]), Pending);
        // Old outcome, cleared, already ended.
        assert_eq!(
            settle_on(Requested, &[SENT, NOTHING, CANCELLED]),
            Finished(TxOutcome::NotSent)
        );
        // Ended before the first read, with the same outcome as the one before.
        assert_eq!(settle_on(Requested, &[SENT]), Finished(TxOutcome::Sent));
        assert_eq!(
            settle_on(Requested, &[NOTHING]),
            Finished(TxOutcome::Dropped)
        );
        let waiting = Seen {
            waiting: true,
            ..SENT
        };
        assert_eq!(settle_on(Requested, &[waiting]), Requested);
        assert_eq!(settle_on(Requested, &[waiting, PENDING]), Requested);
    }

    #[test]
    fn a_request_seen_pending_keeps_what_an_interrupt_found() {
        let requested = Slot::new(7, TxOutcome::NotSent, State::Requested);
        let ended = requested.with_state(State::Finished(TxOutcome::Sent));
        let pending = requested.with_state(State::Pending);
        for (before, after) in [(requested, pending), (pending, pending), (ended, ended)] {
            let slot = AtomicU32::new(before.0);
            seen_pending(&slot);
            assert_eq!(Slot(slot.load(Ordering::Acquire)), after);
        }
    }

    #[test]
    fn settle_a_pending_request() {
        use State::*;
        assert_eq!(settle_on(Pending, &[PENDING]), Pending);
        assert_eq!(settle_on(Pending, &[SENT]), Finished(TxOutcome::Sent));
        assert_eq!(
            settle_on(Pending, &[CANCELLED]),
            Finished(TxOutcome::NotSent)
        );
        let both = Seen {
            cancelled: true,
            ..SENT
        };
        assert_eq!(
            settle_on(Pending, &[both]),
            Finished(TxOutcome::SentDespiteCancellation)
        );
        assert_eq!(settle_on(Pending, &[NOTHING]), Finished(TxOutcome::Dropped));
        // Bus-off stops the core (INIT), but the request is over.
        let stopped = Seen {
            waiting: true,
            ..NOTHING
        };
        assert_eq!(settle_on(Pending, &[stopped]), Finished(TxOutcome::Dropped));
        // The bits may follow TXBRP a little later.
        assert_eq!(
            settle_on(Pending, &[stopped, CANCELLED]),
            Finished(TxOutcome::NotSent)
        );
    }

    #[test]
    fn handle_reports_its_own_frame() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let buffer = buffer(FdCanInstance::FdCan1, 0);

        let first = request(can, buffer).expect("buffer is free");
        assert_eq!(can.txbar().read().0, 1);
        assert_eq!(first.outcome_in(can), Ok(None));
        assert_eq!(request(can, buffer), Err(Error::TxBufferPending));
        core_takes(can);
        assert_eq!(first.outcome_in(can), Ok(None));
        assert_eq!(request(can, buffer), Err(Error::TxBufferPending));
        core_ends(can, 0, true, false);

        // TXBTO still shows the first frame when the second is requested.
        let second = request(can, buffer).expect("first frame was sent");
        assert_eq!(first.outcome_in(can), Ok(Some(TxOutcome::Sent)));
        assert_eq!(second.outcome_in(can), Ok(None));
        core_takes(can);
        core_ends(can, 0, false, true);
        assert_eq!(second.outcome_in(can), Ok(Some(TxOutcome::NotSent)));
        assert_eq!(first.outcome_in(can), Ok(Some(TxOutcome::Sent)));

        let third = request(can, buffer).expect("second frame was cancelled");
        assert_eq!(first.outcome_in(can), Err(Error::TxRequestExpired));
        assert_eq!(second.outcome_in(can), Ok(Some(TxOutcome::NotSent)));
        core_takes(can);
        core_ends(can, 0, false, false);
        assert_eq!(third.outcome_in(can), Ok(Some(TxOutcome::Dropped)));
    }

    /// The reset clears TXBTO, but the frame was sent before the sleep.
    #[test]
    fn a_reset_during_sleep_keeps_the_outcome() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan1;
        let sent = request(can, buffer(instance, 0)).expect("buffer is free");
        core_takes(can);
        assert_eq!(sent.outcome_in(can), Ok(None));
        let pending = request(can, buffer(instance, 1)).expect("buffer is free");
        core_takes(can);
        core_ends(can, 0, true, false);

        can.cccr().modify(|w| {
            w.set_init(true);
            w.set_csa(true);
        });
        assert!(driver(can, instance).into_sleep().is_ok());
        assert_eq!(pending.outcome_in(can), Ok(None));

        can.txbto().modify(|w| w.set_to(0, false));
        can.txbrp().modify(|w| w.set_trp(1, false));
        assert_eq!(sent.outcome_in(can), Ok(Some(TxOutcome::Sent)));
        assert_eq!(pending.outcome_in(can), Ok(Some(TxOutcome::Dropped)));
    }

    #[test]
    fn config_mode_ends_every_request() {
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan2;

        let pending = request(can, buffer(instance, 0)).expect("buffer is free");
        core_takes(can);
        assert_eq!(pending.outcome_in(can), Ok(None));
        let sent = request(can, buffer(instance, 1)).expect("buffer is free");
        core_takes(can);
        assert_eq!(sent.outcome_in(can), Ok(None));
        core_ends(can, 1, true, false);
        let not_taken = request(can, buffer(instance, 2)).expect("buffer is free");

        #[cfg(feature = "asynchronous")]
        let mut finish = crate::asynchronous::unless_reset(crate::asynchronous::resets(instance));
        assert!(driver(can, instance).into_config_mode().is_ok());
        // The receivers learn of it too (Y3).
        #[cfg(feature = "asynchronous")]
        assert!(!finish(&|| panic!("acknowledged after a reset")));
        assert_eq!(pending.outcome_in(can), Ok(Some(TxOutcome::Dropped)));
        assert_eq!(sent.outcome_in(can), Ok(Some(TxOutcome::Sent)));
        assert_eq!(not_taken.outcome_in(can), Ok(Some(TxOutcome::Dropped)));
    }

    fn driver(can: Fdcan, instance: FdCanInstance) -> FdCan<InternalLoopbackMode> {
        FdCan {
            can,
            instance,
            config: FdCanConfig::default(),
            _mode: PhantomData,
        }
    }

    #[test]
    fn cancel_hits_only_its_own_frame() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let mut driver = driver(can, FdCanInstance::FdCan1);
        driver.config.timeout_iterations_long = 4;
        let buffer = buffer(FdCanInstance::FdCan1, 1);

        let first = request(can, buffer).expect("buffer is free");
        core_takes(can);
        assert_eq!(driver.abort_blocking(&first), Err(Error::Timeout));
        assert_eq!(can.txbcr().read().0, 1 << 1);
        core_ends(can, 1, false, true);
        can.txbcr().write_value(Txbcr(0));
        assert_eq!(driver.abort_blocking(&first), Ok(TxOutcome::NotSent));

        let second = request(can, buffer).expect("first frame was cancelled");
        core_takes(can);
        assert_eq!(driver.cancel(&first), Ok(()));
        assert_eq!(driver.abort_blocking(&first), Ok(TxOutcome::NotSent));
        assert_eq!(can.txbcr().read().0, 0, "the second frame was cancelled");
        assert_eq!(second.outcome_in(can), Ok(None));

        driver.instance = FdCanInstance::FdCan2;
        assert_eq!(driver.cancel(&second), Err(Error::WrongInstance));
        assert_eq!(can.txbcr().read().0, 0);
    }

    #[test]
    fn cancel_all_writes_once_and_only_what_is_pending() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan1;
        let mut driver = driver(can, instance);
        let requests = [0, 1, 2].map(|idx| {
            let request = request(can, buffer(instance, idx)).expect("buffer is free");
            core_takes(can);
            request
        });
        core_ends(can, 1, true, false);
        assert_eq!(driver.cancel_all(&requests), Ok(()));
        assert_eq!(can.txbcr().read().0, 0b101);

        can.txbcr().write_value(Txbcr(0));
        assert_eq!(driver.cancel_all(&requests[1..2]), Ok(()));
        assert_eq!(can.txbcr().read().0, 0, "an ended request was cancelled");

        driver.instance = FdCanInstance::FdCan2;
        assert_eq!(driver.cancel_all(&requests), Err(Error::WrongInstance));
        assert_eq!(can.txbcr().read().0, 0);
        core_ends(can, 0, false, true);
        core_ends(can, 2, false, true);
    }

    /// The message RAM does not exist on the host: only the refusals are tested here.
    #[test]
    fn a_frame_is_not_read_after_its_buffer_was_requested_again() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan1;
        let mut driver = driver(can, instance);
        let first = request(can, buffer(instance, 0)).expect("buffer is free");
        core_takes(can);
        assert_eq!(first.is_the_last(), Ok(true));
        core_ends(can, 0, true, false);
        assert_eq!(first.is_the_last(), Ok(true));
        let second = request(can, buffer(instance, 0)).expect("first frame was sent");
        core_takes(can);
        core_ends(can, 0, true, false);
        assert_eq!(second.is_the_last(), Ok(true));

        let mut data = [0; 64];
        let expired = driver.read_tx_frame(&first, &mut data);
        assert_eq!(expired.err(), Some(Error::TxRequestExpired));
        driver.instance = FdCanInstance::FdCan2;
        let foreign = driver.read_tx_frame(&second, &mut data);
        assert_eq!(foreign.err(), Some(Error::WrongInstance));
    }

    #[test]
    fn the_fifo_is_empty_only_with_all_elements_free() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan1;
        #[cfg_attr(
            not(feature = "h7"),
            expect(unused_mut, reason = "the layout is fixed")
        )]
        let mut driver = driver(can, instance);
        // On H7 one dedicated buffer, then the three elements of the FIFO.
        #[cfg(feature = "h7")]
        {
            driver.config.layout.tx_buffers_len = 1;
            driver.config.layout.tx_fifo_or_queue_len = 3;
        }
        let first = if cfg!(feature = "h7") { 1 } else { 0 };
        can.txfqs().modify(|w| w.set_tffl(3));
        assert!(driver.tx_fifo_is_empty());

        // Just requested: the free level is still the old one.
        request(can, buffer(instance, first)).expect("element is free");
        assert!(!driver.tx_fifo_is_empty());
        core_takes(can);
        can.txfqs().modify(|w| w.set_tffl(2));
        assert!(!driver.tx_fifo_is_empty());
        // Cancelled, but still in the FIFO behind another one.
        core_ends(can, first.into(), false, true);
        assert!(!driver.tx_fifo_is_empty());
        can.txfqs().modify(|w| w.set_tffl(3));
        assert!(driver.tx_fifo_is_empty());

        #[cfg(feature = "h7")]
        {
            request(can, buffer(instance, 0)).expect("buffer is free");
            core_takes(can);
            assert!(driver.tx_fifo_is_empty(), "a dedicated buffer counted");
            core_ends(can, 0, true, false);
        }
    }

    #[test]
    fn the_longest_data_is_that_of_a_tx_element() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        #[cfg_attr(
            not(feature = "h7"),
            expect(unused_mut, reason = "the layout is fixed")
        )]
        let mut driver = driver(can, FdCanInstance::FdCan1);
        #[cfg(feature = "h7")]
        {
            use crate::message_ram_layout::DataFieldSize;
            let layout = &mut driver.config.layout;
            (layout.tx_buffers_len, layout.tx_fifo_or_queue_len) = (0, 0);
            assert_eq!(driver.tx_data_len_max(), 0);
            for (size, len) in [(DataFieldSize::_8Bytes, 8), (DataFieldSize::_48Bytes, 48)] {
                let layout = &mut driver.config.layout;
                layout.tx_buffers_data_size = size;
                (layout.tx_buffers_len, layout.tx_fifo_or_queue_len) = (1, 0);
                assert_eq!(driver.tx_data_len_max(), len);
                let layout = &mut driver.config.layout;
                (layout.tx_buffers_len, layout.tx_fifo_or_queue_len) = (0, 3);
                assert_eq!(driver.tx_data_len_max(), len);
            }
        }
        #[cfg(not(feature = "h7"))]
        assert_eq!(driver.tx_data_len_max(), 64);
    }

    #[test]
    fn armed_frame_keeps_the_fifo() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan1;
        let mut driver = driver(can, instance);
        can.txfqs().modify(|w| w.set_tfqpi(1));
        let element = buffer(instance, 1);
        // the bits of the frame before, which was sent
        let before = request(can, element).expect("element is free");
        core_takes(can);
        core_ends(can, 1, true, false);

        let armed = driver.arm_transmit(PreparedTx::written(element));
        let armed = armed.expect("the element is free");
        assert_eq!(armed.request_bits(), 0b10);
        assert_eq!(can.txbar().read().0, 0, "the driver requested it");
        assert_eq!(free_fifo_element(can, instance), Err(Error::TxQueueFull));
        assert_eq!(before.outcome_in(can), Ok(Some(TxOutcome::Sent)));

        // called off: the FIFO is free and the frame can still be armed
        let prepared = driver.call_off_transmit(armed);
        assert_eq!(free_fifo_element(can, instance), Ok(element));
        let armed = driver.arm_transmit(prepared.expect("nothing took the element"));
        let armed = armed.expect("the element is free");

        // the DMA writes, and the frame fails before the driver looks
        can.txbar().write_value(Txbar(armed.request_bits()));
        core_takes(can);
        core_ends(can, 1, false, true);
        let started = driver.armed_transmit_started(armed);
        let started = started.expect("nothing took the element");
        assert_eq!(started.outcome_in(can), Ok(Some(TxOutcome::NotSent)));
        assert_eq!(before.outcome_in(can), Ok(Some(TxOutcome::Sent)));
        assert_eq!(free_fifo_element(can, instance), Ok(element));
    }

    #[test]
    fn config_mode_ends_an_armed_frame() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan1;
        let mut driver = driver(can, instance);
        let armed = driver.arm_transmit(PreparedTx::written(buffer(instance, 0)));
        let armed = armed.expect("the element is free");
        on_config_mode(can, instance);
        assert!(free_fifo_element(can, instance).is_ok());
        assert_eq!(
            driver.armed_transmit_started(armed),
            Err(Error::PreparedTxTaken)
        );
    }

    #[test]
    fn full_fifo_is_refused() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan1;
        can.txfqs().modify(|w| w.set_tfqpi(2));
        assert_eq!(free_fifo_element(can, instance), Ok(buffer(instance, 2)));

        // The put index still points at the element just requested.
        let request = request(can, buffer(instance, 2)).expect("element is free");
        core_takes(can);
        assert_eq!(free_fifo_element(can, instance), Err(Error::TxQueueFull));
        core_ends(can, 2, true, false);
        assert_eq!(free_fifo_element(can, instance), Ok(buffer(instance, 2)));
        assert_eq!(request.outcome_in(can), Ok(Some(TxOutcome::Sent)));

        can.txfqs().modify(|w| w.set_tfqf(true));
        assert_eq!(free_fifo_element(can, instance), Err(Error::TxQueueFull));
    }

    #[test]
    fn put_index_is_the_element_of_the_next_frame() {
        let _alone = alone();
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        let instance = FdCanInstance::FdCan1;
        let mut driver = driver(can, instance);
        #[cfg(feature = "h7")]
        {
            driver.config.layout.tx_fifo_or_queue_len = 3;
        }
        can.txfqs().modify(|w| w.set_tfqpi(1));
        let element = buffer(instance, 1);
        assert_eq!(driver.tx_fifo_put_index(), Some(element));

        // late: it still points at the element just requested
        let request = request(can, element).expect("element is free");
        core_takes(can);
        assert_eq!(driver.tx_fifo_put_index(), None);
        can.txfqs().modify(|w| w.set_tfqpi(2));
        assert_eq!(driver.tx_fifo_put_index(), Some(buffer(instance, 2)));

        // full, whatever the index says
        can.txfqs().modify(|w| w.set_tfqf(true));
        assert_eq!(driver.tx_fifo_put_index(), None);
        can.txfqs().modify(|w| w.set_tfqf(false));

        // every element holds a cancelled frame, and the index is on one of them
        core_ends(can, 1, false, true);
        can.txfqs().modify(|w| w.set_tfqpi(1));
        assert_eq!(request.outcome_in(can), Ok(Some(TxOutcome::NotSent)));
        assert_eq!(driver.tx_fifo_put_index(), Some(request.buffer()));

        let armed = driver.arm_transmit(PreparedTx::written(element));
        let armed = armed.expect("the element is free");
        assert_eq!(driver.tx_fifo_put_index(), None, "the DMA may request it");
        assert!(driver.call_off_transmit(armed).is_ok());
        assert_eq!(driver.tx_fifo_put_index(), Some(element));
    }

    /// The waits, on the third instance: a wake reaches every waiting task of the instance.
    #[cfg(all(feature = "asynchronous", feature = "h7"))]
    mod waits {
        extern crate std;

        use super::*;
        use core::pin::pin;
        use core::sync::atomic::{AtomicUsize, Ordering::SeqCst};
        use core::task::{Context, Waker};
        use std::sync::Arc;

        struct Wakes(AtomicUsize);

        impl std::task::Wake for Wakes {
            fn wake(self: Arc<Self>) {
                self.0.fetch_add(1, SeqCst);
            }
        }

        fn task() -> (Arc<Wakes>, Waker) {
            let wakes = Arc::new(Wakes(AtomicUsize::new(0)));
            (wakes.clone(), Waker::from(wakes))
        }

        /// The task of the old frame runs after the buffer was requested again: the task of the new frame keeps its
        /// wake-up. On the first instance, whose other tests wait for nothing.
        #[test]
        fn old_handle_leaves_the_next_wait_alone() {
            let _alone = alone();
            let mut block = [0; 0x400 / 4];
            let can = registers(&mut block);
            can.ie()
                .write_value(crate::pac::fdcan::regs::Ie(TX_ENDED.bits()));
            let instance = FdCanInstance::FdCan1;
            let buffer = buffer(instance, 8);
            let (first_wakes, first_waker) = task();
            let (second_wakes, second_waker) = task();

            let mut first = request(can, buffer).expect("buffer is free");
            core_takes(can);
            let mut first = pin!(first.finished_in(can));
            let mut first_cx = Context::from_waker(&first_waker);
            assert_eq!(first.as_mut().poll(&mut first_cx), Poll::Pending);
            core_ends(can, 8, true, false);
            on_flags(instance, Interrupts::TX_COMPLETED);
            assert_eq!(first_wakes.0.load(SeqCst), 1);

            let mut second = request(can, buffer).expect("first frame was sent");
            core_takes(can);
            let mut second = pin!(second.finished_in(can));
            let mut second_cx = Context::from_waker(&second_waker);
            assert_eq!(second.as_mut().poll(&mut second_cx), Poll::Pending);
            assert_eq!(
                first.as_mut().poll(&mut first_cx),
                Poll::Ready(Ok(TxOutcome::Sent))
            );

            core_ends(can, 8, false, true);
            on_flags(instance, Interrupts::TX_CANCELLATION_FINISHED);
            assert_eq!(second_wakes.0.load(SeqCst), 1, "wake-up lost");
            assert_eq!(
                second.as_mut().poll(&mut second_cx),
                Poll::Ready(Ok(TxOutcome::NotSent))
            );
        }

        /// The buffer is requested again before the interrupt handler ran, and the new task takes the waker over.
        #[test]
        fn next_request_wakes_the_wait_before_it() {
            let _alone = alone();
            let mut block = [0; 0x400 / 4];
            let can = registers(&mut block);
            can.ie()
                .write_value(crate::pac::fdcan::regs::Ie(TX_ENDED.bits()));
            let buffer = buffer(FdCanInstance::FdCan1, 9);
            let (wakes, waker) = task();

            let mut first = request(can, buffer).expect("buffer is free");
            core_takes(can);
            let mut finished = pin!(first.finished_in(can));
            let mut cx = Context::from_waker(&waker);
            assert_eq!(finished.as_mut().poll(&mut cx), Poll::Pending);
            core_ends(can, 9, true, false);

            let second = request(can, buffer).expect("first frame was sent");
            assert_eq!(wakes.0.load(SeqCst), 1, "wake-up lost");
            assert_eq!(
                finished.as_mut().poll(&mut cx),
                Poll::Ready(Ok(TxOutcome::Sent))
            );
            // A wait that comes too late does not take the waker of the new request.
            let tracker = tracker(FdCanInstance::FdCan1);
            tracker.wait_for(9, second.generation.wrapping_sub(1), &waker);
            assert_eq!(tracker.waiting.load(Ordering::Acquire) & 1 << 9, 0);
        }

        #[test]
        fn wait_for_the_end_and_for_space() {
            let mut block = [0; 0x400 / 4];
            let can = registers(&mut block);
            let instance = FdCanInstance::FdCan3;
            let wakes = Arc::new(Wakes(AtomicUsize::new(0)));
            let waker = Waker::from(wakes.clone());
            let mut cx = Context::from_waker(&waker);

            let mut first = request(can, buffer(instance, 0)).expect("buffer is free");
            core_takes(can);
            {
                let mut finished = pin!(first.finished_in(can));
                assert_eq!(
                    finished.as_mut().poll(&mut cx),
                    Poll::Ready(Err(Error::InterruptDisabled))
                );
            }
            can.ie()
                .write_value(crate::pac::fdcan::regs::Ie(TX_ENDED.bits()));

            {
                let mut finished = pin!(first.finished_in(can));
                assert_eq!(finished.as_mut().poll(&mut cx), Poll::Pending);
                on_flags(instance, Interrupts::BUS_OFF);
                assert_eq!(wakes.0.load(SeqCst), 0);
                // The end of another request wakes too, the wait goes on.
                on_flags(instance, Interrupts::TX_COMPLETED);
                assert_eq!(wakes.0.load(SeqCst), 1);
                assert_eq!(finished.as_mut().poll(&mut cx), Poll::Pending);
                core_ends(can, 0, true, false);
                on_flags(instance, Interrupts::TX_COMPLETED);
                assert_eq!(wakes.0.load(SeqCst), 2);
                assert_eq!(
                    finished.as_mut().poll(&mut cx),
                    Poll::Ready(Ok(TxOutcome::Sent))
                );
            }

            // A place in the FIFO: `attempt` stands for the write of the element.
            let mut driver = driver(can, instance);
            can.txfqs().modify(|w| w.set_tfqf(true));
            let mut queued = pin!(driver.when_free(|driver| {
                let element = free_fifo_element(driver.can, driver.instance)?;
                request(driver.can, element)
            }));
            assert!(queued.as_mut().poll(&mut cx).is_pending());
            can.txfqs().modify(|w| w.set_tfqf(false));
            on_flags(instance, Interrupts::TX_CANCELLATION_FINISHED);
            assert_eq!(wakes.0.load(SeqCst), 3);
            let Poll::Ready(Ok(second)) = queued.as_mut().poll(&mut cx) else {
                panic!("the FIFO has a free element");
            };
            assert_eq!(second.outcome_in(can), Ok(None));

            // Config mode ends the wait as well.
            let mut second = second;
            core_takes(can);
            let mut finished = pin!(second.finished_in(can));
            assert_eq!(finished.as_mut().poll(&mut cx), Poll::Pending);
            on_config_mode(can, instance);
            assert_eq!(wakes.0.load(SeqCst), 4);
            assert_eq!(
                finished.as_mut().poll(&mut cx),
                Poll::Ready(Ok(TxOutcome::Dropped))
            );
        }
    }
}
