//! Async waits on interrupt events (FEATURES.md I3) and async receive (Y3). Needs
//! [on_interrupt](crate::interrupt::on_interrupt) to be called from the instance's interrupt handlers and both vectors
//! to be unmasked in the NVIC.
//!
//! # Receive
//!
//! A receiver waits for the frames of one source and takes them. It is separate from the [FdCan] it comes from, so one
//! task can receive while another sends:
//!
//! - [RxFifoReceiver], from [FdCan::rx_fifo_receiver]: one RX FIFO.
//! - `RxBufferReceiver`, from `FdCan::rx_buffer_receiver`: the dedicated RX buffers (H7).
//!
//! **No lost wake-up.** A receiver registers its waker before it looks for a frame. A frame that arrives after the look
//! raises its interrupt, which wakes the task; an earlier one is found. This also holds if
//! [FdCan::take_interrupt_flags] clears the flag before the interrupt handler sees it.
//!
//! **Cancel-safe.** A frame leaves the hardware in the same poll that returns it. Dropping a waiting future, e.g. in
//! `select`, loses no frame.
//!
//! **Config mode.** Code of higher priority may enter Config mode or apply another layout while a receiver copies a
//! frame. The receiver notices, drops the copy and looks again, so it returns no frame that was reset half-way. `buf`
//! may hold parts of the dropped one.
//!
//! **Two waiters.** Each FIFO, and all dedicated buffers of an instance together, have one waker. The three sources of
//! an instance don't disturb each other, in one task or in several. Two receivers of the *same* source do: the task
//! that waited last replaces the waker of the other, which is **not woken any more** and waits until something else
//! polls it. The frame still goes to the task that is woken. So create one receiver per source and hand its frames on
//! from there. `&mut self` keeps one receiver from waiting twice.
//!
//! # Other events
//!
//! [FdCan::wait_interrupts] and the bus-off waits share one more waker per instance: only one of them can wait at a
//! time, which `&mut self` already guarantees. They don't disturb the receivers.

use crate::fdcan::{FdCan, FdCanInstance, Receive};
use crate::interrupt::Interrupts;
use crate::message_ram_layout::{RxFifo, read_rx_fifo_element};
use crate::tx_rx::take_fifo_frame;
use crate::{Error, RxFrameHeader};
use core::future::poll_fn;
use core::task::Poll;
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, RawMutex};
use embassy_sync::waitqueue::AtomicWaker;
use portable_atomic::{AtomicU32, Ordering};

/// The tasks waiting for received frames of one instance.
struct RxWakers {
    /// One per RX FIFO, by [RxFifo::nr].
    fifos: [AtomicWaker; 2],
    /// All dedicated RX buffers together.
    #[cfg(feature = "h7")]
    buffers: AtomicWaker,
}

impl RxWakers {
    const fn new() -> Self {
        Self {
            fifos: [const { AtomicWaker::new() }; 2],
            #[cfg(feature = "h7")]
            buffers: AtomicWaker::new(),
        }
    }

    /// Wakes the tasks whose source has a new frame according to `flags`.
    fn wake(&self, flags: Interrupts) {
        for fifo in [RxFifo::Fifo0, RxFifo::Fifo1] {
            if flags.intersects(Interrupts::rx_fifo_new_message(fifo)) {
                self.fifos[fifo.nr()].wake();
            }
        }
        #[cfg(feature = "h7")]
        if flags.intersects(Interrupts::DEDICATED_RX_BUFFER) {
            self.buffers.wake();
        }
    }
}

/// Shared by the receivers of an instance and [on_flags].
static RX_WAKERS: [RxWakers; FdCanInstance::COUNT] =
    [const { RxWakers::new() }; FdCanInstance::COUNT];

fn rx_wakers(instance: FdCanInstance) -> &'static RxWakers {
    &RX_WAKERS[instance as usize]
}

/// Wakes the receivers of `instance` that `flags`, just cleared in IR, are for.
pub(crate) fn on_flags(instance: FdCanInstance, flags: Interrupts) {
    rx_wakers(instance).wake(flags);
}

/// How often the received frames of each instance were reset, see [on_reset].
static RESETS: [AtomicU32; FdCanInstance::COUNT] =
    [const { AtomicU32::new(0) }; FdCanInstance::COUNT];

/// Tells the receivers of `instance` that Config mode resets the RX FIFOs (CCCR.CCE, RM0468 Rev 3 p. 2508), or that the
/// elements move in the message RAM. Call it before that happens.
pub(crate) fn on_reset(instance: FdCanInstance) {
    resets(instance).fetch_add(1, Ordering::AcqRel);
}

pub(crate) fn resets(instance: FdCanInstance) -> &'static AtomicU32 {
    &RESETS[instance as usize]
}

/// The `finish` of [take_fifo_frame] for a take that starts now: acknowledges the frame unless `resets` moved since the
/// element was looked up.
pub(crate) fn unless_reset(resets: &AtomicU32) -> impl FnMut(&dyn Fn()) -> bool {
    let mut seen = resets.load(Ordering::Acquire);
    move |acknowledge: &dyn Fn()| {
        // No reset between the check and the acknowledge: that would free a frame nobody has read.
        CriticalSectionRawMutex::new().lock(|| {
            let now = resets.load(Ordering::Acquire);
            let unchanged = now == seen;
            seen = now;
            if unchanged {
                acknowledge();
            }
            unchanged
        })
    }
}

/// Waits until `take` returns a frame or an error, trying again each time `waker` is woken.
async fn receive_with<T, E>(
    waker: &AtomicWaker,
    mut take: impl FnMut() -> Result<Option<T>, E>,
) -> Result<T, E> {
    poll_fn(|cx| {
        // Before the check: a frame that arrives after it finds the waker.
        waker.register(cx.waker());
        take().transpose().map_or(Poll::Pending, Poll::Ready)
    })
    .await
}

/// Runs `take` for the lowest buffer in `pending`, bit n for buffer n. `None` if it is 0. The number of the buffer comes
/// with the frame and with an error.
#[cfg(feature = "h7")]
fn take_lowest<T>(
    pending: u64,
    take: impl FnOnce(u8) -> Result<Option<T>, Error>,
) -> Result<Option<(u8, T)>, (Error, u8)> {
    if pending == 0 {
        return Ok(None);
    }
    // At most 63.
    let buffer = pending.trailing_zeros() as u8;
    match take(buffer) {
        Ok(frame) => Ok(frame.map(|frame| (buffer, frame))),
        Err(e) => Err((e, buffer)),
    }
}

/// Receives the frames of one RX FIFO, independently of the [FdCan] that sends.
///
/// Get it with [FdCan::rx_fifo_receiver]. It stays valid in every mode and with every layout. Use one receiver per
/// FIFO, or [FdCan::receive_fifo], never both: two that run at the same time may return a frame twice, and only one of
/// two waiting tasks is woken (see [Two waiters](self#receive)). The FDCAN clock must stay enabled while it is used.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RxFifoReceiver {
    instance: FdCanInstance,
    fifo: RxFifo,
}

impl RxFifoReceiver {
    /// Waits for a frame, takes it out of the FIFO and copies its data into `buf`.
    ///
    /// Returns the header and the number of bytes written to `buf`, at once if a frame is already waiting. If `buf` is
    /// too short, returns [Error::BufferTooSmall] and leaves the frame in the FIFO. Overwrite mode adds
    /// [Error::RxFifoOverwritten], see [FdCan::receive_fifo]. Cancel-safe.
    pub async fn receive(&mut self, buf: &mut [u8]) -> Result<(RxFrameHeader, usize), Error> {
        let waker = &rx_wakers(self.instance).fifos[self.fifo.nr()];
        receive_with(waker, || self.try_receive(buf)).await
    }

    /// Like [FdCan::receive_fifo], with the same errors: takes a frame, `None` if there is none.
    pub fn try_receive(&mut self, buf: &mut [u8]) -> Result<Option<(RxFrameHeader, usize)>, Error> {
        let (instance, fifo) = (self.instance, self.fifo);
        let read = |idx| read_rx_fifo_element(instance, fifo, idx, buf);
        let finish = unless_reset(resets(instance));
        take_fifo_frame(instance, instance.regs(), fifo, read, finish)
    }
}
/// A frame of a dedicated RX buffer: the number of the buffer, the header, and how many bytes were copied.
#[cfg(feature = "h7")]
pub type BufferFrame = (u8, RxFrameHeader, usize);

/// Receives the frames of all dedicated RX buffers of an instance, independently of the [FdCan] that sends.
///
/// Get it with [FdCan::rx_buffer_receiver]. It stays valid in every mode, but not after a change of the layout: get a
/// new one then, this one checks indices against the old number of buffers. Use one receiver per instance, or
/// [FdCan::receive_buffer], never both: two that run at the same time may return a frame twice, and only one of two
/// waiting tasks is woken (see [Two waiters](self#receive)). The FDCAN clock must stay enabled while it is used.
#[cfg(feature = "h7")]
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RxBufferReceiver {
    instance: FdCanInstance,
    /// Number of buffers in the layout; the registers don't tell.
    count: u8,
}

#[cfg(feature = "h7")]
impl RxBufferReceiver {
    /// Waits for a frame in `buffer`, takes it and copies its data into `buf`.
    ///
    /// Returns the header and the number of bytes written to `buf`, at once if a frame is already waiting. If `buf` is
    /// too short, returns [Error::BufferTooSmall] and leaves the frame in the buffer.
    /// [Error::RxBufferIndexOutOfRange] if the layout has no such buffer. Cancel-safe.
    pub async fn receive(
        &mut self,
        buffer: u8,
        buf: &mut [u8],
    ) -> Result<(RxFrameHeader, usize), Error> {
        let waker = &rx_wakers(self.instance).buffers;
        receive_with(waker, || self.try_receive(buffer, buf)).await
    }

    /// Waits for a frame in any buffer and takes it, like [Self::receive]. The number of the buffer comes first.
    ///
    /// If several hold one, the lowest number goes first. The core keeps no order between buffers; the timestamps in
    /// the headers do.
    ///
    /// An error comes with the number of the buffer it is about. After [Error::BufferTooSmall] the frame is still
    /// there: take it with a longer `buf`, or drop it with [FdCan::discard_buffer], or the next call fails too.
    pub async fn receive_any(&mut self, buf: &mut [u8]) -> Result<BufferFrame, (Error, u8)> {
        let waker = &rx_wakers(self.instance).buffers;
        receive_with(waker, || self.try_receive_any(buf)).await
    }

    /// Like [FdCan::receive_buffer]: takes the frame in `buffer`, `None` if there is none.
    pub fn try_receive(
        &mut self,
        buffer: u8,
        buf: &mut [u8],
    ) -> Result<Option<(RxFrameHeader, usize)>, Error> {
        let (instance, count) = (self.instance, self.count);
        let read =
            || crate::message_ram_layout::read_rx_buffer_element(instance, count, buffer, buf);
        let finish = unless_reset(resets(instance));
        crate::rx_buffer::take_frame(instance, instance.regs(), buffer, count, read, finish)
    }

    /// Takes the frame in the lowest-numbered buffer that holds one, `None` if all are empty. Errors as for
    /// [Self::receive_any].
    pub fn try_receive_any(&mut self, buf: &mut [u8]) -> Result<Option<BufferFrame>, (Error, u8)> {
        let pending = crate::rx_buffer::new_data(self.instance.regs());
        let frame = take_lowest(pending, |buffer| self.try_receive(buffer, buf))?;
        Ok(frame.map(|(buffer, (header, copied))| (buffer, header, copied)))
    }
}

impl<M: Receive> FdCan<M> {
    /// Enables the new-message interrupt of `fifo` and returns a receiver to wait for its frames.
    ///
    /// The interrupt stays enabled across mode transitions. Don't take it out again with [FdCan::disable_interrupts],
    /// [FdCan::set_interrupts] or [FdCan::apply_config], or the receiver is never woken. Create one receiver per FIFO,
    /// see [RxFifoReceiver].
    pub fn rx_fifo_receiver(&mut self, fifo: RxFifo) -> RxFifoReceiver {
        self.enable_interrupts(Interrupts::rx_fifo_new_message(fifo));
        RxFifoReceiver {
            instance: self.instance,
            fifo,
        }
    }

    /// Enables the interrupt of the dedicated RX buffers and returns a receiver to wait for their frames.
    ///
    /// The interrupt must stay enabled, as for [FdCan::rx_fifo_receiver]. Create one receiver per instance, see
    /// [RxBufferReceiver].
    #[cfg(feature = "h7")]
    pub fn rx_buffer_receiver(&mut self) -> RxBufferReceiver {
        self.enable_interrupts(Interrupts::DEDICATED_RX_BUFFER);
        RxBufferReceiver {
            instance: self.instance,
            count: self.config.layout.rx_buffers_len,
        }
    }
}

impl<M> FdCan<M> {
    /// Enables `interrupts` and waits until at least one of them is flagged, then takes and returns the
    /// flagged ones (see [FdCan::take_interrupt_flags]). Returns at once for flags that are still set from
    /// before. The interrupts stay enabled.
    pub async fn wait_interrupts(&mut self, interrupts: Interrupts) -> Interrupts {
        self.enable_interrupts(interrupts);
        poll_fn(|cx| {
            self.state().waker.register(cx.waker());
            let flags = self.take_interrupt_flags(interrupts);
            if flags.is_empty() {
                Poll::Pending
            } else {
                Poll::Ready(flags)
            }
        })
        .await
    }

    /// Waits until the node is bus-off. Returns at once if it already is.
    pub async fn wait_bus_off(&mut self) {
        self.wait_bus_state(true).await
    }

    /// Waits until the node is no longer bus-off, i.e. a bus-off recovery has finished. Returns at once if it
    /// isn't bus-off.
    pub async fn wait_bus_off_recovered(&mut self) {
        self.wait_bus_state(false).await
    }

    async fn wait_bus_state(&mut self, bus_off: bool) {
        // Bus_Off fires on every change of PSR.BO; take stale flags first so the check below is current.
        self.enable_interrupts(Interrupts::BUS_OFF);
        self.take_interrupt_flags(Interrupts::BUS_OFF);
        while self.is_bus_off() != bus_off {
            self.wait_interrupts(Interrupts::BUS_OFF).await;
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::pac::fdcan::Fdcan;
    use crate::pac::fdcan::regs::{Rxfa, Rxfs};
    use crate::pac::message_ram::{RxElementR0, RxElementR1};
    use core::cell::Cell;
    use core::future::Future;
    use core::pin::{Pin, pin};
    use core::sync::atomic::AtomicUsize;
    use core::task::{Context, Waker};
    use std::sync::Arc;
    use std::task::Wake;

    /// A task that counts how often it was woken.
    #[derive(Default)]
    struct Task(AtomicUsize);

    impl Wake for Task {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, Ordering::Relaxed);
        }
    }

    impl Task {
        fn new() -> (Arc<Self>, Waker) {
            let task = Arc::new(Self::default());
            (task.clone(), task.into())
        }

        fn woken(&self) -> usize {
            self.0.load(Ordering::Relaxed)
        }
    }

    fn poll<F: Future>(future: Pin<&mut F>, waker: &Waker) -> Poll<F::Output> {
        future.poll(&mut Context::from_waker(waker))
    }

    const FIFO0: Interrupts = Interrupts::RX_FIFO0_NEW_MESSAGE;
    const FIFO1: Interrupts = Interrupts::RX_FIFO1_NEW_MESSAGE;

    #[test]
    fn each_fifo_wakes_its_own_task() {
        let wakers = RxWakers::new();
        let (task0, waker0) = Task::new();
        let (task1, waker1) = Task::new();
        wakers.fifos[0].register(&waker0);
        wakers.fifos[1].register(&waker1);
        wakers.wake(Interrupts::ALL.difference(FIFO0 | FIFO1));
        assert_eq!((task0.woken(), task1.woken()), (0, 0));
        wakers.wake(FIFO0);
        assert_eq!((task0.woken(), task1.woken()), (1, 0));
        wakers.wake(FIFO1);
        assert_eq!((task0.woken(), task1.woken()), (1, 1));
        wakers.wake(FIFO0 | FIFO1);
        assert_eq!((task0.woken(), task1.woken()), (2, 2));
    }

    #[cfg(feature = "h7")]
    #[test]
    fn buffers_have_their_own_task() {
        let wakers = RxWakers::new();
        let (fifo, fifo_waker) = Task::new();
        let (buffers, buffers_waker) = Task::new();
        wakers.fifos[0].register(&fifo_waker);
        wakers.buffers.register(&buffers_waker);
        wakers.wake(Interrupts::DEDICATED_RX_BUFFER);
        assert_eq!((fifo.woken(), buffers.woken()), (0, 1));
        wakers.wake(FIFO0);
        assert_eq!((fifo.woken(), buffers.woken()), (1, 1));
    }

    #[cfg(feature = "h7")]
    #[test]
    fn errors_name_their_buffer() {
        let none = take_lowest(0, |_| Err::<Option<u8>, _>(Error::Timeout));
        assert_eq!(none, Ok(None));
        for (pending, lowest) in [(1, 0), (1 << 63 | 1 << 33, 33), (1 << 63, 63)] {
            let frame = take_lowest(pending, |buffer| Ok(Some(buffer)));
            assert_eq!(frame, Ok(Some((lowest, lowest))));
            let error = take_lowest(pending, |_| Err::<Option<u8>, _>(Error::BufferTooSmall));
            assert_eq!(error, Err((Error::BufferTooSmall, lowest)));
        }
    }

    /// `on_flags` reaches the wakers of the instance it is called for, and no other's.
    #[test]
    fn flags_reach_only_their_instance() {
        let (task1, waker1) = Task::new();
        let (task2, waker2) = Task::new();
        rx_wakers(FdCanInstance::FdCan1).fifos[1].register(&waker1);
        rx_wakers(FdCanInstance::FdCan2).fifos[1].register(&waker2);
        on_flags(FdCanInstance::FdCan2, FIFO1);
        assert_eq!((task1.woken(), task2.woken()), (0, 1));
    }

    /// Whoever takes the flag before the interrupt handler has to wake the receiver, the handler won't.
    #[test]
    fn taking_the_flag_wakes_the_receiver() {
        let mut mem = [0u32; 0x400 / 4];
        // SAFETY: the block covers every FDCAN register and outlives `regs`.
        let regs = unsafe { crate::pac::fdcan::Fdcan::from_ptr(mem.as_mut_ptr().cast()) };
        let ir = crate::pac::fdcan::regs::Ir(FIFO0.bits());
        regs.ir().write_value(ir);
        let state = crate::interrupt::State::new();
        let instance = FdCanInstance::FdCan1;
        let (task, waker) = Task::new();
        rx_wakers(instance).fifos[0].register(&waker);
        let taken = crate::interrupt::take_flags_of(regs, &state, instance, FIFO1);
        assert_eq!((taken, task.woken()), (Interrupts::NONE, 0));
        let taken = crate::interrupt::take_flags_of(regs, &state, instance, Interrupts::ALL);
        assert_eq!((taken, task.woken()), (FIFO0, 1));
    }

    #[test]
    fn a_waiting_frame_is_returned_at_once() {
        let wakers = RxWakers::new();
        let (_, waker) = Task::new();
        let future = pin!(receive_with(&wakers.fifos[0], || Ok::<_, Error>(Some(7))));
        assert_eq!(poll(future, &waker), Poll::Ready(Ok(7)));
    }

    #[test]
    fn an_error_ends_the_wait() {
        let wakers = RxWakers::new();
        let (_, waker) = Task::new();
        let future = pin!(receive_with(&wakers.fifos[0], || {
            Err::<Option<u8>, _>(Error::BufferTooSmall)
        }));
        let error = Err(Error::BufferTooSmall);
        assert_eq!(poll(future, &waker), Poll::Ready(error));
    }

    /// The frame arrives right after the FIFO was seen empty and before the poll returns: the narrowest place for a
    /// lost wake-up.
    #[test]
    fn a_frame_just_after_the_check_wakes() {
        let wakers = RxWakers::new();
        let (task, waker) = Task::new();
        let frame = Cell::new(None);
        let mut future = pin!(receive_with(&wakers.fifos[0], || {
            let seen = frame.take();
            if seen.is_none() {
                frame.set(Some(7));
                wakers.wake(FIFO0);
            }
            Ok::<_, Error>(seen)
        }));
        assert_eq!(poll(future.as_mut(), &waker), Poll::Pending);
        assert_eq!(task.woken(), 1);
        assert_eq!(poll(future, &waker), Poll::Ready(Ok(7)));
    }

    #[test]
    fn dropping_a_waiting_future_keeps_the_frame() {
        let wakers = RxWakers::new();
        let (_, waker) = Task::new();
        let frame = Cell::new(None);
        let take = || Ok::<_, Error>(frame.take());
        {
            let future = pin!(receive_with(&wakers.fifos[0], take));
            assert_eq!(poll(future, &waker), Poll::Pending);
            frame.set(Some(7));
            wakers.wake(FIFO0);
        }
        let future = pin!(receive_with(&wakers.fifos[0], take));
        assert_eq!(poll(future, &waker), Poll::Ready(Ok(7)));
    }

    type Block = [u32; 0x400 / 4];

    fn registers(block: &mut Block) -> Fdcan {
        // SAFETY: the block covers every FDCAN register, and each test keeps it until its end.
        unsafe { Fdcan::from_ptr(block.as_mut_ptr().cast()) }
    }

    /// The status of an RX FIFO with `level` frames, the oldest in element `get`.
    fn status(level: u8, get: u8) -> Rxfs {
        let mut status = Rxfs(0);
        status.set_ffl(level);
        status.set_fgi(get);
        status
    }

    /// An element with 8 data bytes and `timestamp`.
    fn element(timestamp: u16) -> (RxElementR0, RxElementR1, u8, bool) {
        let r1 = RxElementR1::from_bits(8 << 16 | u32::from(timestamp));
        (RxElementR0::from_bits(0), r1, 8, false)
    }

    /// Never a valid acknowledge index: shows that RXFnA was not written.
    const UNTOUCHED: u32 = 0xFFFF_FFFF;

    /// Config mode comes and goes during the read and leaves the FIFO empty: no frame, nothing to acknowledge. An error
    /// of that read does not count either.
    #[test]
    fn a_fifo_reset_during_the_read_returns_nothing() {
        for failed in [false, true] {
            let mut block = [0; 0x400 / 4];
            let can = registers(&mut block);
            can.rxfs(0).write_value(status(1, 2));
            can.rxfa(0).write_value(Rxfa(UNTOUCHED));
            let resets = AtomicU32::new(u32::MAX);
            let read = |_| {
                resets.fetch_add(1, Ordering::Relaxed);
                can.rxfs(0).write_value(status(0, 0));
                if failed {
                    Err(Error::BufferTooSmall)
                } else {
                    Ok(element(1))
                }
            };
            let instance = FdCanInstance::FdCan2;
            let finish = unless_reset(&resets);
            let taken = take_fifo_frame(instance, can, RxFifo::Fifo0, read, finish);
            assert!(matches!(taken, Ok(None)));
            assert_eq!(can.rxfa(0).read().0, UNTOUCHED);
        }
    }

    /// A new frame lies in the same element after the reset, so the indices look as before.
    #[test]
    fn a_frame_after_the_reset_is_read_again() {
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        can.rxfs(1).write_value(status(1, 0));
        can.rxfa(1).write_value(Rxfa(UNTOUCHED));
        let resets = AtomicU32::new(0);
        let mut reads = 0;
        let read = |_| {
            reads += 1;
            if reads == 1 {
                resets.fetch_add(1, Ordering::Relaxed);
            }
            Ok(element(reads))
        };
        let instance = FdCanInstance::FdCan2;
        let finish = unless_reset(&resets);
        let taken = take_fifo_frame(instance, can, RxFifo::Fifo1, read, finish);
        let (header, _) = taken.unwrap().unwrap();
        assert_eq!(header.timestamp, 2);
        assert_eq!(can.rxfa(1).read().0, 0);
    }

    #[cfg(feature = "h7")]
    #[test]
    fn a_buffer_reset_during_the_read_returns_nothing() {
        use crate::pac::fdcan::regs::Ndat1;
        let mut block = [0; 0x400 / 4];
        let can = registers(&mut block);
        can.ndat1().write_value(Ndat1(0b10));
        let resets = AtomicU32::new(0);
        let read = || {
            resets.fetch_add(1, Ordering::Relaxed);
            can.ndat1().write_value(Ndat1(0));
            Ok(element(1))
        };
        let instance = FdCanInstance::FdCan2;
        let finish = unless_reset(&resets);
        let taken = crate::rx_buffer::take_frame(instance, can, 1, 40, read, finish);
        assert!(matches!(taken, Ok(None)));
        // Plain memory would show the 1 that acknowledges the frame.
        assert_eq!(can.ndat1().read().0, 0);
    }

    /// As documented: the later of two waiters on one source is woken, the earlier one is not.
    #[test]
    fn the_later_of_two_waiters_is_woken() {
        let wakers = RxWakers::new();
        let (first, first_waker) = Task::new();
        let (second, second_waker) = Task::new();
        let empty = || Ok::<_, Error>(None::<u8>);
        let future = pin!(receive_with(&wakers.fifos[0], empty));
        assert_eq!(poll(future, &first_waker), Poll::Pending);
        let future = pin!(receive_with(&wakers.fifos[0], empty));
        assert_eq!(poll(future, &second_waker), Poll::Pending);
        wakers.wake(FIFO0);
        assert_eq!((first.woken(), second.woken()), (0, 1));
    }
}
