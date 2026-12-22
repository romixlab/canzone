//! Sleep, wake-up and async mode change checks on one instance (FEATURES.md M8, I6), included by the `power` test of
//! each board. The board has a TX FIFO and an RX FIFO0 for at least [FRAMES] frames of 8 bytes.

use canzone::fdcan::{Receive, Transmit};
use canzone::{
    ConfigMode, Error, FdCan, Id, InternalLoopbackMode, RxFifo, StandardId, TxFrameHeader,
    TxOutcome, TxRequest,
};
use core::future::{Future, poll_fn, ready};
use core::task::Poll;
use embassy_time::{Duration, Instant, block_for};

/// Elements of the FIFOs of the lite cores.
const FRAMES: usize = 3;

/// Longer than [FRAMES] frames at 1 Mbit/s, 0.4 ms.
const TIMEOUT: Duration = Duration::from_millis(20);

fn header(n: usize) -> TxFrameHeader {
    TxFrameHeader::classic(Id::Standard(defmt::unwrap!(StandardId::new(
        0x100 + n as u16
    ))))
}

fn send_all<M: Transmit>(can: &mut FdCan<M>) -> [TxRequest; FRAMES] {
    core::array::from_fn(|n| defmt::unwrap!(can.transmit(header(n), &[n as u8; 8])))
}

/// Takes the frames of [send_all] from FIFO0, which holds nothing else.
fn receive_all<M: Receive>(can: &mut FdCan<M>) {
    let deadline = Instant::now() + TIMEOUT;
    for n in 0..FRAMES {
        let mut data = [0; 8];
        let frame = loop {
            if let Some((frame, _)) = defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut data)) {
                break frame;
            }
            defmt::assert!(Instant::now() < deadline, "no frame");
        };
        defmt::assert_eq!(frame.id, header(n).id);
        defmt::assert_eq!(data, [n as u8; 8]);
    }
}

/// The node sends and receives.
pub fn works<M: Transmit + Receive>(can: &mut FdCan<M>) {
    send_all(can);
    receive_all(can);
}

/// A `give_up` that ends after `time`. The mode changes ask to be polled again, so it needs no waker.
fn after(time: Duration) -> impl Future<Output = ()> {
    let deadline = Instant::now() + time;
    poll_fn(move |_| {
        if Instant::now() >= deadline {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    })
}

fn run<F: Future>(future: F) -> F::Output {
    let deadline = Instant::now() + Duration::from_secs(1);
    defmt::unwrap!(hil_common::block_on_woken(
        || Instant::now() >= deadline,
        future
    ))
}

fn loopback(can: FdCan<ConfigMode>) -> FdCan<InternalLoopbackMode> {
    defmt::unwrap!(can.into_internal_loopback())
}

/// Frames requested right before the sleep are sent, and what was received is still there after it.
pub fn pending_frames_are_sent_first(can: FdCan<ConfigMode>) {
    let mut can = loopback(can);
    let requests = send_all(&mut can);
    let sleeping = defmt::unwrap!(can.into_sleep());
    for request in &requests {
        defmt::assert_eq!(request.outcome(), Ok(Some(TxOutcome::Sent)));
    }
    block_for(Duration::from_millis(5));
    let mut can = defmt::unwrap!(sleeping.wake());
    receive_all(&mut can);
    works(&mut can);
}

/// Cancelled frames don't delay the sleep, and each request ends.
pub fn cancelled_frames_are_not_sent(can: FdCan<ConfigMode>) {
    let mut can = loopback(can);
    let requests = send_all(&mut can);
    block_for(Duration::from_micros(50));
    can.cancel_pending();
    let sleeping = defmt::unwrap!(can.into_sleep());
    // The first frame was on the bus, the last one was not.
    defmt::assert_eq!(
        requests[FRAMES - 1].outcome(),
        Ok(Some(TxOutcome::NotSent))
    );
    for request in &requests {
        defmt::assert!(matches!(request.outcome(), Ok(Some(_))));
    }
    let mut can = defmt::unwrap!(sleeping.wake());
    let mut data = [0; 8];
    while defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut data)).is_some() {}
    works(&mut can);
}

/// Giving up while the frames are on their way leaves the node running, and it sends all of them.
pub fn giving_up_keeps_it_awake(can: FdCan<ConfigMode>) {
    let mut can = loopback(can);
    let requests = send_all(&mut can);
    let (error, mut can) = match run(can.into_sleep_async(ready(()))) {
        Ok(_) => defmt::panic!("asleep with pending frames"),
        Err(failed) => failed,
    };
    defmt::assert_eq!(error, Error::Timeout);
    receive_all(&mut can);
    block_for(Duration::from_millis(1));
    for request in &requests {
        defmt::assert_eq!(request.outcome(), Ok(Some(TxOutcome::Sent)));
    }
    works(&mut can);
}

/// Config mode doesn't wait for pending frames, it drops them.
pub fn config_mode_drops_pending_frames(can: FdCan<ConfigMode>) {
    let mut can = loopback(can);
    let requests = send_all(&mut can);
    let can = defmt::unwrap!(run(can.into_config_mode_async(after(TIMEOUT))));
    defmt::assert_eq!(
        requests[FRAMES - 1].outcome(),
        Ok(Some(TxOutcome::Dropped))
    );
    works(&mut loopback(can));
}

/// Every async mode change, there and back.
pub fn async_mode_changes(can: FdCan<ConfigMode>) {
    let mut can = loopback(can);
    send_all(&mut can);
    let sleeping = defmt::unwrap!(run(can.into_sleep_async(after(TIMEOUT))));
    let mut can = defmt::unwrap!(run(sleeping.wake_async(after(TIMEOUT))));
    receive_all(&mut can);
    works(&mut can);

    let can = defmt::unwrap!(run(can.into_config_mode_async(after(TIMEOUT))));
    let off = defmt::unwrap!(run(can.into_powered_down_async(after(TIMEOUT))));
    let can = defmt::unwrap!(run(off.into_config_mode_async(after(TIMEOUT))));
    works(&mut loopback(can));
}

/// `reset` resets the FDCAN through the RCC. The node notices, still knows what it sent, and comes back through Config
/// mode.
pub fn reset_during_sleep(can: FdCan<ConfigMode>, reset: impl FnOnce()) -> FdCan<ConfigMode> {
    let mut can = loopback(can);
    let requests = send_all(&mut can);
    let sleeping = defmt::unwrap!(can.into_sleep());
    reset();
    for request in &requests {
        defmt::assert_eq!(request.outcome(), Ok(Some(TxOutcome::Sent)));
    }
    let (error, sleeping) = match sleeping.wake() {
        Ok(_) => defmt::panic!("awake without its settings"),
        Err(failed) => failed,
    };
    defmt::assert_eq!(error, Error::RegistersReset);
    let can = defmt::unwrap!(sleeping.into_config_mode());
    let mut can = loopback(can);
    works(&mut can);
    defmt::unwrap!(can.into_config_mode())
}
