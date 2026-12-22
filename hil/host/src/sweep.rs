//! Both sides of the ID sweep (`hil_common::id_sweep`) on a [Bus].

use crate::frame::{Event, Frame};
use hil_common::FIRST_FRAME_TIMEOUT_MS;
use hil_common::id_sweep::{
    Checker, Fifo, Filters, Report, Route, SEND_TIMEOUT_MS, SWEEP_GAP_MS, SweepId, frames,
};
use std::io;
use std::time::Duration;

/// How long to wait before a frame is offered to a full queue again.
const RETRY_INTERVAL: Duration = Duration::from_millis(1);

/// A CAN bus and a clock.
pub trait Bus {
    /// The time since some start.
    fn now(&self) -> Duration;

    /// Queues a frame, returns `false` when there is no room for it now.
    fn send(&mut self, frame: &Frame) -> io::Result<bool>;

    /// The next thing that happens, `None` when nothing did until `deadline`. The bus gives back frames of
    /// [Bus::send] once they were sent.
    fn receive_until(&mut self, deadline: Duration) -> io::Result<Option<Event>>;
}

/// Why a sweep ended early.
#[derive(Debug, thiserror::Error)]
pub enum SweepError {
    /// The interface went down or away.
    #[error("the CAN interface failed, is it up at 1 Mbit/s?")]
    Interface(#[from] io::Error),
    /// The adapter left the bus.
    #[error("the adapter went bus-off after {frames} frames, check the bit rate and the wiring")]
    BusOff {
        /// Frames sent or received before.
        frames: usize,
    },
    /// Nobody acknowledged a frame in time.
    #[error("{id} was not acknowledged in time, after {sent} frames that were")]
    NotSent {
        /// The ID of the frame.
        id: SweepId,
        /// Frames sent before.
        sent: usize,
    },
}

/// The result of [send].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Sent {
    /// Frames sent and acknowledged.
    pub frames: usize,
    /// Frames of other nodes, which the receiver takes for errors.
    pub foreign: usize,
}

/// Sends every frame of the sweep, each after the one before was sent: some adapters don't keep the order of queued
/// frames. The first one waits for the other node to start.
pub fn send(bus: &mut impl Bus) -> Result<Sent, SweepError> {
    let mut sent = 0;
    let mut foreign = 0;
    let mut deadline = bus.now() + Duration::from_millis(FIRST_FRAME_TIMEOUT_MS);
    for (id, data) in frames() {
        let frame = Frame::new(id, &data);
        let mut queued = false;
        loop {
            let now = bus.now();
            if now >= deadline {
                return Err(SweepError::NotSent { id, sent });
            }
            if !queued {
                queued = bus.send(&frame)?;
            }
            let until = if queued {
                deadline
            } else {
                deadline.min(now + RETRY_INTERVAL)
            };
            match bus.receive_until(until)? {
                Some(Event::Frame(received)) if queued && received == frame => break,
                Some(Event::Frame(_)) => foreign += 1,
                Some(Event::BusOff) => return Err(SweepError::BusOff { frames: sent }),
                None => {}
            }
        }
        sent += 1;
        deadline = bus.now() + Duration::from_millis(SEND_TIMEOUT_MS);
    }
    Ok(Sent {
        frames: sent,
        foreign,
    })
}

/// Receives the sweep until no new frame of it comes. The first one waits for the other node to start.
pub fn receive(bus: &mut impl Bus) -> Result<Report, SweepError> {
    let mut checker = Checker::new(Filters::Open);
    // a socket has one queue and no filters here
    let route = Route {
        fifo: Fifo::Fifo0,
        filter: None,
    };
    let mut deadline = bus.now() + Duration::from_millis(FIRST_FRAME_TIMEOUT_MS);
    while bus.now() < deadline {
        match bus.receive_until(deadline)? {
            Some(Event::Frame(frame)) => {
                if checker.take(frame.id, frame.data(), route) {
                    deadline = bus.now() + Duration::from_millis(SWEEP_GAP_MS);
                }
            }
            Some(Event::BusOff) => {
                return Err(SweepError::BusOff {
                    frames: checker.report().received,
                });
            }
            None => {}
        }
    }
    Ok(checker.report())
}

#[cfg(test)]
mod tests {
    use super::*;
    use hil_common::id_sweep::FRAME_COUNT;
    use std::collections::VecDeque;

    const FRAME_TIME: Duration = Duration::from_micros(100);

    /// A bus on simulated time: it only passes while the program waits.
    #[derive(Default)]
    struct FakeBus {
        now: Duration,
        /// What happens when, in order.
        events: VecDeque<(Duration, Event)>,
        /// The other node acknowledges from here on.
        peer_from: Duration,
        /// The other node leaves after this many frames.
        peer_frames: Option<usize>,
        /// Times the queue is full before each frame.
        full: usize,
        refused: usize,
        sent: Vec<Frame>,
        down: bool,
    }

    impl Bus for FakeBus {
        fn now(&self) -> Duration {
            self.now
        }

        fn send(&mut self, frame: &Frame) -> io::Result<bool> {
            if self.down {
                return Err(io::Error::from(io::ErrorKind::NetworkDown));
            }
            if self.refused < self.full {
                self.refused += 1;
                return Ok(false);
            }
            self.refused = 0;
            if self.peer_frames.is_none_or(|frames| self.sent.len() < frames) {
                let done = self.now.max(self.peer_from) + FRAME_TIME;
                self.events.push_back((done, Event::Frame(*frame)));
            }
            self.sent.push(*frame);
            Ok(true)
        }

        fn receive_until(&mut self, deadline: Duration) -> io::Result<Option<Event>> {
            match self.events.front() {
                Some((time, event)) if *time <= deadline => {
                    self.now = self.now.max(*time);
                    let event = *event;
                    self.events.pop_front();
                    Ok(Some(event))
                }
                _ => {
                    self.now = self.now.max(deadline);
                    Ok(None)
                }
            }
        }
    }

    /// A node that sends the sweep from `start` on, without the frames `lost`.
    fn sender(start: Duration, lost: &[usize]) -> FakeBus {
        let mut time = start;
        let mut events = VecDeque::new();
        for (n, (id, data)) in frames().enumerate() {
            time += FRAME_TIME;
            if !lost.contains(&n) {
                events.push_back((time, Event::Frame(Frame::new(id, &data))));
            }
        }
        FakeBus {
            events,
            ..FakeBus::default()
        }
    }

    #[test]
    fn a_sweep_is_sent_in_order() {
        let mut bus = FakeBus::default();
        let sent = send(&mut bus).expect("the other node is there");
        assert_eq!((sent.frames, sent.foreign), (FRAME_COUNT, 0));
        let expected: Vec<Frame> = frames().map(|(id, data)| Frame::new(id, &data)).collect();
        assert_eq!(bus.sent, expected, "every frame once, in order");
    }

    #[test]
    fn the_other_node_may_start_later() {
        let mut bus = FakeBus {
            peer_from: Duration::from_secs(25),
            ..FakeBus::default()
        };
        let sent = send(&mut bus).expect("the first frame waits 30 s");
        assert_eq!(sent.frames, FRAME_COUNT);
    }

    #[test]
    fn without_another_node_the_first_frame_times_out() {
        let mut bus = FakeBus {
            peer_frames: Some(0),
            ..FakeBus::default()
        };
        let error = send(&mut bus).expect_err("nobody acknowledges");
        assert!(
            matches!(error, SweepError::NotSent { sent: 0, .. }),
            "{error}"
        );
        assert_eq!(bus.now, Duration::from_millis(FIRST_FRAME_TIMEOUT_MS));
    }

    #[test]
    fn another_node_that_leaves_ends_the_sweep() {
        let mut bus = FakeBus {
            peer_frames: Some(0x125),
            ..FakeBus::default()
        };
        let error = send(&mut bus).expect_err("the other node left");
        assert_eq!(
            error.to_string(),
            "standard 0x125 was not acknowledged in time, after 293 frames that were"
        );
    }

    #[test]
    fn a_full_queue_is_tried_again() {
        let mut bus = FakeBus {
            full: 3,
            ..FakeBus::default()
        };
        let sent = send(&mut bus).expect("there is room after a while");
        assert_eq!((sent.frames, bus.sent.len()), (FRAME_COUNT, FRAME_COUNT));
    }

    #[test]
    fn a_queue_that_stays_full_times_out() {
        let mut bus = FakeBus {
            full: usize::MAX,
            ..FakeBus::default()
        };
        let error = send(&mut bus).expect_err("never any room");
        assert!(
            matches!(error, SweepError::NotSent { sent: 0, .. }),
            "{error}"
        );
    }

    #[test]
    fn frames_of_another_node_are_counted() {
        let id = SweepId {
            raw: 0x42,
            extended: false,
        };
        let mut bus = FakeBus::default();
        bus.events
            .push_back((Duration::ZERO, Event::Frame(Frame::new(id, &[1]))));
        let sent = send(&mut bus).expect("the sweep goes on");
        assert_eq!((sent.frames, sent.foreign), (FRAME_COUNT, 1));
    }

    #[test]
    fn bus_off_ends_both_sides() {
        for side in [
            |bus: &mut FakeBus| send(bus).map(|_| ()),
            |bus: &mut FakeBus| receive(bus).map(|_| ()),
        ] {
            let mut bus = FakeBus::default();
            bus.events.push_back((Duration::ZERO, Event::BusOff));
            let error = side(&mut bus).expect_err("the adapter is off the bus");
            assert!(
                matches!(error, SweepError::BusOff { frames: 0 }),
                "{error}"
            );
        }
    }

    #[test]
    fn an_interface_that_is_down_ends_the_sweep() {
        let mut bus = FakeBus {
            down: true,
            ..FakeBus::default()
        };
        let error = send(&mut bus).expect_err("the interface is down");
        assert!(matches!(error, SweepError::Interface(_)), "{error}");
    }

    #[test]
    fn a_complete_sweep_is_received() {
        let mut bus = sender(Duration::from_secs(29), &[]);
        let report = receive(&mut bus).expect("the bus works");
        assert!(report.passed(), "{report}");
        assert_eq!(report.received, FRAME_COUNT);
    }

    #[test]
    fn a_lost_frame_is_reported() {
        let mut bus = sender(Duration::ZERO, &[0x125]);
        let report = receive(&mut bus).expect("the bus works");
        assert!(!report.passed(), "{report}");
        let missing = report.first_missing.expect("one is missing");
        assert_eq!((missing.raw, missing.extended), (0x125, false));
    }

    #[test]
    fn a_sender_that_leaves_ends_the_wait() {
        let mut bus = sender(Duration::ZERO, &[]);
        bus.events.truncate(100);
        let report = receive(&mut bus).expect("the bus works");
        assert_eq!(report.received, 100);
        assert_eq!(
            bus.now,
            FRAME_TIME * 100 + Duration::from_millis(SWEEP_GAP_MS)
        );
    }

    #[test]
    fn silence_ends_after_the_first_wait() {
        let mut bus = FakeBus::default();
        let report = receive(&mut bus).expect("the bus works");
        assert!(!report.passed(), "{report}");
        assert_eq!(bus.now, Duration::from_millis(FIRST_FRAME_TIMEOUT_MS));
    }

    /// Foreign frames don't keep the receiver waiting for ever.
    #[test]
    fn a_chatty_node_does_not_extend_the_wait() {
        let id = SweepId {
            raw: 0x42,
            extended: false,
        };
        let mut bus = FakeBus::default();
        for second in 0..100 {
            let time = Duration::from_secs(second);
            bus.events
                .push_back((time, Event::Frame(Frame::new(id, &[1]))));
        }
        let report = receive(&mut bus).expect("the bus works");
        assert_eq!((report.received, report.foreign), (0, 31));
    }
}
