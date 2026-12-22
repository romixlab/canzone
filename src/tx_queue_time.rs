//! How long a frame waited in the TX queue (FEATURES.md X6): from its request to its start on the wire.
//!
//! The start comes from the TX event of a frame with a [marker](crate::TxFrameHeader::marker), the request time from
//! the same timestamp counter, read before the request. [TxQueueTimes] keeps the request times by marker.

use crate::Error;

/// Request times of up to `N` marked frames that are in the TX queue.
///
/// Times are ticks of one [TimestampExtender](crate::TimestampExtender) of the instance that sends the frames. Read
/// the time just before the request; what the driver needs to write the frame counts as queue time too. The longest
/// wait has no limit as long as the extender runs often enough to see every wrap.
///
/// ```
/// use canzone::{TimestampExtender, TxQueueTimes};
///
/// let mut time = TimestampExtender::new(0xFFF0);
/// let mut queue = TxQueueTimes::<3>::new();
///
/// // counter = can.timestamp_counter(), then transmit a frame with marker 7
/// queue.requested(7, time.now(0xFFF0))?;
///
/// // later: event = can.take_tx_event(), then counter = can.timestamp_counter()
/// let start = time.extend(0x0100, 0x0010);
/// assert_eq!(queue.started(7, start), Some(0x20));
/// # Ok::<(), canzone::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxQueueTimes<const N: usize> {
    entries: [Option<Entry>; N],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct Entry {
    marker: u8,
    requested: u64,
}

impl<const N: usize> TxQueueTimes<N> {
    /// No frames in the queue.
    pub const fn new() -> Self {
        Self { entries: [None; N] }
    }

    /// Notes that the frame with `marker` is requested at `ticks`.
    ///
    /// [Error::TxMarkerInUse] if a frame with this marker is still in the queue, [Error::TxQueueTimesFull] if `N`
    /// others are. Call it before the request, and [forget](Self::forget) the marker if the request fails: a marker
    /// that is refused here must not be sent.
    pub fn requested(&mut self, marker: u8, ticks: u64) -> Result<(), Error> {
        if self.position(marker).is_some() {
            return Err(Error::TxMarkerInUse);
        }
        let free = self
            .entries
            .iter_mut()
            .find(|entry| entry.is_none())
            .ok_or(Error::TxQueueTimesFull)?;
        *free = Some(Entry {
            marker,
            requested: ticks,
        });
        Ok(())
    }

    /// The ticks the frame with `marker` waited, when its TX event says that it started at `ticks`. Frees the marker.
    ///
    /// `None` for a marker that was not requested. 0 if `ticks` lies before the request.
    pub fn started(&mut self, marker: u8, ticks: u64) -> Option<u64> {
        self.take(marker)
            .map(|entry| ticks.saturating_sub(entry.requested))
    }

    /// Frees the marker of a frame that gives no TX event: cancelled, failed or never queued. Returns whether it was
    /// in the queue.
    pub fn forget(&mut self, marker: u8) -> bool {
        self.take(marker).is_some()
    }

    /// Frees every marker, for example after Config mode has dropped all pending frames.
    pub fn clear(&mut self) {
        self.entries = [None; N];
    }

    /// Frames noted and neither started nor forgotten.
    pub fn len(&self) -> usize {
        self.entries.iter().flatten().count()
    }

    /// Whether no frame is noted.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    fn position(&self, marker: u8) -> Option<usize> {
        self.entries
            .iter()
            .position(|entry| entry.is_some_and(|entry| entry.marker == marker))
    }

    fn take(&mut self, marker: u8) -> Option<Entry> {
        let position = self.position(marker)?;
        self.entries.get_mut(position)?.take()
    }
}

impl<const N: usize> Default for TxQueueTimes<N> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::TimestampExtender;

    #[test]
    fn each_marker_has_its_own_time() {
        let mut queue = TxQueueTimes::<3>::new();
        assert!(queue.is_empty());
        for (marker, ticks) in [(0, 100), (255, 110), (7, 120)] {
            assert_eq!(queue.requested(marker, ticks), Ok(()));
        }
        assert_eq!(queue.len(), 3);
        // Not in the order of the requests: dedicated buffers go by priority.
        assert_eq!(queue.started(7, 125), Some(5));
        assert_eq!(queue.started(0, 300), Some(200));
        assert_eq!(queue.started(255, 110), Some(0));
        assert_eq!(queue.started(255, 400), None, "already started");
        assert!(queue.is_empty());
    }

    #[test]
    fn markers_in_use_and_full() {
        let mut queue = TxQueueTimes::<2>::new();
        assert_eq!(queue.requested(1, 10), Ok(()));
        assert_eq!(queue.requested(1, 20), Err(Error::TxMarkerInUse));
        assert_eq!(queue.requested(2, 20), Ok(()));
        assert_eq!(queue.requested(1, 30), Err(Error::TxMarkerInUse));
        assert_eq!(queue.requested(3, 30), Err(Error::TxQueueTimesFull));
        // The refused calls changed nothing.
        assert_eq!(queue.started(1, 50), Some(40));
        assert_eq!(queue.requested(3, 60), Ok(()));

        assert!(queue.forget(2));
        assert!(!queue.forget(2));
        assert_eq!(queue.requested(2, 70), Ok(()));
        assert_eq!(queue.started(2, 75), Some(5));
        queue.clear();
        assert_eq!(queue.started(3, 80), None);
        assert_eq!(
            TxQueueTimes::<0>::new().requested(0, 0),
            Err(Error::TxQueueTimesFull)
        );
    }

    #[test]
    fn start_before_the_request_is_zero() {
        let mut queue = TxQueueTimes::<1>::new();
        assert_eq!(queue.requested(1, 10), Ok(()));
        assert_eq!(queue.started(1, 9), Some(0));
    }

    /// A wait of several counter wraps, with the time kept running.
    #[test]
    fn wait_longer_than_the_counter() {
        let mut time = TimestampExtender::new(0xFF00);
        let mut queue = TxQueueTimes::<1>::new();
        assert_eq!(queue.requested(1, time.now(0xFF00)), Ok(()));
        for counter in [0x7F00, 0xFE00, 0x7D00, 0xFC00] {
            time.now(counter);
        }
        // 0xFF00 to 0xFC00 is two wraps less 0x300, then a stamp 0x500 later.
        let start = time.extend(0x0200, 0x0100);
        assert_eq!(queue.started(1, start), Some(2 * 0x1_0000 + 0x200));
    }
}
