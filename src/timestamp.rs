//! Hardware timestamps (FEATURES.md S1 to S4).
//!
//! The controller captures a 16-bit counter at the start of every frame it receives or sends (RM0444 and RM0468,
//! FDCAN "Timestamp generation"): [RxFrameHeader::timestamp](crate::RxFrameHeader::timestamp) and
//! [TxEvent::timestamp](crate::TxEvent::timestamp). [TimestampSource](crate::config::TimestampSource) selects the
//! counter. [TimestampExtender] turns the 16-bit values into a time that doesn't wrap.

use crate::FdCan;

impl<M> FdCan<M> {
    /// The timestamp counter now (TSCV.TSC): the internal counter, or the count of the external timer. 0 when
    /// [TimestampSource::None](crate::config::TimestampSource::None) is selected.
    #[inline]
    pub fn timestamp_counter(&self) -> u16 {
        self.can.tscv().read().tsc()
    }
}

/// Extends 16-bit timestamps over the wrap of the counter, to 64-bit ticks.
///
/// Every call moves the time forward to `counter`, so one of [now](Self::now) and [extend](Self::extend) must run at
/// least once per 65536 ticks (65 ms at 1 MHz), or a whole wrap goes unnoticed.
///
/// ```
/// use canzone::TimestampExtender;
///
/// let mut time = TimestampExtender::new(0xFFF0);
/// let before = time.extend(0xFFF8, 0xFFF4);
/// let after = time.extend(0x0010, 0x0004); // the counter wrapped in between
/// assert_eq!(after - before, 0x10);
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TimestampExtender {
    /// The counter at the last call in the low 16 bits, wraps seen so far above them. Starts one wrap in, so a stamp
    /// taken before the start is still positive.
    ticks: u64,
}

impl TimestampExtender {
    /// Starts at `counter`, the counter's value now. The first ticks lie in `0x1_0000..0x2_0000`.
    pub const fn new(counter: u16) -> Self {
        Self {
            ticks: 0x1_0000 + counter as u64,
        }
    }

    /// The time now, in ticks of the counter, with `counter` just read. Its low 16 bits are `counter`.
    pub const fn now(&mut self, counter: u16) -> u64 {
        let elapsed = counter.wrapping_sub(self.ticks as u16);
        self.ticks = self.ticks.wrapping_add(elapsed as u64);
        self.ticks
    }

    /// The time of `stamp`, at most 65535 ticks ago. Read `counter` after the frame or event `stamp` belongs to: a
    /// stamp newer than `counter` would count as almost one wrap old.
    pub const fn extend(&mut self, counter: u16, stamp: u16) -> u64 {
        let ago = counter.wrapping_sub(stamp);
        self.now(counter).wrapping_sub(ago as u64)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    #[test]
    fn stamp_before_and_after_a_wrap() {
        let mut time = TimestampExtender::new(0xFFFE);
        assert_eq!(time.extend(0xFFFF, 0xFFFD), 0x1_FFFD);
        // the counter wrapped, the stamp was taken before it did
        assert_eq!(time.extend(0x0005, 0xFFFF), 0x1_FFFF);
        assert_eq!(time.extend(0x0005, 0x0000), 0x2_0000);
        assert_eq!(time.now(0x0005), 0x2_0005);
    }

    #[test]
    fn stamp_from_before_the_start() {
        let mut time = TimestampExtender::new(0);
        assert_eq!(time.extend(0, 1), 1);
        assert_eq!(time.extend(0, 0), 0x1_0000);
    }

    /// Steps up to the longest allowed one add up exactly over many wraps.
    #[test]
    fn many_wraps() {
        let mut time = TimestampExtender::new(0);
        let mut truth = 0x1_0000_u64;
        for step in [1, 0x7FFF, 0x8000, 0xFFFF, 0, 0xFFFE].repeat(50) {
            truth += step;
            assert_eq!(time.now(truth as u16), truth);
            for ago in [0, 1, 0x8000, 0xFFFF] {
                assert_eq!(time.extend(truth as u16, (truth - ago) as u16), truth - ago);
            }
        }
    }
}
