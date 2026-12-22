//! Bit timing calculator: segments for a bit rate and a sample point.
//!
//! Of all timings that fit the registers, [BitTimingCalculator] returns the closest one with its real errors, or why
//! nothing is within the tolerance. Everything is `const`, so
//! a set for a fixed kernel clock costs nothing at run time and a clock that can't make the bit rate doesn't compile:
//!
//! ```
//! use canzone::bit_timing::{
//!     BitRate, BitTimingCalculator, BitTimingTarget, BitTimingTolerance, DelayCompensation,
//!     FdBitTiming, Hz, Permille, Ppm,
//! };
//!
//! const CALCULATOR: BitTimingCalculator = BitTimingCalculator::new(
//!     Hz::new(80_000_000),
//!     BitTimingTolerance {
//!         bit_rate: Ppm::new(0),
//!         sample_point: Permille::new(10),
//!     },
//! );
//! const TIMING: FdBitTiming = match CALCULATOR.fd(
//!     BitTimingTarget::new(BitRate::new(500_000), Permille::new(800)),
//!     BitTimingTarget::new(BitRate::new(2_000_000), Permille::new(800)),
//!     DelayCompensation::AtSamplePoint,
//! ) {
//!     Ok(timing) => timing,
//!     Err(_) => panic!("no bit timing for this kernel clock"),
//! };
//!
//! assert_eq!(TIMING.nominal.timing.quanta_per_bit(), 160);
//! assert_eq!(TIMING.data.timing.quanta_per_bit(), 40);
//! ```
//!
//! # Where the results go beyond the reference manuals
//!
//! - The synchronization jump width is as long as the shorter segment, so it can equal the second one. RM0468 Rev 3
//!   wants NSJW smaller than NTSEG2 (p. 2571) and DSJW smaller than DTSEG2 (p. 2567). RM0444 Rev 6 (p. 1216 and 1220)
//!   has no such rule.
//! - A nominal bit has up to 385 time quanta, as many as the fields of FDCAN_NBTP hold. RM0468 Rev 3 p. 2571 and
//!   RM0444 Rev 6 p. 1220 name 4 to 81.

use core::cmp::Ordering;

use exact_units::{Fixed, prefix::One, units::BitPerSecond};
pub use exact_units::{Hz, Permille, Ppm};

use crate::config::{DataBitTiming, NominalBitTiming, TransceiverDelayCompensation};

/// A bit rate in bit/s.
pub type BitRate = Fixed<BitPerSecond, One, u32>;

/// The bit rate and the sample point to reach in one phase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BitTimingTarget {
    /// Bits per second in this phase.
    pub bit_rate: BitRate,
    /// Share of the bit before the sample point, 1..=999.
    pub sample_point: Permille<u16>,
}

impl BitTimingTarget {
    /// A target of `bit_rate`, sampled at `sample_point`.
    pub const fn new(bit_rate: BitRate, sample_point: Permille<u16>) -> Self {
        Self {
            bit_rate,
            sample_point,
        }
    }
}

/// The largest errors a timing may have, in either direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BitTimingTolerance {
    /// Relative to the wanted bit rate. The error of the clock source itself comes on top.
    pub bit_rate: Ppm<u32>,
    /// Between the real and the wanted sample point, as a share of the bit.
    pub sample_point: Permille<u16>,
}

/// Whether the data phase uses transceiver delay compensation.
///
/// Without it, the transmitter sees a bit error when the loop delay of the transceiver is longer than the time before
/// the sample point. With it, the measured delay plus the offset must stay below 6 data bits and within 127 kernel
/// clock periods (RM0468 Rev 3 p. 2510-2511, RM0444 Rev 6 p. 1192).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DelayCompensation {
    /// The transmitter checks its bits at the sample point.
    Off,
    /// The transmitter checks its bits one loop delay after the sample point. Limits the data prescaler to 1 or 2.
    AtSamplePoint,
}

/// A bit timing and how far it is from the target.
///
/// Errors are rounded away from zero, so 0 means exact.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Calculated<T> {
    /// The timing to configure.
    pub timing: T,
    /// Positive when the bit rate is above the target.
    pub bit_rate_error: Ppm<i32>,
    /// Positive when the sample point is later than the target.
    pub sample_point_error: Permille<i16>,
}

/// The timing of both phases of CAN FD with bit rate switching.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FdBitTiming {
    /// Arbitration phase.
    pub nominal: Calculated<NominalBitTiming>,
    /// Data phase.
    pub data: Calculated<DataBitTiming>,
}

/// A part of the CAN frame with its own bit rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BitPhase {
    /// Arbitration phase, and the whole frame without bit rate switching.
    Nominal,
    /// Data phase of a frame with bit rate switching.
    Data,
}

/// No timing for a target, and in which phase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CalculationError {
    /// The phase without a timing.
    pub phase: BitPhase,
    /// Why there is none.
    pub reason: CalculationErrorReason,
}

/// Why there is no timing for a target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalculationErrorReason {
    /// The bit rate is 0.
    ZeroBitRate,
    /// The bit rate is above the kernel clock, or the clock is 0.
    BitRateAboveKernelClock,
    /// The sample point is not within 1..=999 ‰.
    SamplePointOutOfRange,
    /// The data bit rate is below the nominal one (RM0444 Rev 6 p. 1216).
    DataSlowerThanNominal,
    /// No timing is within the bit rate tolerance.
    BitRateOutOfTolerance {
        /// The smallest error there is.
        closest: Ppm<i32>,
    },
    /// No timing within the bit rate tolerance is within the sample point tolerance.
    SamplePointOutOfTolerance {
        /// The smallest error there is.
        closest: Permille<i16>,
    },
}

// By hand: deriving needs the `defmt` feature of exact_units.
#[cfg(feature = "defmt")]
impl defmt::Format for CalculationErrorReason {
    fn format(&self, f: defmt::Formatter<'_>) {
        match self {
            Self::ZeroBitRate => defmt::write!(f, "ZeroBitRate"),
            Self::BitRateAboveKernelClock => defmt::write!(f, "BitRateAboveKernelClock"),
            Self::SamplePointOutOfRange => defmt::write!(f, "SamplePointOutOfRange"),
            Self::DataSlowerThanNominal => defmt::write!(f, "DataSlowerThanNominal"),
            Self::BitRateOutOfTolerance { closest } => {
                defmt::write!(
                    f,
                    "BitRateOutOfTolerance, closest {=i32} ppm",
                    closest.get()
                )
            }
            Self::SamplePointOutOfTolerance { closest } => {
                defmt::write!(
                    f,
                    "SamplePointOutOfTolerance, closest {=i16} permille",
                    closest.get()
                )
            }
        }
    }
}

/// Calculates bit timings for one kernel clock.
///
/// Among the timings within the tolerance the smallest bit rate error wins, then the smallest sample point error, then
/// the smallest prescaler, which gives the most time quanta per bit. The synchronization jump width is as long as the
/// shorter of the two segments.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BitTimingCalculator {
    kernel_clock: Hz<u32>,
    tolerance: BitTimingTolerance,
}

impl BitTimingCalculator {
    /// A calculator for `kernel_clock`, the clock the prescalers divide (`fdcan_tq_ck`).
    pub const fn new(kernel_clock: Hz<u32>, tolerance: BitTimingTolerance) -> Self {
        Self {
            kernel_clock,
            tolerance,
        }
    }

    /// The closest nominal timing: classic CAN, or CAN FD without bit rate switching.
    pub const fn nominal(
        &self,
        target: BitTimingTarget,
    ) -> Result<Calculated<NominalBitTiming>, CalculationError> {
        let result = match self.goal(target) {
            Ok(goal) => match goal.search(&NOMINAL).into_result(&goal) {
                Ok(candidate) => goal.nominal(candidate),
                Err(reason) => Err(reason),
            },
            Err(reason) => Err(reason),
        };
        match result {
            Ok(calculated) => Ok(calculated),
            Err(reason) => Err(CalculationError {
                phase: BitPhase::Nominal,
                reason,
            }),
        }
    }

    /// The closest data phase timing, on its own. For both phases use [fd](Self::fd).
    pub const fn data(
        &self,
        target: BitTimingTarget,
        compensation: DelayCompensation,
    ) -> Result<Calculated<DataBitTiming>, CalculationError> {
        let result = match self.goal(target) {
            Ok(goal) => match goal.search(&data_limits(compensation)).into_result(&goal) {
                Ok(candidate) => goal.data(candidate, compensation),
                Err(reason) => Err(reason),
            },
            Err(reason) => Err(reason),
        };
        match result {
            Ok(calculated) => Ok(calculated),
            Err(reason) => Err(CalculationError {
                phase: BitPhase::Data,
                reason,
            }),
        }
    }

    /// The timing of both phases, with the same prescaler when one has both within the tolerance.
    ///
    /// Equal time quanta keep the phase error small where the bit rate switches. Of several common prescalers the one
    /// with the smallest sum of bit rate errors wins, then of sample point errors, then the smallest prescaler. The
    /// errors are compared as [Calculated] gives them, rounded up to whole ppm and ‰: a smaller difference doesn't
    /// count. Without a common prescaler, each phase gets its own closest timing.
    pub const fn fd(
        &self,
        nominal: BitTimingTarget,
        data: BitTimingTarget,
        compensation: DelayCompensation,
    ) -> Result<FdBitTiming, CalculationError> {
        // a data bit rate of 0 is refused as such below
        if data.bit_rate.get() != 0 && data.bit_rate.get() < nominal.bit_rate.get() {
            return Err(CalculationError {
                phase: BitPhase::Data,
                reason: CalculationErrorReason::DataSlowerThanNominal,
            });
        }
        if let (Ok(nominal), Ok(data)) = (self.goal(nominal), self.goal(data))
            && let Some(timing) = common_prescaler(&nominal, &data, compensation)
        {
            return Ok(timing);
        }
        match (self.nominal(nominal), self.data(data, compensation)) {
            (Ok(nominal), Ok(data)) => Ok(FdBitTiming { nominal, data }),
            (Err(error), _) | (_, Err(error)) => Err(error),
        }
    }

    /// Checks the target and widens everything for the search.
    const fn goal(&self, target: BitTimingTarget) -> Result<Goal, CalculationErrorReason> {
        let clock = self.kernel_clock.get();
        let bit_rate = target.bit_rate.get();
        let sample_point = target.sample_point.get();
        if bit_rate == 0 {
            return Err(CalculationErrorReason::ZeroBitRate);
        }
        if bit_rate > clock {
            return Err(CalculationErrorReason::BitRateAboveKernelClock);
        }
        if sample_point == 0 || sample_point > 999 {
            return Err(CalculationErrorReason::SamplePointOutOfRange);
        }
        Ok(Goal {
            clock: clock as u64,
            bit_rate: bit_rate as u64,
            sample_point: sample_point as u64,
            bit_rate_tolerance: self.tolerance.bit_rate.get() as u64,
            sample_point_tolerance: self.tolerance.sample_point.get() as u64,
        })
    }
}

/// What the registers of one phase can hold, as [NominalBitTiming] and [DataBitTiming] check it.
struct Limits {
    max_prescaler: u64,
    min_seg1: u64,
    max_seg1: u64,
    max_seg2: u64,
}

impl Limits {
    const fn min_quanta(&self) -> u64 {
        // the synchronization quantum, and at least one quantum after the sample point
        1 + self.min_seg1 + 1
    }

    const fn max_quanta(&self) -> u64 {
        1 + self.max_seg1 + self.max_seg2
    }
}

/// FDCAN_NBTP (RM0468 Rev 3 p. 2571, RM0444 Rev 6 p. 1220).
const NOMINAL: Limits = Limits {
    max_prescaler: 512,
    min_seg1: 2,
    max_seg1: 256,
    max_seg2: 128,
};

/// FDCAN_DBTP (RM0468 Rev 3 p. 2567, RM0444 Rev 6 p. 1216).
const fn data_limits(compensation: DelayCompensation) -> Limits {
    Limits {
        max_prescaler: match compensation {
            DelayCompensation::Off => 32,
            // DataBitTiming::with_tdc takes no other
            DelayCompensation::AtSamplePoint => 2,
        },
        min_seg1: 1,
        max_seg1: 32,
        max_seg2: 16,
    }
}

/// A [BitTimingTarget] with its clock and tolerance: the bit rate is within 1..=`clock`.
///
/// No product below overflows: `bit_rate * divisor` is at most `clock * 386 < 2^41`, as a bit has at most 385 quanta
/// and the prescaler is at most one above the ideal one. That leaves room for a factor of 10^6 or for another divisor
/// (< 2^18).
#[derive(Clone, Copy)]
struct Goal {
    clock: u64,
    bit_rate: u64,
    /// ‰
    sample_point: u64,
    /// ppm
    bit_rate_tolerance: u64,
    /// ‰
    sample_point_tolerance: u64,
}

/// One way to divide the clock, with the sample point as close as it gets.
#[derive(Clone, Copy)]
struct Candidate {
    prescaler: u64,
    /// Time quanta per bit.
    quanta: u64,
    /// Time quanta before the sample point, with the synchronization quantum.
    before_sample: u64,
    /// Bit rate error, times `bit_rate * divisor()`.
    rate_miss: u64,
    /// Sample point error in ‰, times `quanta`.
    sample_miss: u64,
}

impl Candidate {
    const fn divisor(&self) -> u64 {
        self.prescaler * self.quanta
    }

    const fn compare_rate(&self, other: &Self) -> Ordering {
        compare(
            self.rate_miss * other.divisor(),
            other.rate_miss * self.divisor(),
        )
    }

    const fn compare_sample_point(&self, other: &Self) -> Ordering {
        compare(
            self.sample_miss * other.quanta,
            other.sample_miss * self.quanta,
        )
    }

    /// The closer bit rate, then the closer sample point, then the smaller prescaler. A draw keeps `old`.
    const fn or_closer_rate(self, old: Option<Self>) -> Self {
        let Some(old) = old else { return self };
        match (self.compare_rate(&old), self.compare_sample_point(&old)) {
            (Ordering::Less, _) | (Ordering::Equal, Ordering::Less) => self,
            (Ordering::Equal, Ordering::Equal) if self.prescaler < old.prescaler => self,
            _ => old,
        }
    }

    /// The closer sample point. A draw keeps `old`.
    const fn or_closer_sample_point(self, old: Option<Self>) -> Self {
        let Some(old) = old else { return self };
        match self.compare_sample_point(&old) {
            Ordering::Less => self,
            _ => old,
        }
    }
}

/// The best candidates so far.
#[derive(Clone, Copy)]
struct Found {
    /// Within both tolerances.
    fitting: Option<Candidate>,
    /// Of all.
    closest_rate: Option<Candidate>,
    /// Of those within the bit rate tolerance.
    closest_sample_point: Option<Candidate>,
}

impl Found {
    const NOTHING: Self = Self {
        fitting: None,
        closest_rate: None,
        closest_sample_point: None,
    };

    const fn into_result(self, goal: &Goal) -> Result<Candidate, CalculationErrorReason> {
        match (self.fitting, self.closest_sample_point, self.closest_rate) {
            (Some(candidate), _, _) => Ok(candidate),
            (None, Some(closest), _) => Err(CalculationErrorReason::SamplePointOutOfTolerance {
                closest: goal.sample_point_error(&closest),
            }),
            (None, None, Some(closest)) => Err(CalculationErrorReason::BitRateOutOfTolerance {
                closest: goal.bit_rate_error(&closest),
            }),
            // not reached: the search always gives a candidate
            (None, None, None) => Err(CalculationErrorReason::BitRateAboveKernelClock),
        }
    }
}

impl Goal {
    /// The best of all timings.
    ///
    /// Tries each number of quanta with the prescalers next to the ideal one. The others only have a larger bit rate
    /// error: the sample point doesn't depend on the prescaler. Trying them all takes so many steps that the compiler
    /// refuses it in a `const` (lint `long_running_const_eval`).
    const fn search(&self, limits: &Limits) -> Found {
        let mut found = Found::NOTHING;
        let mut quanta = limits.min_quanta();
        while quanta <= limits.max_quanta() {
            let ideal = self.clock / (self.bit_rate * quanta);
            let below = min(max(ideal, 1), limits.max_prescaler);
            let above = min(ideal + 1, limits.max_prescaler);
            found = self.consider(found, self.candidate(limits, below, quanta));
            found = self.consider(found, self.candidate(limits, above, quanta));
            quanta += 1;
        }
        found
    }

    /// The best timing with `prescaler`.
    ///
    /// Goes from the ideal number of quanta outwards. The bit rate error only grows on the way, so each direction ends
    /// at the first timing that fits, or that is out of the bit rate tolerance.
    const fn search_prescaler(&self, limits: &Limits, prescaler: u64) -> Found {
        let mut found = Found::NOTHING;
        let ideal = self.clock / (self.bit_rate * prescaler);
        if ideal == 0 {
            // Less than one quantum per bit: the bit rate would be off by more than half.
            return found;
        }
        let mut quanta = min(ideal, limits.max_quanta());
        while quanta >= limits.min_quanta() {
            let candidate = self.candidate(limits, prescaler, quanta);
            found = self.consider(found, candidate);
            if !self.bit_rate_fits(&candidate) || self.sample_point_fits(&candidate) {
                break;
            }
            quanta -= 1;
        }
        let mut quanta = max(ideal + 1, limits.min_quanta());
        while quanta <= limits.max_quanta() {
            let candidate = self.candidate(limits, prescaler, quanta);
            found = self.consider(found, candidate);
            if !self.bit_rate_fits(&candidate) || self.sample_point_fits(&candidate) {
                break;
            }
            quanta += 1;
        }
        found
    }

    /// The timing with `quanta` per bit and the closest sample point, the earlier of two equally close ones.
    const fn candidate(&self, limits: &Limits, prescaler: u64, quanta: u64) -> Candidate {
        let first = max(1 + limits.min_seg1, quanta.saturating_sub(limits.max_seg2));
        let last = min(1 + limits.max_seg1, quanta - 1);
        let wanted = quanta * self.sample_point;
        let early = min(max(wanted / 1000, first), last);
        let late = min(max(wanted / 1000 + 1, first), last);
        let early_miss = wanted.abs_diff(early * 1000);
        let late_miss = wanted.abs_diff(late * 1000);
        let (before_sample, sample_miss) = if late_miss < early_miss {
            (late, late_miss)
        } else {
            (early, early_miss)
        };
        Candidate {
            prescaler,
            quanta,
            before_sample,
            rate_miss: self.clock.abs_diff(self.bit_rate * prescaler * quanta),
            sample_miss,
        }
    }

    const fn consider(&self, found: Found, candidate: Candidate) -> Found {
        let rate_fits = self.bit_rate_fits(&candidate);
        Found {
            fitting: if rate_fits && self.sample_point_fits(&candidate) {
                Some(candidate.or_closer_rate(found.fitting))
            } else {
                found.fitting
            },
            closest_rate: Some(candidate.or_closer_rate(found.closest_rate)),
            closest_sample_point: if rate_fits {
                Some(candidate.or_closer_sample_point(found.closest_sample_point))
            } else {
                found.closest_sample_point
            },
        }
    }

    const fn bit_rate_fits(&self, candidate: &Candidate) -> bool {
        let allowed = self
            .bit_rate_tolerance
            .saturating_mul(self.bit_rate * candidate.divisor());
        candidate.rate_miss * 1_000_000 <= allowed
    }

    const fn sample_point_fits(&self, candidate: &Candidate) -> bool {
        candidate.sample_miss <= self.sample_point_tolerance * candidate.quanta
    }

    /// Size of the bit rate error in ppm, rounded up, and at most `i32::MAX`.
    const fn bit_rate_error_size(&self, candidate: &Candidate) -> u64 {
        let divided = self.bit_rate * candidate.divisor();
        min(
            (candidate.rate_miss * 1_000_000).div_ceil(divided),
            i32::MAX as u64,
        )
    }

    const fn bit_rate_error(&self, candidate: &Candidate) -> Ppm<i32> {
        let size = self.bit_rate_error_size(candidate) as i32;
        let fast = self.clock > self.bit_rate * candidate.divisor();
        Ppm::new(if fast { size } else { -size })
    }

    /// Size of the sample point error in ‰, rounded up. Below 1000.
    const fn sample_point_error_size(&self, candidate: &Candidate) -> u64 {
        candidate.sample_miss.div_ceil(candidate.quanta)
    }

    const fn sample_point_error(&self, candidate: &Candidate) -> Permille<i16> {
        let size = self.sample_point_error_size(candidate) as i16;
        let late = candidate.before_sample * 1000 > candidate.quanta * self.sample_point;
        Permille::new(if late { size } else { -size })
    }

    const fn nominal(
        &self,
        candidate: Candidate,
    ) -> Result<Calculated<NominalBitTiming>, CalculationErrorReason> {
        let seg1 = candidate.before_sample - 1;
        let seg2 = candidate.quanta - candidate.before_sample;
        // the casts keep the value: a candidate is within the limits of its phase
        match NominalBitTiming::new(
            candidate.prescaler as u16,
            seg1 as u16,
            seg2 as u8,
            min(seg1, seg2) as u8,
        ) {
            Ok(timing) => Ok(Calculated {
                timing,
                bit_rate_error: self.bit_rate_error(&candidate),
                sample_point_error: self.sample_point_error(&candidate),
            }),
            // not reached: the limits are those of `new`
            Err(_) => Err(CalculationErrorReason::BitRateOutOfTolerance {
                closest: self.bit_rate_error(&candidate),
            }),
        }
    }

    const fn data(
        &self,
        candidate: Candidate,
        compensation: DelayCompensation,
    ) -> Result<Calculated<DataBitTiming>, CalculationErrorReason> {
        let seg1 = candidate.before_sample - 1;
        let seg2 = candidate.quanta - candidate.before_sample;
        // the casts keep the value: a candidate is within the limits of its phase
        let timing = match DataBitTiming::new(
            candidate.prescaler as u8,
            seg1 as u8,
            seg2 as u8,
            min(seg1, seg2) as u8,
        ) {
            Ok(timing) => match compensation {
                DelayCompensation::Off => Ok(timing),
                DelayCompensation::AtSamplePoint => {
                    match TransceiverDelayCompensation::at_sample_point(&timing) {
                        Ok(tdc) => timing.with_tdc(tdc),
                        Err(error) => Err(error),
                    }
                }
            },
            Err(error) => Err(error),
        };
        match timing {
            Ok(timing) => Ok(Calculated {
                timing,
                bit_rate_error: self.bit_rate_error(&candidate),
                sample_point_error: self.sample_point_error(&candidate),
            }),
            // not reached: the limits are those of `new`, and 2 * 33 quanta fit the TDC offset
            Err(_) => Err(CalculationErrorReason::BitRateOutOfTolerance {
                closest: self.bit_rate_error(&candidate),
            }),
        }
    }
}

/// The best timing with one prescaler for both phases, if any is within the tolerance.
const fn common_prescaler(
    nominal: &Goal,
    data: &Goal,
    compensation: DelayCompensation,
) -> Option<FdBitTiming> {
    let limits = data_limits(compensation);
    let mut best: Option<(Candidate, Candidate)> = None;
    let mut best_errors = (u64::MAX, u64::MAX);
    let mut prescaler = 1;
    while prescaler <= limits.max_prescaler {
        let n = nominal.search_prescaler(&NOMINAL, prescaler);
        let d = data.search_prescaler(&limits, prescaler);
        if let (Some(n), Some(d)) = (n.fitting, d.fitting) {
            let rate = nominal.bit_rate_error_size(&n) + data.bit_rate_error_size(&d);
            let sample = nominal.sample_point_error_size(&n) + data.sample_point_error_size(&d);
            if rate < best_errors.0 || (rate == best_errors.0 && sample < best_errors.1) {
                best = Some((n, d));
                best_errors = (rate, sample);
            }
        }
        prescaler += 1;
    }
    let Some((n, d)) = best else { return None };
    match (nominal.nominal(n), data.data(d, compensation)) {
        (Ok(nominal), Ok(data)) => Some(FdBitTiming { nominal, data }),
        _ => None,
    }
}

// `Ord` isn't const.

const fn min(a: u64, b: u64) -> u64 {
    if a < b { a } else { b }
}

const fn max(a: u64, b: u64) -> u64 {
    if a > b { a } else { b }
}

const fn compare(a: u64, b: u64) -> Ordering {
    if a < b {
        Ordering::Less
    } else if a > b {
        Ordering::Greater
    } else {
        Ordering::Equal
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const KERNEL_CLOCKS: [u32; 15] = [
        12_000_000,
        16_000_000,
        20_000_000,
        24_000_000,
        25_000_000,
        32_000_000,
        40_000_000,
        48_000_000,
        50_000_000,
        60_000_000,
        64_000_000,
        80_000_000,
        100_000_000,
        120_000_000,
        160_000_000,
    ];
    const BIT_RATES: [u32; 14] = [
        10_000, 20_000, 33_333, 50_000, 83_333, 100_000, 125_000, 250_000, 500_000, 800_000,
        1_000_000, 2_000_000, 5_000_000, 8_000_000,
    ];
    /// Bit rate tolerance (ppm), sample point tolerance (‰), sample point (‰).
    const REQUESTS: [(u32, u16, u16); 3] = [(0, 50, 875), (5_000, 10, 800), (20_000, 0, 750)];

    const fn calculator(clock: u32, bit_rate: u32, sample_point: u16) -> BitTimingCalculator {
        BitTimingCalculator::new(
            Hz::new(clock),
            BitTimingTolerance {
                bit_rate: Ppm::new(bit_rate),
                sample_point: Permille::new(sample_point),
            },
        )
    }

    const fn target(bit_rate: u32, sample_point: u16) -> BitTimingTarget {
        BitTimingTarget::new(BitRate::new(bit_rate), Permille::new(sample_point))
    }

    /// A timing as the brute force sees it. The errors are fractions: (numerator, denominator).
    #[derive(Clone, Copy, Debug)]
    struct Tried {
        prescaler: u128,
        rate: (u128, u128),
        sample: (u128, u128),
    }

    fn order(a: (u128, u128), b: (u128, u128)) -> Ordering {
        (a.0 * b.1).cmp(&(b.0 * a.1))
    }

    impl Tried {
        fn new(clock: u32, target: BitTimingTarget, prescaler: u32, seg1: u32, seg2: u32) -> Self {
            let quanta = u128::from(1 + seg1 + seg2);
            let divided = u128::from(target.bit_rate.get()) * u128::from(prescaler) * quanta;
            let wanted = u128::from(target.sample_point.get()) * quanta;
            Self {
                prescaler: u128::from(prescaler),
                rate: (u128::from(clock).abs_diff(divided), divided),
                sample: (
                    (u128::from(1 + seg1) * 1000).abs_diff(wanted),
                    1000 * quanta,
                ),
            }
        }

        /// Smaller bit rate error, then sample point error, then prescaler.
        fn rank(&self, other: &Self) -> Ordering {
            order(self.rate, other.rate)
                .then(order(self.sample, other.sample))
                .then(self.prescaler.cmp(&other.prescaler))
        }
    }

    /// What there is within the bit rate tolerance.
    enum Expected {
        NoBitRate,
        NoSamplePoint,
        Best(Tried),
    }

    /// Tries every prescaler and every pair of segments.
    fn brute_force(
        clock: u32,
        (rate_tolerance, sample_tolerance): (u32, u16),
        target: BitTimingTarget,
        (max_prescaler, min_seg1, max_seg1, max_seg2): (u32, u32, u32, u32),
    ) -> Expected {
        let sample_tolerance = (u128::from(sample_tolerance), 1000);
        let mut expected = Expected::NoBitRate;
        for prescaler in 1..=max_prescaler {
            for quanta in 2 + min_seg1..=1 + max_seg1 + max_seg2 {
                let divided = u64::from(target.bit_rate.get()) * u64::from(prescaler * quanta);
                let miss = u64::from(clock).abs_diff(divided);
                if miss * 1_000_000 > u64::from(rate_tolerance) * divided {
                    continue;
                }
                for seg2 in 1..=max_seg2.min(quanta - 1 - min_seg1) {
                    let seg1 = quanta - 1 - seg2;
                    if seg1 > max_seg1 {
                        continue;
                    }
                    let tried = Tried::new(clock, target, prescaler, seg1, seg2);
                    if order(tried.sample, sample_tolerance).is_gt() {
                        if matches!(expected, Expected::NoBitRate) {
                            expected = Expected::NoSamplePoint;
                        }
                        continue;
                    }
                    expected = match expected {
                        Expected::Best(best) if tried.rank(&best).is_ge() => Expected::Best(best),
                        _ => Expected::Best(tried),
                    };
                }
            }
        }
        expected
    }

    /// Compares prescaler and segments of a result, or its error, with the brute force.
    fn check<T>(
        clock: u32,
        target: BitTimingTarget,
        expected: &Expected,
        result: Result<Calculated<T>, CalculationError>,
        segments: impl Fn(&T) -> (u32, u32, u32),
    ) {
        match (expected, result) {
            (Expected::Best(best), Ok(found)) => {
                let (prescaler, seg1, seg2) = segments(&found.timing);
                let tried = Tried::new(clock, target, prescaler, seg1, seg2);
                assert!(tried.rank(best).is_eq(), "{clock} {target:?} {best:?}");
                let rate_error = (tried.rate.0 * 1_000_000).div_ceil(tried.rate.1);
                let sample_error = (tried.sample.0 * 1000).div_ceil(tried.sample.1);
                assert_eq!(
                    u128::from(found.bit_rate_error.get().unsigned_abs()),
                    rate_error
                );
                assert_eq!(
                    u128::from(found.sample_point_error.get().unsigned_abs()),
                    sample_error
                );
            }
            (Expected::NoBitRate, Err(error)) => assert!(
                matches!(
                    error.reason,
                    CalculationErrorReason::BitRateOutOfTolerance { .. }
                ),
                "{clock} {target:?} {error:?}"
            ),
            (Expected::NoSamplePoint, Err(error)) => assert!(
                matches!(
                    error.reason,
                    CalculationErrorReason::SamplePointOutOfTolerance { .. }
                ),
                "{clock} {target:?} {error:?}"
            ),
            (Expected::Best(best), Err(error)) => {
                panic!("{clock} {target:?}: {error:?}, but there is {best:?}")
            }
            (_, Ok(_)) => panic!("{clock} {target:?}: a timing out of the tolerance"),
        }
    }

    #[test]
    fn nominal_is_the_best_of_all() {
        for clock in KERNEL_CLOCKS {
            for bit_rate in BIT_RATES {
                for (rate_tolerance, sample_tolerance, sample_point) in REQUESTS {
                    let target = target(bit_rate, sample_point);
                    let expected = brute_force(
                        clock,
                        (rate_tolerance, sample_tolerance),
                        target,
                        (512, 2, 256, 128),
                    );
                    let result =
                        calculator(clock, rate_tolerance, sample_tolerance).nominal(target);
                    check(clock, target, &expected, result, |t| {
                        (t.prescaler().into(), t.seg1().into(), t.seg2().into())
                    });
                }
            }
        }
    }

    #[test]
    fn data_is_the_best_of_all() {
        let compensations = [
            (DelayCompensation::Off, 32),
            (DelayCompensation::AtSamplePoint, 2),
        ];
        for clock in KERNEL_CLOCKS {
            for bit_rate in BIT_RATES {
                for (rate_tolerance, sample_tolerance, sample_point) in REQUESTS {
                    for (compensation, max_prescaler) in compensations {
                        let target = target(bit_rate, sample_point);
                        let expected = brute_force(
                            clock,
                            (rate_tolerance, sample_tolerance),
                            target,
                            (max_prescaler, 1, 32, 16),
                        );
                        let result = calculator(clock, rate_tolerance, sample_tolerance)
                            .data(target, compensation);
                        check(clock, target, &expected, result, |t| {
                            (t.prescaler().into(), t.seg1().into(), t.seg2().into())
                        });
                    }
                }
            }
        }
    }

    #[test]
    fn fd_prefers_one_prescaler() {
        for clock in KERNEL_CLOCKS {
            for nominal in [125_000, 250_000, 500_000, 1_000_000] {
                for data in [1_000_000, 2_000_000, 4_000_000, 5_000_000, 8_000_000] {
                    let calculator = calculator(clock, 1_000, 50);
                    let (nominal, data) = (target(nominal, 800), target(data, 750));
                    let common = (1..=32).any(|prescaler| {
                        let fits = |target, limits: &Limits| {
                            let goal = calculator.goal(target).unwrap();
                            goal.search_prescaler(limits, prescaler).fitting.is_some()
                        };
                        fits(nominal, &NOMINAL) && fits(data, &data_limits(DelayCompensation::Off))
                    });
                    match calculator.fd(nominal, data, DelayCompensation::Off) {
                        Ok(timing) => {
                            let same = timing.nominal.timing.prescaler()
                                == u16::from(timing.data.timing.prescaler());
                            assert!(same || !common, "{clock} {nominal:?} {data:?}");
                            for error in [
                                timing.nominal.bit_rate_error.get(),
                                timing.data.bit_rate_error.get(),
                            ] {
                                assert!(error.abs() <= 1_000);
                            }
                            for error in [
                                timing.nominal.sample_point_error.get(),
                                timing.data.sample_point_error.get(),
                            ] {
                                assert!(error.abs() <= 50);
                            }
                        }
                        Err(_) => {
                            assert!(!common);
                            assert!(
                                calculator.nominal(nominal).is_err()
                                    || calculator.data(data, DelayCompensation::Off).is_err()
                            );
                        }
                    }
                }
            }
        }
    }

    /// 160 MHz: alone the nominal phase would take prescaler 1, the data phase of 80 clocks per bit needs 2.
    #[test]
    fn fd_moves_the_nominal_prescaler() {
        let calculator = calculator(160_000_000, 0, 0);
        let (nominal, data) = (target(500_000, 800), target(2_000_000, 800));
        let alone = calculator.nominal(nominal).unwrap().timing;
        assert_eq!((alone.prescaler(), alone.quanta_per_bit()), (1, 320));
        let timing = calculator
            .fd(nominal, data, DelayCompensation::AtSamplePoint)
            .unwrap();
        assert_eq!(
            timing.nominal.timing,
            NominalBitTiming::new(2, 127, 32, 32).unwrap()
        );
        let tdc = TransceiverDelayCompensation::new(64, 0).unwrap();
        assert_eq!(
            timing.data.timing,
            DataBitTiming::new(2, 31, 8, 8)
                .unwrap()
                .with_tdc(tdc)
                .unwrap()
        );
    }

    /// 100 MHz: prescaler 1 fits both phases within the tolerance and 2 fits them exactly, so 2 wins.
    #[test]
    fn fd_takes_the_closest_common_prescaler() {
        let nominal = target(500_000, 800);
        // (data target, tolerances, data timing)
        let cases = [
            // 50 clocks per bit: at most 49 quanta with prescaler 1, 2.04 % fast
            (
                target(2_000_000, 680),
                (25_000, 50),
                DataBitTiming::new(2, 16, 8, 8),
            ),
            // 40 clocks per bit: exact with prescaler 1 too, but sampled at 33 of 40 quanta at the latest, 82.5 %
            (
                target(2_500_000, 850),
                (0, 50),
                DataBitTiming::new(2, 16, 3, 3),
            ),
        ];
        for (data, (rate_tolerance, sample_tolerance), expected) in cases {
            let timing = calculator(100_000_000, rate_tolerance, sample_tolerance)
                .fd(nominal, data, DelayCompensation::Off)
                .unwrap();
            assert_eq!(timing.data.timing, expected.unwrap());
            assert_eq!(
                timing.nominal.timing,
                NominalBitTiming::new(2, 79, 20, 20).unwrap()
            );
        }
    }

    /// 10 kbit/s from 160 MHz needs a prescaler above 41, more than the data phase has.
    #[test]
    fn fd_without_a_common_prescaler() {
        let calculator = calculator(160_000_000, 0, 0);
        let (nominal, data) = (target(10_000, 800), target(500_000, 800));
        let timing = calculator
            .fd(nominal, data, DelayCompensation::Off)
            .unwrap();
        assert_eq!(
            timing.nominal.timing,
            NominalBitTiming::new(50, 255, 64, 64).unwrap()
        );
        assert_eq!(timing.data.timing, DataBitTiming::new(8, 31, 8, 8).unwrap());
        // 320 clocks per bit, at most 2 * 49 with the compensation
        assert_eq!(
            calculator.fd(nominal, data, DelayCompensation::AtSamplePoint),
            Err(CalculationError {
                phase: BitPhase::Data,
                reason: CalculationErrorReason::BitRateOutOfTolerance {
                    closest: Ppm::new(2_265_307)
                },
            })
        );
    }

    /// The timings the hardware tests used before were worked out by hand.
    #[test]
    fn known_timings() {
        let nominal = |clock, bit_rate, sample_point| {
            let calculated = calculator(clock, 0, 1)
                .nominal(target(bit_rate, sample_point))
                .unwrap();
            (calculated.timing, calculated.sample_point_error.get())
        };
        assert_eq!(
            nominal(64_000_000, 1_000_000, 750),
            (NominalBitTiming::new(1, 47, 16, 16).unwrap(), 0)
        );
        assert_eq!(
            nominal(12_000_000, 1_000_000, 833),
            (NominalBitTiming::new(1, 9, 2, 2).unwrap(), 1)
        );
        let data = calculator(64_000_000, 0, 0)
            .data(target(4_000_000, 750), DelayCompensation::AtSamplePoint)
            .unwrap()
            .timing;
        assert_eq!((data.prescaler(), data.seg1(), data.seg2()), (1, 11, 4));
        assert_eq!(data.tdc().unwrap().offset(), 12);
    }

    /// A sample point before the middle: the jump width stays within the first segment.
    #[test]
    fn jump_width_is_the_shorter_segment() {
        let timing = calculator(16_000_000, 0, 0)
            .nominal(target(1_000_000, 250))
            .unwrap()
            .timing;
        assert_eq!(timing, NominalBitTiming::new(1, 3, 12, 3).unwrap());
    }

    #[test]
    fn errors_have_a_sign() {
        // 25 MHz / 3 = 8.33 Mbit/s, 4.17 % fast; 2 of 3 quanta are 66.7 %
        let fast = calculator(25_000_000, 50_000, 100)
            .data(target(8_000_000, 700), DelayCompensation::Off)
            .unwrap();
        assert_eq!(fast.bit_rate_error, Ppm::new(41_667));
        assert_eq!(fast.sample_point_error, Permille::new(-34));
        // 20 MHz / 3 = 6.67 Mbit/s, 4.76 % slow
        let slow = calculator(20_000_000, 50_000, 100)
            .data(target(7_000_000, 600), DelayCompensation::Off)
            .unwrap();
        assert_eq!(slow.bit_rate_error, Ppm::new(-47_620));
        assert_eq!(slow.sample_point_error, Permille::new(67));
    }

    #[test]
    fn closest_when_nothing_fits() {
        let data = |clock, rate_tolerance, bit_rate, sample_point| {
            calculator(clock, rate_tolerance, 10)
                .data(target(bit_rate, sample_point), DelayCompensation::Off)
                .unwrap_err()
        };
        // 3 quanta at least: 4 Mbit/s
        assert_eq!(
            data(12_000_000, 1_000, 8_000_000, 750),
            CalculationError {
                phase: BitPhase::Data,
                reason: CalculationErrorReason::BitRateOutOfTolerance {
                    closest: Ppm::new(-500_000)
                },
            }
        );
        // 4 quanta: 75 % at most
        assert_eq!(
            data(16_000_000, 0, 4_000_000, 875),
            CalculationError {
                phase: BitPhase::Data,
                reason: CalculationErrorReason::SamplePointOutOfTolerance {
                    closest: Permille::new(-125)
                },
            }
        );
    }

    #[test]
    fn refused_targets() {
        use CalculationErrorReason::*;
        let reason = |clock, bit_rate, sample_point| {
            calculator(clock, 0, 0)
                .nominal(target(bit_rate, sample_point))
                .unwrap_err()
                .reason
        };
        assert_eq!(reason(64_000_000, 0, 800), ZeroBitRate);
        assert_eq!(reason(0, 500_000, 800), BitRateAboveKernelClock);
        assert_eq!(reason(499_999, 500_000, 800), BitRateAboveKernelClock);
        assert_eq!(reason(64_000_000, 500_000, 0), SamplePointOutOfRange);
        assert_eq!(reason(64_000_000, 500_000, 1000), SamplePointOutOfRange);
        assert_eq!(
            calculator(64_000_000, 0, 0).fd(
                target(1_000_000, 750),
                target(500_000, 750),
                DelayCompensation::Off
            ),
            Err(CalculationError {
                phase: BitPhase::Data,
                reason: DataSlowerThanNominal,
            })
        );
        assert_eq!(
            calculator(64_000_000, 0, 0).fd(
                target(1_000_000, 750),
                target(0, 750),
                DelayCompensation::Off
            ),
            Err(CalculationError {
                phase: BitPhase::Data,
                reason: ZeroBitRate,
            })
        );
    }

    /// Overflow checks are on in tests.
    #[test]
    fn extreme_inputs_do_not_overflow() {
        for clock in [1, 2, 3, 1_000, u32::MAX] {
            for bit_rate in [1, 2, 1_000, 1_000_000, u32::MAX] {
                for tolerance in [0, 1_000_000, u32::MAX] {
                    for sample_point in [1, 500, 999] {
                        let calculator = calculator(clock, tolerance, u16::MAX);
                        let target = target(bit_rate, sample_point);
                        let alone = calculator.nominal(target);
                        // both phases fit only if each does
                        let both = calculator.fd(target, target, DelayCompensation::Off);
                        assert!(both.is_err() || alone.is_ok());
                    }
                }
            }
        }
        // 2^32 clocks per bit are too many to say how wrong the closest is
        assert_eq!(
            calculator(u32::MAX, 0, 0).nominal(target(1, 800)),
            Err(CalculationError {
                phase: BitPhase::Nominal,
                reason: CalculationErrorReason::BitRateOutOfTolerance {
                    closest: Ppm::new(i32::MAX)
                },
            })
        );
    }

    /// No timing samples at 1 ‰, and any bit rate is accepted: nothing ends a search early. The compiler refuses a
    /// `const` that takes too many steps (lint `long_running_const_eval`).
    #[test]
    fn compile_time_worst_case() {
        const CALCULATOR: BitTimingCalculator = calculator(160_000_000, u32::MAX, 0);
        const TARGET: BitTimingTarget = target(1_000, 1);
        const ALONE: Result<Calculated<NominalBitTiming>, CalculationError> =
            CALCULATOR.nominal(TARGET);
        const BOTH: Result<FdBitTiming, CalculationError> =
            CALCULATOR.fd(TARGET, TARGET, DelayCompensation::Off);
        // 3 of 131 quanta: 22.9 ‰
        let error = CalculationError {
            phase: BitPhase::Nominal,
            reason: CalculationErrorReason::SamplePointOutOfTolerance {
                closest: Permille::new(22),
            },
        };
        assert_eq!(ALONE, Err(error));
        assert_eq!(BOTH, Err(error));
    }

    /// The registers of a set made at compile time.
    #[test]
    fn compile_time_set() {
        const SET: FdBitTiming = match calculator(80_000_000, 0, 0).fd(
            target(500_000, 800),
            target(2_000_000, 800),
            DelayCompensation::AtSamplePoint,
        ) {
            Ok(set) => set,
            Err(_) => panic!(),
        };
        // NSJW 31, NBRP 0, NTSEG1 126, NTSEG2 31
        assert_eq!(SET.nominal.timing.nbtp().0, 0x3E00_7E1F);
        // TDC, DBRP 0, DTSEG1 30, DTSEG2 7, DSJW 7
        assert_eq!(SET.data.timing.dbtp().0, 0x0080_1E77);
        assert_eq!(SET.data.timing.tdc().unwrap().offset(), 32);
    }
}
