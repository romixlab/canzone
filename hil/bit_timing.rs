//! Bit timing checks on one instance in internal loopback (FEATURES.md T3, T4), included by the `bit_timing` test of
//! each board. The board has a TX FIFO and an RX FIFO0 for two frames of 64 bytes, and timestamps from TIM3 at 1 MHz.

use canzone::bit_timing::{Hz, Permille, Ppm};
use canzone::config::FrameTransmissionConfig;
use canzone::{
    BitRate, BitTimingCalculator, BitTimingTarget, BitTimingTolerance, ConfigMode,
    DelayCompensation, FdBitTiming, FdCan, Id, RxFifo, StandardId, TxFrameHeader,
};
use embassy_time::{Duration, Instant};

/// Longer than two frames of 64 bytes at 125 kbit/s, 9.3 ms.
const TIMEOUT: Duration = Duration::from_millis(20);

/// Bits of the frame of [frame_time] from the start of the frame to the next one, all at the nominal rate: 17 up to
/// and with BRS, ESI, 4 of DLC, 512 of data, 4 of stuff count, 21 of CRC, 7 fixed stuff bits, 3 of CRC and ACK
/// delimiters and ACK, 7 of end of frame and 3 of intermission. The ID and the data need no dynamic stuff bits.
const FRAME_BITS: u32 = 579;

/// Bits of that frame at the data rate, with bit rate switching: ESI to CRC, and one split over BRS and the CRC
/// delimiter.
const DATA_BITS: u32 = 550;

/// Exact rates, the sample points close to 80 %. Fails to compile when the clock can't make the rates.
pub const fn timing(kernel_clock_hz: u32, nominal: u32, data: u32) -> FdBitTiming {
    let calculator = BitTimingCalculator::new(
        Hz::new(kernel_clock_hz),
        BitTimingTolerance {
            bit_rate: Ppm::new(0),
            sample_point: Permille::new(50),
        },
    );
    let sample_point = Permille::new(800);
    match calculator.fd(
        BitTimingTarget::new(BitRate::new(nominal), sample_point),
        BitTimingTarget::new(BitRate::new(data), sample_point),
        DelayCompensation::AtSamplePoint,
    ) {
        Ok(timing) => timing,
        Err(_) => panic!("the kernel clock can't make these bit rates"),
    }
}

/// Sends two equal frames back to back and returns the microseconds between their starts, and the controller for the
/// next timing.
fn frame_time(
    mut can: FdCan<ConfigMode>,
    timing: &FdBitTiming,
    bit_rate_switching: bool,
) -> (FdCan<ConfigMode>, u32) {
    can.set_nominal_bit_timing(timing.nominal.timing);
    can.set_data_bit_timing(timing.data.timing);
    can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
    let mut can = defmt::unwrap!(can.into_internal_loopback());

    let header = TxFrameHeader {
        bit_rate_switching,
        ..TxFrameHeader::fd_brs(Id::Standard(defmt::unwrap!(StandardId::new(0x123))))
    };
    let data = [0x55; 64];
    for _ in 0..2 {
        defmt::unwrap!(can.transmit(header, &data));
    }
    let mut starts = [0; 2];
    let deadline = Instant::now() + TIMEOUT;
    for start in &mut starts {
        let mut received = [0; 64];
        let frame = loop {
            if let Some((frame, _)) =
                defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut received))
            {
                break frame;
            }
            defmt::assert!(Instant::now() < deadline, "no frame");
        };
        defmt::assert_eq!(frame.bit_rate_switching, bit_rate_switching);
        defmt::assert_eq!(received, data);
        *start = frame.timestamp;
    }
    let errors = can.error_counters();
    defmt::assert_eq!((errors.transmit, errors.receive), (0, 0));
    let took = u32::from(starts[1].wrapping_sub(starts[0]));
    (defmt::unwrap!(can.into_config_mode()), took)
}

/// A frame at each nominal rate takes as long as its bits. `timings` are of (bit/s, timing).
pub fn nominal_rates(mut can: FdCan<ConfigMode>, timings: &[(u32, FdBitTiming)]) {
    for (bit_rate, timing) in timings {
        let took;
        (can, took) = frame_time(can, timing, false);
        let expected = FRAME_BITS * 1000 / (bit_rate / 1000);
        defmt::info!("{} bit/s: {} us, expected {}", bit_rate, took, expected);
        // the rates are exact; 2 us for the resolution of the stamps, 0.5 % for the two clocks
        defmt::assert!(took.abs_diff(expected) <= 2 + expected / 200);
    }
}

/// Bit rate switching saves the time the data phase bits are shorter by, at each data rate.
pub fn data_rates(mut can: FdCan<ConfigMode>, nominal: u32, timings: &[(u32, FdBitTiming)]) {
    for (bit_rate, timing) in timings {
        let (slow, fast);
        (can, slow) = frame_time(can, timing, false);
        (can, fast) = frame_time(can, timing, true);
        let expected = DATA_BITS * 1000 / (nominal / 1000) - DATA_BITS * 1000 / (bit_rate / 1000);
        let saved = slow.saturating_sub(fast);
        defmt::info!("{} bit/s: {} us, expected {}", bit_rate, saved, expected);
        // the switched bits split at the sample points, and each time is of two stamps of 1 us
        defmt::assert!(saved.abs_diff(expected) <= 5);
    }
}
