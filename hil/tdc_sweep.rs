//! Sweep of the transceiver delay compensation offset on a real bus (FEATURES.md T2), included by the `tdc_bus` test of
//! each board.
//!
//! The sender samples its own bits at the measured loop delay plus the offset (TDCO). With each offset it sends frames
//! with bit rate switching, once each, and counts the ones that end in an error. The offsets without an error are one
//! data bit wide at most; the usual offset, the data phase sample point, should be far from both ends of them.

use canzone::config::FrameTransmissionConfig;
use canzone::fdcan::NormalOperationMode;
use canzone::{
    ConfigMode, DataBitTiming, FdCan, Id, NominalBitTiming, RxFifo, StandardId,
    TransceiverDelayCompensation, TxFrameHeader, TxOutcome,
};
use embassy_time::{Duration, Instant, block_for};

/// The kernel clock of both boards.
pub const KERNEL_CLOCK_HZ: u32 = 64_000_000;
const OFFSETS: usize = 128;
const SWEEP_ID: u16 = 0x123;
/// Classic frames that bring the error counter back to 0.
const RECOVERY_ID: u16 = 0x124;
const FRAMES_PER_OFFSET: u32 = 100;
/// Each error adds 8 to the transmit error counter: 4 stay far from error passive.
const ERRORS_MAX: u32 = 4;
const FRAME_TIMEOUT: Duration = Duration::from_millis(5);
const FIRST_FRAME_TIMEOUT: Duration = Duration::from_secs(40);
const SILENCE: Duration = Duration::from_secs(2);

/// A data bit rate, with one kernel clock period per time quantum.
#[derive(Clone, Copy)]
pub struct Rate {
    pub mbit: u32,
    pub seg1: u8,
    pub seg2: u8,
}

pub const RATES: [Rate; 3] = [
    Rate {
        mbit: 2,
        seg1: 25,
        seg2: 6,
    },
    Rate {
        mbit: 4,
        seg1: 12,
        seg2: 3,
    },
    Rate {
        mbit: 8,
        seg1: 5,
        seg2: 2,
    },
];

impl Rate {
    fn timing(self) -> DataBitTiming {
        let quanta = 1 + u32::from(self.seg1) + u32::from(self.seg2);
        defmt::assert_eq!(quanta * self.mbit * 1_000_000, KERNEL_CLOCK_HZ, "bit rate");
        defmt::unwrap!(DataBitTiming::new(1, self.seg1, self.seg2, self.seg2))
    }

    /// The offset of the data phase sample point.
    fn usual_offset(self) -> u8 {
        1 + self.seg1
    }
}

fn configure(can: &mut FdCan<ConfigMode>, data: DataBitTiming) {
    // 1 Mbit/s, sample point at 83 %
    can.set_nominal_bit_timing(defmt::unwrap!(NominalBitTiming::new(1, 52, 11, 11)));
    can.set_data_bit_timing(data);
    can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
}

fn id(raw: u16) -> Id {
    Id::Standard(defmt::unwrap!(StandardId::new(raw)))
}

/// Sends one frame, once. Returns whether it was sent without an error.
fn send(can: &mut FdCan<NormalOperationMode>, header: TxFrameHeader, data: &[u8]) -> bool {
    let request = defmt::unwrap!(can.transmit(header, data));
    let deadline = Instant::now() + FRAME_TIMEOUT;
    loop {
        if let Some(outcome) = defmt::unwrap!(request.outcome()) {
            return outcome == TxOutcome::Sent;
        }
        if Instant::now() >= deadline {
            defmt::panic!(
                "a frame never ended: {} {} flags {}",
                can.protocol_status(),
                can.error_counters(),
                can.interrupt_flags()
            );
        }
    }
}

/// What the frames of one offset gave.
#[derive(Clone, Copy, Default)]
struct Tried {
    sent: u32,
    errors: u32,
    /// The lowest and highest position of the secondary sample point (TDCV) after the start of a bit.
    points: Option<(u8, u8)>,
}

fn try_timing(can: FdCan<ConfigMode>, data: DataBitTiming) -> (FdCan<ConfigMode>, Tried) {
    let mut can = can;
    configure(&mut can, data);
    can.set_automatic_retransmit(false);
    let mut can = defmt::unwrap!(can.into_normal().map_err(|(e, _)| e));
    // an edge at every bit, then long runs without one
    let data: [u8; 64] = core::array::from_fn(|i| match i {
        0..32 => 0x55,
        _ if i % 2 == 0 => 0x00,
        _ => 0xFF,
    });
    let mut tried = Tried::default();
    while tried.sent < FRAMES_PER_OFFSET && tried.errors < ERRORS_MAX {
        if send(&mut can, TxFrameHeader::fd_brs(id(SWEEP_ID)), &data) {
            tried.sent += 1;
        } else {
            tried.errors += 1;
            // the error frame ends
            block_for(Duration::from_micros(100));
        }
        let point = can.protocol_status().tdc_value;
        let (low, high) = tried.points.unwrap_or((point, point));
        tried.points = Some((low.min(point), high.max(point)));
    }
    // each frame without an error takes 1 off the counter
    for _ in 0..u8::MAX {
        if can.error_counters().transmit == 0 {
            break;
        }
        send(&mut can, TxFrameHeader::classic(id(RECOVERY_ID)), &[]);
    }
    let can = defmt::unwrap!(can.into_config_mode().map_err(|(e, _)| e));
    (can, tried)
}

/// Tries every offset and prints which ones work. Fails when the usual one doesn't.
pub fn sweep(can: FdCan<ConfigMode>, rate: Rate) {
    let mut can = can;
    let timing = rate.timing();
    let tried;
    (can, tried) = try_timing(can, timing);
    defmt::info!(
        "{} Mbit/s without compensation: {} sent, {} errors",
        rate.mbit,
        tried.sent,
        tried.errors
    );
    let mut all = [Tried::default(); OFFSETS];
    for (offset, slot) in (0u8..).zip(all.iter_mut()) {
        let tdc = defmt::unwrap!(TransceiverDelayCompensation::new(offset, 0));
        (can, *slot) = try_timing(can, defmt::unwrap!(timing.with_tdc(tdc)));
    }
    let mut start = None;
    for offset in 0..=OFFSETS {
        let works = all.get(offset).is_some_and(|tried| tried.errors == 0);
        match (start, works) {
            (None, true) => start = Some(offset),
            (Some(first), false) => {
                defmt::info!(
                    "{} Mbit/s: offsets {} to {} work",
                    rate.mbit,
                    first,
                    offset - 1
                );
                start = None;
            }
            _ => {}
        }
    }
    let usual = rate.usual_offset();
    let tried = all[usize::from(usual)];
    let (low, high) = defmt::unwrap!(tried.points);
    defmt::info!(
        "{} Mbit/s: usual offset {}, {} errors, measured delay {} to {} of {} ns",
        rate.mbit,
        usual,
        tried.errors,
        low.saturating_sub(usual),
        high.saturating_sub(usual),
        1_000_000_000 / KERNEL_CLOCK_HZ
    );
    defmt::assert_eq!(tried.errors, 0, "the usual offset fails");
}

/// Acknowledges the frames of the other board until it has been silent for a while.
pub fn listen(can: FdCan<ConfigMode>, rate: Rate) {
    let mut can = can;
    configure(&mut can, rate.timing());
    let mut can = defmt::unwrap!(can.into_normal().map_err(|(e, _)| e));
    defmt::info!("RX READY");
    let mut buf = [0u8; 64];
    let mut received = 0u32;
    let mut deadline = Instant::now() + FIRST_FRAME_TIMEOUT;
    while Instant::now() < deadline {
        while let Some((header, _)) = defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut buf)) {
            // the other board may still run its firmware, which sends too
            if header.id != id(SWEEP_ID) && header.id != id(RECOVERY_ID) {
                continue;
            }
            received += 1;
            deadline = Instant::now() + SILENCE;
        }
    }
    defmt::info!("received {} frames, {}", received, can.error_counters());
    defmt::assert!(received > 0, "no frame came");
}
