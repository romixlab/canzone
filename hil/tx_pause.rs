//! Measures what the transmit pause (CCCR.TXP) does for the other nodes of a bus (FEATURES.md X7), included by the
//! `tx_pause_bus` test of each board.
//!
//! One board sends frames with a low identifier without a gap. The other one has a frame with a high identifier every
//! 2 ms and loses the arbitration, unless the first one pauses.

use canzone::config::FrameTransmissionConfig;
use canzone::{
    ConfigMode, DataBitTiming, Error, FdCan, Id, NominalBitTiming, RxFifo, StandardId,
    TxFrameHeader, TxOutcome,
};
use embassy_time::{Duration, Instant, block_for};

const FLOOD_ID: u16 = 0x100;
const WAITING_ID: u16 = 0x700;
const FLOOD: Duration = Duration::from_secs(3);
const FIRST_FRAME_TIMEOUT: Duration = Duration::from_secs(40);
const MEASURED: Duration = Duration::from_secs(2);
const PERIOD: Duration = Duration::from_millis(2);
/// How long the flooding board stays on the bus afterwards, to acknowledge the frame that still waits.
const STAY: Duration = Duration::from_secs(1);
const SILENCE: Duration = Duration::from_millis(100);

fn configure(can: &mut FdCan<ConfigMode>) {
    // 1 Mbit/s and 2 Mbit/s from 64 MHz
    can.set_nominal_bit_timing(defmt::unwrap!(NominalBitTiming::new(1, 52, 11, 11)));
    can.set_data_bit_timing(defmt::unwrap!(DataBitTiming::new(1, 25, 6, 6)));
    can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
}

fn id(raw: u16) -> Id {
    Id::Standard(defmt::unwrap!(StandardId::new(raw)))
}

/// Sends full frames without a gap.
pub fn flood(can: FdCan<ConfigMode>, pause: bool) {
    let mut can = can;
    configure(&mut can);
    can.set_transmit_pause(pause);
    let mut can = defmt::unwrap!(can.into_normal().map_err(|(e, _)| e));
    let mut buf = [0u8; 64];
    let (mut sent, mut received) = (0u32, 0u32);
    let start = Instant::now();
    while start.elapsed() < FLOOD {
        match can.transmit(TxFrameHeader::fd_brs(id(FLOOD_ID)), &[0x55; 64]) {
            Ok(_) => sent += 1,
            Err(Error::TxQueueFull) => {}
            Err(e) => defmt::panic!("{}", e),
        }
        while defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut buf)).is_some() {
            received += 1;
        }
    }
    defmt::info!(
        "pause {}: {} frames sent in {} ms, {} received",
        pause,
        sent,
        FLOOD.as_millis(),
        received
    );
    block_for(STAY);
}

/// Has a frame to send every 2 ms and measures how long each one waits.
pub fn wait_for_turns(can: FdCan<ConfigMode>) {
    let mut can = can;
    configure(&mut can);
    let mut can = defmt::unwrap!(can.into_normal().map_err(|(e, _)| e));
    defmt::info!("RX READY");
    let mut buf = [0u8; 64];
    let mut drain = |can: &mut FdCan<_>| {
        let mut is_flooded = false;
        while let Some((header, _)) = defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut buf)) {
            is_flooded |= header.id == id(FLOOD_ID);
        }
        is_flooded
    };
    let deadline = Instant::now() + FIRST_FRAME_TIMEOUT;
    while !drain(&mut can) {
        defmt::assert!(Instant::now() < deadline, "no frame came");
    }
    let start = Instant::now();
    let (mut turns, mut total, mut longest) =
        (0u32, Duration::from_ticks(0), Duration::from_ticks(0));
    while start.elapsed() < MEASURED {
        let asked = Instant::now();
        let request = defmt::unwrap!(can.transmit(TxFrameHeader::classic(id(WAITING_ID)), &[0; 8]));
        while defmt::unwrap!(request.outcome()) != Some(TxOutcome::Sent) {
            defmt::assert!(asked.elapsed() < FLOOD + STAY, "the frame was never sent");
            drain(&mut can);
        }
        let waited = asked.elapsed();
        turns += 1;
        total += waited;
        longest = longest.max(waited);
        while asked.elapsed() < PERIOD {
            drain(&mut can);
        }
    }
    let took = start.elapsed();
    // acknowledges the rest of the flood
    let mut last = Instant::now();
    while last.elapsed() < SILENCE {
        if drain(&mut can) {
            last = Instant::now();
        }
    }
    defmt::info!(
        "{} frames in {} ms, waited {} us on average, {} us at most",
        turns,
        took.as_millis(),
        total.as_micros() / u64::from(turns.max(1)),
        longest.as_micros()
    );
}
