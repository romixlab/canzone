// Known CAN FD frames on the second bus of the two boards: one wire, pulled up, both TX open drain.
//
// 500 kbit/s and 2 Mbit/s from a kernel clock of 64 MHz. One board sends, the other acknowledges and checks the data.

use canzone::config::FrameTransmissionConfig;
use canzone::pac::message_ram::{Esi, FrameFormat};
use canzone::{
    ConfigMode, DataBitTiming, FdCan, Id, NominalBitTiming, RxFifo, StandardId,
    TransceiverDelayCompensation, TxFrameHeader,
};
use embassy_time::{Duration, Instant, block_for};

/// How long a run lasts.
const RUN: Duration = Duration::from_secs(40);
/// Data bytes of the frames, one after another: CRC-17 up to 16, CRC-21 above.
const LENGTHS: [usize; 8] = [0, 1, 8, 12, 16, 20, 32, 64];

/// How long the numbered frames go on, for an error injector on the wire.
const NUMBERED_RUN: Duration = Duration::from_secs(300);
/// The identifier of the numbered frames.
const NUMBERED_ID: u16 = 0x123;
/// Data bytes of the numbered frames: the number, little endian, then the pattern.
const NUMBERED_LEN: usize = 16;

/// Data byte `i` is the low byte of the frame's number plus `i`.
fn pattern(number: u32) -> [u8; 64] {
    core::array::from_fn(|i| number.to_le_bytes()[0].wrapping_add(i as u8))
}

fn configure(can: &mut FdCan<ConfigMode>) {
    // 128 quanta a bit, sampled at 84 %
    can.set_nominal_bit_timing(defmt::unwrap!(NominalBitTiming::new(1, 106, 21, 21)));
    // 32 quanta a bit, sampled at 75 %
    let data = defmt::unwrap!(DataBitTiming::new(1, 23, 8, 8));
    let delay = defmt::unwrap!(TransceiverDelayCompensation::at_sample_point(&data));
    can.set_data_bit_timing(defmt::unwrap!(data.with_tdc(delay)));
    can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
}

/// Sends a frame every 5 ms: identifier 0x100 plus the index of its length, without and with the bit rate switch.
pub fn send(mut can: FdCan<ConfigMode>) {
    configure(&mut can);
    let mut can = defmt::unwrap!(can.into_normal().map_err(|(e, _)| e));
    let end = Instant::now() + RUN;
    let (mut number, mut refused) = (0_u32, 0_u32);
    while Instant::now() < end {
        let at = number as usize;
        let length = LENGTHS[at % LENGTHS.len()];
        let header = TxFrameHeader {
            frame_format: FrameFormat::FD,
            id: Id::Standard(defmt::unwrap!(StandardId::new(
                0x100 + (at % LENGTHS.len()) as u16
            ))),
            bit_rate_switching: at / LENGTHS.len() % 4 != 3,
            error_state: Esi::EsiDependsOnErrorPassive,
            remote: false,
            marker: None,
        };
        if can.transmit(header, &pattern(number)[..length]).is_ok() {
            number += 1;
        } else {
            refused += 1;
        }
        block_for(Duration::from_millis(5));
    }
    defmt::info!(
        "sent {} refused {} {} {}",
        number,
        refused,
        can.protocol_status(),
        can.error_counters()
    );
}

/// Acknowledges the frames and checks their data.
pub fn listen(mut can: FdCan<ConfigMode>) {
    configure(&mut can);
    let mut can = defmt::unwrap!(can.into_normal().map_err(|(e, _)| e));
    let end = Instant::now() + RUN + Duration::from_secs(15);
    let (mut good, mut wrong) = (0_u32, 0_u32);
    let mut data = [0; 64];
    while Instant::now() < end {
        let Some((header, _)) = defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut data)) else {
            continue;
        };
        let data = &data[..usize::from(header.len)];
        let counts = data
            .windows(2)
            .all(|pair| pair[1] == pair[0].wrapping_add(1));
        if counts { good += 1 } else { wrong += 1 }
    }
    defmt::info!(
        "good {} wrong {} {} {}",
        good,
        wrong,
        can.protocol_status(),
        can.error_counters()
    );
}

/// Data of the frame `number`.
fn numbered(number: u32) -> [u8; NUMBERED_LEN] {
    let mut data = [0; NUMBERED_LEN];
    data.copy_from_slice(&pattern(number)[..NUMBERED_LEN]);
    data[..4].copy_from_slice(&number.to_le_bytes());
    data
}

/// Logs the bus errors since the last call, with the number of the frame they are near to. Reading clears them in the
/// controller. Returns how many errors were counted.
fn log_errors<M>(can: &mut FdCan<M>, near: u32) -> u32 {
    use canzone::LastErrorCode::{NoChange, NoError};
    let errors = can.error_counters();
    let status = can.protocol_status();
    let is_quiet = matches!(status.last_error, NoError | NoChange)
        && matches!(status.data_last_error, NoError | NoChange);
    if errors.error_logging > 0 || !is_quiet {
        defmt::info!(
            "error near {}: logged {} TEC {} REC {} last {} data {}",
            near,
            errors.error_logging,
            errors.transmit,
            errors.receive,
            status.last_error,
            status.data_last_error
        );
    }
    u32::from(errors.error_logging)
}

/// Sends a numbered frame every 5 ms with the bit rate switch, and logs each bus error.
pub fn send_numbered(mut can: FdCan<ConfigMode>) {
    configure(&mut can);
    let mut can = defmt::unwrap!(can.into_normal().map_err(|(e, _)| e));
    let header = TxFrameHeader {
        frame_format: FrameFormat::FD,
        id: Id::Standard(defmt::unwrap!(StandardId::new(NUMBERED_ID))),
        bit_rate_switching: true,
        error_state: Esi::EsiDependsOnErrorPassive,
        remote: false,
        marker: None,
    };
    let start = Instant::now();
    let (mut number, mut refused, mut errors) = (0_u32, 0_u32, 0_u32);
    let mut next = start;
    while start.elapsed() < NUMBERED_RUN {
        if Instant::now() >= next {
            next += Duration::from_millis(5);
            if can.transmit(header, &numbered(number)).is_ok() {
                number += 1;
            } else {
                refused += 1;
            }
        }
        errors += log_errors(&mut can, number);
    }
    block_for(Duration::from_millis(50));
    errors += log_errors(&mut can, number);
    defmt::info!(
        "sent {} refused {} errors {} {}",
        number,
        refused,
        errors,
        can.error_counters()
    );
}

/// Acknowledges the numbered frames and logs each one that comes twice, each hole and each bus error.
pub fn listen_numbered(mut can: FdCan<ConfigMode>) {
    configure(&mut can);
    let mut can = defmt::unwrap!(can.into_normal().map_err(|(e, _)| e));
    let start = Instant::now();
    let (mut got, mut twice, mut missing, mut wrong, mut errors) =
        (0_u32, 0_u32, 0_u32, 0_u32, 0_u32);
    let mut expected = None;
    let mut data = [0; 64];
    while start.elapsed() < NUMBERED_RUN + Duration::from_secs(20) {
        errors += log_errors(&mut can, expected.unwrap_or(0));
        let Some((header, _)) = defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut data)) else {
            continue;
        };
        let data = &data[..usize::from(header.len)];
        let number = data
            .first_chunk()
            .map_or(0, |bytes| u32::from_le_bytes(*bytes));
        if data != numbered(number) {
            wrong += 1;
            defmt::info!("wrong data {=[u8]:02x}", data);
            continue;
        }
        got += 1;
        let next = expected.unwrap_or(number);
        if number < next {
            twice += 1;
            defmt::info!("again {}", number);
        } else {
            if number > next {
                missing += number - next;
                defmt::info!("hole {} to {}", next, number - 1);
            }
            expected = Some(number + 1);
        }
    }
    defmt::info!(
        "got {} twice {} missing {} wrong {} errors {} {}",
        got,
        twice,
        missing,
        wrong,
        errors,
        can.error_counters()
    );
}
