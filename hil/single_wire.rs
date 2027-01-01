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
