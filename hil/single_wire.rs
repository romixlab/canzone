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

/// Takes the node off the bus. It would go on to acknowledge after the test, and a board alone would look answered.
fn leave<M: canzone::Operating>(can: FdCan<M>) {
    defmt::unwrap!(can.into_config_mode().map_err(|(e, _)| e));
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
    leave(can);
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
    leave(can);
}

/// Data of the frame `number`.
fn numbered(number: u32) -> [u8; NUMBERED_LEN] {
    let mut data = [0; NUMBERED_LEN];
    data.copy_from_slice(&pattern(number)[..NUMBERED_LEN]);
    data[..4].copy_from_slice(&number.to_le_bytes());
    data
}

fn numbered_header() -> TxFrameHeader {
    TxFrameHeader {
        frame_format: FrameFormat::FD,
        id: Id::Standard(defmt::unwrap!(StandardId::new(NUMBERED_ID))),
        bit_rate_switching: true,
        error_state: Esi::EsiDependsOnErrorPassive,
        remote: false,
        marker: None,
    }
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
    let header = numbered_header();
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
    leave(can);
}

/// The numbered frames of one identifier, as they were received.
struct Sequence {
    id: u16,
    expected: Option<u32>,
    got: u32,
    twice: u32,
    missing: u32,
    wrong: u32,
}

impl Sequence {
    fn new(id: u16) -> Self {
        Self {
            id,
            expected: None,
            got: 0,
            twice: 0,
            missing: 0,
            wrong: 0,
        }
    }

    /// Counts a frame, and logs one that comes twice, a hole or wrong data.
    fn take(&mut self, data: &[u8]) {
        let number = data
            .first_chunk()
            .map_or(0, |bytes| u32::from_le_bytes(*bytes));
        if data != numbered(number) {
            self.wrong += 1;
            defmt::info!("{:03x} wrong data {=[u8]:02x}", self.id, data);
            return;
        }
        self.got += 1;
        let next = self.expected.unwrap_or(number);
        if number < next {
            self.twice += 1;
            defmt::info!("{:03x} again {}", self.id, number);
            return;
        }
        if number > next {
            self.missing += number - next;
            defmt::info!("{:03x} hole {} to {}", self.id, next, number - 1);
        }
        self.expected = Some(number + 1);
    }
}

/// What came in: one sequence for each sender, and the frames of other identifiers.
struct Received {
    sequences: [Sequence; 3],
    others: u32,
}

impl Received {
    fn new() -> Self {
        Self {
            sequences: [NUMBERED_ID - 1, NUMBERED_ID, NUMBERED_ID + 1].map(Sequence::new),
            others: 0,
        }
    }

    /// Takes the next frame, if there is one.
    fn poll<M: canzone::fdcan::Receive>(&mut self, can: &mut FdCan<M>) {
        let mut data = [0; 64];
        let Some((header, _)) = defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut data)) else {
            return;
        };
        let sequence = self
            .sequences
            .iter_mut()
            .find(|one| StandardId::new(one.id).map(Id::Standard) == Some(header.id));
        match sequence {
            Some(sequence) => sequence.take(&data[..usize::from(header.len)]),
            None => self.others += 1,
        }
    }

    /// The number of the next frame of any sender, to place an error.
    fn near(&self) -> u32 {
        self.sequences
            .iter()
            .filter_map(|one| one.expected)
            .max()
            .unwrap_or(0)
    }

    fn log(&self) {
        for one in &self.sequences {
            defmt::info!(
                "{:03x} got {} twice {} missing {} wrong {}",
                one.id,
                one.got,
                one.twice,
                one.missing,
                one.wrong
            );
        }
        defmt::info!("other identifiers {}", self.others);
    }
}

/// Acknowledges the numbered frames of up to three senders and checks each sequence. Logs each bus error.
pub fn listen_numbered(mut can: FdCan<ConfigMode>) {
    configure(&mut can);
    let mut can = defmt::unwrap!(can.into_normal().map_err(|(e, _)| e));
    let start = Instant::now();
    let (mut received, mut errors) = (Received::new(), 0_u32);
    while start.elapsed() < NUMBERED_RUN + Duration::from_secs(20) {
        errors += log_errors(&mut can, received.near());
        received.poll(&mut can);
    }
    received.log();
    defmt::info!("errors {} {}", errors, can.error_counters());
    leave(can);
}

/// Sends numbered frames as fast as the bus takes them, against another sender, and checks what that one sends.
pub fn send_against(mut can: FdCan<ConfigMode>) {
    configure(&mut can);
    let mut can = defmt::unwrap!(can.into_normal().map_err(|(e, _)| e));
    let header = numbered_header();
    let start = Instant::now();
    let (mut received, mut number, mut errors) = (Received::new(), 0_u32, 0_u32);
    while start.elapsed() < NUMBERED_RUN {
        if can.transmit(header, &numbered(number)).is_ok() {
            number += 1;
        }
        errors += log_errors(&mut can, number);
        received.poll(&mut can);
    }
    // the frames that still wait, and the last ones of the other sender
    let end = Instant::now() + Duration::from_millis(500);
    while Instant::now() < end {
        received.poll(&mut can);
    }
    errors += log_errors(&mut can, number);
    received.log();
    defmt::info!("sent {} errors {} {}", number, errors, can.error_counters());
    leave(can);
}
