//! CAN without transceivers: FDCAN1 and FDCAN2 of the microcontroller are two nodes on one wire with a pull-up, their
//! TX pins only pull it low. See `configure_pins` of canzone for the bit rate limits.
#![no_std]
#![no_main]

use canzone::{
    FdCan, FdCanInstance, FdCanInstances, Id, NormalOperationMode, RxFifo, StandardId,
    TxFrameHeader,
};
use defmt::{error, info, unwrap};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use {defmt_rtt as _, panic_probe as _};

/// Frames in each direction.
const FRAMES: u16 = 1000;

/// Much longer than a frame of 64 bytes, about 0.35 ms.
const FRAME_TIMEOUT: Duration = Duration::from_millis(10);

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let (mut led, pins) = g0_embassy::init();
    info!("single_wire, wiring: {}", g0_embassy::SINGLE_WIRE_WIRING);
    let mut instances = unwrap!(FdCanInstances::new());
    let one = g0_embassy::configure(&mut instances, FdCanInstance::FdCan1);
    let two = g0_embassy::configure(&mut instances, FdCanInstance::FdCan2);
    pins.connect_single_wire();
    let mut one = unwrap!(one.into_normal());
    let mut two = unwrap!(two.into_normal());
    // both take part after 11 recessive bits, 11 µs
    Timer::after_millis(1).await;

    let there = transfer(&mut one, &mut two).await;
    let back = transfer(&mut two, &mut one).await;
    let (errors_1, errors_2) = (one.error_counters(), two.error_counters());
    let clean = errors_1.error_logging == 0 && errors_2.error_logging == 0;
    if there == FRAMES && back == FRAMES && clean {
        info!(
            "single_wire PASS: {} frames there, {} back, no errors",
            there, back
        );
        led.set_high();
    } else {
        error!(
            "single_wire FAIL: {} of {} frames there, {} back; FDCAN1 {} {}, FDCAN2 {} {}",
            there,
            FRAMES,
            back,
            one.protocol_status(),
            errors_1,
            two.protocol_status(),
            errors_2
        );
    }
    loop {
        Timer::after_secs(1).await;
    }
}

/// Sends frames one by one, classic and FD in turn. Returns how many arrived intact before the first that did not.
async fn transfer(
    from: &mut FdCan<NormalOperationMode>,
    to: &mut FdCan<NormalOperationMode>,
) -> u16 {
    for n in 0..FRAMES {
        let id = Id::Standard(unwrap!(StandardId::new(n)));
        let data = [n as u8; 64];
        let (header, len) = if n % 2 == 0 {
            (TxFrameHeader::classic(id), 8)
        } else {
            (TxFrameHeader::fd_brs(id), 64)
        };
        unwrap!(from.transmit(header, &data[..len]));

        let mut buf = [0; 64];
        let deadline = Instant::now() + FRAME_TIMEOUT;
        let received = loop {
            if let Some(received) = unwrap!(to.receive_fifo(RxFifo::Fifo0, &mut buf)) {
                break Some(received);
            }
            if Instant::now() > deadline {
                break None;
            }
            Timer::after_micros(50).await;
        };
        let intact = received
            .is_some_and(|(h, copied)| h.id == id && copied == len && buf[..len] == data[..len]);
        if !intact {
            return n;
        }
    }
    FRAMES
}
