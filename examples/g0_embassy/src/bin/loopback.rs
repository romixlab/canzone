//! Internal loopback smoke test: FDCAN1 sends frames and reads them back from RX FIFO0. Needs only the board and a
//! probe, internal loopback doesn't drive the TX pin.
#![no_std]
#![no_main]

use canzone::{ExtendedId, FdCanInstance, FdCanInstances, Id, RxFifo, StandardId, TxFrameHeader};
use defmt::{error, info, unwrap};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use {defmt_rtt as _, panic_probe as _};

/// Much longer than a frame of 64 bytes, about 0.35 ms.
const FRAME_TIMEOUT: Duration = Duration::from_millis(10);

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let (mut led, _pins) = g0_embassy::init();
    info!("loopback, wiring: none");
    let mut instances = unwrap!(FdCanInstances::new());
    let can = g0_embassy::configure(&mut instances, FdCanInstance::FdCan1);
    let mut can = unwrap!(can.into_internal_loopback());

    let ids = [
        Id::Standard(StandardId::ZERO),
        Id::Standard(unwrap!(StandardId::new(0x125))),
        Id::Standard(StandardId::MAX),
        Id::Extended(ExtendedId::ZERO),
        Id::Extended(unwrap!(ExtendedId::new(0x1234_5678))),
        Id::Extended(ExtendedId::MAX),
    ];
    let mut passed = 0;
    let mut failed = 0;
    for (n, id) in ids.into_iter().enumerate() {
        for len in [0_usize, 1, 3, 8, 12, 64] {
            let data: [u8; 64] = core::array::from_fn(|i| (n * 16 + i) as u8 ^ len as u8);
            let header = if len > 8 {
                TxFrameHeader::fd_brs(id)
            } else {
                TxFrameHeader::classic(id)
            };
            unwrap!(can.transmit(header, &data[..len]));

            let mut buf = [0; 64];
            let deadline = Instant::now() + FRAME_TIMEOUT;
            let received = loop {
                if let Some(received) = unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut buf)) {
                    break Some(received);
                }
                if Instant::now() > deadline {
                    break None;
                }
                Timer::after_micros(50).await;
            };
            match received {
                Some((h, copied))
                    if h.id == id
                        && copied == len
                        && h.bit_rate_switching == (len > 8)
                        && buf[..len] == data[..len] =>
                {
                    passed += 1;
                }
                Some((h, copied)) => {
                    error!(
                        "mismatch: sent {} {=[u8]:x}, got {} {=[u8]:x}",
                        id,
                        &data[..len],
                        h,
                        &buf[..copied]
                    );
                    failed += 1;
                }
                None => {
                    error!("timeout: {} len {}", id, len);
                    failed += 1;
                }
            }
        }
    }
    if can.take_rx_fifo_message_lost(RxFifo::Fifo0) {
        error!("RX FIFO0 lost a frame");
        failed += 1;
    }
    if failed == 0 {
        info!("loopback PASS: {} frames", passed);
        led.set_high();
    } else {
        error!("loopback FAIL: {} passed, {} failed", passed, failed);
    }
    loop {
        Timer::after_secs(1).await;
    }
}
