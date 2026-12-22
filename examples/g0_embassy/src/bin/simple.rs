//! One node on a CAN bus: FDCAN1 sends a frame every 10 ms for 10 s, counts what it receives, and comes back from
//! bus-off on its own. The bit rates are 1 Mbit/s and 2 Mbit/s. Another node must be there to acknowledge the frames, one
//! that knows CAN FD.
#![no_std]
#![no_main]

use canzone::{
    Error, ErrorState, FdCanInstance, FdCanInstances, Id, InterruptLine, RxFifo, StandardId,
    TxFrameHeader,
};
use cortex_m::peripheral::NVIC;
use defmt::{error, info, unwrap, warn};
use embassy_executor::Spawner;
use embassy_stm32::interrupt;
use embassy_time::{Duration, Ticker, Timer};
use {defmt_rtt as _, panic_probe as _};

/// Frames to send, one per [PERIOD].
const FRAMES: u32 = 1000;
const PERIOD: Duration = Duration::from_millis(10);

/// Frames between two looks at the bus state, and changes of the LED.
const REPORT_INTERVAL: u32 = 50;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let (mut led, pins) = g0_embassy::init();
    info!("simple, wiring: {}", g0_embassy::BUS_WIRING);
    let mut instances = unwrap!(FdCanInstances::new());
    let mut can = g0_embassy::configure(&mut instances, FdCanInstance::FdCan1);
    // Needs the interrupt handlers below: the driver restarts the node from bus-off on its own.
    can.set_automatic_bus_off_recovery(true);
    pins.connect_bus();
    let mut can = unwrap!(can.into_normal());
    // SAFETY: the handlers only call `on_interrupt`, and nothing here relies on them being masked.
    unsafe {
        NVIC::unmask(embassy_stm32::pac::Interrupt::TIM16_FDCAN_IT0);
        NVIC::unmask(embassy_stm32::pac::Interrupt::TIM17_FDCAN_IT1);
    }

    let header = TxFrameHeader::fd_brs(Id::Standard(unwrap!(StandardId::new(0x123))));
    let mut queued = 0;
    let mut received = 0;
    let mut ticker = Ticker::every(PERIOD);
    for n in 0..FRAMES {
        match can.transmit(header, &n.to_be_bytes()) {
            Ok(_) => queued += 1,
            // Nobody acknowledged the last three frames, the controller keeps sending them.
            Err(Error::TxQueueFull) => {}
            Err(error) => error!("transmit: {}", error),
        }
        let mut data = [0; 64];
        while unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut data)).is_some() {
            received += 1;
        }
        if n % REPORT_INTERVAL == 0 {
            led.toggle();
            let status = can.protocol_status();
            if status.last_error.is_error() || status.error_state() != ErrorState::Active {
                warn!("{} {}", status, can.error_counters());
            }
        }
        ticker.next().await;
    }
    // the last frames
    Timer::after_millis(100).await;

    let lost = can.take_rx_fifo_message_lost(RxFifo::Fifo0);
    if queued == FRAMES && can.is_idle() {
        info!(
            "simple PASS: {} frames sent and acknowledged, {} received, RX FIFO overrun: {}",
            queued, received, lost
        );
        led.set_high();
    } else {
        error!(
            "simple FAIL: {} of {} frames queued, all sent: {}, {} received; {} {}",
            queued,
            FRAMES,
            can.is_idle(),
            received,
            can.protocol_status(),
            can.error_counters()
        );
        led.set_low();
    }
    loop {
        Timer::after_secs(1).await;
    }
}

#[interrupt]
fn TIM16_FDCAN_IT0() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line0);
}

#[interrupt]
fn TIM17_FDCAN_IT1() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line1);
}
