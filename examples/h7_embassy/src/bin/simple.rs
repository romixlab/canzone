#![no_std]
#![no_main]

use canzone::{
    DataFieldSize, Error, ErrorState, FdCanInstance, Id, InterruptLine, NominalBitTiming,
    StandardId, TxBufferIdx, TxFrameHeader,
};
use canzone::{
    MessageRamBuilder, MessageRamBuilderError, MessageRamLayout, RamBuilderInitialState,
};
use cortex_m::peripheral::NVIC;
use defmt::*;
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::pac::rcc::vals::{Pllm, Plln, Pllsrc};
use embassy_stm32::rcc::mux::Fdcansel;
use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, HseMode, Pll, PllDiv, SupplyConfig, Sysclk, VoltageScale,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::{Config, interrupt, rcc};
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = Config::default();
    config.rcc.hse = Some(rcc::Hse {
        freq: Hertz::mhz(24),
        mode: HseMode::Bypass,
    });
    config.rcc.pll1 = Some(Pll {
        source: Pllsrc::HSE,
        prediv: Pllm::DIV12,
        mul: Plln::MUL128,
        divp: Some(PllDiv::DIV2),
        divq: Some(PllDiv::DIV4),
        divr: None,
    });
    config.rcc.voltage_scale = VoltageScale::Scale0; // TODO: adjust
    config.rcc.supply_config = SupplyConfig::DirectSMPS;
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV2;
    config.rcc.apb1_pre = APBPrescaler::DIV2;
    config.rcc.mux.fdcansel = Fdcansel::PLL1_Q;
    let p = embassy_stm32::init(config);

    info!("Hello World!");

    let mut led = Output::new(p.PC7, Level::High, Speed::Low);

    // let mut term1_en = Output::new(p.PC13, Level::Low, Speed::Low);
    // term1_en.set_high();
    // Timer::after_millis(50).await;
    // term1_en.set_low();

    canzone::embassy::configure_pins!(tx: p.PB9, rx: p.PB8);

    let (mut can_instances, builder) = unwrap!(canzone::FdCanInstances::new());
    let (layout_fdcan1, _builder, tx_buffers) = unwrap!(layout_fdcan_ram(builder));
    let can = unwrap!(can_instances.take_enabled(canzone::FdCanInstance::FdCan1));

    let mut can = unwrap!(can.into_config_mode());
    can.set_nominal_bit_timing(unwrap!(NominalBitTiming::new(1, 55, 8, 1)));
    debug!("layout: {:#?}", layout_fdcan1);
    unwrap!(can.set_layout(layout_fdcan1));
    // Needs the FDCAN1_IT0/IT1 handlers below: the driver restarts the node from bus-off on its own.
    can.set_automatic_bus_off_recovery(true);

    //let mut can = unwrap!(can.into_internal_loopback());
    let mut can = unwrap!(can.into_normal());

    unsafe {
        NVIC::unmask(embassy_stm32::pac::Interrupt::FDCAN1_IT0);
        NVIC::unmask(embassy_stm32::pac::Interrupt::FDCAN1_IT1);
    };

    debug!("init done");

    loop {
        // debug!("send");
        let r = can.write_tx_buffer_pend(
            tx_buffers[0],
            TxFrameHeader::fd_brs(Id::Standard(unwrap!(StandardId::new(0x123)))),
            &[0xAA, 0xBB, 0xCC],
        );
        match r {
            // Nobody acknowledged the last frame, the controller keeps sending it.
            Err(Error::TxBufferPending) => warn!("last frame still pending"),
            r => {
                unwrap!(r);
            }
        }

        let status = can.protocol_status();
        if status.last_error.is_error() || status.error_state() != ErrorState::Active {
            warn!("{} {}", status, can.error_counters());
        }

        led.set_high();
        Timer::after_millis(1000).await;

        led.set_low();
        Timer::after_millis(3).await;
    }
}

fn layout_fdcan_ram(
    builder: MessageRamBuilder<RamBuilderInitialState>,
) -> Result<
    (
        MessageRamLayout,
        MessageRamBuilder<RamBuilderInitialState>,
        [TxBufferIdx; 3],
    ),
    MessageRamBuilderError,
> {
    let builder = builder
        .allocate_11bit_filters(3)?
        .allocate_29bit_filters(3)?
        .allocate_rx_fifo0_buffers(3, DataFieldSize::_64Bytes)?
        .allocate_rx_fifo1_buffers(0, DataFieldSize::_64Bytes)?
        .allocate_rx_buffers(3, DataFieldSize::_64Bytes)?
        .allocate_tx_event_fifo_buffers(3)?
        .tx_buffer_element_size(DataFieldSize::_64Bytes);
    let (idx1, builder) = builder.allocate_dedicated_tx_buffer()?;
    let (idx2, builder) = builder.allocate_dedicated_tx_buffer()?;
    let (idx3, builder) = builder.allocate_dedicated_tx_buffer()?;
    let (layout, builder) = builder.allocate_fifo_or_queue(3)?.allocate_triggers(0)?;
    Ok((layout, builder, [idx1, idx2, idx3]))
}

#[interrupt]
fn FDCAN1_IT0() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line0);
}

#[interrupt]
fn FDCAN1_IT1() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line1);
}
