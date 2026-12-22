//! The boards of the G0 examples: clocks, pins and bit timing. One feature selects the board:
//!
//! | Feature | Board | FDCAN kernel clock |
//! |---|---|---|
//! | `nucleo_g0b1re` (default) | NUCLEO-G0B1RE | 48 MHz, PLL from HSI16 |
//! | `b129a` | B129A, see boards/b129.md | 12 MHz crystal |
//!
//! HSI16 is off by up to 1 % over the temperature range, about what CAN tolerates between two nodes. Use a crystal in
//! a product.
//!
//! The programs run with `cargo run --bin NAME`, for B129A with `--no-default-features --features b129a` and the
//! runner in `.cargo/config.toml`. Each prints how it is wired, then PASS or FAIL with numbers:
//!
//! - `loopback`: needs only the board
//! - `single_wire`: both instances of the microcontroller on one wire, without transceivers
//! - `simple`: one node on a CAN bus
#![no_std]

#[cfg(all(feature = "nucleo_g0b1re", feature = "b129a"))]
compile_error!("select one board: `--no-default-features --features b129a` for B129A");
#[cfg(not(any(feature = "nucleo_g0b1re", feature = "b129a")))]
compile_error!("select a board: the feature `nucleo_g0b1re` or `b129a`");

use canzone::bit_timing::{Hz, Permille, Ppm};
use canzone::config::FrameTransmissionConfig;
use canzone::embassy::configure_pins;
use canzone::{
    BitRate, BitTimingCalculator, BitTimingTarget, BitTimingTolerance, ConfigMode,
    DelayCompensation, FdBitTiming, FdCan, FdCanInstance, FdCanInstances,
};
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::peripherals::{PB8, PB9, PB12, PB13};
#[cfg(feature = "b129a")]
use embassy_stm32::peripherals::{PC13, PD0, PD1};
use embassy_stm32::rcc::mux::Fdcansel;
use embassy_stm32::rcc::{Pll, PllMul, PllPreDiv, PllRDiv, PllSource, Sysclk};
use embassy_stm32::{Config, Peri};

/// FDCAN kernel clock.
#[cfg(feature = "nucleo_g0b1re")]
const KERNEL_CLOCK_HZ: u32 = 48_000_000;
/// FDCAN kernel clock.
#[cfg(feature = "b129a")]
const KERNEL_CLOCK_HZ: u32 = 12_000_000;

/// 1 Mbit/s, and 2 Mbit/s in the data phase, the sample points close to 80 %. Fails to compile when the clock can't
/// make these rates.
const TIMING: FdBitTiming = {
    let calculator = BitTimingCalculator::new(
        Hz::new(KERNEL_CLOCK_HZ),
        BitTimingTolerance {
            bit_rate: Ppm::new(0),
            sample_point: Permille::new(50),
        },
    );
    match calculator.fd(
        BitTimingTarget::new(BitRate::new(1_000_000), Permille::new(800)),
        BitTimingTarget::new(BitRate::new(2_000_000), Permille::new(800)),
        DelayCompensation::AtSamplePoint,
    ) {
        Ok(timing) => timing,
        Err(_) => panic!("the kernel clock can't make these bit rates"),
    }
};

/// How to wire `simple`.
#[cfg(feature = "nucleo_g0b1re")]
pub const BUS_WIRING: &str = "PB9 (D14) to TXD and PB8 (D15) to RXD of a 3.3 V CAN FD transceiver; its CAN_H, CAN_L and GND to another node, 120 ohm at both ends";
/// How to wire `simple`.
#[cfg(feature = "b129a")]
pub const BUS_WIRING: &str =
    "CAN_H, CAN_L and GND to another node, 120 ohm at both ends (B129A has no terminator)";

/// How to wire `single_wire`.
#[cfg(feature = "nucleo_g0b1re")]
pub const SINGLE_WIRE_WIRING: &str =
    "PB9 (D14), PB8 (D15), PB13 and PB12 on one wire, 1 kOhm from it to 3V3";
/// How to wire `single_wire`.
#[cfg(feature = "b129a")]
pub const SINGLE_WIRE_WIRING: &str = "PB9 (J1-5), PD0 (J2-4), PB13 (J2-17) and PB12 (J2-18) on one wire, 1 kOhm from it to +3V3 (J2-11)";

/// The pins of both instances.
pub struct Pins {
    #[cfg(feature = "b129a")]
    transceiver_tx: Peri<'static, PD1>,
    #[cfg(feature = "b129a")]
    transceiver_standby: Peri<'static, PC13>,
    #[cfg(feature = "b129a")]
    header_rx1: Peri<'static, PD0>,
    tx1: Peri<'static, PB9>,
    rx1: Peri<'static, PB8>,
    tx2: Peri<'static, PB13>,
    rx2: Peri<'static, PB12>,
}

/// Starts the clocks, the CPU at 64 MHz. Returns the user LED, off, and the pins.
pub fn init() -> (Output<'static>, Pins) {
    let p = embassy_stm32::init(clocks());
    #[cfg(feature = "nucleo_g0b1re")]
    let led = Output::new(p.PA5, Level::Low, Speed::Low);
    #[cfg(feature = "b129a")]
    let led = Output::new(p.PB14, Level::Low, Speed::Low);
    let pins = Pins {
        #[cfg(feature = "b129a")]
        transceiver_tx: p.PD1,
        #[cfg(feature = "b129a")]
        transceiver_standby: p.PC13,
        #[cfg(feature = "b129a")]
        header_rx1: p.PD0,
        tx1: p.PB9,
        rx1: p.PB8,
        tx2: p.PB13,
        rx2: p.PB12,
    };
    (led, pins)
}

#[cfg(feature = "nucleo_g0b1re")]
fn clocks() -> Config {
    use embassy_stm32::rcc::PllQDiv;
    let mut config = Config::default();
    // 16 MHz / 1 * 12 = 192 MHz, / 3 for the CPU and / 4 for the FDCAN. HSI16 runs after a reset.
    config.rcc.pll = Some(Pll {
        source: PllSource::HSI,
        prediv: PllPreDiv::DIV1,
        mul: PllMul::MUL12,
        divp: None,
        divq: Some(PllQDiv::DIV4),
        divr: Some(PllRDiv::DIV3),
    });
    config.rcc.sys = Sysclk::PLL1_R;
    config.rcc.mux.fdcansel = Fdcansel::PLL1_Q;
    config
}

#[cfg(feature = "b129a")]
fn clocks() -> Config {
    use embassy_stm32::rcc::{Hse, HseMode};
    use embassy_stm32::time::Hertz;
    let mut config = Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz::mhz(12),
        mode: HseMode::Oscillator,
    });
    // 12 MHz / 1 * 16 / 3 for the CPU, the FDCAN runs on the crystal
    config.rcc.pll = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV1,
        mul: PllMul::MUL16,
        divp: None,
        divq: None,
        divr: Some(PllRDiv::DIV3),
    });
    config.rcc.sys = Sysclk::PLL1_R;
    config.rcc.mux.fdcansel = Fdcansel::HSE;
    config
}

impl Pins {
    /// Connects FDCAN1 to a transceiver.
    #[cfg(feature = "nucleo_g0b1re")]
    pub fn connect_bus(self) {
        configure_pins!(tx: self.tx1, rx: self.rx1);
    }

    /// Connects FDCAN1 to the transceiver and wakes that.
    #[cfg(feature = "b129a")]
    pub fn connect_bus(self) {
        configure_pins!(tx: self.transceiver_tx, rx: self.rx1);
        // dropped, the pin would float and the transceiver sleep
        core::mem::forget(Output::new(
            self.transceiver_standby,
            Level::Low,
            Speed::Low,
        ));
    }

    /// Connects FDCAN1 and FDCAN2 to one wire, open drain.
    pub fn connect_single_wire(self) {
        #[cfg(feature = "nucleo_g0b1re")]
        configure_pins!(tx_open_drain: self.tx1, rx: self.rx1);
        // the transceiver drives PB8, and sleeps as its standby pin floats
        #[cfg(feature = "b129a")]
        configure_pins!(tx_open_drain: self.tx1, rx: self.header_rx1);
        configure_pins!(tx_open_drain: self.tx2, rx: self.rx2);
    }
}

/// Takes an instance and sets it to 1 Mbit/s and 2 Mbit/s, CAN FD with bit rate switching allowed.
pub fn configure(instances: &mut FdCanInstances, instance: FdCanInstance) -> FdCan<ConfigMode> {
    let can = defmt::unwrap!(instances.take_enabled(instance));
    let mut can = defmt::unwrap!(can.into_config_mode());
    can.set_nominal_bit_timing(TIMING.nominal.timing);
    can.set_data_bit_timing(TIMING.data.timing);
    can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
    can
}
