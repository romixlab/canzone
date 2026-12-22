//! Helpers for firmware built on embassy-stm32.

/// Connects an FDCAN instance to its pins for good. embassy-stm32 checks that they are a TX and an RX pin of an FDCAN,
/// but not that both are of the same instance.
///
/// Call it while the instance is in Config mode or not used yet, its TX is recessive then.
///
/// - `configure_pins!(tx: p.PB9, rx: p.PB8)`: a push-pull TX, for a transceiver.
/// - `configure_pins!(tx_open_drain: p.PB9, rx: p.PB8)`: an open-drain TX, for a bus without transceivers. The TX and
///   RX pins of all nodes join on one wire with one pull-up to the supply of the microcontrollers, and the nodes
///   share GND. TX only pulls the wire low, which is dominant.
///
/// # Bit rates without transceivers
///
/// The pull-up makes the recessive edge, so the resistor and the capacitance of the wire limit the bit rate. A pin
/// reads high from 0.7 VDD on (DS13560 Rev 6 p. 94), which takes `1.2 * R * C`. Keep that below a quarter of the
/// shortest bit, as the edge has to arrive before the sample point of the sender too:
///
/// | Pull-up | Wire and pins | Edge | Nominal and data bit rate up to |
/// |---|---|---|---|
/// | 1 kOhm | 40 pF, two pins each of 2 nodes on 20 cm | 48 ns | 5 Mbit/s |
/// | 1 kOhm | 100 pF | 120 ns | 2 Mbit/s |
/// | 1 kOhm | 400 pF | 480 ns | 500 kbit/s |
///
/// These rates are calculated, not measured, and the nominal one is at most 1 Mbit/s in any case. The internal
/// pull-ups of 25 to 55 kOhm are too weak, they allow about 100 kbit/s on 40 pF. A pin sinks 3.3 mA through 1 kOhm.
#[macro_export]
macro_rules! configure_pins {
    (tx: $tx_pin:expr, rx: $rx_pin:expr) => {
        $crate::configure_pins!(@connect PushPull, $tx_pin, $rx_pin)
    };
    (tx_open_drain: $tx_pin:expr, rx: $rx_pin:expr) => {
        $crate::configure_pins!(@connect OpenDrain, $tx_pin, $rx_pin)
    };
    (@connect $output:ident, $tx_pin:expr, $rx_pin:expr) => {{
        use embassy_stm32::gpio::{AfType, Flex, OutputType, Pull, Speed};
        let af_tx = embassy_stm32::can::TxPin::af_num(&*$tx_pin);
        let mut can_tx = Flex::new($tx_pin);
        can_tx.set_as_af_unchecked(af_tx, AfType::output(OutputType::$output, Speed::VeryHigh));
        core::mem::forget(can_tx);

        let af_rx = embassy_stm32::can::RxPin::af_num(&*$rx_pin);
        let mut can_rx = Flex::new($rx_pin);
        can_rx.set_as_af_unchecked(af_rx, AfType::input(Pull::None));
        core::mem::forget(can_rx);
    }};
}
pub use configure_pins;
