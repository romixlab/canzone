<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/logo/canzone-dark.svg">
    <img alt="canzone" src="assets/logo/canzone-light.svg" width="380">
  </picture>
</p>

[![CI](https://github.com/romixlab/canzone/actions/workflows/ci.yml/badge.svg)](https://github.com/romixlab/canzone/actions/workflows/ci.yml)

> A `no_std` Rust driver for the CAN FD controller of STM32 microcontrollers, the Bosch M_CAN that ST calls FDCAN.
> Blocking or async, with or without a HAL.

CAN is the two-wire bus that connects controllers in cars and machines, and CAN FD is its faster version with up to 64
bytes per frame. The controller for it in many STM32 parts can do a lot more than send and receive. canzone makes those
functions usable: it tells what became of every frame, when it was on the bus, and how the node is doing. *Canzone* is
Italian for "song".

## What it does

- **Every frame has an outcome.** `transmit` returns a `TxRequest`. It tells whether the frame was sent, cancelled or
  dropped, and waits for that in async code. A frame can be cancelled at any time, one, several or all of them.
- **Frames start when you say.** A frame can be prepared ahead of time and started later with one register write, for
  example from a timer interrupt.
- **Time stamps on both sides.** Received and sent frames carry the time of their start on the bus. `TxQueueTimes`
  tells how long a frame waited before that.
- **Errors are visible.** Bus state, error counters, lost frames and bus-off (the state in which a node with too many
  errors leaves the bus) can be read or waited for. The `stats` feature counts them.
- **Bit timing at compile time.** The calculator takes the clock, the bit rates and the sample points. A combination
  the clock can't make doesn't compile.
- **The message RAM is yours to divide.** On STM32H7 a builder lays out filters, FIFOs and dedicated buffers per
  instance, and refuses what doesn't fit. The other families have a fixed layout.
- **Modes are types.** Settings can only be changed in `FdCan<ConfigMode>`, and only a running mode has `transmit`.
  Loopback, bus monitoring and sleep are modes too.

The driver itself doesn't panic: what can go wrong is a `Result`, and no wait is without a limit.

## Supported chips

Choose one with a feature.

| Feature | Family | Controller | Tested on hardware |
|---|---|---|---|
| `h7` | STM32H7 | full M_CAN, 2560 words of message RAM to divide | STM32H725 |
| `g0` | STM32G0 | reduced M_CAN, fixed message RAM with 3 frames per FIFO | STM32G0B1 |
| `g4` | STM32G4 | same as G0, up to three instances | not yet, only the tests on a PC |

STM32H5 and STM32L5 are planned.

## Getting started

canzone is not on crates.io, so take it by git:

```toml
[dependencies]
canzone = { git = "https://github.com/romixlab/canzone", features = ["h7"] }
```

This sets up FDCAN1 of an STM32H7 for 500 kbit/s with 2 Mbit/s in the data phase, and sends a frame. The clock and the
pins are already set up, by a HAL or by hand.

```rust,no_run
use canzone::bit_timing::{
    BitRate, BitTimingCalculator, BitTimingTarget, BitTimingTolerance, DelayCompensation, FdBitTiming, Hz, Permille,
    Ppm,
};
use canzone::config::FrameTransmissionConfig;
use canzone::message_ram_builder::basic_layout;
use canzone::{
    Error, FdCan, FdCanInstance, FdCanInstances, Id, NormalOperationMode, RxFifo, StandardId, TxFrameHeader,
};

// Worked out by the compiler. Another clock that can't make these rates is a compile error.
const TIMING: FdBitTiming = match BitTimingCalculator::new(
    Hz::new(80_000_000),
    BitTimingTolerance { bit_rate: Ppm::new(0), sample_point: Permille::new(10) },
)
.fd(
    BitTimingTarget::new(BitRate::new(500_000), Permille::new(800)),
    BitTimingTarget::new(BitRate::new(2_000_000), Permille::new(800)),
    DelayCompensation::AtSamplePoint,
) {
    Ok(timing) => timing,
    Err(_) => panic!("no bit timing for this kernel clock"),
};

fn start() -> Result<FdCan<NormalOperationMode>, Error> {
    let (mut instances, ram) = FdCanInstances::new()?;
    let (layout, _ram) = basic_layout(ram).expect("one instance fits into the empty RAM");

    let can = instances.take_enabled(FdCanInstance::FdCan1)?;
    let mut can = can.into_config_mode().map_err(|(error, _)| error)?;
    can.set_nominal_bit_timing(TIMING.nominal.timing);
    can.set_data_bit_timing(TIMING.data.timing);
    can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
    can.set_layout(layout)?;
    can.into_normal().map_err(|(error, _)| error)
}

fn talk(can: &mut FdCan<NormalOperationMode>, id: StandardId) -> Result<(), Error> {
    let request = can.transmit(TxFrameHeader::fd_brs(Id::Standard(id)), b"ciao")?;

    let mut data = [0; 64];
    while let Some((header, len)) = can.receive_fifo(RxFifo::Fifo0, &mut data)? {
        // `header` has the ID and the time stamp, `data[..len]` the bytes.
        let _ = (header.timestamp, &data[..len]);
    }

    // None while the frame still waits for the bus.
    let _outcome = request.outcome()?;
    Ok(())
}
```

On G0 and G4 `FdCanInstances::new` returns only the instances, and there is no layout to set. A Cortex-M0+ (G0) also
needs `portable-atomic` with its `critical-section` feature in the firmware. All chips need an implementation of
`critical-section`, which the `cortex-m` crate has.

The default feature `tx-outcomes` keeps how each frame ended. A G0 or G4 node that never asks can go without it (`default-features = false`) and saves about 1 KB of flash. `TxOutcome`, cancelling one frame and `write_tx_buffer_async` are then missing; `cancel_pending` and `tx_pending_count` work the same.

Complete programs for embassy are in [`examples/h7_embassy`](examples/h7_embassy) and
[`examples/g0_embassy`](examples/g0_embassy). The `loopback` ones need nothing but the board.

### Fast memory on an STM32H7

The driver's `static`s start as zeros. In a firmware whose RAM is the AXI SRAM, a linker script can move them into the DTCM, which has no wait states. Zero that memory before the first use of the driver:

```text
.dtcm (NOLOAD) : ALIGN(4)
{
  *(.bss._R*7canzone*);
} > DTCM
```

## Features

| Feature | Default | What it adds |
|---|---|---|
| `h7`, `g0`, `g4` | | The chip family, exactly one |
| `rcc` | yes | Switches the clock of the controller on, resets it and checks the source. Turn it off when a HAL does this, and take instances with `FdCanInstances::take` |
| `defmt` | yes | `defmt::Format` for the public types |
| `asynchronous` | | Async sending, receiving and mode changes, for any executor |
| `embassy` | | `asynchronous`, and `configure_pins!` for embassy-stm32 |
| `ttcan` | | Experimental, `h7` only: time-triggered CAN with FDCAN1 as the time master, see [docs/ttcan.md](docs/ttcan.md) |
| `stats` | | Frame and error counters per instance, with the [`cnt`](https://github.com/romixlab/cnt) crate |

Interrupts are needed only for async code, the counters and automatic recovery from bus-off. The firmware owns the
handlers and calls `canzone::on_interrupt` in them.

## How it is tested

Tests on a PC compare registers, message RAM and bit timing with the reference manuals. Tests on hardware run on an
STM32H725 and an STM32G0B1, alone and as two nodes on one bus. The errata of the chips are worked around where a driver
can do that, and named in the documentation of the function.

[FEATURES.md](FEATURES.md) lists every function with its state, its tests and what is missing, and
[CHANGELOG.md](CHANGELOG.md) what changed. The API still changes between minor versions, so keep the commit in
`Cargo.lock`.

## Origins

The configuration code started from [fdcan](https://github.com/stm32-rs/fdcan) and the FDCAN driver of
[embassy](https://github.com/embassy-rs/embassy/tree/main/embassy-stm32/src/can/fd), with ideas from the
[fork by hansihe](https://github.com/hansihe/embassy/tree/fdcan-rewrite/embassy-stm32/src/can/fd). The registers are
generated from [stm32-data](https://github.com/embassy-rs/stm32-data). canzone needs neither a PAC nor a HAL.

## Licence

[MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your choice. [NOTICE.md](NOTICE.md) names the projects whose code
is in canzone.
