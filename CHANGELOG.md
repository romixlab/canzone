# Changelog

All notable changes to this crate are recorded here, newest first. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Feature IDs (`P7a`, `M2`, …) refer to
[FEATURES.md](FEATURES.md), which holds the current status. This file only records what changed.

## [Unreleased]

### Tests

- Hardware tests of two boards on one open-drain wire: known frames each way, and both sending at once. (Q4a)

## [0.7.1] - 2027-01-01

### Added

- `FdCan::tx_fifo_put_index` names the TX FIFO element of the next frame: a cancelled frame there is read first. (X2)

## [0.7.0] - 2027-01-01

### Added

- Feature `tx-outcomes`, on by default: without it a G0 or G4 node keeps no outcomes, for less flash. (X4)

### Changed

- **Breaking:** a G0 or G4 firmware with `default-features = false` enables `tx-outcomes` to keep `TxOutcome` and cancelling by request. (X4)

## [0.6.12] - 2026-12-31

### Changed

- The transmit pause is on by default: a busy node lets frames with higher IDs through. `set_transmit_pause(false)` turns it off. (X7)

### Tests

- Two boards sweep the delay compensation offset and show the range that works, at 2, 4 and 8 Mbit/s. (T2)
- Two boards measure how long a frame waits behind a busy node, with and without the transmit pause. (X7)

## [0.6.11] - 2026-12-29

### Added

- `is_error_passive` of `FdCan` and `StatusReader`: tells a node nobody acknowledges from one that waits. (E2)

## [0.6.10] - 2026-12-29

### Changed

- The driver's statics start as zeros: 1.6 KB less flash, and a linker script can put them into fast memory. (X4)

## [0.6.9] - 2026-12-29

### Added

- `FdCan::tx_pending` tells which `TxRequest`s have not ended, by one look at the registers. (X4)

## [0.6.8] - 2026-12-29

### Added

- Experimental feature `ttcan`: FDCAN1 on H7 leads a time-triggered network as its only time master. (M9)
- `hil/run-bus.sh ttcan` measures a time-triggered network of B135B and B129A. (M9)

### Changed

- On the G0, atomic loads and stores take no critical section, and aligned frame data is copied by whole words. (X2, Y1)
- `transmit` and `start_transmit` read fewer registers after the request. (X2)
- The crate doesn't depend on `portable-atomic` any more. (I1)

## [0.6.7] - 2026-12-29

### Added

- `arm_transmit` reserves a prepared frame for a DMA that requests it at a planned time, without the CPU (X2b).

## [0.6.6] - 2026-12-28

### Added

- The crate is licensed under MIT or Apache-2.0, at the user's choice.
- `take_high_priority_message` and `read_high_priority_message` find and read an urgent frame behind older ones (F4).

## [0.6.5] - 2026-12-28

### Changed

- The first look at a frame that has ended takes at most 16 register reads, not 256. (X2a)

## [0.6.4] - 2026-12-28

### Added

- `FdCan::start_transmit_at_once` starts a prepared frame without waiting for the controller, for frames on several buses. (X2a)

## [0.6.3] - 2026-12-28

### Added

- `FdCan::prepare_transmit` writes a frame into the TX FIFO, and `start_transmit` sends it later with one register write. (X2a)

### Changed

- `FdCan::read_tx_frame` takes a slice, and fails with `BufferTooSmall` if the frame's data doesn't fit. (X3)
- Asking for the outcome of a pending request reads one register instead of five. (X4)
- A request that nobody waits for takes no critical section on a Cortex-M0+. (X4)
- Frames are copied a word at a time, which takes a fraction of the cycles on a Cortex-M0+. (X2, Y1)

### Fixed

- In bus-off, `transmit` no longer checks 256 times whether the stopped controller took the request. (X2)

## [0.6.2] - 2026-12-28

### Added

- `FdCan::tx_data_len_max` tells the longest data a TX element holds, before a frame fails with `WrongDataSize`. (X2)

## [0.6.1] - 2026-12-28

### Added

- The message RAM watchdog is on by default (`FdCanConfig::ram_watchdog`), and `CanEvent::RamWatchdog` counts its alarms. (R7)
- `FdCan::cancel_all` cancels several requests with one register write, and leaves the other ones alone. (X3)
- `FdCan::read_tx_frame` reads the frame of a request back from the message RAM, to queue it again later. (X3)
- `FdCan::tx_fifo_is_empty` tells whether the whole TX FIFO is free, also beside dedicated buffers. (X2)

## [0.6.0] - 2026-12-27

### Changed

- **Breaking:** the units in the public API come from exact_units 0.3.0; a program that names exact_units needs it too.

## [0.5.2] - 2026-12-27

### Added

- `FdCan::tx_pending_count` returns the frames requested and not finished yet, right after a cancellation too. (X3)

### Fixed

- `cancel_pending` also cancels requests that the controller has not taken up yet (TXBAR). (X3)

## [0.5.1] - 2026-12-25

### Added

- `FdCan::bus_off_state` tells a node stopped by bus-off from one whose recovery runs. (E3)

## [0.5.0] - 2026-12-23

### Changed

- **Breaking:** takes `exact_units` 0.2.0: pass its types (`Hz`, `Ppm`, `Fixed`) from that version. (T3)

## [0.4.0] - 2026-12-23

### Added

- STM32G4 support (feature `g4`), up to three instances. Host-tested only, not run on a G4 yet. (P3)
- A clear compile error when no chip feature, several, or the unsupported `l5` is selected. (P5)
- `FdCan::timestamp_counter` reads TSCV, and `TimestampExtender` extends 16-bit stamps over the counter's wrap. (S4)
- TX events: a frame with a `marker` returns its start time through `take_tx_event` or `TxEventReader`. (X5, S3)
- `BitTimingCalculator`: `const` bit timings from kernel clock, bit rate and sample point, with their real errors. (T3, T4)
- `FdCan::tx_event_capacity`: how many TX events the controller holds, 0 on H7 without an event FIFO. (X5)
- `TxRequest::outcome` and `finished().await` tell how a transmit request ended, also after its buffer was used again. (X4)
- `transmit_async` and `write_tx_buffer_async` wait for a free place; `cancel` and async `abort` cancel one frame. (X4, X3)
- `TxQueueTimes`: how long a marked frame waited in the TX queue, from its request to its start. (X6)
- `stats` feature: `FdCan::count_events` counts frames, losses and bus errors per instance in `cnt` counters. (E6, Y6)
- `count_events` no longer counts events from before the call whose flags were still set. (E6)
- `stats` loses no counts on G0 when an interrupt handler counts too; counts take a critical section there. (E6)
- RX FIFO watermark on H7: `RxFifoConfig::watermark` sets the fill level of `Interrupts::rx_fifo_watermark`. (Y4)
- RX FIFO overwrite mode with `set_rx_fifo_config`: a full FIFO drops its oldest frame, reads never return a torn one. (Y5)
- Overwrite mode: a read paused before its acknowledge no longer empties the RX FIFO without an error. (Y5)
- Dedicated RX buffers on H7: `set_rx_buffer_filter` stores an ID in a buffer, `receive_buffer` takes the frame. (Y2)
- Async receive: `RxFifoReceiver` and, on H7, `RxBufferReceiver` wait for frames while the `FdCan` sends. (Y3)
- H7: `FdCan::layout_builder` builds a new layout for one instance while others run; `release_layout` frees its words. (R3)
- H7: `set_layout` refuses words of another instance's layout with `Error::LayoutOverlaps`. (R3)
- STM32H72x/H73x: `ram_errors` reports message RAM ECC errors by interrupt or `FdCan::take_ram_error`, and in `stats`. (E5)
- H7: `FdCan::rewrite_message_ram` gives the message RAM of one instance valid ECC again after an error. (E5)
- `into_sleep` and `wake`: a node leaves the bus once its frames are sent and returns with its settings. (M8)
- `FdCanInstances::set_clock_divider` divides the FDCAN kernel clock of all instances. (M7)
- `into_sleep_async`, `wake_async`, `into_config_mode_async` and `into_powered_down_async` change modes without blocking the executor. (I6)
- After a reset during the sleep, FDCAN1 restores the clock divider; other instances fail with `ClockDividerLost` before that. (M7, M8)
- HIL ID sweep: every standard ID and 135 extended ones, with and without filters, in loopback and between two boards. (Y7)
- `hil/host`: a PC with a SocketCAN interface sends the ID sweep to a board or checks the board's. (Q6)
- `configure_pins!(tx_open_drain: .., rx: ..)` connects an instance to a single-wire bus without transceivers. (I4, Q4a)
- Docs of `Error::Timeout`: on H7 a changed FDCAN clock source needs the old one running, also after a reset. (M2)
- `examples/g0_embassy`: loopback, single-wire and bus programs for NUCLEO-G0B1RE and B129A. (D2)

### Changed

- **Breaking:** the firmware must provide a `critical-section` implementation, `cortex-m` has one. (Y5)
- **Breaking:** on H7, sending a frame with a `marker` fails with `NoTxEventFifo` when the layout has no TX event FIFO. (X5)
- **Breaking:** `transmit`, `write_tx_buffer_pend` and `tx_buffer_pend` return a `TxRequest`, which `abort_blocking` takes and answers with a `TxOutcome`. (X4)
- **Breaking:** a dedicated TX buffer with a pending frame is refused with `Error::TxBufferPending`, not overwritten. (X1)
- **Breaking:** `put_back` takes only the driver and cannot fail; it could store a driver under another instance. (M1)
- On H7 layouts with dedicated buffers and a FIFO, `transmit` queues one frame at a time (erratum ES0491 2.22.2). (X2)
- **Breaking:** `clock_divider` is gone from `FdCanConfig`, where it had no effect; use `FdCanInstances::set_clock_divider`. (M7)
- **Breaking:** `into_powered_down` returns the driver in `ConfigMode` when it fails, not in `PoweredDownMode`. (M5)

### Fixed

- `take_enabled` fails with `ClockSourceIsDisabled` when the selected HSE or PLL is enabled but not ready. (M2)
- Automatic bus-off recovery also starts when `take_interrupt_flags` takes Bus_Off before the interrupt handler. (E3)
- The interrupt handler no longer clears INIT in Config mode, which lost the settings written after it. (E3)
- `abort_blocking` waits until the cancellation has finished; it returned before. (X3)
- `hil/run-bus.sh`: a receiver that never gets ready is stopped completely, so the next scenario has its probe. (Q5a)
- The configured timestamp source is applied, and the prescaler divides by its value instead of one more. (S1, S2)
- A failed `into_config_mode` leaves the node running and turns automatic bus-off recovery on again. (M6)
- `tx_buffer_pend` refuses a buffer never written with `TxBufferNotWritten`; it sent an empty frame with ID 0. (X1)
- An `apply_config` that fails leaves all settings as they were. (R3)

## [0.3.0] - 2026-12-22

### Added

- GitHub CI and a justfile: `just lint`, `just test` and `just mcu`. (Q8)

### Changed

- **Breaking:** the crate is named `canzone` (was `mcan`): package, library and every `canzone::` path. (P12)
- `cortex-m` is a dependency only with the `rcc` feature.

## [0.2.2] - 2026-12-21

### Added

- Filter elements on the lite cores: 28 standard and 8 extended elements, list sizes set in RXGFC. (F2, F3, R5)
- `FdCan::instance()` returns the FDCAN instance a driver holds, in every mode. (M10)

## [0.2.1] - 2026-11-13

### Changed

- The CAN FD length table comes from [exact_units](https://github.com/romixlab/exact_units) (by git): a TX element's DLC is `Coded<CanFdDlc>` from a length checked as `OneOf<CanFdLengths>`, and received FD lengths decode through `CanFdDlc`. The crate-internal `Dlc` enum is gone (it had no public constructor). Every DLC and every length 0..=300 map as before, pinned by host tests. Cargo.lock pins exact_units a413902; since 2de6095 its OneOf and CanFdDlc work in the storage type and take a length to its code in one search: examples/h7_embassy is 4 B smaller. (P11, Q1)

## [0.2.0] - 2026-11-07

### Added

- TX FIFO on H7: `FdCan::transmit` now works on every chip; on H7 it writes the element at TXFQS.TFQPI behind the
  dedicated buffers of the layout (`Error::NoTxFifo` without a FIFO). `tx_fifo_free_level`, and `cancel_pending`
  to cancel every pending transmission at once. (X2, X3)
- Remote frames: `TxFrameHeader::remote`, `TxFrameHeader::classic`. (X9)
- Standard and extended ID filter elements (H7): `StandardFilter`, `ExtendedFilter`, `FilterMatch` (range, dual,
  mask), `FilterAction`; `FdCan<ConfigMode>::set_standard_filter` / `set_extended_filter` write them into the
  layout's filter lists, `filter_counts`. `Error::FilterIndexOutOfRange`, `Error::InvalidFilter`. (F2, F3)
- `FdCan::into_config_mode` from every running mode (`Operating` marker trait), for reconfiguration at run time;
  filters and layout are kept, pending frames dropped. (M6, T5)
- `StatusReader` (`FdCan::status_reader`): protocol status, error counters and bus-off from another task than the
  one owning the instance, sharing the driver's PSR latch. `FdCan`'s own status calls go through it. (E7)
- `Error` derives `Clone`, `Copy`, `Debug`, `PartialEq`, `Eq`; the mode types are exported from the crate root.
- `hil/b135` `runtime` tests for all of the above (built, not run: no probe attached). (Q4)
- `hil/run-bus.sh`, `hil/common`, `bus` tests in `hil/b129` and `hil/b135`: board <-> board HIL runner for B129A and
  B135B on one bus (frames and 1000-frame soak, both directions, counters must stay 0). Passes on the real
  boards, with the `ack_missing` and `standby_quiet` scenarios. (Q5a)
- `hil/b129`: CPU on a 64 MHz PLL; nominal bit timing fixed to 12 tq (was 13, so 923 kbit/s). (Q3)
- FDCAN lite (G0) frame TX/RX: `FdCan::transmit` (3-element TX FIFO, `Error::TxQueueFull`), `receive_fifo` and
  `RxFrameHeader` on lite cores too, fixed message RAM offsets. `TxBufferIdx` is exported on every chip.
  `hil/b129` `loopback` (classic, FD + BRS, FIFO order) passes on B129A. (R5, Y1, Q5a)
- `hil/b129`: HIL test crate for B129A (STM32G0B1CE, thumbv6m): 12 MHz HSE as FDCAN kernel clock, CAN_STBY (PC13)
  driven low, `bring_up` (config mode, both instances, every mode) and `idle_bus` (RX recessive, idle without
  errors, standby). 11 tests pass on B129A (Q3, Q4).
- `tools/gen-pac`: a Rust (syn/quote) generator for `src/pac` that works from `stm32-metapac` 21.0.0, pinned
  and checksum-verified through its `Cargo.lock`. It copies the FDCAN maps verbatim and trims RCC on the
  syntax tree, keeping Debug/defmt for the remaining fields. It also generates per-chip addresses and the
  FDCAN RCC enable/reset/clock-mux bits from metapac's chip metadata (`mapping_<chip>.rs`). `--check` reports
  out-of-date and stale files. It replaces the short-lived `tools/gen_pac.py`. (P7, P7a)
- FDCAN lite register map `pac::fdcan_v1` for G0/G4/L5/H5, next to the full M_CAN map `pac::fdcan_h7`.
  `pac::fdcan` selects the right one for the chip feature. (P7a, P2)
- `rcc` cargo feature (default on). Without it the driver never touches RCC, and the HAL (e.g.
  `embassy_stm32::rcc::enable_and_reset`) owns the clocks. (M2)
- `FdCanInstances::take()`: takes an instance without touching RCC. (M2)
- Host tests for the register map (`src/pac/tests.rs`): offsets and bit positions from RM0468 / RM0444 for the
  FDCAN and RCC registers in use. (Q1, P7a)
- Host tests for the message RAM builder and layout. (Q1, R1, R6)
- RX FIFO receive (H7): `receive_fifo(RxFifo, &mut buf)` returns an `RxFrameHeader` (ID, RTR, FD/BRS/ESI, length,
  timestamp, filter index) and the copied length, and acknowledges the element. Also `rx_fifo_fill_level` and
  `take_rx_fifo_message_lost`. (Y1, Y6)
- `hil/b135` depends on `cnt` 0.4.1 and links `cnt.x`. A compile-time guard refuses builds where cnt's `disabled`
  feature is on, as counter asserts would then pass trivially. (Q9)
- `hil/b135`: first HIL test crate (embedded-test 0.7.2 + probe-rs 0.32). Internal loopback tests for classic and
  FD frames, FIFO1 routing, FIFO overflow, short buffers and truncation; all pass on B135B. (Q3, Q4)
- `examples/h7_embassy` `loopback` bin: internal loopback TX → RX smoke test. (D1)
- Transceiver delay compensation: `TransceiverDelayCompensation` (offset, filter window, `at_sample_point`)
  enabled with `DataBitTiming::with_tdc`, written to DBTP.TDC and TDCR. (T2)
- Host tests for bit timing validation and NBTP / DBTP / TDCR encoding. (Q1, T1, T2)
- `MessageRamBuilderError::TriggerMemoryNotSupported`: trigger memory can only be allocated for FDCAN1. (R1)
- `Interrupts`: typed set of interrupt sources with the right bit positions for the full and lite cores.
  `FdCanConfig::interrupts` / `set_interrupts` enable them, `FdCan::enable_interrupts` /
  `disable_interrupts` change them in any mode, `interrupt_flags` / `take_interrupt_flags` poll them. (I2)
- `mcan::on_interrupt(instance, InterruptLine)` (module `interrupt`), available without the `asynchronous`
  feature. (I1)
- Async `wait_interrupts`, `wait_bus_off` and `wait_bus_off_recovered`. (I3, E3)
- `error_counters()` (ECR: TEC, REC, RP, CEL) and `protocol_status()` (PSR: LEC, DLEC, activity, EW / EP /
  BO, RESI / RBRS / REDL / PXE, TDCV), with `ErrorState`. Error codes that the driver's own PSR reads
  reset are kept for the next `protocol_status()`. (E1, E2)
- Bus-off: `is_bus_off()`, `recover_from_bus_off()` (clears INIT, no mode change) and
  `FdCanConfig::automatic_bus_off_recovery` (recovery started by the interrupt handler). (E3)
- `TestMode` can transmit and receive, `set_tx_pin(TxPinControl)` and `rx_pin()` give access to TEST.TX /
  TEST.RX. (M5)
- `hil/b135`: `interrupts`, `errors` and `test_mode` suites, all passing on B135B. Errors and bus-off are
  provoked in internal loopback through a wrong TDC offset, so the bus is never driven. Shared helpers
  (`layout`, `fdcan1_config`, `classic`, `block_on_woken`, `connect_fdcan1_pins`) moved into the crate. (Q4)
- `portable-atomic` dependency for the state shared with the interrupt handler.

### Changed

- **Breaking:** `TxFrameHeader` has a `remote` field. (X9)
- **Breaking:** `NominalBitTiming` and `DataBitTiming` are built with `const fn new(…) -> Result<_, BitTimingError>`,
  taking plain integers instead of public `NonZero` fields, and are validated against the RM ranges. The
  `transceiver_delay_compensation: bool` field is replaced by `with_tdc`. (T1, T2)
- **Breaking:** `set_layout` and `apply_config` return `Result` and reject a layout built for another instance
  (`Error::WrongInstance`). (R2)
- **Breaking:** `MessageRamLayout::relayout()` and `MessageRamBuilder::recombine()` removed (they were `todo!()`). (R3)
- Message RAM is no longer zeroed as a whole on entering Config mode: H7 zeroes a layout's own region when
  `set_layout` applies a new layout, lite cores zero the instance's fixed block. (R4)
- **Breaking:** `pac::registers` is now `pac::fdcan`, and `pac_traits` is now `pac::common`.
- **Breaking:** interrupts are enabled from the config only. The driver used to enable every source when
  `asynchronous` was on; now none are enabled by default, and ILE enables a line only if a source is routed
  to it. `FdCanConfig::interrupt_line_config: Ils` is replaced by `interrupt_line_1: Interrupts`
  (`select_interrupt_line_1` takes `Interrupts`). On the lite cores a source moves its whole ILS group. (I2)
- **Breaking:** `asynchronous::on_interrupt` moved to `mcan::on_interrupt`, and `FdCanInterrupt::{Irq0, Irq1}`
  is now `InterruptLine::{Line0, Line1}`. (I1)
- **Breaking:** `clear_transmission_completed_flag` and `clear_transmission_cancelled_flag` removed, use
  `take_interrupt_flags`. (I1)
- **Breaking:** `take_enabled()` and `disable()` exist only with the `rcc` feature.
- RCC register code went from about 19k generated lines (H7 + G0) to about 500.
- Clock enable / reset in `FdCanInstances` goes through the generated `rcc_fdcan` helpers. Only the
  clock-source check is still per chip. (M2)
- AGENTS.md / README: the macro guideline now targets HAL-style "whole driver in one `macro_rules!`" code.
  Macros that remove real repetition are fine. (P10)

### Removed

- **Breaking:** unused `FIFONr`, replaced by the public `RxFifo`. (Y1)
- `paste` dependency (unmaintained, RUSTSEC-2024-0436). (P11)
- Unused `src/pac/rcc_g4.rs`. The generator recreates it when G4 support starts (P3).

### Fixed

- The `defmt` feature enables the `defmt` dependency, so it works without the default features. (P6)
- Unused `IdReg` methods removed; the crate builds without warnings again.
- `into_powered_down` timed out waiting for INIT to clear in clock stop mode; INIT now stays set (M3, M5).
  Found by `hil/b129` `config_mode_and_back`.
- The interrupt handler cleared every IR flag, so events nobody had handled were lost (e.g. RFxL for
  `take_rx_fifo_message_lost`). It now handles only enabled flags routed to its line, and latches them. (I1, Y6)
- Interrupt line 1 never fired: only EINT0 was set in ILE. (I2)
- `g0,embassy` didn't compile (the interrupt code used FDCAN3 unconditionally). (P2, I1)
- `set_global_filter` didn't store the filter in the config, so leaving Config mode re-applied the previous
  one. (F1)
- Message RAM bitfield decoders no longer contain `unreachable!()`. (P8)
- Bit timing values at the top of their range (e.g. nominal prescaler 512, seg1 256) were masked to 0 and
  underflowed on `- 1` (panic in debug, garbage in release). Out-of-range values are now rejected. (T1)
- DBTP.TDC / TDCR were never written, so transceiver delay compensation could not be enabled. (T2)
- Message RAM builder used byte offsets for word-addressed start fields, so every region after the first
  was placed 4× too far. (R1)
- Dedicated TX buffer `idx` ignored the element size, so buffers > 0 overlapped buffer 0. (R6, X1)
- The builder carried the previous instance's dedicated TX buffer count into the next instance, refused
  the last 4 words of RAM, and could panic on `u8` overflow or `expect`. (R1, P8)
- Configuring one H7 instance zeroed the whole shared message RAM, wiping running neighbours. (R4)
- G0 used the H7 register map, so most accesses from offset 0x80 on and most IR/IE bits were wrong. G0 now
  uses the lite map: global filter in RXGFC, `CCCR.BRSE`, lite IR/IE/TXBTIE/TXBCIE masks, typed `TSCC.TSS`.
  (P2)
- Interrupt enable and clear masks no longer set reserved bits on lite cores.
- Wrong doc comment on `crel()` ("Endian Register"), from a hand edit to the old generated file.

### Docs

- docs: internal references removed
