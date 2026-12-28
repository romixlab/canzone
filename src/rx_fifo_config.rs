//! What an RX FIFO does when it is full, its fill level interrupt, and taking an element out of it.
//!
//! A full FIFO either keeps what it has and loses the next frame, or gives up its oldest frame for the next one, see
//! [RxFifoMode]. Set it per FIFO with [FdCan::set_rx_fifo_config] or in [FdCanConfig].
//!
//! # Fill level interrupts
//!
//! | Interrupt | Full core (H7) | Lite cores (G0, G4, L5, H5) |
//! |---|---|---|
//! | Every frame | [rx_fifo_new_message](crate::Interrupts::rx_fifo_new_message) | the same |
//! | A chosen level | `Interrupts::rx_fifo_watermark`, level in `RxFifoConfig::watermark` | none |
//! | Full | [rx_fifo_full](crate::Interrupts::rx_fifo_full) | the same, at 3 frames |
//!
//! The lite cores have no watermark (RM0444 Rev 6 p. 1228, FDCAN_IR). With 3 elements, it could only add
//! level 2.
//!
//! # Overwrite mode
//!
//! While the FIFO is full, the controller may write the next frame into the oldest element at any time. It does so even
//! for a frame that ends with an error, which moves no index (RM0444 Rev 6 p. 1199, RM0468 Rev 3 p. 2518). The manuals
//! ask to start at least one element after the oldest one then (RM0444 Rev 6 p. 1203, RM0468 Rev 3 p. 2521).
//! The driver:
//!
//! 1. Skips the oldest frame when the FIFO is full: a full FIFO of `n` elements returns its newest `n - 1` frames.
//! 2. Looks at the FIFO again after the copy, and reads a newer element if the controller may have reached this one.
//! 3. Acknowledges the element in the same critical section as that last look.
//!
//! An interrupt or another task may pause the copy, for less time than it takes to receive as many frames as the FIFO
//! has elements. After that the indices may look as if nothing had happened, and the frame may be torn.
//!
//! ## Why a critical section
//!
//! An acknowledge sets the get index, whatever the controller did meanwhile. If 2 more frames arrive between the last
//! look at a full FIFO and the acknowledge, the get index lands on the put index, which means empty: every frame in
//! the FIFO is lost, and no flag tells (measured on the STM32G0B1).
//!
//! Those 2 frames arrive at least one frame apart, so the critical section must be shorter than the shortest frame.
//! That is a classic frame without data: 44 bits and 3 bits of intermission. If all of them were sent at 8 Mbit/s,
//! 47 bits would take 5.8 µs, 94 cycles of a CPU at 16 MHz. A real frame takes longer, because arbitration and the end
//! of the frame use the nominal bit rate: at least 29 bits, 29 µs at 1 Mbit/s. The critical section holds two reads and
//! a write of FDCAN registers and a few compares, not the copy. One of the compares is whether Config mode reset the
//! FIFO during the copy: then nothing is acknowledged and the FIFO is looked at again.
//!
//! What a critical section doesn't mask, like a debugger that halts the core, can still pause it. The driver therefore
//! compares the fill level after the acknowledge with the one it expects, and returns
//! [Error::RxFifoOverwritten] if frames are missing. It notices this for fewer late frames than the FIFO has elements.
//!
//! ## Overwritten frames
//!
//! Don't rely on [rx_fifo_message_lost](crate::Interrupts::rx_fifo_message_lost) to notice overwritten frames: the
//! manuals don't say whether an overwrite sets it, and on the STM32G0B1 it does not (measured; H7 and G4 are not
//! measured yet). A FIFO fills up before it overwrites, which sets [rx_fifo_full](crate::Interrupts::rx_fifo_full):
//! after that, frames may be missing. To know which, number them in their data.

use core::cell::Cell;
#[cfg(feature = "h7")]
use core::num::NonZeroU8;

use crate::config::FdCanConfig;
use crate::fdcan::{ConfigMode, Error, FdCan};
use crate::message_ram_layout::RxFifo;
use crate::pac::fdcan::Fdcan;
use crate::pac::fdcan::regs::Rxfs;

/// Reads of one frame before giving up. Each repeat needs another frame to arrive during the copy of one element.
const READ_ATTEMPTS_MAX: u8 = 4;

/// What a full RX FIFO does with the next frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RxFifoMode {
    /// Keeps its frames and loses the next one, which sets
    /// [rx_fifo_message_lost](crate::Interrupts::rx_fifo_message_lost). The default.
    #[default]
    Blocking,
    /// Gives up its oldest frame for the next one, which may set no flag. See [the module](crate::rx_fifo_config) for
    /// that and for what a read returns.
    Overwrite,
}

/// Settings of one RX FIFO.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RxFifoConfig {
    /// What the FIFO does when it is full.
    pub mode: RxFifoMode,
    /// Fill level that sets `Interrupts::rx_fifo_watermark`, `None` for no such interrupt.
    #[cfg(feature = "h7")]
    pub watermark: Option<NonZeroU8>,
}

impl RxFifoConfig {
    /// A FIFO in `mode`, without a watermark.
    pub const fn new(mode: RxFifoMode) -> Self {
        Self {
            mode,
            #[cfg(feature = "h7")]
            watermark: None,
        }
    }

    /// Sets the fill level that sets `Interrupts::rx_fifo_watermark`.
    #[cfg(feature = "h7")]
    pub const fn with_watermark(mut self, level: NonZeroU8) -> Self {
        self.watermark = Some(level);
        self
    }

    /// Checks the settings against the number of elements the layout gives the FIFO.
    #[cfg(feature = "h7")]
    pub(crate) fn check(&self, elements: u8) -> Result<(), Error> {
        // The only element of such a FIFO is always the one the controller may be writing.
        if self.mode == RxFifoMode::Overwrite && elements == 1 {
            return Err(Error::RxFifoTooShortToOverwrite);
        }
        if self.watermark.is_some_and(|level| level.get() > elements) {
            return Err(Error::RxFifoWatermarkOutOfRange);
        }
        Ok(())
    }
}

impl FdCanConfig {
    /// Sets what `fifo` does when it is full, and its watermark on H7.
    #[inline]
    pub const fn set_rx_fifo_config(mut self, fifo: RxFifo, config: RxFifoConfig) -> Self {
        match fifo {
            RxFifo::Fifo0 => self.rx_fifo0 = config,
            RxFifo::Fifo1 => self.rx_fifo1 = config,
        }
        self
    }
}

impl FdCan<ConfigMode> {
    /// Sets what `fifo` does when it is full, and its watermark on H7.
    ///
    /// On H7 the settings must fit the FIFO's length. `set_layout`, [FdCan::apply_config] and leaving Config mode check
    /// that, and fail with [Error::RxFifoWatermarkOutOfRange] or [Error::RxFifoTooShortToOverwrite].
    pub fn set_rx_fifo_config(&mut self, fifo: RxFifo, config: RxFifoConfig) {
        // Stored so that `leave_init_mode` (which re-applies `self.config`) keeps it.
        self.config = self.config.set_rx_fifo_config(fifo, config);
        let overwrite = config.mode == RxFifoMode::Overwrite;
        // RXFnC: FnOM bit 31, FnWM bits 30:24, 0 disables the watermark (RM0468 Rev 3 p. 2589).
        #[cfg(feature = "h7")]
        self.can.rxfc(fifo.nr()).modify(|w| {
            w.set_fom(overwrite);
            w.set_fwm(config.watermark.map_or(0, NonZeroU8::get));
        });
        // RXGFC: F0OM bit 9, F1OM bit 8 (RM0444 Rev 6 p. 1233).
        #[cfg(not(feature = "h7"))]
        self.can.rxgfc().modify(|w| match fifo {
            RxFifo::Fifo0 => w.set_f0om(overwrite),
            RxFifo::Fifo1 => w.set_f1om(overwrite),
        });
    }
}

#[cfg(feature = "h7")]
impl crate::Interrupts {
    /// RFxW for `fifo`: its fill level reached `RxFifoConfig::watermark`.
    pub const fn rx_fifo_watermark(fifo: RxFifo) -> Self {
        match fifo {
            RxFifo::Fifo0 => Self::RX_FIFO0_WATERMARK,
            RxFifo::Fifo1 => Self::RX_FIFO1_WATERMARK,
        }
    }
}

/// Whether `fifo` is in overwrite mode, and its number of elements.
fn mode_and_elements(can: Fdcan, fifo: RxFifo) -> (bool, u8) {
    #[cfg(feature = "h7")]
    {
        let config = can.rxfc(fifo.nr()).read();
        (config.fom(), config.fs())
    }
    #[cfg(not(feature = "h7"))]
    {
        let config = can.rxgfc().read();
        let overwrite = match fifo {
            RxFifo::Fifo0 => config.f0om(),
            RxFifo::Fifo1 => config.f1om(),
        };
        (overwrite, crate::message_ram_layout::lite::RX_FIFO_ELEMENTS)
    }
}

/// The get index of `fifo` if element `index` holds a frame that can be read, `None` otherwise. In overwrite mode the
/// oldest frame of a full FIFO can't: the controller may be writing over it.
pub(crate) fn holds(can: Fdcan, fifo: RxFifo, index: u8) -> Option<u8> {
    let (overwrite, elements) = mode_and_elements(can, fifo);
    let status = can.rxfs(fifo.nr()).read();
    let oldest = status.fgi();
    if index >= elements || oldest >= elements {
        return None;
    }
    // How many frames are older than the one in `index`.
    let older = (index + elements - oldest) % elements;
    let overwritten = overwrite && status.ff() && older == 0;
    (older < status.ffl() && !overwritten).then_some(oldest)
}

/// Takes one element out of `fifo`: calls `read` with its index, then acknowledges it. `None` when the FIFO is empty.
///
/// In overwrite mode `read` runs again, with another index, when the controller may have written the element meanwhile.
/// What the earlier call returned, an error included, is dropped then. An error of the last `read` is returned and
/// leaves the frame in the FIFO.
///
/// `finish` gets the acknowledge as a function. It calls it and returns true, or returns false to have the FIFO looked
/// at again because it was reset meanwhile. With the whole [FdCan] borrowed that cannot happen: pass [always].
/// In overwrite mode it runs in the critical section of the last look at the FIFO, see
/// [the module](crate::rx_fifo_config), so it must be short.
pub(crate) fn take_element<T>(
    can: Fdcan,
    fifo: RxFifo,
    mut read: impl FnMut(u8) -> Result<T, Error>,
    mut finish: impl FnMut(&dyn Fn()) -> bool,
) -> Result<Option<T>, Error> {
    let status = can.rxfs(fifo.nr());
    for _ in 0..READ_ATTEMPTS_MAX {
        let (overwrite, elements) = mode_and_elements(can, fifo);
        let before = status.read();
        if before.ffl() == 0 {
            return Ok(None);
        }
        let oldest = before.fgi();
        let skip_oldest = overwrite && before.ff();
        let index = match oldest + 1 {
            _ if !skip_oldest => oldest,
            next if next < elements => next,
            _ => 0,
        };
        let element = read(index);
        let finished = if overwrite {
            critical_section::with(|_| {
                // The controller writes only the oldest element, and only while the FIFO is full. The get index moves
                // by one with every overwrite, so `index` is behind the oldest element only as long as it has not
                // moved.
                let after = status.read();
                if after.ff() && !(skip_oldest && after.fgi() == oldest) {
                    return Ok(false);
                }
                let acknowledged = Cell::new(Ok(()));
                let finished = finish(&|| {
                    if element.is_ok() {
                        acknowledged.set(acknowledge_overwritable(can, fifo, index, after));
                    }
                });
                acknowledged.into_inner().map(|()| finished)
            })?
        } else {
            finish(&|| {
                if element.is_ok() {
                    acknowledge(can, fifo, index);
                }
            })
        };
        if finished {
            return element.map(Some);
        }
    }
    Err(Error::RxFifoOverwritten)
}

/// Moves the get index behind `index` (RM0468 Rev 3 p. 2590, RXFnA).
#[inline]
fn acknowledge(can: Fdcan, fifo: RxFifo, index: u8) {
    can.rxfa(fifo.nr()).write(|w| w.set_fai(index));
}

/// Overwrite mode: acknowledges `index`, the second-oldest element if the FIFO was full in `before`, else the oldest.
///
/// Call it right after reading `before`, in the same critical section. Fails if the FIFO holds fewer frames afterwards
/// than it must: frames arrived in between, and the new get index dropped the FIFO's content.
#[inline]
fn acknowledge_overwritable(
    can: Fdcan,
    fifo: RxFifo,
    index: u8,
    before: Rxfs,
) -> Result<(), Error> {
    acknowledge(can, fifo, index);
    let removed = if before.ff() { 2 } else { 1 };
    // Frames that arrive after the acknowledge only add to the level.
    if can.rxfs(fifo.nr()).read().ffl() < before.ffl().saturating_sub(removed) {
        return Err(Error::RxFifoOverwritten);
    }
    Ok(())
}

/// The `finish` of a take that Config mode cannot interrupt.
pub(crate) fn always(acknowledge: &dyn Fn()) -> bool {
    acknowledge();
    true
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::FdCanInstance;
    use std::vec::Vec;

    /// A take with the whole driver borrowed.
    fn take_element<T>(
        can: Fdcan,
        fifo: RxFifo,
        read: impl FnMut(u8) -> Result<T, Error>,
    ) -> Result<Option<T>, Error> {
        super::take_element(can, fifo, read, always)
    }

    /// Byte offsets of RXFnS and RXFnA, FIFO 0 first.
    #[cfg(feature = "h7")]
    const STATUS_AND_ACKNOWLEDGE: [(usize, usize); 2] = [(0xA4, 0xA8), (0xB4, 0xB8)];
    #[cfg(not(feature = "h7"))]
    const STATUS_AND_ACKNOWLEDGE: [(usize, usize); 2] = [(0x90, 0x94), (0x98, 0x9C)];

    /// Elements per FIFO, as on the lite cores.
    const ELEMENTS: u8 = 3;
    const FIFOS: [RxFifo; 2] = [RxFifo::Fifo0, RxFifo::Fifo1];
    /// Never a valid acknowledge index: shows that RXFnA was not written.
    const UNTOUCHED: u32 = 0xFFFF_FFFF;

    /// A register block in RAM.
    struct Registers([u32; 0x400 / 4]);

    impl Registers {
        fn new() -> Self {
            Self([0; 0x400 / 4])
        }

        /// FDCAN2, which has no TT registers on H7, in Config mode.
        fn can(&mut self) -> FdCan<ConfigMode> {
            FdCan {
                // SAFETY: the block covers every FDCAN register, and each test keeps it longer than the driver.
                can: unsafe { Fdcan::from_ptr(self.0.as_mut_ptr().cast()) },
                instance: FdCanInstance::FdCan2,
                config: FdCanConfig::default(),
                _mode: core::marker::PhantomData,
            }
        }
    }

    /// Sets the status the controller would show.
    fn set_status(can: Fdcan, fifo: RxFifo, level: u8, get: u8) {
        let mut status = Rxfs(0);
        status.set_ffl(level);
        status.set_fgi(get);
        status.set_ff(level == ELEMENTS);
        can.rxfs(fifo.nr()).write_value(status);
    }

    /// Both FIFOs with `ELEMENTS` elements in `mode`, acknowledge registers marked as untouched.
    fn fifos(registers: &mut Registers, mode: RxFifoMode) -> Fdcan {
        for (_, acknowledge) in STATUS_AND_ACKNOWLEDGE {
            registers.0[acknowledge / 4] = UNTOUCHED;
        }
        let mut can = registers.can();
        for fifo in FIFOS {
            can.set_rx_fifo_config(fifo, RxFifoConfig::new(mode));
            #[cfg(feature = "h7")]
            can.can.rxfc(fifo.nr()).modify(|w| w.set_fs(ELEMENTS));
        }
        can.can
    }

    fn acknowledged(can: Fdcan, fifo: RxFifo) -> u32 {
        can.rxfa(fifo.nr()).read().0
    }

    /// The registers the helpers above rely on are where the manuals put them.
    #[test]
    fn status_and_acknowledge_offsets() {
        let mut registers = Registers::new();
        let base = registers.0.as_ptr() as usize;
        let can = registers.can().can;
        for (fifo, (status, acknowledge)) in FIFOS.into_iter().zip(STATUS_AND_ACKNOWLEDGE) {
            assert_eq!(can.rxfs(fifo.nr()).as_ptr() as usize - base, status);
            assert_eq!(can.rxfa(fifo.nr()).as_ptr() as usize - base, acknowledge);
        }
    }

    #[test]
    fn empty_fifo_is_not_read() {
        for mode in [RxFifoMode::Blocking, RxFifoMode::Overwrite] {
            let mut registers = Registers::new();
            let can = fifos(&mut registers, mode);
            for fifo in FIFOS {
                let taken = take_element(can, fifo, |_| -> Result<(), Error> {
                    panic!("read an empty FIFO")
                });
                assert_eq!(taken, Ok(None));
                assert_eq!(acknowledged(can, fifo), UNTOUCHED);
            }
        }
    }

    /// Every element of every fill level, and the one that a full FIFO in overwrite mode may be losing.
    #[test]
    fn holds_only_the_waiting_frames() {
        for mode in [RxFifoMode::Blocking, RxFifoMode::Overwrite] {
            let mut registers = Registers::new();
            let can = fifos(&mut registers, mode);
            for fifo in FIFOS {
                for level in 0..=ELEMENTS {
                    for get in 0..ELEMENTS {
                        set_status(can, fifo, level, get);
                        let skipped = u8::from(mode == RxFifoMode::Overwrite && level == ELEMENTS);
                        for older in 0..ELEMENTS {
                            let index = (get + older) % ELEMENTS;
                            let waits = (skipped..level).contains(&older);
                            assert_eq!(holds(can, fifo, index), waits.then_some(get));
                        }
                        assert_eq!(holds(can, fifo, ELEMENTS), None);
                    }
                }
            }
        }
    }

    /// The oldest element at every fill level, read once even when frames arrive meanwhile.
    #[test]
    fn blocking_takes_the_oldest() {
        let mut registers = Registers::new();
        let can = fifos(&mut registers, RxFifoMode::Blocking);
        for fifo in FIFOS {
            for level in 1..=ELEMENTS {
                for get in 0..ELEMENTS {
                    set_status(can, fifo, level, get);
                    let mut reads = Vec::new();
                    let taken = take_element(can, fifo, |index| {
                        reads.push(index);
                        set_status(can, fifo, ELEMENTS, get);
                        Ok(index)
                    });
                    assert_eq!(taken, Ok(Some(get)));
                    assert_eq!(reads, [get]);
                    assert_eq!(acknowledged(can, fifo), u32::from(get));
                }
            }
        }
    }

    /// Not full: the oldest element, nothing is skipped.
    #[test]
    fn overwrite_takes_the_oldest_until_full() {
        let mut registers = Registers::new();
        let can = fifos(&mut registers, RxFifoMode::Overwrite);
        for fifo in FIFOS {
            for level in 1..ELEMENTS {
                for get in 0..ELEMENTS {
                    set_status(can, fifo, level, get);
                    assert_eq!(take_element(can, fifo, Ok), Ok(Some(get)));
                    assert_eq!(acknowledged(can, fifo), u32::from(get));
                }
            }
        }
    }

    /// Full: the element after the oldest one, over the end of the FIFO too.
    #[test]
    fn overwrite_skips_the_oldest_when_full() {
        let mut registers = Registers::new();
        let can = fifos(&mut registers, RxFifoMode::Overwrite);
        for fifo in FIFOS {
            for (get, index) in [(0, 1), (1, 2), (2, 0)] {
                set_status(can, fifo, ELEMENTS, get);
                assert_eq!(take_element(can, fifo, Ok), Ok(Some(index)));
                assert_eq!(acknowledged(can, fifo), u32::from(index));
            }
        }
    }

    /// Runs one take in overwrite mode. The FIFO starts with `start` (level, get index) and shows `during[n]` once read
    /// `n` is done. Returns the indices read and the result.
    fn overwritten_while_reading(
        start: (u8, u8),
        during: &[(u8, u8)],
    ) -> (Vec<u8>, Result<Option<u8>, Error>, u32) {
        let mut registers = Registers::new();
        let can = fifos(&mut registers, RxFifoMode::Overwrite);
        let fifo = RxFifo::Fifo1;
        set_status(can, fifo, start.0, start.1);
        let mut reads = Vec::new();
        let taken = take_element(can, fifo, |index| {
            if let Some(&(level, get)) = during.get(reads.len()) {
                set_status(can, fifo, level, get);
            }
            reads.push(index);
            Ok(index)
        });
        (reads, taken, acknowledged(can, fifo))
    }

    /// The FIFO fills up during the read: the controller may be writing the element, although no index moved.
    #[test]
    fn overwrite_reads_again_when_the_fifo_fills_up() {
        let (reads, taken, acknowledged) = overwritten_while_reading((2, 1), &[(3, 1)]);
        assert_eq!(reads, [1, 2]);
        assert_eq!(taken, Ok(Some(2)));
        assert_eq!(acknowledged, 2);
    }

    /// One overwrite during the read makes the element the oldest one, two overwrite it.
    #[test]
    fn overwrite_reads_again_when_the_get_index_moves() {
        for (moved_to, index) in [(1, 2), (2, 0)] {
            let (reads, taken, acknowledged) = overwritten_while_reading((3, 0), &[(3, moved_to)]);
            assert_eq!(reads, [1, index]);
            assert_eq!(taken, Ok(Some(index)));
            assert_eq!(acknowledged, u32::from(index));
        }
    }

    /// A frame that arrives during the read without filling the FIFO doesn't disturb it.
    #[test]
    fn overwrite_reads_once_while_there_is_room() {
        let (reads, taken, acknowledged) = overwritten_while_reading((1, 2), &[(2, 2)]);
        assert_eq!(reads, [2]);
        assert_eq!(taken, Ok(Some(2)));
        assert_eq!(acknowledged, 2);
    }

    /// Frames that keep arriving faster than an element is read end in an error, and nothing is acknowledged.
    #[test]
    fn overwrite_gives_up() {
        let (reads, taken, acknowledged) =
            overwritten_while_reading((3, 0), &[(3, 1), (3, 2), (3, 0), (3, 1), (3, 2)]);
        assert_eq!(reads, [1, 2, 0, 1]);
        assert_eq!(taken, Err(Error::RxFifoOverwritten));
        assert_eq!(acknowledged, UNTOUCHED);
    }

    /// Late frames between the last look at the FIFO and the acknowledge. The model puts the get index behind the
    /// acknowledged element and takes get = put as empty, as measured on the STM32G0B1
    /// (`overwrite_and_late_acknowledge` in `hil/rx_fifo`): 2 or more late frames may drop frames, which is an error.
    /// Everything else is none.
    #[test]
    fn frames_dropped_by_a_late_acknowledge_are_an_error() {
        let fifo = RxFifo::Fifo0;
        for elements in 2..=8 {
            for level in 1..=elements {
                for late in 0..elements {
                    let mut registers = Registers::new();
                    let can = fifos(&mut registers, RxFifoMode::Overwrite);
                    let mut before = Rxfs(0);
                    before.set_ffl(level);
                    before.set_ff(level == elements);
                    // The frames are numbered from 0, which is in element 0.
                    let index = u8::from(level == elements);
                    let frames = level + late;
                    let kept = (frames - 1 - index).min(elements);

                    let left = (frames - 1 - index) % elements;
                    let mut after = Rxfs(0);
                    after.set_ffl(left);
                    can.rxfs(fifo.nr()).write_value(after);
                    let result = acknowledge_overwritable(can, fifo, index, before);
                    let expected = if left < kept {
                        assert!(late >= 2);
                        Err(Error::RxFifoOverwritten)
                    } else {
                        Ok(())
                    };
                    assert_eq!(result, expected, "{level} of {elements}, {late} late");
                    assert_eq!(acknowledged(can, fifo), u32::from(index));
                }
            }
        }
    }

    /// Runs one take in overwrite mode from a full FIFO with get index 0. `finish` also gets the driver's registers.
    fn overwrite_with_finish(
        mut read: impl FnMut(Fdcan, u8),
        mut finish: impl FnMut(Fdcan, &dyn Fn()) -> bool,
    ) -> (Vec<u8>, Result<Option<u8>, Error>, u32) {
        let mut registers = Registers::new();
        let can = fifos(&mut registers, RxFifoMode::Overwrite);
        set_status(can, RxFifo::Fifo0, ELEMENTS, 0);
        let mut reads = Vec::new();
        let read = |index| {
            read(can, index);
            reads.push(index);
            Ok(index)
        };
        let finish = |acknowledge: &dyn Fn()| finish(can, acknowledge);
        let taken = super::take_element(can, RxFifo::Fifo0, read, finish);
        (reads, taken, acknowledged(can, RxFifo::Fifo0))
    }

    /// A reset that leaves the indices as before: the copy is dropped, and only the next one is acknowledged.
    #[test]
    fn overwrite_reads_again_after_a_reset() {
        let mut calls = 0;
        let (reads, taken, acknowledged) = overwrite_with_finish(
            |_, _| (),
            |can, acknowledge| {
                calls += 1;
                if calls == 1 {
                    // the FIFO starts again with one frame
                    set_status(can, RxFifo::Fifo0, 1, 0);
                    return false;
                }
                assert_eq!(can.rxfa(0).read().0, UNTOUCHED);
                acknowledge();
                true
            },
        );
        assert_eq!(calls, 2);
        assert_eq!(reads, [1, 0]);
        assert_eq!(taken, Ok(Some(0)));
        assert_eq!(acknowledged, 0);
    }

    /// `finish` is not asked about a copy that the controller may have overwritten, so it cannot acknowledge it.
    #[test]
    fn overwritten_copy_does_not_reach_finish() {
        let mut calls = 0;
        let (reads, taken, acknowledged) = overwrite_with_finish(
            |can, _| set_status(can, RxFifo::Fifo0, ELEMENTS, 1),
            |_, acknowledge| {
                calls += 1;
                always(acknowledge)
            },
        );
        assert_eq!(calls, 1);
        assert_eq!(reads, [1, 2]);
        assert_eq!(taken, Ok(Some(2)));
        assert_eq!(acknowledged, 2);
    }

    /// The level read back after the acknowledge decides, although `finish` returns true.
    #[test]
    fn frames_dropped_in_finish_are_an_error() {
        let (reads, taken, acknowledged) = overwrite_with_finish(
            |_, _| (),
            |can, acknowledge| {
                // what 2 late frames leave: get index = put index
                set_status(can, RxFifo::Fifo0, 0, 2);
                always(acknowledge)
            },
        );
        assert_eq!(reads, [1]);
        assert_eq!(taken, Err(Error::RxFifoOverwritten));
        assert_eq!(acknowledged, 1);
    }

    /// A torn header may ask for a longer buffer: only the error of an intact element counts.
    #[test]
    fn error_of_an_overwritten_element_is_dropped() {
        let mut registers = Registers::new();
        let can = fifos(&mut registers, RxFifoMode::Overwrite);
        let fifo = RxFifo::Fifo0;
        set_status(can, fifo, 2, 0);
        let taken = take_element(can, fifo, |index| {
            set_status(can, fifo, 3, 0);
            if index == 0 {
                Err(Error::BufferTooSmall)
            } else {
                Ok(index)
            }
        });
        assert_eq!(taken, Ok(Some(1)));
    }

    #[test]
    fn error_leaves_the_frame_in_the_fifo() {
        for mode in [RxFifoMode::Blocking, RxFifoMode::Overwrite] {
            let mut registers = Registers::new();
            let can = fifos(&mut registers, mode);
            for fifo in FIFOS {
                set_status(can, fifo, 1, 0);
                let taken = take_element(can, fifo, |_| Err::<(), _>(Error::BufferTooSmall));
                assert_eq!(taken, Err(Error::BufferTooSmall));
                assert_eq!(acknowledged(can, fifo), UNTOUCHED);
            }
        }
    }

    /// Lite: F0OM is bit 9 and F1OM bit 8 of RXGFC (0x80), and the filter settings there stay.
    #[cfg(not(feature = "h7"))]
    #[test]
    fn mode_in_rxgfc() {
        const LISTS: u32 = 28 << 16 | 8 << 24;
        let overwrite = RxFifoConfig::new(RxFifoMode::Overwrite);
        for (fifo, bit) in [(RxFifo::Fifo0, 1 << 9), (RxFifo::Fifo1, 1 << 8)] {
            let mut registers = Registers::new();
            let mut can = registers.can();
            let config = FdCanConfig::default().set_rx_fifo_config(fifo, overwrite);
            assert_eq!(can.apply_config(config), Ok(()));
            assert_eq!(can.can.rxgfc().read().0, LISTS | bit);
            // what leaving Config mode does
            assert_eq!(can.apply_config(can.config), Ok(()));
            assert_eq!(can.can.rxgfc().read().0, LISTS | bit);
            can.set_rx_fifo_config(fifo, RxFifoConfig::default());
            assert_eq!(can.can.rxgfc().read().0, LISTS);
        }
    }

    #[cfg(feature = "h7")]
    mod h7 {
        use super::*;
        use crate::{Interrupts, MessageRamLayout};

        /// A layout with FIFOs of these lengths at word 0x10 and 0x100.
        fn layout(fifo0: u8, fifo1: u8) -> MessageRamLayout {
            MessageRamLayout {
                rx_fifo0_addr: 0x10,
                rx_fifo0_len: fifo0,
                rx_fifo1_addr: 0x100,
                rx_fifo1_len: fifo1,
                ..MessageRamLayout::default()
            }
        }

        /// A driver that already has `layout`: applying it doesn't zero the message RAM, which the host has not.
        fn can_with(registers: &mut Registers, layout: MessageRamLayout) -> FdCan<ConfigMode> {
            let mut can = registers.can();
            can.config.layout = layout;
            can
        }

        fn level(level: u8) -> NonZeroU8 {
            NonZeroU8::new(level).unwrap()
        }

        /// FnOM bit 31, FnWM bits 30:24, FnS bits 22:16, FnSA bits 15:2 (RM0468 Rev 3 p. 2589).
        #[test]
        fn mode_and_watermark_in_rxfc() {
            let mut registers = Registers::new();
            let layout = layout(64, 8);
            let mut can = can_with(&mut registers, layout);
            let config = can
                .config
                .set_rx_fifo_config(
                    RxFifo::Fifo0,
                    RxFifoConfig::new(RxFifoMode::Blocking).with_watermark(level(64)),
                )
                .set_rx_fifo_config(
                    RxFifo::Fifo1,
                    RxFifoConfig::new(RxFifoMode::Overwrite).with_watermark(level(6)),
                );
            let expected: [u32; 2] = [
                64 << 24 | 64 << 16 | 0x10 << 2,
                1 << 31 | 6 << 24 | 8 << 16 | 0x100 << 2,
            ];
            // the second time is what leaving Config mode does
            for config in [config, config] {
                assert_eq!(can.apply_config(config), Ok(()));
                assert_eq!([0, 1].map(|n| can.can.rxfc(n).read().0), expected);
            }
            can.set_rx_fifo_config(RxFifo::Fifo1, RxFifoConfig::default());
            assert_eq!(can.can.rxfc(1).read().0, 8 << 16 | 0x100 << 2);
            assert_eq!(can.can.rxfc(0).read().0, expected[0]);
        }

        #[test]
        fn watermark_must_fit_the_fifo() {
            for (elements, watermark, fits) in [
                (8, 8, true),
                (8, 9, false),
                (1, 1, true),
                (0, 1, false),
                (64, 65, false),
            ] {
                for fifo in FIFOS {
                    let mut registers = Registers::new();
                    let layout = layout(elements, elements);
                    let mut can = can_with(&mut registers, layout);
                    let config = RxFifoConfig::default().with_watermark(level(watermark));
                    can.set_rx_fifo_config(fifo, config);
                    let expected = if fits {
                        Ok(())
                    } else {
                        Err(Error::RxFifoWatermarkOutOfRange)
                    };
                    assert_eq!(can.set_layout(layout), expected);
                    assert_eq!(can.apply_config(can.config), expected);
                }
            }
        }

        #[test]
        fn overwrite_needs_two_elements() {
            for (elements, expected) in [
                (0, Ok(())),
                (1, Err(Error::RxFifoTooShortToOverwrite)),
                (2, Ok(())),
            ] {
                for fifo in FIFOS {
                    let mut registers = Registers::new();
                    let layout = layout(elements, elements);
                    let mut can = can_with(&mut registers, layout);
                    can.set_rx_fifo_config(fifo, RxFifoConfig::new(RxFifoMode::Overwrite));
                    assert_eq!(can.set_layout(layout), expected);
                }
            }
        }

        /// RF0W is bit 1 and RF1W bit 5 of IR (RM0468 Rev 3 p. 2580).
        #[test]
        fn watermark_interrupts() {
            assert_eq!(Interrupts::rx_fifo_watermark(RxFifo::Fifo0).bits(), 1 << 1);
            assert_eq!(Interrupts::rx_fifo_watermark(RxFifo::Fifo1).bits(), 1 << 5);
        }
    }
}
