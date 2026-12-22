//! ECC errors of the message RAM (FEATURES.md E5), on STM32H72x and STM32H73x.
//!
//! Every word of the message RAM has 7 ECC bits: one wrong bit is corrected in the data that is read, two are only
//! detected (RM0468 Rev 3 p. 144). The RAMECC unit of the D2 domain watches the reads of the controller and of the CPU
//! alike. The interrupt flags the Bosch M_CAN has for this, IR.BEC and IR.BEU, are reserved bits on these chips (RM0468
//! Rev 3 p. 2578), so the errors have their own interrupt vector, `ECC`:
//!
//! ```ignore
//! #[interrupt]
//! fn ECC() {
//!     canzone::ram_errors::on_interrupt();
//! }
//!
//! // once, after the layouts are set
//! canzone::ram_errors::enable()?;
//! // then unmask the vector `ECC` in the NVIC
//! ```
//!
//! [FdCan::take_ram_error] then returns the errors in the words of an instance. It looks at the hardware too, so a
//! program that calls it regularly needs no interrupt. With the `stats` feature, the errors also count as
//! `CanEvent::RamErrorCorrected` and `CanEvent::RamErrorUncorrected` of the instance.
//!
//! # What the controller does, and how to recover
//!
//! * [Corrected](RamErrorKind::Corrected): the controller got the right data and goes on. The word in the RAM stays
//!   wrong, and a second wrong bit in it can't be corrected any more (AN5342 Rev 9, 4.1.2). Elements of FIFOs and buffers
//!   are written again with the next frame. Filters, and dedicated TX buffers that are only requested again, are
//!   written once, so give them fresh words at the next occasion, as below.
//! * [Uncorrected](RamErrorKind::Uncorrected): the controller got wrong data. An M_CAN that is told so stops with
//!   CCCR.INIT set (Bosch M_CAN user manual 3.3.1, IR.BEU), but RM0468 doesn't say that these chips do. Expect it to go
//!   on: a frame may have been sent or received with wrong data, or a filter may decide wrongly, until the word is
//!   written again.
//!
//! To recover, go to Config mode with [FdCan::into_config_mode], call [FdCan::rewrite_message_ram], set the filters
//! again and go back to the running mode. Write dedicated TX buffers again with [FdCan::write_tx_buffer_pend] before
//! the next [FdCan::tx_buffer_pend]. Other instances keep running.
//!
//! # Limits
//!
//! * An error shows up when its word is read, not when the bit flips.
//! * The unit keeps address and data only of errors on a read (RM0468 Rev 3 p. 148). An error found while a part of a
//!   word is written may come with the word of an earlier one. The driver itself writes only whole words.
//! * The unit keeps the address of one error. If several happen before they are handled, the others are lost, except
//!   that both [kinds](RamErrorKind) count in `stats`.
//! * The option byte CPUFREQ_BOOST switches ECC off for the TCM RAMs (RM0468 Rev 3 p. 140), or for all RAMs (p. 144):
//!   the manual says both. Don't rely on this module with the boost on.

use crate::message_ram_layout::{CLAIMS, Claims};
use crate::{ConfigMode, Error, FdCan, FdCanInstance};
use portable_atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

/// Monitor 3 of the RAMECC unit in the D2 domain, the one of the FDCAN RAM: unit at 0x4802_3000, monitor at 0x60
/// (RM0468 Rev 3, memory map and Table 11 p. 146).
const FDCAN_MONITOR: *mut u32 = 0x4802_3060 as *mut u32;

/// DBGMCU_IDC (RM0468 Rev 3 p. 3229).
const DBGMCU_IDC: *const u32 = 0x5C00_1000 as *const u32;

/// DEV_ID of STM32H72x and STM32H73x, bits 11:0 of DBGMCU_IDC. On other H7 parts the same monitor watches another RAM,
/// SRAM2 on STM32H742, H743, H750 and H753 (RM0433, ECC controller mapping).
const DEV_ID_H72X_H73X: u32 = 0x483;

/// What happened to the data that was read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RamErrorKind {
    /// One wrong bit. The reader got the right data, the word in the RAM is still wrong.
    Corrected,
    /// Two wrong bits. The reader got wrong data.
    Uncorrected,
}

/// An ECC error in the message RAM.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RamError {
    /// If both kinds happened since the last look, [RamErrorKind::Uncorrected]. [Self::word] is then the word of one of
    /// them.
    pub kind: RamErrorKind,
    /// The instance whose layout has the word, `None` if it is in no layout.
    pub instance: Option<FdCanInstance>,
    /// The word, counted from the start of the message RAM.
    pub word: u32,
    /// The data of the word, as the ECC controller reports it.
    pub data: u32,
}

/// Registers of a RAMECC monitor, as word offsets (RM0468 Rev 3 p. 148 to 150). Only 32-bit accesses are allowed.
#[derive(Clone, Copy)]
enum Register {
    /// MxCR
    Configuration = 0,
    /// MxSR
    Status = 1,
    /// MxFAR
    FailingAddress = 2,
    /// MxFDRL
    FailingData = 3,
}

/// MxCR: ECCELEN keeps address and data of an error; ECCDEBWIE, ECCDEIE and ECCSEIE interrupt on each kind (RM0468 Rev 3
/// p. 148). The enables in RAMECC_IER stay as they are: they are for all monitors at once (AN5342 Rev 9, 2.2).
const LATCH_AND_INTERRUPT: u32 = 0b1111 << 2;
/// MxSR.SEDCF: single error, corrected.
const SINGLE: u32 = 1 << 0;
/// MxSR.DEDF and DEBWDF: double error on a read, and on the read of a write narrower than a word.
const DOUBLE: u32 = 1 << 1 | 1 << 2;

/// The registers of one RAMECC monitor.
#[derive(Clone, Copy)]
struct Monitor(*mut u32);

impl Monitor {
    /// The monitor of the message RAM.
    fn fdcan() -> Self {
        // SAFETY: the registers of the monitor, always there on the parts `enable` accepts, and harmless to address
        // elsewhere: nothing is accessed before `enable` has checked the part.
        unsafe { Self::new(FDCAN_MONITOR) }
    }

    /// # Safety
    ///
    /// `registers` must be valid for volatile reads and writes of 4 words whenever the monitor is used.
    const unsafe fn new(registers: *mut u32) -> Self {
        Self(registers)
    }

    fn read(self, register: Register) -> u32 {
        // SAFETY: `new` was promised 4 valid words, and every register is one of them.
        unsafe { self.0.add(register as usize).read_volatile() }
    }

    fn write(self, register: Register, value: u32) {
        // SAFETY: as in `read`.
        unsafe { self.0.add(register as usize).write_volatile(value) }
    }

    /// Starts watching. Errors from before don't count: the RAM has no valid ECC bits until it is first written.
    fn start(self) {
        // rc_w0: a 0 clears, a 1 leaves the flag.
        self.write(Register::Status, 0);
        self.write(Register::Configuration, LATCH_AND_INTERRUPT);
    }

    /// Takes the errors since the last look: their status flags, the word and the data.
    fn take(self) -> Option<(u32, u32, u32)> {
        let flags = self.read(Register::Status) & (SINGLE | DOUBLE);
        if flags == 0 {
            return None;
        }
        let word = self.read(Register::FailingAddress);
        let data = self.read(Register::FailingData);
        // Only what was seen: another error may have set its flag since.
        self.write(Register::Status, (SINGLE | DOUBLE) & !flags);
        // The read waits for the write, so the interrupt line is low before the handler returns.
        _ = self.read(Register::Status);
        Some((flags, word, data))
    }
}

/// The last error of one instance that nobody has taken yet. Accessed in a critical section only.
struct Pending {
    /// One of the constants below.
    kind: AtomicU8,
    word: AtomicU32,
    data: AtomicU32,
}

impl Pending {
    const NONE: u8 = 0;
    const CORRECTED: u8 = 1;
    const UNCORRECTED: u8 = 2;

    const fn new() -> Self {
        Self {
            kind: AtomicU8::new(Self::NONE),
            word: AtomicU32::new(0),
            data: AtomicU32::new(0),
        }
    }

    /// Keeps `error`, unless it is a corrected one and an uncorrected one is waiting.
    fn put(&self, error: RamError) {
        let kind = match error.kind {
            RamErrorKind::Corrected => Self::CORRECTED,
            RamErrorKind::Uncorrected => Self::UNCORRECTED,
        };
        if kind >= self.kind.load(Ordering::Relaxed) {
            self.kind.store(kind, Ordering::Relaxed);
            self.word.store(error.word, Ordering::Relaxed);
            self.data.store(error.data, Ordering::Relaxed);
        }
    }

    fn take(&self, instance: FdCanInstance) -> Option<RamError> {
        let kind = match self.kind.swap(Self::NONE, Ordering::Relaxed) {
            Self::NONE => return None,
            Self::CORRECTED => RamErrorKind::Corrected,
            _ => RamErrorKind::Uncorrected,
        };
        Some(RamError {
            kind,
            instance: Some(instance),
            word: self.word.load(Ordering::Relaxed),
            data: self.data.load(Ordering::Relaxed),
        })
    }
}

/// What the interrupt handler and the drivers of all instances share.
struct RamErrors {
    /// Whether [enable] succeeded. The monitor is not touched before.
    enabled: AtomicBool,
    pending: [Pending; FdCanInstance::COUNT],
}

static RAM_ERRORS: RamErrors = RamErrors::new();

impl RamErrors {
    const fn new() -> Self {
        Self {
            enabled: AtomicBool::new(false),
            pending: [const { Pending::new() }; FdCanInstance::COUNT],
        }
    }

    /// See [enable].
    fn enable(&self, dev_id: u32, monitor: Monitor) -> Result<(), Error> {
        if dev_id != DEV_ID_H72X_H73X {
            return Err(Error::RamEccNotMonitored);
        }
        critical_section::with(|_| {
            // Still running if enabled before, unless the D2 domain lost its registers since.
            if monitor.read(Register::Configuration) != LATCH_AND_INTERRUPT {
                monitor.start();
            }
            self.enabled.store(true, Ordering::Relaxed);
        });
        Ok(())
    }

    /// Moves an error from the monitor to the instance that has the word in `claims`, and counts it with `count`.
    fn collect(
        &self,
        monitor: Monitor,
        claims: &Claims,
        count: impl Fn(FdCanInstance, RamErrorKind),
    ) -> Option<RamError> {
        critical_section::with(|_| {
            if !self.enabled.load(Ordering::Relaxed) {
                return None;
            }
            let (flags, word, data) = monitor.take()?;
            // The failing address counts words from the start of the RAM (AN5342 Rev 9, 4.1.3), like the layouts.
            let instance = claims.owner(word as usize);
            let error = RamError {
                kind: if flags & DOUBLE != 0 {
                    RamErrorKind::Uncorrected
                } else {
                    RamErrorKind::Corrected
                },
                instance,
                word,
                data,
            };
            if let Some(instance) = instance {
                self.pending[instance as usize].put(error);
                if flags & SINGLE != 0 {
                    count(instance, RamErrorKind::Corrected);
                }
                if flags & DOUBLE != 0 {
                    count(instance, RamErrorKind::Uncorrected);
                }
            }
            Some(error)
        })
    }

    fn take(&self, instance: FdCanInstance) -> Option<RamError> {
        critical_section::with(|_| self.pending[instance as usize].take(instance))
    }
}

/// Starts watching the message RAM of all instances. Calling it again changes nothing while the monitor runs.
///
/// Errors from before don't count. Set the layouts first: a word has no valid ECC bits until it is first written, which
/// [FdCan::set_layout] does. The interrupt vector `ECC` is shared by the monitors of all RAMs and stays masked: unmask
/// it after this call, with a handler that calls [on_interrupt], or poll with [FdCan::take_ram_error].
///
/// Returns [Error::RamEccNotMonitored] on parts other than STM32H72x and STM32H73x.
pub fn enable() -> Result<(), Error> {
    // SAFETY: a register every STM32H7 has at this address, reading it changes nothing.
    let idc = unsafe { DBGMCU_IDC.read_volatile() };
    RAM_ERRORS.enable(idc & 0xFFF, Monitor::fdcan())
}

/// Interrupt handler. Call it from the vector `ECC`.
///
/// Returns the error for logging, `None` if the interrupt came from another RAM or before [enable]. An error in the
/// words of an instance is also kept for [FdCan::take_ram_error]. One in words of no layout harms nothing.
pub fn on_interrupt() -> Option<RamError> {
    RAM_ERRORS.collect(Monitor::fdcan(), &CLAIMS, crate::stats::ram_error)
}

impl<M> FdCan<M> {
    /// The last ECC error in this instance's part of the message RAM since the previous call, an uncorrected one before
    /// a corrected one (FEATURES.md E5). `None` until [enable] was called.
    ///
    /// The [module](self) says what the error means for the running controller and how to recover.
    pub fn take_ram_error(&mut self) -> Option<RamError> {
        // An error of another instance found here waits for that one, one in words of no layout is dropped.
        _ = on_interrupt();
        RAM_ERRORS.take(self.instance)
    }
}

impl FdCan<ConfigMode> {
    /// Writes 0 to every message RAM word of this instance's layout, which gives each valid ECC bits again, and drops
    /// the [error](Self::take_ram_error) waiting for it (FEATURES.md E5).
    ///
    /// The layout stays, the words of other instances are not touched. All filters are off afterwards: set them again.
    /// Frames in dedicated RX and TX buffers are lost: write a TX buffer again before [FdCan::tx_buffer_pend].
    ///
    /// Also needed after the message RAM lost its content while the program went on, as when the D2 domain was in
    /// Standby.
    pub fn rewrite_message_ram(&mut self) {
        self.clear_elements(self.config.layout.region());
        _ = self.take_ram_error();
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::FdCanInstance::{FdCan1, FdCan2, FdCan3};
    use core::cell::RefCell;
    use std::vec::Vec;

    const SR: usize = Register::Status as usize;
    const FAR: usize = Register::FailingAddress as usize;
    const FDRL: usize = Register::FailingData as usize;

    /// FDCAN1 has words 0 to 99, FDCAN3 100 to 199, FDCAN2 none.
    fn claims() -> Claims {
        let claims = Claims::new();
        assert_eq!(claims.claim(FdCan1, 0..100), Ok(()));
        assert_eq!(claims.claim(FdCan3, 100..200), Ok(()));
        claims
    }

    /// A monitor in RAM. Its status register keeps what is written, the hardware would clear the flags written as 0.
    struct Fake {
        registers: [u32; 4],
        errors: RamErrors,
        counted: RefCell<Vec<(FdCanInstance, RamErrorKind)>>,
    }

    impl Fake {
        fn new() -> Self {
            Self {
                registers: [0; 4],
                errors: RamErrors::new(),
                counted: RefCell::new(Vec::new()),
            }
        }

        fn enabled() -> Self {
            let mut fake = Self::new();
            assert_eq!(fake.enable(DEV_ID_H72X_H73X), Ok(()));
            fake
        }

        fn enable(&mut self, dev_id: u32) -> Result<(), Error> {
            // SAFETY: 4 words that outlive the monitor.
            let monitor = unsafe { Monitor::new(self.registers.as_mut_ptr()) };
            self.errors.enable(dev_id, monitor)
        }

        /// An error happens and the interrupt handler runs.
        fn error(&mut self, flags: u32, word: u32, data: u32) -> Option<RamError> {
            self.registers[SR] = flags;
            self.registers[FAR] = word;
            self.registers[FDRL] = data;
            self.collect()
        }

        fn collect(&mut self) -> Option<RamError> {
            // SAFETY: 4 words that outlive the monitor.
            let monitor = unsafe { Monitor::new(self.registers.as_mut_ptr()) };
            self.errors.collect(monitor, &claims(), |instance, kind| {
                self.counted.borrow_mut().push((instance, kind));
            })
        }
    }

    /// RM0468 Rev 3 p. 148: ECCELEN bit 5, ECCDEBWIE 4, ECCDEIE 3, ECCSEIE 2.
    #[test]
    fn enable_clears_old_flags_and_starts() {
        let mut fake = Fake::new();
        fake.registers = [0, 0b111, 5, 6];
        assert_eq!(fake.enable(0x483), Ok(()));
        assert_eq!(fake.registers, [0b11_1100, 0, 5, 6]);
    }

    /// The second call must not lose an error that came in between.
    #[test]
    fn enabling_twice_keeps_the_flags() {
        let mut fake = Fake::enabled();
        fake.registers[SR] = SINGLE;
        assert_eq!(fake.enable(0x483), Ok(()));
        assert_eq!(fake.registers[SR], SINGLE);
        // as after Standby of the D2 domain
        fake.registers = [0, SINGLE, 0, 0];
        assert_eq!(fake.enable(0x483), Ok(()));
        assert_eq!(fake.registers, [LATCH_AND_INTERRUPT, 0, 0, 0]);
    }

    /// 0x450 are STM32H742, H743, H750 and H753, which have another RAM at this monitor.
    #[test]
    fn other_parts_are_refused_and_not_touched() {
        for dev_id in [0x450, 0x482, 0] {
            let mut fake = Fake::new();
            fake.registers = [0, SINGLE, 0, 0];
            assert_eq!(fake.enable(dev_id), Err(Error::RamEccNotMonitored));
            assert_eq!(fake.collect(), None);
            assert_eq!(fake.registers, [0, SINGLE, 0, 0]);
        }
    }

    #[test]
    fn no_flag_is_no_error() {
        let mut fake = Fake::enabled();
        // address and data of an old error stay in the registers
        assert_eq!(fake.error(0, 7, 8), None);
        assert_eq!(fake.errors.take(FdCan1), None);
        assert!(fake.counted.borrow().is_empty());
    }

    /// Each status flag, for a word of FDCAN3: only that flag is cleared, and only that instance hears of it.
    #[test]
    fn an_error_goes_to_the_owner_of_the_word() {
        for (flag, kind) in [
            (0b001, RamErrorKind::Corrected),
            (0b010, RamErrorKind::Uncorrected),
            (0b100, RamErrorKind::Uncorrected),
        ] {
            let mut fake = Fake::enabled();
            let expected = RamError {
                kind,
                instance: Some(FdCan3),
                word: 100,
                data: 0x1234_5678,
            };
            assert_eq!(fake.error(flag, 100, 0x1234_5678), Some(expected));
            assert_eq!(fake.registers[SR], 0b111 & !flag);
            assert_eq!(*fake.counted.borrow(), [(FdCan3, kind)]);
            assert_eq!(fake.errors.take(FdCan1), None);
            assert_eq!(fake.errors.take(FdCan2), None);
            assert_eq!(fake.errors.take(FdCan3), Some(expected));
            assert_eq!(fake.errors.take(FdCan3), None);
        }
    }

    /// Both kinds in one interrupt: reported as the worse one, both count.
    #[test]
    fn both_kinds_at_once() {
        let mut fake = Fake::enabled();
        let error = fake.error(SINGLE | DOUBLE, 99, 1).unwrap();
        assert_eq!(error.kind, RamErrorKind::Uncorrected);
        assert_eq!(error.instance, Some(FdCan1));
        assert_eq!(fake.registers[SR], 0);
        assert_eq!(
            *fake.counted.borrow(),
            [
                (FdCan1, RamErrorKind::Corrected),
                (FdCan1, RamErrorKind::Uncorrected)
            ]
        );
    }

    /// Words of no layout, also past the end of the RAM: returned to the handler, kept for nobody.
    #[test]
    fn an_error_outside_the_layouts() {
        for word in [200, 2559, 2560, u32::MAX] {
            let mut fake = Fake::enabled();
            let error = fake.error(SINGLE, word, 0).unwrap();
            assert_eq!((error.instance, error.word), (None, word));
            assert!(fake.counted.borrow().is_empty());
            for instance in [FdCan1, FdCan2, FdCan3] {
                assert_eq!(fake.errors.take(instance), None);
            }
        }
    }

    /// Of several errors nobody took, the newest is kept, but a corrected one never hides an uncorrected one.
    #[test]
    fn an_uncorrected_error_is_not_hidden() {
        let mut fake = Fake::enabled();
        fake.error(SINGLE, 1, 0);
        fake.error(SINGLE, 2, 0);
        assert_eq!(fake.errors.take(FdCan1).unwrap().word, 2);

        fake.error(SINGLE, 1, 0);
        fake.error(DOUBLE, 2, 0);
        fake.error(SINGLE, 3, 0);
        // another instance's error changes nothing here
        fake.error(DOUBLE, 150, 0);
        let error = fake.errors.take(FdCan1).unwrap();
        assert_eq!((error.kind, error.word), (RamErrorKind::Uncorrected, 2));
        assert_eq!(fake.errors.take(FdCan3).unwrap().word, 150);

        // taken, so a corrected one is news again
        fake.error(SINGLE, 4, 0);
        assert_eq!(fake.errors.take(FdCan1).unwrap().word, 4);
        assert_eq!(fake.counted.borrow().len(), 7);
    }
}
