use crate::config::{ClockDivider, FdCanConfig};
use crate::pac;
#[cfg(feature = "rcc")]
use crate::pac::RCC_REGISTER_BLOCK_ADDR;
use crate::pac::{
    FDCAN_MSGRAM_ADDR, FDCAN_MSGRAM_LEN_WORDS, FDCAN1_REGISTER_BLOCK_ADDR,
    FDCAN2_REGISTER_BLOCK_ADDR,
};
use core::marker::PhantomData;
use static_cell::StaticCell;

pub struct FdCan<M> {
    pub(crate) can: pac::fdcan::Fdcan,
    pub(crate) instance: FdCanInstance,
    pub(crate) config: FdCanConfig,
    pub(crate) _mode: PhantomData<M>,
}

/// Allows for Transmit Operations
pub trait Transmit {}

/// Allows for Receive Operations
pub trait Receive {}

/// A mode the instance takes part in bus traffic in (everything after Config mode): it can go back to
/// [ConfigMode] with [FdCan::into_config_mode].
pub trait Operating {}

/// Allows for the FdCan Instance to enter ConfigMode or for it's clock to be disabled.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PoweredDownMode;

/// Allows for the configuration for the Instance
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ConfigMode;

/// This mode can be used for a “Hot Selftest” meaning the FDCAN can be tested without
/// affecting a running CAN system connected to the FDCAN_TX and FDCAN_RX pins. In this
/// mode, FDCAN_RX pin is disconnected from the FDCAN and FDCAN_TX pin is held
/// recessive.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct InternalLoopbackMode;
impl Operating for InternalLoopbackMode {}
impl Transmit for InternalLoopbackMode {}
impl Receive for InternalLoopbackMode {}

/// This mode is provided for hardware self-test. To be independent of external stimulation,
/// the FDCAN ignores acknowledge errors (recessive bit sampled in the acknowledgement slot of a
/// data / remote frame) in Loop Back mode. In this mode, the FDCAN performs internal
/// feedback from its transmitted output to its receiver input. The actual value of the FDCAN_RX
/// input pin is disregarded by the FDCAN. The transmitted messages can be monitored at the
/// FDCAN_TX transmit pin.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ExternalLoopbackMode;
impl Operating for ExternalLoopbackMode {}
impl Transmit for ExternalLoopbackMode {}
impl Receive for ExternalLoopbackMode {}

/// The normal use of the FdCan instance after configurations
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct NormalOperationMode;
impl Operating for NormalOperationMode {}
impl Transmit for NormalOperationMode {}
impl Receive for NormalOperationMode {}

/// In Restricted operation mode, the node is able to receive data and remote frames and to give
/// acknowledgement to valid frames, but it does not send data frames, remote frames, active error
/// frames, or overload frames. In case of an error condition or overload condition, it does not
/// send dominant bits, instead it waits for the occurrence of bus idle condition to resynchronize
/// itself to the CAN communication. The error counters for transmitting and receive are frozen while
/// error logging (can_errors) is active.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RestrictedOperationMode;
impl Operating for RestrictedOperationMode {}
impl Receive for RestrictedOperationMode {}

///  In Bus monitoring mode (for more details refer to ISO11898-1, 10.12 Bus monitoring),
/// the FDCAN is able to receive valid data frames and valid remote frames, but cannot start a
/// transmission. In this mode, it sends only recessive bits on the CAN bus. If the FDCAN is
/// required to send a dominant bit (ACK bit, overload flag, active error flag), the bit is
/// rerouted internally so that the FDCAN can monitor it, even if the CAN bus remains in recessive
/// state. In Bus monitoring mode, the TXBRP register is held in reset state. The Bus monitoring
/// mode can be used to analyze the traffic on a CAN bus without affecting it by the transmission
/// of dominant bits.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BusMonitoringMode;
impl Operating for BusMonitoringMode {}
impl Receive for BusMonitoringMode {}

/// Normal operation with write access to the TEST register (CCCR.TEST): the TX pin can be overridden with
/// [FdCan::set_tx_pin] and the RX pin read with [FdCan::rx_pin].
///
/// Test mode must be used for production tests or self-test only. The software control for
/// FDCAN_TX pin interferes with all CAN protocol functions. It is not recommended to use test
/// modes for application.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TestMode;
impl Operating for TestMode {}
impl Transmit for TestMode {}
impl Receive for TestMode {}

/// Who drives the TX pin in [TestMode] (TEST.TX, Bosch M_CAN user manual "Test Register").
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TxPinControl {
    /// The CAN core (normal operation).
    Core,
    /// The sample point is shown on the pin.
    SamplePoint,
    /// Held dominant. Disturbs the bus.
    Dominant,
    /// Held recessive: the node never drives the bus, while the core still sees the real bus level.
    /// Note: a frame requested in this state doesn't fail with a Bit0 error. On STM32H725 the core stays
    /// "transmitter" at the start of frame and counts no errors (`hil/b135` `test_mode`).
    Recessive,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    PeripheralTaken,
    /// The oscillator or PLL output selected as FDCAN kernel clock is off or not ready yet.
    ClockSourceIsDisabled,
    CoreCommunicationFailed,
    UnsupportedCoreVersion,
    /// The controller didn't reach the requested mode in time.
    ///
    /// When no instance ever leaves Config mode on an H7, its kernel clock may be missing although the selected source
    /// runs. The FDCANSEL switch needs a clock on both its old and its new input to change over (RM0468 Rev 3 p. 352),
    /// and it stays on the old input over a system reset (seen on an STM32H725). So a firmware that takes the clock from
    /// PLL1_Q gets none after one that took it from PLL2_Q, until PLL2_Q runs again or the power was off. Start the old
    /// source too, or let the bootloader and all firmwares of a board use the same one.
    Timeout,
    /// Not all instances where returned to FdCanInstances prior to clock disabling (one clock feeds all instances).
    MissingInstance,
    /// A [TxBufferIdx](crate::TxBufferIdx), [TxRequest](crate::TxRequest) or message RAM layout of another CAN instance.
    WrongInstance,
    /// The message RAM layout shares words with the layout another instance has set. Build a new one with
    /// `FdCan::layout_builder`.
    LayoutOverlaps,
    /// The part has no ECC monitor for the message RAM. Among the H7, STM32H72x and STM32H73x have one.
    RamEccNotMonitored,
    TxBufferIndexOutOfRange,
    /// The RX FIFO get index points outside the FIFO configured in the layout.
    RxFifoIndexOutOfRange,
    /// The watermark of an RX FIFO is above the number of elements the layout gives it: it would never be reached.
    RxFifoWatermarkOutOfRange,
    /// An RX FIFO in overwrite mode needs at least 2 elements, see [crate::rx_fifo_config].
    RxFifoTooShortToOverwrite,
    /// Overwrite mode: frames arrived faster than one could be read, and none is returned. Read again. If the core was
    /// halted during the read, the frames in the FIFO are lost too, see [crate::rx_fifo_config].
    RxFifoOverwritten,
    /// The message RAM layout has no dedicated RX buffer with this index.
    RxBufferIndexOutOfRange,
    WrongDataSize,
    /// The TX FIFO / queue has no free element (lite cores: 3 elements).
    TxQueueFull,
    /// The TX buffer still holds a pending frame.
    TxBufferPending,
    /// The dedicated TX buffer holds no frame: none was written since the message RAM of the instance was zeroed.
    TxBufferNotWritten,
    /// The TX buffer was requested at least twice since this [TxRequest](crate::TxRequest).
    TxRequestExpired,
    /// Another frame went into the TX FIFO since this one was [prepared](FdCan::prepare_transmit), or the message RAM was
    /// cleared.
    PreparedTxTaken,
    /// The wait needs an interrupt source that is not enabled.
    InterruptDisabled,
    /// The instance was reset while it was in [SleepMode](crate::SleepMode), its registers lost their settings. Go on
    /// with [into_config_mode](FdCan::into_config_mode).
    RegistersReset,
    /// The FDCAN was reset and lost its clock divider, which only FDCAN1 can restore: bring that to Config mode first.
    ClockDividerLost,
    /// The message RAM layout has no TX FIFO (H7: `allocate_fifo_or_queue(0)`).
    NoTxFifo,
    /// A frame has a marker, but the message RAM layout has no TX event FIFO (H7: `allocate_tx_event_fifo_buffers(0)`).
    NoTxEventFifo,
    /// A frame with this marker is still in the [TxQueueTimes](crate::TxQueueTimes).
    TxMarkerInUse,
    /// The [TxQueueTimes](crate::TxQueueTimes) holds as many frames as it can.
    TxQueueTimesFull,
    /// The TX event FIFO get index points outside the FIFO.
    TxEventIndexOutOfRange,
    /// The filter index lies outside the filter list of the layout.
    FilterIndexOutOfRange,
    /// A range filter with `from > to`, or a mask wider than the ID.
    InvalidFilter,
    /// The buffer passed to a receive function is shorter than the received data. The frame stays in the FIFO
    /// or RX buffer.
    BufferTooSmall,
}

pub(crate) enum LoopbackMode {
    None,
    Internal,
    External,
}

/// All FDCAN instances and an entry point for this driver.
/// Clock, enable and reset are the same for all of them, so it's only possible to enable or disable if all instances are present.
///
/// With the `rcc` feature (default) this driver enables, resets and disables the FDCAN clock itself
/// ([take_enabled](Self::take_enabled), [disable](Self::disable)). Without it, RCC is left to the HAL: enable and
/// reset the FDCAN clock there (e.g. `embassy_stm32::rcc::enable_and_reset::<FDCAN1>()`), then use
/// [take](Self::take).
pub struct FdCanInstances {
    fdcan1: Option<FdCan<PoweredDownMode>>,
    // TODO: make second/third channel optional to conserve memory?
    fdcan2: Option<FdCan<PoweredDownMode>>,
    #[cfg(any(feature = "h7", feature = "g4"))]
    fdcan3: Option<FdCan<PoweredDownMode>>,

    #[cfg(feature = "rcc")]
    rcc: pac::rcc::Rcc,
}

/// FDCAN instance number as an enum
///
/// The `g4` feature covers all of STM32G4 and always has three instances, but not every part does (chip metadata in
/// stm32-data): G431 and G441 have only FDCAN1, G471, G491 and G4A1 have FDCAN1 and FDCAN2, G473, G474, G483 and G484
/// have all three. Don't take an instance the part lacks.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FdCanInstance {
    FdCan1,
    FdCan2,
    #[cfg(any(feature = "h7", feature = "g4"))]
    FdCan3,
}

impl FdCanInstance {
    /// Instances of the chip family, for state kept per instance (`instance as usize` is below it).
    #[cfg(any(feature = "h7", feature = "g4"))]
    pub(crate) const COUNT: usize = 3;
    #[cfg(not(any(feature = "h7", feature = "g4")))]
    pub(crate) const COUNT: usize = 2;

    pub(crate) fn regs(self) -> pac::fdcan::Fdcan {
        let addr = match self {
            FdCanInstance::FdCan1 => FDCAN1_REGISTER_BLOCK_ADDR,
            FdCanInstance::FdCan2 => FDCAN2_REGISTER_BLOCK_ADDR,
            #[cfg(any(feature = "h7", feature = "g4"))]
            FdCanInstance::FdCan3 => pac::FDCAN3_REGISTER_BLOCK_ADDR,
        };
        // SAFETY: the register block of this instance.
        unsafe { pac::fdcan::Fdcan::from_ptr(addr) }
    }
}

#[cfg(feature = "h7")]
type NewResult = (
    FdCanInstances,
    crate::message_ram_builder::MessageRamBuilder<
        crate::message_ram_builder::RamBuilderInitialState,
    >,
);
#[cfg(not(feature = "h7"))]
type NewResult = FdCanInstances;

static PERIPHERAL_TAKEN: StaticCell<()> = StaticCell::new();

impl FdCanInstances {
    /// Creates FDCAN instances in powered down state (with the `rcc` feature, the clock enable flag is cleared
    /// in RCC as well).
    /// This method can be called only once, otherwise Error::PeripheralTaken is returned.
    pub fn new() -> Result<NewResult, Error> {
        if PERIPHERAL_TAKEN.try_init(()).is_none() {
            return Err(Error::PeripheralTaken);
        }

        let fdcan1_regs = FdCanInstance::FdCan1.regs();
        let fdcan2_regs = FdCanInstance::FdCan2.regs();
        #[cfg(any(feature = "h7", feature = "g4"))]
        let fdcan3_regs = FdCanInstance::FdCan3.regs();

        #[cfg(feature = "h7")]
        let ram_builder = crate::message_ram_builder::message_ram_builder();

        let mut s = Self::empty();

        #[cfg(feature = "rcc")]
        pac::rcc_fdcan::set_enabled(s.rcc, false);

        let fdcan1 = FdCan {
            can: fdcan1_regs,
            instance: FdCanInstance::FdCan1,
            config: FdCanConfig::default(),
            _mode: PhantomData,
        };
        let fdcan2 = FdCan {
            can: fdcan2_regs,
            instance: FdCanInstance::FdCan2,
            config: FdCanConfig::default(),
            _mode: PhantomData,
        };
        #[cfg(any(feature = "h7", feature = "g4"))]
        let fdcan3 = FdCan {
            can: fdcan3_regs,
            instance: FdCanInstance::FdCan3,
            config: FdCanConfig::default(),
            _mode: PhantomData,
        };
        s.fdcan1 = Some(fdcan1);
        s.fdcan2 = Some(fdcan2);
        #[cfg(any(feature = "h7", feature = "g4"))]
        {
            s.fdcan3 = Some(fdcan3);
        }
        #[cfg(feature = "h7")]
        let r = Ok((s, ram_builder));
        #[cfg(not(feature = "h7"))]
        let r = Ok(s);
        r
    }

    /// There is no need to keep FdCanInstances around if all instances were taken from it, but if clocks need to be disabled, then
    /// this method can be used to re-create it.
    pub fn empty() -> Self {
        Self {
            fdcan1: None,
            fdcan2: None,
            #[cfg(any(feature = "h7", feature = "g4"))]
            fdcan3: None,
            #[cfg(feature = "rcc")]
            rcc: unsafe { pac::rcc::Rcc::from_ptr(RCC_REGISTER_BLOCK_ADDR) },
        }
    }

    /// Enable clock and reset all FDCAN instances if not already and take the requested instance out of this struct.
    #[cfg(feature = "rcc")]
    pub fn take_enabled(
        &mut self,
        instance: FdCanInstance,
    ) -> Result<FdCan<PoweredDownMode>, Error> {
        if !pac::rcc_fdcan::is_enabled(self.rcc) {
            self.enable_reset()?;
        }

        self.take(instance)
    }

    /// Take the requested instance out of this struct without touching RCC.
    ///
    /// The FDCAN clock must already be enabled (and the peripheral reset), e.g. by the HAL. If it is not,
    /// [into_config_mode](FdCan::into_config_mode) fails with [Error::CoreCommunicationFailed].
    pub fn take(&mut self, instance: FdCanInstance) -> Result<FdCan<PoweredDownMode>, Error> {
        match instance {
            FdCanInstance::FdCan1 => self.fdcan1.take().ok_or(Error::PeripheralTaken),
            FdCanInstance::FdCan2 => self.fdcan2.take().ok_or(Error::PeripheralTaken),
            #[cfg(any(feature = "h7", feature = "g4"))]
            FdCanInstance::FdCan3 => self.fdcan3.take().ok_or(Error::PeripheralTaken),
        }
    }

    /// Disable clock for all instances if they are all present, otherwise return MissingInstances error.
    #[cfg(feature = "rcc")]
    pub fn disable(&mut self) -> Result<(), Error> {
        if !self.all_present() {
            return Err(Error::MissingInstance);
        }

        pac::rcc_fdcan::set_enabled(self.rcc, false);

        Ok(())
    }

    /// Put back an instance in [PoweredDownMode](PoweredDownMode), if it is not in this state yet, call into_powered_down_mode() and wait for it to finish.
    ///
    /// It returns to the place of the [instance](FdCan::instance) the driver holds. That place is free: only one driver
    /// exists per instance, as [new](Self::new) succeeds once.
    pub fn put_back(&mut self, fdcan: FdCan<PoweredDownMode>) {
        match fdcan.instance {
            FdCanInstance::FdCan1 => self.fdcan1 = Some(fdcan),
            FdCanInstance::FdCan2 => self.fdcan2 = Some(fdcan),
            #[cfg(any(feature = "h7", feature = "g4"))]
            FdCanInstance::FdCan3 => self.fdcan3 = Some(fdcan),
        }
    }

    /// Divides the FDCAN kernel clock of **all** instances by `divider` (FEATURES.md M7). Not divided after reset.
    ///
    /// The divider belongs to FDCAN1 and can only be written while FDCAN1 is in Config mode, so every instance must be
    /// present ([Error::MissingInstance]): set it before taking the first one, or put all of them back first. With the
    /// `rcc` feature the FDCAN clock is enabled if it is off. The divider lasts until [disable](Self::disable): the next
    /// [take_enabled](Self::take_enabled) resets the FDCAN, so set it again then. After any other reset FDCAN1 restores it
    /// when it enters Config mode from sleep or power-down, and the other instances fail with [Error::ClockDividerLost]
    /// before that.
    ///
    /// - Bit timings count in the divided clock: give
    ///   [BitTimingCalculator](crate::bit_timing::BitTimingCalculator) the kernel clock divided by
    ///   [ClockDivider::divisor].
    /// - The divided clock must not be faster than the APB clock of the FDCAN (RM0468 Rev 3 p. 2530), on G4 it must be
    ///   slower (RM0440 Rev 9 p. 1957). This is not checked.
    /// - G0, G4: register CKDIV (RM0444 Rev 6 p. 1243, RM0440 Rev 9 p. 2012). H7: the clock calibration unit, which is
    ///   set to bypass (RM0468 Rev 3 p. 2628).
    pub fn set_clock_divider(&mut self, divider: ClockDivider) -> Result<(), Error> {
        if !self.all_present() {
            return Err(Error::MissingInstance);
        }
        #[cfg(feature = "rcc")]
        if !pac::rcc_fdcan::is_enabled(self.rcc) {
            self.enable_reset()?;
        }
        let fdcan1 = self.fdcan1.take().ok_or(Error::MissingInstance)?;
        let (result, fdcan1) = fdcan1.divide_clock(divider);
        self.fdcan1 = Some(fdcan1);
        result
    }

    fn all_present(&self) -> bool {
        #[cfg(any(feature = "h7", feature = "g4"))]
        let all = self.fdcan1.is_some() && self.fdcan2.is_some() && self.fdcan3.is_some();
        #[cfg(feature = "g0")]
        let all = self.fdcan1.is_some() && self.fdcan2.is_some();
        all
    }

    /// Enables the FDCAN clock and resets all instances (they share one clock and reset line).
    #[cfg(feature = "rcc")]
    #[inline]
    fn enable_reset(&mut self) -> Result<(), Error> {
        if !self.all_present() {
            return Err(Error::MissingInstance);
        }

        #[cfg(feature = "defmt")]
        defmt::debug!(
            "FDCAN clock source: {}",
            pac::rcc_fdcan::kernel_clock(self.rcc)
        );
        if !self.kernel_clock_running() {
            return Err(Error::ClockSourceIsDisabled);
        }

        pac::rcc_fdcan::set_reset(self.rcc, true);
        pac::rcc_fdcan::set_enabled(self.rcc, true);
        cortex_m::asm::delay(crate::CLOCK_DOMAIN_SYNCHRONIZATION_DELAY);
        // DSB for good measure
        cortex_m::asm::dsb();
        pac::rcc_fdcan::set_reset(self.rcc, false);
        crate::power::forget_clock_divider();

        Ok(())
    }

    /// Whether the oscillator / PLL output selected as FDCAN kernel clock is enabled and ready (RM0444 RCC_CCIPR2,
    /// RM0440 RCC_CCIPR). The two code the same sources differently, the generated `Fdcansel` covers that.
    ///
    /// Ready flags in RCC_CR: RM0444 Rev 6 p. 174 (PLLRDY) and p. 175 (HSERDY), RM0440 Rev 9 p. 287. HSERDY stays set
    /// for 6 HSE cycles after HSEON is cleared (RM0444), so the enable bit counts too.
    #[cfg(all(feature = "rcc", any(feature = "g0", feature = "g4")))]
    fn kernel_clock_running(&self) -> bool {
        use crate::pac::rcc::vals::Fdcansel;
        let cr = self.rcc.cr().read();
        match pac::rcc_fdcan::kernel_clock(self.rcc) {
            Fdcansel::PCLK1 => true,
            Fdcansel::PLL1_Q => self.rcc.pllcfgr().read().pllqen() && cr.pllrdy(),
            Fdcansel::HSE => cr.hseon() && cr.hserdy(),
            Fdcansel::_RESERVED_3 => false,
        }
    }

    /// Whether the oscillator / PLL output selected as FDCAN kernel clock is enabled and ready (RM0468 RCC_D2CCIP1R).
    ///
    /// The DIVQxEN bits are set after reset (RM0468 Rev 3 p. 379 and 380), so only PLLxRDY (RCC_CR, p. 363) shows that
    /// the PLL runs. HSERDY is on p. 364.
    #[cfg(all(feature = "rcc", feature = "h7"))]
    fn kernel_clock_running(&self) -> bool {
        use crate::pac::rcc::vals::Fdcansel;
        let cr = self.rcc.cr().read();
        match pac::rcc_fdcan::kernel_clock(self.rcc) {
            Fdcansel::HSE => cr.hseon() && cr.hserdy(),
            Fdcansel::PLL1_Q => self.rcc.pllcfgr().read().divqen(0) && cr.pllrdy(0),
            Fdcansel::PLL2_Q => self.rcc.pllcfgr().read().divqen(1) && cr.pllrdy(1),
            Fdcansel::_RESERVED_3 => false,
        }
    }
}

impl<M> FdCan<M> {
    /// The FDCAN instance this driver holds, e.g. for a wrapper that routes the instance's interrupt to its wakers.
    pub const fn instance(&self) -> FdCanInstance {
        self.instance
    }

    #[inline]
    pub(crate) fn check_core(&self) -> Result<(), Error> {
        if self.can.endn().read().0 != 0x87654321_u32 {
            return Err(Error::CoreCommunicationFailed);
        }
        if self.can.crel().read().rel() != 3 {
            return Err(Error::UnsupportedCoreVersion);
        }
        Ok(())
    }

    /// Requests clock stop or ends it (CCCR.CSR). On a request the core first completes all pending transmissions and
    /// waits for an idle bus, then sets INIT and after it CSA.
    #[inline]
    pub(crate) fn request_clock_stop(&mut self, stop: bool) {
        self.can.cccr().modify(|w| w.set_csr(stop));
    }

    /// Waits until the core has acknowledged [Self::request_clock_stop] (CCCR.CSA).
    #[inline]
    pub(crate) fn wait_clock_stop(&self, stopped: bool) -> Result<(), Error> {
        crate::util::checked_wait(
            || self.can.cccr().read().csa() != stopped,
            self.config.timeout_iterations_long,
        )
    }

    /// Writes CCCR.INIT. Due to the synchronization mechanism between the two clock domains, there may be a delay until
    /// the value can be read back, and it must be read back before the next write: [Self::wait_init].
    #[inline]
    pub(crate) fn request_init(&mut self, init: bool) {
        self.can.cccr().modify(|w| w.set_init(init));
    }

    #[inline]
    pub(crate) fn wait_init(&self, init: bool) -> Result<(), Error> {
        crate::util::checked_wait(
            || self.can.cccr().read().init() != init,
            self.config.timeout_iterations_short,
        )
    }

    #[inline]
    pub(crate) fn enter_init_mode(&mut self) -> Result<(), Error> {
        self.request_init(true);
        self.wait_init(true)?;
        self.unlock_config();
        Ok(())
    }

    /// Opens the protected registers (CCCR.CCE). Call it with INIT set.
    #[inline]
    pub(crate) fn unlock_config(&mut self) {
        // CCE resets TXBRP, TXBTO and TXBCF: save the outcomes first.
        crate::tx_completion::on_config_mode(self.can, self.instance);
        // It resets the RX FIFOs too.
        #[cfg(feature = "asynchronous")]
        crate::asynchronous::on_reset(self.instance);
        // 1 = The CPU has write access to the protected configuration registers (while CCCR.INIT = ‘1’)
        self.can.cccr().modify(|w| w.set_cce(true));
    }

    /// Clears the mode bits of the mode the instance leaves for Config mode. Needs CCE.
    #[inline]
    pub(crate) fn clear_mode_bits(&mut self) {
        self.can.cccr().modify(|w| {
            w.set_asm(false);
            w.set_mon(false);
            w.set_test(false);
        });
    }

    /// Zeroes `words` of the message RAM (word offsets). Callers pass only this instance's region: on H7
    /// the RAM is shared and other instances may be running.
    #[inline]
    pub(crate) fn zero_msg_ram(&mut self, words: core::ops::Range<usize>) {
        // In case the Message RAM is equipped with parity or ECC functionality, it is recommended
        // to initialize the Message RAM after hardware reset by writing e.g., 0x00000000 to each
        // Message RAM word to create valid parity/ECC checksums. This avoids it that reading from
        // uninitialized Message RAM sections will activate interrupt IR.BEC (Bit Error Corrected)
        // or IR.BEU (Bit Error Uncorrected). On STM32H72x and H73x the RAMECC unit reports them, see `ram_errors`.
        crate::prepared_tx::forget(self.instance);
        let end = words.end.min(FDCAN_MSGRAM_LEN_WORDS);
        for i in words.start..end {
            unsafe {
                let ptr = FDCAN_MSGRAM_ADDR.add(i);
                core::ptr::write_volatile(ptr, 0x0000_0000);
            }
        }
    }

    /// Enables or disables loopback mode: Internally connects the TX and RX signals.
    /// External loopback also drives TX pin.
    /// Only use external loopback for production tests, as it will destroy ongoing external bus traffic.
    #[inline]
    pub(crate) fn set_loopback_mode(&mut self, mode: LoopbackMode) {
        let (test, mon, lbck) = match mode {
            LoopbackMode::None => (false, false, false),
            LoopbackMode::Internal => (true, true, true),
            LoopbackMode::External => (true, false, true),
        };

        self.set_test_mode(test);
        self.set_bus_monitoring_mode(mon);

        self.can.test().modify(|w| w.set_lbck(lbck));
    }

    /// Enables or disables silent mode: Disconnects the TX signal from the pin.
    #[inline]
    pub(crate) fn set_bus_monitoring_mode(&mut self, enabled: bool) {
        self.can.cccr().modify(|w| w.set_mon(enabled));
    }

    #[inline]
    pub(crate) fn set_restricted_operations(&mut self, enabled: bool) {
        self.can.cccr().modify(|w| w.set_asm(enabled));
    }

    #[inline]
    pub(crate) fn set_normal_operations(&mut self, _enabled: bool) {
        self.set_loopback_mode(LoopbackMode::None);
    }

    #[inline]
    pub(crate) fn set_test_mode(&mut self, enabled: bool) {
        self.can.cccr().modify(|w| w.set_test(enabled));
    }

    pub(crate) fn into_mode<M2>(self) -> FdCan<M2> {
        FdCan {
            can: self.can,
            instance: self.instance,
            config: self.config,
            _mode: Default::default(),
        }
    }
}

impl FdCan<PoweredDownMode> {
    /// Enable peripheral clock, reset and enable configuration mode
    #[inline]
    pub fn into_config_mode(
        mut self,
    ) -> Result<FdCan<ConfigMode>, (Error, FdCan<PoweredDownMode>)> {
        if let Err(e) = self.try_config_mode() {
            return Err((e, self));
        }

        Ok(self.into_mode())
    }

    #[inline]
    fn try_config_mode(&mut self) -> Result<(), Error> {
        self.check_core()?;
        self.request_clock_stop(false);
        self.wait_clock_stop(false)?;
        self.enter_init_mode()?;
        self.finish_power_up()
    }

    /// The last step into Config mode, with the protected registers open.
    #[inline]
    pub(crate) fn finish_power_up(&mut self) -> Result<(), Error> {
        crate::power::restore_clock_divider(self.can, self.instance)?;
        crate::stats::on_power_up(self.instance);
        // H7 zeroes the instance's region in `set_layout`, once it is known. Lite cores have a fixed one.
        #[cfg(not(feature = "h7"))]
        self.zero_msg_ram(crate::message_ram_layout::lite_region(self.instance));
        Ok(())
    }

    /// Writes the clock divider, which belongs to FDCAN1, see [FdCanInstances::set_clock_divider]. Returns the driver
    /// powered down in any case.
    fn divide_clock(self, divider: ClockDivider) -> (Result<(), Error>, Self) {
        let can = match self.into_config_mode() {
            Ok(can) => can,
            Err((e, can)) => return (Err(e), can),
        };
        let written = crate::power::set_clock_divider(can.can, divider);
        match can.into_powered_down() {
            Ok(can) => (written, can),
            // INIT is set, so it is off the bus as in PoweredDownMode.
            Err((e, can)) => (written.and(Err(e)), can.into_mode()),
        }
    }
}

impl<M: Operating> FdCan<M> {
    /// Leaves the running mode for Config mode (FEATURES.md M6), e.g. to change bit timing, filters or the mode
    /// at run time.
    ///
    /// Sets CCCR.INIT and CCE. The core finishes the frame on the bus and stops; setting CCE resets TXBRP, the
    /// RX FIFO / TX FIFO status and TXBTO / TXBCF (Bosch M_CAN user manual, CCCR.CCE), so frames still pending
    /// are dropped and the RX FIFOs read empty. The message RAM (filters, layout) is kept. The mode bits of the
    /// old mode (ASM, MON, TEST and with it the TEST register) are cleared; the next `into_*` sets its own.
    /// Automatic bus-off recovery is paused in Config mode, so the interrupt handler can't clear INIT; it is back
    /// with the next mode.
    ///
    /// On an error the node goes on in its old mode.
    pub fn into_config_mode(mut self) -> Result<FdCan<ConfigMode>, (Error, FdCan<M>)> {
        self.pause_bus_off_recovery();
        self.request_init(true);
        if let Err(e) = self.wait_init(true) {
            return Err((self.stay_running(e), self));
        }
        self.unlock_config();
        self.clear_mode_bits();
        Ok(self.into_mode())
    }
}

impl FdCan<TestMode> {
    /// Overrides the TX pin (TEST.TX).
    #[inline]
    pub fn set_tx_pin(&mut self, control: TxPinControl) {
        let bits = match control {
            TxPinControl::Core => 0b00,
            TxPinControl::SamplePoint => 0b01,
            TxPinControl::Dominant => 0b10,
            TxPinControl::Recessive => 0b11,
        };
        self.can.test().modify(|w| {
            #[cfg(feature = "h7")]
            w.set_tx(bits);
            #[cfg(not(feature = "h7"))]
            w.set_tx(crate::pac::fdcan::vals::Tx::from_bits(bits));
        });
    }

    /// Level of the RX pin (TEST.RX): `true` is recessive.
    #[inline]
    pub fn rx_pin(&self) -> bool {
        self.can.test().read().rx()
    }
}

#[cfg(feature = "defmt")]
impl<M> defmt::Format for FdCan<M> {
    fn format(&self, f: defmt::Formatter) {
        defmt::write!(f, "FdCan<{}>", self.instance)
    }
}

#[cfg(all(test, feature = "rcc"))]
mod tests {
    use super::*;

    /// Runs the clock check against a fake RCC block with the given (byte offset, value) registers.
    fn clock_running(registers: &[(usize, u32)]) -> bool {
        let mut mem = [0u32; 0x100 / 4];
        for (offset, value) in registers {
            mem[offset / 4] = *value;
        }
        let mut instances = FdCanInstances::empty();
        // SAFETY: the buffer is aligned, longer than the registers read and outlives `instances`' use of it.
        instances.rcc = unsafe { pac::rcc::Rcc::from_ptr(mem.as_mut_ptr() as *mut ()) };
        instances.kernel_clock_running()
    }

    const CR: usize = 0x00;
    const HSEON: u32 = 1 << 16;
    const HSERDY: u32 = 1 << 17;
    /// PLLRDY, on H7 PLL1RDY.
    const PLLRDY: u32 = 1 << 25;

    /// Runs only with HSEON and HSERDY; `select` is the mux register set to HSE.
    fn check_hse(select: (usize, u32)) {
        assert!(clock_running(&[select, (CR, HSEON | HSERDY)]));
        assert!(!clock_running(&[select, (CR, HSEON)]));
        assert!(!clock_running(&[select, (CR, HSERDY)]));
        assert!(!clock_running(&[select, (CR, !(HSEON | HSERDY))]));
    }

    /// Runs only with the output enable bit `enable` and the ready flag `ready` of the same PLL; `select` is the mux
    /// register set to that PLL.
    fn check_pll(select: (usize, u32), enable: (usize, u32), ready: u32) {
        let (pllcfgr, enable) = enable;
        assert!(clock_running(&[select, (pllcfgr, enable), (CR, ready)]));
        assert!(!clock_running(&[select, (pllcfgr, enable), (CR, !ready)]));
        assert!(!clock_running(&[select, (pllcfgr, !enable), (CR, ready)]));
    }

    /// RM0444 RCC_CCIPR2.FDCANSEL: 0 PCLK, 1 PLLQ, 2 HSE. RCC_PLLCFGR.PLLQEN is bit 24.
    #[cfg(feature = "g0")]
    #[test]
    fn kernel_clock_check() {
        const CCIPR2: usize = 0x58;
        // The reset value selects PCLK, which always runs.
        assert!(clock_running(&[]));
        check_pll((CCIPR2, 1 << 8), (0x0C, 1 << 24), PLLRDY);
        check_hse((CCIPR2, 2 << 8));
        assert!(!clock_running(&[(CCIPR2, 3 << 8), (0x0C, !0), (CR, !0)]));
    }

    /// RM0440 Rev 9 p. 323, RCC_CCIPR.FDCANSEL: 0 HSE, 1 PLLQ, 2 PCLK. RCC_PLLCFGR.PLLQEN is bit 20.
    #[cfg(feature = "g4")]
    #[test]
    fn kernel_clock_check() {
        const CCIPR: usize = 0x88;
        // The reset value selects HSE, which is off after reset.
        assert!(!clock_running(&[]));
        check_hse((CCIPR, 0));
        check_pll((CCIPR, 1 << 24), (0x0C, 1 << 20), PLLRDY);
        assert!(clock_running(&[(CCIPR, 2 << 24)]));
        assert!(!clock_running(&[(CCIPR, 3 << 24), (0x0C, !0), (CR, !0)]));
    }

    /// RM0468 RCC_D2CCIP1R.FDCANSEL: 0 HSE, 1 PLL1 Q, 2 PLL2 Q. RCC_PLLCFGR: DIVQ1EN is bit 17, DIVQ2EN bit 20.
    #[cfg(feature = "h7")]
    #[test]
    fn kernel_clock_check() {
        const D2CCIP1R: usize = 0x50;
        const PLL2RDY: u32 = 1 << 27;
        // The reset value selects HSE, which is off after reset.
        assert!(!clock_running(&[]));
        check_hse((D2CCIP1R, 0));
        check_pll((D2CCIP1R, 1 << 28), (0x2C, 1 << 17), PLLRDY);
        check_pll((D2CCIP1R, 2 << 28), (0x2C, 1 << 20), PLL2RDY);
        assert!(!clock_running(&[(D2CCIP1R, 3 << 28), (0x2C, !0), (CR, !0)]));
    }
}

#[cfg(test)]
mod put_back_tests {
    use super::*;

    /// The driver of `instance`, as [FdCanInstances::new] makes it. The registers are not accessed.
    fn driver(instance: FdCanInstance) -> FdCan<PoweredDownMode> {
        FdCan {
            can: instance.regs(),
            instance,
            config: FdCanConfig::default(),
            _mode: PhantomData,
        }
    }

    #[test]
    fn the_clock_divider_needs_every_instance() {
        let mut instances = FdCanInstances::empty();
        instances.put_back(driver(FdCanInstance::FdCan1));
        assert_eq!(
            instances.set_clock_divider(ClockDivider::_2),
            Err(Error::MissingInstance)
        );
        assert!(instances.take(FdCanInstance::FdCan1).is_ok());
    }

    #[test]
    fn a_driver_returns_to_its_own_place() {
        let all = [
            FdCanInstance::FdCan1,
            FdCanInstance::FdCan2,
            #[cfg(any(feature = "h7", feature = "g4"))]
            FdCanInstance::FdCan3,
        ];
        assert_eq!(all.len(), FdCanInstance::COUNT);
        for returned in all {
            let mut instances = FdCanInstances::empty();
            instances.put_back(driver(returned));
            for other in all.into_iter().filter(|other| *other != returned) {
                assert!(instances.take(other).is_err());
            }
            let taken = instances.take(returned).unwrap();
            assert_eq!(taken.instance(), returned);
            assert!(instances.take(returned).is_err());
        }
    }
}
