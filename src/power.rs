//! Sleep and wake-up (FEATURES.md M8), the kernel clock divider (M7) and async mode changes (I6).
//!
//! # Sleep
//!
//! [FdCan::into_sleep] stops an instance at a frame boundary and keeps its settings, [FdCan::wake] puts it back on the
//! bus in the mode it had. The core does it with its clock stop request (RM0468 Rev 3 p. 2513, RM0444 Rev 6 p. 1194,
//! RM0440 Rev 9 p. 1963, Bosch M_CAN user manual 3.3.1 section 3.1.8).
//!
//! **Pending frames are sent first.** The core acknowledges the request after every pending transmission has ended and
//! the bus is idle. A frame that nobody acknowledges keeps it awake until the timeout. To sleep without sending them,
//! call [FdCan::cancel_pending] before: only a frame already on the bus is then finished.
//!
//! **A heavily disturbed bus may never be idle.** [FdCan::into_sleep] then returns [Error::Timeout] and the node goes
//! on as before, with its frames still pending. [FdCan::into_config_mode] stops it at once, but drops them.
//!
//! **Received frames are kept.** They stay in the RX FIFOs and RX buffers, readable after the wake-up. Their receivers
//! and each [TxRequest](crate::TxRequest) keep working during the sleep.
//!
//! **While asleep** the node neither receives nor acknowledges, and sends nothing: [SleepMode] is none of
//! [Transmit](crate::fdcan::Transmit), [Receive](crate::fdcan::Receive) and [Operating]. Once all instances sleep, the
//! MCU may enter a Stop mode that keeps the registers, which stops the FDCAN clocks. They must run again before
//! [FdCan::wake]. The driver doesn't switch the clock off itself, as one clock feeds all instances: see
//! [FdCanInstances::disable](crate::FdCanInstances) for that.
//!
//! **A reset or a power mode that loses the registers** (Standby, on H7 also of the D2 domain alone) ends the sleep:
//! [FdCan::wake] returns [Error::RegistersReset]. Take [FdCan::into_config_mode] instead, which works from there too:
//!
//! - With a [clock divider](crate::FdCanInstances::set_clock_divider) FDCAN1 goes first, as only it can restore the
//!   divider. The others fail with [Error::ClockDividerLost] until then.
//! - On H7 it zeroes the instance's part of the message RAM, which may have lost its content: set all filters again.
//!   After Standby of the D2 domain call `ram_errors::enable` again too, if you use it.
//!
//! # Wake-up by bus activity
//!
//! **The FDCAN of the H7, G0 and G4 can't wake up on its own**, neither from sleep nor the MCU from a Stop mode: it has
//! no wake-up flag and no line to the EXTI. The RX pin can: a dominant level is a falling edge there, and every pin has
//! an EXTI line. The pins belong to the application, so it sets this up:
//!
//! 1. [FdCan::into_sleep].
//! 2. Make the RX pin an input with its EXTI line on the falling edge (`ExtiInput` in embassy-stm32). On H7 and G4 the
//!    line needs the pin in input mode (RM0468 Rev 3 p. 513, RM0440 Rev 9 p. 350), so it can't stay with the FDCAN.
//! 3. If the RX pin is low already, a frame started in between: wake up now.
//! 4. Wait for the edge, or stop the MCU. After a Stop mode, start the clocks again.
//! 5. Give the pin back to the FDCAN, then [FdCan::wake].
//!
//! The frame that wakes the node is lost to it, and it doesn't acknowledge it. The node takes part again after 11
//! recessive bits. A transceiver in standby has its own rules for what it shows on RX, see its datasheet.
//!
//! # Async mode changes
//!
//! The `_async` methods (`asynchronous` feature) do the same as the blocking ones without blocking the executor. They
//! take a future `give_up`, e.g. a timer: when it ends first, they return [Error::Timeout] and the driver in its old
//! mode. The core has no interrupt for these steps, so the task asks to be polled again at once: other tasks run in
//! between, but the executor doesn't sleep.
//!
//! **Not cancel-safe:** they own the driver, so dropping the future loses it, half-way between two modes. End the wait
//! with `give_up`.

use crate::config::ClockDivider;
#[cfg(feature = "asynchronous")]
use crate::fdcan::PoweredDownMode;
use crate::fdcan::{ConfigMode, Error, FdCan, FdCanInstance, Operating};
use crate::pac::fdcan::Fdcan;
#[cfg(feature = "asynchronous")]
use core::future::poll_fn;
use core::marker::PhantomData;
#[cfg(feature = "asynchronous")]
use core::pin::{Pin, pin};
#[cfg(feature = "asynchronous")]
use core::task::Poll;
use portable_atomic::{AtomicU8, Ordering};

/// The instance sleeps and returns to mode `M` with [FdCan::wake]. See [crate::power].
pub struct SleepMode<M>(PhantomData<M>);

/// Register reads after which a request has reached the core or, once withdrawn, has no late effect: both take a few
/// kernel clock cycles.
const SETTLE_READS: u32 = 256;

/// Waits until `done`, or fails with [Error::Timeout] once `give_up` ends. Nothing in the core signals `done`, so the
/// task asks to be polled again.
#[cfg(feature = "asynchronous")]
async fn until(
    done: impl Fn() -> bool,
    mut give_up: Pin<&mut impl Future<Output = ()>>,
) -> Result<(), Error> {
    poll_fn(|cx| {
        if done() {
            return Poll::Ready(Ok(()));
        }
        if give_up.as_mut().poll(cx).is_ready() {
            return Poll::Ready(Err(Error::Timeout));
        }
        cx.waker().wake_by_ref();
        Poll::Pending
    })
    .await
}

/// Whether a node with these CCCR.INIT and PSR.BO needs INIT cleared to run.
///
/// INIT is read first. A node on the bus may go bus-off at any time, which sets both: read in the other order, INIT
/// could be from a bus-off that BO does not show yet.
fn init_must_be_cleared(
    init: impl FnOnce() -> bool,
    bus_off: impl FnOnce() -> bool,
    automatic_recovery: bool,
) -> bool {
    init() && (!bus_off() || automatic_recovery)
}

impl<M> FdCan<M> {
    /// Keeps the interrupt handler from clearing INIT.
    pub(crate) fn pause_bus_off_recovery(&mut self) {
        self.state()
            .automatic_bus_off_recovery
            .store(false, Ordering::Release);
    }

    /// Gives a request that was just made or withdrawn the time to show its effect.
    fn settle(&self) {
        for _ in 0..SETTLE_READS {
            _ = self.can.cccr().read();
        }
    }

    /// Ends a clock stop request the core may be acknowledging right now.
    fn withdraw_clock_stop(&mut self) -> Result<(), Error> {
        self.request_clock_stop(false);
        self.settle();
        self.wait_clock_stop(false)
    }

    #[cfg(feature = "asynchronous")]
    async fn clock_stop_async(
        &mut self,
        stop: bool,
        give_up: Pin<&mut impl Future<Output = ()>>,
    ) -> Result<(), Error> {
        self.request_clock_stop(stop);
        let can = self.can;
        until(move || can.cccr().read().csa() == stop, give_up).await
    }

    #[cfg(feature = "asynchronous")]
    async fn init_async(
        &mut self,
        init: bool,
        give_up: Pin<&mut impl Future<Output = ()>>,
    ) -> Result<(), Error> {
        self.request_init(init);
        let can = self.can;
        until(move || can.cccr().read().init() == init, give_up).await
    }

    /// Lets the interrupt handler recover from bus-off again, if configured, and returns whether INIT must be cleared
    /// to run. A node that is bus-off without automatic recovery keeps INIT: only the application may start that.
    ///
    /// The handler is back before the look at INIT and PSR.BO. It handles a bus-off from here on, an earlier one is
    /// seen here.
    fn resume_needs_init_cleared(&mut self) -> bool {
        let automatic = self.config.automatic_bus_off_recovery;
        self.state()
            .automatic_bus_off_recovery
            .store(automatic, Ordering::Release);
        init_must_be_cleared(
            || self.can.cccr().read().init(),
            || {
                let psr = self.can.psr().read();
                // The read resets the error codes, keep them for `protocol_status`.
                self.state().latch_psr(psr.0);
                psr.bo()
            },
            automatic,
        )
    }

    fn resume(&mut self) -> Result<(), Error> {
        if self.resume_needs_init_cleared() {
            self.request_init(false);
            self.wait_init(false)?;
        }
        Ok(())
    }
}

impl<M: Operating> FdCan<M> {
    /// Puts the instance to sleep once every pending frame is sent and the bus is idle. See [crate::power].
    ///
    /// Waits up to [timeout_iterations_long](crate::config::FdCanConfig::timeout_iterations_long) checks. On
    /// [Error::Timeout] the node goes on in its old mode. A node that is bus-off can't send its pending frames, so it
    /// may run into the timeout until they are cancelled.
    pub fn into_sleep(mut self) -> Result<FdCan<SleepMode<M>>, (Error, FdCan<M>)> {
        self.prepare_sleep();
        self.request_clock_stop(true);
        match self.wait_clock_stop(true) {
            Ok(()) => Ok(self.asleep()),
            Err(e) => Err((self.stay_awake(e), self)),
        }
    }

    /// Like [Self::into_sleep], and waits until `give_up` ends. See [crate::power] for `give_up` and for dropping it.
    #[cfg(feature = "asynchronous")]
    pub async fn into_sleep_async(
        mut self,
        give_up: impl Future<Output = ()>,
    ) -> Result<FdCan<SleepMode<M>>, (Error, FdCan<M>)> {
        self.prepare_sleep();
        match self.clock_stop_async(true, pin!(give_up)).await {
            Ok(()) => Ok(self.asleep()),
            Err(e) => Err((self.stay_awake(e), self)),
        }
    }

    /// Like `into_config_mode`, and waits until `give_up` ends. See [crate::power] for `give_up` and for dropping it.
    #[cfg(feature = "asynchronous")]
    pub async fn into_config_mode_async(
        mut self,
        give_up: impl Future<Output = ()>,
    ) -> Result<FdCan<ConfigMode>, (Error, FdCan<M>)> {
        self.pause_bus_off_recovery();
        if let Err(e) = self.init_async(true, pin!(give_up)).await {
            return Err((self.stay_running(e), self));
        }
        self.unlock_config();
        self.clear_mode_bits();
        Ok(self.into_mode())
    }

    /// TXBRP shows a frame only a few kernel clock cycles after its request. It must be there before the core looks for
    /// pending frames.
    fn prepare_sleep(&mut self) {
        self.pause_bus_off_recovery();
        self.settle();
    }

    /// The core has stopped. A reset during the sleep would clear TXBTO and TXBCF, so the outcomes are saved now.
    fn asleep(self) -> FdCan<SleepMode<M>> {
        crate::tx_completion::save_outcomes(self.can, self.instance);
        self.into_mode()
    }

    /// Undoes a sleep request that failed with `error`. Returns the error for the caller.
    fn stay_awake(&mut self, error: Error) -> Error {
        // The core may acknowledge it just now, which sets INIT.
        match self.withdraw_clock_stop().and_then(|()| self.resume()) {
            Ok(()) => error,
            Err(e) => e,
        }
    }

    /// Undoes a request for INIT that failed with `error`. Returns the error for the caller.
    pub(crate) fn stay_running(&mut self, error: Error) -> Error {
        self.settle();
        match self.resume() {
            Ok(()) => error,
            Err(e) => e,
        }
    }
}

impl<M: Operating> FdCan<SleepMode<M>> {
    /// Puts the instance back on the bus in the mode it had. The FDCAN clocks must run. See [crate::power].
    ///
    /// The node takes part in traffic after 11 recessive bits. If it is bus-off without automatic recovery, it stays
    /// so until [recover_from_bus_off](FdCan::recover_from_bus_off).
    ///
    /// On an error it still sleeps: [Error::CoreCommunicationFailed] without its clock, [Error::RegistersReset] if the
    /// instance was reset during the sleep.
    pub fn wake(mut self) -> Result<FdCan<M>, (Error, Self)> {
        if let Err(e) = self.check_asleep() {
            return Err((e, self));
        }
        self.settle_unless_acknowledged();
        self.request_clock_stop(false);
        match self.wait_clock_stop(false).and_then(|()| self.resume()) {
            Ok(()) => Ok(self.into_mode()),
            Err(e) => Err((self.stay_asleep(e), self)),
        }
    }

    /// Like [Self::wake], and waits until `give_up` ends. See [crate::power] for `give_up` and for dropping it.
    #[cfg(feature = "asynchronous")]
    pub async fn wake_async(
        mut self,
        give_up: impl Future<Output = ()>,
    ) -> Result<FdCan<M>, (Error, Self)> {
        if let Err(e) = self.check_asleep() {
            return Err((e, self));
        }
        self.settle_unless_acknowledged();
        match self.wake_steps_async(pin!(give_up)).await {
            Ok(()) => Ok(self.into_mode()),
            Err(e) => Err((self.stay_asleep(e), self)),
        }
    }

    #[cfg(feature = "asynchronous")]
    async fn wake_steps_async(
        &mut self,
        mut give_up: Pin<&mut impl Future<Output = ()>>,
    ) -> Result<(), Error> {
        self.clock_stop_async(false, give_up.as_mut()).await?;
        if self.resume_needs_init_cleared() {
            self.init_async(false, give_up).await?;
        }
        Ok(())
    }

    /// Leaves sleep for Config mode, also after a reset of the instance ([Error::RegistersReset]). The settings are
    /// written again with the next mode, but after a reset the RX FIFOs are empty, pending frames are gone, and on H7
    /// all filters are off.
    ///
    /// On an error it still sleeps: [Error::ClockDividerLost] if FDCAN1 has to come back first, see [crate::power].
    pub fn into_config_mode(mut self) -> Result<FdCan<ConfigMode>, (Error, Self)> {
        let was_reset = match self.check_asleep() {
            Ok(()) => false,
            Err(Error::RegistersReset) => true,
            Err(e) => return Err((e, self)),
        };
        self.request_clock_stop(false);
        if let Err(e) = self
            .wait_clock_stop(false)
            .and_then(|()| self.enter_init_mode())
            .and_then(|()| restore_clock_divider(self.can, self.instance))
        {
            // After a reset CSR must stay clear, it tells `wake` about the reset.
            let e = if was_reset { e } else { self.stay_asleep(e) };
            return Err((e, self));
        }
        if was_reset {
            crate::stats::on_power_up(self.instance);
        }
        self.clear_mode_bits();
        // The RAM may have lost its power. `set_layout` would not zero it, as the layout is still the same.
        #[cfg(feature = "h7")]
        if was_reset {
            let mut can = self.into_mode::<ConfigMode>();
            can.rewrite_message_ram();
            return Ok(can);
        }
        Ok(self.into_mode())
    }

    /// CSR reads 1 for as long as the request holds, and 0 after a reset.
    fn check_asleep(&self) -> Result<(), Error> {
        self.check_core()?;
        if !self.can.cccr().read().csr() {
            return Err(Error::RegistersReset);
        }
        Ok(())
    }

    /// After a wake-up that failed, the core may not have acknowledged the new request yet and still set INIT.
    fn settle_unless_acknowledged(&self) {
        if !self.can.cccr().read().csa() {
            self.settle();
        }
    }

    /// Asks for the sleep again after a step out of it failed with `error`. Returns the error for the caller.
    fn stay_asleep(&mut self, error: Error) -> Error {
        self.pause_bus_off_recovery();
        self.request_clock_stop(true);
        error
    }
}

impl FdCan<ConfigMode> {
    /// Like [into_powered_down](Self::into_powered_down), and waits until `give_up` ends. See [crate::power] for
    /// `give_up` and for dropping it.
    #[cfg(feature = "asynchronous")]
    pub async fn into_powered_down_async(
        mut self,
        give_up: impl Future<Output = ()>,
    ) -> Result<FdCan<PoweredDownMode>, (Error, FdCan<ConfigMode>)> {
        match self.clock_stop_async(true, pin!(give_up)).await {
            Ok(()) => Ok(self.into_mode()),
            Err(e) => Err((self.stay_in_config(e), self)),
        }
    }

    /// Undoes a power-down request that failed with `error`. Returns the error for the caller.
    pub(crate) fn stay_in_config(&mut self, error: Error) -> Error {
        match self.withdraw_clock_stop() {
            Ok(()) => error,
            Err(e) => e,
        }
    }
}

#[cfg(feature = "asynchronous")]
impl FdCan<PoweredDownMode> {
    /// Like `into_config_mode`, and waits until `give_up` ends. See [crate::power] for `give_up` and for dropping it.
    pub async fn into_config_mode_async(
        mut self,
        give_up: impl Future<Output = ()>,
    ) -> Result<FdCan<ConfigMode>, (Error, FdCan<PoweredDownMode>)> {
        if let Err(e) = self.power_up_steps_async(pin!(give_up)).await {
            return Err((e, self));
        }
        self.unlock_config();
        if let Err(e) = self.finish_power_up() {
            return Err((e, self));
        }
        Ok(self.into_mode())
    }

    async fn power_up_steps_async(
        &mut self,
        mut give_up: Pin<&mut impl Future<Output = ()>>,
    ) -> Result<(), Error> {
        self.check_core()?;
        self.clock_stop_async(false, give_up.as_mut()).await?;
        self.init_async(true, give_up).await
    }
}

/// Code of the clock divider set last, to restore it after a reset. 0 is the undivided clock, as after a reset.
static CLOCK_DIVIDER: AtomicU8 = AtomicU8::new(0);

/// Sets the clock divider of all instances. `fdcan1` must be in Config mode.
pub(crate) fn set_clock_divider(fdcan1: Fdcan, divider: ClockDivider) -> Result<(), Error> {
    let code = divider as u8;
    write_clock_divider(fdcan1, code)?;
    CLOCK_DIVIDER.store(code, Ordering::Release);
    Ok(())
}

/// The driver resets the FDCAN itself: the application sets the divider again.
#[cfg(feature = "rcc")]
pub(crate) fn forget_clock_divider() {
    CLOCK_DIVIDER.store(0, Ordering::Release);
}

/// Makes sure that an instance that just entered Config mode runs on the divided clock, also after a reset.
pub(crate) fn restore_clock_divider(can: Fdcan, instance: FdCanInstance) -> Result<(), Error> {
    let code = CLOCK_DIVIDER.load(Ordering::Acquire);
    if code == 0 {
        return Ok(());
    }
    restore_divider(
        instance,
        || clock_divider_is(code),
        || write_clock_divider(can, code),
    )
}

/// Only FDCAN1 can write the divider. Another instance would run at a multiple of its bit rate without it.
fn restore_divider(
    instance: FdCanInstance,
    is_set: impl FnOnce() -> bool,
    write: impl FnOnce() -> Result<(), Error>,
) -> Result<(), Error> {
    if is_set() {
        return Ok(());
    }
    match instance {
        FdCanInstance::FdCan1 => write(),
        _ => Err(Error::ClockDividerLost),
    }
}

/// Whether the divider register holds `code`.
#[cfg(not(feature = "h7"))]
fn clock_divider_is(code: u8) -> bool {
    FdCanInstance::FdCan1.regs().ckdiv().read().pdiv()
        == crate::pac::fdcan::vals::Pdiv::from_bits(code)
}

/// Whether the clock calibration unit is bypassed and divides by `code`.
#[cfg(feature = "h7")]
fn clock_divider_is(code: u8) -> bool {
    calibration_config().read() & (CDIV | BCC) == u32::from(code) << 16 | BCC
}

/// Writes the clock divider of all instances and checks that it was taken. `fdcan1` must be in Config mode.
#[cfg(not(feature = "h7"))]
fn write_clock_divider(fdcan1: Fdcan, code: u8) -> Result<(), Error> {
    use crate::pac::fdcan::vals::Pdiv;
    let pdiv = Pdiv::from_bits(code);
    fdcan1.ckdiv().modify(|w| w.set_pdiv(pdiv));
    if fdcan1.ckdiv().read().pdiv() != pdiv {
        return Err(Error::CoreCommunicationFailed);
    }
    Ok(())
}

/// FDCAN_CCU_CCFG.CDIV
#[cfg(feature = "h7")]
const CDIV: u32 = 0xF << 16;
/// FDCAN_CCU_CCFG.BCC
#[cfg(feature = "h7")]
const BCC: u32 = 1 << 6;

/// FDCAN_CCU_CCFG. Use it only while an instance is in Config mode: then the FDCAN clock runs.
#[cfg(feature = "h7")]
fn calibration_config() -> crate::pac::common::Reg<u32, crate::pac::common::RW> {
    /// The clock calibration unit is at 0x4000_A800, the register at offset 0x04.
    const CCFG: *mut u32 = 0x4000_A804 as *mut u32;
    // SAFETY: a register of the FDCAN block.
    unsafe { crate::pac::common::Reg::from_ptr(CCFG) }
}

/// Writes the clock divider of all instances and checks that it was taken. FDCAN1 must be in Config mode, which opens
/// the calibration unit too (RM0468 Rev 3 p. 2628).
#[cfg(feature = "h7")]
fn write_clock_divider(_fdcan1: Fdcan, code: u8) -> Result<(), Error> {
    write_calibration_config(calibration_config(), code)
}

/// The divider works only with the calibration bypassed (RM0468 Rev 3 p. 2628 to 2630, FDCAN_CCU_CCFG: CDIV 19:16,
/// BCC 6). The other fields belong to the calibration and are kept.
#[cfg(feature = "h7")]
fn write_calibration_config(
    ccfg: crate::pac::common::Reg<u32, crate::pac::common::RW>,
    code: u8,
) -> Result<(), Error> {
    /// Software reset of the unit.
    const SWR: u32 = 1 << 31;
    let wanted = u32::from(code) << 16 | BCC;
    ccfg.write_value(ccfg.read() & !(CDIV | SWR) | wanted);
    if ccfg.read() & (CDIV | BCC) != wanted {
        return Err(Error::CoreCommunicationFailed);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use crate::NormalOperationMode;
    use crate::config::FdCanConfig;
    use crate::tx_completion::test_lock::alone;
    use core::cell::Cell;

    const INSTANCE: FdCanInstance = FdCanInstance::FdCan1;
    const CREL: usize = 0x00 / 4;
    const ENDN: usize = 0x04 / 4;
    const CCCR: usize = 0x18 / 4;
    const PSR: usize = 0x44 / 4;
    const INIT: u32 = 1;
    const CCE: u32 = 1 << 1;
    const CSA: u32 = 1 << 3;
    const CSR: u32 = 1 << 4;
    const BUS_OFF: u32 = 1 << 7;

    /// Registers in RAM: the test plays the core.
    struct Core([u32; 0x400 / 4]);

    impl Core {
        fn new(cccr: u32) -> Self {
            let mut block = [0; 0x400 / 4];
            block[CREL] = 0x3000_0000;
            block[ENDN] = 0x8765_4321;
            block[CCCR] = cccr;
            Self(block)
        }

        fn registers(&mut self) -> Fdcan {
            // SAFETY: the block is aligned, as long as the register block, and each test keeps it in place until its
            // last access.
            unsafe { Fdcan::from_ptr(self.0.as_mut_ptr().cast()) }
        }
    }

    fn cccr(can: Fdcan) -> u32 {
        can.cccr().read().0
    }

    /// The core sets and clears bits of CCCR.
    fn core_writes(can: Fdcan, set: u32, clear: u32) {
        can.cccr().modify(|w| w.0 = w.0 & !clear | set);
    }

    fn bus_off(can: Fdcan) {
        can.psr().modify(|w| w.0 |= BUS_OFF);
    }

    fn driver<M>(can: Fdcan, automatic_bus_off_recovery: bool) -> FdCan<M> {
        let config = FdCanConfig {
            automatic_bus_off_recovery,
            timeout_iterations_long: 4,
            timeout_iterations_short: 4,
            ..FdCanConfig::default()
        };
        crate::interrupt::state(INSTANCE)
            .automatic_bus_off_recovery
            .store(automatic_bus_off_recovery, Ordering::Release);
        FdCan {
            can,
            instance: INSTANCE,
            config,
            _mode: PhantomData,
        }
    }

    fn running(can: Fdcan, automatic_bus_off_recovery: bool) -> FdCan<NormalOperationMode> {
        driver(can, automatic_bus_off_recovery)
    }

    fn asleep(
        can: Fdcan,
        automatic_bus_off_recovery: bool,
    ) -> FdCan<SleepMode<NormalOperationMode>> {
        let driver = driver(can, automatic_bus_off_recovery);
        crate::interrupt::state(INSTANCE)
            .automatic_bus_off_recovery
            .store(false, Ordering::Release);
        driver
    }

    /// Whether the interrupt handler may start a bus-off recovery.
    fn recovery_is_on() -> bool {
        crate::interrupt::state(INSTANCE)
            .automatic_bus_off_recovery
            .load(Ordering::Acquire)
    }

    /// The new driver. [FdCan] has no `Debug`, so `expect` doesn't work.
    fn done<T, M>(result: Result<T, (Error, FdCan<M>)>) -> T {
        match result {
            Ok(driver) => driver,
            Err((e, _)) => panic!("failed: {e:?}"),
        }
    }

    /// The error and the driver in its old mode.
    fn failed<T, M>(result: Result<T, (Error, FdCan<M>)>) -> (Error, FdCan<M>) {
        match result {
            Ok(_) => panic!("did not fail"),
            Err(failed) => failed,
        }
    }

    #[test]
    fn sleep_and_wake() {
        let _alone = alone();
        let mut core = Core::new(INIT | CSA);
        let can = core.registers();
        let sleeping = done(running(can, true).into_sleep());
        assert_eq!(cccr(can), INIT | CSA | CSR);
        assert!(!recovery_is_on());

        core_writes(can, 0, CSA);
        done(sleeping.wake());
        assert_eq!(cccr(can), 0);
        assert!(recovery_is_on());
    }

    #[test]
    fn a_frame_nobody_acknowledges_keeps_it_awake() {
        let _alone = alone();
        let mut core = Core::new(0);
        let can = core.registers();
        let (error, _running) = failed(running(can, true).into_sleep());
        assert_eq!(error, Error::Timeout);
        assert_eq!(cccr(can), 0);
        assert!(recovery_is_on());
    }

    /// The core sets INIT when it goes bus-off. Only a node with automatic recovery comes back without being told to.
    #[test]
    fn bus_off_node_waits_for_the_application() {
        let _alone = alone();
        for automatic in [false, true] {
            let init = if automatic { 0 } else { INIT };

            let mut core = Core::new(INIT);
            let can = core.registers();
            bus_off(can);
            let (error, _running) = failed(running(can, automatic).into_sleep());
            assert_eq!(error, Error::Timeout);
            assert_eq!(cccr(can), init);

            let mut core = Core::new(INIT | CSR);
            let can = core.registers();
            bus_off(can);
            done(asleep(can, automatic).wake());
            assert_eq!(cccr(can), init);
            assert_eq!(recovery_is_on(), automatic);
        }
    }

    #[test]
    fn wake_without_a_clock_or_after_a_reset() {
        let _alone = alone();
        let mut core = Core::new(INIT | CSA | CSR);
        core.0[ENDN] = 0;
        let can = core.registers();
        let (error, sleeping) = failed(asleep(can, false).wake());
        assert_eq!(error, Error::CoreCommunicationFailed);
        assert_eq!(cccr(can), INIT | CSA | CSR);

        can.endn().modify(|w| w.0 = 0x8765_4321);
        core_writes(can, 0, CSA | CSR);
        let (error, sleeping) = failed(sleeping.wake());
        assert_eq!(error, Error::RegistersReset);
        assert_eq!(cccr(can), INIT);

        done(sleeping.into_config_mode());
        assert_eq!(cccr(can), INIT | CCE);
    }

    /// The node goes bus-off right after the first read: only the application may start its recovery.
    #[test]
    fn bus_off_between_the_reads() {
        let bus_off = Cell::new(false);
        let read = || bus_off.replace(true);
        assert!(!init_must_be_cleared(read, read, false));

        // Stopped by INIT, it can't go bus-off any more.
        assert!(init_must_be_cleared(|| true, || false, false));
        assert!(!init_must_be_cleared(|| true, || true, false));
        assert!(init_must_be_cleared(|| true, || true, true));
    }

    /// After a reset FDCAN1 writes the divider again, and the others wait for it.
    #[test]
    fn divider_after_a_reset() {
        let is_set = Cell::new(false);
        let restore = |instance| {
            restore_divider(
                instance,
                || is_set.get(),
                || {
                    is_set.set(true);
                    Ok(())
                },
            )
        };
        assert_eq!(restore(FdCanInstance::FdCan2), Err(Error::ClockDividerLost));
        assert!(!is_set.get());
        assert_eq!(restore(FdCanInstance::FdCan1), Ok(()));
        assert!(is_set.get());
        assert_eq!(restore(FdCanInstance::FdCan2), Ok(()));
    }

    #[test]
    fn a_failed_wake_up_can_be_repeated() {
        let _alone = alone();
        let mut core = Core::new(INIT | CSA | CSR);
        let can = core.registers();
        let (error, sleeping) = failed(asleep(can, true).wake());
        assert_eq!(error, Error::Timeout);
        assert_eq!(cccr(can), INIT | CSA | CSR);
        assert!(!recovery_is_on());
        let (error, sleeping) = failed(sleeping.into_config_mode());
        assert_eq!(error, Error::Timeout);
        assert_eq!(cccr(can), INIT | CSA | CSR);

        core_writes(can, 0, CSA);
        done(sleeping.wake());
        assert_eq!(cccr(can), 0);
        assert!(recovery_is_on());
    }

    /// The error codes PSR loses on a read stay available.
    #[test]
    fn wake_keeps_the_last_error() {
        let _alone = alone();
        const ACK_ERROR: u32 = 3;
        let state = crate::interrupt::state(INSTANCE);
        let mut core = Core::new(INIT | CSR);
        core.0[PSR] = ACK_ERROR | 7 << 8;
        let can = core.registers();
        state.take_psr(crate::interrupt::PSR_NOTHING_LATCHED);
        done(asleep(can, false).wake());
        let seen = state.take_psr(crate::interrupt::PSR_NOTHING_LATCHED);
        assert_eq!(seen & 7, ACK_ERROR);
    }

    #[test]
    fn power_down_that_fails_stays_in_config_mode() {
        let _alone = alone();
        let mut core = Core::new(INIT | CCE);
        let can = core.registers();
        let config: FdCan<ConfigMode> = driver(can, false);
        let (error, config) = failed(config.into_powered_down());
        assert_eq!(error, Error::Timeout);
        assert_eq!(cccr(can), INIT | CCE);

        core_writes(can, CSA, 0);
        done(config.into_powered_down());
        assert_eq!(cccr(can), INIT | CCE | CSA | CSR);
    }

    /// The code of each divider is its place in the list of the manuals (RM0444 Rev 6 p. 1243).
    #[test]
    fn divisors() {
        use ClockDivider::*;
        let all = [
            _1, _2, _4, _6, _8, _10, _12, _14, _16, _18, _20, _22, _24, _26, _28, _30,
        ];
        for (code, divider) in all.into_iter().enumerate() {
            assert_eq!(divider as usize, code);
            assert_eq!(divider.divisor() as usize, (2 * code).max(1));
        }
    }

    #[cfg(not(feature = "h7"))]
    #[test]
    fn divider_register() {
        let mut core = Core::new(0);
        let can = core.registers();
        for divider in [ClockDivider::_30, ClockDivider::_2, ClockDivider::_1] {
            assert_eq!(write_clock_divider(can, divider as u8), Ok(()));
            assert_eq!(can.ckdiv().read().0, divider as u32);
        }
    }

    #[cfg(feature = "h7")]
    #[test]
    fn divider_register() {
        // The reset value, and fields of the calibration that must stay.
        for others in [0x0000_0004, 0x0000_FFBF] {
            let mut ccfg = others;
            for divider in [ClockDivider::_30, ClockDivider::_2, ClockDivider::_1] {
                // SAFETY: `ccfg` is aligned and outlives the register.
                let register = unsafe { crate::pac::common::Reg::from_ptr(&raw mut ccfg) };
                assert_eq!(write_calibration_config(register, divider as u8), Ok(()));
                assert_eq!(register.read(), others | 1 << 6 | (divider as u32) << 16);
            }
        }
    }

    #[cfg(feature = "asynchronous")]
    mod asynchronous {
        use super::*;
        use core::sync::atomic::AtomicUsize;
        use core::task::{Context, Waker};
        use std::sync::Arc;
        use std::task::Wake;

        /// A task that counts how often it was woken.
        #[derive(Default)]
        struct Task(AtomicUsize);

        impl Wake for Task {
            fn wake(self: Arc<Self>) {
                self.0.fetch_add(1, Ordering::Relaxed);
            }
        }

        /// Polls `future` and expects it to end.
        fn ends<F: Future>(future: Pin<&mut F>) -> F::Output {
            match future.poll(&mut Context::from_waker(Waker::noop())) {
                Poll::Ready(output) => output,
                Poll::Pending => panic!("still waiting"),
            }
        }

        /// Polls `future` and expects it to wait, with its task woken to look again.
        fn waits<F: Future>(future: Pin<&mut F>) {
            let task = Arc::new(Task::default());
            let waker = Waker::from(task.clone());
            assert!(future.poll(&mut Context::from_waker(&waker)).is_pending());
            assert_eq!(task.0.load(Ordering::Relaxed), 1);
        }

        /// A `give_up` that ends once `now` is set.
        fn when(now: &Cell<bool>) -> impl Future<Output = ()> + '_ {
            poll_fn(|_| {
                if now.get() {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
        }

        #[test]
        fn sleep_and_wake() {
            let _alone = alone();
            let never = Cell::new(false);
            let mut core = Core::new(0);
            let can = core.registers();

            let mut sleep = pin!(running(can, true).into_sleep_async(when(&never)));
            waits(sleep.as_mut());
            assert_eq!(cccr(can), CSR);
            // First INIT, then CSA.
            core_writes(can, INIT, 0);
            waits(sleep.as_mut());
            core_writes(can, CSA, 0);
            let sleeping = done(ends(sleep.as_mut()));
            assert!(!recovery_is_on());

            let mut wake = pin!(sleeping.wake_async(when(&never)));
            waits(wake.as_mut());
            assert_eq!(cccr(can), INIT | CSA);
            core_writes(can, 0, CSA);
            done(ends(wake.as_mut()));
            assert_eq!(cccr(can), 0);
            assert!(recovery_is_on());
        }

        /// The core sets INIT just before the wait ends, the node must not stay off the bus.
        #[test]
        fn giving_up_a_sleep_stays_awake() {
            let _alone = alone();
            let now = Cell::new(false);
            let mut core = Core::new(0);
            let can = core.registers();
            let mut sleep = pin!(running(can, true).into_sleep_async(when(&now)));
            waits(sleep.as_mut());
            core_writes(can, INIT, 0);
            now.set(true);
            let (error, _running) = failed(ends(sleep.as_mut()));
            assert_eq!(error, Error::Timeout);
            assert_eq!(cccr(can), 0);
            assert!(recovery_is_on());
        }

        #[test]
        fn giving_up_a_wake_up_stays_asleep() {
            let _alone = alone();
            let now = Cell::new(false);
            let mut core = Core::new(INIT | CSA | CSR);
            let can = core.registers();
            let mut wake = pin!(asleep(can, true).wake_async(when(&now)));
            waits(wake.as_mut());
            now.set(true);
            let (error, _sleeping) = failed(ends(wake.as_mut()));
            assert_eq!(error, Error::Timeout);
            assert_eq!(cccr(can), INIT | CSA | CSR);
            assert!(!recovery_is_on());
        }

        #[test]
        fn power_down() {
            let _alone = alone();
            let now = Cell::new(false);
            let mut core = Core::new(INIT);
            let can = core.registers();
            let config: FdCan<ConfigMode> = driver(can, false);
            let mut down = pin!(config.into_powered_down_async(when(&now)));
            waits(down.as_mut());
            now.set(true);
            let (error, config) = failed(ends(down.as_mut()));
            assert_eq!(error, Error::Timeout);
            assert_eq!(cccr(can), INIT);

            // What is done counts, also when `give_up` has ended.
            core_writes(can, CSA, 0);
            done(ends(pin!(config.into_powered_down_async(when(&now)))));
            assert_eq!(cccr(can), INIT | CSA | CSR);
        }

        #[test]
        fn power_up_waits_for_the_clock_stop_to_end() {
            let _alone = alone();
            let now = Cell::new(false);
            let mut core = Core::new(INIT | CSA | CSR);
            let can = core.registers();
            let off: FdCan<PoweredDownMode> = driver(can, false);
            let mut up = pin!(off.into_config_mode_async(when(&now)));
            waits(up.as_mut());
            assert_eq!(cccr(can), INIT | CSA);
            now.set(true);
            let (error, _off) = failed(ends(up.as_mut()));
            assert_eq!(error, Error::Timeout);
        }
    }
}
