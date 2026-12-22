//! The ECC monitor of the message RAM (FEATURES.md E5) on FDCAN1 in internal loopback. Needs only the board and a
//! probe.
//!
//! An ECC error can't be provoked: the part has no way to switch RAM ECC off or to write a wrong code. These tests
//! check that the monitor runs, that initialised message RAM gives no error, and the way back after one.
#![no_std]
#![no_main]

use embassy_stm32::interrupt;
use portable_atomic::{AtomicU32, Ordering};

/// Runs of the handler of the vector `ECC`.
static INTERRUPTS: AtomicU32 = AtomicU32::new(0);

#[interrupt]
fn ECC() {
    INTERRUPTS.fetch_add(1, Ordering::Relaxed);
    if let Some(error) = canzone::ram_errors::on_interrupt() {
        defmt::error!("{}", error);
    }
}

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use super::INTERRUPTS;
    use canzone::config::GlobalFilter;
    use canzone::{
        CanEvent, DataFieldSize, FdCan, FdCanInstance, FilterAction, FilterMatch,
        InternalLoopbackMode, MessageRamBuilder, MessageRamLayout, RamBuilderInitialState, RxFifo,
        StandardFilter, StandardId, ram_errors,
    };
    use cortex_m::peripheral::NVIC;
    use embassy_stm32::pac::Interrupt;
    use hil_b135::{Board, IDS, classic, fdcan1_config, pattern, receive};
    use portable_atomic::Ordering;

    /// Configuration and status of monitor 3 of the RAMECC unit in the D2 domain (RM0468 Rev 3 p. 146).
    const M3CR: *const u32 = 0x4802_3060 as *const u32;
    const M3SR: *const u32 = 0x4802_3064 as *const u32;

    /// Zero at the start of every test: the target is reset before each.
    static COUNTERS: cnt::Counters<CanEvent> = cnt::counters!(CanEvent, fdcan1);

    fn monitor_registers() -> (u32, u32) {
        // SAFETY: registers of the RAMECC unit, reading them changes nothing.
        unsafe { (M3CR.read_volatile(), M3SR.read_volatile()) }
    }

    /// One standard filter, 8 elements in FIFO0 and in the TX FIFO.
    fn layout(builder: MessageRamBuilder<RamBuilderInitialState>) -> MessageRamLayout {
        let (layout, _) = defmt::unwrap!(
            builder
                .allocate_11bit_filters(1)
                .and_then(|b| b.allocate_29bit_filters(0))
                .and_then(|b| b.allocate_rx_fifo0_buffers(8, DataFieldSize::_8Bytes))
                .and_then(|b| b.allocate_rx_fifo1_buffers(0, DataFieldSize::_8Bytes))
                .map(|b| b.skip_dedicated_buffers())
                .and_then(|b| b.allocate_tx_event_fifo_buffers(0))
                .map(|b| b.tx_buffer_element_size(DataFieldSize::_8Bytes))
                .and_then(|b| b.allocate_fifo_or_queue(8))
                .and_then(|b| b.allocate_triggers(0))
                .ok()
        );
        layout
    }

    /// Accepts 0x125 only.
    fn filter() -> StandardFilter {
        StandardFilter {
            matching: FilterMatch::Dual(
                defmt::unwrap!(StandardId::new(0x125)),
                defmt::unwrap!(StandardId::new(0x125)),
            ),
            action: FilterAction::StoreInFifo0,
        }
    }

    /// Sends 0x125 `frames` times and receives it.
    fn traffic(can: &mut FdCan<InternalLoopbackMode>, frames: usize) {
        for n in 0..frames {
            defmt::unwrap!(can.transmit(classic(IDS[1]), &pattern(n, 8)[..8]));
            let mut buf = [0u8; 8];
            let (header, copied) = receive(can, RxFifo::Fifo0, &mut buf);
            defmt::assert_eq!((header.id, copied), (IDS[1], 8));
            defmt::assert_eq!(buf[..], pattern(n, 8)[..8]);
        }
    }

    fn assert_no_error(can: &mut FdCan<InternalLoopbackMode>) {
        defmt::assert_eq!(monitor_registers(), (0b11_1100, 0));
        defmt::assert_eq!(can.take_ram_error(), None);
        defmt::assert_eq!(INTERRUPTS.load(Ordering::Relaxed), 0);
        defmt::assert_eq!(COUNTERS.get(CanEvent::RamErrorCorrected), 0);
        defmt::assert_eq!(COUNTERS.get(CanEvent::RamErrorUncorrected), 0);
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// The part is accepted, the monitor runs, and traffic through a zeroed layout causes no error. Then the same after
    /// the recovery, which clears the filter and nothing else.
    #[test]
    fn silent_monitor_and_recovery(mut board: Board) {
        let l = layout(defmt::unwrap!(board.builder.take()));
        let mut can = fdcan1_config(&mut board, l);
        can.set_global_filter(GlobalFilter::reject_all());
        defmt::unwrap!(can.set_standard_filter(0, Some(filter())));
        can.count_events(&COUNTERS);
        defmt::unwrap!(ram_errors::enable());
        // SAFETY: no critical section depends on this vector being masked.
        unsafe { NVIC::unmask(Interrupt::ECC) };
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        traffic(&mut can, 100);
        assert_no_error(&mut can);

        let mut can = defmt::unwrap!(can.into_config_mode().map_err(|(e, _)| e));
        can.rewrite_message_ram();
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        // no filter takes the frame any more
        defmt::unwrap!(can.transmit(classic(IDS[1]), &[0; 8]));
        embassy_time::block_for(embassy_time::Duration::from_millis(1));
        defmt::assert_eq!(can.rx_fifo_fill_level(RxFifo::Fifo0), 0);

        let mut can = defmt::unwrap!(can.into_config_mode().map_err(|(e, _)| e));
        defmt::unwrap!(can.set_standard_filter(0, Some(filter())));
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        traffic(&mut can, 100);
        assert_no_error(&mut can);
    }

    /// Before `enable` the driver leaves the monitor alone.
    #[test]
    fn off_until_enabled(mut board: Board) {
        let can = defmt::unwrap!(board.instances.take_enabled(FdCanInstance::FdCan1));
        let mut can = defmt::unwrap!(can.into_config_mode());
        defmt::assert_eq!(can.take_ram_error(), None);
        defmt::assert_eq!(monitor_registers().0, 0);
    }
}
