//! Async receive on FDCAN1 (FEATURES.md Y3), in internal loopback. Needs only the board and a probe: internal loopback
//! doesn't drive the TX pin.
#![no_std]
#![no_main]

use canzone::{FdCanInstance, InterruptLine};
use embassy_stm32::interrupt;

#[interrupt]
fn TIM16_FDCAN_IT0() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line0);
}

#[interrupt]
fn TIM17_FDCAN_IT1() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line1);
}

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::{
        FdCan, FilterAction, FilterMatch, Id, InternalLoopbackMode, RxFifo, StandardFilter,
        StandardId,
    };
    use cortex_m::peripheral::NVIC;
    use embassy_stm32::pac::Interrupt;
    use embassy_time::{Duration, block_for};
    use hil_b129::{Board, block_on_woken, classic, pattern};

    /// Generous upper bound for one frame.
    const FRAME_TIMEOUT: Duration = Duration::from_millis(10);

    /// FDCAN1 in internal loopback with both interrupt vectors unmasked. The highest standard ID goes to FIFO 1, all
    /// others to FIFO 0.
    fn loopback(board: &mut Board) -> FdCan<InternalLoopbackMode> {
        let mut can = board.fdcan1_config();
        let to_fifo1 = StandardFilter {
            matching: FilterMatch::Dual(StandardId::MAX, StandardId::MAX),
            action: FilterAction::StoreInFifo1,
        };
        defmt::unwrap!(can.set_standard_filter(0, Some(to_fifo1)));
        // SAFETY: the handlers only touch atomics and the instance's own registers.
        unsafe {
            NVIC::unmask(Interrupt::TIM16_FDCAN_IT0);
            NVIC::unmask(Interrupt::TIM17_FDCAN_IT1);
        }
        defmt::unwrap!(can.into_internal_loopback())
    }

    /// The ID that goes to `fifo`.
    fn id_for(fifo: RxFifo) -> Id {
        Id::Standard(match fifo {
            RxFifo::Fifo0 => StandardId::ZERO,
            RxFifo::Fifo1 => StandardId::MAX,
        })
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// Each FIFO wakes its receiver through the real interrupt handler, while the [FdCan] sends.
    #[test]
    fn receivers_are_woken(mut board: Board) {
        let mut can = loopback(&mut board);
        let fifos = [RxFifo::Fifo0, RxFifo::Fifo1];
        let mut receivers = fifos.map(|fifo| can.rx_fifo_receiver(fifo));
        let mut buf = [0; 8];
        for n in 0..6 {
            let id = id_for(fifos[n % 2]);
            let receiver = &mut receivers[n % 2];
            defmt::unwrap!(can.transmit(classic(id), &pattern(n, 8)[..8]));
            defmt::assert!(defmt::unwrap!(receiver.try_receive(&mut buf)).is_none());
            let frame = block_on_woken(FRAME_TIMEOUT, receiver.receive(&mut buf));
            let (header, len) = defmt::unwrap!(defmt::unwrap!(frame));
            defmt::assert_eq!((header.id, len), (id, 8));
            defmt::assert_eq!(buf[..], pattern(n, 8)[..8]);
        }
    }

    /// The wait starts at every moment around the arrival of the frame, and always sees it.
    #[test]
    fn no_wake_up_is_lost(mut board: Board) {
        let mut can = loopback(&mut board);
        let mut receiver = can.rx_fifo_receiver(RxFifo::Fifo0);
        let mut buf = [0; 8];
        // Up to a few hundred microseconds, however many cycles a turn of the delay loop takes.
        for (n, cycles) in (2_000..20_000).step_by(32).enumerate() {
            let id = id_for(RxFifo::Fifo0);
            defmt::unwrap!(can.transmit(classic(id), &pattern(n, 8)[..8]));
            cortex_m::asm::delay(cycles);
            let frame = block_on_woken(FRAME_TIMEOUT, receiver.receive(&mut buf));
            defmt::assert!(frame.is_some(), "not woken after {} cycles", cycles);
            defmt::assert_eq!(buf[..], pattern(n, 8)[..8]);
            block_for(Duration::from_micros(50));
        }
    }

    /// Dropping a waiting future loses no frame.
    #[test]
    fn cancelled_wait_keeps_the_frame(mut board: Board) {
        let mut can = loopback(&mut board);
        let mut receiver = can.rx_fifo_receiver(RxFifo::Fifo0);
        let mut buf = [0; 8];
        let nothing = block_on_woken(Duration::from_micros(500), receiver.receive(&mut buf));
        defmt::assert!(nothing.is_none());
        let id = id_for(RxFifo::Fifo0);
        defmt::unwrap!(can.transmit(classic(id), &pattern(1, 8)[..8]));
        block_for(Duration::from_millis(1));
        let frame = block_on_woken(FRAME_TIMEOUT, receiver.receive(&mut buf));
        defmt::unwrap!(defmt::unwrap!(frame));
        defmt::assert_eq!(buf[..], pattern(1, 8)[..8]);
    }
}
