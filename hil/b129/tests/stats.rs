//! The driver's frame and error counters on FDCAN1 (FEATURES.md E6, Y6), in internal loopback. Needs only the board and
//! a probe: internal loopback doesn't drive the TX pin.
#![no_std]
#![no_main]

use canzone::{FdCanInstance, InterruptLine};
use core::cell::RefCell;
use cortex_m::interrupt::Mutex;
use cortex_m_rt::exception;
use embassy_stm32::interrupt;

/// The receiver of FIFO 1 for [SysTick], see `an_interrupt_loses_no_count`.
static FROM_INTERRUPT: Mutex<RefCell<Option<canzone::RxFifoReceiver>>> =
    Mutex::new(RefCell::new(None));

/// Takes one frame out of FIFO 1, once per start of the timer.
#[exception]
fn SysTick() {
    /// Core clock, interrupt on, counter stopped.
    const STOPPED: u32 = 0b110;
    // SAFETY: only stops the timer, which the test starts again after this handler ran.
    unsafe { (*cortex_m::peripheral::SYST::PTR).csr.write(STOPPED) };
    // A short period may have ended again before the timer stopped.
    cortex_m::peripheral::SCB::clear_pendst();
    cortex_m::interrupt::free(|cs| {
        if let Some(receiver) = FROM_INTERRUPT.borrow(cs).borrow_mut().as_mut() {
            let frame = defmt::unwrap!(receiver.try_receive(&mut [0; 8]));
            defmt::assert!(frame.is_some(), "no frame in FIFO 1");
        }
    });
}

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
        CanEvent, FdCan, FilterAction, FilterMatch, Id, InternalLoopbackMode, Interrupts, RxFifo,
        RxFifoConfig, RxFifoMode, StandardFilter, StandardId, TxFrameHeader,
    };
    use cortex_m::peripheral::syst::SystClkSource;
    use cortex_m::peripheral::{NVIC, SYST};
    use embassy_stm32::pac::Interrupt;
    use embassy_time::{Duration, Instant, block_for};
    use hil_b129::{Board, classic};

    /// Zero at the start of every test: the target is reset before each.
    static COUNTERS: cnt::Counters<CanEvent> = cnt::counters!(CanEvent, fdcan1);

    /// Asserts the listed counts, and 0 for every other event.
    fn assert_counts(expected: &[(CanEvent, u64)]) {
        for event in CanEvent::ALL {
            let count = expected
                .iter()
                .find(|(e, _)| *e == event)
                .map_or(0, |(_, n)| *n);
            defmt::assert_eq!(COUNTERS.get(event), count, "{}", event);
        }
    }

    /// FDCAN1 in internal loopback, counting, with the counters' interrupts enabled and handled.
    fn counting(board: &mut Board, mode: RxFifoMode) -> FdCan<InternalLoopbackMode> {
        let mut can = board.fdcan1_config();
        can.set_rx_fifo_config(RxFifo::Fifo0, RxFifoConfig::new(mode));
        can.count_events(&COUNTERS);
        can.set_interrupts(CanEvent::INTERRUPTS);
        // SAFETY: no critical section depends on these vectors being masked.
        unsafe {
            NVIC::unmask(Interrupt::TIM16_FDCAN_IT0);
            NVIC::unmask(Interrupt::TIM17_FDCAN_IT1);
        }
        defmt::unwrap!(can.into_internal_loopback())
    }

    fn header() -> TxFrameHeader {
        classic(Id::Standard(defmt::unwrap!(StandardId::new(0x123))))
    }

    /// Sends a frame and waits until it was received and the interrupt handler ran.
    fn send_one(can: &mut FdCan<InternalLoopbackMode>, header: TxFrameHeader) {
        defmt::unwrap!(can.transmit(header, &[1, 2, 3]));
        block_for(Duration::from_millis(1));
    }

    fn receive(can: &mut FdCan<InternalLoopbackMode>) {
        let frame = defmt::unwrap!(can.receive_fifo(RxFifo::Fifo0, &mut [0u8; 8]));
        defmt::assert!(frame.is_some(), "no frame received");
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// Every frame sent and received counts once, nothing else counts.
    #[test]
    fn frames(mut board: Board) {
        let mut can = counting(&mut board, RxFifoMode::Blocking);
        for _ in 0..20 {
            send_one(&mut can, header());
            receive(&mut can);
        }
        assert_counts(&[(CanEvent::FramesReceived, 20), (CanEvent::FramesSent, 20)]);
    }

    /// Without interrupts, the last frame sent in each of the 3 buffers counts when the flag is taken.
    #[test]
    fn frames_without_interrupts(mut board: Board) {
        let mut can = board.fdcan1_config();
        can.count_events(&COUNTERS);
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        for _ in 0..5 {
            send_one(&mut can, header());
            receive(&mut can);
        }
        assert_counts(&[(CanEvent::FramesReceived, 5), (CanEvent::FramesSent, 2)]);
        can.take_interrupt_flags(Interrupts::ALL);
        assert_counts(&[(CanEvent::FramesReceived, 5), (CanEvent::FramesSent, 5)]);
    }

    /// Frames past the 3 elements of the FIFO count as lost, and are still reported by the driver (Y6).
    #[test]
    fn lost_frames(mut board: Board) {
        let mut can = counting(&mut board, RxFifoMode::Blocking);
        for _ in 0..5 {
            send_one(&mut can, header());
        }
        assert_counts(&[(CanEvent::FramesSent, 5), (CanEvent::RxFifo0Lost, 2)]);
        defmt::assert!(can.take_rx_fifo_message_lost(RxFifo::Fifo0));
        for _ in 0..3 {
            receive(&mut can);
        }
        assert_counts(&[
            (CanEvent::FramesReceived, 3),
            (CanEvent::FramesSent, 5),
            (CanEvent::RxFifo0Lost, 2),
        ]);
    }

    /// A loss from before the counters were given doesn't count, the next one does.
    #[test]
    fn flags_from_before_do_not_count(mut board: Board) {
        let can = board.fdcan1_config();
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        for _ in 0..5 {
            send_one(&mut can, header());
        }
        let lost = Interrupts::rx_fifo_message_lost(RxFifo::Fifo0);
        defmt::assert!(can.interrupt_flags().contains(lost));
        can.count_events(&COUNTERS);
        can.take_interrupt_flags(Interrupts::ALL);
        assert_counts(&[]);
        send_one(&mut can, header());
        can.take_interrupt_flags(Interrupts::ALL);
        assert_counts(&[(CanEvent::FramesSent, 1), (CanEvent::RxFifo0Lost, 1)]);
    }

    /// Starts [super::SysTick] once, `cycles` from now.
    fn start_tick(timer: &mut SYST, cycles: u32) {
        timer.set_reload(cycles);
        timer.clear_current();
        timer.enable_counter();
    }

    /// An interrupt handler takes frames out of FIFO 1 while the thread takes them out of FIFO 0. The interrupt comes
    /// one cycle later each round until it comes after the thread's call, so it meets every step of the count.
    #[test]
    fn an_interrupt_loses_no_count(mut board: Board) {
        const CYCLES_MAX: u32 = 10_000;
        let to_fifo1 = StandardFilter {
            matching: FilterMatch::Dual(StandardId::MAX, StandardId::MAX),
            action: FilterAction::StoreInFifo1,
        };
        let mut can = board.fdcan1_config();
        defmt::unwrap!(can.set_standard_filter(0, Some(to_fifo1)));
        can.count_events(&COUNTERS);
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        let mut fifo0 = can.rx_fifo_receiver(RxFifo::Fifo0);
        let fifo1 = can.rx_fifo_receiver(RxFifo::Fifo1);
        cortex_m::interrupt::free(|cs| {
            super::FROM_INTERRUPT.borrow(cs).replace(Some(fifo1));
        });
        // SAFETY: nothing else uses the SysTick timer, embassy-time runs on TIM2.
        let mut timer = unsafe { cortex_m::Peripherals::steal() }.SYST;
        timer.set_clock_source(SystClkSource::Core);
        timer.enable_interrupt();

        let wait_for = |can: &FdCan<InternalLoopbackMode>, levels: (u8, u8)| {
            let deadline = Instant::now() + Duration::from_millis(10);
            while (
                can.rx_fifo_fill_level(RxFifo::Fifo0),
                can.rx_fifo_fill_level(RxFifo::Fifo1),
            ) != levels
            {
                defmt::assert!(Instant::now() < deadline, "FIFO levels: not {}", levels);
            }
        };
        let mut rounds = 0;
        for cycles in 1..CYCLES_MAX {
            for id in [StandardId::ZERO, StandardId::MAX] {
                defmt::unwrap!(can.transmit(classic(Id::Standard(id)), &[1, 2, 3]));
            }
            wait_for(&can, (1, 1));
            start_tick(&mut timer, cycles);
            let frame = defmt::unwrap!(fifo0.try_receive(&mut [0; 8]));
            let came_after = can.rx_fifo_fill_level(RxFifo::Fifo1) == 1;
            defmt::assert!(frame.is_some());
            wait_for(&can, (0, 0));
            rounds += 1;
            defmt::assert_eq!(
                COUNTERS.get(CanEvent::FramesReceived),
                2 * rounds,
                "interrupt after {} cycles",
                cycles
            );
            if came_after {
                return;
            }
        }
        defmt::panic!("the interrupt never came after the call");
    }

    /// In overwrite mode the controller drops frames without a flag: of 5 frames 2 are read, none counts as lost (Y6).
    #[test]
    fn overwritten_frames_do_not_count(mut board: Board) {
        let mut can = counting(&mut board, RxFifoMode::Overwrite);
        for _ in 0..5 {
            send_one(&mut can, header());
        }
        for _ in 0..2 {
            receive(&mut can);
        }
        defmt::assert_eq!(can.rx_fifo_fill_level(RxFifo::Fifo0), 0);
        assert_counts(&[(CanEvent::FramesReceived, 2), (CanEvent::FramesSent, 5)]);
    }

    /// TX events past the 3 elements of the TX event FIFO count as lost (X5).
    #[test]
    fn lost_tx_events(mut board: Board) {
        let mut can = counting(&mut board, RxFifoMode::Blocking);
        for marker in 0..5u8 {
            let header = TxFrameHeader {
                marker: Some(marker),
                ..header()
            };
            send_one(&mut can, header);
            receive(&mut can);
        }
        assert_counts(&[
            (CanEvent::FramesReceived, 5),
            (CanEvent::FramesSent, 5),
            (CanEvent::TxEventLost, 2),
        ]);
    }
}
