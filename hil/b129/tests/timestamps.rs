//! Timestamps and TX events on FDCAN1 (FEATURES.md S1 to S4, X5) in internal loopback, the checks are in
//! `hil/timestamps`. Needs only the board and a probe: internal loopback doesn't drive the TX pin.
#![no_std]
#![no_main]

use canzone::InterruptLine;
use core::sync::atomic::{AtomicU32, Ordering};
use embassy_stm32::interrupt;
use embassy_stm32::pac::{DMA1, DMAMUX1, TIM3};

/// TIM3's first compare event starts a DMA that writes one word into FDCAN1's TXBAR.
struct Tim3Dma;

/// What the DMA writes.
static REQUESTS: AtomicU32 = AtomicU32::new(0);

impl hil_timestamps::TimedStart for Tim3Dma {
    fn arm(&mut self, at: u16, frame: &canzone::ArmedTx) {
        self.disarm();
        REQUESTS.store(frame.request_bits(), Ordering::SeqCst);
        TIM3.ccr(0).write(|w| w.set_ccr(at));
        // RM0444 table "DMAMUX: assignment of multiplexer inputs to resources": 32 is TIM3_CH1
        DMAMUX1.ccr(0).write(|w| w.set_dmareq_id(32));
        DMA1.ch(0)
            .par()
            .write_value(frame.request_register() as u32);
        DMA1.ch(0).mar().write_value(REQUESTS.as_ptr() as u32);
        DMA1.ch(0).ndtr().write(|w| w.set_ndt(1));
        // one word from memory, highest priority: PL = 3, MSIZE = PSIZE = 32 bit, DIR, EN
        DMA1.ch(0)
            .cr()
            .write(|w| w.0 = 0x3000 | 0x0800 | 0x0200 | 0x10 | 1);
        TIM3.sr().write(|w| {
            // zeros clear, ones leave a flag as it is
            w.0 = !0;
            w.set_ccif(0, false);
        });
        TIM3.dier().modify(|w| w.set_ccde(0, true));
    }

    fn disarm(&mut self) -> bool {
        TIM3.dier().modify(|w| w.set_ccde(0, false));
        DMA1.ch(0).cr().write(|w| w.0 = 0);
        DMA1.ifcr().write(|w| w.0 = 0xF);
        DMA1.ch(0).ndtr().read().ndt() == 0
    }
}

#[interrupt]
fn TIM16_FDCAN_IT0() {
    hil_timestamps::on_interrupt(InterruptLine::Line0);
}

#[interrupt]
fn TIM17_FDCAN_IT1() {
    hil_timestamps::on_interrupt(InterruptLine::Line1);
}

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::config::{FrameTransmissionConfig, TimestampSource};
    use canzone::{FdCan, InternalLoopbackMode};
    use cortex_m::peripheral::NVIC;
    use embassy_stm32::pac::{Interrupt, TIM3};
    use hil_b129::Board;
    use hil_timestamps as checks;

    /// FDCAN1 in internal loopback with timestamps from `source`, TIM3 running.
    fn loopback(board: &mut Board, source: TimestampSource) -> FdCan<InternalLoopbackMode> {
        board.start_tim3();
        let mut can = board.fdcan1_config();
        can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
        can.set_timestamp_counter_source(source);
        defmt::unwrap!(can.into_internal_loopback())
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    #[test]
    fn rx_and_tx_stamps_agree(mut board: Board) {
        checks::rx_and_tx_stamps_agree(&mut loopback(&mut board, TimestampSource::FromTIM3));
    }

    #[test]
    fn stamp_is_the_start_of_the_frame(mut board: Board) {
        checks::stamp_is_the_start_of_the_frame(&mut loopback(
            &mut board,
            TimestampSource::FromTIM3,
        ));
    }

    #[test]
    fn counter_is_tim3(mut board: Board) {
        let mut can = loopback(&mut board, TimestampSource::FromTIM3);
        checks::counter_is_tim3(&mut can, || TIM3.cnt().read().cnt());
    }

    #[test]
    fn stamps_extend_over_wraps(mut board: Board) {
        checks::stamps_extend_over_wraps(&mut loopback(&mut board, TimestampSource::FromTIM3));
    }

    #[test]
    fn internal_counter_divides(mut board: Board) {
        let source = TimestampSource::Prescaler(checks::PRESCALER);
        checks::internal_counter_divides(&mut loopback(&mut board, source));
    }

    #[test]
    fn no_event_without_a_marker(mut board: Board) {
        checks::no_event_without_a_marker(&mut loopback(&mut board, TimestampSource::FromTIM3));
    }

    #[test]
    fn full_fifo_loses_the_newest_event(mut board: Board) {
        checks::full_fifo_loses_the_newest_event(&mut loopback(
            &mut board,
            TimestampSource::FromTIM3,
        ));
    }

    #[test]
    fn dma_starts_frames(mut board: Board) {
        let mut can = loopback(&mut board, TimestampSource::FromTIM3);
        checks::dma_starts_frames(&mut can, &mut super::Tim3Dma);
    }

    #[test]
    fn dma_start_called_off(mut board: Board) {
        let mut can = loopback(&mut board, TimestampSource::FromTIM3);
        checks::dma_start_called_off(&mut can, &mut super::Tim3Dma);
    }

    #[test]
    fn event_read_in_the_interrupt(mut board: Board) {
        let mut can = loopback(&mut board, TimestampSource::FromTIM3);
        // SAFETY: no critical section depends on these vectors being masked.
        unsafe {
            NVIC::unmask(Interrupt::TIM16_FDCAN_IT0);
            NVIC::unmask(Interrupt::TIM17_FDCAN_IT1);
        }
        checks::event_read_in_the_interrupt(&mut can);
    }
}
