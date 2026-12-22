//! Dedicated RX buffers and async receive on FDCAN1 (FEATURES.md Y2, Y3), in internal loopback. Needs only the board
//! and a probe: internal loopback doesn't drive the TX pin.
#![no_std]
#![no_main]

use canzone::{FdCanInstance, InterruptLine};
use embassy_stm32::interrupt;

#[interrupt]
fn FDCAN1_IT0() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line0);
}

#[interrupt]
fn FDCAN1_IT1() {
    canzone::on_interrupt(FdCanInstance::FdCan1, InterruptLine::Line1);
}

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::{
        ConfigMode, DataFieldSize, Error, FdCan, FilterAction, FilterMatch, Id,
        InternalLoopbackMode, Interrupts, MessageRamLayout, RxFifo, StandardFilter, StandardId,
        TxBufferIdx,
    };
    use cortex_m::peripheral::NVIC;
    use embassy_stm32::pac::Interrupt;
    use embassy_time::{Duration, Instant, block_for};
    use hil_b135::{
        Board, FRAME_TIMEOUT, IDS, block_on_woken, classic, fdcan1_config, pattern, send,
    };

    /// More than 32, so both NDAT registers are used.
    const BUFFERS: u8 = 40;
    /// The buffer of each of [IDS], at the edges of the two NDAT registers.
    const BUFFER_OF_ID: [u8; IDS.len()] = [0, 1, 31, 32, 33, 39];

    /// 4 standard and 3 extended filters, 4 elements in each FIFO, [BUFFERS] RX buffers and one TX buffer, all for 8
    /// bytes.
    fn buffer_layout(board: &mut Board) -> (MessageRamLayout, TxBufferIdx) {
        const SIZE: DataFieldSize = DataFieldSize::_8Bytes;
        let builder = defmt::unwrap!(board.builder.take());
        let (tx, builder) = defmt::unwrap!(
            builder
                .allocate_11bit_filters(4)
                .and_then(|b| b.allocate_29bit_filters(3))
                .and_then(|b| b.allocate_rx_fifo0_buffers(4, SIZE))
                .and_then(|b| b.allocate_rx_fifo1_buffers(4, SIZE))
                .and_then(|b| b.allocate_rx_buffers(BUFFERS, SIZE))
                .and_then(|b| b.allocate_tx_event_fifo_buffers(0))
                .map(|b| b.tx_buffer_element_size(SIZE))
                .and_then(|b| b.allocate_dedicated_tx_buffer())
                .ok()
        );
        let (layout, _) = defmt::unwrap!(
            builder
                .allocate_fifo_or_queue(0)
                .and_then(|b| b.allocate_triggers(0))
                .ok()
        );
        (layout, tx)
    }

    /// FDCAN1 in Config mode with [buffer_layout]. Every ID of [IDS] goes to its buffer, the others to FIFO 0. Both
    /// interrupt vectors are unmasked.
    fn config(board: &mut Board) -> (FdCan<ConfigMode>, TxBufferIdx) {
        let (layout, tx) = buffer_layout(board);
        let mut can = fdcan1_config(board, layout);
        let (mut standard, mut extended) = (0, 0);
        for (id, buffer) in IDS.into_iter().zip(BUFFER_OF_ID) {
            let index = match id {
                Id::Standard(_) => &mut standard,
                Id::Extended(_) => &mut extended,
            };
            defmt::unwrap!(can.set_rx_buffer_filter(*index, id, buffer));
            *index += 1;
        }
        // SAFETY: the handlers only touch atomics and the instance's own registers.
        unsafe {
            NVIC::unmask(Interrupt::FDCAN1_IT0);
            NVIC::unmask(Interrupt::FDCAN1_IT1);
        }
        (can, tx)
    }

    fn loopback(board: &mut Board) -> (FdCan<InternalLoopbackMode>, TxBufferIdx) {
        let (can, tx) = config(board);
        (defmt::unwrap!(can.into_internal_loopback()), tx)
    }

    /// An ID without a buffer.
    fn other_id() -> Id {
        Id::Standard(defmt::unwrap!(StandardId::new(0x321)))
    }

    /// Sends frame `n` of 8 bytes and waits until it has been received too.
    fn send_received(can: &mut FdCan<InternalLoopbackMode>, tx: TxBufferIdx, id: Id, n: usize) {
        send(can, tx, classic(id), &pattern(n, 8)[..8]);
        block_for(Duration::from_micros(200));
    }

    /// Requests frame `n` of 8 bytes without waiting: it arrives about 120 us later.
    fn request(can: &mut FdCan<InternalLoopbackMode>, tx: TxBufferIdx, id: Id, n: usize) {
        let data = pattern(n, 8);
        defmt::unwrap!(can.write_tx_buffer_pend(tx, classic(id), &data[..8]));
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// Each ID lands in its buffer, is read once, and frees no other buffer (Y2).
    #[test]
    fn ids_land_in_their_buffers(mut board: Board) {
        let (mut can, tx) = loopback(&mut board);
        let mut all = 0;
        for (n, (id, buffer)) in IDS.into_iter().zip(BUFFER_OF_ID).enumerate() {
            send_received(&mut can, tx, id, n);
            all |= 1 << buffer;
            defmt::assert_eq!(can.rx_buffers_with_data(), all);
        }
        for (n, (id, buffer)) in IDS.into_iter().zip(BUFFER_OF_ID).enumerate() {
            let mut buf = [0; 8];
            let frame = defmt::unwrap!(can.receive_buffer(buffer, &mut buf));
            let (header, len) = defmt::unwrap!(frame);
            defmt::assert_eq!(header.id, id);
            defmt::assert_eq!((header.len, len), (8, 8));
            defmt::assert_eq!(buf[..], pattern(n, 8)[..8]);
            all &= !(1 << buffer);
            defmt::assert_eq!(can.rx_buffers_with_data(), all);
            let again = defmt::unwrap!(can.receive_buffer(buffer, &mut buf));
            defmt::assert!(again.is_none());
        }
        defmt::assert_eq!(can.rx_fifo_fill_level(RxFifo::Fifo0), 0);
    }

    /// A buffer keeps its unread frame; the next one goes on to the filter behind (RM0468 Rev 3 p. 2522). Reading or
    /// discarding opens the buffer again.
    #[test]
    fn unread_buffer_is_locked(mut board: Board) {
        let (mut can, tx) = config(&mut board);
        let Id::Standard(id) = IDS[1] else {
            defmt::panic!("a standard ID");
        };
        let behind = StandardFilter {
            matching: FilterMatch::Dual(id, id),
            action: FilterAction::StoreInFifo1,
        };
        defmt::unwrap!(can.set_standard_filter(3, Some(behind)));
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        let (id, buffer) = (IDS[1], BUFFER_OF_ID[1]);
        let mut buf = [0; 8];

        send_received(&mut can, tx, id, 1);
        send_received(&mut can, tx, id, 2);
        defmt::unwrap!(defmt::unwrap!(can.receive_buffer(buffer, &mut buf)));
        defmt::assert_eq!(buf[..], pattern(1, 8)[..8]);
        defmt::unwrap!(defmt::unwrap!(can.receive_fifo(RxFifo::Fifo1, &mut buf)));
        defmt::assert_eq!(buf[..], pattern(2, 8)[..8]);

        send_received(&mut can, tx, id, 3);
        defmt::unwrap!(can.discard_buffer(buffer));
        let again = defmt::unwrap!(can.receive_buffer(buffer, &mut buf));
        defmt::assert!(again.is_none());
        send_received(&mut can, tx, id, 4);
        defmt::unwrap!(defmt::unwrap!(can.receive_buffer(buffer, &mut buf)));
        defmt::assert_eq!(buf[..], pattern(4, 8)[..8]);
        defmt::assert_eq!(can.rx_fifo_fill_level(RxFifo::Fifo1), 0);
    }

    /// Wrong indices are refused, a short `buf` leaves the frame in its buffer, and Config mode keeps it.
    #[test]
    fn frame_stays_until_taken(mut board: Board) {
        let (mut can, tx) = config(&mut board);
        defmt::assert!(matches!(
            can.set_rx_buffer_filter(0, IDS[0], BUFFERS),
            Err(Error::RxBufferIndexOutOfRange)
        ));
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        let mut buf = [0; 8];
        defmt::assert!(matches!(
            can.receive_buffer(BUFFERS, &mut buf),
            Err(Error::RxBufferIndexOutOfRange)
        ));

        let buffer = BUFFER_OF_ID[4];
        send_received(&mut can, tx, IDS[4], 4);
        defmt::assert!(matches!(
            can.receive_buffer(buffer, &mut buf[..7]),
            Err(Error::BufferTooSmall)
        ));
        let can = defmt::unwrap!(can.into_config_mode().map_err(|(e, _)| e));
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        defmt::unwrap!(defmt::unwrap!(can.receive_buffer(buffer, &mut buf)));
        defmt::assert_eq!(buf[..], pattern(4, 8)[..8]);
    }

    /// Both FIFOs and the buffers wake their receiver through the real interrupt handler, while the [FdCan] sends (Y3).
    #[test]
    fn receivers_are_woken(mut board: Board) {
        let (mut can, tx) = config(&mut board);
        let to_fifo1 = StandardFilter {
            matching: FilterMatch::Dual(StandardId::ZERO, StandardId::ZERO),
            action: FilterAction::StoreInFifo1,
        };
        defmt::unwrap!(can.set_standard_filter(0, Some(to_fifo1)));
        let mut can = defmt::unwrap!(can.into_internal_loopback());
        let mut fifo0 = can.rx_fifo_receiver(RxFifo::Fifo0);
        let mut fifo1 = can.rx_fifo_receiver(RxFifo::Fifo1);
        let mut buffers = can.rx_buffer_receiver();
        let mut buf = [0; 8];

        for n in 0..3 {
            request(&mut can, tx, other_id(), n);
            defmt::assert!(defmt::unwrap!(fifo0.try_receive(&mut buf)).is_none());
            let frame = block_on_woken(FRAME_TIMEOUT, fifo0.receive(&mut buf));
            let (header, _) = defmt::unwrap!(defmt::unwrap!(frame));
            defmt::assert_eq!(header.id, other_id());
            defmt::assert_eq!(buf[..], pattern(n, 8)[..8]);
            block_for(Duration::from_micros(50));

            request(&mut can, tx, Id::Standard(StandardId::ZERO), n + 10);
            let frame = block_on_woken(FRAME_TIMEOUT, fifo1.receive(&mut buf));
            defmt::unwrap!(defmt::unwrap!(frame));
            defmt::assert_eq!(buf[..], pattern(n + 10, 8)[..8]);
            block_for(Duration::from_micros(50));

            request(&mut can, tx, IDS[5], n + 20);
            let frame = block_on_woken(FRAME_TIMEOUT, buffers.receive(BUFFER_OF_ID[5], &mut buf));
            defmt::unwrap!(defmt::unwrap!(frame));
            defmt::assert_eq!(buf[..], pattern(n + 20, 8)[..8]);
            block_for(Duration::from_micros(50));

            request(&mut can, tx, IDS[2], n + 30);
            let frame = block_on_woken(FRAME_TIMEOUT, buffers.receive_any(&mut buf));
            let (buffer, header, _) = defmt::unwrap!(defmt::unwrap!(frame));
            defmt::assert_eq!((buffer, header.id), (BUFFER_OF_ID[2], IDS[2]));
            block_for(Duration::from_micros(50));
        }
        // A buffer too short for the frame: the error names the RX buffer, which keeps the frame.
        request(&mut can, tx, IDS[2], 40);
        let short = block_on_woken(FRAME_TIMEOUT, buffers.receive_any(&mut buf[..4]));
        defmt::assert_eq!(
            defmt::unwrap!(short).err(),
            Some((Error::BufferTooSmall, BUFFER_OF_ID[2]))
        );
        let frame = block_on_woken(FRAME_TIMEOUT, buffers.receive_any(&mut buf));
        let (buffer, _, _) = defmt::unwrap!(defmt::unwrap!(frame));
        defmt::assert_eq!(buffer, BUFFER_OF_ID[2]);
        defmt::assert_eq!(buf[..], pattern(40, 8)[..8]);

        let missing = block_on_woken(FRAME_TIMEOUT, buffers.receive(BUFFERS, &mut buf));
        let Some(Err(error)) = missing else {
            defmt::panic!("buffer {} does not exist", BUFFERS);
        };
        defmt::assert_eq!(error, Error::RxBufferIndexOutOfRange);
    }

    /// The wait starts at every moment around the arrival of the frame, and always sees it (Y3).
    #[test]
    fn no_wake_up_is_lost(mut board: Board) {
        let (mut can, tx) = loopback(&mut board);
        let mut fifo = can.rx_fifo_receiver(RxFifo::Fifo0);
        let mut buffers = can.rx_buffer_receiver();
        let mut buf = [0; 8];
        // Up to a few hundred microseconds, however many cycles a turn of the delay loop takes.
        for (n, cycles) in (4_000..40_000).step_by(64).enumerate() {
            let to_buffer = n % 2 == 0;
            let id = if to_buffer { IDS[0] } else { other_id() };
            request(&mut can, tx, id, n);
            cortex_m::asm::delay(cycles);
            let frame = if to_buffer {
                block_on_woken(FRAME_TIMEOUT, buffers.receive(BUFFER_OF_ID[0], &mut buf))
            } else {
                block_on_woken(FRAME_TIMEOUT, fifo.receive(&mut buf))
            };
            defmt::assert!(frame.is_some(), "not woken after {} cycles", cycles);
            defmt::assert_eq!(buf[..], pattern(n, 8)[..8]);
            let deadline = Instant::now() + FRAME_TIMEOUT;
            while !can.is_idle() {
                defmt::assert!(Instant::now() < deadline, "TX did not complete");
            }
            block_for(Duration::from_micros(50));
        }
    }

    /// Dropping a waiting future loses no frame, and `take_interrupt_flags` takes none away from a receiver (Y3).
    #[test]
    fn cancelled_wait_keeps_the_frame(mut board: Board) {
        let (mut can, tx) = loopback(&mut board);
        let mut fifo = can.rx_fifo_receiver(RxFifo::Fifo0);
        let mut buf = [0; 8];
        let nothing = block_on_woken(Duration::from_micros(500), fifo.receive(&mut buf));
        defmt::assert!(nothing.is_none());
        send_received(&mut can, tx, other_id(), 1);
        can.take_interrupt_flags(Interrupts::ALL);
        let frame = block_on_woken(FRAME_TIMEOUT, fifo.receive(&mut buf));
        defmt::unwrap!(defmt::unwrap!(frame));
        defmt::assert_eq!(buf[..], pattern(1, 8)[..8]);
    }
}
