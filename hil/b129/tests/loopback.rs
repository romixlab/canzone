//! Internal loopback on FDCAN1 (FEATURES.md R5, F2, F3, Q4): the lite TX FIFO, RX FIFOs and filter lists without a
//! second node.
//! Internal loopback doesn't drive the TX pin, so the bus may stay connected.
#![no_std]
#![no_main]

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use canzone::config::FrameTransmissionConfig;
    use canzone::config::{GlobalFilter, NonMatchingFilter};
    use canzone::pac::message_ram::FrameFormat;
    use canzone::{
        Error, ExtendedFilter, ExtendedId, FdCan, FilterAction, FilterMatch, Id,
        InternalLoopbackMode, RxFifo, StandardFilter, StandardId, TxFrameHeader,
    };
    use embassy_time::{Duration, block_for};
    use hil_b129::{Board, classic, pattern};

    fn ids() -> [Id; 5] {
        // SAFETY: values are in range.
        unsafe {
            [
                Id::Standard(StandardId::new_unchecked(0)),
                Id::Standard(StandardId::new_unchecked(0x123)),
                Id::Standard(StandardId::new_unchecked(0x7FF)),
                Id::Extended(ExtendedId::new_unchecked(0x1234_5678)),
                Id::Extended(ExtendedId::new_unchecked(0x1FFF_FFFF)),
            ]
        }
    }

    fn loopback(board: &mut Board, fd: bool) -> FdCan<InternalLoopbackMode> {
        let mut can = board.fdcan1_config();
        if fd {
            can.set_frame_transmit(FrameTransmissionConfig::AllowFdCanAndBRS);
        }
        defmt::unwrap!(can.into_internal_loopback())
    }

    /// Waits until a frame arrives in FIFO0 (loopback frame takes well under a millisecond).
    fn receive(
        can: &mut FdCan<InternalLoopbackMode>,
        buf: &mut [u8],
    ) -> (canzone::RxFrameHeader, usize) {
        receive_from(can, RxFifo::Fifo0, buf)
    }

    /// Waits until a frame arrives in `fifo`.
    fn receive_from(
        can: &mut FdCan<InternalLoopbackMode>,
        fifo: RxFifo,
        buf: &mut [u8],
    ) -> (canzone::RxFrameHeader, usize) {
        for _ in 0..100 {
            if let Some(r) = defmt::unwrap!(can.receive_fifo(fifo, buf)) {
                return r;
            }
            block_for(Duration::from_micros(50));
        }
        defmt::panic!("no frame received");
    }

    #[init]
    fn init() -> Board {
        Board::init()
    }

    /// Every ID class and 0..=8 bytes, classic CAN.
    #[test]
    fn classic_ids_and_lengths(mut board: Board) {
        let mut can = loopback(&mut board, false);
        let mut n = 0;
        for id in ids() {
            for len in 0..=8 {
                let data = pattern(n, len);
                defmt::unwrap!(can.transmit(classic(id), &data[..len]));
                let mut buf = [0u8; 8];
                let (h, copied) = receive(&mut can, &mut buf);
                defmt::assert_eq!(h.id, id);
                defmt::assert_eq!(h.len as usize, len);
                defmt::assert_eq!(copied, len);
                defmt::assert!(matches!(h.frame_format, FrameFormat::Classic));
                defmt::assert!(!h.rtr && !h.bit_rate_switching && !h.truncated);
                defmt::assert_eq!(buf[..len], data[..len]);
                n += 1;
            }
        }
        defmt::assert!(!can.take_rx_fifo_message_lost(RxFifo::Fifo0));
    }

    /// FD lengths with and without BRS.
    #[test]
    fn fd_lengths_with_and_without_brs(mut board: Board) {
        let mut can = loopback(&mut board, true);
        let mut n = 0;
        for brs in [false, true] {
            for len in [0usize, 1, 7, 8, 12, 16, 20, 24, 32, 48, 64] {
                let data = pattern(n, len);
                let mut h = TxFrameHeader::fd_brs(ids()[1]);
                h.bit_rate_switching = brs;
                defmt::unwrap!(can.transmit(h, &data[..len]));
                let mut buf = [0u8; 64];
                let (rh, copied) = receive(&mut can, &mut buf);
                defmt::assert_eq!(rh.len as usize, len);
                defmt::assert_eq!(copied, len);
                defmt::assert!(matches!(rh.frame_format, FrameFormat::FD));
                defmt::assert_eq!(rh.bit_rate_switching, brs);
                defmt::assert_eq!(buf[..len], data[..len]);
                n += 1;
            }
        }
    }

    /// 3 frames queued back to back come out in order.
    #[test]
    fn tx_fifo_order(mut board: Board) {
        let mut can = loopback(&mut board, false);
        for i in 0..3u8 {
            defmt::unwrap!(can.transmit(classic(ids()[1]), &[i]));
        }
        // TxQueueFull can't be asserted here: in loopback the first frame leaves within ~100 µs. It is tested on
        // a bus without ACK, where frames stay pending (Q5a).
        for i in 0..3u8 {
            let mut buf = [0u8; 8];
            let (_, n) = receive(&mut can, &mut buf);
            defmt::assert_eq!((n, buf[0]), (1, i));
        }
        defmt::assert!(can.is_idle());
    }

    /// Wrong data length is rejected without touching the FIFO.
    #[test]
    fn wrong_length(mut board: Board) {
        let mut can = loopback(&mut board, false);
        defmt::assert!(matches!(
            can.transmit(classic(ids()[0]), &[0; 9]),
            Err(Error::WrongDataSize)
        ));
        defmt::assert!(can.is_idle());
    }

    /// The fixed lite lists: elements at both ends of each list route, reject and report their index; frames no
    /// element matches go by the global filter (F2, F3). Extended elements 0 and 7 are the two mask filters of
    /// WireWeaver's Chorus node 16: `CanFilter::to_node(16)` and `CanFilter::MULTICAST` (groups and all).
    #[test]
    fn filter_elements(mut board: Board) {
        let mut c = board.fdcan1_config();
        defmt::assert_eq!(c.filter_counts(), (28, 8));
        let sid = |raw| defmt::unwrap!(StandardId::new(raw));
        let eid = |raw| defmt::unwrap!(ExtendedId::new(raw));
        defmt::unwrap!(c.set_standard_filter(
            0,
            Some(StandardFilter {
                matching: FilterMatch::Dual(sid(0x100), sid(0x101)),
                action: FilterAction::Reject,
            })
        ));
        defmt::unwrap!(c.set_standard_filter(
            27,
            Some(StandardFilter {
                matching: FilterMatch::Range {
                    from: sid(0x100),
                    to: sid(0x1FF)
                },
                action: FilterAction::StoreInFifo1,
            })
        ));
        defmt::unwrap!(c.set_extended_filter(
            0,
            Some(ExtendedFilter {
                matching: FilterMatch::Mask {
                    id: eid(0x0082_0000),
                    mask: eid(0x008F_E000)
                },
                action: FilterAction::StoreInFifo0,
            })
        ));
        defmt::unwrap!(c.set_extended_filter(
            7,
            Some(ExtendedFilter {
                matching: FilterMatch::Mask {
                    id: eid(0x008C_0000),
                    mask: eid(0x008C_0000)
                },
                action: FilterAction::StoreInFifo1,
            })
        ));
        defmt::assert_eq!(
            c.set_standard_filter(28, None),
            Err(Error::FilterIndexOutOfRange)
        );
        defmt::assert_eq!(
            c.set_extended_filter(8, None),
            Err(Error::FilterIndexOutOfRange)
        );
        c.set_global_filter(
            GlobalFilter::reject_all().set_handle_standard_frames(NonMatchingFilter::IntoRxFifo0),
        );
        let mut can = defmt::unwrap!(c.into_internal_loopback());

        // (id, FIFO, element index) for accepted frames, None for rejected ones
        let cases: [(Id, Option<(RxFifo, Option<u8>)>); 7] = [
            (Id::Standard(sid(0x101)), None),
            (Id::Standard(sid(0x102)), Some((RxFifo::Fifo1, Some(27)))),
            (Id::Standard(sid(0x200)), Some((RxFifo::Fifo0, None))),
            // to node 16 from node 63; to all from node 63; to node 17; bit 23 clear (Cyphal) to node 16
            (
                Id::Extended(eid(0x0082_0FC0)),
                Some((RxFifo::Fifo0, Some(0))),
            ),
            (
                Id::Extended(eid(0x008F_EFC0)),
                Some((RxFifo::Fifo1, Some(7))),
            ),
            (Id::Extended(eid(0x0082_2FC0)), None),
            (Id::Extended(eid(0x0002_0FC0)), None),
        ];
        for (n, (id, expected)) in cases.into_iter().enumerate() {
            defmt::unwrap!(can.transmit(classic(id), &pattern(n, 4)[..4]));
            block_for(Duration::from_micros(500));
            match expected {
                None => {
                    defmt::assert_eq!(can.rx_fifo_fill_level(RxFifo::Fifo0), 0);
                    defmt::assert_eq!(can.rx_fifo_fill_level(RxFifo::Fifo1), 0);
                }
                Some((fifo, index)) => {
                    let mut buf = [0u8; 8];
                    let (h, _) = receive_from(&mut can, fifo, &mut buf);
                    defmt::assert_eq!(h.id, id);
                    defmt::assert_eq!(h.filter_index, index);
                }
            }
        }
    }
}
