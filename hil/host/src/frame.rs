//! Classic CAN frames as a raw CAN socket of Linux reads and writes them.

use hil_common::id_sweep::SweepId;

/// Size of `struct can_frame` (`linux/can.h`): the ID, the length, 3 bytes not used here and 8 data bytes.
pub const RAW_LEN: usize = 16;

/// Most data bytes in a classic frame.
const DATA_LEN_MAX: usize = 8;

/// A classic CAN frame.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    /// The ID.
    pub id: SweepId,
    /// Whether it is a remote frame, which has no data.
    pub remote: bool,
    data: [u8; DATA_LEN_MAX],
    len: usize,
}

/// What a socket reads.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Event {
    /// A frame of the bus, or one of this program that was sent.
    Frame(Frame),
    /// The adapter counted too many errors and left the bus.
    BusOff,
}

impl Frame {
    /// A data frame. Data after the 8th byte is left out.
    pub fn new(id: SweepId, bytes: &[u8]) -> Self {
        let len = bytes.len().min(DATA_LEN_MAX);
        let mut data = [0; DATA_LEN_MAX];
        data[..len].copy_from_slice(&bytes[..len]);
        Self {
            id,
            remote: false,
            data,
            len,
        }
    }

    /// The data bytes.
    pub fn data(&self) -> &[u8] {
        &self.data[..self.len]
    }

    /// The bytes to write to the socket.
    pub fn to_raw(self) -> [u8; RAW_LEN] {
        let mut id = self.id.raw;
        if self.id.extended {
            id |= libc::CAN_EFF_FLAG;
        }
        if self.remote {
            id |= libc::CAN_RTR_FLAG;
        }
        let mut raw = [0; RAW_LEN];
        raw[..4].copy_from_slice(&id.to_ne_bytes());
        raw[4] = self.len as u8;
        raw[8..].copy_from_slice(&self.data);
        raw
    }
}

impl Event {
    /// Decodes the bytes read from the socket. Bus-off is the only error the socket asks for.
    pub fn from_raw(raw: &[u8; RAW_LEN]) -> Self {
        let word = u32::from_ne_bytes([raw[0], raw[1], raw[2], raw[3]]);
        if word & libc::CAN_ERR_FLAG != 0 {
            return Self::BusOff;
        }
        let extended = word & libc::CAN_EFF_FLAG != 0;
        let mask = if extended {
            libc::CAN_EFF_MASK
        } else {
            libc::CAN_SFF_MASK
        };
        let id = SweepId {
            raw: word & mask,
            extended,
        };
        let remote = word & libc::CAN_RTR_FLAG != 0;
        // a remote frame has a length without data
        let len = if remote { 0 } else { usize::from(raw[4]) };
        Self::Frame(Frame {
            remote,
            ..Frame::new(id, &raw[8..8 + len.min(DATA_LEN_MAX)])
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(raw: u32, extended: bool) -> SweepId {
        SweepId { raw, extended }
    }

    #[test]
    fn a_frame_has_the_layout_of_the_kernel() {
        let raw = Frame::new(id(0x125, false), &[1, 2, 3]).to_raw();
        assert_eq!(raw[..4], 0x125_u32.to_ne_bytes(), "ID");
        assert_eq!(raw[4..8], [3, 0, 0, 0], "length and unused bytes");
        assert_eq!(raw[8..], [1, 2, 3, 0, 0, 0, 0, 0], "data");
        let raw = Frame::new(id(0x125, true), &[]).to_raw();
        assert_eq!(raw[..4], 0x8000_0125_u32.to_ne_bytes(), "extended ID");
    }

    #[test]
    fn a_frame_survives_the_way_there_and_back() {
        for (raw, extended) in [(0, false), (0x7FF, false), (0, true), (0x1FFF_FFFF, true)] {
            for len in 0..=DATA_LEN_MAX {
                let frame = Frame::new(id(raw, extended), &[0xA5; DATA_LEN_MAX][..len]);
                assert_eq!(
                    Event::from_raw(&frame.to_raw()),
                    Event::Frame(frame),
                    "{raw:#x} {len}"
                );
            }
        }
    }

    #[test]
    fn a_remote_frame_has_no_data() {
        let mut raw = Frame::new(id(5, false), &[1, 2]).to_raw();
        raw[..4].copy_from_slice(&0x4000_0005_u32.to_ne_bytes());
        let Event::Frame(frame) = Event::from_raw(&raw) else {
            panic!("a remote frame is no error");
        };
        assert!(frame.remote, "{frame:?}");
        assert_eq!((frame.id, frame.data()), (id(5, false), &[][..]));
    }

    #[test]
    fn an_impossible_length_is_cut() {
        let mut raw = Frame::new(id(5, false), &[1; 8]).to_raw();
        raw[4] = 255;
        assert_eq!(
            Event::from_raw(&raw),
            Event::Frame(Frame::new(id(5, false), &[1; 8]))
        );
    }

    #[test]
    fn an_error_frame_is_bus_off() {
        let mut raw = [0; RAW_LEN];
        raw[..4].copy_from_slice(&(libc::CAN_ERR_FLAG | libc::CAN_ERR_BUSOFF).to_ne_bytes());
        assert_eq!(Event::from_raw(&raw), Event::BusOff);
    }
}
