//! A raw CAN socket of Linux (`Documentation/networking/can.rst` of the kernel).

use crate::frame::{Event, Frame, RAW_LEN};
use crate::sweep::Bus;
use std::ffi::{CString, NulError};
use std::fs::File;
use std::io::{self, ErrorKind, Read, Write};
use std::mem;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::time::{Duration, Instant};

/// Why a socket could not be opened.
#[derive(Debug, thiserror::Error)]
pub enum OpenError {
    /// The name has a zero byte.
    #[error("{name:?} is no name of a network interface")]
    Name {
        /// The name asked for.
        name: String,
        /// Where the zero byte is.
        source: NulError,
    },
    /// No interface has this name.
    #[error("there is no network interface {name}")]
    Interface {
        /// The name asked for.
        name: String,
        /// The error of the system.
        source: io::Error,
    },
    /// The kernel refused a step.
    #[error("cannot {step} the raw CAN socket")]
    Socket {
        /// What was tried.
        step: &'static str,
        /// The error of the system.
        source: io::Error,
    },
}

/// A socket on one CAN interface. It also reads its own frames once they were sent.
pub struct CanSocket {
    file: File,
    opened: Instant,
}

impl CanSocket {
    /// Opens the interface, `can0` for example.
    pub fn open(interface: &str) -> Result<Self, OpenError> {
        let name = CString::new(interface).map_err(|source| OpenError::Name {
            name: interface.to_owned(),
            source,
        })?;
        // SAFETY: `name` ends with a zero byte and lives until the call returns.
        let index = unsafe { libc::if_nametoindex(name.as_ptr()) };
        if index == 0 {
            return Err(OpenError::Interface {
                name: interface.to_owned(),
                source: io::Error::last_os_error(),
            });
        }
        let kind = libc::SOCK_RAW | libc::SOCK_CLOEXEC | libc::SOCK_NONBLOCK;
        // SAFETY: the call takes no pointers.
        let fd = unsafe { libc::socket(libc::AF_CAN, kind, libc::CAN_RAW) };
        check("open", fd)?;
        // SAFETY: the descriptor was opened above and nothing else owns it.
        let fd = unsafe { OwnedFd::from_raw_fd(fd) };
        set_option(&fd, libc::CAN_RAW_RECV_OWN_MSGS, 1)?;
        set_option(&fd, libc::CAN_RAW_ERR_FILTER, libc::CAN_ERR_BUSOFF)?;
        bind(&fd, index)?;
        Ok(Self {
            file: File::from(fd),
            opened: Instant::now(),
        })
    }

    /// Waits until there is something to read, an error included, or until `timeout` passed.
    fn wait(&self, timeout: Duration) -> io::Result<()> {
        let mut poll = libc::pollfd {
            fd: self.file.as_raw_fd(),
            events: libc::POLLIN,
            revents: 0,
        };
        // rounded up, or the last millisecond is a busy wait
        let timeout = i32::try_from(timeout.as_millis() + 1).unwrap_or(i32::MAX);
        // SAFETY: `poll` is one valid entry and lives until the call returns.
        let result = unsafe { libc::poll(&mut poll, 1, timeout) };
        if result < 0 {
            let error = io::Error::last_os_error();
            if error.kind() != ErrorKind::Interrupted {
                return Err(error);
            }
        }
        Ok(())
    }
}

impl Bus for CanSocket {
    fn now(&self) -> Duration {
        self.opened.elapsed()
    }

    fn send(&mut self, frame: &Frame) -> io::Result<bool> {
        match self.file.write(&frame.to_raw()) {
            Ok(_) => Ok(true),
            // the queue of the interface is full, or the one of the socket
            Err(error)
                if error.raw_os_error() == Some(libc::ENOBUFS)
                    || matches!(
                        error.kind(),
                        ErrorKind::WouldBlock | ErrorKind::Interrupted
                    ) =>
            {
                Ok(false)
            }
            Err(error) => Err(error),
        }
    }

    fn receive_until(&mut self, deadline: Duration) -> io::Result<Option<Event>> {
        loop {
            let mut raw = [0; RAW_LEN];
            match self.file.read(&mut raw) {
                Ok(RAW_LEN) => return Ok(Some(Event::from_raw(&raw))),
                Ok(len) => {
                    return Err(io::Error::new(
                        ErrorKind::InvalidData,
                        format!("read {len} bytes, a classic frame has {RAW_LEN}"),
                    ));
                }
                Err(error)
                    if matches!(
                        error.kind(),
                        ErrorKind::WouldBlock | ErrorKind::Interrupted
                    ) => {}
                Err(error) => return Err(error),
            }
            let left = deadline.saturating_sub(self.now());
            if left.is_zero() {
                return Ok(None);
            }
            self.wait(left)?;
        }
    }
}

/// The error of the system when a call returned less than 0.
fn check(step: &'static str, result: libc::c_int) -> Result<(), OpenError> {
    if result < 0 {
        return Err(OpenError::Socket {
            step,
            source: io::Error::last_os_error(),
        });
    }
    Ok(())
}

fn set_option(fd: &OwnedFd, option: libc::c_int, value: u32) -> Result<(), OpenError> {
    // SAFETY: the pointer is to a value of the size given, which lives until the call returns.
    let result = unsafe {
        libc::setsockopt(
            fd.as_raw_fd(),
            libc::SOL_CAN_RAW,
            option,
            (&raw const value).cast(),
            mem::size_of_val(&value) as libc::socklen_t,
        )
    };
    check("set up", result)
}

fn bind(fd: &OwnedFd, index: libc::c_uint) -> Result<(), OpenError> {
    // SAFETY: the structure has only integers, for which zero is a value.
    let mut address: libc::sockaddr_can = unsafe { mem::zeroed() };
    address.can_family = libc::AF_CAN as libc::sa_family_t;
    address.can_ifindex = index as libc::c_int;
    // SAFETY: the pointer is to an address of the size given, which lives until the call returns.
    let result = unsafe {
        libc::bind(
            fd.as_raw_fd(),
            (&raw const address).cast(),
            mem::size_of_val(&address) as libc::socklen_t,
        )
    };
    check("bind", result)
}
