//! For the tests on FDCAN1: a mode change there touches the requests of all its buffers.

extern crate std;

use std::sync::{Mutex, MutexGuard, PoisonError};

/// Holds off every other test on FDCAN1 until it is dropped.
pub(crate) fn alone() -> MutexGuard<'static, ()> {
    static LOCK: Mutex<()> = Mutex::new(());
    LOCK.lock().unwrap_or_else(PoisonError::into_inner)
}
