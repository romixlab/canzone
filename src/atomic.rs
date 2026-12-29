//! Atomics for the state shared with the interrupt handler, also on cores without compare and swap.
//!
//! Armv6-M (G0) loads and stores a word in one instruction, but has none that reads, changes and writes it. Only such a
//! change takes a critical section here. `portable-atomic` with its feature `critical-section` takes one for each load
//! and store too, which made up a good part of a transmit call on the STM32G0B1.
//!
//! A plain store is right beside a change in a critical section because these chips have one core: nothing runs between
//! the parts of the change.

pub(crate) use core::sync::atomic::Ordering;

#[cfg(target_has_atomic = "32")]
pub(crate) use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU8, AtomicU32};

#[cfg(not(target_has_atomic = "32"))]
pub(crate) use {
    core::sync::atomic::AtomicPtr,
    without_swap::{AtomicBool, AtomicU8, AtomicU32},
};

/// Built for the host tests too.
#[cfg(any(test, not(target_has_atomic = "32")))]
#[cfg_attr(
    test,
    allow(dead_code, reason = "the driver uses the atomics of the host")
)]
mod without_swap {
    use super::Ordering;

    macro_rules! atomic {
        ($name:ident, $of:ty) => {
            pub(crate) struct $name(core::sync::atomic::$name);

            impl $name {
                pub(crate) const fn new(value: $of) -> Self {
                    Self(core::sync::atomic::$name::new(value))
                }

                #[inline(always)]
                pub(crate) fn load(&self, order: Ordering) -> $of {
                    self.0.load(order)
                }

                #[inline(always)]
                pub(crate) fn store(&self, value: $of, order: Ordering) {
                    self.0.store(value, order);
                }

                /// Returns the old value. The critical section orders it against everything else.
                #[inline]
                fn change(&self, new: impl FnOnce($of) -> $of) -> $of {
                    critical_section::with(|_| {
                        let old = self.0.load(Ordering::Relaxed);
                        self.0.store(new(old), Ordering::Relaxed);
                        old
                    })
                }

                #[inline]
                pub(crate) fn swap(&self, value: $of, _: Ordering) -> $of {
                    self.change(|_| value)
                }
            }
        };
    }

    atomic!(AtomicBool, bool);
    atomic!(AtomicU8, u8);
    atomic!(AtomicU32, u32);

    impl AtomicU32 {
        #[inline]
        pub(crate) fn fetch_or(&self, bits: u32, _: Ordering) -> u32 {
            self.change(|old| old | bits)
        }

        #[inline]
        pub(crate) fn fetch_and(&self, bits: u32, _: Ordering) -> u32 {
            self.change(|old| old & bits)
        }

        #[inline]
        pub(crate) fn fetch_add(&self, value: u32, _: Ordering) -> u32 {
            self.change(|old| old.wrapping_add(value))
        }

        #[inline]
        pub(crate) fn compare_exchange(
            &self,
            current: u32,
            new: u32,
            _: Ordering,
            _: Ordering,
        ) -> Result<u32, u32> {
            let old = self.change(|old| if old == current { new } else { old });
            if old == current { Ok(old) } else { Err(old) }
        }

        /// `new` runs in the critical section: keep it short.
        #[inline]
        pub(crate) fn fetch_update(
            &self,
            _: Ordering,
            _: Ordering,
            new: impl FnOnce(u32) -> Option<u32>,
        ) -> Result<u32, u32> {
            let mut is_changed = true;
            let old = self.change(|old| {
                new(old).unwrap_or_else(|| {
                    is_changed = false;
                    old
                })
            });
            if is_changed { Ok(old) } else { Err(old) }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Ordering::{AcqRel, Acquire, Relaxed, Release};
    use super::without_swap::{AtomicBool, AtomicU8, AtomicU32};

    #[test]
    fn each_change_returns_the_old_value() {
        let word = AtomicU32::new(0b0110);
        assert_eq!(word.fetch_or(0b0001, AcqRel), 0b0110);
        assert_eq!(word.fetch_and(0b0011, AcqRel), 0b0111);
        assert_eq!(word.swap(u32::MAX, AcqRel), 0b0011);
        assert_eq!(word.fetch_add(2, AcqRel), u32::MAX);
        assert_eq!(word.load(Acquire), 1);
        word.store(7, Release);
        assert_eq!(word.load(Relaxed), 7);
        let is_on = AtomicBool::new(false);
        assert!(!is_on.swap(true, AcqRel));
        assert!(is_on.load(Acquire));
        assert_eq!(AtomicU8::new(3).swap(4, AcqRel), 3);
    }

    #[test]
    fn a_refused_change_leaves_the_value() {
        let word = AtomicU32::new(5);
        assert_eq!(word.compare_exchange(4, 9, AcqRel, Acquire), Err(5));
        assert_eq!(word.compare_exchange(5, 5, AcqRel, Acquire), Ok(5));
        assert_eq!(word.compare_exchange(5, 6, AcqRel, Acquire), Ok(5));
        assert_eq!(word.fetch_update(AcqRel, Acquire, |_| None), Err(6));
        assert_eq!(
            word.fetch_update(AcqRel, Acquire, |old| Some(old + 1)),
            Ok(6)
        );
        assert_eq!(word.load(Relaxed), 7);
    }
}
