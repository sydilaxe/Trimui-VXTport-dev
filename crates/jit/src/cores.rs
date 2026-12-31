//! Which processor core each of the machine's threads runs on, for a small computer that runs nothing else.
//!
//! The machine's thread and its helpers hand work to each other every 0.7 ms. Left to itself, the system may
//! wake a helper on the core where the machine's thread waits for it. Off unless [`enable`] turned it on:
//! without voice helpers the system places the threads better, around the audio threads and the interrupts.

use std::sync::atomic::{AtomicBool, Ordering};

static ON: AtomicBool = AtomicBool::new(false);

/// What a thread does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    /// Runs the machine, with this many voice helpers and, if `true`, the effects chip on threads of their own.
    Machine(usize, bool),
    /// The effects chip.
    Effects,
    /// The voice helper of this number, from zero.
    Voice(usize),
}

/// Whether [`place`] places threads from now on.
pub fn enable(on: bool) {
    ON.store(on, Ordering::Relaxed);
}

/// Whether threads are placed.
#[must_use]
pub fn enabled() -> bool {
    ON.load(Ordering::Relaxed)
}

/// The cores for a role as a bit mask, on a computer with four or more.
fn mask(role: Role, cores: usize) -> u64 {
    let all = if cores >= 64 { u64::MAX } else { (1 << cores) - 1 };
    match role {
        Role::Effects => 1 << (cores - 1),
        Role::Voice(i) => 1 << (cores - 2 - i.min(cores - 3)),
        // At least two: threads that this one starts get the same cores.
        Role::Machine(helpers, effects) => {
            let taken = usize::from(effects).max(if helpers > 0 { helpers + 1 } else { 0 });
            all >> taken.min(cores - 2)
        }
    }
}

/// Keep the calling thread to the cores for its role. Does nothing with fewer than four cores.
pub fn place(role: Role) {
    #[cfg(target_os = "linux")]
    if enabled() {
        unsafe extern "C" {
            fn sched_setaffinity(pid: i32, len: usize, mask: *const u64) -> i32;
            fn sysconf(name: i32) -> std::ffi::c_long;
        }
        const NPROCESSORS_ONLN: i32 = 84;
        // SAFETY: no arguments but a number.
        let cores = usize::try_from(unsafe { sysconf(NPROCESSORS_ONLN) }).unwrap_or(1);
        if cores >= 4 {
            let mask = mask(role, cores);
            // SAFETY: the mask is eight bytes, as said. A refusal leaves the thread where it was.
            unsafe { sched_setaffinity(0, size_of::<u64>(), &raw const mask) };
        }
    }
    #[cfg(not(target_os = "linux"))]
    let _ = (role, mask as fn(Role, usize) -> u64);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn threads_have_cores_of_their_own() {
        assert_eq!(mask(Role::Machine(0, false), 4), 0b1111);
        assert_eq!(mask(Role::Machine(0, true), 4), 0b0111);
        assert_eq!(mask(Role::Machine(1, true), 4), 0b0011);
        assert_eq!(mask(Role::Machine(2, true), 4), 0b0011);
        assert_eq!(mask(Role::Effects, 4), 0b1000);
        assert_eq!((mask(Role::Voice(0), 4), mask(Role::Voice(1), 4), mask(Role::Voice(2), 4)), (0b0100, 0b0010, 0b0010));
        assert_eq!(mask(Role::Machine(0, false), 64), u64::MAX);
    }
}
