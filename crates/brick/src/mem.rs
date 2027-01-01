//! `bcmp`, which compares short pieces of memory all over the engine. The one that the Brick's build links with
//! goes byte by byte.

use std::ffi::c_void;

/// # Safety
/// As C has it: `n` bytes can be read at `a` and at `b`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn bcmp(a: *const c_void, b: *const c_void, n: usize) -> i32 {
    let (a, b) = (a.cast::<u8>(), b.cast::<u8>());
    // SAFETY: every read is inside the `n` bytes; the last one of a kind may overlap the one before.
    unsafe {
        let eight = |i: usize| {
            a.add(i).cast::<u64>().read_unaligned() ^ b.add(i).cast::<u64>().read_unaligned()
        };
        let four = |i: usize| {
            a.add(i).cast::<u32>().read_unaligned() ^ b.add(i).cast::<u32>().read_unaligned()
        };
        if n >= 8 {
            let mut i = 0;
            while i + 8 < n {
                if eight(i) != 0 {
                    return 1;
                }
                i += 8;
            }
            return i32::from(eight(n - 8) != 0);
        }
        if n >= 4 {
            return i32::from((four(0) | four(n - 4)) != 0);
        }
        let mut i = 0;
        while i < n {
            if a.add(i).read_volatile() != b.add(i).read_volatile() {
                return 1;
            }
            i += 1;
        }
        0
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn finds_a_difference_anywhere() {
        for n in 0..70 {
            let a: Vec<u8> = (0..n as u8).collect();
            let mut b = a.clone();
            // SAFETY: both have `n` bytes.
            let same = |b: &[u8]| unsafe { super::bcmp(a.as_ptr().cast(), b.as_ptr().cast(), n) } == 0;
            assert!(same(&b));
            for i in 0..n {
                b[i] ^= 0x80;
                assert!(!same(&b), "{i} of {n}");
                b[i] ^= 0x80;
            }
        }
    }
}
