//! Maps for small keys that come from the guest's own code, such as a PC: a multiply in place of the standard
//! hash, which is made for keys that an attacker picks and cost more than the lookups around it.

use std::collections::{HashMap, HashSet};
use std::hash::{BuildHasherDefault, Hasher};

pub type Map<K, V> = HashMap<K, V, BuildHasherDefault<Quick>>;
pub type Set<K> = HashSet<K, BuildHasherDefault<Quick>>;

#[derive(Clone, Copy, Default)]
pub struct Quick(u64);

impl Quick {
    #[inline]
    fn add(&mut self, x: u64) {
        self.0 = (self.0.rotate_left(26) ^ x).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    }
}

impl Hasher for Quick {
    /// The map takes its place from the low bits and its tag from the high ones.
    #[inline]
    fn finish(&self) -> u64 {
        self.0 ^ self.0 >> 32
    }
    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        for b in bytes {
            self.add(u64::from(*b));
        }
    }
    #[inline]
    fn write_u8(&mut self, x: u8) {
        self.add(u64::from(x));
    }
    #[inline]
    fn write_u32(&mut self, x: u32) {
        self.add(u64::from(x));
    }
    #[inline]
    fn write_u64(&mut self, x: u64) {
        self.add(x);
    }
    #[inline]
    fn write_usize(&mut self, x: usize) {
        self.add(x as u64);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::hash::BuildHasher;

    #[test]
    fn neighbours_go_to_different_places() {
        let build = BuildHasherDefault::<Quick>::default();
        for shift in [0, 57] {
            let mut used = Set::default();
            for pc in (0x8950_0000u32..0x8950_4000).step_by(2) {
                used.insert(build.hash_one((pc, 1u8)) >> shift & if shift == 0 { 0x3FFF } else { 0x7F });
            }
            assert!(used.len() > if shift == 0 { 4000 } else { 120 }, "{} places", used.len());
        }
    }
}
