//! A multiply-rotate hasher for the fold's small integer keys.
//!
//! The standard library's default hasher is keyed per map and costs a full
//! round of mixing for a cell pair or a track number. These keys are made
//! by the detector itself, never by an outside caller, so collision
//! resistance against chosen input is not needed. The seed is fixed, so a
//! map built from the same inserts iterates in the same order every run.

use std::collections::{HashMap, HashSet};
use std::hash::{BuildHasherDefault, Hasher};

const MULTIPLIER: u64 = 0x517c_c1b7_2722_0a95;

#[derive(Default, Clone, Copy)]
pub(crate) struct FastHasher {
    state: u64,
}

impl FastHasher {
    #[inline]
    fn add(&mut self, word: u64) {
        self.state = (self.state.rotate_left(5) ^ word).wrapping_mul(MULTIPLIER);
    }
}

impl Hasher for FastHasher {
    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        for chunk in bytes.chunks(8) {
            let mut word = [0u8; 8];
            word[..chunk.len()].copy_from_slice(chunk);
            self.add(u64::from_le_bytes(word));
        }
    }

    #[inline]
    fn write_u32(&mut self, i: u32) {
        self.add(u64::from(i));
    }

    #[inline]
    fn write_i32(&mut self, i: i32) {
        self.add(u64::from(i.cast_unsigned()));
    }

    #[inline]
    fn write_u64(&mut self, i: u64) {
        self.add(i);
    }

    #[inline]
    fn write_usize(&mut self, i: usize) {
        self.add(i as u64);
    }

    #[inline]
    fn finish(&self) -> u64 {
        self.state
    }
}

pub(crate) type FastBuild = BuildHasherDefault<FastHasher>;
pub(crate) type FastMap<K, V> = HashMap<K, V, FastBuild>;
pub(crate) type FastSet<K> = HashSet<K, FastBuild>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn same_inserts_iterate_in_the_same_order() {
        let build = || {
            let mut set: FastSet<(i32, i32)> = FastSet::default();
            for y in 0..40 {
                for x in 0..40 {
                    set.insert((y * 7 - 100, x * 3 + 5));
                }
            }
            set.into_iter().collect::<Vec<_>>()
        };
        assert_eq!(build(), build());
    }

    #[test]
    fn neighbouring_cells_do_not_all_collide() {
        let mut seen = std::collections::HashSet::new();
        for y in -20..20i32 {
            for x in -20..20i32 {
                let mut h = FastHasher::default();
                std::hash::Hash::hash(&(y, x), &mut h);
                seen.insert(h.finish());
            }
        }
        assert_eq!(seen.len(), 1600);
    }
}
