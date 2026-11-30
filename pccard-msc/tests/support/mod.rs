//! Shared by the integration tests: a simulated card and a simulated USB host.
#![allow(dead_code)]

pub mod card;
pub mod usb;

/// `sectors` sectors of pseudo-random data, different for every seed and — so
/// that data landing in the wrong place is noticed — from sector to sector.
pub fn fresh_data(sectors: usize, seed: u8) -> Vec<u8> {
    let mut state = 0x9E37_79B9 ^ (seed as u32 + 1).wrapping_mul(0x85EB_CA6B);
    (0..sectors * card::SECTOR)
        .map(|_| {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            (state >> 24) as u8
        })
        .collect()
}
