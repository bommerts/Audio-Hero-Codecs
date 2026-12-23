use super::*;

/* Tables shared by the AAC decoder and its tests. */

/* Sample rate by index 0..12. */

/* Scale factor differences: entry i codes the difference i - 60. */

/* A spectral code book. Entry i holds `dim` values; taking i as a number
in base `mod`, its digits (most significant first) plus `low` are the
values. With sign bits, a bit follows for every value that is not 0. */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahaac_book {
    pub codes: *const u16,
    pub bits: *const u8,
    pub count: i16,
    pub dim: u8,
    pub mod_: u8,
    pub low: i8,
    pub sign_bits: u8,
}

/* 1..11; book 11's value 16 is an escape */

/* Scale factor band boundaries for one sample rate and window size. */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahaac_bands {
    pub offset: *const u16,
    /* count + 1 entries */
    pub count: i32,
}

/* Code book numbers with a meaning of their own. */
pub const AHAAC_ZERO: i32 = 0;
pub const AHAAC_ESCAPE: i32 = 11;
pub const AHAAC_NOISE: i32 = 13;
pub const AHAAC_INTENSITY2: i32 = 14;
pub const AHAAC_INTENSITY: i32 = 15;

/* Window sequences. */
pub const AHAAC_ONLY_LONG: i32 = 0;
pub const AHAAC_LONG_START: i32 = 1;
pub const AHAAC_EIGHT_SHORT: i32 = 2;
pub const AHAAC_LONG_STOP: i32 = 3;

/* The inverse transform, for testing: n spectral lines (1024 or 128) in,
2n time samples out, scaled as the standard's formula times 1 / 32768. */

// Table pointers refer only to immutable static arrays.
unsafe impl Sync for ahaac_book {}

// Table pointers refer only to immutable static arrays.
unsafe impl Sync for ahaac_bands {}
