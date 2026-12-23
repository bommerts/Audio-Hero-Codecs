use super::*;

/* What an ALAC decoder and an encoder share: the settings block, the
elements a packet is made of, the rules of the adaptive Golomb code, and
the channel layouts. Also used by the tests, whose small ALAC writer is
built on it. */

/* The ALACSpecificConfig ("magic cookie"): 24 bytes, big-endian. */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahalac_setup {
    pub frame_length: u32,
    /* samples per channel in a full packet; usually 4096 */
    pub version: u8,
    /* compatible version: 0 */
    pub bits: u8,
    /* per sample */
    pub pb: u8,
    /* how fast the code's running mean follows the values; usually 40 */
    pub mb: u8,
    /* the running mean's start; usually 10 */
    pub kb: u8,
    /* the largest Golomb parameter; usually 14 */
    pub channels: u8,
    pub max_run: u16,
    /* usually 255; not used in decoding */
    pub max_frame_bytes: u32,
    /* 0 when not known */
    pub avg_bit_rate: u32,
    /* 0 when not known */
    pub sample_rate: u32,
}

/* Reads the settings: the 24 bytes alone, or after an 'frma' box header
and an 'alac' box header (12 bytes each), as older files have them.
False when there are too few bytes. Nothing is checked. */

/* The elements of a packet, each named by 3 bits. */
pub const AHALAC_SCE: i32 = 0;
pub const AHALAC_CPE: i32 = 1;
pub const AHALAC_CCE: i32 = 2;
pub const AHALAC_LFE: i32 = 3;
pub const AHALAC_DSE: i32 = 4;
pub const AHALAC_PCE: i32 = 5;
pub const AHALAC_FIL: i32 = 6;
pub const AHALAC_END: i32 = 7;

/* one channel */

/* a pair */

/* not used by ALAC */

/* one channel, the bass effects */

/* data to skip */

/* not used by ALAC */

/* fill to skip */

/* ---- the adaptive Golomb code -----------------------------------------------------

Each value is coded with a parameter k worked out from a running mean
(mb) of the values before it. A value n is n / (2^k - 1) one bits, a
zero, and then n % (2^k - 1) + 1 in k bits, or just k - 1 zero bits when
the remainder is 0. Nine one bits instead mean the value follows as it
is (in the sample's width; 16 bits for a run of zeros). When the mean
falls low, a count of zero values follows each value. */

/* the mean is kept with 9 bits of fraction */

/* one bits that mean "the value follows as it is" */

/* the width of a run of zeros sent as it is */

/* a run this long is not followed by a value one smaller */
pub(crate) unsafe fn ahalac_log2(mut v: u32) -> i32 {
    let mut n: i32 = 0;
    while ({
        let slot = &raw mut v;
        *slot >>= 1;
        *slot
    }) != 0
    {
        n += 1;
    }
    n
}

/* The parameter for the next value. */
pub(crate) unsafe fn ahalac_value_k(mb: u32, kb: i32) -> i32 {
    let k: i32 = ahalac_log2((mb >> 9).wrapping_add(3u32));
    if k < kb {
        k
    } else {
        kb
    }
}

/* True when a run of zeros follows: the mean has fallen under 0.25. */
pub(crate) unsafe fn ahalac_run_follows(mb: u32) -> bool {
    mb < ((1u32 << 9) / 4u32)
}

/* The parameter for a run of zeros: Apple's 32 - 24 when the mean is 0. */
pub(crate) unsafe fn ahalac_run_k(mb: u32) -> i32 {
    (if mb != 0 { 7 - ahalac_log2(mb) } else { 8 }) + ((mb.wrapping_add(16u32) >> 6) as i32)
}

/* The divisor that goes with a run's parameter: 2^k - 1, cut to the
largest parameter allowed. */
pub(crate) unsafe fn ahalac_run_m(k: i32, kb: i32) -> u32 {
    let wb: u32 = if kb >= 32 {
        4294967295u32
    } else {
        (1u32 << kb).wrapping_sub(1u32)
    };
    (1u32 << k).wrapping_sub(1u32) & wb
}

/* The running mean after a value: `n` as coded, `zmode` 1 when it follows a
run of zeros (and so was coded one smaller). Unsigned arithmetic, wrapping
as Apple's does. */
pub(crate) unsafe fn ahalac_mean(mb: u32, pb: u32, n: u32, zmode: u32) -> u32 {
    if n > 65535u32 {
        return 65535u32;
    }
    pb.wrapping_mul(n.wrapping_add(zmode))
        .wrapping_add(mb)
        .wrapping_sub(pb.wrapping_mul(mb) >> 9)
}

/* ---- channels ------------------------------------------------------------------- */

/* For each channel count: the elements a packet holds, in order (Apple's
layouts: C; L R; C L R; C L R Cs; C L R Ls Rs; C L R Ls Rs LFE;
C L R Ls Rs Cs LFE; C Lc Rc L R Ls Rs LFE). */

/* Where the channel the packet carries at place i goes in WAV order. */

/* The WAV channel mask of each count. */
