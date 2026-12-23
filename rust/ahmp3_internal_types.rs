use super::*;

/* Shared tables and helpers for the decoder and the encoder. */

/* ---- stream constants (ISO/IEC 11172-3 and 13818-3) ---------------------- */

/* Sample rate index 0..8: 44100, 48000, 32000 (MPEG-1), 22050, 24000, 16000
(MPEG-2), 11025, 12000, 8000 (MPEG-2.5). */

/* Layer III: [lsf][bitrate index], kbps. lsf = 1 for MPEG-2 and 2.5. */

/* Layers I and II: [lsf][layer - 1][bitrate index], kbps. */

/* Scale factor band boundaries in lines, per sample rate index. */

/* MPEG-1 scalefac_compress -> slen1, slen2. */

/* MPEG-2 scale factor counts: [table][long, short, mixed][partition]. */

/* ISO synthesis window D[0..256] scaled by 65536; the rest follows by symmetry. */

/* ---- Huffman tables (ahmp3_huff.c) ---------------------------------------- */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_huff {
    pub size: u8,
    /* values per dimension; 0 = table not used */
    pub linbits: u8,
    /* extra bits after the escape value 15 */
    pub codes: *const u16,
    pub lens: *const u8,
}

/* ---- derived float tables -------------------------------------------------- */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_tables {
    pub D: [f32; 512],
    /* synthesis window */
    pub imdct_long: [[f32; 36]; 18],
    /* [k][i] = cos(pi/72 (2i + 1 + 18)(2k + 1)) */
    pub imdct_short: [[f32; 12]; 6],
    pub win: [[f32; 36]; 4],
    /* by block type; [2] is the 12-point short window */
    pub cs: [f32; 8],
    pub ca: [f32; 8],
    /* alias reduction butterflies */
    pub pow43: [f32; 8207],
}

/* n^(4/3) */

/* Fills the tables shared by the decoder and the encoder. */

/* ---- frame header ---------------------------------------------------------- */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_header {
    pub lsf: i32,
    /* 0 = MPEG-1, 1 = MPEG-2 or 2.5 */
    pub mpeg25: i32,
    pub layer: i32,
    /* 1, 2 or 3 */
    pub sr_index: i32,
    /* 0..8 */
    pub bitrate_index: i32,
    pub free_format: i32,
    /* bit rate index 0: the frame size is not in the header */
    pub kbps: i32,
    /* 0 for free format until the decoder has worked it out */
    pub padding: i32,
    pub crc: i32,
    /* a 16-bit CRC follows the header */
    pub mode: i32,
    /* 0 stereo, 1 joint, 2 dual, 3 mono */
    pub mode_ext: i32,
    pub channels: i32,
    pub samples: i32,
    /* per channel in the frame */
    pub frame_bytes: i32,
    /* 0 for free format until the decoder has worked it out */
    pub side_bytes: i32,
}

/* Layer III side information */

/* The CRC-16 of MPEG audio frames (polynomial 0x8005), over the first
`bits` bits of p. Starts from 0xFFFF. */

/* ---- Layers I and II (ahmp3_layer12.c) ------------------------------------- */

/* A Layer II quantization class: how many levels, the bits of one code word,
and whether a code word holds three samples at once. */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_l2_class {
    pub levels: u16,
    pub bits: u8,
    pub grouped: u8,
}

/* The Layer II bit allocation table for a stream: the number of subbands
coded, and for each the bits of its allocation code (bits[sb]) and the
class each code value selects (rows[sb][value - 1]). */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_l2_table {
    pub sblimit: i32,
    pub bits: [u8; 32],
    pub rows: [*const u8; 32],
}

/* Turns a Layer I or II frame into subband samples out[ch][slot][subband]:
12 slots for Layer I, 36 for Layer II. False when the frame's CRC does not
match; out is then silence. */

/* ---- bits ------------------------------------------------------------------- */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_bits {
    pub p: *const u8,
    pub bits: usize,
    /* total */
    pub pos: usize,
}
pub(crate) unsafe fn ahmp3_get_bits(b: *mut ahmp3_bits, n: i32) -> u32 {
    let bits = &mut *b;
    let mut v = 0;
    for _ in 0..n {
        v <<= 1;
        if bits.pos < bits.bits {
            let byte = bits.p.add(bits.pos / 8).read();
            v |= u32::from((byte >> (7 - bits.pos % 8)) & 1);
        }
        bits.pos += 1;
    }
    v
}

// Table pointers refer only to immutable static arrays.
unsafe impl Sync for ahmp3_huff {}
