use super::*;

/* Writing Layer III frames: header, side information, scale factors and
Huffman data. Used by the encoder, and by the tests to build frames with
every feature of the format. */

/* One granule of one channel, ready to be written. */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_gr {
    pub part23: i32,
    /* bits of scale factors and Huffman data */
    pub big_values: i32,
    pub global_gain: i32,
    pub scalefac_compress: i32,
    pub window_switching: i32,
    pub block_type: i32,
    pub mixed: i32,
    pub table: [i32; 3],
    pub subblock_gain: [i32; 3],
    pub region0_count: i32,
    pub region1_count: i32,
    pub preflag: i32,
    pub scalefac_scale: i32,
    pub count1_table: i32,
    pub scfsi: i32,
    /* MPEG-1 second granule: groups reused from the first */
    pub long_end: i32,
    pub short_start: i32,
    pub count1_end: i32,
    /* the coded lines are [0, count1_end) */
    pub sf: [u8; 40],
    /* long bands, then short bands x 3 windows */
    pub ix: [i32; 576],
}

/* quantized values, in bitstream order */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_fr {
    pub lsf: i32,
    pub sr_index: i32,
    pub bitrate_index: i32,
    pub padding: i32,
    pub mode: i32,
    pub mode_ext: i32,
    pub channels: i32,
    pub granules: i32,
    pub crc: i32,
    /* write a CRC after the header */
    pub main_data_begin: i32,
    pub gr: [[ahmp3_gr; 2]; 2],
}

/* Header (with its CRC when asked for) plus side information; returns its
bytes. */

/* Scale factors and Huffman data of every granule; returns bits written. */

/* True for the right channel of an MPEG-2 intensity stereo frame, whose
scale factors are coded differently. */

/* Scale factor bits. first is the frame's first granule of the same channel
when this is an MPEG-1 second granule (for scfsi), else NULL. */

/* Picks the cheapest scalefac_compress that holds the scale factors. False
when none does. */

/* Largest value scale factor n (flat index) can take. */

/* Fills big_values, count1_end, the tables and the region split for the
values in G->ix; returns the Huffman bits. best_split tries every region
split (slower, fewer bits). */

/* Huffman bits for the side information already in G. */
