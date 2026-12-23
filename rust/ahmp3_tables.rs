use super::*;

/* Constants from ISO/IEC 11172-3 and 13818-3, and the float tables built
from them. */
#[no_mangle]
pub static ahmp3_sample_rates: [i32; 9] =
    [44100, 48000, 32000, 22050, 24000, 16000, 11025, 12000, 8000];
#[no_mangle]
pub static ahmp3_bitrates: [[i32; 15]; 2] = [
    [
        0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320,
    ],
    [0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160],
];
#[no_mangle]
pub static ahmp3_bitrates_12: [[[i32; 15]; 2]; 2] = [
    [
        [
            0, 32, 64, 96, 128, 160, 192, 224, 256, 288, 320, 352, 384, 416, 448,
        ],
        [
            0, 32, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384,
        ],
    ],
    [
        [
            0, 32, 48, 56, 64, 80, 96, 112, 128, 144, 160, 176, 192, 224, 256,
        ],
        [0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160],
    ],
];
#[no_mangle]
pub static ahmp3_sfb_long: [[i16; 23]; 9] = [
    [
        0, 4, 8, 12, 16, 20, 24, 30, 36, 44, 52, 62, 74, 90, 110, 134, 162, 196, 238, 288, 342,
        418, 576,
    ],
    [
        0, 4, 8, 12, 16, 20, 24, 30, 36, 42, 50, 60, 72, 88, 106, 128, 156, 190, 230, 276, 330,
        384, 576,
    ],
    [
        0, 4, 8, 12, 16, 20, 24, 30, 36, 44, 54, 66, 82, 102, 126, 156, 194, 240, 296, 364, 448,
        550, 576,
    ],
    [
        0, 6, 12, 18, 24, 30, 36, 44, 54, 66, 80, 96, 116, 140, 168, 200, 238, 284, 336, 396, 464,
        522, 576,
    ],
    [
        0, 6, 12, 18, 24, 30, 36, 44, 54, 66, 80, 96, 114, 136, 162, 194, 232, 278, 332, 394, 464,
        540, 576,
    ],
    [
        0, 6, 12, 18, 24, 30, 36, 44, 54, 66, 80, 96, 116, 140, 168, 200, 238, 284, 336, 396, 464,
        522, 576,
    ],
    [
        0, 6, 12, 18, 24, 30, 36, 44, 54, 66, 80, 96, 116, 140, 168, 200, 238, 284, 336, 396, 464,
        522, 576,
    ],
    [
        0, 6, 12, 18, 24, 30, 36, 44, 54, 66, 80, 96, 116, 140, 168, 200, 238, 284, 336, 396, 464,
        522, 576,
    ],
    [
        0, 12, 24, 36, 48, 60, 72, 88, 108, 132, 160, 192, 232, 280, 336, 400, 476, 566, 568, 570,
        572, 574, 576,
    ],
];
#[no_mangle]
pub static ahmp3_sfb_short: [[i16; 14]; 9] = [
    [0, 4, 8, 12, 16, 22, 30, 40, 52, 66, 84, 106, 136, 192],
    [0, 4, 8, 12, 16, 22, 28, 38, 50, 64, 80, 100, 126, 192],
    [0, 4, 8, 12, 16, 22, 30, 42, 58, 78, 104, 138, 180, 192],
    [0, 4, 8, 12, 18, 24, 32, 42, 56, 74, 100, 132, 174, 192],
    [0, 4, 8, 12, 18, 26, 36, 48, 62, 80, 104, 136, 180, 192],
    [0, 4, 8, 12, 18, 26, 36, 48, 62, 80, 104, 134, 174, 192],
    [0, 4, 8, 12, 18, 26, 36, 48, 62, 80, 104, 134, 174, 192],
    [0, 4, 8, 12, 18, 26, 36, 48, 62, 80, 104, 134, 174, 192],
    [0, 8, 16, 24, 36, 52, 72, 96, 124, 160, 162, 164, 166, 192],
];
#[no_mangle]
pub static ahmp3_pretab: [u8; 22] = [
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 3, 3, 3, 2, 0,
];
#[no_mangle]
pub static ahmp3_slen: [[u8; 16]; 2] = [
    [0, 0, 0, 0, 3, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4],
    [0, 1, 2, 3, 0, 1, 2, 3, 1, 2, 3, 1, 2, 3, 2, 3],
];
#[no_mangle]
pub static ahmp3_lsf_nsf: [[[u8; 4]; 3]; 6] = [
    [[6, 5, 5, 5], [9, 9, 9, 9], [6, 9, 9, 9]],
    [[6, 5, 7, 3], [9, 9, 12, 6], [6, 9, 12, 6]],
    [[11, 10, 0, 0], [18, 18, 0, 0], [15, 18, 0, 0]],
    [[7, 7, 7, 0], [12, 12, 12, 0], [6, 15, 12, 0]],
    [[6, 6, 6, 3], [12, 9, 9, 6], [6, 12, 9, 6]],
    [[8, 8, 5, 0], [15, 12, 9, 0], [6, 18, 9, 0]],
];
#[no_mangle]
pub static ahmp3_window_half: [i32; 257] = [
    0,
    (-1),
    (-1),
    (-1),
    (-1),
    (-1),
    (-1),
    (-2),
    (-2),
    (-2),
    (-2),
    (-3),
    (-3),
    (-4),
    (-4),
    (-5),
    (-5),
    (-6),
    (-7),
    (-7),
    (-8),
    (-9),
    (-10),
    (-11),
    (-13),
    (-14),
    (-16),
    (-17),
    (-19),
    (-21),
    (-24),
    (-26),
    (-29),
    (-31),
    (-35),
    (-38),
    (-41),
    (-45),
    (-49),
    (-53),
    (-58),
    (-63),
    (-68),
    (-73),
    (-79),
    (-85),
    (-91),
    (-97),
    (-104),
    (-111),
    (-117),
    (-125),
    (-132),
    (-139),
    (-147),
    (-154),
    (-161),
    (-169),
    (-176),
    (-183),
    (-190),
    (-196),
    (-202),
    (-208),
    213,
    218,
    222,
    225,
    227,
    228,
    228,
    227,
    224,
    221,
    215,
    208,
    200,
    189,
    177,
    163,
    146,
    127,
    106,
    83,
    57,
    29,
    (-2),
    (-36),
    (-72),
    (-111),
    (-153),
    (-197),
    (-244),
    (-294),
    (-347),
    (-401),
    (-459),
    (-519),
    (-581),
    (-645),
    (-711),
    (-779),
    (-848),
    (-919),
    (-991),
    (-1064),
    (-1137),
    (-1210),
    (-1283),
    (-1356),
    (-1428),
    (-1498),
    (-1567),
    (-1634),
    (-1698),
    (-1759),
    (-1817),
    (-1870),
    (-1919),
    (-1962),
    (-2001),
    (-2032),
    (-2057),
    (-2075),
    (-2085),
    (-2087),
    (-2080),
    (-2063),
    2037,
    2000,
    1952,
    1893,
    1822,
    1739,
    1644,
    1535,
    1414,
    1280,
    1131,
    970,
    794,
    605,
    402,
    185,
    (-45),
    (-288),
    (-545),
    (-814),
    (-1095),
    (-1388),
    (-1692),
    (-2006),
    (-2330),
    (-2663),
    (-3004),
    (-3351),
    (-3705),
    (-4063),
    (-4425),
    (-4788),
    (-5153),
    (-5517),
    (-5879),
    (-6237),
    (-6589),
    (-6935),
    (-7271),
    (-7597),
    (-7910),
    (-8209),
    (-8491),
    (-8755),
    (-8998),
    (-9219),
    (-9416),
    (-9585),
    (-9727),
    (-9838),
    (-9916),
    (-9959),
    (-9966),
    (-9935),
    (-9863),
    (-9750),
    (-9592),
    (-9389),
    (-9139),
    (-8840),
    (-8492),
    (-8092),
    (-7640),
    (-7134),
    6574,
    5959,
    5288,
    4561,
    3776,
    2935,
    2037,
    1082,
    70,
    (-998),
    (-2122),
    (-3300),
    (-4533),
    (-5818),
    (-7154),
    (-8540),
    (-9975),
    (-11455),
    (-12980),
    (-14548),
    (-16155),
    (-17799),
    (-19478),
    (-21189),
    (-22929),
    (-24694),
    (-26482),
    (-28289),
    (-30112),
    (-31947),
    (-33791),
    (-35640),
    (-37489),
    (-39336),
    (-41176),
    (-43006),
    (-44821),
    (-46617),
    (-48390),
    (-50137),
    (-51853),
    (-53534),
    (-55178),
    (-56778),
    (-58333),
    (-59838),
    (-61289),
    (-62684),
    (-64019),
    (-65290),
    (-66494),
    (-67629),
    (-68692),
    (-69679),
    (-70590),
    (-71420),
    (-72169),
    (-72835),
    (-73415),
    (-73908),
    (-74313),
    (-74630),
    (-74856),
    (-74992),
    75038,
];
#[no_mangle]
pub unsafe extern "C" fn ahmp3_tables_init(t: *mut ahmp3_tables) {
    {
        let mut i: i32 = 0;
        while i <= 256 {
            (*t).D[i as usize] = ((ahmp3_window_half[i as usize] as f64) / 65536f64) as f32;
            i += 1;
        }
    }
    for i in 1..256 {
        (*t).D[(512 - i) as usize] = if (i & 63) != 0 {
            -(*t).D[i as usize]
        } else {
            (*t).D[i as usize]
        };
    }
    for k in 0..18 {
        for i in 0..36 {
            (*t).imdct_long[k as usize][i as usize] = (((std::f64::consts::PI / 72f64)
                * ((((2 * i) + 1) + 18) as f64))
                * (((2 * k) + 1) as f64))
                .cos() as f32;
        }
    }
    for k in 0..6 {
        for i in 0..12 {
            (*t).imdct_short[k as usize][i as usize] = (((std::f64::consts::PI / 24f64)
                * ((((2 * i) + 1) + 6) as f64))
                * (((2 * k) + 1) as f64))
                .cos() as f32;
        }
    }

    /* Windows by block type: 0 normal, 1 start, 2 short (12 points), 3 stop. */
    for i in 0..36 {
        (*t).win[0][i as usize] =
            ((std::f64::consts::PI / 36f64) * ((i as f64) + 0.5f64)).sin() as f32;
    }
    for i in 0..18 {
        (*t).win[1][i as usize] = (*t).win[0][i as usize];
    }
    for i in 18..24 {
        (*t).win[1][i as usize] = 1f32;
    }
    for i in 24..30 {
        (*t).win[1][i as usize] =
            ((std::f64::consts::PI / 12f64) * (((i - 18) as f64) + 0.5f64)).sin() as f32;
    }
    for i in 30..36 {
        (*t).win[1][i as usize] = 0f32;
    }
    memset(
        ((&raw mut (*t).win[2]) as *mut f32) as *mut c_void,
        0,
        size_of::<[f32; 36]>(),
    );
    for i in 0..12 {
        (*t).win[2][i as usize] =
            ((std::f64::consts::PI / 12f64) * ((i as f64) + 0.5f64)).sin() as f32;
    }
    for i in 0..6 {
        (*t).win[3][i as usize] = 0f32;
    }
    for i in 6..12 {
        (*t).win[3][i as usize] =
            ((std::f64::consts::PI / 12f64) * (((i - 6) as f64) + 0.5f64)).sin() as f32;
    }
    for i in 12..18 {
        (*t).win[3][i as usize] = 1f32;
    }
    for i in 18..36 {
        (*t).win[3][i as usize] = (*t).win[0][i as usize];
    }
    static ci: [f64; 8] = [
        (-0.6_f64),
        (-0.535_f64),
        (-0.33_f64),
        (-0.185f64),
        (-0.095_f64),
        (-0.041_f64),
        (-0.014_2_f64),
        (-0.003_7_f64),
    ];
    for i in 0..8 {
        let s: f64 = (1f64 + (ci[i as usize] * ci[i as usize])).sqrt();
        (*t).cs[i as usize] = (1f64 / s) as f32;
        (*t).ca[i as usize] = (ci[i as usize] / s) as f32;
    }
    for i in 0..8207 {
        (*t).pow43[i as usize] = (i as f64).powf(4f64 / 3f64) as f32;
    }
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_read_header(p: *const u8, h: *mut ahmp3_header) -> bool {
    if (((*p) as i32) != 255) || ((((*p.add(1)) as i32) & 224) != 224) {
        return false;
    }
    let version: i32 = (((*p.add(1)) as i32) >> 3) & 3;

    /* 0 = 2.5, 1 reserved, 2 = MPEG-2, 3 = MPEG-1 */
    let layer: i32 = 4 - ((((*p.add(1)) as i32) >> 1) & 3);
    let br: i32 = ((*p.add(2)) as i32) >> 4;
    let sr: i32 = (((*p.add(2)) as i32) >> 2) & 3;
    if (((version == 1) || (layer == 4)) || (br == 15)) || (sr == 3) {
        return false;
    }
    memset(h as *mut c_void, 0, size_of::<ahmp3_header>());
    (*h).lsf = (version != 3) as i32;
    (*h).mpeg25 = (version == 0) as i32;
    (*h).layer = layer;
    (*h).sr_index = sr
        + (if version == 3 {
            0
        } else {
            if version == 2 {
                3
            } else {
                6
            }
        });
    (*h).bitrate_index = br;
    (*h).free_format = (br == 0) as i32;
    (*h).crc = ((((*p.add(1)) as i32) & 1) == 0) as i32;
    (*h).padding = (((*p.add(2)) as i32) >> 1) & 1;
    (*h).mode = ((*p.add(3)) as i32) >> 6;
    (*h).mode_ext = (((*p.add(3)) as i32) >> 4) & 3;
    (*h).channels = if (*h).mode == 3 { 1 } else { 2 };
    (*h).samples = if layer == 1 {
        384
    } else {
        if (layer == 2) || ((*h).lsf == 0) {
            1152
        } else {
            576
        }
    };
    let rate: i32 = ahmp3_sample_rates[(*h).sr_index as usize];
    (*h).kbps = if layer == 3 {
        ahmp3_bitrates[(*h).lsf as usize][br as usize]
    } else {
        ahmp3_bitrates_12[(*h).lsf as usize][(layer - 1) as usize][br as usize]
    };
    if layer == 3 {
        (*h).side_bytes = if (*h).lsf != 0 {
            if (*h).channels == 1 {
                9
            } else {
                17
            }
        } else {
            if (*h).channels == 1 {
                17
            } else {
                32
            }
        };
    }
    if (*h).free_format != 0 {
        return true;
    }
    if layer == 1 {
        (*h).frame_bytes = (((12000 * (*h).kbps) / rate) + (*h).padding) * 4;
    } else {
        (*h).frame_bytes = (((if (*h).samples == 576 { 72000 } else { 144000 }) * (*h).kbps)
            / rate)
            + (*h).padding;
    }
    (*h).frame_bytes > ((4 + (2 * (*h).crc)) + (*h).side_bytes)
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_fill_frame(h: *const ahmp3_header, frame: *mut ahmp3_frame) {
    (*frame).version = if (*h).mpeg25 != 0 {
        25
    } else {
        if (*h).lsf != 0 {
            2
        } else {
            1
        }
    };
    (*frame).layer = (*h).layer;
    (*frame).sample_rate = ahmp3_sample_rates[(*h).sr_index as usize];
    (*frame).channels = (*h).channels;
    (*frame).bitrate_kbps = (*h).kbps;
    (*frame).frame_bytes = (*h).frame_bytes;
    (*frame).samples = (*h).samples;
    (*frame).crc_error = false;
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_parse_header(
    data: *const u8,
    len: usize,
    frame: *mut ahmp3_frame,
) -> bool {
    let mut h: ahmp3_header = std::mem::zeroed();
    if (len < 4usize) || (!ahmp3_read_header(data, (&raw mut h))) {
        return false;
    }
    if !frame.is_null() {
        ahmp3_fill_frame((&raw mut h) as *const ahmp3_header, frame);
    }
    true
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_crc16(mut crc: u32, p: *const u8, bits: usize) -> u32 {
    for i in 0usize..bits {
        let bit: u32 =
            ((((*p.wrapping_add(i >> 3)) as i32) >> 7usize.wrapping_sub(i & 7usize)) & 1) as u32;
        crc = if (((crc >> 15) ^ bit) & 1u32) != 0 {
            ((crc << 1) ^ 32773u32) & 65535u32
        } else {
            (crc << 1) & 65535u32
        };
    }
    crc
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_id3v2_size(d: *const u8, len: usize) -> usize {
    if (((((len < 10usize) || (((*d) as i32) != 73)) || (((*d.add(1)) as i32) != 68))
        || (((*d.add(2)) as i32) != 51))
        || (((*d.add(3)) as i32) == 255))
        || (((*d.add(4)) as i32) == 255)
    {
        return 0;
    }
    if ((((((*d.add(6)) as i32) | ((*d.add(7)) as i32)) | ((*d.add(8)) as i32))
        | ((*d.add(9)) as i32))
        & 128)
        != 0
    {
        return 0;
    }
    let size: usize = (((((*d.add(6)) as usize) << 21) | (((*d.add(7)) as usize) << 14))
        | (((*d.add(8)) as usize) << 7))
        | ((*d.add(9)) as usize);
    size.wrapping_add(10usize).wrapping_add(
        (if (((*d.add(5)) as i32) & 16) != 0 {
            10
        } else {
            0
        }) as usize,
    )
}

/* footer */
#[no_mangle]
pub unsafe extern "C" fn ahmp3_to_s16(input: *const f32, out: *mut i16, count: usize) {
    for i in 0usize..count {
        let mut v: f32 = (*input.wrapping_add(i)) * 32768f32;
        v += if v >= 0f32 { 0.5f32 } else { -0.5f32 };
        v = v.clamp(-32768f32, 32767f32);
        (*out.wrapping_add(i)) = v as i16;
    }
}
