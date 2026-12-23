use super::*;

/* Layers I and II of ISO/IEC 11172-3 and 13818-3: bit allocation, scale
factors and subband samples. The subband samples then go through the same
synthesis filter bank as Layer III. */

/* ISO 11172-3 table B.4: levels, bits per code word, three samples in one. */
#[no_mangle]
pub static ahmp3_l2_classes: [ahmp3_l2_class; 17] = [
    ahmp3_l2_class {
        levels: 3u16,
        bits: 5u8,
        grouped: 1u8,
    },
    ahmp3_l2_class {
        levels: 5u16,
        bits: 7u8,
        grouped: 1u8,
    },
    ahmp3_l2_class {
        levels: 7u16,
        bits: 3u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 9u16,
        bits: 10u8,
        grouped: 1u8,
    },
    ahmp3_l2_class {
        levels: 15u16,
        bits: 4u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 31u16,
        bits: 5u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 63u16,
        bits: 6u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 127u16,
        bits: 7u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 255u16,
        bits: 8u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 511u16,
        bits: 9u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 1023u16,
        bits: 10u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 2047u16,
        bits: 11u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 4095u16,
        bits: 12u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 8191u16,
        bits: 13u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 16383u16,
        bits: 14u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 32767u16,
        bits: 15u8,
        grouped: 0u8,
    },
    ahmp3_l2_class {
        levels: 65535u16,
        bits: 16u8,
        grouped: 0u8,
    },
];

/* The rows the allocation tables are built from: the class each allocation
value 1, 2, 3 ... selects. */
static row_a: [u8; 15] = [
    0u8, 2u8, 4u8, 5u8, 6u8, 7u8, 8u8, 9u8, 10u8, 11u8, 12u8, 13u8, 14u8, 15u8, 16u8,
];
static row_b: [u8; 15] = [
    0u8, 1u8, 2u8, 3u8, 4u8, 5u8, 6u8, 7u8, 8u8, 9u8, 10u8, 11u8, 12u8, 13u8, 16u8,
];
static row_c: [u8; 7] = [0u8, 1u8, 2u8, 3u8, 4u8, 5u8, 16u8];
static row_d: [u8; 3] = [0u8, 1u8, 16u8];
static row_e: [u8; 15] = [
    0u8, 1u8, 3u8, 4u8, 5u8, 6u8, 7u8, 8u8, 9u8, 10u8, 11u8, 12u8, 13u8, 14u8, 15u8,
];
static row_f: [u8; 7] = [0u8, 1u8, 3u8, 4u8, 5u8, 6u8, 7u8];
static row_g: [u8; 15] = [
    0u8, 1u8, 2u8, 3u8, 4u8, 5u8, 6u8, 7u8, 8u8, 9u8, 10u8, 11u8, 12u8, 13u8, 14u8,
];
static row_i: [u8; 3] = [0u8, 1u8, 3u8];
unsafe fn rows_put(t: *mut ahmp3_l2_table, row: *const u8, bits: i32, count: i32) {
    for _ in 0..count {
        (*t).bits[(*t).sblimit as usize] = bits as u8;
        (*t).rows[({
            let slot = &raw mut (*t).sblimit;
            let prev = *slot;
            *slot = prev + 1;
            prev
        }) as usize] = row;
    }
}

/* ISO 11172-3 tables B.2a to B.2d by sample rate and bit rate per channel,
and the one table of 13818-3 (B.1) for the low sample rates. */
#[no_mangle]
pub unsafe extern "C" fn ahmp3_l2_select(
    lsf: i32,
    sample_rate: i32,
    kbps: i32,
    t: *mut ahmp3_l2_table,
) {
    (*t).sblimit = 0;
    if lsf != 0 {
        rows_put(t, (&raw const row_g) as *const u8, 4, 4);
        rows_put(t, (&raw const row_f) as *const u8, 3, 7);
        rows_put(t, (&raw const row_i) as *const u8, 2, 19);
    } else {
        if ((sample_rate == 48000) && (kbps >= 56)) || (56..=80).contains(&kbps) {
            rows_put(t, (&raw const row_a) as *const u8, 4, 3);
            rows_put(t, (&raw const row_b) as *const u8, 4, 8);
            rows_put(t, (&raw const row_c) as *const u8, 3, 12);
            rows_put(t, (&raw const row_d) as *const u8, 2, 4);
        } else {
            if (sample_rate != 48000) && (kbps >= 96) {
                rows_put(t, (&raw const row_a) as *const u8, 4, 3);
                rows_put(t, (&raw const row_b) as *const u8, 4, 8);
                rows_put(t, (&raw const row_c) as *const u8, 3, 12);
                rows_put(t, (&raw const row_d) as *const u8, 2, 7);
            } else {
                rows_put(t, (&raw const row_e) as *const u8, 4, 2);
                rows_put(
                    t,
                    (&raw const row_f) as *const u8,
                    3,
                    if sample_rate == 32000 { 10 } else { 6 },
                );
            }
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_layer12_decode(
    h: *const ahmp3_header,
    frame: *const u8,
    out: *mut [[f32; 32]; 36],
) -> bool {
    /* Scale factors: 2, 2^(2/3), 2^(1/3), 1, ... (table B.1). */
    static scale: std::sync::LazyLock<[f32; 64]> = std::sync::LazyLock::new(|| {
        std::array::from_fn(|i| 2.0_f64.powf(1.0 - i as f64 / 3.0) as f32)
    });
    memset(
        out as *mut c_void,
        0,
        (((2 * 36) * 32) as usize).wrapping_mul(size_of::<f32>()),
    );
    let data: *const u8 = frame
        .wrapping_add(4)
        .wrapping_offset((2 * (*h).crc) as isize);
    let mut b: ahmp3_bits = ahmp3_bits {
        p: data,
        bits: ((((*h).frame_bytes - 4) - (2 * (*h).crc)) as usize).wrapping_mul(8usize),
        pos: 0usize,
    };
    let nch: i32 = (*h).channels;
    let mut table: ahmp3_l2_table = std::mem::zeroed();
    let mut sblimit: i32 = 32;
    if (*h).layer == 2 {
        ahmp3_l2_select(
            (*h).lsf,
            ahmp3_sample_rates[(*h).sr_index as usize],
            (*h).kbps / nch,
            (&raw mut table),
        );
        sblimit = table.sblimit;
    }

    /* In joint stereo the subbands from `bound` up are coded once for both
    channels (intensity stereo). */
    let mut bound: i32 = if (*h).mode == 1 {
        4 + (4 * (*h).mode_ext)
    } else {
        sblimit
    };
    if bound > sblimit {
        bound = sblimit;
    }
    let mut alloc: [[u8; 32]; 2] = [[0; 32], [0; 32]];
    let mut scfsi: [[u8; 32]; 2] = [[0; 32], [0; 32]];
    let mut sf: [[[u8; 3]; 32]; 2] = [
        [
            [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3],
            [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3],
            [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3], [0; 3],
        ],
        [[0; 3]; 32],
    ];
    for sb in 0..sblimit {
        let bits: i32 = if (*h).layer == 1 {
            4
        } else {
            table.bits[sb as usize] as i32
        };
        {
            let mut ch: i32 = 0;
            while ch < (if sb < bound { nch } else { 1 }) {
                alloc[ch as usize][sb as usize] = ahmp3_get_bits((&raw mut b), bits) as u8;
                ch += 1;
            }
        }
        if sb >= bound {
            alloc[1][sb as usize] = alloc[0][sb as usize];
        }
    }
    if (*h).layer == 2 {
        for sb in 0..sblimit {
            for ch in 0..nch {
                if alloc[ch as usize][sb as usize] != 0 {
                    scfsi[ch as usize][sb as usize] = ahmp3_get_bits((&raw mut b), 2) as u8;
                }
            }
        }
    }

    /* The CRC covers the last two header bytes and everything read so far. */
    if (*h).crc != 0 {
        let mut crc: u32 = ahmp3_crc16(65535u32, frame.wrapping_add(2), 16usize);
        crc = ahmp3_crc16(crc, data, b.pos);
        if crc != ((((*frame.add(4)) as u32) << 8) | ((*frame.add(5)) as u32)) {
            return false;
        }
    }
    for sb in 0..sblimit {
        for ch in 0..nch {
            if alloc[ch as usize][sb as usize] == 0 {
                continue;
            }
            let s: *mut u8 = (&raw mut sf[ch as usize][sb as usize]) as *mut u8;
            if (*h).layer == 1 {
                (*s) = ahmp3_get_bits((&raw mut b), 6) as u8;
                continue;
            }

            /* How many of the frame's three parts share a scale factor. */
            match scfsi[ch as usize][sb as usize] as i32 {
                0 => {
                    (*s) = ahmp3_get_bits((&raw mut b), 6) as u8;
                    (*s.add(1)) = ahmp3_get_bits((&raw mut b), 6) as u8;
                    (*s.add(2)) = ahmp3_get_bits((&raw mut b), 6) as u8;
                }
                1 => {
                    (*s) = {
                        let slot = &raw mut (*s.add(1));
                        *slot = ahmp3_get_bits((&raw mut b), 6) as u8;
                        *slot
                    };
                    (*s.add(2)) = ahmp3_get_bits((&raw mut b), 6) as u8;
                }
                2 => {
                    (*s) = {
                        let slot = &raw mut (*s.add(1));
                        *slot = {
                            let slot = &raw mut (*s.add(2));
                            *slot = ahmp3_get_bits((&raw mut b), 6) as u8;
                            *slot
                        };
                        *slot
                    };
                }
                _ => {
                    (*s) = ahmp3_get_bits((&raw mut b), 6) as u8;
                    (*s.add(1)) = {
                        let slot = &raw mut (*s.add(2));
                        *slot = ahmp3_get_bits((&raw mut b), 6) as u8;
                        *slot
                    };
                }
            }
        }
    }

    /* Samples. A code c of a quantizer with L levels stands for
    (2c + 1 - L) / L, which is the standard's formula in one step. */
    if (*h).layer == 1 {
        for slot in 0..12 {
            for sb in 0..32 {
                {
                    let mut ch: i32 = 0;
                    while ch < (if sb < bound { nch } else { 1 }) {
                        let n: i32 = alloc[ch as usize][sb as usize] as i32;
                        if n == 0 {
                            ch += 1;
                            continue;
                        }
                        let levels: i32 = (2 << n) - 1;
                        let v: f32 = ((((2 * (ahmp3_get_bits((&raw mut b), n + 1) as i32)) + 1)
                            - levels) as f32)
                            / (levels as f32);
                        (*out.wrapping_offset(ch as isize))[slot as usize][sb as usize] =
                            v * scale[sf[ch as usize][sb as usize][0] as usize];
                        if (sb >= bound) && (nch == 2) {
                            (*out.add(1))[slot as usize][sb as usize] =
                                v * scale[sf[1][sb as usize][0] as usize];
                        }
                        ch += 1;
                    }
                }
            }
        }
        return true;
    }
    for group in 0..12 {
        let part: i32 = group / 4;
        for sb in 0..sblimit {
            {
                let mut ch: i32 = 0;
                while ch < (if sb < bound { nch } else { 1 }) {
                    let a: i32 = alloc[ch as usize][sb as usize] as i32;
                    if a == 0 {
                        ch += 1;
                        continue;
                    }
                    let c: *const ahmp3_l2_class = (&raw const ahmp3_l2_classes
                        [(*table.rows[sb as usize].wrapping_offset((a - 1) as isize)) as usize]);
                    let levels: i32 = (*c).levels as i32;
                    let mut code: [i32; 3] = [0; 3];
                    if (*c).grouped != 0 {
                        let mut word: i32 = ahmp3_get_bits((&raw mut b), (*c).bits as i32) as i32;
                        for k in 0..3 {
                            code[k as usize] = word % levels;
                            word /= levels;
                        }
                    } else {
                        for k in 0..3 {
                            code[k as usize] =
                                ahmp3_get_bits((&raw mut b), (*c).bits as i32) as i32;
                        }
                    }
                    for k in 0..3 {
                        let v: f32 =
                            ((((2 * code[k as usize]) + 1) - levels) as f32) / (levels as f32);
                        (*out.wrapping_offset(ch as isize))[((3 * group) + k) as usize]
                            [sb as usize] =
                            v * scale[sf[ch as usize][sb as usize][part as usize] as usize];
                        if (sb >= bound) && (nch == 2) {
                            (*out.add(1))[((3 * group) + k) as usize][sb as usize] =
                                v * scale[sf[1][sb as usize][part as usize] as usize];
                        }
                    }
                    ch += 1;
                }
            }
        }
    }
    true
}
