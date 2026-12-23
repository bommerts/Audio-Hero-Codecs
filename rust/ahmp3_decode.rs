use super::*;

/* MPEG audio decoder, following ISO/IEC 11172-3 (MPEG-1) and 13818-3
(MPEG-2 low sample rates), with the MPEG-2.5 extension. Layer III is here;
Layers I and II share this file's framing and filter bank. Where the
standard leaves room, it behaves like the decoders in common use, so files
that play elsewhere play here the same. */

/* the largest free-format frame looked for */

/* more than any main_data_begin (511) plus one frame */
#[repr(C)]
#[derive(Copy, Clone)]
struct granule {
    part23: i32,
    big_values: i32,
    global_gain: i32,
    scalefac_compress: i32,
    block_type: i32,
    mixed: i32,
    preflag: i32,
    scalefac_scale: i32,
    count1_table: i32,
    table: [i32; 3],
    subblock_gain: [i32; 3],
    region1: i32,
    region2: i32,
    /* first line of Huffman regions 1 and 2 */
    long_end: i32,
    /* long scale factor bands in this granule */
    short_start: i32,
    /* first short scale factor band (13 = none) */
    scfsi: i32,
    sf: [u8; 40],
}

/* long bands, then short bands x 3 windows */

/* A decoding tree per Huffman table: node pairs, leaves stored as ~value. */
#[repr(C)]
#[derive(Copy, Clone)]
struct hnode {
    node: [i16; 2],
}
#[repr(C)]
#[derive(Copy, Clone)]
struct htree {
    nodes: *mut hnode,
    count: i32,
}
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_decoder {
    t: ahmp3_tables,
    synth: [[f32; 32]; 64],
    /* cos((16 + i)(2k + 1) pi / 64) */
    trees: [htree; 32],
    quad: htree,
    node_pool: [hnode; 2048],
    pool_used: i32,
    res: [u8; 5120],
    res_len: i32,
    overlap: [[[f32; 18]; 32]; 2],
    V: [[f32; 1024]; 2],
    sub12: [[[f32; 32]; 36]; 2],
    /* subband samples of a Layer I or II frame */
    last: ahmp3_header,
    free_base: i32,
    /* frame size of a free-format stream, less padding */
    synced: bool,
    started: bool,
    /* the first frame has been looked at for an Info header */
    skip_pending: usize,
    info: ahmp3_info,
}

/* ---- Huffman trees --------------------------------------------------------- */
unsafe fn tree_build(
    d: *mut ahmp3_decoder,
    tr: *mut htree,
    codes16: *const u16,
    codes8: *const u8,
    lens: *const u8,
    count: i32,
) -> bool {
    (*tr).nodes =
        ((&raw mut (*d).node_pool) as *mut hnode).wrapping_offset((*d).pool_used as isize);
    (*tr).count = 1;
    (*(*tr).nodes).node[0] = {
        let slot = &raw mut (*(*tr).nodes).node[1];
        *slot = 0i16;
        *slot
    };
    {
        let mut v: i32 = 0;
        while v < count {
            let code: u32 = (if !codes16.is_null() {
                (*codes16.wrapping_offset(v as isize)) as i32
            } else {
                (*codes8.wrapping_offset(v as isize)) as i32
            }) as u32;
            let len: i32 = (*lens.wrapping_offset(v as isize)) as i32;
            let mut n: i32 = 0;
            {
                let mut b: i32 = len - 1;
                while b >= 0 {
                    let bit: i32 = ((code >> b) & 1u32) as i32;
                    if b == 0 {
                        (*(*tr).nodes.wrapping_offset(n as isize)).node[bit as usize] = (!v) as i16;
                    } else {
                        if ((*(*tr).nodes.wrapping_offset(n as isize)).node[bit as usize] as i32)
                            == 0
                        {
                            if ((*d).pool_used + (*tr).count)
                                >= ((size_of::<[hnode; 2048]>() / size_of::<hnode>()) as i32)
                            {
                                return false;
                            }
                            (*(*tr).nodes.wrapping_offset(n as isize)).node[bit as usize] =
                                (*tr).count as i16;
                            (*(*tr).nodes.wrapping_offset((*tr).count as isize)).node[0] = {
                                let slot =
                                    &raw mut (*(*tr).nodes.wrapping_offset((*tr).count as isize))
                                        .node[1];
                                *slot = 0i16;
                                *slot
                            };
                            (*tr).count += 1;
                        }
                        n = (*(*tr).nodes.wrapping_offset(n as isize)).node[bit as usize] as i32;
                    }
                    b -= 1;
                }
            }
            v += 1;
        }
    }
    (*d).pool_used += (*tr).count;
    true
}

unsafe fn tree_read(tr: *const htree, b: *mut ahmp3_bits) -> i32 {
    let mut n: i32 = 0;
    for _ in 0..24 {
        let next: i32 =
            (*(*tr).nodes.wrapping_offset(n as isize)).node[ahmp3_get_bits(b, 1) as usize] as i32;
        if next < 0 {
            return !next;
        }
        if next == 0 {
            return 0;
        }

        /* not a code: only in a broken stream */
        n = next;
    }
    0
}

/* ---- setup ----------------------------------------------------------------- */
#[no_mangle]
pub unsafe extern "C" fn ahmp3_decoder_new() -> *mut ahmp3_decoder {
    let d: *mut ahmp3_decoder = calloc(1usize, size_of::<ahmp3_decoder>()) as *mut ahmp3_decoder;
    if d.is_null() {
        return std::ptr::null_mut();
    }
    (*d).info.encoder_delay = {
        let slot = &raw mut (*d).info.encoder_padding;
        *slot = -1;
        *slot
    };

    /* not given, until a header says */
    ahmp3_tables_init(&raw mut (*d).t);
    for i in 0..64 {
        for k in 0..32 {
            (*d).synth[i as usize][k as usize] =
                (((((16 + i) * ((2 * k) + 1)) as f64) * std::f64::consts::PI) / 64f64).cos() as f32;
        }
    }
    for t in 0..32 {
        let h: *const ahmp3_huff = (&raw const ahmp3_huff_tables[t as usize]);
        if (*h).size == 0 {
            continue;
        }
        if (t > 16) && (t < 24) {
            (*d).trees[t as usize] = (*d).trees[16];
            continue;
        }
        if t > 24 {
            (*d).trees[t as usize] = (*d).trees[24];
            continue;
        }
        if !tree_build(
            d,
            (&raw mut (*d).trees[t as usize]),
            (*h).codes,
            std::ptr::null(),
            (*h).lens,
            ((*h).size as i32) * ((*h).size as i32),
        ) {
            std::process::abort();
        }
    }
    if !tree_build(
        d,
        (&raw mut (*d).quad),
        std::ptr::null(),
        (&raw const ahmp3_count1_codes[0]) as *const u8,
        (&raw const ahmp3_count1_lens[0]) as *const u8,
        16,
    ) {
        std::process::abort();
    }
    ahmp3_decoder_reset(d);
    d
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_decoder_free(d: *mut ahmp3_decoder) {
    free(d as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_decoder_reset(d: *mut ahmp3_decoder) {
    (*d).res_len = 0;
    memset(
        ((&raw mut (*d).overlap) as *mut [[f32; 18]; 32]) as *mut c_void,
        0,
        size_of::<[[[f32; 18]; 32]; 2]>(),
    );
    memset(
        ((&raw mut (*d).V) as *mut [f32; 1024]) as *mut c_void,
        0,
        size_of::<[[f32; 1024]; 2]>(),
    );
    (*d).synced = false;
    (*d).free_base = 0;
    (*d).skip_pending = 0usize;
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_decoder_info(d: *const ahmp3_decoder) -> *const ahmp3_info {
    (&raw const (*d).info)
}

/* ---- side information ------------------------------------------------------ */
unsafe fn read_side_info(
    b: *mut ahmp3_bits,
    h: *const ahmp3_header,
    main_data_begin: *mut i32,
    gr: *mut [granule; 2],
) -> bool {
    let nch: i32 = (*h).channels;
    let ngr: i32 = if (*h).lsf != 0 { 1 } else { 2 };
    let mut scfsi: [i32; 2] = [0, 0];
    if (*h).lsf != 0 {
        (*main_data_begin) = ahmp3_get_bits(b, 8) as i32;
        ahmp3_get_bits(b, if nch == 1 { 1 } else { 2 });
    } else {
        (*main_data_begin) = ahmp3_get_bits(b, 9) as i32;
        ahmp3_get_bits(b, if nch == 1 { 5 } else { 3 });
        for ch in 0..nch {
            scfsi[ch as usize] = ahmp3_get_bits(b, 4) as i32;
        }
    }
    for g in 0..ngr {
        for ch in 0..nch {
            let G: *mut granule = (&raw mut (*gr.wrapping_offset(g as isize))[ch as usize]);
            memset(G as *mut c_void, 0, size_of::<granule>());
            (*G).scfsi = if g != 0 { scfsi[ch as usize] } else { 0 };
            (*G).part23 = ahmp3_get_bits(b, 12) as i32;
            (*G).big_values = ahmp3_get_bits(b, 9) as i32;
            if (*G).big_values > 288 {
                return false;
            }
            (*G).global_gain = ahmp3_get_bits(b, 8) as i32;
            (*G).scalefac_compress = ahmp3_get_bits(b, if (*h).lsf != 0 { 9 } else { 4 }) as i32;
            let mut region0_end: i32 = 0;
            if ahmp3_get_bits(b, 1) != 0 {
                /* window switching */
                (*G).block_type = ahmp3_get_bits(b, 2) as i32;
                if (*G).block_type == 0 {
                    return false;
                }
                (*G).mixed = ahmp3_get_bits(b, 1) as i32;
                for i in 0..2 {
                    (*G).table[i as usize] = ahmp3_get_bits(b, 5) as i32;
                }
                for i in 0..3 {
                    (*G).subblock_gain[i as usize] = ahmp3_get_bits(b, 3) as i32;
                }
                if (*G).block_type == 2 {
                    region0_end = if (*h).sr_index == 8 { 72 } else { 36 };
                } else {
                    region0_end = ahmp3_sfb_long[(*h).sr_index as usize][8] as i32;
                }
                (*G).region1 = region0_end;
                (*G).region2 = 576;
            } else {
                for i in 0..3 {
                    (*G).table[i as usize] = ahmp3_get_bits(b, 5) as i32;
                }
                let r0: i32 = ahmp3_get_bits(b, 4) as i32;
                let r1: i32 = ahmp3_get_bits(b, 3) as i32;
                (*G).region1 = ahmp3_sfb_long[(*h).sr_index as usize][(r0 + 1) as usize] as i32;
                let l: i32 = (r0 + r1) + 2;
                (*G).region2 = ahmp3_sfb_long[(*h).sr_index as usize]
                    [(if l > 22 { 22 } else { l }) as usize] as i32;
            }
            if (*h).lsf == 0 {
                (*G).preflag = ahmp3_get_bits(b, 1) as i32;
            }
            (*G).scalefac_scale = ahmp3_get_bits(b, 1) as i32;
            (*G).count1_table = ahmp3_get_bits(b, 1) as i32;
            if (*G).block_type == 2 {
                (*G).long_end = if (*G).mixed != 0 {
                    if (*h).lsf != 0 {
                        6
                    } else {
                        8
                    }
                } else {
                    0
                };
                (*G).short_start = if (*G).mixed != 0 { 3 } else { 0 };
            } else {
                (*G).long_end = 22;
                (*G).short_start = 13;
            }
        }
    }
    true
}

/* ---- scale factors --------------------------------------------------------- */
unsafe fn read_scalefactors_mpeg1(b: *mut ahmp3_bits, G: *mut granule, first: *const granule) {
    let slen1: i32 = ahmp3_slen[0][(*G).scalefac_compress as usize] as i32;
    let slen2: i32 = ahmp3_slen[1][(*G).scalefac_compress as usize] as i32;
    let mut j: i32 = 0;
    if (*G).block_type == 2 {
        let n: i32 = if (*G).mixed != 0 { 17 } else { 18 };
        for _ in 0..n {
            (*G).sf[({
                let slot = &raw mut j;
                let prev = *slot;
                *slot = prev + 1;
                prev
            }) as usize] = ahmp3_get_bits(b, slen1) as u8;
        }
        for _ in 0..18 {
            (*G).sf[({
                let slot = &raw mut j;
                let prev = *slot;
                *slot = prev + 1;
                prev
            }) as usize] = ahmp3_get_bits(b, slen2) as u8;
        }
        for _ in 0..3 {
            (*G).sf[({
                let slot = &raw mut j;
                let prev = *slot;
                *slot = prev + 1;
                prev
            }) as usize] = 0u8;
        }
        return;
    }
    static group_start: [i32; 5] = [0, 6, 11, 16, 21];
    for k in 0..4 {
        let slen: i32 = if k < 2 { slen1 } else { slen2 };
        {
            let mut i: i32 = group_start[k as usize];
            while i < group_start[(k + 1) as usize] {
                (*G).sf[i as usize] = (if (!first.is_null()) && (((*G).scfsi & (8 >> k)) != 0) {
                    (*first).sf[i as usize] as i32
                } else {
                    (ahmp3_get_bits(b, slen) as u8) as i32
                }) as u8;
                i += 1;
            }
        }
    }
    (*G).sf[21] = 0u8;
}

/* Splits v into four lengths, most significant first; a 0 divisor gives 0. */
unsafe fn expand(mut v: i32, n1: i32, n2: i32, n3: i32, slen: *mut i32) {
    (*slen.add(3)) = if n3 != 0 { v % n3 } else { 0 };
    if n3 != 0 {
        v /= n3;
    }
    (*slen.add(2)) = if n2 != 0 { v % n2 } else { 0 };
    if n2 != 0 {
        v /= n2;
    }
    (*slen.add(1)) = v % n1;
    (*slen) = v / n1;
}

unsafe fn read_scalefactors_lsf(b: *mut ahmp3_bits, G: *mut granule, intensity_right: bool) {
    let mut slen: [i32; 4] = [0; 4];
    let mut table: i32 = 0;
    let mut sf: i32 = (*G).scalefac_compress;
    if intensity_right {
        sf >>= 1;
        if sf < 180 {
            expand(sf, 6, 6, 0, (&raw mut slen) as *mut i32);
            table = 3;
        } else {
            if sf < 244 {
                expand(sf - 180, 4, 4, 0, (&raw mut slen) as *mut i32);
                table = 4;
            } else {
                expand(sf - 244, 3, 0, 0, (&raw mut slen) as *mut i32);
                table = 5;
            }
        }
    } else {
        if sf < 400 {
            expand(sf, 5, 4, 4, (&raw mut slen) as *mut i32);
            table = 0;
        } else {
            if sf < 500 {
                expand(sf - 400, 5, 4, 0, (&raw mut slen) as *mut i32);
                table = 1;
            } else {
                expand(sf - 500, 3, 0, 0, (&raw mut slen) as *mut i32);
                table = 2;
                (*G).preflag = 1;
            }
        }
    }
    let kind: i32 = if (*G).block_type == 2 {
        if (*G).mixed != 0 {
            2
        } else {
            1
        }
    } else {
        0
    };
    let mut j: i32 = 0;
    for k in 0..4 {
        {
            let mut i: i32 = 0;
            while i < (ahmp3_lsf_nsf[table as usize][kind as usize][k as usize] as i32) {
                (*G).sf[({
                    let slot = &raw mut j;
                    let prev = *slot;
                    *slot = prev + 1;
                    prev
                }) as usize] = ahmp3_get_bits(b, slen[k as usize]) as u8;
                i += 1;
            }
        }
    }
    while j < 40 {
        (*G).sf[({
            let slot = &raw mut j;
            let prev = *slot;
            *slot = prev + 1;
            prev
        }) as usize] = 0u8;
    }
}

/* ---- Huffman data ---------------------------------------------------------- */
unsafe fn read_huffman(
    d: *mut ahmp3_decoder,
    b: *mut ahmp3_bits,
    G: *const granule,
    end: usize,
    is: *mut i32,
) {
    memset(
        is as *mut c_void,
        0,
        (576usize).wrapping_mul(size_of::<i32>()),
    );
    let big: i32 = (*G).big_values * 2;
    let mut bounds: [i32; 3] = [
        (if (*G).region1 < big {
            (*G).region1
        } else {
            big
        }),
        (if (*G).region2 < big {
            (*G).region2
        } else {
            big
        }),
        big,
    ];
    if bounds[1] < bounds[0] {
        bounds[1] = bounds[0];
    }
    let mut line: i32 = 0;
    for r in 0..3 {
        let t: i32 = (*G).table[r as usize];
        let h: *const ahmp3_huff = (&raw const ahmp3_huff_tables[t as usize]);
        if (*h).size == 0 {
            /* table 0 (and the unused 4, 14): all zero */
            line = bounds[r as usize];
            continue;
        }
        let tr: *const htree = (&raw mut (*d).trees[t as usize]) as *const htree;
        {
            while line < bounds[r as usize] {
                let v: i32 = tree_read(tr, b);
                let mut x: i32 = v / ((*h).size as i32);
                let mut y: i32 = v % ((*h).size as i32);
                if (x == 15) && (((*h).linbits as i32) != 0) {
                    x += ahmp3_get_bits(b, (*h).linbits as i32) as i32;
                }
                if (x != 0) && (ahmp3_get_bits(b, 1) != 0) {
                    x = -x;
                }
                if (y == 15) && (((*h).linbits as i32) != 0) {
                    y += ahmp3_get_bits(b, (*h).linbits as i32) as i32;
                }
                if (y != 0) && (ahmp3_get_bits(b, 1) != 0) {
                    y = -y;
                }
                (*is.wrapping_offset(line as isize)) = x;
                (*is.wrapping_offset((line + 1) as isize)) = y;
                line += 2;
            }
        }
    }

    /* count1: quadruples of -1, 0, 1 until the granule's bits run out. A
    quadruple that runs past the end is dropped. */
    while (line <= 572) && ((*b).pos < end) {
        let mut v: i32 = 0;
        if (*G).count1_table != 0 {
            v = 15 - (ahmp3_get_bits(b, 4) as i32);
        } else {
            v = tree_read((&raw mut (*d).quad) as *const htree, b);
        }
        let mut q: [i32; 4] = [((v >> 3) & 1), ((v >> 2) & 1), ((v >> 1) & 1), (v & 1)];
        for i in 0..4 {
            if (q[i as usize] != 0) && (ahmp3_get_bits(b, 1) != 0) {
                q[i as usize] = -1;
            }
        }
        if (*b).pos > end {
            break;
        }
        for i in 0..4 {
            (*is.wrapping_offset((line + i) as isize)) = q[i as usize];
        }
        line += 4;
    }
}

/* ---- requantization -------------------------------------------------------- */
unsafe fn requantize(
    d: *const ahmp3_decoder,
    h: *const ahmp3_header,
    G: *const granule,
    is: *const i32,
    xr: *mut f32,
) {
    let shift: i32 = (*G).scalefac_scale + 1;
    let gain: i32 = (*G).global_gain - 210;
    let sl: *const i16 = (&raw const ahmp3_sfb_long[(*h).sr_index as usize]) as *const i16;
    let ss: *const i16 = (&raw const ahmp3_sfb_short[(*h).sr_index as usize]) as *const i16;
    {
        let mut i: i32 = 0;
        while i < (*G).long_end {
            let pre: i32 = if (*G).preflag != 0 {
                ahmp3_pretab[i as usize] as i32
            } else {
                0
            };
            let e: i32 = gain - ((((*G).sf[i as usize] as i32) + pre) << shift);
            let f: f32 = (2f64).powf((e as f64) / 4f64) as f32;
            {
                let mut j: i32 = (*sl.wrapping_offset(i as isize)) as i32;
                while j < ((*sl.wrapping_offset((i + 1) as isize)) as i32) {
                    let v: i32 = *is.wrapping_offset(j as isize);
                    (*xr.wrapping_offset(j as isize)) = if v == 0 {
                        0f32
                    } else {
                        if v > 0 {
                            (*d).t.pow43[v as usize] * f
                        } else {
                            (-(*d).t.pow43[(-v) as usize]) * f
                        }
                    };
                    j += 1;
                }
            }
            i += 1;
        }
    }
    let mut k: i32 = (*G).long_end;
    for i in (*G).short_start..13 {
        let len: i32 = ((*ss.wrapping_offset((i + 1) as isize)) as i32)
            - ((*ss.wrapping_offset(i as isize)) as i32);
        for w in 0..3 {
            let e: i32 = (gain - (8 * (*G).subblock_gain[w as usize]))
                - (((*G).sf[({
                    let slot = &raw mut k;
                    let prev = *slot;
                    *slot = prev + 1;
                    prev
                }) as usize] as i32)
                    << shift);
            let f: f32 = (2f64).powf((e as f64) / 4f64) as f32;
            let start: i32 = (3 * ((*ss.wrapping_offset(i as isize)) as i32)) + (w * len);
            {
                let mut j: i32 = start;
                while j < (start + len) {
                    let v: i32 = *is.wrapping_offset(j as isize);
                    (*xr.wrapping_offset(j as isize)) = if v == 0 {
                        0f32
                    } else {
                        if v > 0 {
                            (*d).t.pow43[v as usize] * f
                        } else {
                            (-(*d).t.pow43[(-v) as usize]) * f
                        }
                    };
                    j += 1;
                }
            }
        }
    }
}

/* ---- stereo ---------------------------------------------------------------- */
unsafe fn ms_band(l: *mut f32, r: *mut f32, n: i32) {
    let s: f32 = (1f64 / (2f64).sqrt()) as f32;
    for j in 0..n {
        let m: f32 = *l.wrapping_offset(j as isize);
        let d: f32 = *r.wrapping_offset(j as isize);
        (*l.wrapping_offset(j as isize)) = (m + d) * s;
        (*r.wrapping_offset(j as isize)) = (m - d) * s;
    }
}

unsafe fn any_nonzero(v: *const f32, n: i32) -> bool {
    for j in 0..n {
        if (*v.wrapping_offset(j as isize)) != 0f32 {
            return true;
        }
    }
    false
}

unsafe fn stereo(h: *const ahmp3_header, right: *const granule, xr: *mut [f32; 576]) {
    let ms: bool = ((*h).mode_ext & 2) != 0;
    if ((*h).mode_ext & 1) == 0 {
        if ms {
            ms_band(
                (&raw mut (*xr)) as *mut f32,
                (&raw mut (*xr.add(1))) as *mut f32,
                576,
            );
        }
        return;
    }

    /* Intensity stereo: bands above the right channel's last non-zero band
    carry the left channel's signal, placed by the right's scale factor. */
    let mut ratio: [[f32; 16]; 2] = [[0.0; 16]; 2];
    let mut sf_max: i32 = 0;
    if (*h).lsf == 0 {
        sf_max = 7;
        for i in 0..7 {
            let v: f64 = if i == 6 {
                1f64
            } else {
                (((i as f64) * std::f64::consts::PI) / 12f64).tan()
                    / (1f64 + (((i as f64) * std::f64::consts::PI) / 12f64).tan())
            };
            ratio[0][i as usize] = v as f32;
            ratio[1][(6 - i) as usize] = v as f32;
        }
    } else {
        sf_max = 16;
        let j: i32 = (*right).scalefac_compress & 1;
        for i in 0..16 {
            let f: f32 = (2f64).powf((((-(j + 1)) * ((i + 1) >> 1)) as f64) / 4f64) as f32;
            ratio[((i & 1) ^ 1) as usize][i as usize] = f;
            ratio[(i & 1) as usize][i as usize] = 1f32;
        }
    }
    let sl: *const i16 = (&raw const ahmp3_sfb_long[(*h).sr_index as usize]) as *const i16;
    let ss: *const i16 = (&raw const ahmp3_sfb_short[(*h).sr_index as usize]) as *const i16;
    let mut found_short: [bool; 3] = [false, false, false];
    let mut k: i32 = (((13 - (*right).short_start) * 3) + (*right).long_end) - 3;
    {
        let mut i: i32 = 12;
        while i >= (*right).short_start {
            if i != 11 {
                k -= 3;
            }

            /* the last band uses the band before's position */
            let len: i32 = ((*ss.wrapping_offset((i + 1) as isize)) as i32)
                - ((*ss.wrapping_offset(i as isize)) as i32);
            {
                let mut w: i32 = 2;
                while w >= 0 {
                    let start: i32 = (3 * ((*ss.wrapping_offset(i as isize)) as i32)) + (w * len);
                    let l: *mut f32 =
                        ((&raw mut (*xr)) as *mut f32).wrapping_offset(start as isize);
                    let r: *mut f32 =
                        ((&raw mut (*xr.add(1))) as *mut f32).wrapping_offset(start as isize);
                    let sf: i32 = (*right).sf[(k + w) as usize] as i32;
                    if (!found_short[w as usize]) && any_nonzero(r as *const f32, len) {
                        found_short[w as usize] = true;
                    }
                    if (!found_short[w as usize]) && (sf < sf_max) {
                        for j in 0..len {
                            let v: f32 = *l.wrapping_offset(j as isize);
                            (*l.wrapping_offset(j as isize)) = v * ratio[0][sf as usize];
                            (*r.wrapping_offset(j as isize)) = v * ratio[1][sf as usize];
                        }
                    } else {
                        if ms {
                            ms_band(l, r, len);
                        }
                    }
                    w -= 1;
                }
            }
            i -= 1;
        }
    }
    let mut found: bool = (found_short[0] || found_short[1]) || found_short[2];
    {
        let mut i: i32 = (*right).long_end - 1;
        while i >= 0 {
            let len: i32 = ((*sl.wrapping_offset((i + 1) as isize)) as i32)
                - ((*sl.wrapping_offset(i as isize)) as i32);
            let l: *mut f32 = ((&raw mut (*xr)) as *mut f32)
                .wrapping_offset(((*sl.wrapping_offset(i as isize)) as i32) as isize);
            let r: *mut f32 = ((&raw mut (*xr.add(1))) as *mut f32)
                .wrapping_offset(((*sl.wrapping_offset(i as isize)) as i32) as isize);
            let sf: i32 = (*right).sf[(if i == 21 { 20 } else { i }) as usize] as i32;
            if (!found) && any_nonzero(r as *const f32, len) {
                found = true;
            }
            if (!found) && (sf < sf_max) {
                for j in 0..len {
                    let v: f32 = *l.wrapping_offset(j as isize);
                    (*l.wrapping_offset(j as isize)) = v * ratio[0][sf as usize];
                    (*r.wrapping_offset(j as isize)) = v * ratio[1][sf as usize];
                }
            } else {
                if ms {
                    ms_band(l, r, len);
                }
            }
            i -= 1;
        }
    }
}

/* ---- reorder, alias reduction, IMDCT, synthesis ---------------------------- */
unsafe fn reorder(h: *const ahmp3_header, G: *const granule, xr: *mut f32) {
    if (*G).block_type != 2 {
        return;
    }
    let ss: *const i16 = (&raw const ahmp3_sfb_short[(*h).sr_index as usize]) as *const i16;
    let mut tmp: [f32; 576] = [0.0; 576];
    let start: i32 = if (*G).mixed != 0 {
        if (*h).sr_index == 8 {
            72
        } else {
            36
        }
    } else {
        0
    };
    let mut pos: i32 = start;
    for i in (*G).short_start..13 {
        let len: i32 = ((*ss.wrapping_offset((i + 1) as isize)) as i32)
            - ((*ss.wrapping_offset(i as isize)) as i32);
        for j in 0..len {
            for w in 0..3 {
                tmp[((3 * j) + w) as usize] = *xr.wrapping_offset(((pos + (w * len)) + j) as isize);
            }
        }
        memcpy(
            xr.wrapping_offset(pos as isize) as *mut c_void,
            ((&raw mut tmp) as *mut f32) as *const c_void,
            ((3 * len) as usize).wrapping_mul(size_of::<f32>()),
        );
        pos += 3 * len;
    }
}

unsafe fn alias_reduce(d: *const ahmp3_decoder, G: *const granule, xr: *mut f32) {
    let bands: i32 = if (*G).block_type == 2 {
        if (*G).mixed != 0 {
            1
        } else {
            0
        }
    } else {
        31
    };
    {
        let mut sb: i32 = 1;
        while sb <= bands {
            for i in 0..8 {
                let lo: f32 = *xr.wrapping_offset((((18 * sb) - 1) - i) as isize);
                let hi: f32 = *xr.wrapping_offset(((18 * sb) + i) as isize);
                (*xr.wrapping_offset((((18 * sb) - 1) - i) as isize)) =
                    (lo * (*d).t.cs[i as usize]) - (hi * (*d).t.ca[i as usize]);
                (*xr.wrapping_offset(((18 * sb) + i) as isize)) =
                    (hi * (*d).t.cs[i as usize]) + (lo * (*d).t.ca[i as usize]);
            }
            sb += 1;
        }
    }
}

/* Turns one granule of one channel into 18 time samples for each of the 32
subbands: out[slot][subband]. */
unsafe fn imdct(
    d: *mut ahmp3_decoder,
    ch: i32,
    G: *const granule,
    xr: *const f32,
    out: *mut [f32; 32],
) {
    for sb in 0..32 {
        let X: *const f32 = xr.wrapping_offset((18 * sb) as isize);
        let mut y: [f32; 36] = [0.0; 36];
        let long_block: bool = ((*G).block_type != 2) || (((*G).mixed != 0) && (sb < 2));
        if long_block {
            let win: *const f32 = ((&raw mut (*d).t.win[(if (*G).block_type == 2 {
                0
            } else {
                (*G).block_type
            }) as usize]) as *mut f32) as *const f32;
            for i in 0..36 {
                y[i as usize] = 0f32;
            }
            for k in 0..18 {
                let v: f32 = *X.wrapping_offset(k as isize);
                if v == 0f32 {
                    continue;
                }
                let c: *const f32 =
                    ((&raw mut (*d).t.imdct_long[k as usize]) as *mut f32) as *const f32;
                for i in 0..36 {
                    y[i as usize] += v * (*c.wrapping_offset(i as isize));
                }
            }
            for i in 0..36 {
                y[i as usize] *= *win.wrapping_offset(i as isize);
            }
        } else {
            for i in 0..36 {
                y[i as usize] = 0f32;
            }
            for w in 0..3 {
                let mut z: [f32; 12] = [0.0; 12];
                for k in 0..6 {
                    let v: f32 = *X.wrapping_offset(((3 * k) + w) as isize);
                    if v == 0f32 {
                        continue;
                    }
                    let c: *const f32 =
                        ((&raw mut (*d).t.imdct_short[k as usize]) as *mut f32) as *const f32;
                    for i in 0..12 {
                        z[i as usize] += v * (*c.wrapping_offset(i as isize));
                    }
                }
                for i in 0..12 {
                    y[((6 + (6 * w)) + i) as usize] += z[i as usize] * (*d).t.win[2][i as usize];
                }
            }
        }
        let prev: *mut f32 = (&raw mut (*d).overlap[ch as usize][sb as usize]) as *mut f32;
        for i in 0..18 {
            let v: f32 = y[i as usize] + (*prev.wrapping_offset(i as isize));
            (*prev.wrapping_offset(i as isize)) = y[(18 + i) as usize];

            /* frequency inversion: odd time samples of odd subbands */
            (*out.wrapping_offset(i as isize))[sb as usize] = if ((sb & 1) != 0) && ((i & 1) != 0) {
                -v
            } else {
                v
            };
        }
    }
}

unsafe fn synthesize(
    d: *mut ahmp3_decoder,
    ch: i32,
    input: *const [f32; 32],
    slots: i32,
    pcm: *mut f32,
    stride: i32,
) {
    let V: *mut f32 = (&raw mut (*d).V[ch as usize]) as *mut f32;
    for t in 0..slots {
        memmove(
            V.wrapping_add(64) as *mut c_void,
            V as *const c_void,
            ((1024 - 64) as usize).wrapping_mul(size_of::<f32>()),
        );
        let S: *const f32 = (&raw const (*input.wrapping_offset(t as isize))) as *const f32;
        for i in 0..64 {
            let n: *const f32 = ((&raw mut (*d).synth[i as usize]) as *mut f32) as *const f32;
            let mut sum: f32 = 0f32;
            for k in 0..32 {
                sum += (*n.wrapping_offset(k as isize)) * (*S.wrapping_offset(k as isize));
            }
            (*V.wrapping_offset(i as isize)) = sum;
        }
        for j in 0..32 {
            let mut sum: f32 = 0f32;
            for i in 0..8 {
                sum += (*V.wrapping_offset(((128 * i) + j) as isize))
                    * (*d).t.D[((64 * i) + j) as usize];
                sum += (*V.wrapping_offset((((128 * i) + 96) + j) as isize))
                    * (*d).t.D[(((64 * i) + 32) + j) as usize];
            }
            (*pcm.wrapping_offset((((t * 32) + j) * stride) as isize)) = sum;
        }
    }
}

/* ---- Xing / Info / VBRI ---------------------------------------------------- */
unsafe fn be32(p: *const u8) -> u32 {
    (((((*p) as u32) << 24) | (((*p.add(1)) as u32) << 16)) | (((*p.add(2)) as u32) << 8))
        | ((*p.add(3)) as u32)
}

unsafe fn read_info_frame(f: *const u8, h: *const ahmp3_header, info: *mut ahmp3_info) -> bool {
    memset(info as *mut c_void, 0, size_of::<ahmp3_info>());
    (*info).encoder_delay = {
        let slot = &raw mut (*info).encoder_padding;
        *slot = -1;
        *slot
    };
    let mut p: *const u8 = f
        .wrapping_add(4)
        .wrapping_offset((2 * (*h).crc) as isize)
        .wrapping_offset((*h).side_bytes as isize);
    let end: *const u8 = f.wrapping_offset((*h).frame_bytes as isize);
    if (p.wrapping_add(8) <= end)
        && ((memcmp(
            p as *const c_void,
            c"Xing".as_ptr() as *const c_void,
            4usize,
        ) == 0)
            || (memcmp(
                p as *const c_void,
                c"Info".as_ptr() as *const c_void,
                4usize,
            ) == 0))
    {
        let flags: u32 = be32(p.wrapping_add(4));
        p = p.wrapping_add(8);
        if ((flags & 1u32) != 0) && (p.wrapping_add(4) <= end) {
            (*info).frames = be32(p);
            p = p.wrapping_add(4);
        }
        if ((flags & 2u32) != 0) && (p.wrapping_add(4) <= end) {
            (*info).bytes = be32(p);
            p = p.wrapping_add(4);
        }
        if (flags & 4u32) != 0 {
            p = p.wrapping_add(100);
        }
        if (flags & 8u32) != 0 {
            p = p.wrapping_add(4);
        }

        /* A LAME-style tag follows: 9 characters of encoder name, then the
        delay and padding as two 12-bit numbers 21 bytes in. */
        if p.wrapping_add(24) <= end {
            let mut name: bool = true;
            for i in 0..4 {
                if !((((((*p.wrapping_offset(i as isize)) as i32) >= 65)
                    && (((*p.wrapping_offset(i as isize)) as i32) <= 90))
                    || ((((*p.wrapping_offset(i as isize)) as i32) >= 97)
                        && (((*p.wrapping_offset(i as isize)) as i32) <= 122)))
                    || ((((*p.wrapping_offset(i as isize)) as i32) >= 48)
                        && (((*p.wrapping_offset(i as isize)) as i32) <= 57)))
                {
                    name = false;
                }
            }
            if name {
                (*info).encoder_delay = (((*p.add(21)) as i32) << 4) | (((*p.add(22)) as i32) >> 4);
                (*info).encoder_padding =
                    ((((*p.add(22)) as i32) & 15) << 8) | ((*p.add(23)) as i32);
            }
        }
        (*info).present = true;
        return true;
    }
    p = f.wrapping_add(4).wrapping_offset(32_isize);
    if (p.wrapping_add(18) <= end)
        && (memcmp(
            p as *const c_void,
            c"VBRI".as_ptr() as *const c_void,
            4usize,
        ) == 0)
    {
        (*info).bytes = be32(p.wrapping_add(10));
        (*info).frames = be32(p.wrapping_add(14));
        (*info).present = true;
        return true;
    }
    false
}

/* ---- frames ---------------------------------------------------------------- */
unsafe fn same_stream(a: *const ahmp3_header, b: *const ahmp3_header) -> bool {
    (((((*a).lsf == (*b).lsf) && ((*a).mpeg25 == (*b).mpeg25)) && ((*a).sr_index == (*b).sr_index))
        && ((*a).layer == (*b).layer))
        && ((*a).free_format == (*b).free_format)
}

/* Finds the size of the free-format frame at p, whose header does not give
it: the same for every frame of the stream, so it is the distance to the
next header like this one, confirmed by the header after that. Returns 1
with h filled in, 0 when more data is needed, -1 when this is no frame. */
unsafe fn free_frame(
    d: *const ahmp3_decoder,
    p: *const u8,
    len: usize,
    eof: bool,
    trusted: bool,
    h: *mut ahmp3_header,
    base_out: *mut i32,
) -> i32 {
    let unit: i32 = if (*h).layer == 1 { 4 } else { 1 };

    /* Layer I frames come in 4-byte slots */
    let pad: i32 = (*h).padding * unit;
    let mut base: i32 = 0;
    let least: i32 = ((4 + (2 * (*h).crc)) + (*h).side_bytes) + 1;
    if trusted && ((*d).free_base != 0) {
        base = (*d).free_base;
    } else {
        {
            let mut n: i32 = (((least + unit) - 1) / unit) * unit;
            loop {
                if n > 4096 {
                    return -1;
                }
                if (n as usize).wrapping_add(4usize) > len {
                    return if eof { -1 } else { 0 };
                }
                let mut next: ahmp3_header = std::mem::zeroed();
                let mut third: ahmp3_header = std::mem::zeroed();
                if (((((*p.wrapping_offset(n as isize)) as i32) != 255)
                    || (!ahmp3_read_header(p.wrapping_offset(n as isize), (&raw mut next))))
                    || (!same_stream(
                        h as *const ahmp3_header,
                        (&raw mut next) as *const ahmp3_header,
                    )))
                    || (next.channels != (*h).channels)
                {
                    n += unit;
                    continue;
                }
                if (n - pad) < least {
                    n += unit;
                    continue;
                }
                let after: usize =
                    (n as usize).wrapping_add(((n - pad) + (next.padding * unit)) as usize);
                if after.wrapping_add(4usize) > len {
                    if !eof {
                        return 0;
                    }
                } else {
                    if (!ahmp3_read_header(p.wrapping_add(after), (&raw mut third)))
                        || (!same_stream(
                            h as *const ahmp3_header,
                            (&raw mut third) as *const ahmp3_header,
                        ))
                    {
                        n += unit;
                        continue;
                    }
                }
                base = n - pad;
                break;
            }
        }
    }
    (*h).frame_bytes = base + pad;
    let rate: i64 = ahmp3_sample_rates[(*h).sr_index as usize] as i64;
    (*h).kbps = (((((base * 8) as i64) * rate) + (((*h).samples as i64) * 500i64))
        / (((*h).samples as i64) * 1000i64)) as i32;
    (*base_out) = base;
    1
}

/* Layers I and II: false when the frame's CRC does not match. */
unsafe fn decode_frame12(
    d: *mut ahmp3_decoder,
    f: *const u8,
    h: *const ahmp3_header,
    pcm: *mut f32,
) -> bool {
    let ok: bool = ahmp3_layer12_decode(h, f, (&raw mut (*d).sub12) as *mut [[f32; 32]; 36]);
    {
        let mut ch: i32 = 0;
        while ch < (*h).channels {
            synthesize(
                d,
                ch,
                ((&raw mut (*d).sub12[ch as usize]) as *mut [f32; 32]) as *const [f32; 32],
                if (*h).layer == 1 { 12 } else { 36 },
                pcm.wrapping_offset(ch as isize),
                (*h).channels,
            );
            ch += 1;
        }
    }
    ok
}

/* Layer III: false when the frame's CRC does not match. */
unsafe fn decode_frame(
    d: *mut ahmp3_decoder,
    f: *const u8,
    h: *const ahmp3_header,
    pcm: *mut f32,
) -> bool {
    let mut b: ahmp3_bits = ahmp3_bits {
        p: f.wrapping_add(4).wrapping_offset((2 * (*h).crc) as isize),
        bits: ((*h).side_bytes as usize).wrapping_mul(8usize),
        pos: 0usize,
    };
    let mut main_data_begin: i32 = 0;
    let mut gr: [[granule; 2]; 2] = [[std::mem::zeroed(); 2]; 2];
    let nch: i32 = (*h).channels;
    let ngr: i32 = if (*h).lsf != 0 { 1 } else { 2 };

    /* The CRC covers the last two header bytes and the side information. A
    frame that fails it is played as silence: wrong side information can
    turn into a loud burst. Its main data still joins the reservoir. */
    let mut crc_ok: bool = true;
    if (*h).crc != 0 {
        let mut crc: u32 = ahmp3_crc16(65535u32, f.wrapping_add(2), 16usize);
        crc = ahmp3_crc16(
            crc,
            f.wrapping_add(6),
            ((*h).side_bytes as usize).wrapping_mul(8usize),
        );
        crc_ok = crc == ((((*f.add(4)) as u32) << 8) | ((*f.add(5)) as u32));
    }
    let mut ok: bool = read_side_info(
        (&raw mut b),
        h,
        (&raw mut main_data_begin),
        (&raw mut gr) as *mut [granule; 2],
    ) && crc_ok;

    /* Main data: this frame's bytes join the reservoir; ours start
    main_data_begin bytes before them. */
    let md_len: i32 = (((*h).frame_bytes - 4) - (2 * (*h).crc)) - (*h).side_bytes;
    if ((*d).res_len + md_len) > 5120 {
        let mut keep: i32 = 5120 - md_len;
        if keep > 511 {
            keep = 511;
        }
        if keep > (*d).res_len {
            keep = (*d).res_len;
        }
        memmove(
            ((&raw mut (*d).res) as *mut u8) as *mut c_void,
            ((&raw mut (*d).res) as *mut u8)
                .wrapping_offset((*d).res_len as isize)
                .wrapping_offset(-(keep as isize)) as *const c_void,
            keep as usize,
        );
        (*d).res_len = keep;
    }
    let start: i32 = (*d).res_len - main_data_begin;
    memcpy(
        ((&raw mut (*d).res) as *mut u8).wrapping_offset((*d).res_len as isize) as *mut c_void,
        f.wrapping_add(4)
            .wrapping_offset((2 * (*h).crc) as isize)
            .wrapping_offset((*h).side_bytes as isize) as *const c_void,
        md_len as usize,
    );
    (*d).res_len += md_len;
    if start < 0 {
        ok = false;
    }

    /* the reservoir bytes it needs are gone (seek) */
    let mut m: ahmp3_bits = ahmp3_bits {
        p: (((&raw mut (*d).res) as *mut u8) as *const u8),
        bits: ((*d).res_len as usize).wrapping_mul(8usize),
        pos: (if ok {
            (start as usize).wrapping_mul(8usize)
        } else {
            0usize
        }),
    };
    const silent: granule = granule {
        part23: 0,
        big_values: 0,
        global_gain: 0,
        scalefac_compress: 0,
        block_type: 0,
        mixed: 0,
        preflag: 0,
        scalefac_scale: 0,
        count1_table: 0,
        table: [0; 3],
        subblock_gain: [0; 3],
        region1: 0,
        region2: 0,
        long_end: 0,
        short_start: 0,
        scfsi: 0,
        sf: [0; 40],
    };
    for g in 0..ngr {
        let mut xr: [[f32; 576]; 2] = [[0.0; 576]; 2];
        let mut is: [i32; 576] = [0; 576];
        for ch in 0..nch {
            let G: *mut granule = (&raw mut gr[g as usize][ch as usize]);
            if !ok {
                (*G) = silent;
                (*G).long_end = 22;
                (*G).short_start = 13;
                memset(
                    ((&raw mut xr[ch as usize]) as *mut f32) as *mut c_void,
                    0,
                    size_of::<[f32; 576]>(),
                );
                continue;
            }
            let begin: usize = m.pos;
            let end: usize = m.pos.wrapping_add((*G).part23 as usize);
            if (*h).lsf != 0 {
                read_scalefactors_lsf(
                    (&raw mut m),
                    G,
                    ((ch == 1) && (((*h).mode_ext & 1) != 0)) && ((*h).mode == 1),
                );
            } else {
                read_scalefactors_mpeg1(
                    (&raw mut m),
                    G,
                    (if g != 0 {
                        (&raw mut gr[0][ch as usize])
                    } else {
                        std::ptr::null_mut()
                    }) as *const granule,
                );
            }
            if m.pos > end {
                m.pos = end;
            }

            /* broken: scale factors overran */
            read_huffman(
                d,
                (&raw mut m),
                G as *const granule,
                end,
                (&raw mut is) as *mut i32,
            );
            m.pos = begin.wrapping_add((*G).part23 as usize);
            requantize(
                d as *const ahmp3_decoder,
                h,
                G as *const granule,
                ((&raw mut is) as *mut i32) as *const i32,
                (&raw mut xr[ch as usize]) as *mut f32,
            );
        }
        if (ok && (nch == 2)) && ((*h).mode == 1) {
            stereo(
                h,
                (&raw mut gr[g as usize][1]) as *const granule,
                (&raw mut xr) as *mut [f32; 576],
            );
        }
        for ch in 0..nch {
            let mut sub: [[f32; 32]; 18] = [[0.0; 32]; 18];
            reorder(
                h,
                (&raw mut gr[g as usize][ch as usize]) as *const granule,
                (&raw mut xr[ch as usize]) as *mut f32,
            );
            alias_reduce(
                d as *const ahmp3_decoder,
                (&raw mut gr[g as usize][ch as usize]) as *const granule,
                (&raw mut xr[ch as usize]) as *mut f32,
            );
            imdct(
                d,
                ch,
                (&raw mut gr[g as usize][ch as usize]) as *const granule,
                ((&raw mut xr[ch as usize]) as *mut f32) as *const f32,
                (&raw mut sub) as *mut [f32; 32],
            );
            synthesize(
                d,
                ch,
                ((&raw mut sub) as *mut [f32; 32]) as *const [f32; 32],
                18,
                pcm.wrapping_offset(((g * 576) * nch) as isize)
                    .wrapping_offset(ch as isize),
                nch,
            );
        }
    }
    crc_ok
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_decode(
    d: *mut ahmp3_decoder,
    data: *const u8,
    len: usize,
    eof: bool,
    pcm: *mut f32,
    samples: *mut i32,
    frame: *mut ahmp3_frame,
) -> usize {
    (*samples) = 0;
    if (*d).skip_pending != 0 {
        let n: usize = if (*d).skip_pending < len {
            (*d).skip_pending
        } else {
            len
        };
        ({
            let slot = &raw mut (*d).skip_pending;
            *slot = (*slot).wrapping_sub(n);
        });
        return n;
    }
    let mut pos: usize = 0usize;
    let mut h: ahmp3_header = std::mem::zeroed();
    let mut free_base: i32 = 0;
    {
        loop {
            if pos.wrapping_add(4usize) > len {
                /* No frame here. Keep the last bytes: a header may start there. */
                if eof {
                    return len;
                }
                return if len > 3usize {
                    len.wrapping_sub(3usize)
                } else {
                    0usize
                };
            }
            if !(*d).synced {
                let tag: usize = ahmp3_id3v2_size(data.wrapping_add(pos), len.wrapping_sub(pos));
                if tag != 0 {
                    if pos != 0 {
                        return pos;
                    }
                    if tag <= len {
                        return tag;
                    }
                    (*d).skip_pending = tag.wrapping_sub(len);
                    return len;
                }
            }
            if (((*data.wrapping_add(pos)) as i32) != 255)
                || (!ahmp3_read_header(data.wrapping_add(pos), (&raw mut h)))
            {
                pos = pos.wrapping_add(1);
                continue;
            }
            let trusted: bool = (*d).synced
                && same_stream(
                    (&raw mut h) as *const ahmp3_header,
                    (&raw mut (*d).last) as *const ahmp3_header,
                );
            if h.free_format != 0 {
                let found: i32 = free_frame(
                    d as *const ahmp3_decoder,
                    data.wrapping_add(pos),
                    len.wrapping_sub(pos),
                    eof,
                    trusted,
                    (&raw mut h),
                    (&raw mut free_base),
                );
                if found == 0 {
                    return pos;
                }

                /* wait for the frames that follow */
                if found < 0 {
                    pos = pos.wrapping_add(1);
                    continue;
                }
            }
            if pos.wrapping_add(h.frame_bytes as usize) > len {
                if !eof {
                    return pos;
                }

                /* wait for the whole frame */
                if !trusted {
                    pos = pos.wrapping_add(1);
                    continue;
                }
                return len;
            }

            /* a cut-off last frame */
            if (!trusted) && (h.free_format == 0) {
                /* A false sync is unlikely to be followed by a matching header. */
                let next: usize = pos.wrapping_add(h.frame_bytes as usize);
                if next.wrapping_add(4usize) <= len {
                    let mut n: ahmp3_header = std::mem::zeroed();
                    if (!ahmp3_read_header(data.wrapping_add(next), (&raw mut n)))
                        || (!same_stream(
                            (&raw mut h) as *const ahmp3_header,
                            (&raw mut n) as *const ahmp3_header,
                        ))
                    {
                        pos = pos.wrapping_add(1);
                        continue;
                    }
                } else {
                    if !eof {
                        return pos;
                    }
                }
            }
            break;
        }
    }
    let f: *const u8 = data.wrapping_add(pos);
    if (*d).synced
        && (!same_stream(
            (&raw mut h) as *const ahmp3_header,
            (&raw mut (*d).last) as *const ahmp3_header,
        ))
    {
        ahmp3_decoder_reset(d);
    }
    (*d).synced = true;
    (*d).last = h;
    (*d).free_base = free_base;
    if !frame.is_null() {
        ahmp3_fill_frame((&raw mut h) as *const ahmp3_header, frame);
    }
    if !(*d).started {
        (*d).started = true;
        let mut info: ahmp3_info = std::mem::zeroed();
        if (h.layer == 3)
            && read_info_frame(f, (&raw mut h) as *const ahmp3_header, (&raw mut info))
        {
            (*d).info = info;
            return pos.wrapping_add(h.frame_bytes as usize);
        }
    }
    let crc_ok: bool = (if h.layer == 3 {
        decode_frame(d, f, (&raw mut h) as *const ahmp3_header, pcm) as i32
    } else {
        decode_frame12(d, f, (&raw mut h) as *const ahmp3_header, pcm) as i32
    }) != 0;
    if !frame.is_null() {
        (*frame).crc_error = !crc_ok;
    }
    (*samples) = h.samples;
    pos.wrapping_add(h.frame_bytes as usize)
}
