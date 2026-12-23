use super::*;

/* ---- bit writer --------------------------------------------------------------- */
#[repr(C)]
#[derive(Copy, Clone)]
struct writer {
    p: *mut u8,
    cap: i32,
    /* bytes */
    bits: i32,
}

/* written so far */
unsafe fn put(w: *mut writer, v: u32, mut n: i32) {
    while ({
        let slot = &raw mut n;
        let prev = *slot;
        *slot = prev - 1;
        prev
    }) > 0
    {
        let byte: i32 = (*w).bits >> 3;
        if byte < (*w).cap {
            if ((*w).bits & 7) == 0 {
                (*(*w).p.wrapping_offset(byte as isize)) = 0u8;
            }
            if ((v >> n) & 1u32) != 0 {
                ({
                    let slot = &raw mut (*(*w).p.wrapping_offset(byte as isize));
                    *slot = ((*slot as i32) | (((128 >> ((*w).bits & 7)) as u8) as i32)) as u8;
                });
            }
        }
        (*w).bits += 1;
    }
}

/* ---- scale factors ------------------------------------------------------------ */

/* MPEG-2 scale factor lengths and table, as the decoder derives them. */
unsafe fn lsf_slen(sfc: i32, intensity_right: bool, slen: *mut i32, preflag: *mut i32) -> i32 {
    let mut sf: i32 = sfc;
    let mut table: i32 = 0;
    let mut n1: i32 = 0;
    let mut n2: i32 = 0;
    let mut n3: i32 = 0;
    (*preflag) = 0;
    if intensity_right {
        sf >>= 1;
        if sf < 180 {
            table = 3;
            n1 = 6;
            n2 = 6;
            n3 = 0;
        } else {
            if sf < 244 {
                sf -= 180;
                table = 4;
                n1 = 4;
                n2 = 4;
                n3 = 0;
            } else {
                sf -= 244;
                table = 5;
                n1 = 3;
                n2 = 0;
                n3 = 0;
            }
        }
    } else {
        if sf < 400 {
            table = 0;
            n1 = 5;
            n2 = 4;
            n3 = 4;
        } else {
            if sf < 500 {
                sf -= 400;
                table = 1;
                n1 = 5;
                n2 = 4;
                n3 = 0;
            } else {
                sf -= 500;
                table = 2;
                n1 = 3;
                n2 = 0;
                n3 = 0;
                (*preflag) = 1;
            }
        }
    }
    (*slen.add(3)) = if n3 != 0 { sf % n3 } else { 0 };
    if n3 != 0 {
        sf /= n3;
    }
    (*slen.add(2)) = if n2 != 0 { sf % n2 } else { 0 };
    if n2 != 0 {
        sf /= n2;
    }
    (*slen.add(1)) = sf % n1;
    (*slen) = sf / n1;
    table
}

unsafe fn kind_of(G: *const ahmp3_gr) -> i32 {
    if (*G).block_type == 2 {
        if (*G).mixed != 0 {
            2
        } else {
            1
        }
    } else {
        0
    }
}

static mpeg1_groups: [i32; 5] = [0, 6, 11, 16, 21];

/* Writes (w != NULL) or counts the scale factor bits. */
unsafe fn part2(
    w: *mut writer,
    G: *const ahmp3_gr,
    lsf: i32,
    intensity_right: bool,
    first: *const ahmp3_gr,
) -> i32 {
    let mut bits: i32 = 0;
    if lsf != 0 {
        let mut slen: [i32; 4] = [0; 4];
        let mut preflag: i32 = 0;
        let table: i32 = lsf_slen(
            (*G).scalefac_compress,
            intensity_right,
            (&raw mut slen) as *mut i32,
            (&raw mut preflag),
        );
        let mut j: i32 = 0;
        for k in 0..4 {
            {
                let mut i: i32 = 0;
                while i < (ahmp3_lsf_nsf[table as usize][kind_of(G) as usize][k as usize] as i32) {
                    if !w.is_null() {
                        put(w, (*G).sf[j as usize] as u32, slen[k as usize]);
                    }
                    j += 1;
                    bits += slen[k as usize];
                    i += 1;
                }
            }
        }
        return bits;
    }
    let slen1: i32 = ahmp3_slen[0][(*G).scalefac_compress as usize] as i32;
    let slen2: i32 = ahmp3_slen[1][(*G).scalefac_compress as usize] as i32;
    if (*G).block_type == 2 {
        let n1: i32 = if (*G).mixed != 0 { 17 } else { 18 };
        let mut j: i32 = 0;
        {
            let mut i: i32 = 0;
            while i < n1 {
                if !w.is_null() {
                    put(w, (*G).sf[j as usize] as u32, slen1);
                }
                bits += slen1;
                ({
                    i += 1;
                    {
                        let slot = &raw mut j;
                        let prev = *slot;
                        *slot = prev + 1;
                        prev
                    }
                });
            }
        }
        {
            let mut i: i32 = 0;
            while i < 18 {
                if !w.is_null() {
                    put(w, (*G).sf[j as usize] as u32, slen2);
                }
                bits += slen2;
                ({
                    i += 1;
                    {
                        let slot = &raw mut j;
                        let prev = *slot;
                        *slot = prev + 1;
                        prev
                    }
                });
            }
        }
        return bits;
    }
    if w.is_null() && first.is_null() {
        return (11 * slen1) + (10 * slen2);
    }
    for k in 0..4 {
        if (!first.is_null()) && (((*G).scfsi & (8 >> k)) != 0) {
            continue;
        }
        let slen: i32 = if k < 2 { slen1 } else { slen2 };
        {
            let mut i: i32 = mpeg1_groups[k as usize];
            while i < mpeg1_groups[(k + 1) as usize] {
                if !w.is_null() {
                    put(w, (*G).sf[i as usize] as u32, slen);
                }
                bits += slen;
                i += 1;
            }
        }
    }
    bits
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_part2_bits(
    G: *const ahmp3_gr,
    lsf: i32,
    intensity_right: bool,
    first: *const ahmp3_gr,
) -> i32 {
    part2(std::ptr::null_mut(), G, lsf, intensity_right, first)
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_sf_limit(G: *const ahmp3_gr, lsf: i32, n: i32) -> i32 {
    if lsf != 0 {
        /* Table 0 lengths: 4, 4, 3, 3 bits. */
        let mut at: i32 = 0;
        for k in 0..4 {
            at += ahmp3_lsf_nsf[0][kind_of(G) as usize][k as usize] as i32;
            if n < at {
                return if k < 2 { 15 } else { 7 };
            }
        }
        return 0;
    }
    if n < (*G).long_end {
        return if n < 11 { 15 } else { 7 };
    }
    let b: i32 = (*G).short_start + ((n - (*G).long_end) / 3);
    if b < 6 {
        15
    } else {
        7
    }
}

unsafe fn bits_for(mut v: i32) -> i32 {
    static small: [u8; 16] = [
        0u8, 1u8, 2u8, 2u8, 3u8, 3u8, 3u8, 3u8, 4u8, 4u8, 4u8, 4u8, 4u8, 4u8, 4u8, 4u8,
    ];
    if (v as u32) < 16u32 {
        return small[v as usize] as i32;
    }
    let mut n: i32 = 4;
    v >>= 4;
    while v != 0 {
        n += 1;
        v >>= 1;
    }
    n
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_choose_scalefac_compress(G: *mut ahmp3_gr, lsf: i32) -> bool {
    let count: i32 = (*G).long_end + ((13 - (*G).short_start) * 3);
    if lsf != 0 {
        let kind: i32 = kind_of(G as *const ahmp3_gr);
        let mut need: [i32; 4] = [0, 0, 0, 0];
        let mut j: i32 = 0;
        for k in 0..4 {
            {
                let mut i: i32 = 0;
                while i < (ahmp3_lsf_nsf[0][kind as usize][k as usize] as i32) {
                    let b: i32 = bits_for((*G).sf[j as usize] as i32);
                    if b > need[k as usize] {
                        need[k as usize] = b;
                    }
                    ({
                        i += 1;
                        {
                            let slot = &raw mut j;
                            let prev = *slot;
                            *slot = prev + 1;
                            prev
                        }
                    });
                }
            }
        }
        if (((need[0] > 4) || (need[1] > 4)) || (need[2] > 3)) || (need[3] > 3) {
            return false;
        }
        (*G).scalefac_compress = ((((need[0] * 5) + need[1]) << 4) + (need[2] << 2)) + need[3];
        (*G).preflag = 0;
        return true;
    }
    let mut need1: i32 = 0;
    let mut need2: i32 = 0;
    for n in 0..count {
        let b: i32 = bits_for((*G).sf[n as usize] as i32);
        let first_part: bool = (if n < (*G).long_end {
            (n < 11) as i32
        } else {
            (((*G).short_start + ((n - (*G).long_end) / 3)) < 6) as i32
        }) != 0;
        if first_part && (b > need1) {
            need1 = b;
        }
        if (!first_part) && (b > need2) {
            need2 = b;
        }
    }
    let mut best: i32 = -1;
    let mut best_bits: i32 = 1 << 30;
    for c in 0..16 {
        if ((ahmp3_slen[0][c as usize] as i32) < need1)
            || ((ahmp3_slen[1][c as usize] as i32) < need2)
        {
            continue;
        }
        let bits: i32 = if (*G).block_type == 2 {
            ((if (*G).mixed != 0 { 17 } else { 18 }) * (ahmp3_slen[0][c as usize] as i32))
                + (18 * (ahmp3_slen[1][c as usize] as i32))
        } else {
            (11 * (ahmp3_slen[0][c as usize] as i32)) + (10 * (ahmp3_slen[1][c as usize] as i32))
        };
        if bits < best_bits {
            best_bits = bits;
            best = c;
        }
    }
    if best < 0 {
        return false;
    }
    (*G).scalefac_compress = best;
    true
}

/* ---- Huffman ------------------------------------------------------------------- */
unsafe fn region1_start(G: *const ahmp3_gr, sr: i32) -> i32 {
    if (*G).window_switching != 0 {
        return if (*G).block_type == 2 {
            if sr == 8 {
                72
            } else {
                36
            }
        } else {
            ahmp3_sfb_long[sr as usize][8] as i32
        };
    }
    ahmp3_sfb_long[sr as usize][((*G).region0_count + 1) as usize] as i32
}

unsafe fn region2_start(G: *const ahmp3_gr, sr: i32) -> i32 {
    if (*G).window_switching != 0 {
        return 576;
    }
    let l: i32 = ((*G).region0_count + (*G).region1_count) + 2;
    ahmp3_sfb_long[sr as usize][(if l > 22 { 22 } else { l }) as usize] as i32
}

unsafe fn region_bounds(G: *const ahmp3_gr, sr: i32, b: *mut i32) {
    let big: i32 = (*G).big_values * 2;
    let r1: i32 = region1_start(G, sr);
    let r2: i32 = region2_start(G, sr);
    (*b) = if r1 < big { r1 } else { big };
    (*b.add(1)) = if r2 < big { r2 } else { big };
    if (*b.add(1)) < (*b) {
        (*b.add(1)) = *b;
    }
    (*b.add(2)) = big;
}

unsafe fn range_bits(ix: *const i32, t: i32, start: i32, end: i32) -> i32 {
    if t == 0 {
        for j in start..end {
            if (*ix.wrapping_offset(j as isize)) != 0 {
                return 1 << 24;
            }
        }
        return 0;
    }
    let h: *const ahmp3_huff = (&raw const ahmp3_huff_tables[t as usize]);
    if (*h).size == 0 {
        return 1 << 24;
    }
    let lens: *const u8 = (*h).lens;
    let sz: i32 = (*h).size as i32;
    let lb: i32 = (*h).linbits as i32;
    let mut bits: i32 = 0;
    if lb == 0 {
        {
            let mut j: i32 = start;
            while j < end {
                let mut x: i32 = *ix.wrapping_offset(j as isize);
                if x < 0 {
                    x = -x;
                }
                let mut y: i32 = *ix.wrapping_offset((j + 1) as isize);
                if y < 0 {
                    y = -y;
                }
                if (x >= sz) || (y >= sz) {
                    return 1 << 24;
                }
                bits += (((x != 0) as i32) + ((y != 0) as i32))
                    + ((*lens.wrapping_offset(((x * sz) + y) as isize)) as i32);
                j += 2;
            }
        }
    } else {
        let lim: i32 = 15 + (1 << lb);
        {
            let mut j: i32 = start;
            while j < end {
                let mut x: i32 = *ix.wrapping_offset(j as isize);
                if x < 0 {
                    x = -x;
                }
                let mut y: i32 = *ix.wrapping_offset((j + 1) as isize);
                if y < 0 {
                    y = -y;
                }
                bits += ((x != 0) as i32) + ((y != 0) as i32);
                if x >= 15 {
                    if x >= lim {
                        return 1 << 24;
                    }
                    bits += lb;
                    x = 15;
                }
                if y >= 15 {
                    if y >= lim {
                        return 1 << 24;
                    }
                    bits += lb;
                    y = 15;
                }
                bits += (*lens.wrapping_offset(((x << 4) + y) as isize)) as i32;
                j += 2;
            }
        }
    }
    bits
}

/* The cheapest table for lines [start, end), scoring all candidate tables
in a single pass over the values. */
unsafe fn choose_table(ix: *const i32, start: i32, end: i32, bits: *mut i32) -> i32 {
    if start >= end {
        (*bits) = 0;
        return 0;
    }
    let mut max: i32 = 0;
    for j in start..end {
        let mut v: i32 = *ix.wrapping_offset(j as isize);
        if v < 0 {
            v = -v;
        }
        if v > max {
            max = v;
        }
    }
    if max == 0 {
        (*bits) = 0;
        return 0;
    }

    /* Non-escape classes: {1}, {2,3}, {5,6}, {7,8,9}, {10,11,12}, {13,15}. */
    if max == 1 {
        let l1: *const u8 = ahmp3_huff_tables[1].lens;
        let mut b1: i32 = 0;
        {
            let mut j: i32 = start;
            while j < end {
                let x: i32 = ((*ix.wrapping_offset(j as isize)) != 0) as i32;
                let y: i32 = ((*ix.wrapping_offset((j + 1) as isize)) != 0) as i32;
                b1 += (x + y) + ((*l1.wrapping_offset(((x << 1) + y) as isize)) as i32);
                j += 2;
            }
        }
        (*bits) = b1;
        return 1;
    }
    if max <= 3 {
        let t0: i32 = if max == 2 { 2 } else { 5 };
        let t1: i32 = if max == 2 { 3 } else { 6 };
        let sz: i32 = ahmp3_huff_tables[t0 as usize].size as i32;
        let l0: *const u8 = ahmp3_huff_tables[t0 as usize].lens;
        let l1: *const u8 = ahmp3_huff_tables[t1 as usize].lens;
        let mut b0: i32 = 0;
        let mut b1: i32 = 0;
        let mut signs: i32 = 0;
        {
            let mut j: i32 = start;
            while j < end {
                let mut x: i32 = *ix.wrapping_offset(j as isize);
                if x < 0 {
                    x = -x;
                }
                let mut y: i32 = *ix.wrapping_offset((j + 1) as isize);
                if y < 0 {
                    y = -y;
                }
                signs += ((x != 0) as i32) + ((y != 0) as i32);
                let idx: i32 = (x * sz) + y;
                b0 += (*l0.wrapping_offset(idx as isize)) as i32;
                b1 += (*l1.wrapping_offset(idx as isize)) as i32;
                j += 2;
            }
        }
        if b0 <= b1 {
            (*bits) = b0 + signs;
            return t0;
        }
        (*bits) = b1 + signs;
        return t1;
    }
    if max <= 7 {
        let t0: i32 = if max <= 5 { 7 } else { 10 };
        let sz: i32 = ahmp3_huff_tables[t0 as usize].size as i32;
        let l0: *const u8 = ahmp3_huff_tables[t0 as usize].lens;
        let l1: *const u8 = ahmp3_huff_tables[(t0 + 1) as usize].lens;
        let l2: *const u8 = ahmp3_huff_tables[(t0 + 2) as usize].lens;
        let mut b0: i32 = 0;
        let mut b1: i32 = 0;
        let mut b2: i32 = 0;
        let mut signs: i32 = 0;
        {
            let mut j: i32 = start;
            while j < end {
                let mut x: i32 = *ix.wrapping_offset(j as isize);
                if x < 0 {
                    x = -x;
                }
                let mut y: i32 = *ix.wrapping_offset((j + 1) as isize);
                if y < 0 {
                    y = -y;
                }
                signs += ((x != 0) as i32) + ((y != 0) as i32);
                let idx: i32 = (x * sz) + y;
                b0 += (*l0.wrapping_offset(idx as isize)) as i32;
                b1 += (*l1.wrapping_offset(idx as isize)) as i32;
                b2 += (*l2.wrapping_offset(idx as isize)) as i32;
                j += 2;
            }
        }
        let mut best: i32 = t0;
        let mut bb: i32 = b0;
        if b1 < bb {
            bb = b1;
            best = t0 + 1;
        }
        if b2 < bb {
            bb = b2;
            best = t0 + 2;
        }
        (*bits) = bb + signs;
        return best;
    }
    if max < 15 {
        let l0: *const u8 = ahmp3_huff_tables[13].lens;
        let l1: *const u8 = ahmp3_huff_tables[15].lens;
        let mut b0: i32 = 0;
        let mut b1: i32 = 0;
        let mut signs: i32 = 0;
        {
            let mut j: i32 = start;
            while j < end {
                let mut x: i32 = *ix.wrapping_offset(j as isize);
                if x < 0 {
                    x = -x;
                }
                let mut y: i32 = *ix.wrapping_offset((j + 1) as isize);
                if y < 0 {
                    y = -y;
                }
                signs += ((x != 0) as i32) + ((y != 0) as i32);
                let idx: i32 = (x << 4) + y;
                b0 += (*l0.wrapping_offset(idx as isize)) as i32;
                b1 += (*l1.wrapping_offset(idx as isize)) as i32;
                j += 2;
            }
        }
        if b0 <= b1 {
            (*bits) = b0 + signs;
            return 13;
        }
        (*bits) = b1 + signs;
        return 15;
    }

    /* max >= 15: compare the cheapest linbits table from 16..23 and 24..31
    (plus 13 and 15 when max == 15) in one pass. */
    let mut ta: i32 = -1;
    let mut tb: i32 = -1;
    for t in 16..24 {
        if (max - 15) < (1 << (ahmp3_huff_tables[t as usize].linbits as i32)) {
            ta = t;
            break;
        }
    }
    for t in 24..32 {
        if (max - 15) < (1 << (ahmp3_huff_tables[t as usize].linbits as i32)) {
            tb = t;
            break;
        }
    }
    if (ta < 0) && (tb < 0) {
        (*bits) = 1 << 24;
        return -1;
    }
    let la: *const u8 = if ta >= 0 {
        ahmp3_huff_tables[ta as usize].lens
    } else {
        std::ptr::null()
    };
    let lb: *const u8 = if tb >= 0 {
        ahmp3_huff_tables[tb as usize].lens
    } else {
        std::ptr::null()
    };
    let lba: i32 = if ta >= 0 {
        ahmp3_huff_tables[ta as usize].linbits as i32
    } else {
        0
    };
    let lbb: i32 = if tb >= 0 {
        ahmp3_huff_tables[tb as usize].linbits as i32
    } else {
        0
    };
    let mut ba: i32 = 0;
    let mut bb: i32 = 0;
    let mut signs: i32 = 0;
    let mut esc: i32 = 0;
    let mut b13: i32 = 0;
    let mut b15: i32 = 0;
    let l13: *const u8 = if max == 15 {
        ahmp3_huff_tables[13].lens
    } else {
        std::ptr::null()
    };
    let l15: *const u8 = if max == 15 {
        ahmp3_huff_tables[15].lens
    } else {
        std::ptr::null()
    };
    {
        let mut j: i32 = start;
        while j < end {
            let mut x: i32 = *ix.wrapping_offset(j as isize);
            if x < 0 {
                x = -x;
            }
            let mut y: i32 = *ix.wrapping_offset((j + 1) as isize);
            if y < 0 {
                y = -y;
            }
            signs += ((x != 0) as i32) + ((y != 0) as i32);
            if x >= 15 {
                esc += 1;
                x = 15;
            }
            if y >= 15 {
                esc += 1;
                y = 15;
            }
            let idx: i32 = (x << 4) + y;
            if !la.is_null() {
                ba += (*la.wrapping_offset(idx as isize)) as i32;
            }
            if !lb.is_null() {
                bb += (*lb.wrapping_offset(idx as isize)) as i32;
            }
            if !l13.is_null() {
                b13 += (*l13.wrapping_offset(idx as isize)) as i32;
                b15 += (*l15.wrapping_offset(idx as isize)) as i32;
            }
            j += 2;
        }
    }
    let mut best: i32 = -1;
    let mut best_bits: i32 = 1 << 24;
    if !l13.is_null() {
        if (b13 + signs) < best_bits {
            best_bits = b13 + signs;
            best = 13;
        }
        if (b15 + signs) < best_bits {
            best_bits = b15 + signs;
            best = 15;
        }
    }
    if !la.is_null() {
        let tot: i32 = (ba + signs) + (esc * lba);
        if tot < best_bits {
            best_bits = tot;
            best = ta;
        }
    }
    if !lb.is_null() {
        let tot: i32 = (bb + signs) + (esc * lbb);
        if tot < best_bits {
            best_bits = tot;
            best = tb;
        }
    }
    (*bits) = best_bits;
    best
}

unsafe fn count1_bits(ix: *const i32, start: i32, end: i32, table: i32) -> i32 {
    let mut bits: i32 = 0;
    if table != 0 {
        {
            let mut j: i32 = start;
            while j < end {
                bits += (((4 + (((*ix.wrapping_offset(j as isize)) != 0) as i32))
                    + (((*ix.wrapping_offset((j + 1) as isize)) != 0) as i32))
                    + (((*ix.wrapping_offset((j + 2) as isize)) != 0) as i32))
                    + (((*ix.wrapping_offset((j + 3) as isize)) != 0) as i32);
                j += 4;
            }
        }
        return bits;
    }
    {
        let mut j: i32 = start;
        while j < end {
            let s0: i32 = ((*ix.wrapping_offset(j as isize)) != 0) as i32;
            let s1: i32 = ((*ix.wrapping_offset((j + 1) as isize)) != 0) as i32;
            let s2: i32 = ((*ix.wrapping_offset((j + 2) as isize)) != 0) as i32;
            let s3: i32 = ((*ix.wrapping_offset((j + 3) as isize)) != 0) as i32;
            let idx: i32 = (((s0 << 3) | (s1 << 2)) | (s2 << 1)) | s3;
            bits += (((s0 + s1) + s2) + s3) + (ahmp3_count1_lens[0][idx as usize] as i32);
            j += 4;
        }
    }
    bits
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_huffman_bits(G: *const ahmp3_gr, sr: i32) -> i32 {
    let mut b: [i32; 3] = [0; 3];
    let mut start: i32 = 0;
    let mut bits: i32 = 0;
    region_bounds(G, sr, (&raw mut b) as *mut i32);
    for r in 0..3 {
        bits += range_bits(
            (&raw const (*G).ix) as *const i32,
            (*G).table[r as usize],
            start,
            b[r as usize],
        );
        start = b[r as usize];
    }
    bits + count1_bits(
        (&raw const (*G).ix) as *const i32,
        (*G).big_values * 2,
        (*G).count1_end,
        (*G).count1_table,
    )
}

static subdivision: [[u8; 2]; 23] = [
    [0u8, 0u8],
    [0u8, 0u8],
    [0u8, 0u8],
    [0u8, 0u8],
    [0u8, 0u8],
    [0u8, 1u8],
    [1u8, 1u8],
    [1u8, 1u8],
    [1u8, 2u8],
    [2u8, 2u8],
    [2u8, 3u8],
    [2u8, 3u8],
    [3u8, 4u8],
    [3u8, 4u8],
    [3u8, 4u8],
    [4u8, 5u8],
    [4u8, 5u8],
    [4u8, 6u8],
    [5u8, 6u8],
    [5u8, 6u8],
    [5u8, 7u8],
    [6u8, 7u8],
    [6u8, 7u8],
];
#[no_mangle]
pub unsafe extern "C" fn ahmp3_huffman_choose(G: *mut ahmp3_gr, sr: i32, best_split: bool) -> i32 {
    let ix: *const i32 = ((&raw mut (*G).ix) as *mut i32) as *const i32;
    let mut end: i32 = 576;
    while ((end > 0) && ((*ix.wrapping_offset((end - 1) as isize)) == 0))
        && ((*ix.wrapping_offset((end - 2) as isize)) == 0)
    {
        end -= 2;
    }
    let mut c1: i32 = end;
    while c1 >= 4 {
        if ((((((*ix.wrapping_offset((c1 - 1) as isize)) + 1) as u32) > 2u32)
            || ((((*ix.wrapping_offset((c1 - 2) as isize)) + 1) as u32) > 2u32))
            || ((((*ix.wrapping_offset((c1 - 3) as isize)) + 1) as u32) > 2u32))
            || ((((*ix.wrapping_offset((c1 - 4) as isize)) + 1) as u32) > 2u32)
        {
            break;
        }
        c1 -= 4;
    }
    (*G).big_values = c1 / 2;
    (*G).count1_end = end;
    let a: i32 = count1_bits(ix, c1, end, 0);
    let b: i32 = count1_bits(ix, c1, end, 1);
    (*G).count1_table = (b < a) as i32;
    let bits: i32 = if b < a { b } else { a };
    (*G).table[0] = {
        let slot = &raw mut (*G).table[1];
        *slot = {
            let slot = &raw mut (*G).table[2];
            *slot = 0;
            *slot
        };
        *slot
    };
    if (*G).window_switching != 0 {
        let mut bound: [i32; 3] = [0; 3];
        let mut t0: i32 = 0;
        let mut t1: i32 = 0;
        (*G).region0_count = {
            let slot = &raw mut (*G).region1_count;
            *slot = 0;
            *slot
        };
        region_bounds(G as *const ahmp3_gr, sr, (&raw mut bound) as *mut i32);
        (*G).table[0] = choose_table(ix, 0, bound[0], (&raw mut t0));
        (*G).table[1] = choose_table(ix, bound[0], bound[2], (&raw mut t1));
        return (bits + t0) + t1;
    }

    /* The usual split for this many bands; the neighborhood search below
    checks nearby splits to see if any save bits. */
    let big: i32 = c1;
    let mut bands: i32 = 0;
    while (bands < 22) && ((ahmp3_sfb_long[sr as usize][bands as usize] as i32) < big) {
        bands += 1;
    }
    let def_r0: i32 = subdivision[bands as usize][0] as i32;
    let def_r1: i32 = subdivision[bands as usize][1] as i32;
    (*G).region0_count = def_r0;
    (*G).region1_count = def_r1;
    let mut bound: [i32; 3] = [0; 3];
    let mut start: i32 = 0;
    let mut sum: i32 = 0;
    region_bounds(G as *const ahmp3_gr, sr, (&raw mut bound) as *mut i32);
    for r in 0..3 {
        let mut rb: i32 = 0;
        (*G).table[r as usize] = choose_table(ix, start, bound[r as usize], (&raw mut rb));
        sum += rb;
        start = bound[r as usize];
    }
    if !best_split {
        return bits + sum;
    }
    let mut best: i32 = sum;
    let mut best_r0: i32 = def_r0;
    let mut best_r1: i32 = def_r1;
    let mut best_t: [i32; 3] = [(*G).table[0], (*G).table[1], (*G).table[2]];
    let r0_lo: i32 = if def_r0 > 2 { def_r0 - 2 } else { 0 };
    let r0_hi: i32 = if (def_r0 + 2) < 15 { def_r0 + 2 } else { 15 };
    let r1_lo: i32 = if def_r1 > 2 { def_r1 - 2 } else { 0 };
    let r1_hi: i32 = if (def_r1 + 2) < 7 { def_r1 + 2 } else { 7 };
    {
        let mut r0: i32 = r0_lo;
        while r0 <= r0_hi {
            {
                let mut r1: i32 = r1_lo;
                while r1 <= r1_hi {
                    if (r0 == def_r0) && (r1 == def_r1) {
                        r1 += 1;
                        continue;
                    }
                    (*G).region0_count = r0;
                    (*G).region1_count = r1;
                    let mut tb: [i32; 3] = [0; 3];
                    let mut from: i32 = 0;
                    let mut total: i32 = 0;
                    let mut t: [i32; 3] = [0; 3];
                    region_bounds(G as *const ahmp3_gr, sr, (&raw mut tb) as *mut i32);
                    {
                        let mut r: i32 = 0;
                        while (r < 3) && (total < best) {
                            let mut rb: i32 = 0;
                            t[r as usize] = choose_table(ix, from, tb[r as usize], (&raw mut rb));
                            total += rb;
                            from = tb[r as usize];
                            r += 1;
                        }
                    }
                    if total < best {
                        best = total;
                        best_r0 = r0;
                        best_r1 = r1;
                        memcpy(
                            ((&raw mut best_t) as *mut i32) as *mut c_void,
                            ((&raw mut t) as *mut i32) as *const c_void,
                            size_of::<[i32; 3]>(),
                        );
                    }
                    if (ahmp3_sfb_long[sr as usize][(if ((r0 + r1) + 2) > 22 {
                        22
                    } else {
                        (r0 + r1) + 2
                    }) as usize] as i32)
                        >= big
                    {
                        break;
                    }
                    r1 += 1;
                }
            }
            if (ahmp3_sfb_long[sr as usize][(r0 + 1) as usize] as i32) >= big {
                break;
            }
            r0 += 1;
        }
    }
    (*G).region0_count = best_r0;
    (*G).region1_count = best_r1;
    memcpy(
        ((&raw mut (*G).table) as *mut i32) as *mut c_void,
        ((&raw mut best_t) as *mut i32) as *const c_void,
        size_of::<[i32; 3]>(),
    );
    bits + best
}

unsafe fn write_huffman(w: *mut writer, G: *const ahmp3_gr, sr: i32) {
    let mut b: [i32; 3] = [0; 3];
    let mut start: i32 = 0;
    region_bounds(G, sr, (&raw mut b) as *mut i32);
    for r in 0..3 {
        let h: *const ahmp3_huff = (&raw const ahmp3_huff_tables[(*G).table[r as usize] as usize]);
        {
            let mut j: i32 = start;
            while (j < b[r as usize]) && (((*h).size as i32) != 0) {
                let x: i32 = if (*G).ix[j as usize] < 0 {
                    -(*G).ix[j as usize]
                } else {
                    (*G).ix[j as usize]
                };
                let y: i32 = if (*G).ix[(j + 1) as usize] < 0 {
                    -(*G).ix[(j + 1) as usize]
                } else {
                    (*G).ix[(j + 1) as usize]
                };
                let mut xi: i32 = if x > 15 { 15 } else { x };
                let mut yi: i32 = if y > 15 { 15 } else { y };
                if (*h).linbits == 0 {
                    xi = x;
                    yi = y;
                }
                put(
                    w,
                    (*(*h)
                        .codes
                        .wrapping_offset(((xi * ((*h).size as i32)) + yi) as isize))
                        as u32,
                    (*(*h)
                        .lens
                        .wrapping_offset(((xi * ((*h).size as i32)) + yi) as isize))
                        as i32,
                );
                if (((*h).linbits as i32) != 0) && (x >= 15) {
                    put(w, (x - 15) as u32, (*h).linbits as i32);
                }
                if x != 0 {
                    put(w, (((*G).ix[j as usize] < 0) as i32) as u32, 1);
                }
                if (((*h).linbits as i32) != 0) && (y >= 15) {
                    put(w, (y - 15) as u32, (*h).linbits as i32);
                }
                if y != 0 {
                    put(w, (((*G).ix[(j + 1) as usize] < 0) as i32) as u32, 1);
                }
                j += 2;
            }
        }
        start = b[r as usize];
    }
    {
        let mut j: i32 = (*G).big_values * 2;
        while j < (*G).count1_end {
            let mut idx: i32 = 0;
            for i in 0..4 {
                if (*G).ix[(j + i) as usize] != 0 {
                    idx |= 8 >> i;
                }
            }
            if (*G).count1_table != 0 {
                put(w, (15 - idx) as u32, 4);
            } else {
                put(
                    w,
                    ahmp3_count1_codes[0][idx as usize] as u32,
                    ahmp3_count1_lens[0][idx as usize] as i32,
                );
            }
            for i in 0..4 {
                if (*G).ix[(j + i) as usize] != 0 {
                    put(w, (((*G).ix[(j + i) as usize] < 0) as i32) as u32, 1);
                }
            }
            j += 4;
        }
    }
}

/* ---- frames --------------------------------------------------------------------- */
#[no_mangle]
pub unsafe extern "C" fn ahmp3_intensity_right(f: *const ahmp3_fr, ch: i32) -> bool {
    ((((*f).lsf != 0) && (ch == 1)) && ((*f).mode == 1)) && (((*f).mode_ext & 1) != 0)
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_write_header(f: *const ahmp3_fr, out: *mut u8) -> i32 {
    let version: i32 = if (*f).lsf != 0 {
        if (*f).sr_index >= 6 {
            0
        } else {
            2
        }
    } else {
        3
    };
    let mut w: writer = writer {
        p: out,
        cap: 40,
        bits: 0,
    };
    put((&raw mut w), 2047u32, 11);
    put((&raw mut w), version as u32, 2);
    put((&raw mut w), 1u32, 2);

    /* Layer III */
    put((&raw mut w), (if (*f).crc != 0 { 0 } else { 1 }) as u32, 1);
    put((&raw mut w), (*f).bitrate_index as u32, 4);
    put((&raw mut w), ((*f).sr_index % 3) as u32, 2);
    put((&raw mut w), (*f).padding as u32, 1);
    put((&raw mut w), 0u32, 1);
    put((&raw mut w), (*f).mode as u32, 2);
    put((&raw mut w), (*f).mode_ext as u32, 2);
    put((&raw mut w), 0u32, 1);

    /* copyright */
    put((&raw mut w), 1u32, 1);

    /* original */
    put((&raw mut w), 0u32, 2);

    /* emphasis */
    if (*f).crc != 0 {
        put((&raw mut w), 0u32, 16);
    }

    /* filled in below */
    let nch: i32 = (*f).channels;
    if (*f).lsf != 0 {
        put((&raw mut w), (*f).main_data_begin as u32, 8);
        put((&raw mut w), 0u32, if nch == 1 { 1 } else { 2 });
    } else {
        put((&raw mut w), (*f).main_data_begin as u32, 9);
        put((&raw mut w), 0u32, if nch == 1 { 5 } else { 3 });
        for ch in 0..nch {
            put((&raw mut w), (*f).gr[1][ch as usize].scfsi as u32, 4);
        }
    }
    {
        let mut g: i32 = 0;
        while g < (*f).granules {
            for ch in 0..nch {
                let G: *const ahmp3_gr = (&raw const (*f).gr[g as usize][ch as usize]);
                put((&raw mut w), (*G).part23 as u32, 12);
                put((&raw mut w), (*G).big_values as u32, 9);
                put((&raw mut w), (*G).global_gain as u32, 8);
                put(
                    (&raw mut w),
                    (*G).scalefac_compress as u32,
                    if (*f).lsf != 0 { 9 } else { 4 },
                );
                put((&raw mut w), (*G).window_switching as u32, 1);
                if (*G).window_switching != 0 {
                    put((&raw mut w), (*G).block_type as u32, 2);
                    put((&raw mut w), (*G).mixed as u32, 1);
                    for i in 0..2 {
                        put((&raw mut w), (*G).table[i as usize] as u32, 5);
                    }
                    for i in 0..3 {
                        put((&raw mut w), (*G).subblock_gain[i as usize] as u32, 3);
                    }
                } else {
                    for i in 0..3 {
                        put((&raw mut w), (*G).table[i as usize] as u32, 5);
                    }
                    put((&raw mut w), (*G).region0_count as u32, 4);
                    put((&raw mut w), (*G).region1_count as u32, 3);
                }
                if (*f).lsf == 0 {
                    put((&raw mut w), (*G).preflag as u32, 1);
                }
                put((&raw mut w), (*G).scalefac_scale as u32, 1);
                put((&raw mut w), (*G).count1_table as u32, 1);
            }
            g += 1;
        }
    }
    if (*f).crc != 0 {
        let mut crc: u32 = ahmp3_crc16(65535u32, out.wrapping_add(2) as *const u8, 16usize);
        crc = ahmp3_crc16(
            crc,
            out.wrapping_add(6) as *const u8,
            (w.bits as usize).wrapping_sub(48usize),
        );
        (*out.add(4)) = (crc >> 8) as u8;
        (*out.add(5)) = crc as u8;
    }
    w.bits / 8
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_write_main(f: *const ahmp3_fr, out: *mut u8, cap: i32) -> i32 {
    let mut w: writer = writer {
        p: out,
        cap,
        bits: 0,
    };
    {
        let mut g: i32 = 0;
        while g < (*f).granules {
            {
                let mut ch: i32 = 0;
                while ch < (*f).channels {
                    let G: *const ahmp3_gr = (&raw const (*f).gr[g as usize][ch as usize]);
                    let start: i32 = w.bits;
                    part2(
                        (&raw mut w),
                        G,
                        (*f).lsf,
                        ahmp3_intensity_right(f, ch),
                        if ((*f).lsf == 0) && (g != 0) {
                            (&raw const (*f).gr[0][ch as usize])
                        } else {
                            std::ptr::null()
                        },
                    );
                    write_huffman((&raw mut w), G, (*f).sr_index);

                    /* Pad to the declared length (only a test frame declares more). */
                    while (w.bits - start) < (*G).part23 {
                        put((&raw mut w), 0u32, 1);
                    }
                    ch += 1;
                }
            }
            g += 1;
        }
    }
    w.bits
}
