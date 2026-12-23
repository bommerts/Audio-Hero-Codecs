use super::*;

/* FLAC decoder, following RFC 9639. Samples are worked out in 64-bit numbers
so that the 33-bit side channel of a 32-bit stereo file needs no special
path. */
const ST_MARKER: i32 = 0;
const ST_META: i32 = 1;
const ST_FRAMES: i32 = 2;
const ST_ERROR: i32 = 3;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahflac_decoder {
    state: i32,
    error: *const std::ffi::c_char,
    format: ahflac_format,
    have_info: bool,
    last_meta: bool,
    skip_pending: u64,
    chan: [*mut i64; 8],
    /* the frame in hand, one run per channel */
    chan_cap: i32,
    block_len: i32,
    block_pos: i32,
    /* its samples, and how many were given out */
    block_start: u64,
    /* where its first sample lies in the file */
    fixed_block: i32,
    /* samples per frame of a stream whose frames are all one size */
    crc8: [u8; 256],
    crc16: [u16; 256],
}

/* ---- bits -------------------------------------------------------------------- */
#[repr(C)]
#[derive(Copy, Clone)]
struct reader {
    p: *const u8,
    len: usize,
    pos: usize,
    /* pos may run past len; zeros are read there */
    cache: u64,
    /* next bits at the top */
    bits: i32,
}

/* bits in the cache */
unsafe fn refill(b: *mut reader) {
    while (*b).bits <= 56 {
        let byte: u64 = (if (*b).pos < (*b).len {
            (*(*b).p.wrapping_add((*b).pos)) as i32
        } else {
            0
        }) as u64;
        (*b).pos = (*b).pos.wrapping_add(1);
        ({
            let slot = &raw mut (*b).cache;
            *slot |= byte << (56 - (*b).bits);
        });
        (*b).bits += 8;
    }
}

/* True once more bits have been read than there are. */
unsafe fn over(b: *const reader) -> bool {
    (*b).pos
        .wrapping_mul(8usize)
        .wrapping_sub((*b).bits as usize)
        > (*b).len.wrapping_mul(8usize)
}

unsafe fn get(b: *mut reader, n: i32) -> u32
/* n = 0..32 */
{
    if n == 0 {
        return 0u32;
    }
    if (*b).bits < n {
        refill(b);
    }
    let v: u32 = ((*b).cache >> (64 - n)) as u32;
    ({
        let slot = &raw mut (*b).cache;
        *slot <<= n;
    });
    (*b).bits -= n;
    v
}

unsafe fn get_signed(b: *mut reader, n: i32) -> i64
/* n = 1..33 */
{
    let mut v: u64 = 0;
    if n > 32 {
        v = (get(b, n - 32) as u64) << 32;
        v |= get(b, 32) as u64;
    } else {
        v = get(b, n) as u64;
    }
    let sign: u64 = 1u64 << (n - 1);
    ((v ^ sign) as i64) - (sign as i64)
}

/* Counts 0 bits up to the next 1 bit, which it also takes. */
unsafe fn unary(b: *mut reader) -> u32 {
    let mut q: u32 = 0u32;
    {
        loop {
            if (*b).bits == 0 {
                refill(b);
            }
            if (*b).cache == 0u64 {
                q = q.wrapping_add((*b).bits as u32);
                (*b).bits = 0;
                if (*b).pos > (*b).len.wrapping_add(8usize) {
                    return q;
                }

                /* past the end: stop counting */
                continue;
            }
            let mut z: i32 = 0;
            let mut c: u64 = (*b).cache;
            if (c >> 32) == 0 {
                z += 32;
                c <<= 32;
            }
            if (c >> 48) == 0 {
                z += 16;
                c <<= 16;
            }
            if (c >> 56) == 0 {
                z += 8;
                c <<= 8;
            }
            if (c >> 60) == 0 {
                z += 4;
                c <<= 4;
            }
            if (c >> 62) == 0 {
                z += 2;
                c <<= 2;
            }
            if (c >> 63) == 0 {
                z += 1;
            }
            (*b).cache = ((*b).cache << z) << 1;
            (*b).bits -= z + 1;
            return q.wrapping_add(z as u32);
        }
    }
}

/* ---- setup -------------------------------------------------------------------- */
#[no_mangle]
pub unsafe extern "C" fn ahflac_decoder_new() -> *mut ahflac_decoder {
    let d: *mut ahflac_decoder = calloc(1usize, size_of::<ahflac_decoder>()) as *mut ahflac_decoder;
    if d.is_null() {
        return std::ptr::null_mut();
    }
    for i in 0..256 {
        let mut c8: u8 = i as u8;
        let mut c16: u16 = (i << 8) as u16;
        for _ in 0..8 {
            c8 = (if ((c8 as i32) & 128) != 0 {
                ((c8 as i32) << 1) ^ 7
            } else {
                (c8 as i32) << 1
            }) as u8;
            c16 = (if ((c16 as i32) & 32768) != 0 {
                ((c16 as i32) << 1) ^ 32773
            } else {
                (c16 as i32) << 1
            }) as u16;
        }
        (*d).crc8[i as usize] = c8;
        (*d).crc16[i as usize] = c16;
    }
    d
}

#[no_mangle]
pub unsafe extern "C" fn ahflac_decoder_free(d: *mut ahflac_decoder) {
    if d.is_null() {
        return;
    }
    for ch in 0..8 {
        free((*d).chan[ch as usize] as *mut c_void);
    }
    free(d as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahflac_decoder_position(d: *const ahflac_decoder) -> u64 {
    (*d).block_start.wrapping_add((*d).block_pos as u64)
}

#[no_mangle]
pub unsafe extern "C" fn ahflac_decoder_reset(d: *mut ahflac_decoder) {
    ({
        let slot = &raw mut (*d).block_start;
        *slot = (*slot).wrapping_add((*d).block_len as u64);
    });
    (*d).block_len = {
        let slot = &raw mut (*d).block_pos;
        *slot = 0;
        *slot
    };
    if (*d).state == ST_FRAMES {
        (*d).skip_pending = 0u64;
    }
}

#[no_mangle]
pub unsafe extern "C" fn ahflac_decoder_error(d: *const ahflac_decoder) -> *const std::ffi::c_char {
    (*d).error
}

unsafe fn fail(d: *mut ahflac_decoder, why: *const std::ffi::c_char) {
    (*d).state = ST_ERROR;
    (*d).error = why;
}

#[no_mangle]
pub unsafe extern "C" fn ahflac_to_float(
    input: *const i32,
    out: *mut f32,
    count: usize,
    bits: i32,
) {
    let mut scale: f32 = 1f32;
    for _ in 1..bits {
        scale *= 0.5f32;
    }
    for i in 0usize..count {
        (*out.wrapping_add(i)) = ((*input.wrapping_add(i)) as f32) * scale;
    }
}

/* ---- subframes ---------------------------------------------------------------- */

/* Keeps a sample within 33 bits, so that damaged data cannot overflow the
64-bit sums. Real samples always fit. */
unsafe fn wrap(v: i64) -> i64 {
    (((v as u64) << 31) as i64) >> 31
}

unsafe fn residual(b: *mut reader, s: *mut i64, n: i32, order: i32) -> bool {
    let method: u32 = get(b, 2);
    if method > 1u32 {
        return false;
    }
    let param_bits: i32 = if method != 0 { 5 } else { 4 };
    let escape: u32 = (if method != 0 { 31 } else { 15 }) as u32;
    let part_order: i32 = get(b, 4) as i32;
    let per: i32 = n >> part_order;
    if ((per << part_order) != n) || (per < order) {
        return false;
    }
    let mut i: i32 = order;
    {
        let mut p: i32 = 0;
        while p < (1 << part_order) {
            let count: i32 = per - (if p != 0 { 0 } else { order });
            let k: u32 = get(b, param_bits);
            if k == escape {
                let raw: i32 = get(b, 5) as i32;
                for _ in 0..count {
                    (*s.wrapping_offset(
                        ({
                            let slot = &raw mut i;
                            let prev = *slot;
                            *slot = prev + 1;
                            prev
                        }) as isize,
                    )) = if raw != 0 { get_signed(b, raw) } else { 0i64 };
                }
            } else {
                for _ in 0..count {
                    let mut u: u32 = unary(b) << k;
                    u |= get(b, k as i32);
                    (*s.wrapping_offset(
                        ({
                            let slot = &raw mut i;
                            let prev = *slot;
                            *slot = prev + 1;
                            prev
                        }) as isize,
                    )) = (((u >> 1) ^ 0u32.wrapping_sub(u & 1u32)) as i32) as i64;
                }
            }
            if over(b as *const reader) {
                return true;
            }
            p += 1;
        }
    }

    /* the caller sees the overrun */
    true
}

/* One channel of one frame: n samples of the given width. */
unsafe fn subframe(b: *mut reader, s: *mut i64, n: i32, mut bps: i32) -> bool {
    if get(b, 1) != 0 {
        return false;
    }
    let kind_: i32 = get(b, 6) as i32;
    let mut wasted: i32 = 0;
    if get(b, 1) != 0 {
        wasted = (unary(b) as i32) + 1;
        if wasted >= bps {
            return false;
        }
        bps -= wasted;
    }
    if kind_ == 0 {
        /* one value for the whole block */
        let v: i64 = get_signed(b, bps);
        for i in 0..n {
            (*s.wrapping_offset(i as isize)) = v;
        }
    } else {
        if kind_ == 1 {
            /* stored as it is */
            for i in 0..n {
                (*s.wrapping_offset(i as isize)) = get_signed(b, bps);
            }
        } else {
            if (8..=12).contains(&kind_) {
                /* fixed predictor */
                let order: i32 = kind_ - 8;
                if order > n {
                    return false;
                }
                for i in 0..order {
                    (*s.wrapping_offset(i as isize)) = get_signed(b, bps);
                }
                if !residual(b, s, n, order) {
                    return false;
                }
                match order {
                    1 => {
                        for i in 1..n {
                            (*s.wrapping_offset(i as isize)) = wrap(
                                (*s.wrapping_offset(i as isize))
                                    + (*s.wrapping_offset((i - 1) as isize)),
                            );
                        }
                    }
                    2 => {
                        for i in 2..n {
                            (*s.wrapping_offset(i as isize)) = wrap(
                                ((*s.wrapping_offset(i as isize))
                                    + (2i64 * (*s.wrapping_offset((i - 1) as isize))))
                                    - (*s.wrapping_offset((i - 2) as isize)),
                            );
                        }
                    }
                    3 => {
                        for i in 3..n {
                            (*s.wrapping_offset(i as isize)) = wrap(
                                (((*s.wrapping_offset(i as isize))
                                    + (3i64 * (*s.wrapping_offset((i - 1) as isize))))
                                    - (3i64 * (*s.wrapping_offset((i - 2) as isize))))
                                    + (*s.wrapping_offset((i - 3) as isize)),
                            );
                        }
                    }
                    4 => {
                        for i in 4..n {
                            (*s.wrapping_offset(i as isize)) = wrap(
                                ((((*s.wrapping_offset(i as isize))
                                    + (4i64 * (*s.wrapping_offset((i - 1) as isize))))
                                    - (6i64 * (*s.wrapping_offset((i - 2) as isize))))
                                    + (4i64 * (*s.wrapping_offset((i - 3) as isize))))
                                    - (*s.wrapping_offset((i - 4) as isize)),
                            );
                        }
                    }
                    _ => {}
                }
            } else {
                if kind_ >= 32 {
                    /* linear predictor */
                    let order: i32 = kind_ - 31;
                    let mut coef: [i32; 32] = [0; 32];
                    if order > n {
                        return false;
                    }
                    for i in 0..order {
                        (*s.wrapping_offset(i as isize)) = get_signed(b, bps);
                    }
                    let precision: i32 = (get(b, 4) as i32) + 1;
                    if precision == 16 {
                        return false;
                    }
                    let shift: i32 = get(b, 5) as i32;
                    if shift >= 16 {
                        return false;
                    }

                    /* a negative shift is not allowed */
                    for i in 0..order {
                        coef[i as usize] = get_signed(b, precision) as i32;
                    }
                    if !residual(b, s, n, order) {
                        return false;
                    }
                    for i in order..n {
                        let mut sum: i64 = 0i64;
                        for j in 0..order {
                            sum += (coef[j as usize] as i64)
                                * (*s.wrapping_offset(((i - 1) - j) as isize));
                        }
                        (*s.wrapping_offset(i as isize)) =
                            wrap((*s.wrapping_offset(i as isize)) + (sum >> shift));
                    }
                } else {
                    return false;
                }
            }
        }
    }
    if wasted != 0 {
        for i in 0..n {
            (*s.wrapping_offset(i as isize)) =
                wrap((((*s.wrapping_offset(i as isize)) as u64) << wasted) as i64);
        }
    }
    true
}

/* ---- frames ------------------------------------------------------------------- */

/* Decodes the frame at p into d->chan. Returns 1 and its size when it is
sound, 0 when the data ends before the frame does, -1 when this is not a
frame or it is damaged. */
unsafe fn decode_frame(
    d: *mut ahflac_decoder,
    p: *const u8,
    len: usize,
    frame_bytes: *mut usize,
) -> i32 {
    static rates: [i32; 12] = [
        0, 88200, 176400, 192000, 8000, 16000, 22050, 24000, 32000, 44100, 48000, 96000,
    ];
    static widths: [i32; 8] = [0, 8, 12, (-1), 16, 20, 24, 32];
    if len < 5usize {
        return 0;
    }
    let block_code: i32 = ((*p.add(2)) as i32) >> 4;
    let rate_code: i32 = ((*p.add(2)) as i32) & 15;
    let assign: i32 = ((*p.add(3)) as i32) >> 4;
    let width_code: i32 = (((*p.add(3)) as i32) >> 1) & 7;
    if ((((((((*p.add(1)) as i32) & 2) != 0) || ((((*p.add(3)) as i32) & 1) != 0))
        || (block_code == 0))
        || (rate_code == 15))
        || (assign > 10))
        || (width_code == 3)
    {
        return -1;
    }

    /* The frame or sample number, coded like UTF-8. */
    let mut n: usize = 5usize;
    let lead: u8 = *p.add(4);
    let mut number: u64 = lead as u64;
    if (lead as i32) >= 128 {
        if ((lead as i32) < 192) || ((lead as i32) == 255) {
            return -1;
        }
        let mut m: u8 = 64u8;
        {
            while ((lead as i32) & (m as i32)) != 0 {
                n = n.wrapping_add(1);
                m = ((m as i32) >> 1) as u8;
            }
        }
        if len < n {
            return 0;
        }
        number = ((lead as u32) & (m as u32).wrapping_sub(1u32)) as u64;
        for i in 5usize..n {
            if (((*p.wrapping_add(i)) as i32) & 192) != 128 {
                return -1;
            }
            number = (number << 6) | ((((*p.wrapping_add(i)) as u32) & 63u32) as u64);
        }
    }
    let tail: usize = (if block_code == 6 {
        1u32
    } else {
        if block_code == 7 {
            2u32
        } else {
            0u32
        }
    })
    .wrapping_add(if rate_code == 12 {
        1u32
    } else {
        if rate_code > 12 {
            2u32
        } else {
            0u32
        }
    }) as usize;
    if len < n.wrapping_add(tail).wrapping_add(1usize) {
        return 0;
    }
    let mut block: i32 = 0;
    if block_code == 1 {
        block = 192;
    } else {
        if block_code <= 5 {
            block = 576 << (block_code - 2);
        } else {
            if block_code == 6 {
                block = ((*p.wrapping_add({
                    let slot = &raw mut n;
                    let prev = *slot;
                    *slot = prev.wrapping_add(1);
                    prev
                })) as i32)
                    + 1;
            } else {
                if block_code == 7 {
                    block = ((((*p.wrapping_add(n)) as i32) << 8)
                        | ((*p.wrapping_add(n.wrapping_add(1usize))) as i32))
                        + 1;
                    n = n.wrapping_add(2usize);
                } else {
                    block = 256 << (block_code - 8);
                }
            }
        }
    }
    let mut rate: i32 = 0;
    if rate_code == 0 {
        rate = (*d).format.sample_rate;
    } else {
        if rate_code < 12 {
            rate = rates[rate_code as usize];
        } else {
            if rate_code == 12 {
                rate = ((*p.wrapping_add({
                    let slot = &raw mut n;
                    let prev = *slot;
                    *slot = prev.wrapping_add(1);
                    prev
                })) as i32)
                    * 1000;
            } else {
                rate = ((((*p.wrapping_add(n)) as i32) << 8)
                    | ((*p.wrapping_add(n.wrapping_add(1usize))) as i32))
                    * (if rate_code == 14 { 10 } else { 1 });
                n = n.wrapping_add(2usize);
            }
        }
    }
    let mut crc8: u8 = 0u8;
    for i in 0usize..n {
        crc8 = (*d).crc8[((crc8 as i32) ^ ((*p.wrapping_add(i)) as i32)) as usize];
    }
    if (crc8 as i32) != ((*p.wrapping_add(n)) as i32) {
        return -1;
    }
    n = n.wrapping_add(1);
    let channels: i32 = if assign < 8 { assign + 1 } else { 2 };
    let bits: i32 = if width_code != 0 {
        widths[width_code as usize]
    } else {
        (*d).format.bits
    };
    if ((channels != (*d).format.channels) || (bits != (*d).format.bits))
        || (rate != (*d).format.sample_rate)
    {
        return -1;
    }
    if block > (*d).format.max_block {
        return -1;
    }
    if block > (*d).chan_cap {
        for ch in 0..channels {
            let grown: *mut i64 = realloc(
                (*d).chan[ch as usize] as *mut c_void,
                ((*d).format.max_block as usize).wrapping_mul(size_of::<i64>()),
            ) as *mut i64;
            if grown.is_null() {
                return -1;
            }
            (*d).chan[ch as usize] = grown;
        }
        (*d).chan_cap = (*d).format.max_block;
    }
    let mut b: reader = reader {
        p: p.wrapping_add(n),
        len: len.wrapping_sub(n),
        pos: 0usize,
        cache: 0u64,
        bits: 0,
    };
    let mut sound: bool = true;
    {
        let mut ch: i32 = 0;
        while (ch < channels) && sound {
            let side: bool = (((assign == 8) && (ch == 1)) || ((assign == 9) && (ch == 0)))
                || ((assign == 10) && (ch == 1));
            sound = subframe(
                (&raw mut b),
                (*d).chan[ch as usize],
                block,
                bits + (side as i32),
            );
            if over((&raw mut b) as *const reader) {
                return 0;
            }
            ch += 1;
        }
    }
    if !sound {
        return -1;
    }

    /* Zero bits to the next whole byte, then a CRC of the whole frame. */
    let end: usize = n.wrapping_add(b.pos).wrapping_sub((b.bits / 8) as usize);
    if end.wrapping_add(2usize) > len {
        return 0;
    }
    let mut crc16: u16 = 0u16;
    for i in 0usize..end {
        crc16 = (((crc16 as i32) << 8)
            ^ ((*d).crc16[(((crc16 as i32) >> 8) ^ ((*p.wrapping_add(i)) as i32)) as usize] as i32))
            as u16;
    }
    if (crc16 as i32)
        != ((((*p.wrapping_add(end)) as i32) << 8)
            | ((*p.wrapping_add(end.wrapping_add(1usize))) as i32))
    {
        return -1;
    }
    let a: *mut i64 = (*d).chan[0];
    let c: *mut i64 = (*d).chan[1];
    if assign == 8 {
        for i in 0..block {
            (*c.wrapping_offset(i as isize)) =
                (*a.wrapping_offset(i as isize)) - (*c.wrapping_offset(i as isize));
        }
    } else {
        if assign == 9 {
            for i in 0..block {
                (*a.wrapping_offset(i as isize)) += *c.wrapping_offset(i as isize);
            }
        } else {
            if assign == 10 {
                for i in 0..block {
                    let side: i64 = *c.wrapping_offset(i as isize);
                    let mid: i64 =
                        ((((*a.wrapping_offset(i as isize)) as u64) << 1) as i64) | (side & 1i64);
                    (*a.wrapping_offset(i as isize)) = (mid + side) >> 1;
                    (*c.wrapping_offset(i as isize)) = (mid - side) >> 1;
                }
            }
        }
    }
    (*d).block_len = block;
    (*d).block_pos = 0;

    /* A stream of frames of one size numbers its frames; one of mixed sizes
    says where each frame's first sample lies. */
    (*d).block_start = if (((*p.add(1)) as i32) & 1) != 0 {
        number
    } else {
        number.wrapping_mul(
            (if (*d).fixed_block != 0 {
                (*d).fixed_block
            } else {
                block
            }) as u64,
        )
    };
    (*frame_bytes) = end.wrapping_add(2usize);
    1
}

unsafe fn drain(d: *mut ahflac_decoder, pcm: *mut i32, pcm_cap: usize, samples: *mut i32) {
    let channels: i32 = (*d).format.channels;
    let room: usize = pcm_cap / (channels as usize);
    let mut n: i32 = (*d).block_len - (*d).block_pos;
    if (n as usize) > room {
        n = room as i32;
    }
    for ch in 0..channels {
        let s: *const i64 =
            (*d).chan[ch as usize].wrapping_offset((*d).block_pos as isize) as *const i64;
        for i in 0..n {
            (*pcm.wrapping_offset(((i * channels) + ch) as isize)) =
                (((*s.wrapping_offset(i as isize)) as u64) as u32) as i32;
        }
    }
    (*d).block_pos += n;
    (*samples) = n;
}

unsafe fn id3v2_size(p: *const u8, len: usize) -> usize {
    if ((((len < 10usize)
        || (memcmp(p as *const c_void, c"ID3".as_ptr() as *const c_void, 3usize) != 0))
        || (((*p.add(3)) as i32) == 255))
        || (((*p.add(4)) as i32) == 255))
        || (((((((*p.add(6)) as i32) | ((*p.add(7)) as i32)) | ((*p.add(8)) as i32))
            | ((*p.add(9)) as i32))
            & 128)
            != 0)
    {
        return 0usize;
    }
    ((((((*p.add(6)) as usize) << 21) | (((*p.add(7)) as usize) << 14))
        | (((*p.add(8)) as usize) << 7))
        | ((*p.add(9)) as usize))
        .wrapping_add(10usize)
        .wrapping_add(
            (if (((*p.add(5)) as i32) & 16) != 0 {
                10
            } else {
                0
            }) as usize,
        )
}

unsafe fn read_stream_info(d: *mut ahflac_decoder, p: *const u8) -> bool {
    let f: *mut ahflac_format = (&raw mut (*d).format);
    let max_block: i32 = (((*p.add(2)) as i32) << 8) | ((*p.add(3)) as i32);
    (*d).fixed_block =
        if (((((*p) as i32) << 8) | ((*p.add(1)) as i32)) == max_block) && (max_block >= 16) {
            max_block
        } else {
            0
        };
    (*f).sample_rate = ((((*p.add(10)) as i32) << 12) | (((*p.add(11)) as i32) << 4))
        | (((*p.add(12)) as i32) >> 4);
    (*f).channels = ((((*p.add(12)) as i32) >> 1) & 7) + 1;
    (*f).bits = (((((*p.add(12)) as i32) & 1) << 4) | (((*p.add(13)) as i32) >> 4)) + 1;
    (*f).samples = ((((((((*p.add(13)) as i32) & 15) as u64) << 32)
        | (((*p.add(14)) as u64) << 24))
        | (((*p.add(15)) as u64) << 16))
        | (((*p.add(16)) as u64) << 8))
        | ((*p.add(17)) as u64);
    if ((*f).sample_rate == 0) || ((*f).bits < 4) {
        return false;
    }
    (*f).max_block = if max_block >= 16 { max_block } else { 65535 };

    /* A frame is never bigger than its samples stored as they are (encoders
    fall back to that), plus the headers. */
    (*f).max_frame_bytes = 18
        + ((*f).channels
            * (((((((*f).max_block as i64) * (((*f).bits + 1) as i64)) + 7i64) / 8i64) + 6i64)
                as i32));
    let stated: i32 =
        ((((*p.add(7)) as i32) << 16) | (((*p.add(8)) as i32) << 8)) | ((*p.add(9)) as i32);
    if stated > (*f).max_frame_bytes {
        (*f).max_frame_bytes = stated;
    }
    true
}

#[no_mangle]
pub unsafe extern "C" fn ahflac_decode(
    d: *mut ahflac_decoder,
    data: *const u8,
    len: usize,
    eof: bool,
    pcm: *mut i32,
    pcm_cap: usize,
    samples: *mut i32,
    format: *mut ahflac_format,
) -> usize {
    let mut pos: usize = 0usize;
    'decode: {
        (*samples) = 0;
        if (*d).block_pos < (*d).block_len {
            drain(d, pcm, pcm_cap, samples);
            break 'decode;
        }
        {
            loop {
                if (*d).skip_pending != 0 {
                    let n: usize = if (*d).skip_pending < (len.wrapping_sub(pos) as u64) {
                        (*d).skip_pending as usize
                    } else {
                        len.wrapping_sub(pos)
                    };
                    ({
                        let slot = &raw mut (*d).skip_pending;
                        *slot = (*slot).wrapping_sub(n as u64);
                    });
                    pos = pos.wrapping_add(n);
                    if (*d).skip_pending != 0 {
                        break;
                    }
                }
                let p: *const u8 = data.wrapping_add(pos);
                let left: usize = len.wrapping_sub(pos);
                if (*d).state == ST_MARKER {
                    if (left < 10usize) && (!eof) {
                        break;
                    }
                    let tag: usize = id3v2_size(p, left);
                    if tag != 0 {
                        (*d).skip_pending = tag as u64;
                        continue;
                    }
                    if (left < 4usize)
                        || (memcmp(
                            p as *const c_void,
                            c"fLaC".as_ptr() as *const c_void,
                            4usize,
                        ) != 0)
                    {
                        fail(d, c"not a FLAC file".as_ptr());
                        break;
                    }
                    pos = pos.wrapping_add(4usize);
                    (*d).state = ST_META;
                } else {
                    if (*d).state == ST_META {
                        if (*d).last_meta {
                            (*d).state = ST_FRAMES;
                            continue;
                        }
                        let need: usize = (if (*d).have_info { 4 } else { 4 + 34 }) as usize;
                        if left < need {
                            if eof {
                                fail(d, c"damaged FLAC header".as_ptr());
                            }
                            break;
                        }
                        let size: usize = ((((*p.add(1)) as usize) << 16)
                            | (((*p.add(2)) as usize) << 8))
                            | ((*p.add(3)) as usize);
                        if !(*d).have_info {
                            /* The first block describes the stream. */
                            if (((((*p) as i32) & 127) != 0) || (size < 34usize))
                                || (!read_stream_info(d, p.wrapping_add(4)))
                            {
                                fail(d, c"damaged FLAC header".as_ptr());
                                break;
                            }
                            (*d).have_info = true;
                        }
                        (*d).last_meta = (((*p) as i32) & 128) != 0;
                        pos = pos.wrapping_add(4usize);
                        (*d).skip_pending = size as u64;
                    } else {
                        if (*d).state == ST_FRAMES {
                            let mut wait: bool = false;
                            {
                                while pos.wrapping_add(2usize) <= len {
                                    if (((*data.wrapping_add(pos)) as i32) != 255)
                                        || ((((*data.wrapping_add(pos.wrapping_add(1usize)))
                                            as i32)
                                            & 252)
                                            != 248)
                                    {
                                        pos = pos.wrapping_add(1);
                                        continue;
                                    }
                                    let mut used: usize = 0usize;
                                    let r: i32 = decode_frame(
                                        d,
                                        data.wrapping_add(pos),
                                        len.wrapping_sub(pos),
                                        (&raw mut used),
                                    );
                                    if r == 1 {
                                        pos = pos.wrapping_add(used);
                                        drain(d, pcm, pcm_cap, samples);
                                        break 'decode;
                                    }
                                    if ((r == 0) && (!eof))
                                        && (len.wrapping_sub(pos)
                                            < ((*d).format.max_frame_bytes as usize))
                                    {
                                        wait = true;

                                        /* the rest of the frame has yet to arrive */
                                        break;
                                    }
                                    pos = pos.wrapping_add(1);
                                }
                            }
                            if !wait {
                                /* Nothing more here; a frame may start with the last byte. */
                                if eof
                                    || ((len != 0)
                                        && (((*data.wrapping_add(len.wrapping_sub(1usize)))
                                            as i32)
                                            != 255))
                                {
                                    pos = len;
                                } else {
                                    if len != 0 {
                                        pos = len.wrapping_sub(1usize);
                                    }
                                }
                            }
                            break;
                        } else {
                            break;
                        }
                    }
                }
            }
        }
    }
    if !format.is_null() {
        if (*d).have_info {
            (*format) = (*d).format;
        } else {
            memset(format as *mut c_void, 0, size_of::<ahflac_format>());
        }
    }

    pos
}
