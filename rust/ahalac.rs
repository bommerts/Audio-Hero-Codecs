use super::*;

/* Apple Lossless (ALAC) decoder. ALAC has no standard of its own beyond
what Apple published with its reference code in 2011: the magic cookie
description, and the bit stream that its decoder reads. This follows that
decoder; where Apple's code has no defined result (signed overflow), it
does what ffmpeg does.

A packet is a run of elements, each one or two channels, ended by an end
element. A channel's samples are coded either as they are, or as the
residual of an adaptive linear predictor in an adaptive Golomb code. A
pair of channels may be mixed (one channel minus a part of the other),
and the low bytes of each sample may be sent apart, as they are. */

/* ---- what decoder and encoder share ------------------------------------------- */
#[no_mangle]
pub static ahalac_elements: [[u8; 5]; 8] = [
    [(AHALAC_SCE as u8), 0, 0, 0, 0],
    [(AHALAC_CPE as u8), 0, 0, 0, 0],
    [(AHALAC_SCE as u8), (AHALAC_CPE as u8), 0, 0, 0],
    [
        (AHALAC_SCE as u8),
        (AHALAC_CPE as u8),
        (AHALAC_SCE as u8),
        0,
        0,
    ],
    [
        (AHALAC_SCE as u8),
        (AHALAC_CPE as u8),
        (AHALAC_CPE as u8),
        0,
        0,
    ],
    [
        (AHALAC_SCE as u8),
        (AHALAC_CPE as u8),
        (AHALAC_CPE as u8),
        (AHALAC_SCE as u8),
        0,
    ],
    [
        (AHALAC_SCE as u8),
        (AHALAC_CPE as u8),
        (AHALAC_CPE as u8),
        (AHALAC_SCE as u8),
        (AHALAC_SCE as u8),
    ],
    [
        (AHALAC_SCE as u8),
        (AHALAC_CPE as u8),
        (AHALAC_CPE as u8),
        (AHALAC_CPE as u8),
        (AHALAC_SCE as u8),
    ],
];
#[no_mangle]
pub static ahalac_element_count: [u8; 8] = [1u8, 1u8, 2u8, 3u8, 3u8, 4u8, 5u8, 5u8];
#[no_mangle]
pub static ahalac_channel_place: [[u8; 8]; 8] = [
    [0; 8],
    [0u8, 1u8, 0, 0, 0, 0, 0, 0],
    [2u8, 0u8, 1u8, 0, 0, 0, 0, 0],
    [2u8, 0u8, 1u8, 3u8, 0, 0, 0, 0],
    [2u8, 0u8, 1u8, 3u8, 4u8, 0, 0, 0],
    [2u8, 0u8, 1u8, 4u8, 5u8, 3u8, 0, 0],
    [2u8, 0u8, 1u8, 4u8, 5u8, 6u8, 3u8, 0],
    [2u8, 6u8, 7u8, 0u8, 1u8, 4u8, 5u8, 3u8],
];
#[no_mangle]
pub static ahalac_channel_mask: [u32; 8] = [4u32, 3u32, 7u32, 263u32, 55u32, 63u32, 319u32, 255u32];

/* C */

/* L R */

/* L R C */

/* L R C, back centre */

/* L R C, back left and right */

/* L R C LFE, back left and right */

/* L R C LFE, back left and right, back centre */

/* L R C LFE, back left and right, left and right of centre */
unsafe fn be32(p: *const u8) -> u32 {
    (((((*p) as u32) << 24) | (((*p.add(1)) as u32) << 16)) | (((*p.add(2)) as u32) << 8))
        | ((*p.add(3)) as u32)
}

#[no_mangle]
pub unsafe extern "C" fn ahalac_setup_read(
    mut p: *const u8,
    mut len: usize,
    s: *mut ahalac_setup,
) -> bool {
    if (len >= ((12 + 24) as usize))
        && (memcmp(
            p.wrapping_add(4) as *const c_void,
            c"frma".as_ptr() as *const c_void,
            4usize,
        ) == 0)
    {
        p = p.wrapping_add(12);
        len = len.wrapping_sub(12usize);
    }
    if (len >= ((12 + 24) as usize))
        && (memcmp(
            p.wrapping_add(4) as *const c_void,
            c"alac".as_ptr() as *const c_void,
            4usize,
        ) == 0)
    {
        p = p.wrapping_add(12);
        len = len.wrapping_sub(12usize);
    }
    if len < 24usize {
        return false;
    }
    (*s).frame_length = be32(p);
    (*s).version = *p.add(4);
    (*s).bits = *p.add(5);
    (*s).pb = *p.add(6);
    (*s).mb = *p.add(7);
    (*s).kb = *p.add(8);
    (*s).channels = *p.add(9);
    (*s).max_run = ((((*p.add(10)) as i32) << 8) | ((*p.add(11)) as i32)) as u16;
    (*s).max_frame_bytes = be32(p.wrapping_add(12));
    (*s).avg_bit_rate = be32(p.wrapping_add(16));
    (*s).sample_rate = be32(p.wrapping_add(20));
    true
}

#[no_mangle]
pub unsafe extern "C" fn ahalac_setup_write(s: *const ahalac_setup, out: *mut u8) {
    let words: [u32; 3] = [(*s).max_frame_bytes, (*s).avg_bit_rate, (*s).sample_rate];
    for i in 0..4 {
        (*out.wrapping_offset(i as isize)) = ((*s).frame_length >> (24 - (8 * i))) as u8;
    }
    (*out.add(4)) = (*s).version;
    (*out.add(5)) = (*s).bits;
    (*out.add(6)) = (*s).pb;
    (*out.add(7)) = (*s).mb;
    (*out.add(8)) = (*s).kb;
    (*out.add(9)) = (*s).channels;
    (*out.add(10)) = (((*s).max_run as i32) >> 8) as u8;
    (*out.add(11)) = (*s).max_run as u8;
    for w in 0..3 {
        for i in 0..4 {
            (*out.wrapping_offset(((12 + (4 * w)) + i) as isize)) =
                (words[w as usize] >> (24 - (8 * i))) as u8;
        }
    }
}

/* ---- the decoder ------------------------------------------------------------------ */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahalac_decoder {
    setup: ahalac_setup,
    format: ahalac_format,
    error: *const std::ffi::c_char,
    buf: [*mut i32; 2],
    /* the one or two channels of an element */
    low: *mut u32,
    /* the low bits sent apart, interleaved for a pair */
    room: usize,
}

/* samples per channel the buffers hold */
#[no_mangle]
pub unsafe extern "C" fn ahalac_decoder_new() -> *mut ahalac_decoder {
    let d: *mut ahalac_decoder = calloc(1usize, size_of::<ahalac_decoder>()) as *mut ahalac_decoder;
    if !d.is_null() {
        (*d).error = c"the decoder has not been set up".as_ptr();
    }
    d
}

#[no_mangle]
pub unsafe extern "C" fn ahalac_decoder_free(d: *mut ahalac_decoder) {
    if d.is_null() {
        return;
    }
    free((*d).buf[0] as *mut c_void);
    free((*d).buf[1] as *mut c_void);
    free((*d).low as *mut c_void);
    free(d as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahalac_decoder_error(d: *const ahalac_decoder) -> *const std::ffi::c_char {
    (*d).error
}

#[no_mangle]
pub unsafe extern "C" fn ahalac_decoder_configure(
    d: *mut ahalac_decoder,
    config: *const u8,
    len: usize,
    format: *mut ahalac_format,
) -> bool {
    let mut s: ahalac_setup = ahalac_setup {
        frame_length: 0u32,
        version: 0,
        bits: 0,
        pb: 0,
        mb: 0,
        kb: 0,
        channels: 0,
        max_run: 0,
        max_frame_bytes: 0,
        avg_bit_rate: 0,
        sample_rate: 0,
    };
    (*d).error = std::ptr::null();
    if config.is_null() || (!ahalac_setup_read(config, len, (&raw mut s))) {
        (*d).error = c"the Apple Lossless settings are cut short".as_ptr();
    } else {
        if ((((s.bits as i32) != 16) && ((s.bits as i32) != 20)) && ((s.bits as i32) != 24))
            && ((s.bits as i32) != 32)
        {
            (*d).error = c"Apple Lossless of this bit depth is not supported".as_ptr();
        } else {
            if ((s.channels as i32) < 1) || ((s.channels as i32) > 8) {
                (*d).error = c"Apple Lossless with this many channels is not supported".as_ptr();
            } else {
                if (s.frame_length == 0) || (s.frame_length > 65536u32) {
                    (*d).error =
                        c"Apple Lossless packets of this length are not supported".as_ptr();
                } else {
                    if (s.sample_rate == 0) || (s.sample_rate > 2147483647u32) {
                        (*d).error = c"the Apple Lossless settings give no sample rate".as_ptr();
                    }
                }
            }
        }
    }
    if !((*d).error).is_null() {
        return false;
    }
    if (s.frame_length as usize) > (*d).room {
        free((*d).buf[0] as *mut c_void);
        free((*d).buf[1] as *mut c_void);
        free((*d).low as *mut c_void);
        (*d).buf[0] = malloc((s.frame_length as usize).wrapping_mul(size_of::<i32>())) as *mut i32;
        (*d).buf[1] = malloc((s.frame_length as usize).wrapping_mul(size_of::<i32>())) as *mut i32;
        (*d).low = malloc(
            2usize
                .wrapping_mul(s.frame_length as usize)
                .wrapping_mul(size_of::<u32>()),
        ) as *mut u32;
        (*d).room = s.frame_length as usize;
        if (((*d).buf[0]).is_null() || ((*d).buf[1]).is_null()) || ((*d).low).is_null() {
            (*d).room = 0usize;
            (*d).error = c"out of memory".as_ptr();
            return false;
        }
    }
    (*d).setup = s;
    (*d).format.sample_rate = s.sample_rate as i32;
    (*d).format.channels = s.channels as i32;
    (*d).format.bits = s.bits as i32;
    (*d).format.frame_samples = s.frame_length as i32;
    (*d).format.channel_mask = ahalac_channel_mask[((s.channels as i32) - 1) as usize];
    if !format.is_null() {
        (*format) = (*d).format;
    }
    true
}

/* Reading bits, first bit first. Past the end it reads zeros; the caller
checks `pos` against `end` where it matters. */
#[repr(C)]
#[derive(Copy, Clone)]
struct bits {
    p: *const u8,
    len: usize,
    /* bytes */
    pos: u64,
    /* bits read */
    end: u64,
}

/* bits there are */
unsafe fn peek32(b: *const bits) -> u32 {
    let at: usize = ((*b).pos >> 3) as usize;
    let mut v: u64 = 0u64;
    if ((*b).pos < (*b).end) && (at.wrapping_add(5usize) <= (*b).len) {
        let p: *const u8 = (*b).p.wrapping_add(at);
        v = ((((((*p) as u64) << 32) | (((*p.add(1)) as u64) << 24))
            | (((*p.add(2)) as u64) << 16))
            | (((*p.add(3)) as u64) << 8))
            | ((*p.add(4)) as u64);
    } else {
        for i in 0usize..5usize {
            v = (v << 8)
                | ((if ((*b).pos < (*b).end) && (at.wrapping_add(i) < (*b).len) {
                    (*(*b).p.wrapping_add(at.wrapping_add(i))) as u32
                } else {
                    0u32
                }) as u64);
        }
    }
    (v >> 8u64.wrapping_sub((*b).pos & 7u64)) as u32
}

unsafe fn get(b: *mut bits, n: i32) -> u32 {
    if n == 0 {
        return 0u32;
    }
    let v: u32 = peek32(b as *const bits) >> (32 - n);
    ({
        let slot = &raw mut (*b).pos;
        *slot = (*slot).wrapping_add((n as u32) as u64);
    });
    v
}

unsafe fn wrap32(v: u32) -> i32 {
    if v < 2147483648u32 {
        v as i32
    } else {
        (-((!v) as i32)) - 1
    }
}

/* The low `n` bits of v as a signed number. */
unsafe fn sign_extend(v: u32, n: i32) -> i32 {
    wrap32(v << (32 - n)) >> (32 - n)
}

/* One value of the Golomb code (see ahalac_internal.h). */
unsafe fn golomb(b: *mut bits, m: u32, k: i32, width: i32) -> u32 {
    let mut look: u32 = peek32(b as *const bits);
    let mut ones: i32 = 0;
    while (ones < 9) && ((look & 2147483648u32) != 0) {
        look <<= 1;
        ones += 1;
    }
    if ones == 9 {
        ({
            let slot = &raw mut (*b).pos;
            *slot = (*slot).wrapping_add(9u64);
        });
        return get(b, width);
    }
    ({
        let slot = &raw mut (*b).pos;
        *slot = (*slot).wrapping_add((ones as u32).wrapping_add(1u32) as u64);
    });
    let v: u32 = peek32(b as *const bits) >> (32 - k);
    if v < 2u32 {
        ({
            let slot = &raw mut (*b).pos;
            *slot = (*slot).wrapping_add((k as u32).wrapping_sub(1u32) as u64);
        });
        return (ones as u32).wrapping_mul(m);
    }
    ({
        let slot = &raw mut (*b).pos;
        *slot = (*slot).wrapping_add((k as u32) as u64);
    });
    (ones as u32)
        .wrapping_mul(m)
        .wrapping_add(v)
        .wrapping_sub(1u32)
}

/* The residuals of one channel: `n` values `width` bits wide. */
unsafe fn residuals(
    b: *mut bits,
    out: *mut i32,
    n: u32,
    s: *const ahalac_setup,
    pb: u32,
    width: i32,
) -> bool {
    let mut mb: u32 = (*s).mb as u32;
    let mut zmode: u32 = 0u32;
    {
        let mut c: u32 = 0u32;
        while c < n {
            if (*b).pos >= (*b).end {
                return false;
            }
            let k: i32 = ahalac_value_k(mb, (*s).kb as i32);
            let x: u32 = golomb(b, (1u32 << k).wrapping_sub(1u32), k, width);
            let v: u32 = x.wrapping_add(zmode);

            /* even: v / 2; odd: -(v + 1) / 2 */
            (*out.wrapping_offset(
                ({
                    let slot = &raw mut c;
                    let prev = *slot;
                    *slot = prev.wrapping_add(1);
                    prev
                }) as isize,
            )) = wrap32((v >> 1) ^ 0u32.wrapping_sub(v & 1u32));
            mb = ahalac_mean(mb, pb, x, zmode);
            zmode = 0u32;
            if ahalac_run_follows(mb) && (c < n) {
                let kz: i32 = ahalac_run_k(mb);
                let run: u32 = golomb(b, ahalac_run_m(kz, (*s).kb as i32), kz, 16);
                if run > n.wrapping_sub(c) {
                    return false;
                }
                memset(
                    out.wrapping_offset(c as isize) as *mut c_void,
                    0,
                    (run as usize).wrapping_mul(size_of::<i32>()),
                );
                c = c.wrapping_add(run);
                zmode = ((run < 65535u32) as i32) as u32;
                mb = 0u32;
            }
        }
    }
    (*b).pos <= (*b).end
}

unsafe fn sign_of(v: i32) -> i32 {
    ((v > 0) as i32) - ((v < 0) as i32)
}

unsafe fn wrap16(v: i32) -> i16 {
    let w: i32 = v & 65535;
    (if w >= 32768 { w - 65536 } else { w }) as i16
}

/* Turns residuals back into samples, in place: an adaptive predictor of
`order` (1 to 30) whose coefficients move a step after every sample
toward what would have predicted it better. Order 0 leaves the residuals
as they are; order 31 is a plain running sum. */
unsafe fn predict(x: *mut i32, n: u32, coef: *mut i16, order: i32, shift: i32, width: i32) {
    if (n < 2u32) || (order == 0) {
        return;
    }
    if order == 31 {
        for j in 1u32..n {
            (*x.wrapping_offset(j as isize)) = sign_extend(
                ((*x.wrapping_offset(j as isize)) as u32)
                    .wrapping_add((*x.wrapping_offset(j.wrapping_sub(1u32) as isize)) as u32),
                width,
            );
        }
        return;
    }
    let mut j: u32 = 1u32;
    {
        while (j <= (order as u32)) && (j < n) {
            (*x.wrapping_offset(j as isize)) = sign_extend(
                ((*x.wrapping_offset(j as isize)) as u32)
                    .wrapping_add((*x.wrapping_offset(j.wrapping_sub(1u32) as isize)) as u32),
                width,
            );
            j = j.wrapping_add(1);
        }
    }
    {
        while j < n {
            let past: *const i32 =
                x.wrapping_offset(j as isize).wrapping_offset(-1_isize) as *const i32;

            /* past[-k]: k + 1 samples back */
            let top: i32 =
                *x.wrapping_offset(j.wrapping_sub(order as u32).wrapping_sub(1u32) as isize);
            let mut sum: u32 = 0u32;
            for k in 0..order {
                sum = sum.wrapping_add(((*coef.wrapping_offset(k as isize)) as u32).wrapping_mul(
                    ((*past.wrapping_offset((-k) as isize)) as u32).wrapping_sub(top as u32),
                ));
            }
            let guess: i32 = (((wrap32(sum) as i64) + (1i64 << (shift - 1))) >> shift) as i32;
            let error: i32 = *x.wrapping_offset(j as isize);
            (*x.wrapping_offset(j as isize)) = sign_extend(
                (error as u32)
                    .wrapping_add(top as u32)
                    .wrapping_add(guess as u32),
                width,
            );

            /* Each coefficient, the oldest first, moves one step until the
            error is used up. An error of exactly -2^31 (possible only for
            32-bit mono with no low bytes apart) moves none, as in ffmpeg;
            Apple's sign test negates it, which C leaves undefined. */
            if (error != 0) && (error != ((-i32::MAX) - 1)) {
                let dir: i32 = if error > 0 { 1 } else { -1 };
                let mut left: u32 = error as u32;
                {
                    let mut k: i32 = order - 1;
                    while k >= 0 {
                        let diff: i32 = wrap32(
                            (top as u32)
                                .wrapping_sub((*past.wrapping_offset((-k) as isize)) as u32),
                        );
                        let sg: i32 = sign_of(diff) * dir;
                        (*coef.wrapping_offset(k as isize)) =
                            wrap16(((*coef.wrapping_offset(k as isize)) as i32) - sg);
                        let step: u32 = if sg > 0 {
                            diff as u32
                        } else {
                            if sg < 0 {
                                0u32.wrapping_sub(diff as u32)
                            } else {
                                0u32
                            }
                        };
                        left = left.wrapping_sub(
                            ((order - k) as u32).wrapping_mul((wrap32(step) >> shift) as u32),
                        );
                        if (if dir > 0 {
                            (wrap32(left) <= 0) as i32
                        } else {
                            (wrap32(left) >= 0) as i32
                        }) != 0
                        {
                            break;
                        }
                        k -= 1;
                    }
                }
            }
            j = j.wrapping_add(1);
        }
    }
}

/* Decodes one element of `count` channels into pcm, at the places the
layout gives the channels `first` on. *n is the samples per channel: set
by the first element, the same for the others. */
unsafe fn element(
    d: *mut ahalac_decoder,
    b: *mut bits,
    count: i32,
    first: i32,
    n: *mut u32,
    pcm: *mut i32,
    pcm_cap: usize,
) -> bool {
    let s: *const ahalac_setup = (&raw mut (*d).setup) as *const ahalac_setup;
    let channels: i32 = (*s).channels as i32;
    let depth: i32 = (*s).bits as i32;
    get(b, 4);

    /* which element of its kind: not needed */
    get(b, 12);

    /* unused */
    let partial: i32 = get(b, 1) as i32;
    let bytes_apart: i32 = get(b, 2) as i32;
    let as_is: i32 = get(b, 1) as i32;
    if bytes_apart == 3 {
        return false;
    }
    let samples: u32 = if partial != 0 {
        get(b, 32)
    } else {
        (*s).frame_length
    };
    if ((samples == 0) || (samples > (*s).frame_length)) || (((*n) != 0) && (samples != (*n))) {
        return false;
    }
    if (samples as usize).wrapping_mul(channels as usize) > pcm_cap {
        return false;
    }
    (*n) = samples;
    if (*b).pos > (*b).end {
        return false;
    }
    let x: *mut *mut i32 = (&raw mut (*d).buf) as *mut *mut i32;
    let mut mix_shift: i32 = 0;
    let mut mix_weight: i32 = 0;
    let mut apart: i32 = 0;
    if as_is != 0 {
        /* The samples as they are, the channels taking turns. The low bytes
        are not sent apart here, whatever the header says (as ffmpeg
        reads it; encoders write 0 there). */
        if (samples as u64)
            .wrapping_mul(count as u64)
            .wrapping_mul(depth as u64)
            > (*b).end.wrapping_sub((*b).pos)
        {
            return false;
        }
        for i in 0u32..samples {
            for c in 0..count {
                (*(*x.wrapping_offset(c as isize)).wrapping_offset(i as isize)) =
                    sign_extend(get(b, depth), depth);
            }
        }
    } else {
        /* A pair carries one bit more: the difference of the channels. */
        apart = 8 * bytes_apart;
        let width: i32 = ((depth - apart) + count) - 1;
        if !(1..=32).contains(&width) || ((*s).kb == 0) {
            return false;
        }
        mix_shift = get(b, 8) as i32;
        mix_weight = (get(b, 8) as i8) as i32;
        if ((count == 2) && (mix_weight != 0)) && (mix_shift > 31) {
            return false;
        }
        let mut mode: [i32; 2] = [0; 2];
        let mut shift: [i32; 2] = [0; 2];
        let mut order: [i32; 2] = [0; 2];
        let mut pb: [u32; 2] = [0; 2];
        let mut coef: [[i16; 32]; 2] = [[0; 32]; 2];
        for c in 0..count {
            mode[c as usize] = get(b, 4) as i32;
            shift[c as usize] = get(b, 4) as i32;
            pb[c as usize] = ((*s).pb as u32).wrapping_mul(get(b, 3)) / 4u32;
            order[c as usize] = get(b, 5) as i32;
            {
                let mut i: i32 = 0;
                while i < order[c as usize] {
                    coef[c as usize][i as usize] = sign_extend(get(b, 16), 16) as i16;
                    i += 1;
                }
            }
            if (shift[c as usize] == 0) || ((order[c as usize] as u32) >= (*s).frame_length) {
                return false;
            }
        }
        if (*b).pos > (*b).end {
            return false;
        }
        let mut low: bits = *b;
        if apart != 0 {
            let need: u64 = (samples as u64)
                .wrapping_mul(count as u64)
                .wrapping_mul(apart as u64);
            if need > (*b).end.wrapping_sub((*b).pos) {
                return false;
            }
            ({
                let slot = &raw mut (*b).pos;
                *slot = (*slot).wrapping_add(need);
            });
        }
        for c in 0..count {
            if !residuals(
                b,
                *x.wrapping_offset(c as isize),
                samples,
                s,
                pb[c as usize],
                width,
            ) {
                return false;
            }

            /* Apple's decoder runs a plain running sum first for every mode
            but 0; ffmpeg does only for mode 15. */
            if mode[c as usize] != 0 {
                predict(
                    *x.wrapping_offset(c as isize),
                    samples,
                    std::ptr::null_mut(),
                    31,
                    0,
                    width,
                );
            }
            predict(
                *x.wrapping_offset(c as isize),
                samples,
                (&raw mut coef[c as usize]) as *mut i16,
                order[c as usize],
                shift[c as usize],
                width,
            );
        }
        if apart != 0 {
            {
                let mut i: u32 = 0u32;
                while i < (count as u32).wrapping_mul(samples) {
                    (*(*d).low.wrapping_offset(i as isize)) = get((&raw mut low), apart);
                    i = i.wrapping_add(1);
                }
            }
        }
    }
    let place: *const u8 = (&raw const ahalac_channel_place[(channels - 1) as usize]) as *const u8;
    let out0: *mut i32 =
        pcm.wrapping_offset(((*place.wrapping_offset(first as isize)) as i32) as isize);
    let out1: *mut i32 = if count == 2 {
        pcm.wrapping_offset(((*place.wrapping_offset((first + 1) as isize)) as i32) as isize)
    } else {
        std::ptr::null_mut()
    };
    for i in 0u32..samples {
        let mut a: u32 = (*(*x).wrapping_offset(i as isize)) as u32;
        let mut z: u32 = 0;
        if count == 2 {
            let v: u32 = (*(*x.add(1)).wrapping_offset(i as isize)) as u32;

            /* Mixed: a = r + w (l - r) / 2^shift and v = l - r; else as they are. */
            if mix_weight != 0 {
                a = a.wrapping_add(v).wrapping_sub(
                    (wrap32((mix_weight as u32).wrapping_mul(v)) >> mix_shift) as u32,
                );
                z = a.wrapping_sub(v);
            } else {
                z = v;
            }
            if apart != 0 {
                a = (a << apart) | (*(*d).low.wrapping_offset(2u32.wrapping_mul(i) as isize));
                z = (z << apart)
                    | (*(*d)
                        .low
                        .wrapping_offset(2u32.wrapping_mul(i).wrapping_add(1u32) as isize));
            }
            (*out0.wrapping_add((i as usize).wrapping_mul(channels as usize))) =
                sign_extend(a, depth);
            (*out1.wrapping_add((i as usize).wrapping_mul(channels as usize))) =
                sign_extend(z, depth);
        } else {
            if apart != 0 {
                a = (a << apart) | (*(*d).low.wrapping_offset(i as isize));
            }
            (*out0.wrapping_add((i as usize).wrapping_mul(channels as usize))) =
                sign_extend(a, depth);
        }
    }
    true
}

#[no_mangle]
pub unsafe extern "C" fn ahalac_decode_packet(
    d: *mut ahalac_decoder,
    data: *const u8,
    len: usize,
    pcm: *mut i32,
    pcm_cap: usize,
    samples: *mut i32,
) -> bool {
    (*samples) = 0;
    if ((!((*d).error).is_null()) || data.is_null()) || (len > (1usize << 28)) {
        return false;
    }
    let mut b: bits = bits {
        p: data,
        len,
        pos: 0u64,
        end: (len as u64).wrapping_mul(8u64),
    };
    let channels: i32 = (*d).setup.channels as i32;
    let mut done: i32 = 0;
    let mut n: u32 = 0u32;
    {
        loop {
            if b.pos.wrapping_add(3u64) > b.end {
                return false;
            }

            /* no end element */
            let kind: i32 = get((&raw mut b), 3) as i32;
            if kind == AHALAC_END {
                break;
            }
            if ((kind == AHALAC_SCE) || (kind == AHALAC_LFE)) || (kind == AHALAC_CPE) {
                let count: i32 = if kind == AHALAC_CPE { 2 } else { 1 };
                if ((done + count) > channels)
                    || (!element(d, (&raw mut b), count, done, (&raw mut n), pcm, pcm_cap))
                {
                    return false;
                }
                done += count;
            } else {
                if kind == AHALAC_DSE {
                    /* Data that is not sound, to be skipped (ffmpeg refuses the
                    packet; Apple's decoder skips it). */
                    get((&raw mut b), 4);
                    let align: bool = get((&raw mut b), 1) != 0;
                    let mut bytes: u32 = get((&raw mut b), 8);
                    if bytes == 255u32 {
                        bytes = bytes.wrapping_add(get((&raw mut b), 8));
                    }
                    if align {
                        b.pos = b.pos.wrapping_add(7u64) & (!7u64);
                    }
                    b.pos = b.pos.wrapping_add(8u64.wrapping_mul(bytes as u64));
                } else {
                    if kind == AHALAC_FIL {
                        let mut bytes: u32 = get((&raw mut b), 4);
                        if bytes == 15u32 {
                            bytes = bytes.wrapping_add(get((&raw mut b), 8).wrapping_sub(1u32));
                        }
                        b.pos = b.pos.wrapping_add(8u64.wrapping_mul(bytes as u64));
                    } else {
                        return false;
                    }
                }
            }

            /* coupling and program elements: not part of ALAC */
            if b.pos > b.end {
                return false;
            }
        }
    }
    if done != channels {
        return false;
    }
    (*samples) = n as i32;
    true
}

#[no_mangle]
pub unsafe extern "C" fn ahalac_to_float(
    input: *const i32,
    out: *mut f32,
    count: usize,
    bits: i32,
) {
    let scale: f32 = 1f32 / ((1i64 << (bits - 1)) as f32);
    for i in 0usize..count {
        (*out.wrapping_add(i)) = ((*input.wrapping_add(i)) as f32) * scale;
    }
}
