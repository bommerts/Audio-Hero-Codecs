use super::*;

/* AAC-LC decoder, following ISO/IEC 14496-3 subpart 4 (and 13818-7, the
same coding in MPEG-2): ADTS framing, the syntactic elements, Huffman
coded spectra, pulses, mid/side and intensity stereo, perceptual noise
substitution, temporal noise shaping and the windowed inverse MDCT.
Where the standard leaves room, it behaves like the decoders in common
use, so files that play elsewhere play here the same. */

/* ---- bits -------------------------------------------------------------------- */
#[repr(C)]
#[derive(Copy, Clone)]
struct reader {
    p: *const u8,
    bits: usize,
    /* total */
    pos: usize,
}

/* may run past the end; zeros are read there */
unsafe fn get1(b: *mut reader) -> u32 {
    let mut bit: u32 = 0u32;
    if (*b).pos < (*b).bits {
        bit = ((((*(*b).p.wrapping_add((*b).pos >> 3)) as i32)
            >> 7usize.wrapping_sub((*b).pos & 7usize))
            & 1) as u32;
    }
    (*b).pos = (*b).pos.wrapping_add(1);
    bit
}

unsafe fn get(b: *mut reader, mut n: i32) -> u32 {
    let mut v: u32 = 0u32;
    while ({
        let slot = &raw mut n;
        let prev = *slot;
        *slot = prev - 1;
        prev
    }) > 0
    {
        v = (v << 1) | get1(b);
    }
    v
}

unsafe fn over(b: *const reader) -> bool {
    (*b).pos > (*b).bits
}

/* ---- Huffman trees ----------------------------------------------------------- */

/* A decoding tree: node pairs, leaves stored as ~value. */
#[repr(C)]
#[derive(Copy, Clone)]
struct hnode {
    node: [i16; 2],
}
#[repr(C)]
#[derive(Copy, Clone)]
struct ics_info {
    window_sequence: i32,
    window_shape: i32,
    max_sfb: i32,
    num_windows: i32,
    num_groups: i32,
    group_len: [i32; 8],
    bands: *const ahaac_bands,
}
#[repr(C)]
#[derive(Copy, Clone)]
struct channel {
    ics: ics_info,
    cb: [[u8; 51]; 8],
    /* code book of each band, by window group */
    scale: [[f32; 51]; 8],
    /* its gain, intensity factor or noise level */
    pulses: bool,
    pulse_count: i32,
    pulse_start: i32,
    pulse_offset: [i32; 4],
    pulse_amp: [i32; 4],
    tns: bool,
    tns_filters: [i32; 8],
    tns_length: [[i32; 4]; 8],
    tns_order: [[i32; 4]; 8],
    tns_backward: [[i32; 4]; 8],
    tns_lpc: [[[f32; 13]; 4]; 8],
    coef: [f32; 1024],
}
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahaac_decoder {
    pool: [hnode; 1600],
    pool_used: i32,
    book: [*const hnode; 12],
    sf_book: *const hnode,
    sine_long: [f32; 1024],
    sine_short: [f32; 128],
    kbd_long: [f32; 1024],
    kbd_short: [f32; 128],
    /* rising window halves */
    pow43: [f32; 8208],
    /* n^(4/3) */
    twist_re: [[f32; 512]; 2],
    twist_im: [[f32; 512]; 2],
    /* MDCT twiddles: long, short */
    fft_cos: [f32; 256],
    fft_sin: [f32; 256],
    fft_order: [u16; 512],
    /* bit-reversed positions */
    configured: bool,
    /* set up from an AudioSpecificConfig, for raw packets */
    sr_index: i32,
    channel_config: i32,
    /* 0 = whatever the stream's elements say */
    overlap: [[f32; 1024]; 2],
    prev_shape: [i32; 2],
    noise_seed: u32,
    sbr: bool,
    ps: bool,
    /* parametric stereo, as the settings state it */
    no_sbr: bool,
    /* the settings say there is no SBR: fill elements
    that hold it are not believed */
    synced: bool,
    /* ADTS */
    fixed: [u8; 3],
    skip_pending: usize,
    error: *const std::ffi::c_char,
    ch: [channel; 2],
    quant: [i32; 1024],
}
unsafe fn tree_build(
    d: *mut ahaac_decoder,
    codes16: *const u16,
    codes32: *const u32,
    lens: *const u8,
    count: i32,
) -> *const hnode {
    let nodes: *mut hnode =
        ((&raw mut (*d).pool) as *mut hnode).wrapping_offset((*d).pool_used as isize);
    let mut used: i32 = 1;
    (*nodes).node[0] = {
        let slot = &raw mut (*nodes).node[1];
        *slot = 0i16;
        *slot
    };
    for v in 0..count {
        let code: u32 = if !codes16.is_null() {
            (*codes16.wrapping_offset(v as isize)) as u32
        } else {
            *codes32.wrapping_offset(v as isize)
        };
        let mut n: i32 = 0;
        {
            let mut b: i32 = ((*lens.wrapping_offset(v as isize)) as i32) - 1;
            while b >= 0 {
                let bit: i32 = ((code >> b) & 1u32) as i32;
                if b == 0 {
                    (*nodes.wrapping_offset(n as isize)).node[bit as usize] = (!v) as i16;
                } else {
                    if ((*nodes.wrapping_offset(n as isize)).node[bit as usize] as i32) == 0 {
                        (*nodes.wrapping_offset(n as isize)).node[bit as usize] = used as i16;
                        (*nodes.wrapping_offset(used as isize)).node[0] = {
                            let slot = &raw mut (*nodes.wrapping_offset(used as isize)).node[1];
                            *slot = 0i16;
                            *slot
                        };
                        used += 1;
                    }
                    n = (*nodes.wrapping_offset(n as isize)).node[bit as usize] as i32;
                }
                b -= 1;
            }
        }
    }
    (*d).pool_used += used;
    nodes as *const hnode
}

/* The value of the next code word, or -1 for bits that are no code. */
unsafe fn tree_read(nodes: *const hnode, b: *mut reader) -> i32 {
    let mut n: i32 = 0;
    for _ in 0..20 {
        let next: i32 = (*nodes.wrapping_offset(n as isize)).node[get1(b) as usize] as i32;
        if next < 0 {
            return !next;
        }
        if next == 0 {
            return -1;
        }
        n = next;
    }
    -1
}

/* ---- setup -------------------------------------------------------------------- */

/* Modified Bessel function of the first kind, order 0, by its series. */
unsafe fn bessel_i0(x: f64) -> f64 {
    let mut sum: f64 = 1f64;
    let mut term: f64 = 1f64;
    for k in 1..60 {
        term *= ((x / 2f64) / (k as f64)) * ((x / 2f64) / (k as f64));
        sum += term;
    }
    sum
}

/* The rising half of a Kaiser-Bessel derived window of 2n samples. */
unsafe fn kbd_window(w: *mut f32, n: i32, alpha: f64) {
    let mut total: f64 = 0f64;
    let mut running: f64 = 0f64;
    {
        let mut p: i32 = 0;
        while p <= n {
            let r: f64 = ((2f64 * (p as f64)) / (n as f64)) - 1f64;
            total += bessel_i0((std::f64::consts::PI * alpha) * (1f64 - (r * r)).sqrt());
            p += 1;
        }
    }
    for i in 0..n {
        let r: f64 = ((2f64 * (i as f64)) / (n as f64)) - 1f64;
        running += bessel_i0((std::f64::consts::PI * alpha) * (1f64 - (r * r)).sqrt());
        (*w.wrapping_offset(i as isize)) = (running / total).sqrt() as f32;
    }
}

#[no_mangle]
pub unsafe extern "C" fn ahaac_decoder_new() -> *mut ahaac_decoder {
    let d: *mut ahaac_decoder = calloc(1usize, size_of::<ahaac_decoder>()) as *mut ahaac_decoder;
    if d.is_null() {
        return std::ptr::null_mut();
    }
    (*d).sf_book = tree_build(
        d,
        std::ptr::null(),
        (&raw const ahaac_sf_codes) as *const u32,
        (&raw const ahaac_sf_bits) as *const u8,
        121,
    );
    for i in 1..12 {
        (*d).book[i as usize] = tree_build(
            d,
            ahaac_books[i as usize].codes,
            std::ptr::null(),
            ahaac_books[i as usize].bits,
            ahaac_books[i as usize].count as i32,
        );
    }
    for i in 0..1024 {
        (*d).sine_long[i as usize] =
            ((std::f64::consts::PI / 2048f64) * ((i as f64) + 0.5f64)).sin() as f32;
    }
    for i in 0..128 {
        (*d).sine_short[i as usize] =
            ((std::f64::consts::PI / 256f64) * ((i as f64) + 0.5f64)).sin() as f32;
    }
    kbd_window((&raw mut (*d).kbd_long) as *mut f32, 1024, 4f64);
    kbd_window((&raw mut (*d).kbd_short) as *mut f32, 128, 6f64);
    {
        let mut i: i32 = 0;
        while i < (8192 + 16) {
            (*d).pow43[i as usize] = (i as f64).powf(4f64 / 3f64) as f32;
            i += 1;
        }
    }
    for kind in 0..2 {
        let lines: i32 = if kind != 0 { 128 } else { 1024 };
        {
            let mut j: i32 = 0;
            while j < (lines / 2) {
                let angle: f64 =
                    (std::f64::consts::PI * (((8 * j) + 1) as f64)) / (8f64 * (lines as f64));
                (*d).twist_re[kind as usize][j as usize] = (angle).cos() as f32;
                (*d).twist_im[kind as usize][j as usize] = (-(angle).sin()) as f32;
                j += 1;
            }
        }
    }
    for k in 0..256 {
        (*d).fft_cos[k as usize] =
            (((2f64 * std::f64::consts::PI) * (k as f64)) / 512f64).cos() as f32;
        (*d).fft_sin[k as usize] =
            (((2f64 * std::f64::consts::PI) * (k as f64)) / 512f64).sin() as f32;
    }
    for i in 0..512 {
        let mut r: i32 = 0;
        for bit in 0..9 {
            if (i & (1 << bit)) != 0 {
                r |= 256 >> bit;
            }
        }
        (*d).fft_order[i as usize] = r as u16;
    }
    (*d).noise_seed = 523124044u32;
    (*d).sr_index = -1;
    d
}

#[no_mangle]
pub unsafe extern "C" fn ahaac_decoder_free(d: *mut ahaac_decoder) {
    free(d as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahaac_decoder_reset(d: *mut ahaac_decoder) {
    memset(
        ((&raw mut (*d).overlap) as *mut [f32; 1024]) as *mut c_void,
        0,
        size_of::<[[f32; 1024]; 2]>(),
    );
    (*d).prev_shape[0] = {
        let slot = &raw mut (*d).prev_shape[1];
        *slot = 0;
        *slot
    };
    (*d).synced = false;
    (*d).skip_pending = 0usize;
}

#[no_mangle]
pub unsafe extern "C" fn ahaac_decoder_error(d: *const ahaac_decoder) -> *const std::ffi::c_char {
    (*d).error
}

/* ---- the inverse MDCT --------------------------------------------------------- */

/* y[n] = sum of X[k] cos(pi/M (n + 1/2 + M/2)(k + 1/2)) over the M lines, for
n = 0 .. 2M-1, times 1 / (32768 M).

The 2M outputs are a type IV cosine transform of the lines, unfolded. That
transform comes from one complex FFT of M/2 points: pair the lines up as
X[2j] + i X[M-1-2j], turn each by exp(-i pi (8j + 1) / 8M), transform,
turn again, and the real and imaginary parts are its outputs. */
#[no_mangle]
pub unsafe extern "C" fn ahaac_imdct(
    d: *const ahaac_decoder,
    X: *const f32,
    out: *mut f32,
    M: i32,
) {
    let half: i32 = M / 2;
    let kind: i32 = if M == 1024 { 0 } else { 1 };
    let shift: i32 = if kind != 0 { 3 } else { 0 };
    let wr: *const f32 = (&raw const (*d).twist_re[kind as usize]) as *const f32;
    let wi: *const f32 = (&raw const (*d).twist_im[kind as usize]) as *const f32;
    let mut re: [f32; 512] = [0.0; 512];
    let mut im: [f32; 512] = [0.0; 512];
    let mut u: [f32; 1024] = [0.0; 1024];
    for j in 0..half {
        let a: f32 = *X.wrapping_offset((2 * j) as isize);
        let b: f32 = *X.wrapping_offset(((M - 1) - (2 * j)) as isize);
        let k: i32 = ((*d).fft_order[j as usize] as i32) >> shift;
        re[k as usize] =
            (a * (*wr.wrapping_offset(j as isize))) - (b * (*wi.wrapping_offset(j as isize)));
        im[k as usize] =
            (a * (*wi.wrapping_offset(j as isize))) + (b * (*wr.wrapping_offset(j as isize)));
    }
    {
        let mut len: i32 = 2;
        while len <= half {
            let h: i32 = len / 2;
            let step: i32 = 512 / len;
            {
                let mut i: i32 = 0;
                while i < half {
                    for k in 0..h {
                        let c: f32 = (*d).fft_cos[(k * step) as usize];
                        let s: f32 = -(*d).fft_sin[(k * step) as usize];
                        let tr: f32 =
                            (re[((i + k) + h) as usize] * c) - (im[((i + k) + h) as usize] * s);
                        let ti: f32 =
                            (re[((i + k) + h) as usize] * s) + (im[((i + k) + h) as usize] * c);
                        re[((i + k) + h) as usize] = re[(i + k) as usize] - tr;
                        im[((i + k) + h) as usize] = im[(i + k) as usize] - ti;
                        re[(i + k) as usize] += tr;
                        im[(i + k) as usize] += ti;
                    }
                    i += len;
                }
            }
            len <<= 1;
        }
    }
    let scale: f32 = 1f32 / (32768f32 * (M as f32));
    for n in 0..half {
        u[(2 * n) as usize] = ((re[n as usize] * (*wr.wrapping_offset(n as isize)))
            - (im[n as usize] * (*wi.wrapping_offset(n as isize))))
            * scale;
        u[((M - 1) - (2 * n)) as usize] = (-((re[n as usize] * (*wi.wrapping_offset(n as isize)))
            + (im[n as usize] * (*wr.wrapping_offset(n as isize)))))
            * scale;
    }
    for n in 0..half {
        (*out.wrapping_offset(n as isize)) = u[(n + half) as usize];
    }
    {
        let mut n: i32 = half;
        while n < (3 * half) {
            (*out.wrapping_offset(n as isize)) = -u[(((3 * half) - 1) - n) as usize];
            n += 1;
        }
    }
    {
        let mut n: i32 = 3 * half;
        while n < (4 * half) {
            (*out.wrapping_offset(n as isize)) = -u[(n - (3 * half)) as usize];
            n += 1;
        }
    }
}

/* One channel's spectrum to 1024 samples: transform, window by the block
type, and add the second half of the frame before. */
unsafe fn filter_bank(
    d: *mut ahaac_decoder,
    c: i32,
    ch: *const channel,
    pcm: *mut f32,
    stride: i32,
) {
    let ics: *const ics_info = (&raw const (*ch).ics);
    let prev_long: *const f32 = (if (*d).prev_shape[c as usize] != 0 {
        (&raw mut (*d).kbd_long) as *mut f32
    } else {
        (&raw mut (*d).sine_long) as *mut f32
    }) as *const f32;
    let prev_short: *const f32 = (if (*d).prev_shape[c as usize] != 0 {
        (&raw mut (*d).kbd_short) as *mut f32
    } else {
        (&raw mut (*d).sine_short) as *mut f32
    }) as *const f32;
    let cur_long: *const f32 = (if (*ics).window_shape != 0 {
        (&raw mut (*d).kbd_long) as *mut f32
    } else {
        (&raw mut (*d).sine_long) as *mut f32
    }) as *const f32;
    let cur_short: *const f32 = (if (*ics).window_shape != 0 {
        (&raw mut (*d).kbd_short) as *mut f32
    } else {
        (&raw mut (*d).sine_short) as *mut f32
    }) as *const f32;
    let mut y: [f32; 2048] = [0.0; 2048];
    let mut z: [f32; 2048] = [0.0; 2048];
    if (*ics).window_sequence == AHAAC_EIGHT_SHORT {
        /* Eight short blocks, each overlapping the next by half, in the
        middle of the frame. */
        memset(
            ((&raw mut z) as *mut f32) as *mut c_void,
            0,
            size_of::<[f32; 2048]>(),
        );
        for w in 0..8 {
            ahaac_imdct(
                d as *const ahaac_decoder,
                ((&raw const (*ch).coef) as *const f32).wrapping_offset((128 * w) as isize),
                (&raw mut y) as *mut f32,
                128,
            );
            let rise: *const f32 = if w != 0 { cur_short } else { prev_short };
            let at: *mut f32 = ((&raw mut z) as *mut f32)
                .wrapping_offset(448_isize)
                .wrapping_offset((128 * w) as isize);
            for i in 0..128 {
                (*at.wrapping_offset(i as isize)) +=
                    y[i as usize] * (*rise.wrapping_offset(i as isize));
                (*at.wrapping_offset((128 + i) as isize)) +=
                    y[(128 + i) as usize] * (*cur_short.wrapping_offset((127 - i) as isize));
            }
        }
    } else {
        ahaac_imdct(
            d as *const ahaac_decoder,
            (&raw const (*ch).coef) as *const f32,
            (&raw mut y) as *mut f32,
            1024,
        );
        if (*ics).window_sequence == AHAAC_LONG_STOP {
            /* Rises like a short block, late. */
            for n in 0..448 {
                z[n as usize] = 0f32;
            }
            for n in 0..128 {
                z[(448 + n) as usize] =
                    y[(448 + n) as usize] * (*prev_short.wrapping_offset(n as isize));
            }
            for n in 576..1024 {
                z[n as usize] = y[n as usize];
            }
        } else {
            for n in 0..1024 {
                z[n as usize] = y[n as usize] * (*prev_long.wrapping_offset(n as isize));
            }
        }
        if (*ics).window_sequence == AHAAC_LONG_START {
            /* Falls like a short block, early. */
            for n in 1024..1472 {
                z[n as usize] = y[n as usize];
            }
            for n in 0..128 {
                z[(1472 + n) as usize] =
                    y[(1472 + n) as usize] * (*cur_short.wrapping_offset((127 - n) as isize));
            }
            for n in 1600..2048 {
                z[n as usize] = 0f32;
            }
        } else {
            for n in 0..1024 {
                z[(1024 + n) as usize] =
                    y[(1024 + n) as usize] * (*cur_long.wrapping_offset((1023 - n) as isize));
            }
        }
    }
    let held: *mut f32 = (&raw mut (*d).overlap[c as usize]) as *mut f32;
    for n in 0..1024 {
        (*pcm.wrapping_offset((n * stride) as isize)) =
            z[n as usize] + (*held.wrapping_offset(n as isize));
        (*held.wrapping_offset(n as isize)) = z[(1024 + n) as usize];
    }
    (*d).prev_shape[c as usize] = (*ics).window_shape;
}

/* ---- one channel -------------------------------------------------------------- */
unsafe fn read_ics_info(d: *const ahaac_decoder, b: *mut reader, ics: *mut ics_info) -> bool {
    if get1(b) != 0 {
        return false;
    }

    /* reserved */
    (*ics).window_sequence = get(b, 2) as i32;
    (*ics).window_shape = get1(b) as i32;
    (*ics).num_groups = 1;
    (*ics).group_len[0] = 1;
    if (*ics).window_sequence == AHAAC_EIGHT_SHORT {
        (*ics).max_sfb = get(b, 4) as i32;

        /* A 1 bit joins a window to the group of the one before. */
        let grouping: u32 = get(b, 7);
        for i in 0..7 {
            if (grouping & (64u32 >> i)) != 0 {
                (*ics).group_len[((*ics).num_groups - 1) as usize] += 1;
            } else {
                (*ics).group_len[({
                    let slot = &raw mut (*ics).num_groups;
                    let prev = *slot;
                    *slot = prev + 1;
                    prev
                }) as usize] = 1;
            }
        }
        (*ics).num_windows = 8;
        (*ics).bands = (&raw const ahaac_bands_short[(*d).sr_index as usize]);
    } else {
        (*ics).max_sfb = get(b, 6) as i32;
        if get1(b) != 0 {
            return false;
        }

        /* prediction: not part of AAC-LC */
        (*ics).num_windows = 1;
        (*ics).bands = (&raw const ahaac_bands_long[(*d).sr_index as usize]);
    }
    (*ics).max_sfb <= (*(*ics).bands).count
}

/* Reads one channel: code books, scale factors, pulses, noise shaping
filters and spectrum, leaving the scaled spectrum in ch->coef. `left` and
`ms_used` are given for the second channel of a pair, whose noise bands may
share the first channel's noise. */
unsafe fn read_channel(
    d: *mut ahaac_decoder,
    b: *mut reader,
    ch: *mut channel,
    common_window: bool,
    left: *const channel,
    ms_used: *const [u8; 51],
) -> bool {
    let global_gain: i32 = get(b, 8) as i32;
    if (!common_window) && (!read_ics_info(d as *const ahaac_decoder, b, (&raw mut (*ch).ics))) {
        return false;
    }
    let ics: *const ics_info = (&raw mut (*ch).ics) as *const ics_info;
    let is_short: bool = (*ics).window_sequence == AHAAC_EIGHT_SHORT;
    let swb: *const u16 = (*(*ics).bands).offset;

    /* Sections: runs of bands that share a code book. */
    let run_bits: i32 = if is_short { 3 } else { 5 };
    let run_escape: i32 = (1 << run_bits) - 1;
    {
        let mut g: i32 = 0;
        while g < (*ics).num_groups {
            {
                let mut k: i32 = 0;
                while k < (*ics).max_sfb {
                    let cb: i32 = get(b, 4) as i32;
                    let mut len: i32 = 0;
                    let mut more: i32 = 0;
                    loop {
                        more = get(b, run_bits) as i32;
                        len += more;
                        if !((more == run_escape) && (!over(b as *const reader))) {
                            break;
                        }
                    }
                    if (((cb == 12) || (len == 0)) || ((k + len) > (*ics).max_sfb))
                        || over(b as *const reader)
                    {
                        return false;
                    }
                    for _ in 0..len {
                        (*ch).cb[g as usize][({
                            let slot = &raw mut k;
                            let prev = *slot;
                            *slot = prev + 1;
                            prev
                        }) as usize] = cb as u8;
                    }
                }
            }
            g += 1;
        }
    }

    /* Scale factors, each coded as the difference from the one before of
    its kind: gains, intensity stereo positions, noise levels. */
    let mut gain: i32 = global_gain;
    let mut position: i32 = 0;
    let mut noise: i32 = global_gain - 90;
    let mut first_noise: bool = true;
    {
        let mut g: i32 = 0;
        while g < (*ics).num_groups {
            {
                let mut k: i32 = 0;
                while k < (*ics).max_sfb {
                    let cb: i32 = (*ch).cb[g as usize][k as usize] as i32;
                    if cb == AHAAC_ZERO {
                        (*ch).scale[g as usize][k as usize] = 0f32;
                        k += 1;
                        continue;
                    }
                    let mut diff: i32 = 0;
                    if (cb == AHAAC_NOISE) && first_noise {
                        first_noise = false;
                        diff = (get(b, 9) as i32) - 256;
                    } else {
                        diff = tree_read((*d).sf_book, b);
                        if diff < 0 {
                            return false;
                        }
                        diff -= 60;
                    }
                    if (cb == AHAAC_INTENSITY) || (cb == AHAAC_INTENSITY2) {
                        position += diff;
                        let p: i32 = position.clamp(-155, 100);
                        (*ch).scale[g as usize][k as usize] =
                            (2f64).powf((-0.25f64) * (p as f64)) as f32;
                    } else {
                        if cb == AHAAC_NOISE {
                            noise += diff;
                            let n: i32 = noise.clamp(-100, 155);
                            (*ch).scale[g as usize][k as usize] =
                                (2f64).powf(0.25f64 * (n as f64)) as f32;
                        } else {
                            gain += diff;
                            if !(0..=255).contains(&gain) {
                                return false;
                            }
                            (*ch).scale[g as usize][k as usize] =
                                (2f64).powf(0.25f64 * ((gain - 100) as f64)) as f32;
                        }
                    }
                    k += 1;
                }
            }
            g += 1;
        }
    }
    (*ch).pulses = get1(b) != 0u32;
    if (*ch).pulses {
        if is_short {
            return false;
        }
        (*ch).pulse_count = (get(b, 2) as i32) + 1;
        (*ch).pulse_start = get(b, 6) as i32;
        if (*ch).pulse_start >= (*(*ics).bands).count {
            return false;
        }
        {
            let mut i: i32 = 0;
            while i < (*ch).pulse_count {
                (*ch).pulse_offset[i as usize] = get(b, 5) as i32;
                (*ch).pulse_amp[i as usize] = get(b, 4) as i32;
                i += 1;
            }
        }
    }
    (*ch).tns = get1(b) != 0u32;
    if (*ch).tns {
        {
            let mut w: i32 = 0;
            while w < (*ics).num_windows {
                (*ch).tns_filters[w as usize] = get(b, if is_short { 1 } else { 2 }) as i32;
                if (*ch).tns_filters[w as usize] == 0 {
                    w += 1;
                    continue;
                }
                let resolution: i32 = (get1(b) as i32) + 3;
                {
                    let mut f: i32 = 0;
                    while f < (*ch).tns_filters[w as usize] {
                        (*ch).tns_length[w as usize][f as usize] =
                            get(b, if is_short { 4 } else { 6 }) as i32;
                        let order: i32 = {
                            let slot = &raw mut (*ch).tns_order[w as usize][f as usize];
                            *slot = get(b, if is_short { 3 } else { 5 }) as i32;
                            *slot
                        };
                        if order > (if is_short { 7 } else { 12 }) {
                            return false;
                        }
                        if order == 0 {
                            f += 1;
                            continue;
                        }
                        (*ch).tns_backward[w as usize][f as usize] = get1(b) as i32;
                        let bits: i32 = resolution - (get1(b) as i32);

                        /* The coefficients are quantized reflection values; the
                        filter's direct form is built up from them step by step. */
                        let fac: f64 = (((1 << (resolution - 1)) as f64) - 0.5f64)
                            / (std::f64::consts::PI / 2f64);
                        let fac_m: f64 = (((1 << (resolution - 1)) as f64) + 0.5f64)
                            / (std::f64::consts::PI / 2f64);
                        let mut a: [f64; 13] = [0.0; 13];
                        let mut next: [f64; 13] = [0.0; 13];
                        a[0] = 1f64;
                        {
                            let mut m: i32 = 1;
                            while m <= order {
                                let mut v: i32 = get(b, bits) as i32;
                                if (v & (1 << (bits - 1))) != 0 {
                                    v -= 1 << bits;
                                }
                                let r: f64 =
                                    ((v as f64) / (if v >= 0 { fac } else { fac_m })).sin();
                                for i in 1..m {
                                    next[i as usize] = a[i as usize] + (r * a[(m - i) as usize]);
                                }
                                for i in 1..m {
                                    a[i as usize] = next[i as usize];
                                }
                                a[m as usize] = r;
                                m += 1;
                            }
                        }
                        {
                            let mut i: i32 = 1;
                            while i <= order {
                                (*ch).tns_lpc[w as usize][f as usize][i as usize] =
                                    a[i as usize] as f32;
                                i += 1;
                            }
                        }
                        f += 1;
                    }
                }
                w += 1;
            }
        }
    }
    if get1(b) != 0 {
        return false;
    }

    /* gain control: not part of AAC-LC */

    /* The spectrum, as whole numbers. In a group of short windows each
    band's lines come window after window. */
    let quant: *mut i32 = (&raw mut (*d).quant) as *mut i32;
    memset(
        quant as *mut c_void,
        0,
        (1024usize).wrapping_mul(size_of::<i32>()),
    );
    {
        let mut g: i32 = 0;
        let mut win: i32 = 0;
        while g < (*ics).num_groups {
            {
                let mut k: i32 = 0;
                while k < (*ics).max_sfb {
                    let cb: i32 = (*ch).cb[g as usize][k as usize] as i32;
                    if (cb == AHAAC_ZERO) || (cb > AHAAC_ESCAPE) {
                        k += 1;
                        continue;
                    }
                    let book: *const ahaac_book = (&raw const ahaac_books[cb as usize]);
                    let width: i32 = ((*swb.wrapping_offset((k + 1) as isize)) as i32)
                        - ((*swb.wrapping_offset(k as isize)) as i32);
                    {
                        let mut w: i32 = 0;
                        while w < (*ics).group_len[g as usize] {
                            let line: *mut i32 = quant
                                .wrapping_offset(((win + w) * 128) as isize)
                                .wrapping_offset(
                                    ((*swb.wrapping_offset(k as isize)) as i32) as isize,
                                );
                            {
                                let mut i: i32 = 0;
                                while i < width {
                                    let mut index: i32 = tree_read((*d).book[cb as usize], b);
                                    let mut v: [i32; 4] = [0; 4];
                                    if index < 0 {
                                        return false;
                                    }
                                    {
                                        let mut j: i32 = ((*book).dim as i32) - 1;
                                        while j >= 0 {
                                            v[j as usize] = (index % ((*book).mod_ as i32))
                                                + ((*book).low as i32);
                                            index /= (*book).mod_ as i32;
                                            j -= 1;
                                        }
                                    }
                                    if (*book).sign_bits != 0 {
                                        {
                                            let mut j: i32 = 0;
                                            while j < ((*book).dim as i32) {
                                                if (v[j as usize] != 0) && (get1(b) != 0) {
                                                    v[j as usize] = -v[j as usize];
                                                }
                                                j += 1;
                                            }
                                        }
                                    }
                                    if cb == AHAAC_ESCAPE {
                                        /* 16 stands for a bigger number: n one bits, a zero,
                                        then n + 4 bits to add to 2^(n + 4). */
                                        for j in 0..2 {
                                            if (v[j as usize] != 16) && (v[j as usize] != (-16)) {
                                                continue;
                                            }
                                            let mut n: i32 = 0;
                                            while get1(b) != 0 {
                                                if ({
                                                    let slot = &raw mut n;
                                                    let prev = *slot;
                                                    *slot = prev + 1;
                                                    *slot
                                                }) > 8
                                                {
                                                    return false;
                                                }
                                            }
                                            let big: i32 = (1 << (n + 4)) + (get(b, n + 4) as i32);
                                            v[j as usize] =
                                                if v[j as usize] < 0 { -big } else { big };
                                        }
                                    }
                                    {
                                        let mut j: i32 = 0;
                                        while j < ((*book).dim as i32) {
                                            (*line.wrapping_offset((i + j) as isize)) =
                                                v[j as usize];
                                            j += 1;
                                        }
                                    }
                                    i += (*book).dim as i32;
                                }
                            }
                            w += 1;
                        }
                    }
                    k += 1;
                }
            }
            if over(b as *const reader) {
                return false;
            }
            ({
                win += (*ics).group_len[g as usize];
                {
                    let slot = &raw mut g;
                    let prev = *slot;
                    *slot = prev + 1;
                    prev
                }
            });
        }
    }
    if (*ch).pulses {
        let mut k: i32 = (*swb.wrapping_offset((*ch).pulse_start as isize)) as i32;
        let mut band: i32 = (*ch).pulse_start;
        {
            let mut i: i32 = 0;
            while i < (*ch).pulse_count {
                k += (*ch).pulse_offset[i as usize];
                if k >= 1024 {
                    return false;
                }
                while ((band + 1) < (*(*ics).bands).count)
                    && (((*swb.wrapping_offset((band + 1) as isize)) as i32) <= k)
                {
                    band += 1;
                }
                let cb: i32 = if band < (*ics).max_sfb {
                    (*ch).cb[0][band as usize] as i32
                } else {
                    AHAAC_ZERO
                };
                if (cb == AHAAC_ZERO) || (cb > AHAAC_ESCAPE) {
                    i += 1;
                    continue;
                }
                if (*quant.wrapping_offset(k as isize)) > 0 {
                    (*quant.wrapping_offset(k as isize)) += (*ch).pulse_amp[i as usize];
                } else {
                    (*quant.wrapping_offset(k as isize)) -= (*ch).pulse_amp[i as usize];
                }
                i += 1;
            }
        }
    }

    /* Whole numbers to lines: n^(4/3) times the band's gain. A noise band
    gets random lines, scaled to the level the stream gives. */
    memset(
        ((&raw mut (*ch).coef) as *mut f32) as *mut c_void,
        0,
        size_of::<[f32; 1024]>(),
    );
    {
        let mut g: i32 = 0;
        let mut win: i32 = 0;
        while g < (*ics).num_groups {
            {
                let mut k: i32 = 0;
                while k < (*ics).max_sfb {
                    let cb: i32 = (*ch).cb[g as usize][k as usize] as i32;
                    let width: i32 = ((*swb.wrapping_offset((k + 1) as isize)) as i32)
                        - ((*swb.wrapping_offset(k as isize)) as i32);
                    let scale: f32 = (*ch).scale[g as usize][k as usize];
                    if ((cb == AHAAC_ZERO) || (cb == AHAAC_INTENSITY)) || (cb == AHAAC_INTENSITY2) {
                        k += 1;
                        continue;
                    }
                    {
                        let mut w: i32 = 0;
                        while w < (*ics).group_len[g as usize] {
                            let at: i32 =
                                ((win + w) * 128) + ((*swb.wrapping_offset(k as isize)) as i32);
                            let line: *mut f32 =
                                ((&raw mut (*ch).coef) as *mut f32).wrapping_offset(at as isize);
                            if cb != AHAAC_NOISE {
                                for i in 0..width {
                                    let q: i32 = *quant.wrapping_offset((at + i) as isize);
                                    (*line.wrapping_offset(i as isize)) = if q < 0 {
                                        (-(*d).pow43[(-q) as usize]) * scale
                                    } else {
                                        (*d).pow43[q as usize] * scale
                                    };
                                }
                            } else {
                                if (((!left.is_null())
                                    && (((*ms_used.wrapping_offset(g as isize))[k as usize]
                                        as i32)
                                        != 0))
                                    && (((*left).cb[g as usize][k as usize] as i32) == AHAAC_NOISE))
                                    && ((*left).scale[g as usize][k as usize] > 0f32)
                                {
                                    /* Marked to share the first channel's noise. */
                                    let ratio: f32 = scale / (*left).scale[g as usize][k as usize];
                                    for i in 0..width {
                                        (*line.wrapping_offset(i as isize)) =
                                            (*left).coef[(at + i) as usize] * ratio;
                                    }
                                } else {
                                    let mut energy: f32 = 0f32;
                                    for i in 0..width {
                                        (*d).noise_seed = (*d)
                                            .noise_seed
                                            .wrapping_mul(1664525u32)
                                            .wrapping_add(1013904223u32);
                                        (*line.wrapping_offset(i as isize)) =
                                            ((*d).noise_seed as i32) as f32;
                                        energy += (*line.wrapping_offset(i as isize))
                                            * (*line.wrapping_offset(i as isize));
                                    }
                                    let fit: f32 = scale / ((energy as f64).sqrt() as f32);
                                    for i in 0..width {
                                        (*line.wrapping_offset(i as isize)) *= fit;
                                    }
                                }
                            }
                            w += 1;
                        }
                    }
                    k += 1;
                }
            }
            ({
                win += (*ics).group_len[g as usize];
                {
                    let slot = &raw mut g;
                    let prev = *slot;
                    *slot = prev + 1;
                    prev
                }
            });
        }
    }
    true
}

/* Temporal noise shaping: an all-pole filter run along the spectrum, up or
down, over the bands the stream names. */
unsafe fn apply_tns(d: *const ahaac_decoder, ch: *mut channel) {
    let ics: *const ics_info = (&raw mut (*ch).ics) as *const ics_info;
    let is_short: bool = (*ics).window_sequence == AHAAC_EIGHT_SHORT;
    let swb: *const u16 = (*(*ics).bands).offset;
    let mut limit: i32 = if is_short {
        ahaac_tns_max_short[(*d).sr_index as usize] as i32
    } else {
        ahaac_tns_max_long[(*d).sr_index as usize] as i32
    };
    if limit > (*ics).max_sfb {
        limit = (*ics).max_sfb;
    }
    {
        let mut w: i32 = 0;
        while w < (*ics).num_windows {
            let mut bottom: i32 = (*(*ics).bands).count;
            {
                let mut f: i32 = 0;
                while f < (*ch).tns_filters[w as usize] {
                    let top: i32 = bottom;
                    let order: i32 = (*ch).tns_order[w as usize][f as usize];
                    bottom = top - (*ch).tns_length[w as usize][f as usize];
                    if bottom < 0 {
                        bottom = 0;
                    }
                    if order == 0 {
                        f += 1;
                        continue;
                    }
                    let start: i32 = (*swb
                        .wrapping_offset((if bottom < limit { bottom } else { limit }) as isize))
                        as i32;
                    let end: i32 = (*swb
                        .wrapping_offset((if top < limit { top } else { limit }) as isize))
                        as i32;
                    let size: i32 = end - start;
                    if size <= 0 {
                        f += 1;
                        continue;
                    }
                    let step: i32 = if (*ch).tns_backward[w as usize][f as usize] != 0 {
                        -1
                    } else {
                        1
                    };
                    let x: *mut f32 = ((&raw mut (*ch).coef) as *mut f32)
                        .wrapping_offset((w * 128) as isize)
                        .wrapping_offset((if step < 0 { end - 1 } else { start }) as isize);
                    let a: *const f32 = ((&raw mut (*ch).tns_lpc[w as usize][f as usize])
                        as *mut f32) as *const f32;
                    for m in 0..size {
                        let mut y: f32 = *x.wrapping_offset((m * step) as isize);
                        {
                            let mut i: i32 = 1;
                            while (i <= order) && (i <= m) {
                                y -= (*a.wrapping_offset(i as isize))
                                    * (*x.wrapping_offset(((m - i) * step) as isize));
                                i += 1;
                            }
                        }
                        (*x.wrapping_offset((m * step) as isize)) = y;
                    }
                    f += 1;
                }
            }
            w += 1;
        }
    }
}

/* ---- frames ------------------------------------------------------------------- */

/* A program config element: the channels of a stream whose configuration is
not one of the standard ones. Returns their number, 0 when the bits ran
out. */
unsafe fn read_program_config(b: *mut reader) -> i32 {
    get(b, (4 + 2) + 4);
    let mut count: [i32; 4] = [0; 4];
    let mut channels: i32 = 0;
    for i in 0..3 {
        count[i as usize] = get(b, 4) as i32;
    }
    count[3] = get(b, 2) as i32;
    let assoc: i32 = get(b, 3) as i32;
    let coupling: i32 = get(b, 4) as i32;
    if get1(b) != 0 {
        get(b, 4);
    }
    if get1(b) != 0 {
        get(b, 4);
    }
    if get1(b) != 0 {
        get(b, 3);
    }
    for i in 0..3 {
        {
            let mut j: i32 = 0;
            while j < count[i as usize] {
                channels += if get1(b) != 0 { 2 } else { 1 };
                get(b, 4);
                j += 1;
            }
        }
    }
    channels += count[3];
    get(b, ((4 * count[3]) + (4 * assoc)) + (5 * coupling));
    (*b).pos = (*b).pos.wrapping_add(7usize) & (!7usize);
    let comment: i32 = get(b, 8) as i32;
    ({
        let slot = &raw mut (*b).pos;
        *slot = (*slot).wrapping_add((comment as usize).wrapping_mul(8usize));
    });
    if over(b as *const reader) {
        0
    } else {
        channels
    }
}

unsafe fn unsupported(d: *mut ahaac_decoder, why: *const std::ffi::c_char) {
    (*d).error = why;
}

/* Decodes one raw data block. Returns the channels written to pcm, 0 when
the block is damaged or of a kind not handled. */
unsafe fn decode_block(d: *mut ahaac_decoder, data: *const u8, len: usize, pcm: *mut f32) -> i32 {
    let mut b: reader = reader {
        p: data,
        bits: len.wrapping_mul(8usize),
        pos: 0usize,
    };
    let mut channels: i32 = 0;
    let mut common: bool = false;
    let mut ms_used: [[u8; 51]; 8] = [[0; 51]; 8];
    let mut ms_present: i32 = 0;
    {
        loop {
            if over((&raw mut b) as *const reader) {
                return 0;
            }
            let id: i32 = if b.pos.wrapping_add(3usize) > b.bits {
                7
            } else {
                get((&raw mut b), 3) as i32
            };
            if id == 7 {
                break;
            }

            /* end */
            if (id == 0) || (id == 1) {
                /* A single channel or a pair. */
                if channels != 0 {
                    unsupported(
                        d,
                        c"AAC with more than two channels is not supported".as_ptr(),
                    );
                    return 0;
                }
                get((&raw mut b), 4);
                if id == 0 {
                    if !read_channel(
                        d,
                        (&raw mut b),
                        (&raw mut (*d).ch[0]),
                        false,
                        std::ptr::null(),
                        std::ptr::null(),
                    ) {
                        return 0;
                    }
                    channels = 1;
                    continue;
                }
                common = get1(&raw mut b) != 0u32;
                ms_present = 0;
                memset(
                    ((&raw mut ms_used) as *mut [u8; 51]) as *mut c_void,
                    0,
                    size_of::<[[u8; 51]; 8]>(),
                );
                if common {
                    if !read_ics_info(
                        d as *const ahaac_decoder,
                        (&raw mut b),
                        (&raw mut (*d).ch[0].ics),
                    ) {
                        return 0;
                    }
                    (*d).ch[1].ics = (*d).ch[0].ics;
                    ms_present = get((&raw mut b), 2) as i32;
                    if ms_present == 3 {
                        return 0;
                    }
                    {
                        let mut g: i32 = 0;
                        while g < (*d).ch[0].ics.num_groups {
                            {
                                let mut k: i32 = 0;
                                while k < (*d).ch[0].ics.max_sfb {
                                    ms_used[g as usize][k as usize] = (((ms_present == 2)
                                        || ((ms_present == 1) && (get1(&raw mut b) != 0)))
                                        as i32)
                                        as u8;
                                    k += 1;
                                }
                            }
                            g += 1;
                        }
                    }
                }
                if !read_channel(
                    d,
                    (&raw mut b),
                    (&raw mut (*d).ch[0]),
                    common,
                    std::ptr::null(),
                    std::ptr::null(),
                ) {
                    return 0;
                }
                if !read_channel(
                    d,
                    (&raw mut b),
                    (&raw mut (*d).ch[1]),
                    common,
                    (if common {
                        (&raw mut (*d).ch[0])
                    } else {
                        std::ptr::null_mut()
                    }) as *const channel,
                    ((&raw mut ms_used) as *mut [u8; 51]) as *const [u8; 51],
                ) {
                    return 0;
                }
                channels = 2;
            } else {
                if id == 4 {
                    /* Data that is not sound. */
                    get((&raw mut b), 4);
                    let align: bool = get1(&raw mut b) != 0u32;
                    let mut count: usize = get((&raw mut b), 8) as usize;
                    if count == (255usize) {
                        count = count.wrapping_add(get((&raw mut b), 8) as usize);
                    }
                    if align {
                        b.pos = b.pos.wrapping_add(7usize) & (!7usize);
                    }
                    b.pos = b.pos.wrapping_add(count.wrapping_mul(8usize));
                } else {
                    if id == 5 {
                        let n: i32 = read_program_config(&raw mut b);
                        if n < 1 {
                            return 0;
                        }
                        if n > 2 {
                            unsupported(
                                d,
                                c"AAC with more than two channels is not supported".as_ptr(),
                            );
                            return 0;
                        }
                    } else {
                        if id == 6 {
                            /* Fill, which is also where HE-AAC keeps its extra data. */
                            let mut count: usize = get((&raw mut b), 4) as usize;
                            if count == 15usize {
                                count = count
                                    .wrapping_add(get((&raw mut b), 8).wrapping_sub(1u32) as usize);
                            }
                            if count != 0 {
                                let kind: u32 = get((&raw mut b), 4);
                                if ((kind == 13u32) || (kind == 14u32)) && (!(*d).no_sbr) {
                                    (*d).sbr = true;
                                }
                                b.pos = b
                                    .pos
                                    .wrapping_add(count.wrapping_mul(8usize).wrapping_sub(4usize));
                            }
                        } else {
                            /* A coupling channel or a low-frequency channel. */
                            unsupported(
                                d,
                                c"AAC with more than two channels is not supported".as_ptr(),
                            );
                            return 0;
                        }
                    }
                }
            }
        }
    }
    if (channels == 0) || over((&raw mut b) as *const reader) {
        return 0;
    }
    if (channels == 2) && common {
        let l: *mut channel = (&raw mut (*d).ch[0]);
        let r: *mut channel = (&raw mut (*d).ch[1]);
        let ics: *const ics_info = (&raw mut (*l).ics) as *const ics_info;
        let swb: *const u16 = (*(*ics).bands).offset;
        {
            let mut g: i32 = 0;
            let mut win: i32 = 0;
            while g < (*ics).num_groups {
                {
                    let mut k: i32 = 0;
                    while k < (*ics).max_sfb {
                        let cb: i32 = (*r).cb[g as usize][k as usize] as i32;
                        let width: i32 = ((*swb.wrapping_offset((k + 1) as isize)) as i32)
                            - ((*swb.wrapping_offset(k as isize)) as i32);
                        let intensity: bool = (cb == AHAAC_INTENSITY) || (cb == AHAAC_INTENSITY2);
                        if (!intensity)
                            && (!((((ms_used[g as usize][k as usize] as i32) != 0)
                                && (cb < AHAAC_NOISE))
                                && (((*l).cb[g as usize][k as usize] as i32) < AHAAC_NOISE)))
                        {
                            k += 1;
                            continue;
                        }

                        /* Intensity: the right channel is the left, scaled, with its
                        sign from the code book and the mid/side flag. */
                        let mut factor: f32 = (*r).scale[g as usize][k as usize];
                        if ((cb == AHAAC_INTENSITY2) as i32)
                            != (((ms_present == 1)
                                && ((ms_used[g as usize][k as usize] as i32) != 0))
                                as i32)
                        {
                            factor = -factor;
                        }
                        {
                            let mut w: i32 = 0;
                            while w < (*ics).group_len[g as usize] {
                                let a: *mut f32 = ((&raw mut (*l).coef) as *mut f32)
                                    .wrapping_offset(((win + w) * 128) as isize)
                                    .wrapping_offset(
                                        ((*swb.wrapping_offset(k as isize)) as i32) as isize,
                                    );
                                let c: *mut f32 = ((&raw mut (*r).coef) as *mut f32)
                                    .wrapping_offset(((win + w) * 128) as isize)
                                    .wrapping_offset(
                                        ((*swb.wrapping_offset(k as isize)) as i32) as isize,
                                    );
                                if intensity {
                                    for i in 0..width {
                                        (*c.wrapping_offset(i as isize)) =
                                            (*a.wrapping_offset(i as isize)) * factor;
                                    }
                                } else {
                                    for i in 0..width {
                                        let mid: f32 = *a.wrapping_offset(i as isize);
                                        let side: f32 = *c.wrapping_offset(i as isize);
                                        (*a.wrapping_offset(i as isize)) = mid + side;
                                        (*c.wrapping_offset(i as isize)) = mid - side;
                                    }
                                }
                                w += 1;
                            }
                        }
                        k += 1;
                    }
                }
                ({
                    win += (*ics).group_len[g as usize];
                    {
                        let slot = &raw mut g;
                        let prev = *slot;
                        *slot = prev + 1;
                        prev
                    }
                });
            }
        }
    }
    for c in 0..channels {
        if (*d).ch[c as usize].tns {
            apply_tns(d as *const ahaac_decoder, (&raw mut (*d).ch[c as usize]));
        }
        filter_bank(
            d,
            c,
            (&raw mut (*d).ch[c as usize]) as *const channel,
            pcm.wrapping_offset(c as isize),
            channels,
        );
    }
    channels
}

unsafe fn fill_frame(
    d: *const ahaac_decoder,
    frame: *mut ahaac_frame,
    channels: i32,
    bytes: usize,
) {
    if frame.is_null() {
        return;
    }
    (*frame).sample_rate = if (*d).sr_index >= 0 {
        ahaac_sample_rates[(*d).sr_index as usize]
    } else {
        0
    };
    (*frame).channels = channels;
    (*frame).samples = if channels != 0 { 1024 } else { 0 };
    (*frame).frame_bytes = bytes as i32;
    (*frame).sbr = (*d).sbr;
    (*frame).ps = (*d).ps;
}

/* A frame that could not be decoded leaves nothing to overlap with. */
unsafe fn drop_frame(d: *mut ahaac_decoder) {
    memset(
        ((&raw mut (*d).overlap) as *mut [f32; 1024]) as *mut c_void,
        0,
        size_of::<[[f32; 1024]; 2]>(),
    );
}

/* ---- raw packets (MP4) -------------------------------------------------------- */
#[no_mangle]
pub unsafe extern "C" fn ahaac_decoder_configure(
    d: *mut ahaac_decoder,
    config: *const u8,
    len: usize,
) -> bool {
    let mut b: reader = reader {
        p: config,
        bits: len.wrapping_mul(8usize),
        pos: 0usize,
    };
    (*d).sbr = {
        let slot = &raw mut (*d).ps;
        *slot = {
            let slot = &raw mut (*d).no_sbr;
            *slot = false;
            *slot
        };
        *slot
    };
    let mut object: i32 = get((&raw mut b), 5) as i32;
    if object == 31 {
        object = 32 + (get((&raw mut b), 6) as i32);
    }
    let sr: i32 = get((&raw mut b), 4) as i32;
    if sr == 15 {
        get((&raw mut b), 24);
    }

    /* a rate spelled out: not one AAC has bands for */
    let mut channels: i32 = get((&raw mut b), 4) as i32;
    let mut sbr: bool = false;
    let mut ps: bool = false;
    let mut stated: bool = false;
    let mut no_sbr: bool = false;
    if (object == 5) || (object == 29) {
        /* HE-AAC stated outright: the rate read above is the plain AAC part's
        own; skip the rate of the extension to reach what is inside. Type
        29 is HE-AAC with parametric stereo. */
        sbr = {
            let slot = &raw mut stated;
            *slot = true;
            *slot
        };
        ps = object == 29;
        if get((&raw mut b), 4) == 15u32 {
            get((&raw mut b), 24);
        }
        object = get((&raw mut b), 5) as i32;
        if object == 31 {
            object = 32 + (get((&raw mut b), 6) as i32);
        }
    }
    (*d).configured = false;
    if over((&raw mut b) as *const reader) || (sr > 12) {
        unsupported(d, c"damaged AAC configuration".as_ptr());
        return false;
    }
    if object != 2 {
        unsupported(
            d,
            if object == 1 {
                c"AAC Main is not supported".as_ptr()
            } else {
                if object == 4 {
                    c"AAC LTP is not supported".as_ptr()
                } else {
                    c"only AAC-LC is supported".as_ptr()
                }
            },
        );
        return false;
    }
    if get1(&raw mut b) != 0 {
        unsupported(d, c"AAC with 960-sample frames is not supported".as_ptr());
        return false;
    }
    if get1(&raw mut b) != 0 {
        get((&raw mut b), 14);
    }

    /* depends on a core coder */
    let extension: bool = get1(&raw mut b) != 0;
    if channels == 0 {
        channels = read_program_config(&raw mut b);
    }
    if !(1..=2).contains(&channels) {
        unsupported(
            d,
            if channels != 0 {
                c"AAC with more than two channels is not supported".as_ptr()
            } else {
                c"damaged AAC configuration".as_ptr()
            },
        );
        return false;
    }
    if extension {
        get1(&raw mut b);
    }

    /* a flag kept for later versions */

    /* HE-AAC stated after the plain AAC settings, where a player that knows
    only AAC-LC stops reading (ISO/IEC 14496-3): sync word 0x2B7,
    type 5, a flag, the full rate, and then perhaps sync word 0x548 and a
    parametric stereo flag. */
    if (((!stated) && (!over((&raw mut b) as *const reader)))
        && (b.bits.wrapping_sub(b.pos) >= 16usize))
        && (get((&raw mut b), 11) == 695u32)
    {
        let mut ext: i32 = get((&raw mut b), 5) as i32;
        if ext == 31 {
            ext = 32 + (get((&raw mut b), 6) as i32);
        }
        let flag: bool = (ext == 5) && (get1(&raw mut b) != 0);

        /* "No SBR" stated outright; settings cut off before the flag say nothing. */
        no_sbr = ((ext == 5) && (!flag)) && (!over((&raw mut b) as *const reader));
        if flag {
            sbr = true;
            if get((&raw mut b), 4) == 15u32 {
                get((&raw mut b), 24);
            }
            if ((!over((&raw mut b) as *const reader)) && (b.bits.wrapping_sub(b.pos) >= 12usize))
                && (get((&raw mut b), 11) == 1352u32)
            {
                ps = get1(&raw mut b) != 0;
            }
        }
    }
    if sr != (*d).sr_index {
        ahaac_decoder_reset(d);
    }
    (*d).sr_index = sr;
    (*d).channel_config = channels;
    (*d).sbr = sbr;
    (*d).ps = ps;
    (*d).no_sbr = no_sbr;
    (*d).configured = true;
    (*d).error = std::ptr::null();
    true
}

#[no_mangle]
pub unsafe extern "C" fn ahaac_decode_packet(
    d: *mut ahaac_decoder,
    data: *const u8,
    len: usize,
    pcm: *mut f32,
    samples: *mut i32,
    frame: *mut ahaac_frame,
) -> bool {
    (*samples) = 0;
    let channels: i32 = if (*d).configured {
        decode_block(d, data, len, pcm)
    } else {
        0
    };
    fill_frame(d as *const ahaac_decoder, frame, channels, len);
    if channels == 0 {
        drop_frame(d);
        return false;
    }
    (*samples) = 1024;
    true
}

/* ---- ADTS --------------------------------------------------------------------- */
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

/* True for the first bytes of an ADTS header; gives the frame's length. */
unsafe fn adts_header(p: *const u8, frame_bytes: *mut usize) -> bool {
    if (((*p) as i32) != 255) || ((((*p.add(1)) as i32) & 246) != 240) {
        return false;
    }
    if ((((*p.add(2)) as i32) >> 2) & 15) > 12 {
        return false;
    }
    (*frame_bytes) = ((((((*p.add(3)) as i32) & 3) as usize) << 11)
        | (((*p.add(4)) as usize) << 3))
        | ((((*p.add(5)) as i32) >> 5) as usize);
    (*frame_bytes)
        >= ((if (((*p.add(1)) as i32) & 1) != 0 {
            7u32
        } else {
            9u32
        }) as usize)
}

/* The header fields that stay the same from frame to frame. */
unsafe fn same_stream(p: *const u8, fixed: *const u8) -> bool {
    ((((*p.add(1)) as i32) == ((*fixed) as i32))
        && ((((*p.add(2)) as i32) & 253) == ((*fixed.add(1)) as i32)))
        && ((((*p.add(3)) as i32) & 192) == ((*fixed.add(2)) as i32))
}

#[no_mangle]
pub unsafe extern "C" fn ahaac_decode(
    d: *mut ahaac_decoder,
    data: *const u8,
    len: usize,
    eof: bool,
    pcm: *mut f32,
    samples: *mut i32,
    frame: *mut ahaac_frame,
) -> usize {
    (*samples) = 0;
    if !frame.is_null() {
        fill_frame(d as *const ahaac_decoder, frame, 0, 0usize);
    }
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
    let mut frame_bytes: usize = 0usize;
    {
        loop {
            if pos.wrapping_add(7usize) > len {
                /* No frame here. Keep the last bytes: a header may start there. */
                if eof {
                    return len;
                }
                return if len > 6usize {
                    len.wrapping_sub(6usize)
                } else {
                    0usize
                };
            }
            let p: *const u8 = data.wrapping_add(pos);
            if !(*d).synced {
                let tag: usize = id3v2_size(p, len.wrapping_sub(pos));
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
            if !adts_header(p, (&raw mut frame_bytes)) {
                pos = pos.wrapping_add(1);
                continue;
            }
            let trusted: bool =
                (*d).synced && same_stream(p, ((&raw mut (*d).fixed) as *mut u8) as *const u8);
            if pos.wrapping_add(frame_bytes) > len {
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
            if !trusted {
                /* A false sync is unlikely to be followed by a matching header. */
                let mut fixed: [u8; 3] = [
                    (*p.add(1)),
                    ((((*p.add(2)) as i32) & 253) as u8),
                    ((((*p.add(3)) as i32) & 192) as u8),
                ];
                let next: usize = pos.wrapping_add(frame_bytes);
                let mut next_bytes: usize = 0;
                if next.wrapping_add(7usize) <= len {
                    if (!adts_header(data.wrapping_add(next), (&raw mut next_bytes)))
                        || (!same_stream(
                            data.wrapping_add(next),
                            ((&raw mut fixed) as *mut u8) as *const u8,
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
    let p: *const u8 = data.wrapping_add(pos);
    let sr: i32 = (((*p.add(2)) as i32) >> 2) & 15;
    if ((!(*d).synced) || (!same_stream(p, ((&raw mut (*d).fixed) as *mut u8) as *const u8)))
        || (sr != (*d).sr_index)
    {
        ahaac_decoder_reset(d);
    }
    (*d).synced = true;
    (*d).fixed[0] = *p.add(1);
    (*d).fixed[1] = (((*p.add(2)) as i32) & 253) as u8;
    (*d).fixed[2] = (((*p.add(3)) as i32) & 192) as u8;
    (*d).sr_index = sr;
    (*d).configured = false;
    let head: usize = (if (((*p.add(1)) as i32) & 1) != 0 {
        7
    } else {
        9
    }) as usize;
    let mut channels: i32 = 0;
    if (((*p.add(2)) as i32) >> 6) != 1 {
        unsupported(
            d,
            if (((*p.add(2)) as i32) >> 6) == 0 {
                c"AAC Main is not supported".as_ptr()
            } else {
                c"only AAC-LC is supported".as_ptr()
            },
        );
    } else {
        if (((((*p.add(2)) as i32) & 1) << 2) | (((*p.add(3)) as i32) >> 6)) > 2 {
            unsupported(
                d,
                c"AAC with more than two channels is not supported".as_ptr(),
            );
        } else {
            if (((*p.add(6)) as i32) & 3) == 0 {
                /* one block in the frame, as ever */
                channels =
                    decode_block(d, p.wrapping_add(head), frame_bytes.wrapping_sub(head), pcm);
            }
        }
    }
    fill_frame(d as *const ahaac_decoder, frame, channels, frame_bytes);
    if channels != 0 {
        (*samples) = 1024;
    } else {
        drop_frame(d);
    }
    pos.wrapping_add(frame_bytes)
}
