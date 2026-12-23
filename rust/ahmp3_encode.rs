use super::*;

/* Layer III encoder: polyphase analysis, MDCT with block switching, a
masking model, rate/distortion loops, Huffman coding and the bit
reservoir. Constant and variable bit rate. */

/* One granule of one channel waiting to be coded: its 18 x 32 subband
samples and what the attack detector saw. */
#[repr(C)]
#[derive(Copy, Clone)]
struct granule_in {
    sub: [[f32; 32]; 18],
    energy: [f32; 18],
}

/* per time slot, upper subbands */
#[repr(C)]
#[derive(Copy, Clone)]
struct pending {
    head: [u8; 40],
    /* header and side information */
    head_bytes: i32,
    slot: i32,
}

/* main data bytes this frame carries */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_encoder {
    t: ahmp3_tables,
    lsf: i32,
    sr_index: i32,
    bitrate_index: i32,
    channels_in: i32,
    channels: i32,
    mode: i32,
    granules: i32,
    /* per frame: 2 (MPEG-1) or 1 */
    vbr: i32,
    /* 0 = constant bit rate, else the quality 1..10;
    bitrate_index is then the highest allowed */
    vbr_noise: f64,
    /* how far noise may go over the masking threshold */
    max_reservoir: i32,
    /* bytes main_data_begin can reach back */
    frame_base: i32,
    frame_rest: i32,
    frame_acc: i32,
    /* frame size bookkeeping */
    cutoff: f32,
    /* lowpass, as a fraction of the band */

    /* input and analysis */
    X: [[f32; 512]; 2],
    /* polyphase input history ring buffer */
    X_pos: [i32; 2],
    /* current ring write offset in X */
    input: [[f32; 576]; 2],
    in_len: i32,
    queue: [[granule_in; 2]; 4],
    /* previous, frame granules, lookahead */
    queued: i32,
    prev_block: i32,
    /* block type of the last coded granule */

    /* fast transform tables */
    inv2cos32: [f32; 16],
    inv2cos16: [f32; 8],
    inv2cos8: [f32; 4],
    inv2cos4: [f32; 2],
    mdct18_a: [[f32; 9]; 18],
    /* folded MDCT weights for a[r] = z[8-r] - z[9+r] */
    mdct18_b: [[f32; 9]; 18],
    /* folded MDCT weights for b[r] = z[26-r] + z[27+r] */
    mdct_cos_short: [[f32; 12]; 6],
    /* quantization step lookup tables */
    pow2_q: [f32; 512],
    /* 2^(-3 * step / 16) */
    pow2_r: [f32; 512],
    /* 2^(step / 4) */

    /* masking model */
    ath_long: [f32; 22],
    ath_short: [f32; 13],
    bark_long: [f32; 22],
    bark_short: [f32; 13],
    spread_long: [[f32; 22]; 22],
    spread_short: [[f32; 13]; 13],
    prev_xmin: [[f32; 22]; 4],
    /* left, right, and (variable bit rate) mid, side */
    prev_ms: bool,
    pe_average: f32,
    full_scale: f64,
    /* output */
    frames: [pending; 32],
    frame_count: i32,
    fifo: [u8; 16384],
    /* main data waiting for its frames */
    fifo_len: i32,
    slots_pending: i32,
    /* main data capacity of the queued frames */
    samples_in: i64,
    flushed: i32,
    /* totals for the info frame */
    frames_out: u32,
    bytes_out: u64,
    music_crc: u16,
    /* CRC of every frame written */
    seek: [u64; 256],
    /* byte offset of every seek_stride-th frame */
    seek_count: i32,
    seek_stride: i32,
}
fn fast_log2f(x: f32) -> f32 {
    let bits = x.to_bits();
    let e = ((bits >> 23) as i32 - 127) as f32;
    let m = f32::from_bits((bits & 0x007f_ffff) | 0x3f80_0000);
    e + (-0.34484843 * m + 2.0246658) * m - 1.6748776
}

fn fast_pow2f(x: f32) -> f32 {
    if x < -126.0 {
        return 0.0;
    }
    let x = x.min(126.0);
    let i = x.floor() as i32;
    let f = x - i as f32;
    let p = ((0.0558011 * f + 0.2402265) * f + std::f32::consts::LN_2) * f + 1.0;
    p * f32::from_bits(((i + 127) as u32) << 23)
}

/* CRC-16 with the reflected polynomial 0xA001, as the LAME tag uses. */
unsafe fn crc_a001(mut crc: u16, p: *const u8, n: usize) -> u16 {
    for i in 0usize..n {
        crc = ((crc as i32) ^ ((*p.wrapping_add(i)) as i32)) as u16;
        for _ in 0..8 {
            crc = (if ((crc as i32) & 1) != 0 {
                ((crc as i32) >> 1) ^ 40961
            } else {
                (crc as i32) >> 1
            }) as u16;
        }
    }
    crc
}

/* ---- setup ----------------------------------------------------------------- */
unsafe fn find_index(list: *const i32, n: i32, v: i32) -> i32 {
    for i in 0..n {
        if (*list.wrapping_offset(i as isize)) == v {
            return i;
        }
    }
    -1
}

unsafe fn bark(hz: f64) -> f64 {
    (13f64 * (7.6E-4_f64 * hz).atan()) + (3.5f64 * ((hz / 7500f64) * (hz / 7500f64)).atan())
}

/* Threshold in quiet, dB SPL (Terhardt). */
unsafe fn ath_db(hz: f64) -> f64 {
    let mut f: f64 = hz / 1000f64;
    f = f.clamp(0.02f64, 18f64);
    ((3.64_f64 * (f).powf(-0.8_f64))
        - (6.5f64 * (((-0.6_f64) * (f - 3.3_f64)) * (f - 3.3_f64)).exp()))
        + ((((0.001f64 * f) * f) * f) * f)
}

/* Spreading of masking from a band at bark distance dz (maskee - masker), as
an energy factor. */
unsafe fn spreading(dz: f64) -> f64 {
    let x: f64 = dz + 0.474_f64;
    let db: f64 = (15.81f64 + (7.5f64 * x)) - (17.5f64 * (1f64 + (x * x)).sqrt());
    if db < ((-60) as f64) {
        return 0f64;
    }
    (10f64).powf(db / 10f64)
}

/* Energy of the MDCT lines of a full-scale tone, so levels can be read as
dB SPL with a full-scale tone at 96 dB. */
unsafe fn calibrate(e: *mut ahmp3_encoder) -> f64 {
    let mut slots: [[f32; 32]; 36] = [[0.0; 32]; 36];
    let mut tone_energy: f64 = 0f64;
    let mut saved: [f32; 512] = [0.0; 512];
    let saved_pos: i32 = (*e).X_pos[0];
    memcpy(
        ((&raw mut saved) as *mut f32) as *mut c_void,
        ((&raw mut (*e).X[0]) as *mut f32) as *const c_void,
        size_of::<[f32; 512]>(),
    );
    memset(
        ((&raw mut (*e).X[0]) as *mut f32) as *mut c_void,
        0,
        size_of::<[f32; 512]>(),
    );
    (*e).X_pos[0] = 0;
    {
        let mut n: i32 = 0;
        while n < (4 * 576) {
            let mut x: [f32; 32] = [0.0; 32];
            for i in 0..32 {
                x[i as usize] = ((((2f64 * std::f64::consts::PI) * 1000f64) * ((n + i) as f64))
                    / (ahmp3_sample_rates[(*e).sr_index as usize] as f64))
                    .sin() as f32;
            }
            let mut s: [f32; 32] = [0.0; 32];
            analyze_slot(
                e,
                0,
                ((&raw mut x) as *mut f32) as *const f32,
                (&raw mut s) as *mut f32,
            );
            let slot: i32 = (n / 32) % 36;
            memcpy(
                ((&raw mut slots[slot as usize]) as *mut f32) as *mut c_void,
                ((&raw mut s) as *mut f32) as *const c_void,
                size_of::<[f32; 32]>(),
            );
            n += 32;
        }
    }
    for sb in 0..32 {
        let mut block: [f32; 36] = [0.0; 36];
        let mut out: [f32; 18] = [0.0; 18];
        for i in 0..36 {
            block[i as usize] = slots[i as usize][sb as usize];
        }
        mdct_long(
            e as *const ahmp3_encoder,
            ((&raw mut block) as *mut f32) as *const f32,
            0,
            (&raw mut out) as *mut f32,
        );
        for k in 0..18 {
            tone_energy += (out[k as usize] as f64) * (out[k as usize] as f64);
        }
    }
    memcpy(
        ((&raw mut (*e).X[0]) as *mut f32) as *mut c_void,
        ((&raw mut saved) as *mut f32) as *const c_void,
        size_of::<[f32; 512]>(),
    );
    (*e).X_pos[0] = saved_pos;
    tone_energy
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_encoder_new(c: *const ahmp3_encoder_config) -> *mut ahmp3_encoder {
    if c.is_null() || (((*c).channels != 1) && ((*c).channels != 2)) {
        return std::ptr::null_mut();
    }
    let sr: i32 = find_index(
        (&raw const ahmp3_sample_rates) as *const i32,
        9,
        (*c).sample_rate,
    );
    if sr < 0 {
        return std::ptr::null_mut();
    }
    let lsf: i32 = (sr >= 3) as i32;
    if ((*c).vbr_quality < 0) || ((*c).vbr_quality > 10) {
        return std::ptr::null_mut();
    }

    /* With variable bit rate the bit rate is the most a frame may use, and 0
    means the format's highest. */
    let br: i32 = if ((*c).vbr_quality != 0) && ((*c).bitrate_kbps == 0) {
        14
    } else {
        find_index(
            (&raw const ahmp3_bitrates[lsf as usize]) as *const i32,
            15,
            (*c).bitrate_kbps,
        )
    };
    if br <= 0 {
        return std::ptr::null_mut();
    }
    let channels: i32 = if (((*c).mode as u32) == (AHMP3_MONO as u32)) || ((*c).channels == 1) {
        1
    } else {
        2
    };
    let e: *mut ahmp3_encoder = calloc(1usize, size_of::<ahmp3_encoder>()) as *mut ahmp3_encoder;
    if e.is_null() {
        return std::ptr::null_mut();
    }
    ahmp3_tables_init(&raw mut (*e).t);
    (*e).lsf = lsf;
    (*e).sr_index = sr;
    (*e).bitrate_index = br;
    (*e).channels_in = (*c).channels;
    (*e).channels = channels;
    (*e).mode = if channels == 1 {
        3
    } else {
        if ((*c).mode as u32) == (AHMP3_STEREO as u32) {
            0
        } else {
            1
        }
    };
    (*e).granules = if lsf != 0 { 1 } else { 2 };
    (*e).max_reservoir = if lsf != 0 { 255 } else { 511 };
    let num: i32 = (if lsf != 0 { 72000 } else { 144000 }) * (*c).bitrate_kbps;
    (*e).frame_base = num / (*c).sample_rate;
    (*e).frame_rest = num % (*c).sample_rate;
    (*e).prev_block = 0;
    (*e).seek_stride = 1;
    for k in 0..16 {
        (*e).inv2cos32[k as usize] =
            (0.5f64 / (((((2 * k) + 1) as f64) * std::f64::consts::PI) / 64f64).cos()) as f32;
    }
    for k in 0..8 {
        (*e).inv2cos16[k as usize] =
            (0.5f64 / (((((2 * k) + 1) as f64) * std::f64::consts::PI) / 32f64).cos()) as f32;
    }
    for k in 0..4 {
        (*e).inv2cos8[k as usize] =
            (0.5f64 / (((((2 * k) + 1) as f64) * std::f64::consts::PI) / 16f64).cos()) as f32;
    }
    for k in 0..2 {
        (*e).inv2cos4[k as usize] =
            (0.5f64 / (((((2 * k) + 1) as f64) * std::f64::consts::PI) / 8f64).cos()) as f32;
    }
    for k in 0..18 {
        for r in 0..9 {
            let ang_a: f64 = ((std::f64::consts::PI / 72f64) * (((2 * (8 - r)) + 19) as f64))
                * (((2 * k) + 1) as f64);
            let ang_b: f64 = ((std::f64::consts::PI / 72f64) * (((2 * (26 - r)) + 19) as f64))
                * (((2 * k) + 1) as f64);
            (*e).mdct18_a[k as usize][r as usize] = ((ang_a).cos() / 9f64) as f32;
            (*e).mdct18_b[k as usize][r as usize] = ((ang_b).cos() / 9f64) as f32;
        }
    }
    for k in 0..6 {
        for n in 0..12 {
            (*e).mdct_cos_short[k as usize][n as usize] = ((((std::f64::consts::PI / 24f64)
                * ((((2 * n) + 1) + 6) as f64))
                * (((2 * k) + 1) as f64))
                .cos()
                / 3f64) as f32;
        }
    }
    for i in 0..512 {
        let step: i32 = i - 400;
        (*e).pow2_q[i as usize] = (2f64).powf(((-3f64) * (step as f64)) / 16f64) as f32;
        (*e).pow2_r[i as usize] = (2f64).powf((step as f64) / 4f64) as f32;
    }

    /* Lowpass: fewer bits per channel buy less treble, as other encoders do. */
    let rate: f64 = (*c).sample_rate as f64;
    let per_channel: f64 = (((*c).bitrate_kbps as f64) / (channels as f64))
        * (if (channels == 2) && ((*e).mode == 1) {
            1.25f64
        } else {
            1f64
        });
    let mut hz: f64 = 0.0;
    if per_channel >= 160f64 {
        hz = 20500f64;
    } else {
        if per_channel >= 128f64 {
            hz = 20000f64;
        } else {
            if per_channel >= 112f64 {
                hz = 19500f64;
            } else {
                if per_channel >= 96f64 {
                    hz = 18500f64;
                } else {
                    if per_channel >= 80f64 {
                        hz = 17500f64;
                    } else {
                        if per_channel >= 64f64 {
                            hz = 16500f64;
                        } else {
                            if per_channel >= 56f64 {
                                hz = 15000f64;
                            } else {
                                if per_channel >= 48f64 {
                                    hz = 13500f64;
                                } else {
                                    if per_channel >= 40f64 {
                                        hz = 12000f64;
                                    } else {
                                        if per_channel >= 32f64 {
                                            hz = 10000f64;
                                        } else {
                                            if per_channel >= 24f64 {
                                                hz = 8000f64;
                                            } else {
                                                if per_channel >= 16f64 {
                                                    hz = 5500f64;
                                                } else {
                                                    hz = 3500f64;
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    if (*c).vbr_quality != 0 {
        /* The quality sets the treble kept and how far under the masking
        threshold the noise must stay: 3 dB more for each step up. The
        model is a simple one, so the top settings keep a wide margin. */
        static treble: [i32; 11] = [
            0, 11000, 12500, 14000, 15000, 16000, 17000, 18000, 19000, 19500, 20500,
        ];
        hz = treble[(*c).vbr_quality as usize] as f64;
        (*e).vbr = (*c).vbr_quality;
        (*e).vbr_noise = (10f64).powf((-0.3_f64) * (((*c).vbr_quality - 1) as f64));
    }
    if hz > (rate * 0.48_f64) {
        hz = rate * 0.48_f64;
    }
    (*e).cutoff = (hz / (rate / 2f64)) as f32;
    (*e).full_scale = calibrate(e);
    let sl: *const i16 = (&raw const ahmp3_sfb_long[sr as usize]) as *const i16;
    let ss: *const i16 = (&raw const ahmp3_sfb_short[sr as usize]) as *const i16;
    for b in 0..22 {
        let lo: f64 = ((((*sl.wrapping_offset(b as isize)) as i32) as f64) * rate) / 1152f64;
        let hi: f64 = ((((*sl.wrapping_offset((b + 1) as isize)) as i32) as f64) * rate) / 1152f64;
        (*e).bark_long[b as usize] = bark((lo + hi) / 2f64) as f32;
        let mut m: f64 = 1.0E+9f64;
        {
            let mut j: i32 = (*sl.wrapping_offset(b as isize)) as i32;
            while j < ((*sl.wrapping_offset((b + 1) as isize)) as i32) {
                let db: f64 = ath_db((((j as f64) + 0.5f64) * rate) / 1152f64);
                if db < m {
                    m = db;
                }
                j += 1;
            }
        }
        (*e).ath_long[b as usize] = (((*e).full_scale * (10f64).powf((m - 96f64) / 10f64))
            * ((((*sl.wrapping_offset((b + 1) as isize)) as i32)
                - ((*sl.wrapping_offset(b as isize)) as i32)) as f64))
            as f32;
    }
    for b in 0..13 {
        let lo: f64 = ((((*ss.wrapping_offset(b as isize)) as i32) as f64) * rate) / 384f64;
        let hi: f64 = ((((*ss.wrapping_offset((b + 1) as isize)) as i32) as f64) * rate) / 384f64;
        (*e).bark_short[b as usize] = bark((lo + hi) / 2f64) as f32;
        let mut m: f64 = 1.0E+9f64;
        {
            let mut j: i32 = (*ss.wrapping_offset(b as isize)) as i32;
            while j < ((*ss.wrapping_offset((b + 1) as isize)) as i32) {
                let db: f64 = ath_db((((j as f64) + 0.5f64) * rate) / 384f64);
                if db < m {
                    m = db;
                }
                j += 1;
            }
        }

        /* A short window holds a third of the energy of a long one. */
        (*e).ath_short[b as usize] =
            ((((*e).full_scale / 3f64) * (10f64).powf((m - 96f64) / 10f64))
                * ((((*ss.wrapping_offset((b + 1) as isize)) as i32)
                    - ((*ss.wrapping_offset(b as isize)) as i32)) as f64)) as f32;
    }
    for a in 0..22 {
        for b in 0..22 {
            (*e).spread_long[a as usize][b as usize] =
                spreading(((*e).bark_long[a as usize] - (*e).bark_long[b as usize]) as f64) as f32;
        }
    }
    for a in 0..13 {
        for b in 0..13 {
            (*e).spread_short[a as usize][b as usize] =
                spreading(((*e).bark_short[a as usize] - (*e).bark_short[b as usize]) as f64)
                    as f32;
        }
    }
    for ch in 0..4 {
        for b in 0..22 {
            (*e).prev_xmin[ch as usize][b as usize] = 1E30_f32;
        }
    }
    (*e).pe_average = 0f32;
    e
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_encoder_free(e: *mut ahmp3_encoder) {
    free(e as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_encoder_delay(e: *const ahmp3_encoder) -> i32 {
    let _ = e;

    /* Analysis filter bank (481 - 529 the decoder counts itself) plus one
    granule of MDCT overlap; measured by the tests. */
    528
}

/* ---- analysis filter bank and MDCT --------------------------------------- */

/* Radix-2 fast DCT-III (Lee's algorithm) for the 32-band analysis matrix. */
unsafe fn dct3_2(x: *const f32, y: *mut f32) {
    let t: f32 = (*x.add(1)) * 0.707_106_77_f32;
    (*y) = (*x) + t;
    (*y.add(1)) = (*x) - t;
}

unsafe fn dct3_4(e: *const ahmp3_encoder, x: *const f32, y: *mut f32) {
    let mut ev: [f32; 2] = [(*x), (*x.add(2))];
    let mut od: [f32; 2] = [(*x.add(1)), ((*x.add(1)) + (*x.add(3)))];
    let mut E: [f32; 2] = [0.0; 2];
    let mut O: [f32; 2] = [0.0; 2];
    dct3_2(
        ((&raw mut ev) as *mut f32) as *const f32,
        (&raw mut E) as *mut f32,
    );
    dct3_2(
        ((&raw mut od) as *mut f32) as *const f32,
        (&raw mut O) as *mut f32,
    );
    let t0: f32 = O[0] * (*e).inv2cos4[0];
    let t1: f32 = O[1] * (*e).inv2cos4[1];
    (*y) = E[0] + t0;
    (*y.add(3)) = E[0] - t0;
    (*y.add(1)) = E[1] + t1;
    (*y.add(2)) = E[1] - t1;
}

unsafe fn dct3_8(e: *const ahmp3_encoder, x: *const f32, y: *mut f32) {
    let mut ev: [f32; 4] = [(*x), (*x.add(2)), (*x.add(4)), (*x.add(6))];
    let mut od: [f32; 4] = [
        (*x.add(1)),
        ((*x.add(1)) + (*x.add(3))),
        ((*x.add(3)) + (*x.add(5))),
        ((*x.add(5)) + (*x.add(7))),
    ];
    let mut E: [f32; 4] = [0.0; 4];
    let mut O: [f32; 4] = [0.0; 4];
    dct3_4(
        e,
        ((&raw mut ev) as *mut f32) as *const f32,
        (&raw mut E) as *mut f32,
    );
    dct3_4(
        e,
        ((&raw mut od) as *mut f32) as *const f32,
        (&raw mut O) as *mut f32,
    );
    for k in 0..4 {
        let t: f32 = O[k as usize] * (*e).inv2cos8[k as usize];
        (*y.wrapping_offset(k as isize)) = E[k as usize] + t;
        (*y.wrapping_offset((7 - k) as isize)) = E[k as usize] - t;
    }
}

unsafe fn dct3_16(e: *const ahmp3_encoder, x: *const f32, y: *mut f32) {
    let mut ev: [f32; 8] = [0.0; 8];
    let mut od: [f32; 8] = [0.0; 8];
    let mut E: [f32; 8] = [0.0; 8];
    let mut O: [f32; 8] = [0.0; 8];
    for m in 0..8 {
        ev[m as usize] = *x.wrapping_offset((2 * m) as isize);
    }
    od[0] = *x.add(1);
    for m in 1..8 {
        od[m as usize] = (*x.wrapping_offset(((2 * m) - 1) as isize))
            + (*x.wrapping_offset(((2 * m) + 1) as isize));
    }
    dct3_8(
        e,
        ((&raw mut ev) as *mut f32) as *const f32,
        (&raw mut E) as *mut f32,
    );
    dct3_8(
        e,
        ((&raw mut od) as *mut f32) as *const f32,
        (&raw mut O) as *mut f32,
    );
    for k in 0..8 {
        let t: f32 = O[k as usize] * (*e).inv2cos16[k as usize];
        (*y.wrapping_offset(k as isize)) = E[k as usize] + t;
        (*y.wrapping_offset((15 - k) as isize)) = E[k as usize] - t;
    }
}

unsafe fn dct3_32(e: *const ahmp3_encoder, x: *const f32, y: *mut f32) {
    let mut ev: [f32; 16] = [0.0; 16];
    let mut od: [f32; 16] = [0.0; 16];
    let mut E: [f32; 16] = [0.0; 16];
    let mut O: [f32; 16] = [0.0; 16];
    for m in 0..16 {
        ev[m as usize] = *x.wrapping_offset((2 * m) as isize);
    }
    od[0] = *x.add(1);
    for m in 1..16 {
        od[m as usize] = (*x.wrapping_offset(((2 * m) - 1) as isize))
            + (*x.wrapping_offset(((2 * m) + 1) as isize));
    }
    dct3_16(
        e,
        ((&raw mut ev) as *mut f32) as *const f32,
        (&raw mut E) as *mut f32,
    );
    dct3_16(
        e,
        ((&raw mut od) as *mut f32) as *const f32,
        (&raw mut O) as *mut f32,
    );
    for k in 0..16 {
        let t: f32 = O[k as usize] * (*e).inv2cos32[k as usize];
        (*y.wrapping_offset(k as isize)) = E[k as usize] + t;
        (*y.wrapping_offset((31 - k) as isize)) = E[k as usize] - t;
    }
}

/* 32 new input samples -> one sample per subband (ISO 11172-3 C.1.3). */
unsafe fn analyze_slot(e: *mut ahmp3_encoder, ch: i32, x32: *const f32, out: *mut f32) {
    let X: *mut f32 = (&raw mut (*e).X[ch as usize]) as *mut f32;
    let pos: i32 = ((*e).X_pos[ch as usize] - 32) & 511;
    (*e).X_pos[ch as usize] = pos;
    for i in 0..32 {
        (*X.wrapping_offset(((pos + 31) - i) as isize)) = *x32.wrapping_offset(i as isize);
    }
    let D: *const f32 = ((&raw mut (*e).t.D) as *mut f32) as *const f32;
    let mut Y: [f32; 64] = [0.0; 64];
    for i in 0..64 {
        let s: f32 = ((((((((*D.wrapping_offset(i as isize))
            * (*X.wrapping_offset(((pos + i) & 511) as isize)))
            + ((*D.wrapping_offset((i + 64) as isize))
                * (*X.wrapping_offset((((pos + i) + 64) & 511) as isize))))
            + ((*D.wrapping_offset((i + 128) as isize))
                * (*X.wrapping_offset((((pos + i) + 128) & 511) as isize))))
            + ((*D.wrapping_offset((i + 192) as isize))
                * (*X.wrapping_offset((((pos + i) + 192) & 511) as isize))))
            + ((*D.wrapping_offset((i + 256) as isize))
                * (*X.wrapping_offset((((pos + i) + 256) & 511) as isize))))
            + ((*D.wrapping_offset((i + 320) as isize))
                * (*X.wrapping_offset((((pos + i) + 320) & 511) as isize))))
            + ((*D.wrapping_offset((i + 384) as isize))
                * (*X.wrapping_offset((((pos + i) + 384) & 511) as isize))))
            + ((*D.wrapping_offset((i + 448) as isize))
                * (*X.wrapping_offset((((pos + i) + 448) & 511) as isize)));
        Y[i as usize] = s * (1f32 / 32f32);
    }
    let mut Z: [f32; 32] = [0.0; 32];
    Z[0] = Y[16];
    {
        let mut d: i32 = 1;
        while d <= 16 {
            Z[d as usize] = Y[(16 + d) as usize] + Y[(16 - d) as usize];
            d += 1;
        }
    }
    {
        let mut d: i32 = 17;
        while d <= 31 {
            Z[d as usize] = Y[(16 + d) as usize] - Y[(80 - d) as usize];
            d += 1;
        }
    }
    dct3_32(
        e as *const ahmp3_encoder,
        ((&raw mut Z) as *mut f32) as *const f32,
        out,
    );
}

unsafe fn mdct_long(e: *const ahmp3_encoder, block: *const f32, kind_: i32, out: *mut f32) {
    let w: *const f32 = (&raw const (*e).t.win[kind_ as usize]) as *const f32;
    let mut z: [f32; 36] = [0.0; 36];
    for n in 0..36 {
        z[n as usize] = (*block.wrapping_offset(n as isize)) * (*w.wrapping_offset(n as isize));
    }
    let mut a: [f32; 9] = [0.0; 9];
    let mut b: [f32; 9] = [0.0; 9];
    for r in 0..9 {
        a[r as usize] = z[(8 - r) as usize] - z[(9 + r) as usize];
        b[r as usize] = z[(26 - r) as usize] + z[(27 + r) as usize];
    }
    for k in 0..18 {
        let ca: *const f32 = (&raw const (*e).mdct18_a[k as usize]) as *const f32;
        let cb: *const f32 = (&raw const (*e).mdct18_b[k as usize]) as *const f32;
        let mut s: f32 = 0f32;
        for r in 0..9 {
            s += (a[r as usize] * (*ca.wrapping_offset(r as isize)))
                + (b[r as usize] * (*cb.wrapping_offset(r as isize)));
        }
        (*out.wrapping_offset(k as isize)) = s;
    }
}

/* Three short transforms; out holds window w's coefficient k at 3k + w. */
unsafe fn mdct_short(e: *const ahmp3_encoder, block: *const f32, out: *mut f32) {
    let win: *const f32 = (&raw const (*e).t.win[2]) as *const f32;
    for w in 0..3 {
        let mut z: [f32; 12] = [0.0; 12];
        let src: *const f32 = block.wrapping_add(6).wrapping_offset((6 * w) as isize);
        for n in 0..12 {
            z[n as usize] = (*src.wrapping_offset(n as isize)) * (*win.wrapping_offset(n as isize));
        }
        for k in 0..6 {
            let c: *const f32 = (&raw const (*e).mdct_cos_short[k as usize]) as *const f32;
            let mut s: f32 = 0f32;
            for n in 0..12 {
                s += z[n as usize] * (*c.wrapping_offset(n as isize));
            }
            (*out.wrapping_offset(((3 * k) + w) as isize)) = s;
        }
    }
}

/* Spectrum of one granule, in the order the decoder reads it. */
unsafe fn transform(
    e: *const ahmp3_encoder,
    prev: *const [f32; 32],
    cur: *const [f32; 32],
    block_type: i32,
    xr: *mut f32,
) {
    if block_type != 2 {
        for sb in 0..32 {
            let mut block: [f32; 36] = [0.0; 36];
            for i in 0..18 {
                block[i as usize] = (*prev.wrapping_offset(i as isize))[sb as usize];
                block[(18 + i) as usize] = (*cur.wrapping_offset(i as isize))[sb as usize];
            }
            mdct_long(
                e,
                ((&raw mut block) as *mut f32) as *const f32,
                block_type,
                xr.wrapping_offset((18 * sb) as isize),
            );
        }

        /* Undo the decoder's alias reduction butterflies. */
        for sb in 1..32 {
            for i in 0..8 {
                let lo: f32 = *xr.wrapping_offset((((18 * sb) - 1) - i) as isize);
                let hi: f32 = *xr.wrapping_offset(((18 * sb) + i) as isize);
                (*xr.wrapping_offset((((18 * sb) - 1) - i) as isize)) =
                    (lo * (*e).t.cs[i as usize]) + (hi * (*e).t.ca[i as usize]);
                (*xr.wrapping_offset(((18 * sb) + i) as isize)) =
                    (hi * (*e).t.cs[i as usize]) - (lo * (*e).t.ca[i as usize]);
            }
        }
        return;
    }
    let mut lines: [f32; 576] = [0.0; 576];

    /* by subband: [18 sb + 3k + w] */
    for sb in 0..32 {
        let mut block: [f32; 36] = [0.0; 36];
        for i in 0..18 {
            block[i as usize] = (*prev.wrapping_offset(i as isize))[sb as usize];
            block[(18 + i) as usize] = (*cur.wrapping_offset(i as isize))[sb as usize];
        }
        mdct_short(
            e,
            ((&raw mut block) as *mut f32) as *const f32,
            ((&raw mut lines) as *mut f32).wrapping_offset((18 * sb) as isize),
        );
    }

    /* Short spectrum line f of window w sits at 3f + w; the bitstream wants
    each band's three windows one after another. */
    let ss: *const i16 = (&raw const ahmp3_sfb_short[(*e).sr_index as usize]) as *const i16;
    for b in 0..13 {
        let len: i32 = ((*ss.wrapping_offset((b + 1) as isize)) as i32)
            - ((*ss.wrapping_offset(b as isize)) as i32);
        for w in 0..3 {
            for j in 0..len {
                (*xr.wrapping_offset(
                    (((3 * ((*ss.wrapping_offset(b as isize)) as i32)) + (w * len)) + j) as isize,
                )) = lines[((3 * (((*ss.wrapping_offset(b as isize)) as i32) + j)) + w) as usize];
            }
        }
    }
}

/* ---- input ------------------------------------------------------------------ */

/* Turns one granule of input (576 samples per channel) into subband samples
and measures how sharply its loudness rises. */
unsafe fn analyze_granule(e: *mut ahmp3_encoder, g: *mut granule_in, ch: i32, x: *const f32) {
    for t in 0..18 {
        analyze_slot(
            e,
            ch,
            x.wrapping_offset((32 * t) as isize),
            (&raw mut (*g).sub[t as usize]) as *mut f32,
        );

        /* The decoder negates odd samples of odd subbands; match it here. */
        if (t & 1) != 0 {
            {
                let mut sb: i32 = 1;
                while sb < 32 {
                    (*g).sub[t as usize][sb as usize] = -(*g).sub[t as usize][sb as usize];
                    sb += 2;
                }
            }
        }
        let mut energy: f32 = 0f32;
        for sb in 4..32 {
            energy += (*g).sub[t as usize][sb as usize] * (*g).sub[t as usize][sb as usize];
        }
        (*g).energy[t as usize] = energy;
    }
}

/* True when a sharp rise in loudness happens within the granule, which a
long block would smear into a pre-echo. */
unsafe fn attack(before: *const granule_in, g: *const granule_in) -> bool {
    let mut history: f32 = 0f32;
    for t in 0..18 {
        history += (*before).energy[t as usize];
    }
    history *= 1f32 / 18f32;
    let mut running: f32 = history;
    {
        let mut t: i32 = 0;
        while t < 18 {
            let now: f32 = (((*g).energy[t as usize] + (*g).energy[(t + 1) as usize])
                + (*g).energy[(t + 2) as usize])
                * (1f32 / 3f32);
            if (now > 1E-7_f32) && (now > (12f32 * running)) {
                return true;
            }
            running = (0.6_f32 * running) + (0.4_f32 * now);
            t += 3;
        }
    }
    false
}

/* ---- masking model ---------------------------------------------------------- */
#[repr(C)]
#[derive(Copy, Clone)]
struct mask {
    xmin: [f32; 22],
    /* allowed noise energy per long band */
    xmin_s: [[f32; 3]; 13],
    energy: [f32; 22],
    energy_s: [[f32; 3]; 13],
    pe: f32,
}

/* perceptual entropy: how many bits it wants */
unsafe fn mask_long(e: *mut ahmp3_encoder, ch: i32, xr: *const f32, m: *mut mask) {
    let sl: *const i16 = (&raw const ahmp3_sfb_long[(*e).sr_index as usize]) as *const i16;
    let mut tonal: [f32; 22] = [0.0; 22];
    for b in 0..22 {
        let mut sum: f32 = 0f32;
        let mut log2sum: f32 = 0f32;
        let n: i32 = ((*sl.wrapping_offset((b + 1) as isize)) as i32)
            - ((*sl.wrapping_offset(b as isize)) as i32);
        {
            let mut j: i32 = (*sl.wrapping_offset(b as isize)) as i32;
            while j < ((*sl.wrapping_offset((b + 1) as isize)) as i32) {
                let v: f32 = (*xr.wrapping_offset(j as isize)) * (*xr.wrapping_offset(j as isize));
                sum += v;
                log2sum += fast_log2f(v + 1E-20_f32);
                j += 1;
            }
        }
        (*m).energy[b as usize] = sum;

        /* Spectral flatness: a peaky band is tonal and masks less. */
        let mut t: f32 = 0f32;
        if (n > 1) && (sum > 0f32) {
            let sfm_db: f32 =
                ((log2sum / (n as f32)) - fast_log2f((sum / (n as f32)) + 1E-20_f32)) * 3.010_3_f32;
            t = sfm_db * ((-1f32) / 25f32);
            t = t.clamp(0f32, 1f32);
        }
        tonal[b as usize] = t;
    }
    (*m).pe = 0f32;
    for b in 0..22 {
        let mut spread: f32 = 0f32;
        let sp: *const f32 = ((&raw mut (*e).spread_long[b as usize]) as *mut f32) as *const f32;
        for k in 0..22 {
            spread += (*m).energy[k as usize] * (*sp.wrapping_offset(k as isize));
        }
        let mut offset_db: f32 = (tonal[b as usize] * (14.5f32 + (*e).bark_long[b as usize]))
            + ((1f32 - tonal[b as usize]) * 5.5f32);
        if offset_db < 6f32 {
            offset_db = 6f32;
        }

        /* 10^(-offset_db/10) = 2^(-offset_db * log2(10) / 10) */
        let mut thr: f32 = spread * fast_pow2f(offset_db * (-0.332_192_8_f32));

        /* Pre-echo: the threshold may not jump far above the last one. */
        if thr > (2f32 * (*e).prev_xmin[ch as usize][b as usize]) {
            thr = 2f32 * (*e).prev_xmin[ch as usize][b as usize];
        }
        (*e).prev_xmin[ch as usize][b as usize] = thr;
        if thr < (*e).ath_long[b as usize] {
            thr = (*e).ath_long[b as usize];
        }
        (*m).xmin[b as usize] = thr;
        if (*m).energy[b as usize] > thr {
            (*m).pe += (((((*sl.wrapping_offset((b + 1) as isize)) as i32)
                - ((*sl.wrapping_offset(b as isize)) as i32)) as f32)
                * fast_log2f((*m).energy[b as usize] / thr))
                * 0.5f32;
        }
    }
}

unsafe fn mask_short(e: *mut ahmp3_encoder, ch: i32, xr: *const f32, m: *mut mask) {
    let ss: *const i16 = (&raw const ahmp3_sfb_short[(*e).sr_index as usize]) as *const i16;
    (*m).pe = 0f32;
    for w in 0..3 {
        for b in 0..13 {
            let len: i32 = ((*ss.wrapping_offset((b + 1) as isize)) as i32)
                - ((*ss.wrapping_offset(b as isize)) as i32);
            let mut sum: f32 = 0f32;
            let p: *const f32 = xr
                .wrapping_offset((3 * ((*ss.wrapping_offset(b as isize)) as i32)) as isize)
                .wrapping_offset((w * len) as isize);
            for j in 0..len {
                sum += (*p.wrapping_offset(j as isize)) * (*p.wrapping_offset(j as isize));
            }
            (*m).energy_s[b as usize][w as usize] = sum;
        }
        for b in 0..13 {
            let mut spread: f32 = 0f32;
            let sp: *const f32 =
                ((&raw mut (*e).spread_short[b as usize]) as *mut f32) as *const f32;
            for k in 0..13 {
                spread += (*m).energy_s[k as usize][w as usize] * (*sp.wrapping_offset(k as isize));
            }
            let mut thr: f32 = spread * 0.199_526_24_f32;

            /* 10^(-0.7) */
            if thr < (*e).ath_short[b as usize] {
                thr = (*e).ath_short[b as usize];
            }
            (*m).xmin_s[b as usize][w as usize] = thr;
            if (*m).energy_s[b as usize][w as usize] > thr {
                (*m).pe += (((((*ss.wrapping_offset((b + 1) as isize)) as i32)
                    - ((*ss.wrapping_offset(b as isize)) as i32))
                    as f32)
                    * fast_log2f((*m).energy_s[b as usize][w as usize] / thr))
                    * 0.5f32;
            }
        }
    }

    /* After a short granule the next long one starts its pre-echo memory fresh. */
    for b in 0..22 {
        (*e).prev_xmin[ch as usize][b as usize] = 1E30_f32;
    }
}

/* ---- quantization ----------------------------------------------------------- */
#[repr(C)]
#[derive(Copy, Clone)]
struct qin {
    xr: *const f32,
    abs_xr: [f32; 576],
    xr34: [f32; 576],
    /* |xr|^(3/4) */
    xmax34: f32,
    band_max34: [f32; 39],
    cut: i32,
    /* lines from here up are zeroed (lowpass) */
    b_start: [i32; 39],
    b_end: [i32; 39],
    bands: i32,
}
unsafe fn init_band_lines(e: *const ahmp3_encoder, G: *const ahmp3_gr, q: *mut qin) {
    let sl: *const i16 = (&raw const ahmp3_sfb_long[(*e).sr_index as usize]) as *const i16;
    let ss: *const i16 = (&raw const ahmp3_sfb_short[(*e).sr_index as usize]) as *const i16;
    let mut n: i32 = 0;
    {
        let mut i: i32 = 0;
        while i < (*G).long_end {
            (*q).b_start[n as usize] = (*sl.wrapping_offset(i as isize)) as i32;
            (*q).b_end[n as usize] = (*sl.wrapping_offset((i + 1) as isize)) as i32;
            ({
                i += 1;
                {
                    let slot = &raw mut n;
                    let prev = *slot;
                    *slot = prev + 1;
                    prev
                }
            });
        }
    }
    for b in (*G).short_start..13 {
        let len: i32 = ((*ss.wrapping_offset((b + 1) as isize)) as i32)
            - ((*ss.wrapping_offset(b as isize)) as i32);
        {
            let mut w: i32 = 0;
            while w < 3 {
                (*q).b_start[n as usize] =
                    (3 * ((*ss.wrapping_offset(b as isize)) as i32)) + (w * len);
                (*q).b_end[n as usize] = (*q).b_start[n as usize] + len;
                ({
                    w += 1;
                    {
                        let slot = &raw mut n;
                        let prev = *slot;
                        *slot = prev + 1;
                        prev
                    }
                });
            }
        }
    }
    (*q).bands = n;
}

/* Quarter-step exponent of each scale factor band's step size. */
unsafe fn band_steps(G: *const ahmp3_gr, steps: *mut i32, bands: *mut i32) {
    let shift: i32 = (*G).scalefac_scale + 1;
    let gain: i32 = (*G).global_gain - 210;
    let mut n: i32 = 0;
    {
        let mut i: i32 = 0;
        while i < (*G).long_end {
            (*steps.wrapping_offset(
                ({
                    let slot = &raw mut n;
                    let prev = *slot;
                    *slot = prev + 1;
                    prev
                }) as isize,
            )) = gain
                - ((((*G).sf[i as usize] as i32)
                    + (if (*G).preflag != 0 {
                        ahmp3_pretab[i as usize] as i32
                    } else {
                        0
                    }))
                    << shift);
            i += 1;
        }
    }
    let mut k: i32 = (*G).long_end;
    for _ in (*G).short_start..13 {
        for w in 0..3 {
            (*steps.wrapping_offset(
                ({
                    let slot = &raw mut n;
                    let prev = *slot;
                    *slot = prev + 1;
                    prev
                }) as isize,
            )) = (gain - (8 * (*G).subblock_gain[w as usize]))
                - (((*G).sf[({
                    let slot = &raw mut k;
                    let prev = *slot;
                    *slot = prev + 1;
                    prev
                }) as usize] as i32)
                    << shift);
        }
    }
    (*bands) = n;
}

unsafe fn lookup_q(e: *const ahmp3_encoder, step: i32) -> f32 {
    let idx: i32 = step + 400;
    if (idx as u32) < 512u32 {
        return (*e).pow2_q[idx as usize];
    }
    (2f64).powf(((-3f64) * (step as f64)) / 16f64) as f32
}

unsafe fn lookup_r(e: *const ahmp3_encoder, step: i32) -> f32 {
    let idx: i32 = step + 400;
    if (idx as u32) < 512u32 {
        return (*e).pow2_r[idx as usize];
    }
    (2f64).powf((step as f64) / 4f64) as f32
}

/* Quantizes unsigned magnitudes during the rate/distortion search. Overflow is
rejected upfront per band via band_max34 so the inner loop has no branches.
Signs are applied once the final gain is chosen. */
unsafe fn quantize_mag(e: *const ahmp3_encoder, q: *const qin, G: *mut ahmp3_gr) -> bool {
    let mut steps: [i32; 39] = [0; 39];
    let mut bands: i32 = 0;
    band_steps(
        G as *const ahmp3_gr,
        (&raw mut steps) as *mut i32,
        (&raw mut bands),
    );
    let mut fband: [f32; 39] = [0.0; 39];
    for n in 0..bands {
        let f: f32 = lookup_q(e, steps[n as usize]);
        fband[n as usize] = f;
        if (((*q).band_max34[n as usize] * f) + 0.405_4_f32) > 8206f32 {
            return false;
        }
    }
    let ix: *mut i32 = (&raw mut (*G).ix) as *mut i32;
    let xr34: *const f32 = (&raw const (*q).xr34) as *const f32;
    let cut: i32 = (*q).cut;
    for n in 0..bands {
        let s: i32 = (*q).b_start[n as usize];
        let t: i32 = (*q).b_end[n as usize];
        if s >= cut {
            memset(
                ix.wrapping_offset(s as isize) as *mut c_void,
                0,
                ((t - s) as usize).wrapping_mul(size_of::<i32>()),
            );
            continue;
        }
        let hi: i32 = if t < cut { t } else { cut };
        let f: f32 = fband[n as usize];
        if ((*q).band_max34[n as usize] * f) < 0.594_6_f32 {
            memset(
                ix.wrapping_offset(s as isize) as *mut c_void,
                0,
                ((t - s) as usize).wrapping_mul(size_of::<i32>()),
            );
            continue;
        }
        for j in s..hi {
            (*ix.wrapping_offset(j as isize)) =
                (((*xr34.wrapping_offset(j as isize)) * f) + 0.405_4_f32) as i32;
        }
        if hi < t {
            memset(
                ix.wrapping_offset(hi as isize) as *mut c_void,
                0,
                ((t - hi) as usize).wrapping_mul(size_of::<i32>()),
            );
        }
    }
    true
}

unsafe fn apply_signs(q: *const qin, G: *mut ahmp3_gr) {
    let xr: *const f32 = (*q).xr;
    let ix: *mut i32 = (&raw mut (*G).ix) as *mut i32;
    for j in 0..576 {
        if ((*ix.wrapping_offset(j as isize)) != 0) && ((*xr.wrapping_offset(j as isize)) < 0f32) {
            (*ix.wrapping_offset(j as isize)) = -(*ix.wrapping_offset(j as isize));
        }
    }
}

/* Quantization noise energy per band. */
unsafe fn noise(e: *const ahmp3_encoder, q: *const qin, G: *const ahmp3_gr, out: *mut f32) {
    let mut steps: [i32; 39] = [0; 39];
    let mut bands: i32 = 0;
    band_steps(G, (&raw mut steps) as *mut i32, (&raw mut bands));
    let pow43: *const f32 = (&raw const (*e).t.pow43) as *const f32;
    for n in 0..bands {
        let s: i32 = (*q).b_start[n as usize];
        let t: i32 = (*q).b_end[n as usize];
        let f: f32 = lookup_r(e, steps[n as usize]);
        let mut sum: f32 = 0f32;
        for j in s..t {
            let mut ix: i32 = (*G).ix[j as usize];
            if ix < 0 {
                ix = -ix;
            }
            let d: f32 = (*q).abs_xr[j as usize] - ((*pow43.wrapping_offset(ix as isize)) * f);
            sum += d * d;
        }
        (*out.wrapping_offset(n as isize)) = sum;
    }
}

/* Bits for this granule with its current values: scale factors plus
Huffman data. Also fills in the Huffman side information. */
unsafe fn granule_bits(e: *const ahmp3_encoder, G: *mut ahmp3_gr, best_split: bool) -> i32 {
    if !ahmp3_choose_scalefac_compress(G, (*e).lsf) {
        return 1 << 20;
    }
    ahmp3_part2_bits(G as *const ahmp3_gr, (*e).lsf, false, std::ptr::null())
        + ahmp3_huffman_choose(G, (*e).sr_index, best_split)
}

/* Inner loop: the finest global gain whose bits fit. When a hint from the
previous outer iteration is given, an exponential bracket converges around
it before bisecting. Leaves unsigned magnitudes in G->ix. */
unsafe fn fit_gain(
    e: *const ahmp3_encoder,
    q: *const qin,
    G: *mut ahmp3_gr,
    target: i32,
    min_lo: i32,
    hint: i32,
) -> i32 {
    let mut lo: i32 = min_lo;
    let mut hi: i32 = 255;
    let mut best: i32 = 255;
    let mut best_bits: i32 = 0;
    let mut last_g: i32 = -1;
    if (hint >= min_lo) && (hint <= 255) {
        (*G).global_gain = hint;
        last_g = hint;
        let mut b: i32 = if quantize_mag(e, q, G) {
            granule_bits(e, G, false)
        } else {
            1 << 20
        };
        if b <= target {
            best = hint;
            best_bits = b;
            hi = hint - 1;
            let mut step: i32 = 1;
            while (best - step) >= lo {
                let p: i32 = best - step;
                (*G).global_gain = p;
                last_g = p;
                b = if quantize_mag(e, q, G) {
                    granule_bits(e, G, false)
                } else {
                    1 << 20
                };
                if b <= target {
                    best = p;
                    best_bits = b;
                    hi = p - 1;
                    step <<= 1;
                } else {
                    lo = p + 1;
                    break;
                }
            }
        } else {
            lo = hint + 1;
            let mut step: i32 = 2;
            while lo < hi {
                let mut p: i32 = hint + step;
                if p >= hi {
                    p = hi;
                }
                (*G).global_gain = p;
                last_g = p;
                b = if quantize_mag(e, q, G) {
                    granule_bits(e, G, false)
                } else {
                    1 << 20
                };
                if b <= target {
                    best = p;
                    best_bits = b;
                    hi = p - 1;
                    break;
                }
                lo = p + 1;
                if p == 255 {
                    break;
                }
                step <<= 1;
            }
        }
    }
    while lo <= hi {
        let mid: i32 = (lo + hi) >> 1;
        (*G).global_gain = mid;
        last_g = mid;
        let b: i32 = if quantize_mag(e, q, G) {
            granule_bits(e, G, false)
        } else {
            1 << 20
        };
        if b <= target {
            best = mid;
            best_bits = b;
            hi = mid - 1;
        } else {
            lo = mid + 1;
        }
    }
    (*G).global_gain = best;
    if last_g != best {
        quantize_mag(e, q, G);
        best_bits = granule_bits(e, G, false);
    }
    best_bits
}

/* Gets a granule ready for the loops: |xr|^(3/4) with the lowpass applied,
and its side information cleared. */
unsafe fn prepare(e: *const ahmp3_encoder, xr: *const f32, G: *mut ahmp3_gr, q: *mut qin) {
    (*q).xr = xr;
    (*q).xmax34 = 0f32;
    (*q).cut = if (*G).block_type == 2 {
        576
    } else {
        ((*e).cutoff * 576f32) as i32
    };
    init_band_lines(e, G as *const ahmp3_gr, q);
    for j in 0..576 {
        let a: f32 = (*xr.wrapping_offset(j as isize)).abs();
        (*q).abs_xr[j as usize] = a;
        let s: f32 = (a).sqrt();
        let v: f32 = s * (s).sqrt();
        (*q).xr34[j as usize] = v;
        if (j < (*q).cut) && (v > (*q).xmax34) {
            (*q).xmax34 = v;
        }
    }
    if (*G).block_type == 2 {
        /* Short blocks: the lowpass applies within each window. */
        let ss: *const i16 = (&raw const ahmp3_sfb_short[(*e).sr_index as usize]) as *const i16;
        let cut: i32 = ((*e).cutoff * 192f32) as i32;
        (*q).xmax34 = 0f32;
        for b in 0..13 {
            let len: i32 = ((*ss.wrapping_offset((b + 1) as isize)) as i32)
                - ((*ss.wrapping_offset(b as isize)) as i32);
            for w in 0..3 {
                for j in 0..len {
                    let idx: i32 =
                        ((3 * ((*ss.wrapping_offset(b as isize)) as i32)) + (w * len)) + j;
                    if (((*ss.wrapping_offset(b as isize)) as i32) + j) >= cut {
                        (*q).xr34[idx as usize] = 0f32;
                    } else {
                        if (*q).xr34[idx as usize] > (*q).xmax34 {
                            (*q).xmax34 = (*q).xr34[idx as usize];
                        }
                    }
                }
            }
        }
    }
    {
        let mut n: i32 = 0;
        while n < (*q).bands {
            let s: i32 = (*q).b_start[n as usize];
            let t: i32 = (*q).b_end[n as usize];
            let hi: i32 = if t < (*q).cut { t } else { (*q).cut };
            let mut mx: f32 = 0f32;
            for j in s..hi {
                if (*q).xr34[j as usize] > mx {
                    mx = (*q).xr34[j as usize];
                }
            }
            (*q).band_max34[n as usize] = mx;
            n += 1;
        }
    }
    memset(
        ((&raw mut (*G).sf) as *mut u8) as *mut c_void,
        0,
        size_of::<[u8; 40]>(),
    );
    (*G).scalefac_scale = 0;
    (*G).preflag = 0;
}

unsafe fn silence(e: *const ahmp3_encoder, G: *mut ahmp3_gr) {
    memset(
        ((&raw mut (*G).ix) as *mut i32) as *mut c_void,
        0,
        size_of::<[i32; 576]>(),
    );
    memset(
        ((&raw mut (*G).sf) as *mut u8) as *mut c_void,
        0,
        size_of::<[u8; 40]>(),
    );
    (*G).global_gain = 0;
    (*G).scalefac_scale = 0;
    (*G).part23 = granule_bits(e, G, true);
}

/* Variable bit rate: every band gets the coarsest step that keeps its noise
under the masking threshold, and the granule takes however many bits that
costs, up to max_bits. */
unsafe fn code_granule_vbr(
    e: *mut ahmp3_encoder,
    xr: *const f32,
    m: *const mask,
    G: *mut ahmp3_gr,
    mut max_bits: i32,
) {
    let mut q: qin = std::mem::zeroed();
    prepare(e as *const ahmp3_encoder, xr, G, (&raw mut q));
    if max_bits > 4095 {
        max_bits = 4095;
    }
    if (q.xmax34 == 0f32) || (max_bits < 16) {
        silence(e as *const ahmp3_encoder, G);
        return;
    }
    let bands: i32 = q.bands;
    let mut need: [i32; 39] = [0; 39];
    let mut live: [bool; 39] = [false; 39];
    let counted: i32 = if (*G).long_end == 22 { 21 } else { bands - 3 };

    /* the last band has no scale factor */
    let mut global: i32 = -1;
    for n in 0..bands {
        let s: i32 = q.b_start[n as usize];
        let t: i32 = q.b_end[n as usize];
        let allowed: f32 = ((*e).vbr_noise
            * ((if n < (*G).long_end {
                (*m).xmin[n as usize]
            } else {
                (*m).xmin_s[((*G).short_start + ((n - (*G).long_end) / 3)) as usize]
                    [((n - (*G).long_end) % 3) as usize]
            }) as f64)) as f32;

        /* The largest gain (coarsest step) whose noise stays under the
        threshold. A band quieter than its threshold needs nothing; one
        that cannot get under it takes the finest step its largest value
        allows. */
        let top: f32 = q.band_max34[n as usize];
        let mut finest: i32 = 0;
        if top > 0f32 {
            finest = 210 + (((16f32 / 3f32) * fast_log2f(top / 8205f32)).ceil() as i32);
            if finest < 0 {
                finest = 0;
            }
        }
        let mut lo: i32 = finest;
        let mut hi: i32 = 255;
        let mut best: i32 = finest;
        while lo <= hi {
            let mid: i32 = (lo + hi) >> 1;
            let fq: f32 = lookup_q(e as *const ahmp3_encoder, mid - 210);
            let fr: f32 = lookup_r(e as *const ahmp3_encoder, mid - 210);
            let mut sum: f32 = 0f32;
            {
                let mut j: i32 = s;
                while (j < t) && (sum <= allowed) {
                    if (q.xr34[j as usize] == 0f32) || (j >= q.cut) {
                        j += 1;
                        continue;
                    }

                    /* removed by the lowpass */
                    let v: f32 = (q.xr34[j as usize] * fq) + 0.405_4_f32;
                    if v > 8206f32 {
                        sum = 1E30_f32;
                        break;
                    }
                    let d: f32 = q.abs_xr[j as usize] - ((*e).t.pow43[(v as i32) as usize] * fr);
                    sum += d * d;
                    j += 1;
                }
            }
            if sum <= allowed {
                best = mid;
                lo = mid + 1;
            } else {
                hi = mid - 1;
            }
        }
        live[n as usize] = best < 255;
        need[n as usize] = best;
        if live[n as usize] && (need[n as usize] > global) {
            global = need[n as usize];
        }
    }
    if global < 0 {
        silence(e as *const ahmp3_encoder, G);
        return;
    }
    for n in counted..bands {
        if live[n as usize] && (need[n as usize] < global) {
            global = need[n as usize];
        }
    }

    /* Scale factors make up the difference between the global gain and each
    band's own. When they cannot reach, the global gain comes down and the
    other bands are coded finer than they needed. */
    let mut shift: i32 = 1;
    {
        loop {
            let mut reach: bool = true;
            for n in 0..counted {
                if (live[n as usize] && (need[n as usize] < global))
                    && (((((global - need[n as usize]) + (1 << shift)) - 1) >> shift)
                        > ahmp3_sf_limit(G as *const ahmp3_gr, (*e).lsf, n))
                {
                    reach = false;
                }
            }
            if reach || (shift == 2) {
                break;
            }
            shift += 1;
        }
    }
    for n in 0..counted {
        let cap: i32 =
            need[n as usize] + (ahmp3_sf_limit(G as *const ahmp3_gr, (*e).lsf, n) << shift);
        if live[n as usize] && (cap < global) {
            global = cap;
        }
    }
    (*G).scalefac_scale = shift - 1;
    for n in 0..counted {
        (*G).sf[n as usize] = (if live[n as usize] && (need[n as usize] < global) {
            (((global - need[n as usize]) + (1 << shift)) - 1) >> shift
        } else {
            0
        }) as u8;
    }
    (*G).global_gain = global;
    while (!quantize_mag(e as *const ahmp3_encoder, (&raw mut q) as *const qin, G))
        && ((*G).global_gain < 255)
    {
        (*G).global_gain += 1;
    }
    let mut bits: i32 = granule_bits(e as *const ahmp3_encoder, G, true);
    if bits > max_bits {
        /* More than the frame can carry: coarsen until it fits. */
        fit_gain(
            e as *const ahmp3_encoder,
            (&raw mut q) as *const qin,
            G,
            max_bits,
            0,
            (*G).global_gain,
        );
        bits = granule_bits(e as *const ahmp3_encoder, G, true);
    }
    apply_signs((&raw mut q) as *const qin, G);
    (*G).part23 = bits;
}

/* Outer loop: shapes the noise under the masking threshold by raising the
scale factors of bands that are too noisy, keeping the best attempt. */
unsafe fn code_granule(
    e: *mut ahmp3_encoder,
    xr: *const f32,
    m: *const mask,
    G: *mut ahmp3_gr,
    mut target: i32,
) {
    let mut q: qin = std::mem::zeroed();
    prepare(e as *const ahmp3_encoder, xr, G, (&raw mut q));
    if target > 4095 {
        target = 4095;
    }
    if (q.xmax34 == 0f32) || (target < 16) {
        memset(
            ((&raw mut (*G).ix) as *mut i32) as *mut c_void,
            0,
            size_of::<[i32; 576]>(),
        );
        (*G).global_gain = 0;
        (*G).part23 = granule_bits(e as *const ahmp3_encoder, G, true);
        return;
    }
    let mut xmin: [f32; 39] = [0.0; 39];
    let bands: i32 = q.bands;
    for n in 0..bands {
        if n < (*G).long_end {
            xmin[n as usize] = (*m).xmin[n as usize];
        } else {
            let k: i32 = n - (*G).long_end;
            let b: i32 = (*G).short_start + (k / 3);
            xmin[n as usize] = (*m).xmin_s[b as usize][(k % 3) as usize];
        }
        if xmin[n as usize] < 1E-20_f32 {
            xmin[n as usize] = 1E-20_f32;
        }
    }

    /* Band 21 (12 for short) has no scale factor; its noise is not counted. */
    let counted: i32 = if (*G).long_end == 22 { 21 } else { bands - 3 };

    /* Minimum global_gain below which xmax34 would exceed 8206 with sf=0. */
    let mut min_lo: i32 =
        (210 + (((16f32 / 3f32) * fast_log2f(q.xmax34 / 8205f32)).floor() as i32)) - 1;
    min_lo = min_lo.clamp(0, 255);
    let mut best: ahmp3_gr = *G;
    let mut best_over: i32 = 1 << 30;
    let mut best_over_db: f32 = 1E30_f32;
    let mut hint: i32 = -1;
    let mut stale: i32 = 0;
    for _ in 0..16 {
        fit_gain(
            e as *const ahmp3_encoder,
            (&raw mut q) as *const qin,
            G,
            target,
            min_lo,
            hint,
        );
        hint = (*G).global_gain;
        let mut nz: [f32; 39] = [0.0; 39];
        noise(
            e as *const ahmp3_encoder,
            (&raw mut q) as *const qin,
            G as *const ahmp3_gr,
            (&raw mut nz) as *mut f32,
        );
        let mut over: i32 = 0;
        let mut over_db: f32 = 0f32;
        for n in 0..counted {
            if nz[n as usize] > xmin[n as usize] {
                over += 1;
                over_db += fast_log2f(nz[n as usize] / xmin[n as usize]);
            }
        }
        if (over < best_over) || ((over == best_over) && (over_db < best_over_db)) {
            best = *G;
            best_over = over;
            best_over_db = over_db;
            stale = 0;
        } else {
            if ({
                let slot = &raw mut stale;
                let prev = *slot;
                *slot = prev + 1;
                *slot
            }) >= 3
            {
                break;
            }
        }
        if over == 0 {
            break;
        }

        /* Amplify the noisy bands. */
        let mut changed: bool = false;
        let mut all: bool = true;
        let mut limit: i32 = 0;
        for n in 0..counted {
            if nz[n as usize] > xmin[n as usize] {
                (*G).sf[n as usize] = (*G).sf[n as usize].wrapping_add(1);
                changed = true;
            } else {
                all = false;
            }
        }
        for n in 0..counted {
            if ((*G).sf[n as usize] as i32) > ahmp3_sf_limit(G as *const ahmp3_gr, (*e).lsf, n) {
                limit += 1;
            }
        }
        if limit != 0 {
            if (*G).scalefac_scale != 0 {
                break;
            }

            /* Coarser scale factor steps reach twice as far. */
            (*G).scalefac_scale = 1;
            for n in 0..bands {
                (*G).sf[n as usize] = ((((*G).sf[n as usize] as i32) + 1) / 2) as u8;
            }
            hint = -1;
            stale = 0;
        }
        if (!changed) || all {
            break;
        }
    }
    (*G) = best;
    apply_signs((&raw mut q) as *const qin, G);
    (*G).part23 = granule_bits(e as *const ahmp3_encoder, G, true);
}

/* ---- frames ------------------------------------------------------------------ */
unsafe fn frame_bytes_next(e: *mut ahmp3_encoder, padding: *mut i32) -> i32 {
    (*e).frame_acc += (*e).frame_rest;
    let sr: i32 = ahmp3_sample_rates[(*e).sr_index as usize];
    (*padding) = 0;
    if (*e).frame_acc >= sr {
        (*e).frame_acc -= sr;
        (*padding) = 1;
    }
    (*e).frame_base + (*padding)
}

/* Frame size at a bit rate, with no padding: variable bit rate has no
average to keep. */
unsafe fn vbr_frame_bytes(e: *const ahmp3_encoder, bitrate_index: i32) -> i32 {
    ((if (*e).lsf != 0 { 72000 } else { 144000 })
        * ahmp3_bitrates[(*e).lsf as usize][bitrate_index as usize])
        / ahmp3_sample_rates[(*e).sr_index as usize]
}

/* Moves finished frames to out. A frame is finished once the main data
that fills its slot is known. */
unsafe fn emit(e: *mut ahmp3_encoder, out: *mut u8, cap: usize, all: bool) -> usize {
    let mut written: usize = 0usize;
    let mut used: i32 = 0;
    let mut i: i32 = 0;
    {
        while i < (*e).frame_count {
            let p: *mut pending = (&raw mut (*e).frames[i as usize]);
            if (!all) && (((*e).fifo_len - used) < (*p).slot) {
                break;
            }
            if written
                .wrapping_add((*p).head_bytes as usize)
                .wrapping_add((*p).slot as usize)
                > cap
            {
                break;
            }
            let frame_start: usize = written;
            if (*e).frames_out.is_multiple_of((*e).seek_stride as u32) {
                if (*e).seek_count == 256 {
                    /* Full: keep every other entry and note frames half as often. */
                    for k in 0..128 {
                        (*e).seek[k as usize] = (*e).seek[(2 * k) as usize];
                    }
                    (*e).seek_count = 128;
                    (*e).seek_stride *= 2;
                }
                if (*e).frames_out.is_multiple_of((*e).seek_stride as u32) {
                    (*e).seek[({
                        let slot = &raw mut (*e).seek_count;
                        let prev = *slot;
                        *slot = prev + 1;
                        prev
                    }) as usize] = (*e).bytes_out;
                }
            }
            memcpy(
                out.wrapping_add(written) as *mut c_void,
                ((&raw mut (*p).head) as *mut u8) as *const c_void,
                (*p).head_bytes as usize,
            );
            written = written.wrapping_add((*p).head_bytes as usize);
            let have: i32 = (*e).fifo_len - used;
            let take: i32 = if have < (*p).slot { have } else { (*p).slot };
            memcpy(
                out.wrapping_add(written) as *mut c_void,
                ((&raw mut (*e).fifo) as *mut u8).wrapping_offset(used as isize) as *const c_void,
                take as usize,
            );
            memset(
                out.wrapping_add(written).wrapping_offset(take as isize) as *mut c_void,
                0,
                ((*p).slot - take) as usize,
            );
            written = written.wrapping_add((*p).slot as usize);
            used += take;
            (*e).slots_pending -= (*p).slot;
            (*e).frames_out = (*e).frames_out.wrapping_add(1);
            ({
                let slot = &raw mut (*e).bytes_out;
                *slot = (*slot).wrapping_add(written.wrapping_sub(frame_start) as u64);
            });
            (*e).music_crc = crc_a001(
                (*e).music_crc,
                out.wrapping_add(frame_start) as *const u8,
                written.wrapping_sub(frame_start),
            );
            i += 1;
        }
    }
    memmove(
        ((&raw mut (*e).frames) as *mut pending) as *mut c_void,
        ((&raw mut (*e).frames) as *mut pending).wrapping_offset(i as isize) as *const c_void,
        (((*e).frame_count - i) as usize).wrapping_mul(size_of::<pending>()),
    );
    (*e).frame_count -= i;
    memmove(
        ((&raw mut (*e).fifo) as *mut u8) as *mut c_void,
        ((&raw mut (*e).fifo) as *mut u8).wrapping_offset(used as isize) as *const c_void,
        ((*e).fifo_len - used) as usize,
    );
    (*e).fifo_len -= used;
    written
}

unsafe fn ms_decision(e: *mut ahmp3_encoder, xr0: *const f32, xr1: *const f32, use_ms: *mut bool) {
    (*use_ms) = false;
    if (*e).mode != 1 {
        return;
    }

    /* Mid/side pays off when the channels are alike: compare how much
    signal stands above the threshold each way. */
    let mut lr: f32 = 0f32;
    let mut ms: f32 = 0f32;
    for j in 0..576 {
        let l: f32 = *xr0.wrapping_offset(j as isize);
        let r: f32 = *xr1.wrapping_offset(j as isize);
        let mid: f32 = (l + r) * 0.707_106_77_f32;
        let side: f32 = (l - r) * 0.707_106_77_f32;
        lr += fast_log2f(((l).abs() * 1000f32) + 1f32) + fast_log2f(((r).abs() * 1000f32) + 1f32);
        ms += fast_log2f(((mid).abs() * 1000f32) + 1f32)
            + fast_log2f(((side).abs() * 1000f32) + 1f32);
    }
    (*use_ms) = ms < (lr * 0.95_f32);
}

unsafe fn code_frame(e: *mut ahmp3_encoder, block_types: *mut i32) {
    let mut fr: ahmp3_fr = std::mem::zeroed();
    memset((&raw mut fr) as *mut c_void, 0, size_of::<ahmp3_fr>());
    let mut padding: i32 = 0;
    let side: i32 = if (*e).lsf != 0 {
        if (*e).channels == 1 {
            9
        } else {
            17
        }
    } else {
        if (*e).channels == 1 {
            17
        } else {
            32
        }
    };

    /* Variable bit rate: code with the biggest frame allowed as the limit,
    then pick the smallest frame that holds the result. */
    let bytes: i32 = if (*e).vbr != 0 {
        vbr_frame_bytes(e as *const ahmp3_encoder, (*e).bitrate_index)
    } else {
        frame_bytes_next(e, (&raw mut padding))
    };
    fr.lsf = (*e).lsf;
    fr.sr_index = (*e).sr_index;
    fr.bitrate_index = (*e).bitrate_index;
    fr.padding = padding;
    fr.mode = (*e).mode;
    fr.channels = (*e).channels;
    fr.granules = (*e).granules;
    let mut slot: i32 = (bytes - 4) - side;

    /* Reservoir: bytes queued for earlier frames' slots that are still free. */
    let mut free_before: i32 = (*e).slots_pending - (*e).fifo_len;
    if free_before > (*e).max_reservoir {
        let stuff: i32 = free_before - (*e).max_reservoir;
        memset(
            ((&raw mut (*e).fifo) as *mut u8).wrapping_offset((*e).fifo_len as isize)
                as *mut c_void,
            0,
            stuff as usize,
        );
        (*e).fifo_len += stuff;
        free_before = (*e).max_reservoir;
    }
    fr.main_data_begin = free_before;
    let budget: i32 = (free_before + slot) * 8;

    /* Spectra and masking for every granule and channel. */
    let mut xr: [[[f32; 576]; 2]; 2] = [[[0.0; 576]; 2]; 2];
    let mut m: [[mask; 2]; 2] = [[std::mem::zeroed(); 2]; 2];
    {
        let mut g: i32 = 0;
        while g < (*e).granules {
            let cur: *mut granule_in = (&raw mut (*e).queue[(1 + g) as usize]) as *mut granule_in;
            {
                let mut ch: i32 = 0;
                while ch < (*e).channels {
                    transform(
                        e as *const ahmp3_encoder,
                        ((&raw mut (*e).queue[g as usize][ch as usize].sub) as *mut [f32; 32])
                            as *const [f32; 32],
                        ((&raw mut (*cur.wrapping_offset(ch as isize)).sub) as *mut [f32; 32])
                            as *const [f32; 32],
                        *block_types.wrapping_offset(g as isize),
                        (&raw mut xr[g as usize][ch as usize]) as *mut f32,
                    );
                    if (*block_types.wrapping_offset(g as isize)) == 2 {
                        mask_short(
                            e,
                            ch,
                            ((&raw mut xr[g as usize][ch as usize]) as *mut f32) as *const f32,
                            (&raw mut m[g as usize][ch as usize]),
                        );
                    } else {
                        mask_long(
                            e,
                            ch,
                            ((&raw mut xr[g as usize][ch as usize]) as *mut f32) as *const f32,
                            (&raw mut m[g as usize][ch as usize]),
                        );
                    }
                    ch += 1;
                }
            }
            g += 1;
        }
    }
    let mut ms: bool = false;
    if (*e).channels == 2 {
        ms_decision(
            e,
            ((&raw mut xr[0][0]) as *mut f32) as *const f32,
            ((&raw mut xr[0][1]) as *mut f32) as *const f32,
            (&raw mut ms),
        );
    }
    fr.mode_ext = if ms { 2 } else { 0 };
    if ms {
        {
            let mut g: i32 = 0;
            while g < (*e).granules {
                for j in 0..576 {
                    let l: f32 = xr[g as usize][0][j as usize];
                    let r: f32 = xr[g as usize][1][j as usize];
                    xr[g as usize][0][j as usize] = (l + r) * 0.707_106_77_f32;
                    xr[g as usize][1][j as usize] = (l - r) * 0.707_106_77_f32;
                }
                for b in 0..22 {
                    let t: f32 =
                        if m[g as usize][0].xmin[b as usize] < m[g as usize][1].xmin[b as usize] {
                            m[g as usize][0].xmin[b as usize]
                        } else {
                            m[g as usize][1].xmin[b as usize]
                        };
                    m[g as usize][0].xmin[b as usize] = {
                        let slot = &raw mut m[g as usize][1].xmin[b as usize];
                        *slot = t;
                        *slot
                    };
                }
                for b in 0..13 {
                    for w in 0..3 {
                        let t: f32 = if m[g as usize][0].xmin_s[b as usize][w as usize]
                            < m[g as usize][1].xmin_s[b as usize][w as usize]
                        {
                            m[g as usize][0].xmin_s[b as usize][w as usize]
                        } else {
                            m[g as usize][1].xmin_s[b as usize][w as usize]
                        };
                        m[g as usize][0].xmin_s[b as usize][w as usize] = {
                            let slot = &raw mut m[g as usize][1].xmin_s[b as usize][w as usize];
                            *slot = t;
                            *slot
                        };
                    }
                }
                if (*e).vbr == 0 {
                    g += 1;
                    continue;
                }

                /* Variable bit rate codes each band only as finely as its
                threshold asks, so the side channel needs one of its own: under
                the left/right threshold alone it would often be dropped
                whole, and the stereo picture with it. */
                for ch in 0..2 {
                    let mut own: mask = std::mem::zeroed();
                    if !(*e).prev_ms {
                        for b in 0..22 {
                            (*e).prev_xmin[(2 + ch) as usize][b as usize] = 1E30_f32;
                        }
                    }
                    if (*block_types.wrapping_offset(g as isize)) == 2 {
                        mask_short(
                            e,
                            2 + ch,
                            ((&raw mut xr[g as usize][ch as usize]) as *mut f32) as *const f32,
                            (&raw mut own),
                        );
                    } else {
                        mask_long(
                            e,
                            2 + ch,
                            ((&raw mut xr[g as usize][ch as usize]) as *mut f32) as *const f32,
                            (&raw mut own),
                        );
                    }
                    for b in 0..22 {
                        if own.xmin[b as usize] < m[g as usize][ch as usize].xmin[b as usize] {
                            m[g as usize][ch as usize].xmin[b as usize] = own.xmin[b as usize];
                        }
                    }
                    for b in 0..13 {
                        for w in 0..3 {
                            if own.xmin_s[b as usize][w as usize]
                                < m[g as usize][ch as usize].xmin_s[b as usize][w as usize]
                            {
                                m[g as usize][ch as usize].xmin_s[b as usize][w as usize] =
                                    own.xmin_s[b as usize][w as usize];
                            }
                        }
                    }
                }
                (*e).prev_ms = true;
                g += 1;
            }
        }
    }
    if !ms {
        (*e).prev_ms = false;
    }

    /* Share the bits: an even split, moved toward the granules and channels
    that need more, while keeping some reservoir for hard passages. */
    let parts: i32 = (*e).granules * (*e).channels;
    let mut pe_total: f32 = 0f32;
    {
        let mut g: i32 = 0;
        while g < (*e).granules {
            {
                let mut ch: i32 = 0;
                while ch < (*e).channels {
                    pe_total += m[g as usize][ch as usize].pe;
                    ch += 1;
                }
            }
            g += 1;
        }
    }
    let mean_bits: f32 = ((slot as f32) * 8f32) / (parts as f32);
    let pe_mean: f32 = pe_total / (parts as f32);
    (*e).pe_average = if (*e).pe_average != 0.0 {
        (0.9_f32 * (*e).pe_average) + (0.1_f32 * pe_mean)
    } else {
        pe_mean
    };
    let extra: i32 = free_before * 8;
    let want_extra: f32 = if pe_mean > ((*e).pe_average * 1.1_f32) {
        (extra as f32) * 0.6_f32
    } else {
        (extra as f32) * 0.15_f32
    };
    let mut remaining: i32 = budget;
    {
        let mut g: i32 = 0;
        while g < (*e).granules {
            {
                let mut ch: i32 = 0;
                while ch < (*e).channels {
                    let share: f32 = if pe_total > 0f32 {
                        m[g as usize][ch as usize].pe / pe_total
                    } else {
                        1f32 / (parts as f32)
                    };
                    let evenly: f32 = 1f32 / (parts as f32);
                    let mut target: i32 =
                        (mean_bits + (want_extra * ((0.5f32 * share) + (0.5f32 * evenly)))) as i32;
                    let left_parts: i32 = (((*e).granules - g) * (*e).channels) - ch;
                    let cap: i32 = remaining - ((left_parts - 1) * 8);
                    if target > cap {
                        target = cap;
                    }
                    target = target.clamp(0, 4095);
                    let G: *mut ahmp3_gr = (&raw mut fr.gr[g as usize][ch as usize]);
                    memset(G as *mut c_void, 0, size_of::<ahmp3_gr>());
                    (*G).block_type = *block_types.wrapping_offset(g as isize);
                    (*G).window_switching =
                        ((*block_types.wrapping_offset(g as isize)) != 0) as i32;
                    (*G).long_end = if (*block_types.wrapping_offset(g as isize)) == 2 {
                        0
                    } else {
                        22
                    };
                    (*G).short_start = if (*block_types.wrapping_offset(g as isize)) == 2 {
                        0
                    } else {
                        13
                    };
                    if (*e).vbr != 0 {
                        code_granule_vbr(
                            e,
                            ((&raw mut xr[g as usize][ch as usize]) as *mut f32) as *const f32,
                            (&raw mut m[g as usize][ch as usize]) as *const mask,
                            G,
                            4095,
                        );
                    } else {
                        code_granule(
                            e,
                            ((&raw mut xr[g as usize][ch as usize]) as *mut f32) as *const f32,
                            (&raw mut m[g as usize][ch as usize]) as *const mask,
                            G,
                            target,
                        );
                    }
                    remaining -= (*G).part23;
                    ch += 1;
                }
            }
            g += 1;
        }
    }
    if ((*e).vbr != 0) && (remaining < 0) {
        /* The frame wants more than the biggest one holds: every part gives
        up the same share. */
        let wanted: i32 = budget - remaining;
        remaining = budget;
        for i in 0..parts {
            let G: *mut ahmp3_gr =
                (&raw mut fr.gr[(i / (*e).channels) as usize][(i % (*e).channels) as usize]);
            let limit: i32 = ((((*G).part23 as i64) * (budget as i64)) / (wanted as i64)) as i32;
            code_granule_vbr(
                e,
                ((&raw mut xr[(i / (*e).channels) as usize][(i % (*e).channels) as usize])
                    as *mut f32) as *const f32,
                (&raw mut m[(i / (*e).channels) as usize][(i % (*e).channels) as usize])
                    as *const mask,
                G,
                limit,
            );
            remaining -= (*G).part23;
        }
    }
    if (*e).vbr != 0 {
        let used_bytes: i32 = (((budget - remaining) + 7) / 8) - free_before;
        let mut br: i32 = 1;
        while (br < (*e).bitrate_index)
            && (((vbr_frame_bytes(e as *const ahmp3_encoder, br) - 4) - side) < used_bytes)
        {
            br += 1;
        }
        fr.bitrate_index = br;
        remaining -= (slot - ((vbr_frame_bytes(e as *const ahmp3_encoder, br) - 4) - side)) * 8;
        slot = (vbr_frame_bytes(e as *const ahmp3_encoder, br) - 4) - side;
    }

    /* Never more than the frame can carry: silence granules from the end
    until it fits. Only a pathological input could need this. */
    {
        let mut i: i32 = parts - 1;
        while (i >= 0) && (remaining < 0) {
            let G: *mut ahmp3_gr =
                (&raw mut fr.gr[(i / (*e).channels) as usize][(i % (*e).channels) as usize]);
            remaining += (*G).part23;
            memset(
                ((&raw mut (*G).ix) as *mut i32) as *mut c_void,
                0,
                size_of::<[i32; 576]>(),
            );
            memset(
                ((&raw mut (*G).sf) as *mut u8) as *mut c_void,
                0,
                size_of::<[u8; 40]>(),
            );
            (*G).global_gain = 0;
            (*G).scalefac_scale = 0;
            (*G).part23 = granule_bits(e as *const ahmp3_encoder, G, true);
            remaining -= (*G).part23;
            i -= 1;
        }
    }
    let mut main_buf: [u8; 4096] = [0; 4096];
    let main_bits: i32 = ahmp3_write_main(
        (&raw mut fr) as *const ahmp3_fr,
        (&raw mut main_buf) as *mut u8,
        size_of::<[u8; 4096]>() as i32,
    );
    let main_bytes: i32 = (main_bits + 7) / 8;
    let p: *mut pending = (&raw mut (*e).frames[({
        let slot = &raw mut (*e).frame_count;
        let prev = *slot;
        *slot = prev + 1;
        prev
    }) as usize]);
    (*p).head_bytes = ahmp3_write_header(
        (&raw mut fr) as *const ahmp3_fr,
        (&raw mut (*p).head) as *mut u8,
    );
    (*p).slot = slot;
    (*e).slots_pending += slot;
    memcpy(
        ((&raw mut (*e).fifo) as *mut u8).wrapping_offset((*e).fifo_len as isize) as *mut c_void,
        ((&raw mut main_buf) as *mut u8) as *const c_void,
        main_bytes as usize,
    );
    (*e).fifo_len += main_bytes;
}

/* Codes the oldest frame of the queue once its lookahead granule is in. */
unsafe fn step(e: *mut ahmp3_encoder, out: *mut u8, cap: usize) -> usize {
    if (*e).queued < ((*e).granules + 1) {
        return 0usize;
    }

    /* Block types: short around attacks, with start and stop windows to
    switch in and out. Both channels share them so mid/side stays valid. */
    let mut shortb: [bool; 3] = [false; 3];
    {
        let mut g: i32 = 0;
        while g <= (*e).granules {
            shortb[g as usize] = false;
            {
                let mut ch: i32 = 0;
                while ch < (*e).channels {
                    if attack(
                        (&raw mut (*e).queue[g as usize][ch as usize]) as *const granule_in,
                        (&raw mut (*e).queue[(1 + g) as usize][ch as usize]) as *const granule_in,
                    ) {
                        shortb[g as usize] = true;
                    }
                    ch += 1;
                }
            }
            g += 1;
        }
    }
    let mut types: [i32; 2] = [0; 2];
    let mut prev: i32 = (*e).prev_block;
    {
        let mut g: i32 = 0;
        while g < (*e).granules {
            let next_short: bool = shortb[(g + 1) as usize];
            let prev_short: bool = prev == 2;
            if shortb[g as usize] || (prev_short && next_short) {
                types[g as usize] = 2;
            } else {
                if next_short {
                    types[g as usize] = 1;
                } else {
                    if prev_short {
                        types[g as usize] = 3;
                    } else {
                        types[g as usize] = 0;
                    }
                }
            }

            /* A start window must lead into a short block. */
            if (prev == 1) && (types[g as usize] != 2) {
                types[g as usize] = 2;
            }
            prev = types[g as usize];
            g += 1;
        }
    }
    (*e).prev_block = prev;

    /* A caller that gives no room for output must not overflow the queue:
    the oldest frame is dropped instead. */
    while ((*e).frame_count >= (32 - 1)) || ((*e).fifo_len > (16384 - 4096)) {
        let take: i32 = if (*e).frames[0].slot < (*e).fifo_len {
            (*e).frames[0].slot
        } else {
            (*e).fifo_len
        };
        memmove(
            ((&raw mut (*e).fifo) as *mut u8) as *mut c_void,
            ((&raw mut (*e).fifo) as *mut u8).wrapping_offset(take as isize) as *const c_void,
            ((*e).fifo_len - take) as usize,
        );
        (*e).fifo_len -= take;
        (*e).slots_pending -= (*e).frames[0].slot;
        memmove(
            ((&raw mut (*e).frames) as *mut pending) as *mut c_void,
            ((&raw mut (*e).frames) as *mut pending).wrapping_offset(1_isize) as *const c_void,
            (((*e).frame_count - 1) as usize).wrapping_mul(size_of::<pending>()),
        );
        (*e).frame_count -= 1;
    }
    code_frame(e, (&raw mut types) as *mut i32);

    /* Slide the queue: the last granule coded becomes the one before the
    next frame, and the lookahead granule its first. */
    memcpy(
        ((&raw mut (*e).queue[0]) as *mut granule_in) as *mut c_void,
        ((&raw mut (*e).queue[(*e).granules as usize]) as *mut granule_in) as *const c_void,
        size_of::<[granule_in; 2]>(),
    );
    memcpy(
        ((&raw mut (*e).queue[1]) as *mut granule_in) as *mut c_void,
        ((&raw mut (*e).queue[((*e).granules + 1) as usize]) as *mut granule_in) as *const c_void,
        size_of::<[granule_in; 2]>(),
    );
    (*e).queued = 1;
    emit(e, out, cap, false)
}

/* queue[0] is the granule before the next frame, queue[1..granules] the
frame, queue[granules + 1] the lookahead. */
unsafe fn push(e: *mut ahmp3_encoder, out: *mut u8, cap: usize) -> usize {
    let slot: i32 = {
        let slot = &raw mut (*e).queued;
        let prev = *slot;
        *slot = prev + 1;
        *slot
    };
    {
        let mut ch: i32 = 0;
        while ch < (*e).channels {
            analyze_granule(
                e,
                (&raw mut (*e).queue[slot as usize][ch as usize]),
                ch,
                ((&raw mut (*e).input[ch as usize]) as *mut f32) as *const f32,
            );
            ch += 1;
        }
    }
    (*e).in_len = 0;
    step(e, out, cap)
}

/* Input outside [-2, 2], or not a number, is clipped or silenced. */
fn clean(v: f32) -> f32 {
    if v.is_finite() {
        v.clamp(-2.0, 2.0)
    } else {
        0.0
    }
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_encode(
    e: *mut ahmp3_encoder,
    pcm: *const f32,
    samples: usize,
    out: *mut u8,
    out_cap: usize,
) -> usize {
    let mut written: usize = 0usize;
    for i in 0usize..samples {
        if (*e).channels == 1 {
            let mut v: f32 = clean(*pcm.wrapping_add(i.wrapping_mul((*e).channels_in as usize)));
            if (*e).channels_in == 2 {
                v = (v + clean(*pcm.wrapping_add(i.wrapping_mul(2usize).wrapping_add(1usize))))
                    * 0.5f32;
            }
            (*e).input[0][(*e).in_len as usize] = v;
        } else {
            (*e).input[0][(*e).in_len as usize] =
                clean(*pcm.wrapping_add(i.wrapping_mul((*e).channels_in as usize)));
            (*e).input[1][(*e).in_len as usize] = clean(
                *pcm.wrapping_add(
                    i.wrapping_mul((*e).channels_in as usize)
                        .wrapping_add((if (*e).channels_in == 2 { 1 } else { 0 }) as usize),
                ),
            );
        }
        if ({
            let slot = &raw mut (*e).in_len;
            let prev = *slot;
            *slot = prev + 1;
            *slot
        }) == 576
        {
            written = written.wrapping_add(push(
                e,
                out.wrapping_add(written),
                out_cap.wrapping_sub(written),
            ));
        }
    }
    (*e).samples_in += samples as i64;
    written
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_encode_s16(
    e: *mut ahmp3_encoder,
    pcm: *const i16,
    samples: usize,
    out: *mut u8,
    out_cap: usize,
) -> usize {
    let inv: f32 = 1f32 / 32768f32;
    let mut written: usize = 0usize;
    if ((*e).channels == 2) && ((*e).channels_in == 2) {
        let mut i: usize = 0usize;
        while i < samples {
            let mut take: usize = (576 - (*e).in_len) as usize;
            if take > samples.wrapping_sub(i) {
                take = samples.wrapping_sub(i);
            }
            let l: *mut f32 =
                ((&raw mut (*e).input[0]) as *mut f32).wrapping_offset((*e).in_len as isize);
            let r: *mut f32 =
                ((&raw mut (*e).input[1]) as *mut f32).wrapping_offset((*e).in_len as isize);
            let s: *const i16 = pcm.wrapping_add(i.wrapping_mul(2usize));
            for k in 0usize..take {
                (*l.wrapping_add(k)) = ((*s.wrapping_add(2usize.wrapping_mul(k))) as f32) * inv;
                (*r.wrapping_add(k)) =
                    ((*s.wrapping_add(2usize.wrapping_mul(k).wrapping_add(1usize))) as f32) * inv;
            }
            (*e).in_len += take as i32;
            i = i.wrapping_add(take);
            if (*e).in_len == 576 {
                written = written.wrapping_add(push(
                    e,
                    out.wrapping_add(written),
                    out_cap.wrapping_sub(written),
                ));
            }
        }
        (*e).samples_in += samples as i64;
        return written;
    }
    let mut buf: [f32; 1024] = [0.0; 1024];
    let per: usize = (1024usize) / ((*e).channels_in as usize);
    {
        let mut i: usize = 0usize;
        while i < samples {
            let n: usize = if samples.wrapping_sub(i) < per {
                samples.wrapping_sub(i)
            } else {
                per
            };
            {
                let mut j: usize = 0usize;
                while j < n.wrapping_mul((*e).channels_in as usize) {
                    buf[j] = ((*pcm
                        .wrapping_add(i.wrapping_mul((*e).channels_in as usize).wrapping_add(j)))
                        as f32)
                        * inv;
                    j = j.wrapping_add(1);
                }
            }
            written = written.wrapping_add(ahmp3_encode(
                e,
                ((&raw mut buf) as *mut f32) as *const f32,
                n,
                out.wrapping_add(written),
                out_cap.wrapping_sub(written),
            ));
            i = i.wrapping_add(per);
        }
    }
    written
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_encoder_flush(
    e: *mut ahmp3_encoder,
    out: *mut u8,
    out_cap: usize,
) -> usize {
    let mut written: usize = 0usize;
    if (*e).flushed == 0 {
        (*e).flushed = 1;

        /* Enough silence to carry the last input through the filter bank,
        the lookahead granule and the last frame. */
        let mut zero: [f32; 1152] = [0.0; 1152];
        let granules: i32 = 4 + (*e).granules;
        let samples_in: i64 = (*e).samples_in;
        for _ in 0..granules {
            written = written.wrapping_add(ahmp3_encode(
                e,
                ((&raw mut zero) as *mut f32) as *const f32,
                576usize,
                out.wrapping_add(written),
                out_cap.wrapping_sub(written),
            ));
        }
        (*e).samples_in = samples_in;
    }

    /* the silence is not the caller's input */
    written = written.wrapping_add(emit(
        e,
        out.wrapping_add(written),
        out_cap.wrapping_sub(written),
        true,
    ));
    written
}

/* ---- info frame ---------------------------------------------------------------- */
unsafe fn put_be32(p: *mut u8, v: u32) {
    (*p) = (v >> 24) as u8;
    (*p.add(1)) = (v >> 16) as u8;
    (*p.add(2)) = (v >> 8) as u8;
    (*p.add(3)) = v as u8;
}

/* The frame that holds the tag: the stream's own bit rate when the tag fits
in it, else the lowest one that is big enough. Returns its bytes. */
unsafe fn info_frame_layout(
    e: *const ahmp3_encoder,
    bitrate_index: *mut i32,
    side: *mut i32,
) -> i32 {
    (*side) = if (*e).lsf != 0 {
        if (*e).channels == 1 {
            9
        } else {
            17
        }
    } else {
        if (*e).channels == 1 {
            17
        } else {
            32
        }
    };
    let need: i32 = ((4 + (*side)) + 120) + 36;
    for br in (if (*e).vbr != 0 { 1 } else { (*e).bitrate_index })..15 {
        let bytes: i32 = ((if (*e).lsf != 0 { 72000 } else { 144000 })
            * ahmp3_bitrates[(*e).lsf as usize][br as usize])
            / ahmp3_sample_rates[(*e).sr_index as usize];
        if bytes >= need {
            (*bitrate_index) = br;
            return bytes;
        }
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn ahmp3_encoder_info_frame(
    e: *const ahmp3_encoder,
    out: *mut u8,
    out_cap: usize,
) -> usize {
    let mut br: i32 = 0;
    let mut side: i32 = 0;
    let bytes: i32 = info_frame_layout(e, (&raw mut br), (&raw mut side));
    if (bytes == 0) || (out_cap < (bytes as usize)) {
        return 0usize;
    }
    memset(out as *mut c_void, 0, bytes as usize);
    let mut fr: ahmp3_fr = std::mem::zeroed();
    memset((&raw mut fr) as *mut c_void, 0, size_of::<ahmp3_fr>());
    fr.lsf = (*e).lsf;
    fr.sr_index = (*e).sr_index;
    fr.bitrate_index = br;
    fr.mode = (*e).mode;
    fr.channels = (*e).channels;
    fr.granules = (*e).granules;
    let mut head: [u8; 40] = [0; 40];
    ahmp3_write_header((&raw mut fr) as *const ahmp3_fr, (&raw mut head) as *mut u8);
    memcpy(
        out as *mut c_void,
        ((&raw mut head) as *mut u8) as *const c_void,
        4usize,
    );

    /* the side information stays zero: a silent frame */
    let p: *mut u8 = out.wrapping_add(4).wrapping_offset(side as isize);
    let total: u64 = (*e).bytes_out.wrapping_add(bytes as u64);
    let total32: u32 = if total > (4294967295u32 as u64) {
        4294967295u32
    } else {
        total as u32
    };
    memcpy(
        p as *mut c_void,
        (if (*e).vbr != 0 {
            c"Xing".as_ptr()
        } else {
            c"Info".as_ptr()
        }) as *const c_void,
        4usize,
    );
    put_be32(p.wrapping_add(4), 15u32);

    /* frames, bytes, seek table and quality follow */
    put_be32(p.wrapping_add(8), (*e).frames_out);
    put_be32(p.wrapping_add(12), total32);

    /* Seek table: where in the file each hundredth of the playing time
    starts, as a fraction of 256. */
    for i in 0..100 {
        let mut at: u64 = 0u64;
        if (*e).seek_count != 0 {
            let frame: u64 = (i as u64).wrapping_mul((*e).frames_out as u64) / 100u64;
            let mut k: i32 = (frame / ((*e).seek_stride as u64)) as i32;
            if k >= (*e).seek_count {
                k = (*e).seek_count - 1;
            }
            at = (*e).seek[k as usize]
                .wrapping_add(bytes as u64)
                .wrapping_mul(256u64)
                / total;
        }
        (*p.wrapping_offset((16 + i) as isize)) = (if at > 255u64 { 255u64 } else { at }) as u8;
    }
    put_be32(
        p.wrapping_add(116),
        (if (*e).vbr != 0 { (*e).vbr * 10 } else { 0 }) as u32,
    );

    /* The LAME tag. Its name starts with "LAME" because players look for
    that before they trust the delay and padding further down. */
    let t: *mut u8 = p.wrapping_add(120);
    memcpy(
        t as *mut c_void,
        c"LAMEahmp3".as_ptr() as *const c_void,
        9usize,
    );
    (*t.add(9)) = (if (*e).vbr != 0 { 3 } else { 1 }) as u8;

    /* tag revision 0; variable or constant bit rate */
    let lowpass: f64 = ((((*e).cutoff * (ahmp3_sample_rates[(*e).sr_index as usize] as f32))
        / 2f32)
        / 100f32) as f64;
    (*t.add(10)) = (if lowpass > 255f64 { 255f64 } else { lowpass }) as u8;

    /* 11..18: peak level and replay gain, not measured. 19: flags, none. */
    let kbps: i32 = ahmp3_bitrates[(*e).lsf as usize]
        [(if (*e).vbr != 0 { 1 } else { (*e).bitrate_index }) as usize];
    (*t.add(20)) = (if kbps > 255 { 255 } else { kbps }) as u8;
    let delay: i32 = ahmp3_encoder_delay(e);
    let mut padding: i64 = ((((*e).frames_out as i64)
        * ((if (*e).lsf != 0 { 576 } else { 1152 }) as i64))
        - (delay as i64))
        - (*e).samples_in;
    padding = padding.clamp(0i64, 4095i64);
    (*t.add(21)) = (delay >> 4) as u8;
    (*t.add(22)) = (((delay & 15) << 4) | ((padding >> 8) as i32)) as u8;
    (*t.add(23)) = padding as u8;
    let rate: i32 = ahmp3_sample_rates[(*e).sr_index as usize];
    let stereo_mode: i32 = if (*e).mode == 3 {
        0
    } else {
        if (*e).mode == 0 {
            1
        } else {
            3
        }
    };
    (*t.add(24)) = ((stereo_mode << 2)
        | ((if rate <= 32000 {
            0
        } else {
            if rate == 44100 {
                1
            } else {
                2
            }
        }) << 6)) as u8;
    put_be32(t.wrapping_add(28), total32);
    (*t.add(32)) = (((*e).music_crc as i32) >> 8) as u8;
    (*t.add(33)) = (*e).music_crc as u8;
    let crc: u16 = crc_a001(
        0u16,
        out as *const u8,
        ((t.wrapping_add(34)).offset_from(out) as i32) as usize,
    );
    (*t.add(34)) = ((crc as i32) >> 8) as u8;
    (*t.add(35)) = crc as u8;
    bytes as usize
}
