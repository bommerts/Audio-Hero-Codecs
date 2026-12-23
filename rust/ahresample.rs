use super::*;

/* Sample rate conversion with a polyphase windowed-sinc filter.

An output sample at time t (in input samples) is the input around t
weighted by a lowpass sinc under a Kaiser window. t = k * in / out, so
its fraction takes only out / gcd(in, out) different values: the weights
for each are worked out once ("phases"). Rate pairs with too many phases
for that share a table of PHASES steps, and each output blends the two
nearest. */

/* The design. Sound below PASS of the lower rate's half is kept; from that
half upwards it is gone by STOP_DB. The width between the two sets the
filter's length. */

/* Most phases kept one by one; above it PHASES steps are blended. */

/* Input samples per channel taken in per round. */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahresample {
    channels: i32,
    copy: bool,
    /* the rates are the same */
    step: u32,
    /* in / gcd: time moves on by step / den per output */
    den: u32,
    /* out / gcd */
    num: u32,
    /* fraction of the time of the next output, over den */
    taps: i32,
    /* input samples one output is made from */
    phases: i32,
    /* rows in coef less one when blending, else den */
    blend: bool,
    coef: *mut f32,
    /* [row][taps] */
    buf: [*mut f32; 8],
    /* input not yet done with, one run per channel */
    cap: usize,
    fill: usize,
    /* room and samples in each buf */
    pos: usize,
    /* buf index of the first sample the next output uses */
    in_total: u64,
    out_total: u64,
    flushing: bool,
}
unsafe fn gcd(mut a: u32, mut b: u32) -> u32 {
    while b != 0 {
        let t: u32 = a % b;
        a = b;
        b = t;
    }
    a
}

/* The modified Bessel function of the first kind, order zero. */
unsafe fn bessel_i0(x: f64) -> f64 {
    let mut sum: f64 = 1f64;
    let mut term: f64 = 1f64;
    for k in 1..200 {
        term *= (x / ((2 * k) as f64)) * (x / ((2 * k) as f64));
        sum += term;
        if term < (sum * 1E-17_f64) {
            break;
        }
    }
    sum
}

/* One row of weights: the filter sampled at tap distances i - (taps/2 - 1) -
frac from the output's time, scaled so that they add up to one (a steady
level then comes out exactly as it went in, at every phase). */
unsafe fn make_row(row: *mut f32, w: *mut f64, taps: i32, frac: f64, cutoff: f64, beta: f64) {
    const pi: f64 = std::f64::consts::PI;
    let half: f64 = (taps as f64) / 2f64;
    let i0_beta: f64 = bessel_i0(beta);
    let mut sum: f64 = 0f64;
    for i in 0..taps {
        let x: f64 = ((i - ((taps / 2) - 1)) as f64) - frac;
        let r: f64 = x / half;
        let window: f64 = if (r * r) < 1f64 {
            bessel_i0(beta * (1f64 - (r * r)).sqrt()) / i0_beta
        } else {
            0f64
        };
        let a: f64 = (pi * cutoff) * x;
        let sinc: f64 = if (a).abs() < 1E-9_f64 {
            1f64
        } else {
            (a).sin() / a
        };
        (*w.wrapping_offset(i as isize)) = sinc * window;
        sum += *w.wrapping_offset(i as isize);
    }
    for i in 0..taps {
        (*row.wrapping_offset(i as isize)) = ((*w.wrapping_offset(i as isize)) / sum) as f32;
    }
}

unsafe fn start(r: *mut ahresample) {
    /* The first output is the sound at the first input sample, so its
    window reaches taps/2 - 1 samples back: silence. */
    let lead: usize = if (*r).copy {
        0usize
    } else {
        (((*r).taps / 2) - 1) as usize
    };
    {
        let mut ch: i32 = 0;
        while ch < (*r).channels {
            memset(
                (*r).buf[ch as usize] as *mut c_void,
                0,
                lead.wrapping_mul(size_of::<f32>()),
            );
            ch += 1;
        }
    }
    (*r).fill = lead;
    (*r).pos = 0usize;
    (*r).num = 0u32;
    (*r).in_total = {
        let slot = &raw mut (*r).out_total;
        *slot = 0u64;
        *slot
    };
    (*r).flushing = false;
}

#[no_mangle]
pub unsafe extern "C" fn ahresample_new(
    in_rate: i32,
    out_rate: i32,
    channels: i32,
) -> *mut ahresample {
    if (((!(1000..=768000).contains(&in_rate) || (out_rate < 1000)) || (out_rate > 768000))
        || (channels < 1))
        || (channels > 8)
    {
        return std::ptr::null_mut();
    }
    let r: *mut ahresample = calloc(1usize, size_of::<ahresample>()) as *mut ahresample;
    if r.is_null() {
        return std::ptr::null_mut();
    }
    (*r).channels = channels;
    let g: u32 = gcd(in_rate as u32, out_rate as u32);
    (*r).step = (in_rate as u32) / g;
    (*r).den = (out_rate as u32) / g;
    (*r).copy = in_rate == out_rate;
    if !(*r).copy {
        /* Everything is in units of the input rate. Going down, the filter
        cuts at the output's half rate and is longer by the ratio. */
        let scale: f64 = if out_rate < in_rate {
            (out_rate as f64) / (in_rate as f64)
        } else {
            1f64
        };
        let width: f64 = ((1f64 - 0.907_f64) * 0.5f64) * scale;

        /* cycles per input sample */
        let beta: f64 = 0.110_2_f64 * (100f64 - 8.7_f64);
        let taps: i32 = ((100f64 - 7.95_f64)
            / (((2.285_f64 * 2f64) * std::f64::consts::PI) * width))
            .ceil() as i32;
        (*r).taps = (taps + 3) & (!3);
        let cutoff: f64 = ((1f64 + 0.907_f64) * 0.5f64) * scale;

        /* the middle of the slope, over the half rate */
        (*r).blend = (*r).den > 1024u32;
        (*r).phases = if (*r).blend { 1024 } else { (*r).den as i32 };
        let rows: usize =
            ((*r).phases as usize).wrapping_add((if (*r).blend { 1 } else { 0 }) as usize);
        (*r).coef = malloc(
            rows.wrapping_mul((*r).taps as usize)
                .wrapping_mul(size_of::<f32>()),
        ) as *mut f32;
        let scratch: *mut f64 =
            malloc(((*r).taps as usize).wrapping_mul(size_of::<f64>())) as *mut f64;
        if ((*r).coef).is_null() || scratch.is_null() {
            free(scratch as *mut c_void);
            ahresample_free(r);
            return std::ptr::null_mut();
        }
        for p in 0usize..rows {
            make_row(
                (*r).coef.wrapping_add(p.wrapping_mul((*r).taps as usize)),
                scratch,
                (*r).taps,
                (p as f64) / ((*r).phases as f64),
                cutoff,
                beta,
            );
        }
        free(scratch as *mut c_void);
    }
    (*r).cap = ((*r).taps as usize).wrapping_add(2048usize);
    for ch in 0..channels {
        (*r).buf[ch as usize] = malloc((*r).cap.wrapping_mul(size_of::<f32>())) as *mut f32;
        if ((*r).buf[ch as usize]).is_null() {
            ahresample_free(r);
            return std::ptr::null_mut();
        }
    }
    start(r);
    r
}

#[no_mangle]
pub unsafe extern "C" fn ahresample_free(r: *mut ahresample) {
    if r.is_null() {
        return;
    }
    for ch in 0..8 {
        free((*r).buf[ch as usize] as *mut c_void);
    }
    free((*r).coef as *mut c_void);
    free(r as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahresample_reset(r: *mut ahresample) {
    start(r);
}

unsafe fn dot(x: *const f32, c: *const f32, n: i32) -> f32
/* n is a multiple of 4 */
{
    let mut s0: f32 = 0f32;
    let mut s1: f32 = 0f32;
    let mut s2: f32 = 0f32;
    let mut s3: f32 = 0f32;
    {
        let mut i: i32 = 0;
        while i < n {
            s0 += (*x.wrapping_offset(i as isize)) * (*c.wrapping_offset(i as isize));
            s1 += (*x.wrapping_offset((i + 1) as isize)) * (*c.wrapping_offset((i + 1) as isize));
            s2 += (*x.wrapping_offset((i + 2) as isize)) * (*c.wrapping_offset((i + 2) as isize));
            s3 += (*x.wrapping_offset((i + 3) as isize)) * (*c.wrapping_offset((i + 3) as isize));
            i += 4;
        }
    }
    (s0 + s1) + (s2 + s3)
}

/* Makes outputs while the samples each needs are in hand. `limit` is the
most outputs the input given so far allows in all. */
unsafe fn produce(r: *mut ahresample, mut out: *mut f32, room: usize, limit: u64) -> usize {
    let mut made: usize = 0usize;
    let taps: i32 = (*r).taps;
    let channels: i32 = (*r).channels;
    while ((made < room) && ((*r).out_total < limit))
        && ((*r).pos.wrapping_add(taps as usize) <= (*r).fill)
    {
        if (*r).blend {
            let at: u64 = ((*r).num as u64).wrapping_mul(1024u64);
            let row: usize = (at / ((*r).den as u64)) as usize;
            let w: f32 = (((at % ((*r).den as u64)) as f64) / ((*r).den as f64)) as f32;
            let c0: *const f32 =
                (*r).coef.wrapping_add(row.wrapping_mul(taps as usize)) as *const f32;
            let c1: *const f32 = c0.wrapping_offset(taps as isize);
            for ch in 0..channels {
                let x: *const f32 = (*r).buf[ch as usize].wrapping_add((*r).pos) as *const f32;
                let a: f32 = dot(x, c0, taps);
                (*({
                    let slot = &raw mut out;
                    let prev = *slot;
                    *slot = prev.wrapping_add(1);
                    prev
                })) = a + ((dot(x, c1, taps) - a) * w);
            }
        } else {
            let c: *const f32 = (*r)
                .coef
                .wrapping_add(((*r).num as usize).wrapping_mul(taps as usize))
                as *const f32;
            for ch in 0..channels {
                (*({
                    let slot = &raw mut out;
                    let prev = *slot;
                    *slot = prev.wrapping_add(1);
                    prev
                })) = dot(
                    (*r).buf[ch as usize].wrapping_add((*r).pos) as *const f32,
                    c,
                    taps,
                );
            }
        }
        let t: u64 = ((*r).num as u64).wrapping_add((*r).step as u64);
        ({
            let slot = &raw mut (*r).pos;
            *slot = (*slot).wrapping_add((t / ((*r).den as u64)) as usize);
        });
        (*r).num = (t % ((*r).den as u64)) as u32;
        (*r).out_total = (*r).out_total.wrapping_add(1);
        made = made.wrapping_add(1);
    }
    made
}

/* Drops the samples no later output needs. */
unsafe fn compact(r: *mut ahresample) {
    let drop: usize = if (*r).pos < (*r).fill {
        (*r).pos
    } else {
        (*r).fill
    };
    if drop == 0 {
        return;
    }
    {
        let mut ch: i32 = 0;
        while ch < (*r).channels {
            memmove(
                (*r).buf[ch as usize] as *mut c_void,
                (*r).buf[ch as usize].wrapping_add(drop) as *const c_void,
                (*r).fill.wrapping_sub(drop).wrapping_mul(size_of::<f32>()),
            );
            ch += 1;
        }
    }
    ({
        let slot = &raw mut (*r).fill;
        *slot = (*slot).wrapping_sub(drop);
    });
    ({
        let slot = &raw mut (*r).pos;
        *slot = (*slot).wrapping_sub(drop);
    });
}

/* ceil(n * den / step): the outputs whose time lies before input sample n. */
unsafe fn outputs_for(r: *const ahresample, n: u64) -> u64 {
    n.wrapping_mul((*r).den as u64)
        .wrapping_add((*r).step as u64)
        .wrapping_sub(1u64)
        / ((*r).step as u64)
}

#[no_mangle]
pub unsafe extern "C" fn ahresample_process(
    r: *mut ahresample,
    input: *const f32,
    in_frames: usize,
    used: *mut usize,
    out: *mut f32,
    out_room: usize,
) -> usize {
    let mut taken: usize = 0usize;
    let mut made: usize = 0usize;
    let channels: i32 = (*r).channels;

    /* Once flushing has begun only ahresample_flush may hand out the rest:
    anything here would run past the end. */
    if (*r).flushing {
        if !used.is_null() {
            (*used) = 0usize;
        }
        return 0usize;
    }
    if (*r).copy {
        let n: usize = if in_frames < out_room {
            in_frames
        } else {
            out_room
        };
        memcpy(
            out as *mut c_void,
            input as *const c_void,
            n.wrapping_mul(channels as usize)
                .wrapping_mul(size_of::<f32>()),
        );
        ({
            let slot = &raw mut (*r).in_total;
            *slot = (*slot).wrapping_add(n as u64);
        });
        ({
            let slot = &raw mut (*r).out_total;
            *slot = (*slot).wrapping_add(n as u64);
        });
        if !used.is_null() {
            (*used) = n;
        }
        return n;
    }
    {
        loop {
            /* An output needs taps/2 samples past its time, so it never runs
            ahead of the input: no limit is needed until the end. */
            made = made.wrapping_add(produce(
                r,
                out.wrapping_add(made.wrapping_mul(channels as usize)),
                out_room.wrapping_sub(made),
                u64::MAX,
            ));
            if (made == out_room) || (taken == in_frames) {
                break;
            }
            compact(r);
            let mut n: usize = (*r).cap.wrapping_sub((*r).fill);
            if n > in_frames.wrapping_sub(taken) {
                n = in_frames.wrapping_sub(taken);
            }
            for ch in 0..channels {
                let s: *const f32 = input
                    .wrapping_add(taken.wrapping_mul(channels as usize))
                    .wrapping_offset(ch as isize);
                let d: *mut f32 = (*r).buf[ch as usize].wrapping_add((*r).fill);
                for i in 0usize..n {
                    (*d.wrapping_add(i)) = *s.wrapping_add(i.wrapping_mul(channels as usize));
                }
            }
            ({
                let slot = &raw mut (*r).fill;
                *slot = (*slot).wrapping_add(n);
            });
            ({
                let slot = &raw mut (*r).in_total;
                *slot = (*slot).wrapping_add(n as u64);
            });
            taken = taken.wrapping_add(n);
        }
    }
    if !used.is_null() {
        (*used) = taken;
    }
    made
}

#[no_mangle]
pub unsafe extern "C" fn ahresample_flush(
    r: *mut ahresample,
    out: *mut f32,
    out_room: usize,
) -> usize {
    if (*r).copy {
        return 0usize;
    }
    (*r).flushing = true;
    let limit: u64 = outputs_for(r as *const ahresample, (*r).in_total);
    let mut made: usize = 0usize;
    {
        loop {
            made = made.wrapping_add(produce(
                r,
                out.wrapping_add(made.wrapping_mul((*r).channels as usize)),
                out_room.wrapping_sub(made),
                limit,
            ));
            if (made == out_room) || ((*r).out_total >= limit) {
                break;
            }

            /* The last outputs reach past the end of the input: into silence. */
            compact(r);
            let n: usize = (*r).cap.wrapping_sub((*r).fill);
            if n == 0 {
                break;
            }
            {
                let mut ch: i32 = 0;
                while ch < (*r).channels {
                    memset(
                        (*r).buf[ch as usize].wrapping_add((*r).fill) as *mut c_void,
                        0,
                        n.wrapping_mul(size_of::<f32>()),
                    );
                    ch += 1;
                }
            }
            ({
                let slot = &raw mut (*r).fill;
                *slot = (*slot).wrapping_add(n);
            });
        }
    }
    made
}
