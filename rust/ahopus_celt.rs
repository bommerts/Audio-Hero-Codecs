/* This file follows the reference decoder in RFC 6716 (Appendix A), the
normative definition of Opus, step by step, and so is under that
code's licence:

Copyright 1994-2011 IETF Trust, Xiph.Org, Skype Limited, Octasic,
                    Jean-Marc Valin, Timothy B. Terriberry,
                    CSIRO, Gregory Maxwell, Mark Borgerding,
                    Erik de Castro Lopo. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:

- Redistributions of source code must retain the above copyright
notice, this list of conditions and the following disclaimer.

- Redistributions in binary form must reproduce the above copyright
notice, this list of conditions and the following disclaimer in the
documentation and/or other materials provided with the distribution.

- Neither the name of Internet Society, IETF or IETF Trust, nor the
names of specific contributors, may be used to endorse or promote
products derived from this software without specific prior written
permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER
OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE. */
use super::*;
/* The CELT layer of Opus (RFC 6716 section 4.3): energy envelope, bit
allocation, the pyramid vector quantizer, the low-overlap inverse MDCT,
the pitch post-filter and de-emphasis. RFC 6716 defines CELT by its
reference decoder; this code follows that decoder's arithmetic (the
floating-point build) with the fixes of RFC 8251. */

/* bands */
static trim_icdf: [u8; 11] = [
    126u8, 124u8, 119u8, 109u8, 87u8, 41u8, 19u8, 9u8, 4u8, 2u8, 0u8,
];
static spread_icdf: [u8; 4] = [25u8, 23u8, 2u8, 0u8];
static tapset_icdf: [u8; 3] = [2u8, 1u8, 0u8];
static small_energy_icdf: [u8; 3] = [2u8, 1u8, 0u8];
static tf_select_table: [[i8; 8]; 4] = [
    [0i8, -1_i8, 0i8, -1_i8, 0i8, -1_i8, 0i8, -1_i8],
    [0i8, -1_i8, 0i8, -2_i8, 1i8, 0i8, 1i8, -1_i8],
    [0i8, -2_i8, 0i8, -3_i8, 2i8, 0i8, 1i8, -1_i8],
    [0i8, -2_i8, 0i8, -3_i8, 3i8, 0i8, 1i8, -1_i8],
];
static log2_frac_table: [u8; 24] = [
    0u8, 8u8, 13u8, 16u8, 19u8, 21u8, 23u8, 24u8, 26u8, 27u8, 28u8, 29u8, 30u8, 31u8, 32u8, 32u8,
    33u8, 34u8, 34u8, 35u8, 36u8, 36u8, 37u8, 37u8,
];
static pred_coef: [f32; 4] = [
    (29440f32 / 32768f32),
    (26112f32 / 32768f32),
    (21248f32 / 32768f32),
    (16384f32 / 32768f32),
];
static beta_coef: [f32; 4] = [
    (30147f32 / 32768f32),
    (22282f32 / 32768f32),
    (12124f32 / 32768f32),
    (6554f32 / 32768f32),
];
const beta_intra: f32 = 4915f32 / 32768f32;
unsafe fn imin(a: i32, b: i32) -> i32 {
    if a < b {
        a
    } else {
        b
    }
}

unsafe fn imax(a: i32, b: i32) -> i32 {
    if a > b {
        a
    } else {
        b
    }
}

/* (a * b) in Q15 with rounding, both taken as 16-bit values. */
unsafe fn frac_mul16(a: i32, b: i32) -> i32 {
    (16384 + (((a as i16) as i32) * ((b as i16) as i32))) >> 15
}

unsafe fn exp2f_(x: f32) -> f32 {
    (std::f64::consts::LN_2 * (x as f64)).exp() as f32
}

unsafe fn lcg_rand(seed: u32) -> u32 {
    1664525u32.wrapping_mul(seed).wrapping_add(1013904223u32)
}

/* ---- the transform -------------------------------------------------------- */
#[no_mangle]
pub unsafe extern "C" fn ahopus_celt_setup_init(s: *mut ahopus_celt_setup) {
    for i in 0..120 {
        let t: f64 = (((0.5f64 * std::f64::consts::PI) * ((i as f64) + 0.5f64)) / 120f64).sin();
        (*s).window[i as usize] = (((0.5f64 * std::f64::consts::PI) * t) * t).sin() as f32;
    }
    for k in 0..480 {
        (*s).tw_re[k as usize] =
            (((2f64 * std::f64::consts::PI) * (k as f64)) / 480f64).cos() as f32;
        (*s).tw_im[k as usize] =
            (((2f64 * std::f64::consts::PI) * (k as f64)) / 480f64).sin() as f32;
    }
    for shift in 0..4 {
        let n: i32 = 1920 >> shift;
        {
            let mut k: i32 = 0;
            while k < (n / 4) {
                (*s).trig_re[shift as usize][k as usize] =
                    (((2f64 * std::f64::consts::PI) * ((k as f64) + 0.125f64)) / (n as f64)).cos()
                        as f32;
                (*s).trig_im[shift as usize][k as usize] =
                    (((2f64 * std::f64::consts::PI) * ((k as f64) + 0.125f64)) / (n as f64)).sin()
                        as f32;
                k += 1;
            }
        }
    }
}

/* An inverse complex DFT (e^+i, no scaling) of n = 480 >> shift points by
mixed radix: factors of 4, then 2, 3 and 5. */
unsafe fn fft_rec(
    s: *const ahopus_celt_setup,
    out_re: *mut f32,
    out_im: *mut f32,
    in_re: *const f32,
    in_im: *const f32,
    n: i32,
    in_stride: i32,
    tw_stride: i32,
) {
    let p: i32 = if (n % 4) == 0 {
        4
    } else {
        if (n % 2) == 0 {
            2
        } else {
            if (n % 3) == 0 {
                3
            } else {
                5
            }
        }
    };
    let m: i32 = n / p;
    if m == 1 {
        for q in 0..p {
            (*out_re.wrapping_offset(q as isize)) =
                *in_re.wrapping_offset((q * in_stride) as isize);
            (*out_im.wrapping_offset(q as isize)) =
                *in_im.wrapping_offset((q * in_stride) as isize);
        }
    } else {
        for q in 0..p {
            fft_rec(
                s,
                out_re.wrapping_offset((q * m) as isize),
                out_im.wrapping_offset((q * m) as isize),
                in_re.wrapping_offset((q * in_stride) as isize),
                in_im.wrapping_offset((q * in_stride) as isize),
                m,
                in_stride * p,
                tw_stride * p,
            );
        }
    }

    /* Butterflies: out[u + k m] = sum over q of out[u + q m] w^(q u) e^(2 pi i q k / p). */
    for u in 0..m {
        let mut sr: [f32; 5] = [0.0; 5];
        let mut si: [f32; 5] = [0.0; 5];
        for q in 0..p {
            let ar: f32 = *out_re.wrapping_offset((u + (q * m)) as isize);
            let ai: f32 = *out_im.wrapping_offset((u + (q * m)) as isize);
            let t: i32 = ((q * u) * tw_stride) % 480;
            let wr: f32 = (*s).tw_re[t as usize];
            let wi: f32 = (*s).tw_im[t as usize];
            sr[q as usize] = (ar * wr) - (ai * wi);
            si[q as usize] = (ar * wi) + (ai * wr);
        }
        for k in 0..p {
            let mut yr: f32 = 0f32;
            let mut yi: f32 = 0f32;
            for q in 0..p {
                let t: i32 = (((q * k) * m) * tw_stride) % 480;
                let wr: f32 = (*s).tw_re[t as usize];
                let wi: f32 = (*s).tw_im[t as usize];
                yr += (sr[q as usize] * wr) - (si[q as usize] * wi);
                yi += (sr[q as usize] * wi) + (si[q as usize] * wr);
            }
            (*out_re.wrapping_offset((u + (k * m)) as isize)) = yr;
            (*out_im.wrapping_offset((u + (k * m)) as isize)) = yi;
        }
    }
}

/* One inverse MDCT of n2 coefficients (taken every `stride`) with CELT's low
overlap window, overlap-added into x[0 .. n2 + overlap): the first
`overlap` samples are added to, the rest written. */
unsafe fn imdct(s: *const ahopus_celt_setup, input: *const f32, stride: i32, n2: i32, x: *mut f32) {
    let n4: i32 = n2 / 2;
    let shift: i32 = if n2 == 960 {
        0
    } else {
        if n2 == 480 {
            1
        } else {
            if n2 == 240 {
                2
            } else {
                3
            }
        }
    };
    let cr: *const f32 = (&raw const (*s).trig_re[shift as usize]) as *const f32;
    let ci: *const f32 = (&raw const (*s).trig_im[shift as usize]) as *const f32;
    let ov: i32 = 120;
    let w: *const f32 = (&raw const (*s).window) as *const f32;
    let mut zr: [f32; 480] = [0.0; 480];
    let mut zi: [f32; 480] = [0.0; 480];
    let mut fr: [f32; 480] = [0.0; 480];
    let mut fi: [f32; 480] = [0.0; 480];
    let mut f2: [f32; 960] = [0.0; 960];

    /* Pre-rotate: -(x2 + i x1) e^(2 pi i (k + 1/8) / N) */
    for k in 0..n4 {
        let x1: f32 = *input.wrapping_offset(((2 * k) * stride) as isize);
        let x2: f32 = *input.wrapping_offset((((n2 - 1) - (2 * k)) * stride) as isize);
        zr[k as usize] =
            -((x2 * (*cr.wrapping_offset(k as isize))) - (x1 * (*ci.wrapping_offset(k as isize))));
        zi[k as usize] =
            -((x2 * (*ci.wrapping_offset(k as isize))) + (x1 * (*cr.wrapping_offset(k as isize))));
    }
    fft_rec(
        s,
        (&raw mut fr) as *mut f32,
        (&raw mut fi) as *mut f32,
        ((&raw mut zr) as *mut f32) as *const f32,
        ((&raw mut zi) as *mut f32) as *const f32,
        n4,
        1,
        480 / n4,
    );

    /* Post-rotate, and unfold into the n2 outputs. */
    for k in 0..n4 {
        let yr: f32 = (fr[k as usize] * (*cr.wrapping_offset(k as isize)))
            - (fi[k as usize] * (*ci.wrapping_offset(k as isize)));
        let yi: f32 = (fi[k as usize] * (*cr.wrapping_offset(k as isize)))
            + (fr[k as usize] * (*ci.wrapping_offset(k as isize)));
        fr[k as usize] = yr;
        fi[k as usize] = yi;
    }
    for k in 0..n4 {
        f2[(2 * k) as usize] = -fr[k as usize];
        f2[((2 * k) + 1) as usize] = fi[((n4 - 1) - k) as usize];
    }

    /* Time domain aliasing cancellation over the overlap at each end. */
    {
        let mut t: i32 = 0;
        while t < (ov / 2) {
            let v: f32 = f2[t as usize];
            (*x.wrapping_offset((((ov / 2) - 1) - t) as isize)) -=
                (*w.wrapping_offset((((ov / 2) - 1) - t) as isize)) * v;
            (*x.wrapping_offset(((ov / 2) + t) as isize)) +=
                (*w.wrapping_offset(((ov / 2) + t) as isize)) * v;
            t += 1;
        }
    }
    for i in ov..n2 {
        (*x.wrapping_offset(i as isize)) = f2[(i - (ov / 2)) as usize];
    }
    {
        let mut t: i32 = 0;
        while t < (ov / 2) {
            let v: f32 = f2[((n2 - (ov / 2)) + t) as usize];
            (*x.wrapping_offset((n2 + t) as isize)) =
                (*w.wrapping_offset(((ov - 1) - t) as isize)) * v;
            (*x.wrapping_offset((((n2 + ov) - 1) - t) as isize)) =
                (*w.wrapping_offset(t as isize)) * v;
            t += 1;
        }
    }
}

/* ---- range decoder helpers used only here --------------------------------- */

/* floor(sqrt(v)) */
unsafe fn isqrt32(mut v: u32) -> u32 {
    let mut g: u32 = 0u32;
    let mut bshift: i32 = (ahopus_ilog(v) - 1) >> 1;
    let mut b: u32 = 1u32 << bshift;
    loop {
        let t: u32 = (g << 1).wrapping_add(b) << bshift;
        if t <= v {
            g = g.wrapping_add(b);
            v = v.wrapping_sub(t);
        }
        b >>= 1;
        bshift -= 1;
        if !(bshift >= 0) {
            break;
        }
    }
    g
}

/* ---- PVQ codewords (cwrs) ------------------------------------------------- */

/* The row U(n, 0 .. k+1) of the pulse-vector counting recurrence
U(n, k) = U(n-1, k) + U(n, k-1) + U(n-1, k-1); returns V(n, k), the number
of vectors of n integers whose magnitudes sum to k. */
unsafe fn pvq_row(n: i32, k: i32, u: *mut u32) -> u32 {
    let len: i32 = k + 2;
    (*u) = 0u32;
    (*u.add(1)) = 1u32;
    for j in 2..len {
        (*u.wrapping_offset(j as isize)) = ((2 * j) - 1) as u32;
    }

    /* row n = 2 */
    for _row in 2..n {
        /* Next row in place, base case U(n, 1) = 1. */
        let mut ui0: u32 = 1u32;
        let v: *mut u32 = u.wrapping_add(1);
        let mut j: i32 = 1;
        loop {
            let ui1: u32 = (*v.wrapping_offset(j as isize))
                .wrapping_add(*v.wrapping_offset((j - 1) as isize))
                .wrapping_add(ui0);
            (*v.wrapping_offset((j - 1) as isize)) = ui0;
            ui0 = ui1;
            if !(({
                let slot = &raw mut j;
                let prev = *slot;
                *slot = prev + 1;
                *slot
            }) < (k + 1))
            {
                break;
            }
        }
        (*v.wrapping_offset((j - 1) as isize)) = ui0;
    }
    (*u.wrapping_offset(k as isize)).wrapping_add(*u.wrapping_offset((k + 1) as isize))
}

unsafe fn pvq_decode(y: *mut i32, n: i32, mut k: i32, rd: *mut ahopus_range) {
    let mut u: [u32; 130] = [0; 130];
    let mut i: u32 = ahopus_uint(rd, pvq_row(n, k, (&raw mut u) as *mut u32));
    for j in 0..n {
        let mut p: u32 = u[(k + 1) as usize];
        let s: i32 = -((i >= p) as i32);
        i = i.wrapping_sub(p & (s as u32));
        let mut yj: i32 = k;
        p = u[k as usize];
        while p > i {
            p = u[({
                let slot = &raw mut k;
                let prev = *slot;
                *slot = prev - 1;
                *slot
            }) as usize];
        }
        i = i.wrapping_sub(p);
        yj -= k;
        (*y.wrapping_offset(j as isize)) = (yj + s) ^ s;

        /* The row before, in place. */
        let mut ui0: u32 = 0u32;
        let mut jj: i32 = 1;
        loop {
            let ui1: u32 = u[jj as usize]
                .wrapping_sub(u[(jj - 1) as usize])
                .wrapping_sub(ui0);
            u[(jj - 1) as usize] = ui0;
            ui0 = ui1;
            if !(({
                let slot = &raw mut jj;
                let prev = *slot;
                *slot = prev + 1;
                *slot
            }) < (k + 2))
            {
                break;
            }
        }
        u[(jj - 1) as usize] = ui0;
    }
}

/* ---- the band shapes ---------------------------------------------------- */
unsafe fn exp_rotation1(x: *mut f32, len: i32, stride: i32, c: f32, s: f32) {
    let mut p: *mut f32 = x;
    {
        let mut i: i32 = 0;
        while i < (len - stride) {
            let x1: f32 = *p;
            let x2: f32 = *p.wrapping_offset(stride as isize);
            (*p.wrapping_offset(stride as isize)) = (c * x2) + (s * x1);
            (*({
                let slot = &raw mut p;
                let prev = *slot;
                *slot = prev.wrapping_add(1);
                prev
            })) = (c * x1) - (s * x2);
            i += 1;
        }
    }
    p = (&raw mut (*x.wrapping_offset(((len - (2 * stride)) - 1) as isize)));
    {
        let mut i: i32 = (len - (2 * stride)) - 1;
        while i >= 0 {
            let x1: f32 = *p;
            let x2: f32 = *p.wrapping_offset(stride as isize);
            (*p.wrapping_offset(stride as isize)) = (c * x2) + (s * x1);
            (*({
                let slot = &raw mut p;
                let prev = *slot;
                *slot = prev.wrapping_offset(-1_isize);
                prev
            })) = (c * x1) - (s * x2);
            i -= 1;
        }
    }
}

/* Spreading: rotations that smear the pulses over the band (decoder side). */
unsafe fn exp_rotation(x: *mut f32, mut len: i32, stride: i32, k: i32, spread: i32) {
    static factors: [i32; 3] = [15, 10, 5];
    if ((2 * k) >= len) || (spread == 0) {
        return;
    }
    let factor: i32 = factors[(spread - 1) as usize];
    let gain: f32 = (len as f32) / ((len + (factor * k)) as f32);
    let theta: f32 = 0.5f32 * (gain * gain);
    let c: f32 = (((0.5f32 * (std::f64::consts::PI as f32)) * theta) as f64).cos() as f32;
    let s: f32 = (((0.5f32 * (std::f64::consts::PI as f32)) * (1f32 - theta)) as f64).cos() as f32;
    let mut stride2: i32 = 0;
    if len >= (8 * stride) {
        stride2 = 1;
        while ((((stride2 * stride2) + stride2) * stride) + (stride >> 2)) < len {
            stride2 += 1;
        }
    }
    len /= stride;
    for i in 0..stride {
        if stride2 != 0 {
            exp_rotation1(x.wrapping_offset((i * len) as isize), len, stride2, s, c);
        }
        exp_rotation1(x.wrapping_offset((i * len) as isize), len, 1, c, s);
    }
}

unsafe fn renormalise_vector(x: *mut f32, n: i32, gain: f32) {
    let mut e: f32 = 1.0E-15f32;
    for i in 0..n {
        e += (*x.wrapping_offset(i as isize)) * (*x.wrapping_offset(i as isize));
    }
    let g: f32 = (1f32 / ((e as f64).sqrt() as f32)) * gain;
    for i in 0..n {
        (*x.wrapping_offset(i as isize)) *= g;
    }
}

unsafe fn alg_unquant(
    x: *mut f32,
    n: i32,
    k: i32,
    spread: i32,
    b: i32,
    rd: *mut ahopus_range,
    gain: f32,
) -> u32 {
    let mut iy: [i32; 176] = [0; 176];
    pvq_decode((&raw mut iy) as *mut i32, n, k, rd);
    let mut ryy: f32 = 0f32;
    for i in 0..n {
        ryy += (iy[i as usize] as f32) * (iy[i as usize] as f32);
    }
    let g: f32 = (1f32 / ((ryy as f64).sqrt() as f32)) * gain;
    for i in 0..n {
        (*x.wrapping_offset(i as isize)) = g * (iy[i as usize] as f32);
    }
    exp_rotation(x, n, b, k, spread);
    if b <= 1 {
        return 1u32;
    }
    let mut mask: u32 = 0u32;
    let n0: i32 = n / b;
    for i in 0..b {
        for j in 0..n0 {
            mask |= (((iy[((i * n0) + j) as usize] != 0) as i32) as u32) << i;
        }
    }
    mask
}

unsafe fn haar1(x: *mut f32, mut n0: i32, stride: i32) {
    n0 >>= 1;
    for i in 0..stride {
        for j in 0..n0 {
            let a: f32 = 0.707_106_77_f32 * (*x.wrapping_offset((((stride * 2) * j) + i) as isize));
            let b: f32 =
                0.707_106_77_f32 * (*x.wrapping_offset(((stride * ((2 * j) + 1)) + i) as isize));
            (*x.wrapping_offset((((stride * 2) * j) + i) as isize)) = a + b;
            (*x.wrapping_offset(((stride * ((2 * j) + 1)) + i) as isize)) = a - b;
        }
    }
}

/* Natural Hadamard order to "ordery" order, for stride 2, 4, 8 and 16. */
static ordery_table: [i32; 30] = [
    1, 0, 3, 0, 2, 1, 7, 0, 4, 3, 6, 1, 5, 2, 15, 0, 8, 7, 12, 3, 11, 4, 14, 1, 9, 6, 13, 2, 10, 5,
];
unsafe fn deinterleave_hadamard(x: *mut f32, n0: i32, stride: i32, hadamard: i32) {
    let mut tmp: [f32; 176] = [0.0; 176];
    let n: i32 = n0 * stride;
    let ordery: *const i32 = ((&raw const ordery_table) as *const i32)
        .wrapping_offset(stride as isize)
        .wrapping_offset(-2_isize);
    for i in 0..stride {
        for j in 0..n0 {
            tmp[(((if hadamard != 0 {
                *ordery.wrapping_offset(i as isize)
            } else {
                i
            }) * n0)
                + j) as usize] = *x.wrapping_offset(((j * stride) + i) as isize);
        }
    }
    memcpy(
        x as *mut c_void,
        ((&raw mut tmp) as *mut f32) as *const c_void,
        (n as usize).wrapping_mul(size_of::<f32>()),
    );
}

unsafe fn interleave_hadamard(x: *mut f32, n0: i32, stride: i32, hadamard: i32) {
    let mut tmp: [f32; 176] = [0.0; 176];
    let n: i32 = n0 * stride;
    let ordery: *const i32 = ((&raw const ordery_table) as *const i32)
        .wrapping_offset(stride as isize)
        .wrapping_offset(-2_isize);
    for i in 0..stride {
        for j in 0..n0 {
            tmp[((j * stride) + i) as usize] = *x.wrapping_offset(
                (((if hadamard != 0 {
                    *ordery.wrapping_offset(i as isize)
                } else {
                    i
                }) * n0)
                    + j) as isize,
            );
        }
    }
    memcpy(
        x as *mut c_void,
        ((&raw mut tmp) as *mut f32) as *const c_void,
        (n as usize).wrapping_mul(size_of::<f32>()),
    );
}

/* A bit-exact cosine and log2(tan), as the allocation depends on them. */
unsafe fn bitexact_cos(x: i32) -> i32 {
    let tmp: i32 = (4096 + (x * x)) >> 13;
    let mut x2: i32 = (tmp as i16) as i32;
    x2 = (32767 - x2) + frac_mul16(x2, (-7651) + frac_mul16(x2, 8277 + frac_mul16(-626, x2)));
    1 + x2
}

unsafe fn bitexact_log2tan(mut isin: i32, mut icos: i32) -> i32 {
    let lc: i32 = ahopus_ilog(icos as u32);
    let ls: i32 = ahopus_ilog(isin as u32);
    icos <<= 15 - lc;
    isin <<= 15 - ls;
    (((ls - lc) * (1 << 11)) + frac_mul16(isin, frac_mul16(isin, -2597) + 7932))
        - frac_mul16(icos, frac_mul16(icos, -2597) + 7932)
}

unsafe fn compute_qn(n: i32, b: i32, offset: i32, pulse_cap: i32, stereo: i32) -> i32 {
    static exp2_table8: [i16; 8] = [
        16384i16, 17866i16, 19483i16, 21247i16, 23170i16, 25267i16, 27554i16, 30048i16,
    ];
    let mut n2: i32 = (2 * n) - 1;
    if (stereo != 0) && (n == 2) {
        n2 -= 1;
    }
    let mut qb: i32 = imin((b - pulse_cap) - (4 << 3), (b + (n2 * offset)) / n2);
    qb = imin(8 << 3, qb);
    if qb < ((1 << 3) >> 1) {
        return 1;
    }
    let qn: i32 = (exp2_table8[(qb & 7) as usize] as i32) >> (14 - (qb >> 3));
    ((qn + 1) >> 1) << 1
}

unsafe fn cache_for(lm: i32, band: i32) -> *const u8 {
    ((&raw const ahopus_cache_bits) as *const u8)
        .wrapping_offset((ahopus_cache_index[(((lm + 1) * 21) + band) as usize] as i32) as isize)
}

unsafe fn bits2pulses(band: i32, lm: i32, mut bits: i32) -> i32 {
    let cache: *const u8 = cache_for(lm, band);
    let mut lo: i32 = 0;
    let mut hi: i32 = (*cache) as i32;
    bits -= 1;
    for _ in 0..6 {
        let mid: i32 = ((lo + hi) + 1) >> 1;
        if ((*cache.wrapping_offset(mid as isize)) as i32) >= bits {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    if (bits
        - (if lo == 0 {
            -1
        } else {
            (*cache.wrapping_offset(lo as isize)) as i32
        }))
        <= (((*cache.wrapping_offset(hi as isize)) as i32) - bits)
    {
        lo
    } else {
        hi
    }
}

unsafe fn pulses2bits(band: i32, lm: i32, pulses: i32) -> i32 {
    if pulses == 0 {
        0
    } else {
        ((*cache_for(lm, band).wrapping_offset(pulses as isize)) as i32) + 1
    }
}

unsafe fn get_pulses(i: i32) -> i32 {
    if i < 8 {
        i
    } else {
        (8 + (i & 7)) << ((i >> 3) - 1)
    }
}

unsafe fn stereo_merge(x: *mut f32, y: *mut f32, mid: f32, n: i32) {
    let mut xp: f32 = 0f32;
    let mut side: f32 = 0f32;
    for j in 0..n {
        xp += (*x.wrapping_offset(j as isize)) * (*y.wrapping_offset(j as isize));
        side += (*y.wrapping_offset(j as isize)) * (*y.wrapping_offset(j as isize));
    }
    xp *= mid;
    let mid2: f32 = mid;
    let el: f32 = ((mid2 * mid2) + side) - (2f32 * xp);
    let er: f32 = ((mid2 * mid2) + side) + (2f32 * xp);
    if (er < 6E-4_f32) || (el < 6E-4_f32) {
        memcpy(
            y as *mut c_void,
            x as *const c_void,
            (n as usize).wrapping_mul(size_of::<f32>()),
        );
        return;
    }
    let lgain: f32 = 1f32 / ((el as f64).sqrt() as f32);
    let rgain: f32 = 1f32 / ((er as f64).sqrt() as f32);
    for j in 0..n {
        let l: f32 = mid * (*x.wrapping_offset(j as isize));
        let r: f32 = *y.wrapping_offset(j as isize);
        (*x.wrapping_offset(j as isize)) = lgain * (l - r);
        (*y.wrapping_offset(j as isize)) = rgain * (l + r);
    }
}

#[repr(C)]
#[derive(Copy, Clone)]
struct band_ctx {
    rd: *mut ahopus_range,
    band: i32,
    intensity: i32,
    spread: i32,
    tf_change: i32,
    remaining_bits: i32,
    seed: *mut u32,
    lowband_scratch: *mut f32,
}

/* One band, mono or stereo, perhaps split in two (recursively) with the
energy ratio of the halves sent as an angle. Returns the collapse mask. */
unsafe fn quant_band(
    ctx: *mut band_ctx,
    x: *mut f32,
    mut y: *mut f32,
    mut n: i32,
    mut b: i32,
    mut blocks: i32,
    mut lowband: *mut f32,
    mut lm: i32,
    lowband_out: *mut f32,
    level: i32,
    gain: f32,
    mut fill: i32,
) -> u32 {
    let rd: *mut ahopus_range = (*ctx).rd;
    let i: i32 = (*ctx).band;
    let n0: i32 = n;
    let mut n_b: i32 = n;
    let mut b0: i32 = blocks;
    let mut time_divide: i32 = 0;
    let mut recombine: i32 = 0;
    let mut inv: i32 = 0;
    let mut tf_change: i32 = (*ctx).tf_change;
    let mut mid: f32 = 0f32;
    let mut side: f32 = 0f32;
    let long_blocks: bool = b0 == 1;
    let mut cm: u32 = 0u32;
    n_b /= blocks;
    let mut n_b0: i32 = n_b;
    let mut split: bool = false;
    let mut stereo: bool = false;
    split = {
        let slot = &raw mut stereo;
        *slot = !std::ptr::eq(y, std::ptr::null_mut());
        *slot
    };
    if n == 1 {
        let mut p: *mut f32 = x;
        let mut c: i32 = 0;
        loop {
            let mut sign: i32 = 0;
            if (*ctx).remaining_bits >= (1 << 3) {
                sign = ahopus_bits(rd, 1u32) as i32;
                (*ctx).remaining_bits -= 1 << 3;
                b -= 1 << 3;
            }
            (*p) = if sign != 0 { -1f32 } else { 1f32 };
            p = y;
            if !(({
                let slot = &raw mut c;
                let prev = *slot;
                *slot = prev + 1;
                *slot
            }) < (1 + (stereo as i32)))
            {
                break;
            }
        }
        if !lowband_out.is_null() {
            (*lowband_out) = *x;
        }
        return 1u32;
    }
    if (!stereo) && (level == 0) {
        if tf_change > 0 {
            recombine = tf_change;
        }
        if (!lowband.is_null())
            && (((recombine != 0) || (((n_b & 1) == 0) && (tf_change < 0))) || (b0 > 1))
        {
            memcpy(
                (*ctx).lowband_scratch as *mut c_void,
                lowband as *const c_void,
                (n as usize).wrapping_mul(size_of::<f32>()),
            );
            lowband = (*ctx).lowband_scratch;
        }
        for k in 0..recombine {
            static bit_interleave_table: [u8; 16] = [
                0u8, 1u8, 1u8, 1u8, 2u8, 3u8, 3u8, 3u8, 2u8, 3u8, 3u8, 3u8, 2u8, 3u8, 3u8, 3u8,
            ];
            if !lowband.is_null() {
                haar1(lowband, n >> k, 1 << k);
            }
            fill = (bit_interleave_table[(fill & 15) as usize] as i32)
                | ((bit_interleave_table[(fill >> 4) as usize] as i32) << 2);
        }
        blocks >>= recombine;
        n_b <<= recombine;
        while ((n_b & 1) == 0) && (tf_change < 0) {
            if !lowband.is_null() {
                haar1(lowband, n_b, blocks);
            }
            fill |= fill << blocks;
            blocks <<= 1;
            n_b >>= 1;
            time_divide += 1;
            tf_change += 1;
        }
        b0 = blocks;
        n_b0 = n_b;
        if (b0 > 1) && (!lowband.is_null()) {
            deinterleave_hadamard(
                lowband,
                n_b >> recombine,
                b0 << recombine,
                long_blocks as i32,
            );
        }
    }

    /* Split a band that would need more than its cache allows. */
    if (((!stereo) && (lm != (-1))) && (n > 2))
        && (b > (((*cache_for(lm, i).wrapping_offset((*cache_for(lm, i)) as isize)) as i32) + 12))
    {
        n >>= 1;
        y = x.wrapping_offset(n as isize);
        split = true;
        lm -= 1;
        if blocks == 1 {
            fill = (fill & 1) | (fill << 1);
        }
        blocks = (blocks + 1) >> 1;
    }
    if split {
        let mut itheta: i32 = 0;
        let mut mbits: i32 = 0;
        let mut sbits: i32 = 0;
        let mut delta: i32 = 0;
        let mut imid: i32 = 0;
        let mut iside: i32 = 0;
        let pulse_cap: i32 = (ahopus_logn[i as usize] as i32) + (lm * (1 << 3));
        let offset: i32 = (pulse_cap >> 1) - (if stereo && (n == 2) { 16 } else { 4 });
        let mut qn: i32 = compute_qn(n, b, offset, pulse_cap, stereo as i32);
        if stereo && (i >= (*ctx).intensity) {
            qn = 1;
        }
        let tell: u32 = ahopus_tell_frac(rd as *const ahopus_range);
        if qn != 1 {
            if stereo && (n > 2) {
                /* A step: probability 3 up to the middle, 1 after. */
                let p0: i32 = 3;
                let x0: i32 = qn / 2;
                let ft: i32 = (p0 * (x0 + 1)) + x0;
                let mut xv: i32 = 0;
                let fs: i32 = ahopus_decode(rd, ft as u32) as i32;
                xv = if fs < ((x0 + 1) * p0) {
                    fs / p0
                } else {
                    (x0 + 1) + (fs - ((x0 + 1) * p0))
                };
                ahopus_update(
                    rd,
                    (if xv <= x0 {
                        p0 * xv
                    } else {
                        ((xv - 1) - x0) + ((x0 + 1) * p0)
                    }) as u32,
                    (if xv <= x0 {
                        p0 * (xv + 1)
                    } else {
                        (xv - x0) + ((x0 + 1) * p0)
                    }) as u32,
                    ft as u32,
                );
                itheta = xv;
            } else {
                if (b0 > 1) || stereo {
                    itheta = ahopus_uint(rd, (qn as u32).wrapping_add(1u32)) as i32;
                } else {
                    /* Triangular */
                    let mut fs: i32 = 1;
                    let mut fl: i32 = 0;
                    let ft: i32 = ((qn >> 1) + 1) * ((qn >> 1) + 1);
                    let fm: i32 = ahopus_decode(rd, ft as u32) as i32;
                    if fm < (((qn >> 1) * ((qn >> 1) + 1)) >> 1) {
                        itheta =
                            ((isqrt32(8u32.wrapping_mul(fm as u32).wrapping_add(1u32)) as i32) - 1)
                                >> 1;
                        fs = itheta + 1;
                        fl = (itheta * (itheta + 1)) >> 1;
                    } else {
                        itheta = ((2 * (qn + 1))
                            - (isqrt32(8u32.wrapping_mul(((ft - fm) - 1) as u32).wrapping_add(1u32))
                                as i32))
                            >> 1;
                        fs = (qn + 1) - itheta;
                        fl = ft - ((((qn + 1) - itheta) * ((qn + 2) - itheta)) >> 1);
                    }
                    ahopus_update(rd, fl as u32, (fl + fs) as u32, ft as u32);
                }
            }
            itheta = (itheta * 16384) / qn;
        } else {
            if stereo {
                if (b > (2 << 3)) && ((*ctx).remaining_bits > (2 << 3)) {
                    inv = ahopus_bit_logp(rd, 2u32);
                } else {
                    inv = 0;
                }
                itheta = 0;
            }
        }
        let qalloc: i32 = ahopus_tell_frac(rd as *const ahopus_range).wrapping_sub(tell) as i32;
        b -= qalloc;
        let orig_fill: i32 = fill;
        if itheta == 0 {
            imid = 32767;
            iside = 0;
            fill &= (1 << blocks) - 1;
            delta = -16384;
        } else {
            if itheta == 16384 {
                imid = 0;
                iside = 32767;
                fill &= ((1 << blocks) - 1) << blocks;
                delta = 16384;
            } else {
                imid = bitexact_cos(itheta);
                iside = bitexact_cos(16384 - itheta);
                delta = frac_mul16((n - 1) << 7, bitexact_log2tan(iside, imid));
            }
        }
        mid = (1f32 / 32768f32) * (imid as f32);
        side = (1f32 / 32768f32) * (iside as f32);
        if (n == 2) && stereo {
            /* The side of a two-line stereo band is one sign bit. */
            let mut sign: i32 = 0;
            mbits = b;
            sbits = if (itheta != 0) && (itheta != 16384) {
                1 << 3
            } else {
                0
            };
            mbits -= sbits;
            let c: i32 = (itheta > 8192) as i32;
            (*ctx).remaining_bits -= qalloc + sbits;
            let x2: *mut f32 = if c != 0 { y } else { x };
            let y2: *mut f32 = if c != 0 { x } else { y };
            if sbits != 0 {
                sign = ahopus_bits(rd, 1u32) as i32;
            }
            sign = 1 - (2 * sign);
            cm = quant_band(
                ctx,
                x2,
                std::ptr::null_mut(),
                n,
                mbits,
                blocks,
                lowband,
                lm,
                lowband_out,
                level,
                gain,
                orig_fill,
            );
            (*y2) = ((-sign) as f32) * (*x2.add(1));
            (*y2.add(1)) = (sign as f32) * (*x2);
            (*x) *= mid;
            (*x.add(1)) *= mid;
            (*y) *= side;
            (*y.add(1)) *= side;
            let mut tmp: f32 = *x;
            (*x) = tmp - (*y);
            (*y) += tmp;
            tmp = *x.add(1);
            (*x.add(1)) = tmp - (*y.add(1));
            (*y.add(1)) = tmp + (*y.add(1));
        } else {
            let mut next_lowband2: *mut f32 = std::ptr::null_mut();
            let mut next_lowband_out1: *mut f32 = std::ptr::null_mut();
            let mut next_level: i32 = 0;
            if ((b0 > 1) && (!stereo)) && ((itheta & 16383) != 0) {
                if itheta > 8192 {
                    delta -= delta >> (4 - lm);
                } else {
                    delta = imin(0, delta + ((n << 3) >> (5 - lm)));
                }
            }
            mbits = imax(0, imin(b, (b - delta) / 2));
            sbits = b - mbits;
            (*ctx).remaining_bits -= qalloc;
            if (!lowband.is_null()) && (!stereo) {
                next_lowband2 = lowband.wrapping_offset(n as isize);
            }
            if stereo {
                next_lowband_out1 = lowband_out;
            } else {
                next_level = level + 1;
            }
            let mut rebalance: i32 = (*ctx).remaining_bits;
            let shift_side: i32 = (b0 >> 1) & ((stereo as i32) - 1);
            if mbits >= sbits {
                cm = quant_band(
                    ctx,
                    x,
                    std::ptr::null_mut(),
                    n,
                    mbits,
                    blocks,
                    lowband,
                    lm,
                    next_lowband_out1,
                    next_level,
                    if stereo { 1f32 } else { gain * mid },
                    fill,
                );
                rebalance = mbits - (rebalance - (*ctx).remaining_bits);
                if (rebalance > (3 << 3)) && (itheta != 0) {
                    sbits += rebalance - (3 << 3);
                }
                cm |= quant_band(
                    ctx,
                    y,
                    std::ptr::null_mut(),
                    n,
                    sbits,
                    blocks,
                    next_lowband2,
                    lm,
                    std::ptr::null_mut(),
                    next_level,
                    gain * side,
                    fill >> blocks,
                ) << shift_side;
            } else {
                cm = quant_band(
                    ctx,
                    y,
                    std::ptr::null_mut(),
                    n,
                    sbits,
                    blocks,
                    next_lowband2,
                    lm,
                    std::ptr::null_mut(),
                    next_level,
                    gain * side,
                    fill >> blocks,
                ) << shift_side;
                rebalance = sbits - (rebalance - (*ctx).remaining_bits);
                if (rebalance > (3 << 3)) && (itheta != 16384) {
                    mbits += rebalance - (3 << 3);
                }
                cm |= quant_band(
                    ctx,
                    x,
                    std::ptr::null_mut(),
                    n,
                    mbits,
                    blocks,
                    lowband,
                    lm,
                    next_lowband_out1,
                    next_level,
                    if stereo { 1f32 } else { gain * mid },
                    fill,
                );
            }
        }
    } else {
        /* No split: the pulses themselves. */
        let mut q: i32 = bits2pulses(i, lm, b);
        let mut curr_bits: i32 = pulses2bits(i, lm, q);
        (*ctx).remaining_bits -= curr_bits;
        while ((*ctx).remaining_bits < 0) && (q > 0) {
            (*ctx).remaining_bits += curr_bits;
            q -= 1;
            curr_bits = pulses2bits(i, lm, q);
            (*ctx).remaining_bits -= curr_bits;
        }
        if q != 0 {
            cm = alg_unquant(x, n, get_pulses(q), (*ctx).spread, blocks, rd, gain);
        } else {
            let cm_mask: u32 = ((1usize << blocks) as u32).wrapping_sub(1u32);
            fill &= cm_mask as i32;
            if fill == 0 {
                memset(
                    x as *mut c_void,
                    0,
                    (n as usize).wrapping_mul(size_of::<f32>()),
                );
            } else {
                if std::ptr::eq(lowband, std::ptr::null_mut()) {
                    for j in 0..n {
                        (*(*ctx).seed) = lcg_rand(*(*ctx).seed);
                        (*x.wrapping_offset(j as isize)) = (((*(*ctx).seed) as i32) >> 20) as f32;
                    }
                    cm = cm_mask;
                } else {
                    for j in 0..n {
                        (*(*ctx).seed) = lcg_rand(*(*ctx).seed);
                        let tmp: f32 = 1f32 / 256f32;
                        (*x.wrapping_offset(j as isize)) = (*lowband.wrapping_offset(j as isize))
                            + (if ((*(*ctx).seed) & 32768u32) != 0 {
                                tmp
                            } else {
                                -tmp
                            });
                    }
                    cm = fill as u32;
                }
                renormalise_vector(x, n, gain);
            }
        }
    }
    if stereo {
        if n != 2 {
            stereo_merge(x, y, mid, n);
        }
        if inv != 0 {
            for j in 0..n {
                (*y.wrapping_offset(j as isize)) = -(*y.wrapping_offset(j as isize));
            }
        }
    } else {
        if level == 0 {
            if b0 > 1 {
                interleave_hadamard(x, n_b >> recombine, b0 << recombine, long_blocks as i32);
            }
            n_b = n_b0;
            blocks = b0;
            for _ in 0..time_divide {
                blocks >>= 1;
                n_b <<= 1;
                cm = cm | (cm >> blocks);
                haar1(x, n_b, blocks);
            }
            for k in 0..recombine {
                static bit_deinterleave_table: [u8; 16] = [
                    0u8, 3u8, 12u8, 15u8, 48u8, 51u8, 60u8, 63u8, 192u8, 195u8, 204u8, 207u8,
                    240u8, 243u8, 252u8, 255u8,
                ];
                cm = bit_deinterleave_table[cm as usize] as u32;
                haar1(x, n0 >> k, 1 << k);
            }
            blocks <<= recombine;
            if !lowband_out.is_null() {
                let nn: f32 = (n0 as f64).sqrt() as f32;
                for j in 0..n0 {
                    (*lowband_out.wrapping_offset(j as isize)) =
                        nn * (*x.wrapping_offset(j as isize));
                }
            }
            cm &= (1u32 << blocks).wrapping_sub(1u32);
        }
    }
    cm
}

unsafe fn quant_all_bands(
    st: *mut ahopus_celt,
    x_: *mut f32,
    y_: *mut f32,
    collapse_masks: *mut u8,
    pulses: *const i32,
    short_blocks: i32,
    spread: i32,
    mut dual_stereo: i32,
    intensity: i32,
    tf_res: *const i32,
    total_bits: i32,
    mut balance: i32,
    rd: *mut ahopus_range,
    lm: i32,
    coded_bands: i32,
) {
    let eb: *const i16 = (&raw const ahopus_ebands) as *const i16;
    let start: i32 = (*st).start;
    let end: i32 = (*st).end;
    let m: i32 = 1 << lm;
    let c: i32 = if !y_.is_null() { 2 } else { 1 };
    let blocks: i32 = if short_blocks != 0 { m } else { 1 };
    let mut norm: [f32; 1600] = [0.0; 1600];
    let mut scratch: [f32; 176] = [0.0; 176];
    let norm2: *mut f32 =
        ((&raw mut norm) as *mut f32).wrapping_offset((m * ((*eb.add(21)) as i32)) as isize);
    let mut lowband_offset: i32 = 0;
    let mut update_lowband: bool = true;
    let mut ctx: band_ctx = band_ctx {
        rd,
        band: 0,
        intensity,
        spread,
        tf_change: 0,
        remaining_bits: 0,
        seed: (&raw mut (*st).rng),
        lowband_scratch: ((&raw mut scratch) as *mut f32),
    };
    for i in start..end {
        let x: *mut f32 =
            x_.wrapping_offset((m * ((*eb.wrapping_offset(i as isize)) as i32)) as isize);
        let y: *mut f32 = if !y_.is_null() {
            y_.wrapping_offset((m * ((*eb.wrapping_offset(i as isize)) as i32)) as isize)
        } else {
            std::ptr::null_mut()
        };
        let n: i32 = (m * ((*eb.wrapping_offset((i + 1) as isize)) as i32))
            - (m * ((*eb.wrapping_offset(i as isize)) as i32));
        let tell: i32 = ahopus_tell_frac(rd as *const ahopus_range) as i32;
        let mut b: i32 = 0;
        let mut effective_lowband: i32 = -1;
        let mut x_cm: u32 = 0;
        let mut y_cm: u32 = 0;
        if i != start {
            balance -= tell;
        }
        ctx.remaining_bits = (total_bits - tell) - 1;
        if i <= (coded_bands - 1) {
            let curr_balance: i32 = balance / imin(3, coded_bands - i);
            b = imax(
                0,
                imin(
                    16383,
                    imin(
                        ctx.remaining_bits + 1,
                        (*pulses.wrapping_offset(i as isize)) + curr_balance,
                    ),
                ),
            );
        } else {
            b = 0;
        }
        if ((((m * ((*eb.wrapping_offset(i as isize)) as i32)) - n)
            >= (m * ((*eb.wrapping_offset(start as isize)) as i32)))
            || (i == (start + 1)))
            && (update_lowband || (lowband_offset == 0))
        {
            lowband_offset = i;
        }
        if i == (start + 1) {
            /* RFC 8251: repeat part of the first band so the second can fold. */
            let n1: i32 = m
                * (((*eb.wrapping_offset((start + 1) as isize)) as i32)
                    - ((*eb.wrapping_offset(start as isize)) as i32));
            let n2: i32 = m
                * (((*eb.wrapping_offset((start + 2) as isize)) as i32)
                    - ((*eb.wrapping_offset((start + 1) as isize)) as i32));
            let offset: i32 = m * ((*eb.wrapping_offset(start as isize)) as i32);
            if n2 > n1 {
                memmove(
                    (&raw mut norm[(offset + n1) as usize]) as *mut c_void,
                    (&raw mut norm[((offset + (2 * n1)) - n2) as usize]) as *const c_void,
                    ((n2 - n1) as usize).wrapping_mul(size_of::<f32>()),
                );
                if c == 2 {
                    memmove(
                        (&raw mut (*norm2.wrapping_offset((offset + n1) as isize))) as *mut c_void,
                        (&raw mut (*norm2.wrapping_offset(((offset + (2 * n1)) - n2) as isize)))
                            as *const c_void,
                        ((n2 - n1) as usize).wrapping_mul(size_of::<f32>()),
                    );
                }
            }
        }
        ctx.band = i;
        ctx.tf_change = *tf_res.wrapping_offset(i as isize);
        if (lowband_offset != 0) && (((spread != 3) || (blocks > 1)) || (ctx.tf_change < 0)) {
            effective_lowband = imax(
                m * ((*eb.wrapping_offset(start as isize)) as i32),
                (m * ((*eb.wrapping_offset(lowband_offset as isize)) as i32)) - n,
            );
            let mut fold_start: i32 = lowband_offset;
            while (m
                * ((*eb.wrapping_offset(
                    ({
                        let slot = &raw mut fold_start;
                        let prev = *slot;
                        *slot = prev - 1;
                        *slot
                    }) as isize,
                )) as i32))
                > effective_lowband
            {}
            let mut fold_end: i32 = lowband_offset - 1;
            while (({
                let slot = &raw mut fold_end;
                let prev = *slot;
                *slot = prev + 1;
                *slot
            }) < i)
                && ((m * ((*eb.wrapping_offset(fold_end as isize)) as i32))
                    < (effective_lowband + n))
            {}
            x_cm = {
                let slot = &raw mut y_cm;
                *slot = 0u32;
                *slot
            };
            let mut fold_i: i32 = fold_start;
            loop {
                x_cm |= (*collapse_masks.wrapping_offset((fold_i * c) as isize)) as u32;
                y_cm |= (*collapse_masks.wrapping_offset((((fold_i * c) + c) - 1) as isize)) as u32;
                if !(({
                    let slot = &raw mut fold_i;
                    let prev = *slot;
                    *slot = prev + 1;
                    *slot
                }) < fold_end)
                {
                    break;
                }
            }
        } else {
            x_cm = {
                let slot = &raw mut y_cm;
                *slot = (1u32 << blocks).wrapping_sub(1u32);
                *slot
            };
        }
        if (dual_stereo != 0) && (i == intensity) {
            dual_stereo = 0;
            {
                let mut j: i32 = m * ((*eb.wrapping_offset(start as isize)) as i32);
                while j < (m * ((*eb.wrapping_offset(i as isize)) as i32)) {
                    norm[j as usize] =
                        0.5f32 * (norm[j as usize] + (*norm2.wrapping_offset(j as isize)));
                    j += 1;
                }
            }
        }
        if dual_stereo != 0 {
            x_cm = quant_band(
                (&raw mut ctx),
                x,
                std::ptr::null_mut(),
                n,
                b / 2,
                blocks,
                if effective_lowband != (-1) {
                    ((&raw mut norm) as *mut f32).wrapping_offset(effective_lowband as isize)
                } else {
                    std::ptr::null_mut()
                },
                lm,
                ((&raw mut norm) as *mut f32)
                    .wrapping_offset((m * ((*eb.wrapping_offset(i as isize)) as i32)) as isize),
                0,
                1f32,
                x_cm as i32,
            );
            y_cm = quant_band(
                (&raw mut ctx),
                y,
                std::ptr::null_mut(),
                n,
                b / 2,
                blocks,
                if effective_lowband != (-1) {
                    norm2.wrapping_offset(effective_lowband as isize)
                } else {
                    std::ptr::null_mut()
                },
                lm,
                norm2.wrapping_offset((m * ((*eb.wrapping_offset(i as isize)) as i32)) as isize),
                0,
                1f32,
                y_cm as i32,
            );
        } else {
            x_cm = quant_band(
                (&raw mut ctx),
                x,
                y,
                n,
                b,
                blocks,
                if effective_lowband != (-1) {
                    ((&raw mut norm) as *mut f32).wrapping_offset(effective_lowband as isize)
                } else {
                    std::ptr::null_mut()
                },
                lm,
                ((&raw mut norm) as *mut f32)
                    .wrapping_offset((m * ((*eb.wrapping_offset(i as isize)) as i32)) as isize),
                0,
                1f32,
                (x_cm | y_cm) as i32,
            );
            y_cm = x_cm;
        }
        (*collapse_masks.wrapping_offset((i * c) as isize)) = x_cm as u8;
        (*collapse_masks.wrapping_offset((((i * c) + c) - 1) as isize)) = y_cm as u8;
        balance += (*pulses.wrapping_offset(i as isize)) + tell;
        update_lowband = b > (n << 3);
    }
}

/* ---- energy ---------------------------------------------------------------- */
unsafe fn unquant_coarse_energy(
    st: *mut ahopus_celt,
    intra: i32,
    rd: *mut ahopus_range,
    c_count: i32,
    lm: i32,
) {
    let prob: *const u8 =
        (&raw const ahopus_e_prob_model[lm as usize][intra as usize]) as *const u8;
    let mut prev: [f32; 2] = [0f32, 0f32];
    let coef: f32 = if intra != 0 {
        0f32
    } else {
        pred_coef[lm as usize]
    };
    let beta: f32 = if intra != 0 {
        beta_intra
    } else {
        beta_coef[lm as usize]
    };
    let budget: i32 = ((*rd).storage as i32) * 8;
    {
        let mut i: i32 = (*st).start;
        while i < (*st).end {
            for c in 0..c_count {
                let mut qi: i32 = 0;
                let tell: i32 = ahopus_tell(rd as *const ahopus_range);
                if (budget - tell) >= 15 {
                    let pi: i32 = 2 * imin(i, 20);
                    qi = ahopus_laplace(
                        rd,
                        ((*prob.wrapping_offset(pi as isize)) as u32) << 7,
                        ((*prob.wrapping_offset((pi + 1) as isize)) as i32) << 6,
                    );
                } else {
                    if (budget - tell) >= 2 {
                        qi = ahopus_icdf(rd, (&raw const small_energy_icdf) as *const u8, 2u32);
                        qi = (qi >> 1) ^ (-(qi & 1));
                    } else {
                        if (budget - tell) >= 1 {
                            qi = -ahopus_bit_logp(rd, 1u32);
                        } else {
                            qi = -1;
                        }
                    }
                }
                let q: f32 = qi as f32;
                let e: *mut f32 = (&raw mut (*st).old_band_e[(i + (c * 21)) as usize]);
                if (*e) < (-9f32) {
                    (*e) = -9f32;
                }
                let tmp: f32 = ((coef * (*e)) + prev[c as usize]) + q;
                (*e) = tmp;
                prev[c as usize] = (prev[c as usize] + q) - (beta * q);
            }
            i += 1;
        }
    }
}

unsafe fn unquant_fine_energy(
    st: *mut ahopus_celt,
    fine_quant: *const i32,
    rd: *mut ahopus_range,
    c_count: i32,
) {
    {
        let mut i: i32 = (*st).start;
        while i < (*st).end {
            if (*fine_quant.wrapping_offset(i as isize)) <= 0 {
                i += 1;
                continue;
            }
            for c in 0..c_count {
                let q2: i32 =
                    ahopus_bits(rd, (*fine_quant.wrapping_offset(i as isize)) as u32) as i32;
                let offset: f32 = ((((q2 as f32) + 0.5f32)
                    * ((1 << (14 - (*fine_quant.wrapping_offset(i as isize)))) as f32))
                    * (1f32 / 16384f32))
                    - 0.5f32;
                (*st).old_band_e[(i + (c * 21)) as usize] += offset;
            }
            i += 1;
        }
    }
}

unsafe fn unquant_energy_finalise(
    st: *mut ahopus_celt,
    fine_quant: *const i32,
    fine_priority: *const i32,
    mut bits_left: i32,
    rd: *mut ahopus_range,
    c_count: i32,
) {
    for prio in 0..2 {
        {
            let mut i: i32 = (*st).start;
            while (i < (*st).end) && (bits_left >= c_count) {
                if ((*fine_quant.wrapping_offset(i as isize)) >= 8)
                    || ((*fine_priority.wrapping_offset(i as isize)) != prio)
                {
                    i += 1;
                    continue;
                }
                for c in 0..c_count {
                    let q2: i32 = ahopus_bits(rd, 1u32) as i32;
                    let offset: f32 = (((q2 as f32) - 0.5f32)
                        * ((1 << ((14 - (*fine_quant.wrapping_offset(i as isize))) - 1)) as f32))
                        * (1f32 / 16384f32);
                    (*st).old_band_e[(i + (c * 21)) as usize] += offset;
                    bits_left -= 1;
                }
                i += 1;
            }
        }
    }
}

/* ---- allocation -------------------------------------------------------------- */
unsafe fn interp_bits2pulses(
    st: *mut ahopus_celt,
    skip_start: i32,
    bits1: *const i32,
    bits2: *const i32,
    thresh: *const i32,
    cap: *const i32,
    mut total: i32,
    out_balance: *mut i32,
    skip_rsv: i32,
    intensity: *mut i32,
    mut intensity_rsv: i32,
    dual_stereo: *mut i32,
    mut dual_stereo_rsv: i32,
    bits: *mut i32,
    ebits: *mut i32,
    fine_priority: *mut i32,
    c_count: i32,
    lm: i32,
    rd: *mut ahopus_range,
) -> i32 {
    let eb: *const i16 = (&raw const ahopus_ebands) as *const i16;
    let start: i32 = (*st).start;
    let end: i32 = (*st).end;
    let alloc_floor: i32 = c_count << 3;
    let stereo: i32 = (c_count > 1) as i32;
    let log_m: i32 = lm << 3;
    let mut lo: i32 = 0;
    let mut hi: i32 = 1 << 6;
    let mut coded_bands: i32 = 0;
    let mut psum: i32 = 0;
    for _ in 0..6 {
        let mid: i32 = (lo + hi) >> 1;
        let mut done: bool = false;
        psum = 0;
        {
            let mut j: i32 = end;
            while ({
                let slot = &raw mut j;
                let prev = *slot;
                *slot = prev - 1;
                prev
            }) > start
            {
                let tmp: i32 = (*bits1.wrapping_offset(j as isize))
                    + ((mid * (*bits2.wrapping_offset(j as isize))) >> 6);
                if (tmp >= (*thresh.wrapping_offset(j as isize))) || done {
                    done = true;
                    psum += imin(tmp, *cap.wrapping_offset(j as isize));
                } else {
                    if tmp >= alloc_floor {
                        psum += alloc_floor;
                    }
                }
            }
        }
        if psum > total {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    psum = 0;
    let mut done: bool = false;
    {
        let mut j: i32 = end;
        while ({
            let slot = &raw mut j;
            let prev = *slot;
            *slot = prev - 1;
            prev
        }) > start
        {
            let mut tmp: i32 = (*bits1.wrapping_offset(j as isize))
                + ((lo * (*bits2.wrapping_offset(j as isize))) >> 6);
            if (tmp < (*thresh.wrapping_offset(j as isize))) && (!done) {
                tmp = if tmp >= alloc_floor { alloc_floor } else { 0 };
            } else {
                done = true;
            }
            tmp = imin(tmp, *cap.wrapping_offset(j as isize));
            (*bits.wrapping_offset(j as isize)) = tmp;
            psum += tmp;
        }
    }

    /* Bands to skip, from the top. */
    {
        coded_bands = end;
        loop {
            let j: i32 = coded_bands - 1;
            if j <= skip_start {
                total += skip_rsv;
                break;
            }
            let mut left: i32 = total - psum;
            let percoeff: i32 = left
                / (((*eb.wrapping_offset(coded_bands as isize)) as i32)
                    - ((*eb.wrapping_offset(start as isize)) as i32));
            left -= (((*eb.wrapping_offset(coded_bands as isize)) as i32)
                - ((*eb.wrapping_offset(start as isize)) as i32))
                * percoeff;
            let rem: i32 = imax(
                left - (((*eb.wrapping_offset(j as isize)) as i32)
                    - ((*eb.wrapping_offset(start as isize)) as i32)),
                0,
            );
            let band_width: i32 = ((*eb.wrapping_offset(coded_bands as isize)) as i32)
                - ((*eb.wrapping_offset(j as isize)) as i32);
            let mut band_bits: i32 =
                ((*bits.wrapping_offset(j as isize)) + (percoeff * band_width)) + rem;
            if band_bits >= imax(*thresh.wrapping_offset(j as isize), alloc_floor + (1 << 3)) {
                if ahopus_bit_logp(rd, 1u32) != 0 {
                    break;
                }
                psum += 1 << 3;
                band_bits -= 1 << 3;
            }
            psum -= (*bits.wrapping_offset(j as isize)) + intensity_rsv;
            if intensity_rsv > 0 {
                intensity_rsv = log2_frac_table[(j - start) as usize] as i32;
            }
            psum += intensity_rsv;
            if band_bits >= alloc_floor {
                psum += alloc_floor;
                (*bits.wrapping_offset(j as isize)) = alloc_floor;
            } else {
                (*bits.wrapping_offset(j as isize)) = 0;
            }
            coded_bands -= 1;
        }
    }
    if intensity_rsv > 0 {
        (*intensity) = start + (ahopus_uint(rd, ((coded_bands + 1) - start) as u32) as i32);
    } else {
        (*intensity) = 0;
    }
    if (*intensity) <= start {
        total += dual_stereo_rsv;
        dual_stereo_rsv = 0;
    }
    (*dual_stereo) = if dual_stereo_rsv > 0 {
        ahopus_bit_logp(rd, 1u32)
    } else {
        0
    };
    let mut left: i32 = total - psum;
    let percoeff: i32 = left
        / (((*eb.wrapping_offset(coded_bands as isize)) as i32)
            - ((*eb.wrapping_offset(start as isize)) as i32));
    left -= (((*eb.wrapping_offset(coded_bands as isize)) as i32)
        - ((*eb.wrapping_offset(start as isize)) as i32))
        * percoeff;
    for j in start..coded_bands {
        (*bits.wrapping_offset(j as isize)) += percoeff
            * (((*eb.wrapping_offset((j + 1) as isize)) as i32)
                - ((*eb.wrapping_offset(j as isize)) as i32));
    }
    for j in start..coded_bands {
        let tmp: i32 = if left
            < (((*eb.wrapping_offset((j + 1) as isize)) as i32)
                - ((*eb.wrapping_offset(j as isize)) as i32))
        {
            left
        } else {
            ((*eb.wrapping_offset((j + 1) as isize)) as i32)
                - ((*eb.wrapping_offset(j as isize)) as i32)
        };
        (*bits.wrapping_offset(j as isize)) += tmp;
        left -= tmp;
    }
    let mut balance: i32 = 0;
    let mut j: i32 = 0;
    {
        j = start;
        while j < coded_bands {
            let n0: i32 = ((*eb.wrapping_offset((j + 1) as isize)) as i32)
                - ((*eb.wrapping_offset(j as isize)) as i32);
            let n: i32 = n0 << lm;
            let mut excess: i32 = 0;
            (*bits.wrapping_offset(j as isize)) += balance;
            if n > 1 {
                excess = imax(
                    (*bits.wrapping_offset(j as isize)) - (*cap.wrapping_offset(j as isize)),
                    0,
                );
                (*bits.wrapping_offset(j as isize)) -= excess;
                let den: i32 = (c_count * n)
                    + (if (((c_count == 2) && (n > 2)) && ((*dual_stereo) == 0))
                        && (j < (*intensity))
                    {
                        1
                    } else {
                        0
                    });
                let nclogn: i32 = den * ((ahopus_logn[j as usize] as i32) + log_m);
                let mut offset: i32 = (nclogn >> 1) - (den * 21);
                if n == 2 {
                    offset += (den << 3) >> 2;
                }
                if ((*bits.wrapping_offset(j as isize)) + offset) < ((den * 2) << 3) {
                    offset += nclogn >> 2;
                } else {
                    if ((*bits.wrapping_offset(j as isize)) + offset) < ((den * 3) << 3) {
                        offset += nclogn >> 3;
                    }
                }
                (*ebits.wrapping_offset(j as isize)) = imax(
                    0,
                    (((*bits.wrapping_offset(j as isize)) + offset) + (den << (3 - 1)))
                        / (den << 3),
                );
                if (c_count * (*ebits.wrapping_offset(j as isize)))
                    > ((*bits.wrapping_offset(j as isize)) >> 3)
                {
                    (*ebits.wrapping_offset(j as isize)) =
                        ((*bits.wrapping_offset(j as isize)) >> stereo) >> 3;
                }
                (*ebits.wrapping_offset(j as isize)) = imin(*ebits.wrapping_offset(j as isize), 8);
                (*fine_priority.wrapping_offset(j as isize)) =
                    (((*ebits.wrapping_offset(j as isize)) * (den << 3))
                        >= ((*bits.wrapping_offset(j as isize)) + offset))
                        as i32;
                (*bits.wrapping_offset(j as isize)) -=
                    (c_count * (*ebits.wrapping_offset(j as isize))) << 3;
            } else {
                excess = imax(0, (*bits.wrapping_offset(j as isize)) - (c_count << 3));
                (*bits.wrapping_offset(j as isize)) -= excess;
                (*ebits.wrapping_offset(j as isize)) = 0;
                (*fine_priority.wrapping_offset(j as isize)) = 1;
            }
            if excess > 0 {
                let extra_fine: i32 = imin(
                    excess >> (stereo + 3),
                    8 - (*ebits.wrapping_offset(j as isize)),
                );
                (*ebits.wrapping_offset(j as isize)) += extra_fine;
                let extra_bits: i32 = (extra_fine * c_count) << 3;
                (*fine_priority.wrapping_offset(j as isize)) =
                    (extra_bits >= (excess - balance)) as i32;
                excess -= extra_bits;
            }
            balance = excess;
            j += 1;
        }
    }
    (*out_balance) = balance;
    {
        while j < end {
            (*ebits.wrapping_offset(j as isize)) =
                ((*bits.wrapping_offset(j as isize)) >> stereo) >> 3;
            (*bits.wrapping_offset(j as isize)) = 0;
            (*fine_priority.wrapping_offset(j as isize)) =
                ((*ebits.wrapping_offset(j as isize)) < 1) as i32;
            j += 1;
        }
    }
    coded_bands
}

unsafe fn compute_allocation(
    st: *mut ahopus_celt,
    offsets: *const i32,
    cap: *const i32,
    alloc_trim: i32,
    intensity: *mut i32,
    dual_stereo: *mut i32,
    mut total: i32,
    balance: *mut i32,
    pulses: *mut i32,
    ebits: *mut i32,
    fine_priority: *mut i32,
    c_count: i32,
    lm: i32,
    rd: *mut ahopus_range,
) -> i32 {
    let eb: *const i16 = (&raw const ahopus_ebands) as *const i16;
    let start: i32 = (*st).start;
    let end: i32 = (*st).end;
    let mut bits1: [i32; 21] = [0; 21];
    let mut bits2: [i32; 21] = [0; 21];
    let mut thresh: [i32; 21] = [0; 21];
    let mut trim_offset: [i32; 21] = [0; 21];
    let mut skip_start: i32 = start;
    let mut intensity_rsv: i32 = 0;
    let mut dual_stereo_rsv: i32 = 0;
    total = if total > 0 { total } else { 0 };
    let skip_rsv: i32 = if total >= (1 << 3) { 1 << 3 } else { 0 };
    total -= skip_rsv;
    if c_count == 2 {
        intensity_rsv = log2_frac_table[(end - start) as usize] as i32;
        if intensity_rsv > total {
            intensity_rsv = 0;
        } else {
            total -= intensity_rsv;
            dual_stereo_rsv = if total >= (1 << 3) { 1 << 3 } else { 0 };
            total -= dual_stereo_rsv;
        }
    }
    for j in start..end {
        thresh[j as usize] = imax(
            c_count << 3,
            (((3 * (((*eb.wrapping_offset((j + 1) as isize)) as i32)
                - ((*eb.wrapping_offset(j as isize)) as i32)))
                << lm)
                << 3)
                >> 4,
        );
        trim_offset[j as usize] = ((((c_count
            * (((*eb.wrapping_offset((j + 1) as isize)) as i32)
                - ((*eb.wrapping_offset(j as isize)) as i32)))
            * ((alloc_trim - 5) - lm))
            * ((end - j) - 1))
            * (1 << (lm + 3)))
            >> 6;
        if ((((*eb.wrapping_offset((j + 1) as isize)) as i32)
            - ((*eb.wrapping_offset(j as isize)) as i32))
            << lm)
            == 1
        {
            trim_offset[j as usize] -= c_count << 3;
        }
    }
    let mut lo: i32 = 1;
    let mut hi: i32 = 11 - 1;
    loop {
        let mut done: bool = false;
        let mut psum: i32 = 0;
        let mid: i32 = (lo + hi) >> 1;
        {
            let mut j: i32 = end;
            while ({
                let slot = &raw mut j;
                let prev = *slot;
                *slot = prev - 1;
                prev
            }) > start
            {
                let n: i32 = ((*eb.wrapping_offset((j + 1) as isize)) as i32)
                    - ((*eb.wrapping_offset(j as isize)) as i32);
                let mut bitsj: i32 = (((c_count * n)
                    * (ahopus_band_allocation[((mid * 21) + j) as usize] as i32))
                    << lm)
                    >> 2;
                if bitsj > 0 {
                    bitsj = imax(0, bitsj + trim_offset[j as usize]);
                }
                bitsj += *offsets.wrapping_offset(j as isize);
                if (bitsj >= thresh[j as usize]) || done {
                    done = true;
                    psum += imin(bitsj, *cap.wrapping_offset(j as isize));
                } else {
                    if bitsj >= (c_count << 3) {
                        psum += c_count << 3;
                    }
                }
            }
        }
        if psum > total {
            hi = mid - 1;
        } else {
            lo = mid + 1;
        }
        if !(lo <= hi) {
            break;
        }
    }
    hi = {
        let slot = &raw mut lo;
        let prev = *slot;
        *slot = prev - 1;
        prev
    };
    for j in start..end {
        let n: i32 = ((*eb.wrapping_offset((j + 1) as isize)) as i32)
            - ((*eb.wrapping_offset(j as isize)) as i32);
        let mut bits1j: i32 =
            (((c_count * n) * (ahopus_band_allocation[((lo * 21) + j) as usize] as i32)) << lm)
                >> 2;
        let mut bits2j: i32 = if hi >= 11 {
            *cap.wrapping_offset(j as isize)
        } else {
            (((c_count * n) * (ahopus_band_allocation[((hi * 21) + j) as usize] as i32)) << lm) >> 2
        };
        if bits1j > 0 {
            bits1j = imax(0, bits1j + trim_offset[j as usize]);
        }
        if bits2j > 0 {
            bits2j = imax(0, bits2j + trim_offset[j as usize]);
        }
        if lo > 0 {
            bits1j += *offsets.wrapping_offset(j as isize);
        }
        bits2j += *offsets.wrapping_offset(j as isize);
        if (*offsets.wrapping_offset(j as isize)) > 0 {
            skip_start = j;
        }
        bits2j = imax(0, bits2j - bits1j);
        bits1[j as usize] = bits1j;
        bits2[j as usize] = bits2j;
    }
    interp_bits2pulses(
        st,
        skip_start,
        ((&raw mut bits1) as *mut i32) as *const i32,
        ((&raw mut bits2) as *mut i32) as *const i32,
        ((&raw mut thresh) as *mut i32) as *const i32,
        cap,
        total,
        balance,
        skip_rsv,
        intensity,
        intensity_rsv,
        dual_stereo,
        dual_stereo_rsv,
        pulses,
        ebits,
        fine_priority,
        c_count,
        lm,
        rd,
    )
}

/* ---- after the bands ------------------------------------------------------- */
unsafe fn anti_collapse(
    st: *mut ahopus_celt,
    x_: *mut f32,
    collapse_masks: *const u8,
    lm: i32,
    c_count: i32,
    size: i32,
    pulses: *const i32,
    mut seed: u32,
) {
    let eb: *const i16 = (&raw const ahopus_ebands) as *const i16;
    {
        let mut i: i32 = (*st).start;
        while i < (*st).end {
            let n0: i32 = ((*eb.wrapping_offset((i + 1) as isize)) as i32)
                - ((*eb.wrapping_offset(i as isize)) as i32);
            let depth: i32 = (1 + (*pulses.wrapping_offset(i as isize))) / (n0 << lm);
            let thresh: f32 = 0.5f32 * exp2f_((-0.125f32) * (depth as f32));
            let sqrt_1: f32 = 1f32 / (((n0 << lm) as f64).sqrt() as f32);
            for c in 0..c_count {
                let mut prev1: f32 = (*st).old_log_e[((c * 21) + i) as usize];
                let mut prev2: f32 = (*st).old_log_e2[((c * 21) + i) as usize];
                if c_count == 1 {
                    if (*st).old_log_e[(21 + i) as usize] > prev1 {
                        prev1 = (*st).old_log_e[(21 + i) as usize];
                    }
                    if (*st).old_log_e2[(21 + i) as usize] > prev2 {
                        prev2 = (*st).old_log_e2[(21 + i) as usize];
                    }
                }
                let mut ediff: f32 = (*st).old_band_e[((c * 21) + i) as usize]
                    - (if prev1 < prev2 { prev1 } else { prev2 });
                if ediff < 0f32 {
                    ediff = 0f32;
                }
                let mut r: f32 = 2f32 * exp2f_(-ediff);
                if lm == 3 {
                    r *= std::f32::consts::SQRT_2;
                }
                if thresh < r {
                    r = thresh;
                }
                r *= sqrt_1;
                let x: *mut f32 = x_
                    .wrapping_offset((c * size) as isize)
                    .wrapping_offset((((*eb.wrapping_offset(i as isize)) as i32) << lm) as isize);
                let mut renormalize: bool = false;
                {
                    let mut k: i32 = 0;
                    while k < (1 << lm) {
                        if (((*collapse_masks.wrapping_offset(((i * c_count) + c) as isize))
                            as i32)
                            & (1 << k))
                            == 0
                        {
                            for j in 0..n0 {
                                seed = lcg_rand(seed);
                                (*x.wrapping_offset(((j << lm) + k) as isize)) =
                                    if (seed & 32768u32) != 0 { r } else { -r };
                            }
                            renormalize = true;
                        }
                        k += 1;
                    }
                }
                if renormalize {
                    renormalise_vector(x, n0 << lm, 1f32);
                }
            }
            i += 1;
        }
    }
}

/* Band shapes times their energies, the energies kept as log2 amplitudes. */
unsafe fn denormalise_bands(
    st: *const ahopus_celt,
    x: *const f32,
    freq: *mut f32,
    end: i32,
    c_count: i32,
    m: i32,
    silence: bool,
) {
    let eb: *const i16 = (&raw const ahopus_ebands) as *const i16;
    let n: i32 = m * 120;
    for c in 0..c_count {
        let f: *mut f32 = freq.wrapping_offset((c * n) as isize);
        let xx: *const f32 = x.wrapping_offset((c * n) as isize);
        memset(
            f as *mut c_void,
            0,
            (n as usize).wrapping_mul(size_of::<f32>()),
        );
        if silence {
            continue;
        }
        for i in (*st).start..end {
            let mut lg: f32 = (*st).old_band_e[(i + (c * 21)) as usize] + ahopus_emeans[i as usize];
            if lg > 32f32 {
                lg = 32f32;
            }

            /* RFC 8251 */
            let g: f32 = exp2f_(lg);
            {
                let mut j: i32 = m * ((*eb.wrapping_offset(i as isize)) as i32);
                while j < (m * ((*eb.wrapping_offset((i + 1) as isize)) as i32)) {
                    (*f.wrapping_offset(j as isize)) = (*xx.wrapping_offset(j as isize)) * g;
                    j += 1;
                }
            }
        }
    }
}

/* The pitch post-filter, a comb filter run in place over x (which has
history before it), cross-fading from the old settings to the new over
the window's overlap. */
unsafe fn comb_filter(
    x: *mut f32,
    t0: i32,
    t1: i32,
    n: i32,
    g0: f32,
    g1: f32,
    tapset0: i32,
    tapset1: i32,
    window: *const f32,
    overlap: i32,
) {
    static gains: [[f32; 3]; 3] = [
        [0.306_640_63_f32, 0.217_041_02_f32, 0.129_638_67_f32],
        [0.463_867_2_f32, 0.268_066_4_f32, 0f32],
        [0.799_804_7_f32, 0.100097656f32, 0f32],
    ];
    if (g0 == 0f32) && (g1 == 0f32) {
        return;
    }
    let g00: f32 = g0 * gains[tapset0 as usize][0];
    let g01: f32 = g0 * gains[tapset0 as usize][1];
    let g02: f32 = g0 * gains[tapset0 as usize][2];
    let g10: f32 = g1 * gains[tapset1 as usize][0];
    let g11: f32 = g1 * gains[tapset1 as usize][1];
    let g12: f32 = g1 * gains[tapset1 as usize][2];
    let mut i: i32 = 0;
    if !window.is_null() {
        {
            while (i < overlap) && (i < n) {
                let f: f32 =
                    (*window.wrapping_offset(i as isize)) * (*window.wrapping_offset(i as isize));
                (*x.wrapping_offset(i as isize)) = ((((((((((*x
                    .wrapping_offset(i as isize))
                    + (((1f32 - f) * g00) * (*x.wrapping_offset((i - t0) as isize))))
                    + (((1f32 - f) * g01) * (*x.wrapping_offset(((i - t0) - 1) as isize))))
                    + (((1f32 - f) * g01) * (*x.wrapping_offset(((i - t0) + 1) as isize))))
                    + (((1f32 - f) * g02) * (*x.wrapping_offset(((i - t0) - 2) as isize))))
                    + (((1f32 - f) * g02) * (*x.wrapping_offset(((i - t0) + 2) as isize))))
                    + ((f * g10) * (*x.wrapping_offset((i - t1) as isize))))
                    + ((f * g11) * (*x.wrapping_offset(((i - t1) - 1) as isize))))
                    + ((f * g11) * (*x.wrapping_offset(((i - t1) + 1) as isize))))
                    + ((f * g12) * (*x.wrapping_offset(((i - t1) - 2) as isize))))
                    + ((f * g12) * (*x.wrapping_offset(((i - t1) + 2) as isize)));
                i += 1;
            }
        }
    }
    {
        while i < n {
            (*x.wrapping_offset(i as isize)) = (((((*x.wrapping_offset(i as isize))
                + (g10 * (*x.wrapping_offset((i - t1) as isize))))
                + (g11 * (*x.wrapping_offset(((i - t1) - 1) as isize))))
                + (g11 * (*x.wrapping_offset(((i - t1) + 1) as isize))))
                + (g12 * (*x.wrapping_offset(((i - t1) - 2) as isize))))
                + (g12 * (*x.wrapping_offset(((i - t1) + 2) as isize)));
            i += 1;
        }
    }
}

unsafe fn deemphasis(st: *mut ahopus_celt, pcm: *mut f32, n: i32) {
    let cc: i32 = (*st).channels;
    for c in 0..cc {
        let x: *const f32 = ((&raw mut (*st).decode_mem[c as usize]) as *mut f32)
            .wrapping_offset(2048_isize)
            .wrapping_offset(-(n as isize)) as *const f32;
        let mut m: f32 = (*st).preemph_mem[c as usize];
        for j in 0..n {
            let tmp: f32 = (*x.wrapping_offset(j as isize)) + m;
            m = 0.850_006_1_f32 * tmp;
            (*pcm.wrapping_offset(((j * cc) + c) as isize)) = tmp * (1f32 / 32768f32);
        }
        (*st).preemph_mem[c as usize] = m;
    }
}

/* ---- state ------------------------------------------------------------------- */
#[no_mangle]
pub unsafe extern "C" fn ahopus_celt_reset(c: *mut ahopus_celt) {
    memset(
        ((&raw mut (*c).decode_mem) as *mut [f32; 2168]) as *mut c_void,
        0,
        size_of::<[[f32; 2168]; 2]>(),
    );
    memset(
        ((&raw mut (*c).old_band_e) as *mut f32) as *mut c_void,
        0,
        size_of::<[f32; 42]>(),
    );
    memset(
        ((&raw mut (*c).background_log_e) as *mut f32) as *mut c_void,
        0,
        size_of::<[f32; 42]>(),
    );
    {
        let mut i: i32 = 0;
        while i < (2 * 21) {
            (*c).old_log_e[i as usize] = {
                let slot = &raw mut (*c).old_log_e2[i as usize];
                *slot = -28f32;
                *slot
            };
            i += 1;
        }
    }
    (*c).preemph_mem[0] = {
        let slot = &raw mut (*c).preemph_mem[1];
        *slot = 0f32;
        *slot
    };
    (*c).postfilter_period = {
        let slot = &raw mut (*c).postfilter_period_old;
        *slot = 0;
        *slot
    };
    (*c).postfilter_tapset = {
        let slot = &raw mut (*c).postfilter_tapset_old;
        *slot = 0;
        *slot
    };
    (*c).postfilter_gain = {
        let slot = &raw mut (*c).postfilter_gain_old;
        *slot = 0f32;
        *slot
    };
    (*c).rng = 0u32;
    (*c).loss_count = 0;
    (*c).last_pitch_index = 0;
    (*c).skip_plc = 1;
    memset(
        ((&raw mut (*c).lpc) as *mut [f32; 24]) as *mut c_void,
        0,
        size_of::<[[f32; 24]; 2]>(),
    );
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_celt_init(
    c: *mut ahopus_celt,
    setup: *const ahopus_celt_setup,
    channels: i32,
) {
    (*c).setup = setup;
    (*c).channels = {
        let slot = &raw mut (*c).stream_channels;
        *slot = channels;
        *slot
    };
    (*c).start = 0;
    (*c).end = 21;
    ahopus_celt_reset(c);
}

/* Inverse transforms of a frame into decode_mem, which has first been moved
along by n. */
unsafe fn synthesize(st: *mut ahopus_celt, freq: *const f32, short_blocks: i32, lm: i32) {
    let n: i32 = 120 << lm;
    let cc: i32 = (*st).channels;
    for c in 0..cc {
        let mem: *mut f32 = (&raw mut (*st).decode_mem[c as usize]) as *mut f32;
        memmove(
            mem as *mut c_void,
            mem.wrapping_offset(n as isize) as *const c_void,
            ((2048 - n) as usize).wrapping_mul(size_of::<f32>()),
        );

        /* The held overlap moves to the start of this frame's output. */
        let out: *mut f32 = mem.wrapping_add(2048).wrapping_offset(-(n as isize));
        memmove(
            out as *mut c_void,
            mem.wrapping_add(2048) as *const c_void,
            120usize.wrapping_mul(size_of::<f32>()),
        );
        let n2: i32 = if short_blocks != 0 { 120 } else { n };
        let blocks: i32 = if short_blocks != 0 { short_blocks } else { 1 };
        for b in 0..blocks {
            imdct(
                (*st).setup,
                freq.wrapping_offset((c * n) as isize)
                    .wrapping_offset(b as isize),
                blocks,
                n2,
                out.wrapping_offset((n2 * b) as isize),
            );
        }
    }
}

unsafe fn post_filter(st: *mut ahopus_celt, lm: i32, pitch: i32, gain: f32, tapset: i32) {
    let n: i32 = 120 << lm;
    let window: *const f32 = (&raw const (*(*st).setup).window) as *const f32;
    if (*st).postfilter_period < 15 {
        (*st).postfilter_period = 15;
    }
    if (*st).postfilter_period_old < 15 {
        (*st).postfilter_period_old = 15;
    }
    {
        let mut c: i32 = 0;
        while c < (*st).channels {
            let out: *mut f32 = ((&raw mut (*st).decode_mem[c as usize]) as *mut f32)
                .wrapping_offset(2048_isize)
                .wrapping_offset(-(n as isize));
            comb_filter(
                out,
                (*st).postfilter_period_old,
                (*st).postfilter_period,
                120,
                (*st).postfilter_gain_old,
                (*st).postfilter_gain,
                (*st).postfilter_tapset_old,
                (*st).postfilter_tapset,
                window,
                120,
            );
            if lm != 0 {
                comb_filter(
                    out.wrapping_add(120),
                    (*st).postfilter_period,
                    if pitch < 15 { 15 } else { pitch },
                    n - 120,
                    (*st).postfilter_gain,
                    gain,
                    (*st).postfilter_tapset,
                    tapset,
                    window,
                    120,
                );
            }
            c += 1;
        }
    }
    (*st).postfilter_period_old = (*st).postfilter_period;
    (*st).postfilter_gain_old = (*st).postfilter_gain;
    (*st).postfilter_tapset_old = (*st).postfilter_tapset;
    (*st).postfilter_period = pitch;
    (*st).postfilter_gain = gain;
    (*st).postfilter_tapset = tapset;
    if lm != 0 {
        (*st).postfilter_period_old = (*st).postfilter_period;
        (*st).postfilter_gain_old = (*st).postfilter_gain;
        (*st).postfilter_tapset_old = (*st).postfilter_tapset;
    }
}

// Shape noise with the previous band energies. At a 5 ms hybrid-to-CELT
// join, the first fade uses 1.125 log2 units, matching the libopus output.
// Subsequent frames continue to decay down to the background level.
unsafe fn decode_lost(st: *mut ahopus_celt, pcm: *mut f32, lm: i32) {
    let n: i32 = 120 << lm;
    let m: i32 = 1 << lm;
    let cc: i32 = (*st).channels;
    let eb: *const i16 = (&raw const ahopus_ebands) as *const i16;
    let eff_end: i32 = (*st).end;
    let mut x: [f32; 1920] = [0.0; 1920];
    let mut freq: [f32; 1920] = [0.0; 1920];
    let mut seed: u32 = (*st).rng;
    let decay: f32 = if (*st).loss_count == 0 {
        if lm == 1 && (*st).start == 17 {
            1.125
        } else {
            1.5
        }
    } else {
        0.5f32
    };
    for c in 0..cc {
        {
            let mut i: i32 = (*st).start;
            while i < (*st).end {
                let e: *mut f32 = (&raw mut (*st).old_band_e[((c * 21) + i) as usize]);
                let v: f32 = (*e) - decay;
                let bg: f32 = (*st).background_log_e[((c * 21) + i) as usize];
                (*e) = if bg > v { bg } else { v };
                i += 1;
            }
        }
        memset(
            ((&raw mut x) as *mut f32).wrapping_offset((c * n) as isize) as *mut c_void,
            0,
            (n as usize).wrapping_mul(size_of::<f32>()),
        );
        for i in (*st).start..eff_end {
            let off: i32 = (c * n) + (m * ((*eb.wrapping_offset(i as isize)) as i32));
            let len: i32 = m
                * (((*eb.wrapping_offset((i + 1) as isize)) as i32)
                    - ((*eb.wrapping_offset(i as isize)) as i32));
            for j in 0..len {
                seed = lcg_rand(seed);
                x[(off + j) as usize] = ((seed as i32) >> 20) as f32;
            }
            renormalise_vector(
                ((&raw mut x) as *mut f32).wrapping_offset(off as isize),
                len,
                1f32,
            );
        }
    }
    (*st).rng = seed;
    denormalise_bands(
        st as *const ahopus_celt,
        ((&raw mut x) as *mut f32) as *const f32,
        (&raw mut freq) as *mut f32,
        eff_end,
        cc,
        m,
        false,
    );
    synthesize(st, ((&raw mut freq) as *mut f32) as *const f32, 0, lm);
    deemphasis(st, pcm, n);
    (*st).loss_count += 1;
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_celt_decode(
    st: *mut ahopus_celt,
    data: *const u8,
    len: i32,
    pcm: *mut f32,
    frame_size: i32,
    mut rd: *mut ahopus_range,
) -> bool {
    let eb: *const i16 = (&raw const ahopus_ebands) as *const i16;
    let cc: i32 = (*st).channels;
    let c_count: i32 = (*st).stream_channels;
    let mut lm: i32 = 0;
    {
        lm = 0;
        while lm <= 3 {
            if (120 << lm) == frame_size {
                break;
            }
            lm += 1;
        }
    }
    if lm > 3 {
        return false;
    }
    let m: i32 = 1 << lm;
    let n: i32 = m * 120;
    let eff_end: i32 = if (*st).end > 21 { 21 } else { (*st).end };
    if std::ptr::eq(data, std::ptr::null_mut()) || (len <= 1) {
        decode_lost(st, pcm, lm);
        return true;
    }
    let mut own: ahopus_range = std::mem::zeroed();
    if rd.is_null() {
        ahopus_range_init((&raw mut own), data, len as u32);
        rd = (&raw mut own);
    }
    if c_count == 1 {
        for i in 0..21 {
            if (*st).old_band_e[(21 + i) as usize] > (*st).old_band_e[i as usize] {
                (*st).old_band_e[i as usize] = (*st).old_band_e[(21 + i) as usize];
            }
        }
    }
    let mut total_bits: i32 = len * 8;
    let mut tell: i32 = ahopus_tell(rd as *const ahopus_range);
    let mut silence: i32 = 0;
    if tell >= total_bits {
        silence = 1;
    } else {
        if tell == 1 {
            silence = ahopus_bit_logp(rd, 15u32);
        } else {
            silence = 0;
        }
    }
    if silence != 0 {
        tell = len * 8;
        (*rd).nbits_total += tell - ahopus_tell(rd as *const ahopus_range);
    }
    let mut postfilter_gain: f32 = 0f32;
    let mut postfilter_pitch: i32 = 0;
    let mut postfilter_tapset: i32 = 0;
    if ((*st).start == 0) && ((tell + 16) <= total_bits) {
        if ahopus_bit_logp(rd, 1u32) != 0 {
            let octave: i32 = ahopus_uint(rd, 6u32) as i32;
            postfilter_pitch =
                ((16 << octave) + (ahopus_bits(rd, 4u32.wrapping_add(octave as u32)) as i32)) - 1;
            let qg: i32 = ahopus_bits(rd, 3u32) as i32;
            if (ahopus_tell(rd as *const ahopus_range) + 2) <= total_bits {
                postfilter_tapset = ahopus_icdf(rd, (&raw const tapset_icdf) as *const u8, 2u32);
            }
            postfilter_gain = 0.09375f32 * ((qg + 1) as f32);
        }
        tell = ahopus_tell(rd as *const ahopus_range);
    }
    let mut is_transient: i32 = 0;
    if (lm > 0) && ((tell + 3) <= total_bits) {
        is_transient = ahopus_bit_logp(rd, 3u32);
        tell = ahopus_tell(rd as *const ahopus_range);
    }
    let short_blocks: i32 = if is_transient != 0 { m } else { 0 };
    let intra_ener: i32 = if (tell + 3) <= total_bits {
        ahopus_bit_logp(rd, 3u32)
    } else {
        0
    };
    unquant_coarse_energy(st, intra_ener, rd, c_count, lm);

    /* Time-frequency resolution per band. */
    let mut tf_res: [i32; 21] = [0; 21];
    {
        let mut budget: u32 = (*rd).storage.wrapping_mul(8u32);
        let mut tl: u32 = ahopus_tell(rd as *const ahopus_range) as u32;
        let mut logp: i32 = if is_transient != 0 { 2 } else { 4 };
        let mut curr: i32 = 0;
        let mut tf_changed: i32 = 0;
        let tf_select_rsv: i32 =
            ((lm > 0) && (tl.wrapping_add(logp as u32).wrapping_add(1u32) <= budget)) as i32;
        budget = budget.wrapping_sub(tf_select_rsv as u32);
        {
            let mut i: i32 = (*st).start;
            while i < (*st).end {
                if tl.wrapping_add(logp as u32) <= budget {
                    curr ^= ahopus_bit_logp(rd, logp as u32);
                    tl = ahopus_tell(rd as *const ahopus_range) as u32;
                    tf_changed |= curr;
                }
                tf_res[i as usize] = curr;
                logp = if is_transient != 0 { 4 } else { 5 };
                i += 1;
            }
        }
        let mut tf_select: i32 = 0;
        if (tf_select_rsv != 0)
            && ((tf_select_table[lm as usize][((4 * is_transient) + tf_changed) as usize] as i32)
                != (tf_select_table[lm as usize][(((4 * is_transient) + 2) + tf_changed) as usize]
                    as i32))
        {
            tf_select = ahopus_bit_logp(rd, 1u32);
        }
        {
            let mut i: i32 = (*st).start;
            while i < (*st).end {
                tf_res[i as usize] = tf_select_table[lm as usize]
                    [(((4 * is_transient) + (2 * tf_select)) + tf_res[i as usize]) as usize]
                    as i32;
                i += 1;
            }
        }
    }
    tell = ahopus_tell(rd as *const ahopus_range);
    let mut spread: i32 = 2;
    if (tell + 4) <= total_bits {
        spread = ahopus_icdf(rd, (&raw const spread_icdf) as *const u8, 5u32);
    }
    let mut cap: [i32; 21] = [0; 21];
    let mut offsets: [i32; 21] = [0; 21];
    let mut pulses: [i32; 21] = [0; 21];
    let mut fine_quant: [i32; 21] = [0; 21];
    let mut fine_priority: [i32; 21] = [0; 21];
    for i in 0..21 {
        let nn: i32 = (((*eb.wrapping_offset((i + 1) as isize)) as i32)
            - ((*eb.wrapping_offset(i as isize)) as i32))
            << lm;
        cap[i as usize] =
            ((((ahopus_cache_caps[((21 * (((2 * lm) + c_count) - 1)) + i) as usize] as i32) + 64)
                * c_count)
                * nn)
                >> 2;
        offsets[i as usize] = 0;
    }
    let mut dynalloc_logp: i32 = 6;
    total_bits <<= 3;
    let mut tellf: i32 = ahopus_tell_frac(rd as *const ahopus_range) as i32;
    {
        let mut i: i32 = (*st).start;
        while i < (*st).end {
            let width: i32 = (c_count
                * (((*eb.wrapping_offset((i + 1) as isize)) as i32)
                    - ((*eb.wrapping_offset(i as isize)) as i32)))
                << lm;
            let quanta: i32 = imin(width << 3, imax(6 << 3, width));
            let mut loop_logp: i32 = dynalloc_logp;
            let mut boost: i32 = 0;
            while ((tellf + (loop_logp << 3)) < total_bits) && (boost < cap[i as usize]) {
                let flag: i32 = ahopus_bit_logp(rd, loop_logp as u32);
                tellf = ahopus_tell_frac(rd as *const ahopus_range) as i32;
                if flag == 0 {
                    break;
                }
                boost += quanta;
                total_bits -= quanta;
                loop_logp = 1;
            }
            offsets[i as usize] = boost;
            if boost > 0 {
                dynalloc_logp = imax(2, dynalloc_logp - 1);
            }
            i += 1;
        }
    }
    let alloc_trim: i32 = if (tellf + (6 << 3)) <= total_bits {
        ahopus_icdf(rd, (&raw const trim_icdf) as *const u8, 7u32)
    } else {
        5
    };
    let mut bits: i32 =
        (((len * 8) << 3) - (ahopus_tell_frac(rd as *const ahopus_range) as i32)) - 1;
    let anti_collapse_rsv: i32 = if ((is_transient != 0) && (lm >= 2)) && (bits >= ((lm + 2) << 3))
    {
        1 << 3
    } else {
        0
    };
    bits -= anti_collapse_rsv;
    let mut intensity: i32 = 0;
    let mut dual_stereo: i32 = 0;
    let mut balance: i32 = 0;
    let coded_bands: i32 = compute_allocation(
        st,
        ((&raw mut offsets) as *mut i32) as *const i32,
        ((&raw mut cap) as *mut i32) as *const i32,
        alloc_trim,
        (&raw mut intensity),
        (&raw mut dual_stereo),
        bits,
        (&raw mut balance),
        (&raw mut pulses) as *mut i32,
        (&raw mut fine_quant) as *mut i32,
        (&raw mut fine_priority) as *mut i32,
        c_count,
        lm,
        rd,
    );
    unquant_fine_energy(
        st,
        ((&raw mut fine_quant) as *mut i32) as *const i32,
        rd,
        c_count,
    );
    let mut x: [f32; 1920] = [0.0; 1920];
    let mut collapse_masks: [u8; 42] = [0; 42];
    for c in 0..c_count {
        memset(
            ((&raw mut x) as *mut f32).wrapping_offset((c * n) as isize) as *mut c_void,
            0,
            ((m * ((*eb.wrapping_offset((*st).start as isize)) as i32)) as usize)
                .wrapping_mul(size_of::<f32>()),
        );
        memset(
            ((&raw mut x) as *mut f32)
                .wrapping_offset((c * n) as isize)
                .wrapping_offset((m * ((*eb.wrapping_offset(eff_end as isize)) as i32)) as isize)
                as *mut c_void,
            0,
            ((n - (m * ((*eb.wrapping_offset(eff_end as isize)) as i32))) as usize)
                .wrapping_mul(size_of::<f32>()),
        );
    }
    quant_all_bands(
        st,
        (&raw mut x) as *mut f32,
        if c_count == 2 {
            ((&raw mut x) as *mut f32).wrapping_offset(n as isize)
        } else {
            std::ptr::null_mut()
        },
        (&raw mut collapse_masks) as *mut u8,
        ((&raw mut pulses) as *mut i32) as *const i32,
        short_blocks,
        spread,
        dual_stereo,
        intensity,
        ((&raw mut tf_res) as *mut i32) as *const i32,
        (len * (8 << 3)) - anti_collapse_rsv,
        balance,
        rd,
        lm,
        coded_bands,
    );
    let anti_collapse_on: i32 = if anti_collapse_rsv > 0 {
        ahopus_bits(rd, 1u32) as i32
    } else {
        0
    };
    unquant_energy_finalise(
        st,
        ((&raw mut fine_quant) as *mut i32) as *const i32,
        ((&raw mut fine_priority) as *mut i32) as *const i32,
        (len * 8) - ahopus_tell(rd as *const ahopus_range),
        rd,
        c_count,
    );
    if anti_collapse_on != 0 {
        anti_collapse(
            st,
            (&raw mut x) as *mut f32,
            ((&raw mut collapse_masks) as *mut u8) as *const u8,
            lm,
            c_count,
            n,
            ((&raw mut pulses) as *mut i32) as *const i32,
            (*st).rng,
        );
    }
    let mut freq: [f32; 1920] = [0.0; 1920];
    denormalise_bands(
        st as *const ahopus_celt,
        ((&raw mut x) as *mut f32) as *const f32,
        (&raw mut freq) as *mut f32,
        eff_end,
        c_count,
        m,
        silence != 0,
    );
    if silence != 0 {
        {
            let mut i: i32 = 0;
            while i < (c_count * 21) {
                (*st).old_band_e[i as usize] = -28f32;
                i += 1;
            }
        }
    }
    if (cc == 2) && (c_count == 1) {
        memcpy(
            ((&raw mut freq) as *mut f32).wrapping_offset(n as isize) as *mut c_void,
            ((&raw mut freq) as *mut f32) as *const c_void,
            (n as usize).wrapping_mul(size_of::<f32>()),
        );
    }
    if (cc == 1) && (c_count == 2) {
        for i in 0..n {
            freq[i as usize] = 0.5f32 * (freq[i as usize] + freq[(n + i) as usize]);
        }
    }
    synthesize(
        st,
        ((&raw mut freq) as *mut f32) as *const f32,
        short_blocks,
        lm,
    );
    post_filter(st, lm, postfilter_pitch, postfilter_gain, postfilter_tapset);
    if c_count == 1 {
        for i in 0..21 {
            (*st).old_band_e[(21 + i) as usize] = (*st).old_band_e[i as usize];
        }
    }
    if is_transient == 0 {
        memcpy(
            ((&raw mut (*st).old_log_e2) as *mut f32) as *mut c_void,
            ((&raw mut (*st).old_log_e) as *mut f32) as *const c_void,
            size_of::<[f32; 42]>(),
        );
        memcpy(
            ((&raw mut (*st).old_log_e) as *mut f32) as *mut c_void,
            ((&raw mut (*st).old_band_e) as *mut f32) as *const c_void,
            size_of::<[f32; 42]>(),
        );
        {
            let mut i: i32 = 0;
            while i < (2 * 21) {
                let bg: f32 = (*st).background_log_e[i as usize] + ((m as f32) * 0.001_f32);
                (*st).background_log_e[i as usize] = if bg < (*st).old_band_e[i as usize] {
                    bg
                } else {
                    (*st).old_band_e[i as usize]
                };
                i += 1;
            }
        }
    } else {
        {
            let mut i: i32 = 0;
            while i < (2 * 21) {
                if (*st).old_band_e[i as usize] < (*st).old_log_e[i as usize] {
                    (*st).old_log_e[i as usize] = (*st).old_band_e[i as usize];
                }
                i += 1;
            }
        }
    }
    for c in 0..2 {
        {
            let mut i: i32 = 0;
            while i < (*st).start {
                (*st).old_band_e[((c * 21) + i) as usize] = 0f32;
                (*st).old_log_e[((c * 21) + i) as usize] = {
                    let slot = &raw mut (*st).old_log_e2[((c * 21) + i) as usize];
                    *slot = -28f32;
                    *slot
                };
                i += 1;
            }
        }
        for i in (*st).end..21 {
            (*st).old_band_e[((c * 21) + i) as usize] = 0f32;
            (*st).old_log_e[((c * 21) + i) as usize] = {
                let slot = &raw mut (*st).old_log_e2[((c * 21) + i) as usize];
                *slot = -28f32;
                *slot
            };
        }
    }
    (*st).rng = (*rd).rng;
    deemphasis(st, pcm, n);
    (*st).loss_count = 0;
    (*st).skip_plc = 0;
    ahopus_tell(rd as *const ahopus_range) <= (8 * len)
}
