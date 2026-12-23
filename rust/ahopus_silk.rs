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
/* The SILK layer of Opus (RFC 6716 section 4.2): side information, line
spectral frequencies, pitch and long-term prediction, the excitation and
its synthesis, stereo unmixing, loss cover and the resampler to 48 kHz.
SILK is defined bit for bit in whole numbers; this code follows the RFC's
reference decoder (with the fixes of RFC 8251) in each step. */

/* ---- fixed-point helpers, as SILK defines them --------------------------- */
unsafe fn lsh(a: i32, s: i32) -> i32 {
    ((a as u32) << s) as i32
}

unsafe fn add_w(a: i32, b: i32) -> i32 {
    (a as u32).wrapping_add(b as u32) as i32
}

unsafe fn sub_w(a: i32, b: i32) -> i32 {
    (a as u32).wrapping_sub(b as u32) as i32
}

/* (a * low 16 bits of b, signed) >> 16 */
unsafe fn smulwb(a: i32, b: i32) -> i32 {
    (((a as i64) * ((b as i16) as i64)) >> 16) as i32
}

unsafe fn smlawb(a: i32, b: i32, c: i32) -> i32 {
    add_w(a, smulwb(b, c))
}

unsafe fn smulww(a: i32, b: i32) -> i32 {
    (((a as i64) * (b as i64)) >> 16) as i32
}

unsafe fn smlaww(a: i32, b: i32, c: i32) -> i32 {
    add_w(a, smulww(b, c))
}

unsafe fn smulbb(a: i32, b: i32) -> i32 {
    ((a as i16) as i32) * ((b as i16) as i32)
}

unsafe fn smlabb(a: i32, b: i32, c: i32) -> i32 {
    add_w(a, smulbb(b, c))
}

unsafe fn smmul(a: i32, b: i32) -> i32 {
    (((a as i64) * (b as i64)) >> 32) as i32
}

unsafe fn rshift_round(a: i32, s: i32) -> i32 {
    if s == 1 {
        (a >> 1) + (a & 1)
    } else {
        ((a >> (s - 1)) + 1) >> 1
    }
}

unsafe fn rshift_round64(a: i64, s: i32) -> i64 {
    if s == 1 {
        (a >> 1) + (a & 1i64)
    } else {
        ((a >> (s - 1)) + 1i64) >> 1
    }
}

unsafe fn sat16(a: i32) -> i32 {
    a.clamp(-32768, 32767)
}

/* Clamps a between two limits given in either order. */
unsafe fn limit32(a: i32, l1: i32, l2: i32) -> i32 {
    if l1 > l2 {
        return if a > l1 {
            l1
        } else {
            if a < l2 {
                l2
            } else {
                a
            }
        };
    }
    if a > l2 {
        l2
    } else {
        if a < l1 {
            l1
        } else {
            a
        }
    }
}

unsafe fn clz32(x: i32) -> i32 {
    if x == 0 {
        32
    } else {
        32 - ahopus_ilog(x as u32)
    }
}

unsafe fn abs32(x: i32) -> i32 {
    if x < 0 {
        -x
    } else {
        x
    }
}

unsafe fn silk_rand(seed: i32) -> i32 {
    907633515u32.wrapping_add((seed as u32).wrapping_mul(196314165u32)) as i32
}

unsafe fn sub_sat32(a: i32, b: i32) -> i32 {
    let r: i64 = (a as i64) - (b as i64);
    if r > 2147483647i64 {
        i32::MAX
    } else {
        if r < (((-i32::MAX) - 1) as i64) {
            (-i32::MAX) - 1
        } else {
            r as i32
        }
    }
}

unsafe fn lshift_sat32(a: i32, s: i32) -> i32 {
    lsh(limit32(a, ((-i32::MAX) - 1) >> s, i32::MAX >> s), s)
}

/* An approximation of (a << q) / b. */
unsafe fn div32_varq(a32: i32, b32: i32, qres: i32) -> i32 {
    let a_headrm: i32 = clz32(abs32(a32)) - 1;
    let b_headrm: i32 = clz32(abs32(b32)) - 1;
    let mut a32_nrm: i32 = lsh(a32, a_headrm);
    let b32_nrm: i32 = lsh(b32, b_headrm);
    let b32_inv: i32 = (i32::MAX >> 2) / (b32_nrm >> 16);
    let mut result: i32 = smulwb(a32_nrm, b32_inv);
    a32_nrm = sub_w(a32_nrm, lsh(smmul(b32_nrm, result), 3));
    result = smlawb(result, a32_nrm, b32_inv);
    let lshift: i32 = ((29 + a_headrm) - b_headrm) - qres;
    if lshift < 0 {
        return lshift_sat32(result, -lshift);
    }
    if lshift < 32 {
        result >> lshift
    } else {
        0
    }
}

/* An approximation of (1 << q) / b. */
unsafe fn inverse32_varq(b32: i32, qres: i32) -> i32 {
    let b_headrm: i32 = clz32(abs32(b32)) - 1;
    let b32_nrm: i32 = lsh(b32, b_headrm);
    let b32_inv: i32 = (i32::MAX >> 2) / (b32_nrm >> 16);
    let mut result: i32 = lsh(b32_inv, 16);
    let err_q32: i32 = lsh((1 << 29) - smulwb(b32_nrm, b32_inv), 3);
    result = smlaww(result, err_q32, b32_inv);
    let lshift: i32 = (61 - b_headrm) - qres;
    if lshift <= 0 {
        return lshift_sat32(result, -lshift);
    }
    if lshift < 32 {
        result >> lshift
    } else {
        0
    }
}

unsafe fn sqrt_approx(x: i32) -> i32 {
    if x <= 0 {
        return 0;
    }
    let lz: i32 = clz32(x);
    let r: i32 = 24 - lz;
    let ux: u32 = x as u32;
    let frac_q7: i32 = ((if r >= 0 {
        (ux >> r) | (if r != 0 { ux << (32 - r) } else { 0u32 })
    } else {
        (ux << (-r)) | (ux >> (32 + r))
    }) & 127u32) as i32;
    let mut y: i32 = if (lz & 1) != 0 { 32768 } else { 46214 };
    y >>= lz >> 1;
    smlawb(y, y, smulbb(213, frac_q7))
}

unsafe fn log2lin(in_log_q7: i32) -> i32 {
    if in_log_q7 < 0 {
        return 0;
    }
    let mut out: i32 = 1 << (in_log_q7 >> 7);
    let frac_q7: i32 = in_log_q7 & 127;
    if in_log_q7 < 2048 {
        out = out + ((out * smlawb(frac_q7, smulbb(frac_q7, 128 - frac_q7), -174)) >> 7);
    } else {
        out = out + ((out >> 7) * smlawb(frac_q7, smulbb(frac_q7, 128 - frac_q7), -174));
    }
    out
}

unsafe fn sum_sqr_shift(energy: *mut i32, shift: *mut i32, x: *const i16, mut len: i32) {
    let mut i: i32 = 0;
    let mut shft: i32 = 0;
    let mut nrg: i32 = 0;
    len -= 1;
    {
        i = 0;
        while i < len {
            nrg = smlabb(
                nrg,
                (*x.wrapping_offset(i as isize)) as i32,
                (*x.wrapping_offset(i as isize)) as i32,
            );
            nrg = smlabb(
                nrg,
                (*x.wrapping_offset((i + 1) as isize)) as i32,
                (*x.wrapping_offset((i + 1) as isize)) as i32,
            );
            if nrg < 0 {
                nrg = ((nrg as u32) >> 2) as i32;
                shft = 2;
                break;
            }
            i += 2;
        }
    }
    {
        while i < len {
            let mut nrg_tmp: i32 = smulbb(
                (*x.wrapping_offset(i as isize)) as i32,
                (*x.wrapping_offset(i as isize)) as i32,
            );
            nrg_tmp = smlabb(
                nrg_tmp,
                (*x.wrapping_offset((i + 1) as isize)) as i32,
                (*x.wrapping_offset((i + 1) as isize)) as i32,
            );
            nrg = (nrg as u32).wrapping_add((nrg_tmp as u32) >> shft) as i32;
            if nrg < 0 {
                nrg = ((nrg as u32) >> 2) as i32;
                shft += 2;
            }
            i += 2;
        }
    }
    if i == len {
        let nrg_tmp: i32 = smulbb(
            (*x.wrapping_offset(i as isize)) as i32,
            (*x.wrapping_offset(i as isize)) as i32,
        );
        nrg = (nrg as u32).wrapping_add((nrg_tmp as u32) >> shft) as i32;
    }
    if ((nrg as u32) & 3221225472u32) != 0 {
        nrg = ((nrg as u32) >> 2) as i32;
        shft += 2;
    }
    (*shift) = shft;
    (*energy) = nrg;
}

/* ---- LPC helpers ----------------------------------------------------------- */
unsafe fn bwexpander(ar: *mut i16, d: i32, mut chirp_q16: i32) {
    let chirp_minus_one_q16: i32 = chirp_q16 - 65536;
    {
        let mut i: i32 = 0;
        while i < (d - 1) {
            (*ar.wrapping_offset(i as isize)) =
                rshift_round(chirp_q16 * ((*ar.wrapping_offset(i as isize)) as i32), 16) as i16;
            chirp_q16 += rshift_round(chirp_q16 * chirp_minus_one_q16, 16);
            i += 1;
        }
    }
    (*ar.wrapping_offset((d - 1) as isize)) = rshift_round(
        chirp_q16 * ((*ar.wrapping_offset((d - 1) as isize)) as i32),
        16,
    ) as i16;
}

unsafe fn bwexpander_32(ar: *mut i32, d: i32, mut chirp_q16: i32) {
    let chirp_minus_one_q16: i32 = chirp_q16 - 65536;
    {
        let mut i: i32 = 0;
        while i < (d - 1) {
            (*ar.wrapping_offset(i as isize)) = smulww(chirp_q16, *ar.wrapping_offset(i as isize));
            chirp_q16 += rshift_round(chirp_q16 * chirp_minus_one_q16, 16);
            i += 1;
        }
    }
    (*ar.wrapping_offset((d - 1) as isize)) =
        smulww(chirp_q16, *ar.wrapping_offset((d - 1) as isize));
}

/* The inverse prediction gain of an LPC filter in Q30, or 0 when the filter
is unstable (or nearly so). */
unsafe fn lpc_inverse_pred_gain(a_q12: *const i16, order: i32) -> i32 {
    let mut a: [i32; 16] = [0; 16];
    let mut dc_resp: i32 = 0;
    for k in 0..order {
        dc_resp += (*a_q12.wrapping_offset(k as isize)) as i32;
        a[k as usize] = lsh((*a_q12.wrapping_offset(k as isize)) as i32, 24 - 12);
    }
    if dc_resp >= 4096 {
        return 0;
    }
    let mut inv_gain_q30: i32 = 1 << 30;
    {
        let mut k: i32 = order - 1;
        while k > 0 {
            if (a[k as usize] > (((0.999_75_f64 * ((1 << 24) as f64)) + 0.5f64) as i32))
                || (a[k as usize] < (-(((0.999_75_f64 * ((1 << 24) as f64)) + 0.5f64) as i32)))
            {
                return 0;
            }
            let rc_q31: i32 = -lsh(a[k as usize], 31 - 24);
            let rc_mult1_q30: i32 = (1 << 30) - smmul(rc_q31, rc_q31);
            inv_gain_q30 = lsh(smmul(inv_gain_q30, rc_mult1_q30), 2);
            if inv_gain_q30 < ((((1f64 / 1.0E+4f64) * ((1 << 30) as f64)) + 0.5f64) as i32) {
                return 0;
            }
            let mult2q: i32 = 32 - clz32(abs32(rc_mult1_q30));
            let rc_mult2: i32 = inverse32_varq(rc_mult1_q30, mult2q + 30);
            {
                let mut n: i32 = 0;
                while n < ((k + 1) >> 1) {
                    let tmp1: i32 = a[n as usize];
                    let tmp2: i32 = a[((k - n) - 1) as usize];
                    let mut t: i64 = rshift_round64(
                        (sub_sat32(
                            tmp1,
                            rshift_round64((tmp2 as i64) * (rc_q31 as i64), 31) as i32,
                        ) as i64)
                            * (rc_mult2 as i64),
                        mult2q,
                    );
                    if (t > 2147483647i64) || (t < (((-i32::MAX) - 1) as i64)) {
                        return 0;
                    }
                    a[n as usize] = t as i32;
                    t = rshift_round64(
                        (sub_sat32(
                            tmp2,
                            rshift_round64((tmp1 as i64) * (rc_q31 as i64), 31) as i32,
                        ) as i64)
                            * (rc_mult2 as i64),
                        mult2q,
                    );
                    if (t > 2147483647i64) || (t < (((-i32::MAX) - 1) as i64)) {
                        return 0;
                    }
                    a[((k - n) - 1) as usize] = t as i32;
                    n += 1;
                }
            }
            k -= 1;
        }
    }
    if (a[0] > (((0.999_75_f64 * ((1 << 24) as f64)) + 0.5f64) as i32))
        || (a[0] < (-(((0.999_75_f64 * ((1 << 24) as f64)) + 0.5f64) as i32)))
    {
        return 0;
    }
    let rc_q31: i32 = -lsh(a[0], 31 - 24);
    let rc_mult1_q30: i32 = (1 << 30) - smmul(rc_q31, rc_q31);
    inv_gain_q30 = lsh(smmul(inv_gain_q30, rc_mult1_q30), 2);
    if inv_gain_q30 < ((((1f64 / 1.0E+4f64) * ((1 << 30) as f64)) + 0.5f64) as i32) {
        0
    } else {
        inv_gain_q30
    }
}

unsafe fn nlsf2a_find_poly(out: *mut i32, c_lsf: *const i32, dd: i32) {
    (*out) = 1 << 16;
    (*out.add(1)) = -(*c_lsf);
    for k in 1..dd {
        let ftmp: i32 = *c_lsf.wrapping_offset((2 * k) as isize);
        (*out.wrapping_offset((k + 1) as isize)) = lsh(*out.wrapping_offset((k - 1) as isize), 1)
            - (rshift_round64(
                (ftmp as i64) * ((*out.wrapping_offset(k as isize)) as i64),
                16,
            ) as i32);
        {
            let mut n: i32 = k;
            while n > 1 {
                (*out.wrapping_offset(n as isize)) += (*out.wrapping_offset((n - 2) as isize))
                    - (rshift_round64(
                        (ftmp as i64) * ((*out.wrapping_offset((n - 1) as isize)) as i64),
                        16,
                    ) as i32);
                n -= 1;
            }
        }
        (*out.add(1)) -= ftmp;
    }
}

/* Normalized line spectral frequencies to a stable Q12 LPC filter. */
unsafe fn nlsf2a(a_q12: *mut i16, nlsf: *const i16, d: i32) {
    static ordering16: [u8; 16] = [
        0u8, 15u8, 8u8, 7u8, 4u8, 11u8, 12u8, 3u8, 2u8, 13u8, 10u8, 5u8, 6u8, 9u8, 14u8, 1u8,
    ];
    static ordering10: [u8; 10] = [0u8, 9u8, 6u8, 3u8, 4u8, 5u8, 8u8, 1u8, 2u8, 7u8];
    let ordering: *const u8 = if d == 16 {
        (&raw const ordering16) as *const u8
    } else {
        (&raw const ordering10) as *const u8
    };
    let mut cos_lsf: [i32; 16] = [0; 16];
    let mut p: [i32; 9] = [0; 9];
    let mut q: [i32; 9] = [0; 9];
    let mut a32: [i32; 16] = [0; 16];
    for k in 0..d {
        let f_int: i32 = ((*nlsf.wrapping_offset(k as isize)) as i32) >> (15 - 7);
        let f_frac: i32 = ((*nlsf.wrapping_offset(k as isize)) as i32) - lsh(f_int, 15 - 7);
        let cos_val: i32 = ahopus_silk_lsf_cos[f_int as usize] as i32;
        let delta: i32 = (ahopus_silk_lsf_cos[(f_int + 1) as usize] as i32) - cos_val;
        cos_lsf[(*ordering.wrapping_offset(k as isize)) as usize] =
            rshift_round(lsh(cos_val, 8) + (delta * f_frac), 20 - 16);
    }
    let dd: i32 = d >> 1;
    nlsf2a_find_poly(
        (&raw mut p) as *mut i32,
        (&raw mut cos_lsf[0]) as *const i32,
        dd,
    );
    nlsf2a_find_poly(
        (&raw mut q) as *mut i32,
        (&raw mut cos_lsf[1]) as *const i32,
        dd,
    );
    for k in 0..dd {
        let ptmp: i32 = p[(k + 1) as usize] + p[k as usize];
        let qtmp: i32 = q[(k + 1) as usize] - q[k as usize];
        a32[k as usize] = (-qtmp) - ptmp;
        a32[((d - k) - 1) as usize] = qtmp - ptmp;
    }

    /* Fit the coefficients into 16 bits. */
    let mut i: i32 = 0;
    let mut idx: i32 = 0;
    {
        i = 0;
        while i < 10 {
            let mut maxabs: i32 = 0;
            for k in 0..d {
                let absval: i32 = abs32(a32[k as usize]);
                if absval > maxabs {
                    maxabs = absval;
                    idx = k;
                }
            }
            maxabs = rshift_round(maxabs, (16 + 1) - 12);
            if maxabs > 32767 {
                if maxabs > 163838 {
                    maxabs = 163838;
                }
                let sc_q16: i32 = 65470 - (lsh(maxabs - 32767, 14) / ((maxabs * (idx + 1)) >> 2));
                bwexpander_32((&raw mut a32) as *mut i32, d, sc_q16);
            } else {
                break;
            }
            i += 1;
        }
    }
    if i == 10 {
        for k in 0..d {
            (*a_q12.wrapping_offset(k as isize)) =
                sat16(rshift_round(a32[k as usize], (16 + 1) - 12)) as i16;
            a32[k as usize] = lsh((*a_q12.wrapping_offset(k as isize)) as i32, (16 + 1) - 12);
        }
    } else {
        for k in 0..d {
            (*a_q12.wrapping_offset(k as isize)) =
                rshift_round(a32[k as usize], (16 + 1) - 12) as i16;
        }
    }
    {
        i = 0;
        while (i < 16) && (lpc_inverse_pred_gain(a_q12 as *const i16, d) == 0) {
            bwexpander_32((&raw mut a32) as *mut i32, d, 65536 - lsh(2, i));
            for k in 0..d {
                (*a_q12.wrapping_offset(k as isize)) =
                    rshift_round(a32[k as usize], (16 + 1) - 12) as i16;
            }
            i += 1;
        }
    }
}

/* out[ix] = in[ix] - prediction, the first d outputs zero. */
unsafe fn lpc_analysis_filter(out: *mut i16, input: *const i16, b: *const i16, len: i32, d: i32) {
    for ix in d..len {
        let p: *const i16 = (&raw const (*input.wrapping_offset((ix - 1) as isize)));
        let mut acc: i32 = smulbb((*p) as i32, (*b) as i32);
        for j in 1..d {
            acc = smlabb(
                acc,
                (*p.wrapping_offset((-j) as isize)) as i32,
                (*b.wrapping_offset(j as isize)) as i32,
            );
        }
        acc = sub_w(lsh((*p.add(1)) as i32, 12), acc);
        (*out.wrapping_offset(ix as isize)) = sat16(rshift_round(acc, 12)) as i16;
    }
    memset(
        out as *mut c_void,
        0,
        (d as usize).wrapping_mul(size_of::<i16>()),
    );
}

/* ---- line spectral frequencies ------------------------------------------------ */
#[repr(C)]
#[derive(Copy, Clone)]
struct nlsf_cb {
    n_vectors: i32,
    order: i32,
    quant_step_size_q16: i32,
    cb1_nlsf_q8: *const u8,
    cb1_icdf: *const u8,
    pred_q8: *const u8,
    ec_sel: *const u8,
    ec_icdf: *const u8,
    delta_min_q15: *const i16,
}
static cb_nb_mb: nlsf_cb = nlsf_cb {
    n_vectors: 32,
    order: 10,
    quant_step_size_q16: 11796,
    cb1_nlsf_q8: ((&raw const ahopus_silk_nlsf_cb1_nb_mb) as *const u8),
    cb1_icdf: ((&raw const ahopus_silk_nlsf_cb1_icdf_nb_mb) as *const u8),
    pred_q8: ((&raw const ahopus_silk_nlsf_pred_nb_mb) as *const u8),
    ec_sel: ((&raw const ahopus_silk_nlsf_cb2_select_nb_mb) as *const u8),
    ec_icdf: ((&raw const ahopus_silk_nlsf_cb2_icdf_nb_mb) as *const u8),
    delta_min_q15: ((&raw const ahopus_silk_nlsf_delta_min_nb_mb) as *const i16),
};
static cb_wb: nlsf_cb = nlsf_cb {
    n_vectors: 32,
    order: 16,
    quant_step_size_q16: 9830,
    cb1_nlsf_q8: ((&raw const ahopus_silk_nlsf_cb1_wb) as *const u8),
    cb1_icdf: ((&raw const ahopus_silk_nlsf_cb1_icdf_wb) as *const u8),
    pred_q8: ((&raw const ahopus_silk_nlsf_pred_wb) as *const u8),
    ec_sel: ((&raw const ahopus_silk_nlsf_cb2_select_wb) as *const u8),
    ec_icdf: ((&raw const ahopus_silk_nlsf_cb2_icdf_wb) as *const u8),
    delta_min_q15: ((&raw const ahopus_silk_nlsf_delta_min_wb) as *const i16),
};
unsafe fn nlsf_unpack(ec_ix: *mut i16, pred_q8: *mut u8, cb: *const nlsf_cb, cb1_index: i32) {
    let mut sel: *const u8 = (&raw const (*(*cb)
        .ec_sel
        .wrapping_offset(((cb1_index * (*cb).order) / 2) as isize)));
    {
        let mut i: i32 = 0;
        while i < (*cb).order {
            let entry: u8 = *({
                let slot = &raw mut sel;
                let prev = *slot;
                *slot = prev.wrapping_add(1);
                prev
            });
            (*ec_ix.wrapping_offset(i as isize)) =
                ((((entry as i32) >> 1) & 7) * ((2 * 4) + 1)) as i16;
            (*pred_q8.wrapping_offset(i as isize)) = *(*cb)
                .pred_q8
                .wrapping_offset((i + (((entry as i32) & 1) * ((*cb).order - 1))) as isize);
            (*ec_ix.wrapping_offset((i + 1) as isize)) =
                ((((entry as i32) >> 5) & 7) * ((2 * 4) + 1)) as i16;
            (*pred_q8.wrapping_offset((i + 1) as isize)) = *(*cb).pred_q8.wrapping_offset(
                ((i + ((((entry as i32) >> 4) & 1) * ((*cb).order - 1))) + 1) as isize,
            );
            i += 2;
        }
    }
}

unsafe fn nlsf_stabilize(nlsf: *mut i16, delta_min: *const i16, l: i32) {
    let mut loops: i32 = 0;
    {
        loops = 0;
        while loops < 20 {
            let mut min_diff: i32 = ((*nlsf) as i32) - ((*delta_min) as i32);
            let mut idx: i32 = 0;
            {
                let mut i: i32 = 1;
                while i <= (l - 1) {
                    let diff: i32 = ((*nlsf.wrapping_offset(i as isize)) as i32)
                        - (((*nlsf.wrapping_offset((i - 1) as isize)) as i32)
                            + ((*delta_min.wrapping_offset(i as isize)) as i32));
                    if diff < min_diff {
                        min_diff = diff;
                        idx = i;
                    }
                    i += 1;
                }
            }
            let diff: i32 = (1 << 15)
                - (((*nlsf.wrapping_offset((l - 1) as isize)) as i32)
                    + ((*delta_min.wrapping_offset(l as isize)) as i32));
            if diff < min_diff {
                min_diff = diff;
                idx = l;
            }
            if min_diff >= 0 {
                return;
            }
            if idx == 0 {
                (*nlsf) = *delta_min;
            } else {
                if idx == l {
                    (*nlsf.wrapping_offset((l - 1) as isize)) =
                        ((1 << 15) - ((*delta_min.wrapping_offset(l as isize)) as i32)) as i16;
                } else {
                    let mut min_center: i32 = 0;
                    let mut max_center: i32 = 1 << 15;
                    for k in 0..idx {
                        min_center += (*delta_min.wrapping_offset(k as isize)) as i32;
                    }
                    min_center += ((*delta_min.wrapping_offset(idx as isize)) as i32) >> 1;
                    {
                        let mut k: i32 = l;
                        while k > idx {
                            max_center -= (*delta_min.wrapping_offset(k as isize)) as i32;
                            k -= 1;
                        }
                    }
                    max_center -= ((*delta_min.wrapping_offset(idx as isize)) as i32) >> 1;
                    let center: i16 = limit32(
                        rshift_round(
                            ((*nlsf.wrapping_offset((idx - 1) as isize)) as i32)
                                + ((*nlsf.wrapping_offset(idx as isize)) as i32),
                            1,
                        ),
                        min_center,
                        max_center,
                    ) as i16;
                    (*nlsf.wrapping_offset((idx - 1) as isize)) = ((center as i32)
                        - (((*delta_min.wrapping_offset(idx as isize)) as i32) >> 1))
                        as i16;
                    (*nlsf.wrapping_offset(idx as isize)) =
                        (((*nlsf.wrapping_offset((idx - 1) as isize)) as i32)
                            + ((*delta_min.wrapping_offset(idx as isize)) as i32))
                            as i16;
                }
            }
            loops += 1;
        }
    }

    /* The fallback: sort, then push apart. */
    for i in 1..l {
        let value: i16 = *nlsf.wrapping_offset(i as isize);
        let mut j: i32 = 0;
        {
            j = i - 1;
            while (j >= 0) && ((value as i32) < ((*nlsf.wrapping_offset(j as isize)) as i32)) {
                (*nlsf.wrapping_offset((j + 1) as isize)) = *nlsf.wrapping_offset(j as isize);
                j -= 1;
            }
        }
        (*nlsf.wrapping_offset((j + 1) as isize)) = value;
    }
    if ((*nlsf) as i32) < ((*delta_min) as i32) {
        (*nlsf) = *delta_min;
    }
    for i in 1..l {
        let floor_v: i32 = sat16(
            ((*nlsf.wrapping_offset((i - 1) as isize)) as i32)
                + ((*delta_min.wrapping_offset(i as isize)) as i32),
        );
        if ((*nlsf.wrapping_offset(i as isize)) as i32) < floor_v {
            (*nlsf.wrapping_offset(i as isize)) = floor_v as i16;
        }
    }
    if ((*nlsf.wrapping_offset((l - 1) as isize)) as i32)
        > ((1 << 15) - ((*delta_min.wrapping_offset(l as isize)) as i32))
    {
        (*nlsf.wrapping_offset((l - 1) as isize)) =
            ((1 << 15) - ((*delta_min.wrapping_offset(l as isize)) as i32)) as i16;
    }
    {
        let mut i: i32 = l - 2;
        while i >= 0 {
            if ((*nlsf.wrapping_offset(i as isize)) as i32)
                > (((*nlsf.wrapping_offset((i + 1) as isize)) as i32)
                    - ((*delta_min.wrapping_offset((i + 1) as isize)) as i32))
            {
                (*nlsf.wrapping_offset(i as isize)) = (((*nlsf.wrapping_offset((i + 1) as isize))
                    as i32)
                    - ((*delta_min.wrapping_offset((i + 1) as isize)) as i32))
                    as i16;
            }
            i -= 1;
        }
    }
}

unsafe fn nlsf_decode(nlsf_q15: *mut i16, indices: *const i8, cb: *const nlsf_cb) {
    let mut pred_q8: [u8; 16] = [0; 16];
    let mut ec_ix: [i16; 16] = [0; 16];
    let mut res_q10: [i16; 16] = [0; 16];
    let mut w: [i16; 16] = [0; 16];
    let cb_element: *const u8 = (&raw const (*(*cb)
        .cb1_nlsf_q8
        .wrapping_offset((((*indices) as i32) * (*cb).order) as isize)));
    let order: i32 = (*cb).order;
    for i in 0..order {
        (*nlsf_q15.wrapping_offset(i as isize)) =
            (((*cb_element.wrapping_offset(i as isize)) as i32) << 7) as i16;
    }
    nlsf_unpack(
        (&raw mut ec_ix) as *mut i16,
        (&raw mut pred_q8) as *mut u8,
        cb,
        (*indices) as i32,
    );

    /* The residual, predicted backwards. */
    let mut out_q10: i32 = 0;
    {
        let mut i: i32 = order - 1;
        while i >= 0 {
            let pred_q10: i32 = smulbb(out_q10, pred_q8[i as usize] as i32) >> 8;
            out_q10 = lsh((*indices.wrapping_offset((i + 1) as isize)) as i32, 10);
            if out_q10 > 0 {
                out_q10 -= 102;
            } else {
                if out_q10 < 0 {
                    out_q10 += 102;
                }
            }
            out_q10 = smlawb(pred_q10, out_q10, (*cb).quant_step_size_q16);
            res_q10[i as usize] = out_q10 as i16;
            i -= 1;
        }
    }

    /* Laroia weights of the first stage vector. */
    {
        let mut tmp1: i32 = (1 << 17)
            / (if ((*nlsf_q15) as i32) > 1 {
                (*nlsf_q15) as i32
            } else {
                1
            });
        let mut d: i32 = ((*nlsf_q15.add(1)) as i32) - ((*nlsf_q15) as i32);
        let mut tmp2: i32 = (1 << 17) / (if d > 1 { d } else { 1 });
        w[0] = (if (tmp1 + tmp2) < 32767 {
            tmp1 + tmp2
        } else {
            32767
        }) as i16;
        {
            let mut k: i32 = 1;
            while k < (order - 1) {
                d = ((*nlsf_q15.wrapping_offset((k + 1) as isize)) as i32)
                    - ((*nlsf_q15.wrapping_offset(k as isize)) as i32);
                tmp1 = (1 << 17) / (if d > 1 { d } else { 1 });
                w[k as usize] = (if (tmp1 + tmp2) < 32767 {
                    tmp1 + tmp2
                } else {
                    32767
                }) as i16;
                d = ((*nlsf_q15.wrapping_offset((k + 2) as isize)) as i32)
                    - ((*nlsf_q15.wrapping_offset((k + 1) as isize)) as i32);
                tmp2 = (1 << 17) / (if d > 1 { d } else { 1 });
                w[(k + 1) as usize] = (if (tmp1 + tmp2) < 32767 {
                    tmp1 + tmp2
                } else {
                    32767
                }) as i16;
                k += 2;
            }
        }
        d = (1 << 15) - ((*nlsf_q15.wrapping_offset((order - 1) as isize)) as i32);
        tmp1 = (1 << 17) / (if d > 1 { d } else { 1 });
        w[(order - 1) as usize] = (if (tmp1 + tmp2) < 32767 {
            tmp1 + tmp2
        } else {
            32767
        }) as i16;
    }
    for i in 0..order {
        let w_q9: i32 = sqrt_approx(lsh(w[i as usize] as i32, 18 - 2));
        let v: i32 = ((*nlsf_q15.wrapping_offset(i as isize)) as i32)
            + (lsh(res_q10[i as usize] as i32, 14) / w_q9);
        (*nlsf_q15.wrapping_offset(i as isize)) = limit32(v, 0, 32767) as i16;
    }
    nlsf_stabilize(nlsf_q15, (*cb).delta_min_q15, order);
}

/* ---- the resampler (8, 12 or 16 kHz to 48 kHz) -------------------------------- */
unsafe fn resampler_init(s: *mut ahopus_resampler, fs_in: i32) {
    memset(s as *mut c_void, 0, size_of::<ahopus_resampler>());
    (*s).fs_in_khz = fs_in / 1000;
    (*s).input_delay = if fs_in == 8000 {
        0
    } else {
        if fs_in == 12000 {
            4
        } else {
            7
        }
    };
    (*s).batch_size = (*s).fs_in_khz * 10;
    (*s).inv_ratio_q16 = lsh(lsh(fs_in, 15) / 48000, 2);
    while smulww((*s).inv_ratio_q16, 48000) < lsh(fs_in, 1) {
        (*s).inv_ratio_q16 += 1;
    }
}

unsafe fn up2_hq(s: *mut i32, out: *mut i16, input: *const i16, len: i32) {
    for k in 0..len {
        let in32: i32 = lsh((*input.wrapping_offset(k as isize)) as i32, 10);
        let mut y: i32 = 0;
        let mut x: i32 = 0;
        let mut out1: i32 = 0;
        let mut out2: i32 = 0;
        y = in32 - (*s);
        x = smulwb(y, ahopus_silk_up2_hq_0[0] as i32);
        out1 = (*s) + x;
        (*s) = in32 + x;
        y = out1 - (*s.add(1));
        x = smulwb(y, ahopus_silk_up2_hq_0[1] as i32);
        out2 = (*s.add(1)) + x;
        (*s.add(1)) = out1 + x;
        y = out2 - (*s.add(2));
        x = smlawb(y, y, ahopus_silk_up2_hq_0[2] as i32);
        out1 = (*s.add(2)) + x;
        (*s.add(2)) = out2 + x;
        (*out.wrapping_offset((2 * k) as isize)) = sat16(rshift_round(out1, 10)) as i16;
        y = in32 - (*s.add(3));
        x = smulwb(y, ahopus_silk_up2_hq_1[0] as i32);
        out1 = (*s.add(3)) + x;
        (*s.add(3)) = in32 + x;
        y = out1 - (*s.add(4));
        x = smulwb(y, ahopus_silk_up2_hq_1[1] as i32);
        out2 = (*s.add(4)) + x;
        (*s.add(4)) = out1 + x;
        y = out2 - (*s.add(5));
        x = smlawb(y, y, ahopus_silk_up2_hq_1[2] as i32);
        out1 = (*s.add(5)) + x;
        (*s.add(5)) = out2 + x;
        (*out.wrapping_offset(((2 * k) + 1) as isize)) = sat16(rshift_round(out1, 10)) as i16;
    }
}

unsafe fn iir_fir_interpol(
    mut out: *mut i16,
    buf: *const i16,
    max_index_q16: i32,
    index_increment_q16: i32,
) -> *mut i16 {
    {
        let mut index_q16: i32 = 0;
        while index_q16 < max_index_q16 {
            let t: i32 = smulwb(index_q16 & 65535, 12);
            let p: *const i16 = (&raw const (*buf.wrapping_offset((index_q16 >> 16) as isize)));
            let f0: *const i16 = (&raw const ahopus_silk_frac_fir_12[(t * 4) as usize]);
            let f1: *const i16 = (&raw const ahopus_silk_frac_fir_12[((11 - t) * 4) as usize]);
            let mut res: i32 = smulbb((*p) as i32, (*f0) as i32);
            res = smlabb(res, (*p.add(1)) as i32, (*f0.add(1)) as i32);
            res = smlabb(res, (*p.add(2)) as i32, (*f0.add(2)) as i32);
            res = smlabb(res, (*p.add(3)) as i32, (*f0.add(3)) as i32);
            res = smlabb(res, (*p.add(4)) as i32, (*f1.add(3)) as i32);
            res = smlabb(res, (*p.add(5)) as i32, (*f1.add(2)) as i32);
            res = smlabb(res, (*p.add(6)) as i32, (*f1.add(1)) as i32);
            res = smlabb(res, (*p.add(7)) as i32, (*f1) as i32);
            (*({
                let slot = &raw mut out;
                let prev = *slot;
                *slot = prev.wrapping_add(1);
                prev
            })) = sat16(rshift_round(res, 15)) as i16;
            index_q16 += index_increment_q16;
        }
    }
    out
}

unsafe fn iir_fir(
    s: *mut ahopus_resampler,
    mut out: *mut i16,
    mut input: *const i16,
    mut in_len: i32,
) {
    let mut buf: [i16; 328] = [0; 328];
    let mut n: i32 = 0;
    memcpy(
        ((&raw mut buf) as *mut i16) as *mut c_void,
        ((&raw mut (*s).s_fir) as *mut i16) as *const c_void,
        size_of::<[i16; 8]>(),
    );
    {
        loop {
            n = if in_len < (*s).batch_size {
                in_len
            } else {
                (*s).batch_size
            };
            up2_hq(
                (&raw mut (*s).s_iir) as *mut i32,
                (&raw mut buf[8]),
                input,
                n,
            );
            out = iir_fir_interpol(
                out,
                ((&raw mut buf) as *mut i16) as *const i16,
                lsh(n, 17),
                (*s).inv_ratio_q16,
            );
            input = input.wrapping_offset(n as isize);
            in_len -= n;
            if in_len <= 0 {
                break;
            }
            memmove(
                ((&raw mut buf) as *mut i16) as *mut c_void,
                (&raw mut buf[(n << 1) as usize]) as *const c_void,
                8usize.wrapping_mul(size_of::<i16>()),
            );
        }
    }
    memcpy(
        ((&raw mut (*s).s_fir) as *mut i16) as *mut c_void,
        (&raw mut buf[(n << 1) as usize]) as *const c_void,
        8usize.wrapping_mul(size_of::<i16>()),
    );
}

unsafe fn resample(s: *mut ahopus_resampler, out: *mut i16, input: *const i16, in_len: i32) {
    let n: i32 = (*s).fs_in_khz - (*s).input_delay;
    memcpy(
        (&raw mut (*s).delay_buf[(*s).input_delay as usize]) as *mut c_void,
        input as *const c_void,
        (n as usize).wrapping_mul(size_of::<i16>()),
    );
    iir_fir(
        s,
        out,
        ((&raw mut (*s).delay_buf) as *mut i16) as *const i16,
        (*s).fs_in_khz,
    );
    iir_fir(
        s,
        (&raw mut (*out.add(48))),
        (&raw const (*input.wrapping_offset(n as isize))),
        in_len - (*s).fs_in_khz,
    );
    memcpy(
        ((&raw mut (*s).delay_buf) as *mut i16) as *mut c_void,
        (&raw const (*input.wrapping_offset((in_len - (*s).input_delay) as isize)))
            as *const c_void,
        ((*s).input_delay as usize).wrapping_mul(size_of::<i16>()),
    );
}

/* ---- channel state --------------------------------------------------------------- */
unsafe fn plc_reset(ch: *mut ahopus_silk_channel) {
    (*ch).plc.pitch_l_q8 = lsh((*ch).frame_length, 8 - 1);
    (*ch).plc.prev_gain_q16[0] = {
        let slot = &raw mut (*ch).plc.prev_gain_q16[1];
        *slot = 1 << 16;
        *slot
    };
    (*ch).plc.subfr_length = 20;
    (*ch).plc.nb_subfr = 2;
}

unsafe fn cng_reset(ch: *mut ahopus_silk_channel) {
    let step: i32 = 32767 / ((*ch).lpc_order + 1);
    let mut acc: i32 = 0;
    {
        let mut i: i32 = 0;
        while i < (*ch).lpc_order {
            acc += step;
            (*ch).cng.smth_nlsf_q15[i as usize] = acc as i16;
            i += 1;
        }
    }
    (*ch).cng.smth_gain_q16 = 0;
    (*ch).cng.rand_seed = 3176576;
}

unsafe fn channel_init(ch: *mut ahopus_silk_channel) {
    memset(ch as *mut c_void, 0, size_of::<ahopus_silk_channel>());
    (*ch).first_frame_after_reset = true;
    (*ch).prev_gain_q16 = 65536;
    cng_reset(ch);
    plc_reset(ch);
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_silk_init(s: *mut ahopus_silk) {
    memset(s as *mut c_void, 0, size_of::<ahopus_silk>());
    channel_init(&raw mut (*s).ch[0]);
    channel_init(&raw mut (*s).ch[1]);
}

unsafe fn set_fs(ch: *mut ahopus_silk_channel, fs_khz: i32) {
    (*ch).subfr_length = 5 * fs_khz;
    let frame_length: i32 = (*ch).nb_subfr * (*ch).subfr_length;
    if ((*ch).fs_khz != fs_khz) || ((*ch).fs_api_hz != 48000) {
        resampler_init((&raw mut (*ch).resampler), fs_khz * 1000);
        (*ch).fs_api_hz = 48000;
    }
    if ((*ch).fs_khz != fs_khz) || (frame_length != (*ch).frame_length) {
        if fs_khz == 8 {
            (*ch).pitch_contour_icdf = if (*ch).nb_subfr == 4 {
                (&raw const ahopus_silk_pitch_contour_nb_icdf) as *const u8
            } else {
                (&raw const ahopus_silk_pitch_contour_10ms_nb_icdf) as *const u8
            };
        } else {
            (*ch).pitch_contour_icdf = if (*ch).nb_subfr == 4 {
                (&raw const ahopus_silk_pitch_contour_icdf) as *const u8
            } else {
                (&raw const ahopus_silk_pitch_contour_10ms_icdf) as *const u8
            };
        }
        if (*ch).fs_khz != fs_khz {
            (*ch).ltp_mem_length = 20 * fs_khz;
            (*ch).lpc_order = if fs_khz == 16 { 16 } else { 10 };
            (*ch).pitch_lag_low_bits_icdf = if fs_khz == 16 {
                (&raw const ahopus_silk_uniform8_icdf) as *const u8
            } else {
                if fs_khz == 12 {
                    (&raw const ahopus_silk_uniform6_icdf) as *const u8
                } else {
                    (&raw const ahopus_silk_uniform4_icdf) as *const u8
                }
            };
            (*ch).first_frame_after_reset = true;
            (*ch).lag_prev = 100;
            (*ch).last_gain_index = 10i8;
            (*ch).prev_signal_type = 0;
            memset(
                ((&raw mut (*ch).out_buf) as *mut i16) as *mut c_void,
                0,
                size_of::<[i16; 640]>(),
            );
            memset(
                ((&raw mut (*ch).slpc_q14_buf) as *mut i32) as *mut c_void,
                0,
                size_of::<[i32; 16]>(),
            );
        }
        (*ch).fs_khz = fs_khz;
        (*ch).frame_length = frame_length;
    }
}

unsafe fn cb_of(ch: *const ahopus_silk_channel) -> *const nlsf_cb {
    if (*ch).lpc_order == 16 {
        (&raw const cb_wb)
    } else {
        (&raw const cb_nb_mb)
    }
}

/* ---- side information ------------------------------------------------------- */
unsafe fn decode_indices(
    ch: *mut ahopus_silk_channel,
    rd: *mut ahopus_range,
    frame_index: i32,
    decode_lbrr: bool,
    cond_coding: i32,
) {
    let ix: *mut ahopus_silk_indices = (&raw mut (*ch).indices);
    let mut v: i32 = 0;
    if decode_lbrr || ((*ch).vad_flags[frame_index as usize] != 0) {
        v = ahopus_icdf(
            rd,
            (&raw const ahopus_silk_type_offset_vad_icdf) as *const u8,
            8u32,
        ) + 2;
    } else {
        v = ahopus_icdf(
            rd,
            (&raw const ahopus_silk_type_offset_no_vad_icdf) as *const u8,
            8u32,
        );
    }
    (*ix).signal_type = (v >> 1) as i8;
    (*ix).quant_offset_type = (v & 1) as i8;
    if cond_coding == 2 {
        (*ix).gains_indices[0] = ahopus_icdf(
            rd,
            (&raw const ahopus_silk_delta_gain_icdf) as *const u8,
            8u32,
        ) as i8;
    } else {
        (*ix).gains_indices[0] = (ahopus_icdf(
            rd,
            (&raw const ahopus_silk_gain_icdf[(((*ix).signal_type as i32) * 8) as usize]),
            8u32,
        ) << 3) as i8;
        (*ix).gains_indices[0] = (((*ix).gains_indices[0] as i32)
            + ahopus_icdf(
                rd,
                (&raw const ahopus_silk_uniform8_icdf) as *const u8,
                8u32,
            )) as i8;
    }
    {
        let mut i: i32 = 1;
        while i < (*ch).nb_subfr {
            (*ix).gains_indices[i as usize] = ahopus_icdf(
                rd,
                (&raw const ahopus_silk_delta_gain_icdf) as *const u8,
                8u32,
            ) as i8;
            i += 1;
        }
    }
    let cb: *const nlsf_cb = cb_of(ch as *const ahopus_silk_channel);
    let mut ec_ix: [i16; 16] = [0; 16];
    let mut pred_q8: [u8; 16] = [0; 16];
    (*ix).nlsf_indices[0] = ahopus_icdf(
        rd,
        (&raw const (*(*cb)
            .cb1_icdf
            .wrapping_offset(((((*ix).signal_type as i32) >> 1) * (*cb).n_vectors) as isize))),
        8u32,
    ) as i8;
    nlsf_unpack(
        (&raw mut ec_ix) as *mut i16,
        (&raw mut pred_q8) as *mut u8,
        cb,
        (*ix).nlsf_indices[0] as i32,
    );
    {
        let mut i: i32 = 0;
        while i < (*cb).order {
            v = ahopus_icdf(
                rd,
                (&raw const (*(*cb).ec_icdf.wrapping_offset(ec_ix[i as usize] as isize))),
                8u32,
            );
            if v == 0 {
                v -= ahopus_icdf(
                    rd,
                    (&raw const ahopus_silk_nlsf_ext_icdf) as *const u8,
                    8u32,
                );
            } else {
                if v == (2 * 4) {
                    v += ahopus_icdf(
                        rd,
                        (&raw const ahopus_silk_nlsf_ext_icdf) as *const u8,
                        8u32,
                    );
                }
            }
            (*ix).nlsf_indices[(i + 1) as usize] = (v - 4) as i8;
            i += 1;
        }
    }
    (*ix).nlsf_interp_coef_q2 = (if (*ch).nb_subfr == 4 {
        (ahopus_icdf(
            rd,
            (&raw const ahopus_silk_nlsf_interp_icdf) as *const u8,
            8u32,
        ) as i8) as i32
    } else {
        4
    }) as i8;
    if ((*ix).signal_type as i32) == 2 {
        let mut absolute: bool = true;
        if (cond_coding == 2) && ((*ch).ec_prev_signal_type == 2) {
            let delta: i32 = ahopus_icdf(
                rd,
                (&raw const ahopus_silk_pitch_delta_icdf) as *const u8,
                8u32,
            );
            if delta > 0 {
                (*ix).lag_index = ((((*ch).ec_prev_lag_index as i32) + delta) - 9) as i16;
                absolute = false;
            }
        }
        if absolute {
            (*ix).lag_index = (ahopus_icdf(
                rd,
                (&raw const ahopus_silk_pitch_lag_icdf) as *const u8,
                8u32,
            ) * ((*ch).fs_khz >> 1)) as i16;
            (*ix).lag_index = (((*ix).lag_index as i32)
                + ahopus_icdf(rd, (*ch).pitch_lag_low_bits_icdf, 8u32))
                as i16;
        }
        (*ch).ec_prev_lag_index = (*ix).lag_index;
        (*ix).contour_index = ahopus_icdf(rd, (*ch).pitch_contour_icdf, 8u32) as i8;
        (*ix).per_index = ahopus_icdf(
            rd,
            (&raw const ahopus_silk_ltp_per_index_icdf) as *const u8,
            8u32,
        ) as i8;
        let gain_icdf: [*const u8; 3] = [
            ((&raw const ahopus_silk_ltp_gain_icdf_0) as *const u8),
            ((&raw const ahopus_silk_ltp_gain_icdf_1) as *const u8),
            ((&raw const ahopus_silk_ltp_gain_icdf_2) as *const u8),
        ];
        {
            let mut k: i32 = 0;
            while k < (*ch).nb_subfr {
                (*ix).ltp_index[k as usize] =
                    ahopus_icdf(rd, gain_icdf[(*ix).per_index as usize], 8u32) as i8;
                k += 1;
            }
        }
        (*ix).ltp_scale_index = (if cond_coding == 0 {
            (ahopus_icdf(
                rd,
                (&raw const ahopus_silk_ltp_scale_icdf) as *const u8,
                8u32,
            ) as i8) as i32
        } else {
            0
        }) as i8;
    }
    (*ch).ec_prev_signal_type = (*ix).signal_type as i32;
    (*ix).seed = ahopus_icdf(
        rd,
        (&raw const ahopus_silk_uniform4_icdf) as *const u8,
        8u32,
    ) as i8;
}

unsafe fn shell_split(
    child1: *mut i32,
    child2: *mut i32,
    rd: *mut ahopus_range,
    p: i32,
    table: *const u8,
) {
    if p > 0 {
        (*child1) = ahopus_icdf(
            rd,
            (&raw const (*table.wrapping_offset(ahopus_silk_shell_offsets[p as usize] as isize))),
            8u32,
        );
        (*child2) = p - (*child1);
    } else {
        (*child1) = {
            let slot = &raw mut (*child2);
            *slot = 0;
            *slot
        };
    }
}

unsafe fn shell_decoder(p0: *mut i32, rd: *mut ahopus_range, p4: i32) {
    let mut p3: [i32; 2] = [0; 2];
    let mut p2: [i32; 4] = [0; 4];
    let mut p1: [i32; 8] = [0; 8];
    let t0: *const u8 = (&raw const ahopus_silk_shell_table0) as *const u8;
    let t1: *const u8 = (&raw const ahopus_silk_shell_table1) as *const u8;
    let t2: *const u8 = (&raw const ahopus_silk_shell_table2) as *const u8;
    let t3: *const u8 = (&raw const ahopus_silk_shell_table3) as *const u8;
    shell_split((&raw mut p3[0]), (&raw mut p3[1]), rd, p4, t3);
    shell_split((&raw mut p2[0]), (&raw mut p2[1]), rd, p3[0], t2);
    shell_split((&raw mut p1[0]), (&raw mut p1[1]), rd, p2[0], t1);
    shell_split((&raw mut (*p0)), (&raw mut (*p0.add(1))), rd, p1[0], t0);
    shell_split(
        (&raw mut (*p0.add(2))),
        (&raw mut (*p0.add(3))),
        rd,
        p1[1],
        t0,
    );
    shell_split((&raw mut p1[2]), (&raw mut p1[3]), rd, p2[1], t1);
    shell_split(
        (&raw mut (*p0.add(4))),
        (&raw mut (*p0.add(5))),
        rd,
        p1[2],
        t0,
    );
    shell_split(
        (&raw mut (*p0.add(6))),
        (&raw mut (*p0.add(7))),
        rd,
        p1[3],
        t0,
    );
    shell_split((&raw mut p2[2]), (&raw mut p2[3]), rd, p3[1], t2);
    shell_split((&raw mut p1[4]), (&raw mut p1[5]), rd, p2[2], t1);
    shell_split(
        (&raw mut (*p0.add(8))),
        (&raw mut (*p0.add(9))),
        rd,
        p1[4],
        t0,
    );
    shell_split(
        (&raw mut (*p0.add(10))),
        (&raw mut (*p0.add(11))),
        rd,
        p1[5],
        t0,
    );
    shell_split((&raw mut p1[6]), (&raw mut p1[7]), rd, p2[3], t1);
    shell_split(
        (&raw mut (*p0.add(12))),
        (&raw mut (*p0.add(13))),
        rd,
        p1[6],
        t0,
    );
    shell_split(
        (&raw mut (*p0.add(14))),
        (&raw mut (*p0.add(15))),
        rd,
        p1[7],
        t0,
    );
}

/* The excitation as whole numbers: pulses per block of 16, where they go,
extra low bits, then signs. */
unsafe fn decode_pulses(
    rd: *mut ahopus_range,
    pulses: *mut i32,
    signal_type: i32,
    quant_offset_type: i32,
    frame_length: i32,
) {
    let mut sum_pulses: [i32; 20] = [0; 20];
    let mut n_lshifts: [i32; 20] = [0; 20];
    let rate_level: i32 = ahopus_icdf(
        rd,
        (&raw const ahopus_silk_rate_levels_icdf[((signal_type >> 1) * 9) as usize]),
        8u32,
    );
    let mut iter: i32 = frame_length >> 4;
    if (iter * 16) < frame_length {
        iter += 1;
    }
    let cdf: *const u8 = (&raw const ahopus_silk_pulses_per_block_icdf[(rate_level * 18) as usize]);
    for i in 0..iter {
        n_lshifts[i as usize] = 0;
        sum_pulses[i as usize] = ahopus_icdf(rd, cdf, 8u32);
        while sum_pulses[i as usize] == (16 + 1) {
            n_lshifts[i as usize] += 1;
            sum_pulses[i as usize] = ahopus_icdf(
                rd,
                (&raw const ahopus_silk_pulses_per_block_icdf[(9 * 18) as usize])
                    .wrapping_offset(((n_lshifts[i as usize] == 10) as i32) as isize),
                8u32,
            );
        }
    }
    for i in 0..iter {
        if sum_pulses[i as usize] > 0 {
            shell_decoder(
                (&raw mut (*pulses.wrapping_offset((i * 16) as isize))),
                rd,
                sum_pulses[i as usize],
            );
        } else {
            memset(
                (&raw mut (*pulses.wrapping_offset((i * 16) as isize))) as *mut c_void,
                0,
                16usize.wrapping_mul(size_of::<i32>()),
            );
        }
    }
    for i in 0..iter {
        if n_lshifts[i as usize] > 0 {
            let p: *mut i32 = (&raw mut (*pulses.wrapping_offset((i * 16) as isize)));
            for k in 0..16 {
                let mut abs_q: i32 = *p.wrapping_offset(k as isize);
                {
                    let mut j: i32 = 0;
                    while j < n_lshifts[i as usize] {
                        abs_q = (abs_q << 1)
                            + ahopus_icdf(rd, (&raw const ahopus_silk_lsb_icdf) as *const u8, 8u32);
                        j += 1;
                    }
                }
                (*p.wrapping_offset(k as isize)) = abs_q;
            }
            sum_pulses[i as usize] |= n_lshifts[i as usize] << 5;
        }
    }

    /* Signs */
    let icdf_ptr: *const u8 =
        (&raw const ahopus_silk_sign_icdf[(7 * (quant_offset_type + (signal_type << 1))) as usize]);
    let blocks: i32 = (frame_length + 8) >> 4;
    let mut q: *mut i32 = pulses;
    for i in 0..blocks {
        let p: i32 = sum_pulses[i as usize];
        if p > 0 {
            let mut icdf: [u8; 2] = [
                (*icdf_ptr.wrapping_offset((if (p & 31) < 6 { p & 31 } else { 6 }) as isize)),
                0u8,
            ];
            for j in 0..16 {
                if (*q.wrapping_offset(j as isize)) > 0 {
                    (*q.wrapping_offset(j as isize)) *=
                        (2 * ahopus_icdf(rd, ((&raw mut icdf) as *mut u8) as *const u8, 8u32)) - 1;
                }
            }
        }
        q = q.wrapping_add(16);
    }
}

#[repr(C)]
#[derive(Copy, Clone)]
struct frame_ctrl {
    pitch_l: [i32; 4],
    gains_q16: [i32; 4],
    pred_coef_q12: [[i16; 16]; 2],
    ltp_coef_q14: [i16; 20],
    ltp_scale_q14: i32,
}
unsafe fn decode_parameters(ch: *mut ahopus_silk_channel, ctrl: *mut frame_ctrl, cond_coding: i32) {
    let ix: *mut ahopus_silk_indices = (&raw mut (*ch).indices);

    /* Gains: a log scale, the first perhaps coded on its own. */
    let offset: i32 = ((2 * 128) / 6) + (16 * 128);
    let inv_scale_q16: i32 = (65536 * (((88 - 2) * 128) / 6)) / (64 - 1);
    {
        let mut k: i32 = 0;
        while k < (*ch).nb_subfr {
            let mut prev: i32 = (*ch).last_gain_index as i32;
            if (k == 0) && (cond_coding != 2) {
                prev = if ((*ix).gains_indices[k as usize] as i32) > (prev - 16) {
                    (*ix).gains_indices[k as usize] as i32
                } else {
                    prev - 16
                };
            } else {
                let ind_tmp: i32 = ((*ix).gains_indices[k as usize] as i32) + (-4);
                let threshold: i32 = ((2 * 36) - 64) + prev;
                if ind_tmp > threshold {
                    prev += (ind_tmp << 1) - threshold;
                } else {
                    prev += ind_tmp;
                }
            }
            prev = prev.clamp(0, 64 - 1);
            (*ch).last_gain_index = prev as i8;
            let g: i32 = smulwb(inv_scale_q16, prev) + offset;
            (*ctrl).gains_q16[k as usize] = log2lin(if g < 3967 { g } else { 3967 });
            k += 1;
        }
    }
    let mut nlsf_q15: [i16; 16] = [0; 16];
    let mut nlsf0_q15: [i16; 16] = [0; 16];
    nlsf_decode(
        (&raw mut nlsf_q15) as *mut i16,
        ((&raw mut (*ix).nlsf_indices) as *mut i8) as *const i8,
        cb_of(ch as *const ahopus_silk_channel),
    );
    nlsf2a(
        (&raw mut (*ctrl).pred_coef_q12[1]) as *mut i16,
        ((&raw mut nlsf_q15) as *mut i16) as *const i16,
        (*ch).lpc_order,
    );
    if (*ch).first_frame_after_reset {
        (*ix).nlsf_interp_coef_q2 = 4i8;
    }
    if ((*ix).nlsf_interp_coef_q2 as i32) < 4 {
        {
            let mut i: i32 = 0;
            while i < (*ch).lpc_order {
                nlsf0_q15[i as usize] = (((*ch).prev_nlsf_q15[i as usize] as i32)
                    + ((((*ix).nlsf_interp_coef_q2 as i32)
                        * ((nlsf_q15[i as usize] as i32)
                            - ((*ch).prev_nlsf_q15[i as usize] as i32)))
                        >> 2)) as i16;
                i += 1;
            }
        }
        nlsf2a(
            (&raw mut (*ctrl).pred_coef_q12[0]) as *mut i16,
            ((&raw mut nlsf0_q15) as *mut i16) as *const i16,
            (*ch).lpc_order,
        );
    } else {
        memcpy(
            ((&raw mut (*ctrl).pred_coef_q12[0]) as *mut i16) as *mut c_void,
            ((&raw mut (*ctrl).pred_coef_q12[1]) as *mut i16) as *const c_void,
            ((*ch).lpc_order as usize).wrapping_mul(size_of::<i16>()),
        );
    }
    memcpy(
        ((&raw mut (*ch).prev_nlsf_q15) as *mut i16) as *mut c_void,
        ((&raw mut nlsf_q15) as *mut i16) as *const c_void,
        ((*ch).lpc_order as usize).wrapping_mul(size_of::<i16>()),
    );
    if (*ch).loss_count != 0 {
        bwexpander(
            (&raw mut (*ctrl).pred_coef_q12[0]) as *mut i16,
            (*ch).lpc_order,
            63570,
        );
        bwexpander(
            (&raw mut (*ctrl).pred_coef_q12[1]) as *mut i16,
            (*ch).lpc_order,
            63570,
        );
    }
    if ((*ix).signal_type as i32) == 2 {
        /* Pitch lags per subframe from a lag and a contour. */
        let mut cb: *const i8 = std::ptr::null();
        let mut cbk_size: i32 = 0;
        if (*ch).fs_khz == 8 {
            cb = if (*ch).nb_subfr == 4 {
                (&raw const ahopus_silk_cb_lags_stage2) as *const i8
            } else {
                (&raw const ahopus_silk_cb_lags_stage2_10ms) as *const i8
            };
            cbk_size = if (*ch).nb_subfr == 4 { 11 } else { 3 };
        } else {
            cb = if (*ch).nb_subfr == 4 {
                (&raw const ahopus_silk_cb_lags_stage3) as *const i8
            } else {
                (&raw const ahopus_silk_cb_lags_stage3_10ms) as *const i8
            };
            cbk_size = if (*ch).nb_subfr == 4 { 34 } else { 12 };
        }
        let min_lag: i32 = 2 * (*ch).fs_khz;
        let max_lag: i32 = 18 * (*ch).fs_khz;
        let lag: i32 = min_lag + ((*ix).lag_index as i32);
        {
            let mut k: i32 = 0;
            while k < (*ch).nb_subfr {
                (*ctrl).pitch_l[k as usize] = limit32(
                    lag + ((*cb
                        .wrapping_offset(((k * cbk_size) + ((*ix).contour_index as i32)) as isize))
                        as i32),
                    min_lag,
                    max_lag,
                );
                k += 1;
            }
        }
        let vq: [*const i8; 3] = [
            ((&raw const ahopus_silk_ltp_vq_0) as *const i8),
            ((&raw const ahopus_silk_ltp_vq_1) as *const i8),
            ((&raw const ahopus_silk_ltp_vq_2) as *const i8),
        ];
        let cbk: *const i8 = vq[(*ix).per_index as usize];
        {
            let mut k: i32 = 0;
            while k < (*ch).nb_subfr {
                for i in 0..5 {
                    (*ctrl).ltp_coef_q14[((k * 5) + i) as usize] = (((*cbk
                        .wrapping_offset(((((*ix).ltp_index[k as usize] as i32) * 5) + i) as isize))
                        as i32)
                        * 128)
                        as i16;
                }
                k += 1;
            }
        }
        (*ctrl).ltp_scale_q14 = ahopus_silk_ltp_scales[(*ix).ltp_scale_index as usize] as i32;
    } else {
        memset(
            ((&raw mut (*ctrl).pitch_l) as *mut i32) as *mut c_void,
            0,
            size_of::<[i32; 4]>(),
        );
        memset(
            ((&raw mut (*ctrl).ltp_coef_q14) as *mut i16) as *mut c_void,
            0,
            size_of::<[i16; 20]>(),
        );
        (*ix).per_index = 0i8;
        (*ctrl).ltp_scale_q14 = 0;
    }
}

/* ---- synthesis ------------------------------------------------------------------- */
unsafe fn lpc_predict(s: *const i32, a: *const i16, order: i32) -> i32 {
    let mut pred: i32 = order >> 1;
    for j in 0..order {
        pred = smlawb(
            pred,
            *s.wrapping_offset(((-j) - 1) as isize),
            (*a.wrapping_offset(j as isize)) as i32,
        );
    }
    pred
}

unsafe fn decode_core(
    ch: *mut ahopus_silk_channel,
    ctrl: *mut frame_ctrl,
    xq: *mut i16,
    pulses: *const i32,
) {
    let ix: *const ahopus_silk_indices = (&raw mut (*ch).indices) as *const ahopus_silk_indices;
    let mut s_ltp: [i16; 320] = [0; 320];
    let mut s_ltp_q15: [i32; 640] = [0; 640];
    let mut res_q14: [i32; 80] = [0; 80];
    let mut slpc_q14: [i32; 96] = [0; 96];
    let offset_q10: i32 = ahopus_silk_quant_offsets
        [(((((*ix).signal_type as i32) >> 1) * 2) + ((*ix).quant_offset_type as i32)) as usize]
        as i32;
    let nlsf_interpolation: bool = ((*ix).nlsf_interp_coef_q2 as i32) < 4;
    let mut lag: i32 = 0;
    let mut rand_seed: i32 = (*ix).seed as i32;
    {
        let mut i: i32 = 0;
        while i < (*ch).frame_length {
            rand_seed = silk_rand(rand_seed);
            let mut e: i32 = lsh(*pulses.wrapping_offset(i as isize), 14);
            if e > 0 {
                e -= 80 << 4;
            } else {
                if e < 0 {
                    e += 80 << 4;
                }
            }
            e += offset_q10 << 4;
            if rand_seed < 0 {
                e = -e;
            }
            (*ch).exc_q14[i as usize] = e;
            rand_seed = add_w(rand_seed, *pulses.wrapping_offset(i as isize));
            i += 1;
        }
    }
    memcpy(
        ((&raw mut slpc_q14) as *mut i32) as *mut c_void,
        ((&raw mut (*ch).slpc_q14_buf) as *mut i32) as *const c_void,
        size_of::<[i32; 16]>(),
    );
    let mut pexc: *const i32 = ((&raw mut (*ch).exc_q14) as *mut i32) as *const i32;
    let mut pxq: *mut i16 = xq;
    let mut s_ltp_buf_idx: i32 = (*ch).ltp_mem_length;
    {
        let mut k: i32 = 0;
        while k < (*ch).nb_subfr {
            let mut pres: *const i32 = std::ptr::null();
            let a_q12: *const i16 =
                ((&raw mut (*ctrl).pred_coef_q12[(k >> 1) as usize]) as *mut i16) as *const i16;
            let b_q14: *mut i16 = (&raw mut (*ctrl).ltp_coef_q14[(k * 5) as usize]);
            let mut signal_type: i32 = (*ix).signal_type as i32;
            let gain_q10: i32 = (*ctrl).gains_q16[k as usize] >> 6;
            let mut inv_gain_q31: i32 = inverse32_varq((*ctrl).gains_q16[k as usize], 47);
            let mut gain_adj_q16: i32 = 1 << 16;
            if (*ctrl).gains_q16[k as usize] != (*ch).prev_gain_q16 {
                gain_adj_q16 = div32_varq((*ch).prev_gain_q16, (*ctrl).gains_q16[k as usize], 16);
                for i in 0..16 {
                    slpc_q14[i as usize] = smulww(gain_adj_q16, slpc_q14[i as usize]);
                }
            }
            (*ch).prev_gain_q16 = (*ctrl).gains_q16[k as usize];
            if ((((*ch).loss_count != 0) && ((*ch).prev_signal_type == 2))
                && (((*ix).signal_type as i32) != 2))
                && (k < (4 / 2))
            {
                memset(
                    b_q14 as *mut c_void,
                    0,
                    5usize.wrapping_mul(size_of::<i16>()),
                );
                (*b_q14.wrapping_offset((5 / 2) as isize)) = (1 << 12) as i16;

                /* 0.25 */
                signal_type = 2;
                (*ctrl).pitch_l[k as usize] = (*ch).lag_prev;
            }
            if signal_type == 2 {
                lag = (*ctrl).pitch_l[k as usize];
                if (k == 0) || ((k == 2) && nlsf_interpolation) {
                    /* Re-whiten the past output with the new filter. */
                    let start_idx: i32 = (((*ch).ltp_mem_length - lag) - (*ch).lpc_order) - (5 / 2);
                    if k == 2 {
                        memcpy(
                            (&raw mut (*ch).out_buf[(*ch).ltp_mem_length as usize]) as *mut c_void,
                            xq as *const c_void,
                            ((2 * (*ch).subfr_length) as usize).wrapping_mul(size_of::<i16>()),
                        );
                    }
                    lpc_analysis_filter(
                        (&raw mut s_ltp[start_idx as usize]),
                        (&raw mut (*ch).out_buf[(start_idx + (k * (*ch).subfr_length)) as usize])
                            as *const i16,
                        a_q12,
                        (*ch).ltp_mem_length - start_idx,
                        (*ch).lpc_order,
                    );
                    if k == 0 {
                        inv_gain_q31 = lsh(smulwb(inv_gain_q31, (*ctrl).ltp_scale_q14), 2);
                    }
                    {
                        let mut i: i32 = 0;
                        while i < (lag + (5 / 2)) {
                            s_ltp_q15[((s_ltp_buf_idx - i) - 1) as usize] = smulwb(
                                inv_gain_q31,
                                s_ltp[(((*ch).ltp_mem_length - i) - 1) as usize] as i32,
                            );
                            i += 1;
                        }
                    }
                } else {
                    if gain_adj_q16 != (1 << 16) {
                        {
                            let mut i: i32 = 0;
                            while i < (lag + (5 / 2)) {
                                s_ltp_q15[((s_ltp_buf_idx - i) - 1) as usize] = smulww(
                                    gain_adj_q16,
                                    s_ltp_q15[((s_ltp_buf_idx - i) - 1) as usize],
                                );
                                i += 1;
                            }
                        }
                    }
                }
                let mut pred_lag: *const i32 =
                    (&raw mut s_ltp_q15[((s_ltp_buf_idx - lag) + (5 / 2)) as usize]) as *const i32;
                {
                    let mut i: i32 = 0;
                    while i < (*ch).subfr_length {
                        let mut ltp_pred_q13: i32 = 2;
                        ltp_pred_q13 = smlawb(ltp_pred_q13, *pred_lag, (*b_q14) as i32);
                        ltp_pred_q13 = smlawb(
                            ltp_pred_q13,
                            *pred_lag.wrapping_offset(-1_isize),
                            (*b_q14.add(1)) as i32,
                        );
                        ltp_pred_q13 = smlawb(
                            ltp_pred_q13,
                            *pred_lag.wrapping_offset(-2_isize),
                            (*b_q14.add(2)) as i32,
                        );
                        ltp_pred_q13 = smlawb(
                            ltp_pred_q13,
                            *pred_lag.wrapping_offset(-3_isize),
                            (*b_q14.add(3)) as i32,
                        );
                        ltp_pred_q13 = smlawb(
                            ltp_pred_q13,
                            *pred_lag.wrapping_offset(-4_isize),
                            (*b_q14.add(4)) as i32,
                        );
                        pred_lag = pred_lag.wrapping_add(1);
                        res_q14[i as usize] =
                            add_w(*pexc.wrapping_offset(i as isize), lsh(ltp_pred_q13, 1));
                        s_ltp_q15[({
                            let slot = &raw mut s_ltp_buf_idx;
                            let prev = *slot;
                            *slot = prev + 1;
                            prev
                        }) as usize] = lsh(res_q14[i as usize], 1);
                        i += 1;
                    }
                }
                pres = ((&raw mut res_q14) as *mut i32) as *const i32;
            } else {
                pres = pexc;
            }
            {
                let mut i: i32 = 0;
                while i < (*ch).subfr_length {
                    let pred: i32 = lpc_predict(
                        (&raw mut slpc_q14[(16 + i) as usize]) as *const i32,
                        a_q12,
                        (*ch).lpc_order,
                    );
                    slpc_q14[(16 + i) as usize] =
                        add_w(*pres.wrapping_offset(i as isize), lsh(pred, 4));
                    (*pxq.wrapping_offset(i as isize)) = sat16(rshift_round(
                        smulww(slpc_q14[(16 + i) as usize], gain_q10),
                        8,
                    )) as i16;
                    i += 1;
                }
            }
            memmove(
                ((&raw mut slpc_q14) as *mut i32) as *mut c_void,
                (&raw mut slpc_q14[(*ch).subfr_length as usize]) as *const c_void,
                16usize.wrapping_mul(size_of::<i32>()),
            );
            pexc = pexc.wrapping_offset((*ch).subfr_length as isize);
            pxq = pxq.wrapping_offset((*ch).subfr_length as isize);
            k += 1;
        }
    }
    memcpy(
        ((&raw mut (*ch).slpc_q14_buf) as *mut i32) as *mut c_void,
        ((&raw mut slpc_q14) as *mut i32) as *const c_void,
        size_of::<[i32; 16]>(),
    );
}

/* ---- loss cover --------------------------------------------------------------------- */
unsafe fn plc_update(ch: *mut ahopus_silk_channel, ctrl: *const frame_ctrl) {
    let plc: *mut ahopus_silk_plc = (&raw mut (*ch).plc);
    (*ch).prev_signal_type = (*ch).indices.signal_type as i32;
    let mut ltp_gain_q14: i32 = 0;
    if ((*ch).indices.signal_type as i32) == 2 {
        {
            let mut j: i32 = 0;
            while (j * (*ch).subfr_length) < (*ctrl).pitch_l[((*ch).nb_subfr - 1) as usize] {
                if j == (*ch).nb_subfr {
                    break;
                }
                let mut tmp: i32 = 0;
                for i in 0..5 {
                    tmp += (*ctrl).ltp_coef_q14[(((((*ch).nb_subfr - 1) - j) * 5) + i) as usize]
                        as i32;
                }
                if tmp > ltp_gain_q14 {
                    ltp_gain_q14 = tmp;
                    memcpy(
                        ((&raw mut (*plc).ltp_coef_q14) as *mut i16) as *mut c_void,
                        (&raw const (*ctrl).ltp_coef_q14[((((*ch).nb_subfr - 1) - j) * 5) as usize])
                            as *const c_void,
                        5usize.wrapping_mul(size_of::<i16>()),
                    );
                    (*plc).pitch_l_q8 =
                        lsh((*ctrl).pitch_l[(((*ch).nb_subfr - 1) - j) as usize], 8);
                }
                j += 1;
            }
        }
        memset(
            ((&raw mut (*plc).ltp_coef_q14) as *mut i16) as *mut c_void,
            0,
            size_of::<[i16; 5]>(),
        );
        (*plc).ltp_coef_q14[(5 / 2) as usize] = ltp_gain_q14 as i16;
        if ltp_gain_q14 < 11469 {
            let scale_q10: i32 = lsh(11469, 10) / (if ltp_gain_q14 > 1 { ltp_gain_q14 } else { 1 });
            for i in 0..5 {
                (*plc).ltp_coef_q14[i as usize] =
                    (smulbb((*plc).ltp_coef_q14[i as usize] as i32, scale_q10) >> 10) as i16;
            }
        } else {
            if ltp_gain_q14 > 15565 {
                let scale_q14: i32 =
                    lsh(15565, 14) / (if ltp_gain_q14 > 1 { ltp_gain_q14 } else { 1 });
                for i in 0..5 {
                    (*plc).ltp_coef_q14[i as usize] =
                        (smulbb((*plc).ltp_coef_q14[i as usize] as i32, scale_q14) >> 14) as i16;
                }
            }
        }
    } else {
        (*plc).pitch_l_q8 = lsh(smulbb((*ch).fs_khz, 18), 8);
        memset(
            ((&raw mut (*plc).ltp_coef_q14) as *mut i16) as *mut c_void,
            0,
            size_of::<[i16; 5]>(),
        );
    }
    memcpy(
        ((&raw mut (*plc).prev_lpc_q12) as *mut i16) as *mut c_void,
        ((&raw const (*ctrl).pred_coef_q12[1]) as *const i16) as *const c_void,
        ((*ch).lpc_order as usize).wrapping_mul(size_of::<i16>()),
    );
    (*plc).prev_ltp_scale_q14 = (*ctrl).ltp_scale_q14 as i16;
    (*plc).prev_gain_q16[0] = (*ctrl).gains_q16[((*ch).nb_subfr - 2) as usize];
    (*plc).prev_gain_q16[1] = (*ctrl).gains_q16[((*ch).nb_subfr - 1) as usize];
    (*plc).subfr_length = (*ch).subfr_length;
    (*plc).nb_subfr = (*ch).nb_subfr;
}

unsafe fn plc_conceal(ch: *mut ahopus_silk_channel, ctrl: *mut frame_ctrl, frame: *mut i16) {
    static harm_att_q15: [i16; 2] = [32440i16, 31130i16];
    static rand_att_v_q15: [i16; 2] = [31130i16, 26214i16];
    static rand_att_uv_q15: [i16; 2] = [32440i16, 29491i16];
    let plc: *mut ahopus_silk_plc = (&raw mut (*ch).plc);
    let mut exc_buf: [i16; 160] = [0; 160];
    let mut a_q12: [i16; 16] = [0; 16];
    let mut s_ltp: [i16; 320] = [0; 320];
    let mut s_ltp_q14: [i32; 640] = [0; 640];
    let prev_gain_q10: [i32; 2] = [
        ((*plc).prev_gain_q16[0] >> 6),
        ((*plc).prev_gain_q16[1] >> 6),
    ];
    if (*ch).first_frame_after_reset {
        memset(
            ((&raw mut (*plc).prev_lpc_q12) as *mut i16) as *mut c_void,
            0,
            size_of::<[i16; 16]>(),
        );
    }
    let mut p: *mut i16 = (&raw mut exc_buf) as *mut i16;
    for k in 0..2 {
        {
            let mut i: i32 = 0;
            while i < (*ch).subfr_length {
                (*p.wrapping_offset(i as isize)) = sat16(
                    smulww(
                        (*ch).exc_q14
                            [(i + (((k + (*ch).nb_subfr) - 2) * (*ch).subfr_length)) as usize],
                        prev_gain_q10[k as usize],
                    ) >> 8,
                ) as i16;
                i += 1;
            }
        }
        p = p.wrapping_offset((*ch).subfr_length as isize);
    }
    let mut energy1: i32 = 0;
    let mut energy2: i32 = 0;
    let mut shift1: i32 = 0;
    let mut shift2: i32 = 0;
    sum_sqr_shift(
        (&raw mut energy1),
        (&raw mut shift1),
        ((&raw mut exc_buf) as *mut i16) as *const i16,
        (*ch).subfr_length,
    );
    sum_sqr_shift(
        (&raw mut energy2),
        (&raw mut shift2),
        (&raw mut exc_buf[(*ch).subfr_length as usize]) as *const i16,
        (*ch).subfr_length,
    );
    let mut rand_ptr: *const i32 = std::ptr::null();
    if (energy1 >> shift2) < (energy2 >> shift1) {
        let at: i32 = (((*plc).nb_subfr - 1) * (*plc).subfr_length) - 128;
        rand_ptr = (&raw mut (*ch).exc_q14[(if at > 0 { at } else { 0 }) as usize]) as *const i32;
    } else {
        let at: i32 = ((*plc).nb_subfr * (*plc).subfr_length) - 128;
        rand_ptr = (&raw mut (*ch).exc_q14[(if at > 0 { at } else { 0 }) as usize]) as *const i32;
    }
    let b_q14: *mut i16 = (&raw mut (*plc).ltp_coef_q14) as *mut i16;
    let mut rand_scale_q14: i16 = (*plc).rand_scale_q14;
    let att: i32 = if (*ch).loss_count < 1 {
        (*ch).loss_count
    } else {
        1
    };
    let harm_gain_q15: i32 = harm_att_q15[att as usize] as i32;
    let mut rand_gain_q15: i32 = if (*ch).prev_signal_type == 2 {
        rand_att_v_q15[att as usize] as i32
    } else {
        rand_att_uv_q15[att as usize] as i32
    };
    bwexpander(
        (&raw mut (*plc).prev_lpc_q12) as *mut i16,
        (*ch).lpc_order,
        64881,
    );

    /* 0.99 */
    memcpy(
        ((&raw mut a_q12) as *mut i16) as *mut c_void,
        ((&raw mut (*plc).prev_lpc_q12) as *mut i16) as *const c_void,
        ((*ch).lpc_order as usize).wrapping_mul(size_of::<i16>()),
    );
    if (*ch).loss_count == 0 {
        rand_scale_q14 = (1 << 14) as i16;
        if (*ch).prev_signal_type == 2 {
            for i in 0..5 {
                rand_scale_q14 = ((rand_scale_q14 as i32)
                    - ((*b_q14.wrapping_offset(i as isize)) as i32))
                    as i16;
            }
            if (rand_scale_q14 as i32) < 3277 {
                rand_scale_q14 = 3277i16;
            }
            rand_scale_q14 =
                (smulbb(rand_scale_q14 as i32, (*plc).prev_ltp_scale_q14 as i32) >> 14) as i16;
        } else {
            let inv_gain_q30: i32 = lpc_inverse_pred_gain(
                ((&raw mut (*plc).prev_lpc_q12) as *mut i16) as *const i16,
                (*ch).lpc_order,
            );
            let mut down: i32 = (1 << 30) >> 3;
            if inv_gain_q30 < down {
                down = inv_gain_q30;
            }
            if down < ((1 << 30) >> 8) {
                down = (1 << 30) >> 8;
            }
            down = lsh(down, 3);
            rand_gain_q15 = smulwb(down, rand_gain_q15) >> 14;
        }
    }
    let mut rand_seed: i32 = (*plc).rand_seed;
    let mut lag: i32 = rshift_round((*plc).pitch_l_q8, 8);
    let mut s_ltp_buf_idx: i32 = (*ch).ltp_mem_length;
    let idx: i32 = (((*ch).ltp_mem_length - lag) - (*ch).lpc_order) - (5 / 2);
    lpc_analysis_filter(
        (&raw mut s_ltp[idx as usize]),
        (&raw mut (*ch).out_buf[idx as usize]) as *const i16,
        ((&raw mut a_q12) as *mut i16) as *const i16,
        (*ch).ltp_mem_length - idx,
        (*ch).lpc_order,
    );
    let mut inv_gain_q30: i32 = inverse32_varq((*plc).prev_gain_q16[1], 46);
    if inv_gain_q30 > (i32::MAX >> 1) {
        inv_gain_q30 = i32::MAX >> 1;
    }
    {
        let mut i: i32 = idx + (*ch).lpc_order;
        while i < (*ch).ltp_mem_length {
            s_ltp_q14[i as usize] = smulwb(inv_gain_q30, s_ltp[i as usize] as i32);
            i += 1;
        }
    }
    {
        let mut k: i32 = 0;
        while k < (*ch).nb_subfr {
            let mut pred_lag: *const i32 =
                (&raw mut s_ltp_q14[((s_ltp_buf_idx - lag) + (5 / 2)) as usize]) as *const i32;
            {
                let mut i: i32 = 0;
                while i < (*ch).subfr_length {
                    let mut ltp_pred_q12: i32 = 2;
                    for j in 0..5 {
                        ltp_pred_q12 = smlawb(
                            ltp_pred_q12,
                            *pred_lag.wrapping_offset((-j) as isize),
                            (*b_q14.wrapping_offset(j as isize)) as i32,
                        );
                    }
                    pred_lag = pred_lag.wrapping_add(1);
                    rand_seed = silk_rand(rand_seed);
                    let r: i32 = (rand_seed >> 25) & (128 - 1);
                    s_ltp_q14[({
                        let slot = &raw mut s_ltp_buf_idx;
                        let prev = *slot;
                        *slot = prev + 1;
                        prev
                    }) as usize] = lsh(
                        smlawb(
                            ltp_pred_q12,
                            *rand_ptr.wrapping_offset(r as isize),
                            rand_scale_q14 as i32,
                        ),
                        2,
                    );
                    i += 1;
                }
            }
            for j in 0..5 {
                (*b_q14.wrapping_offset(j as isize)) =
                    (smulbb(harm_gain_q15, (*b_q14.wrapping_offset(j as isize)) as i32) >> 15)
                        as i16;
            }
            rand_scale_q14 = (smulbb(rand_scale_q14 as i32, rand_gain_q15) >> 15) as i16;
            (*plc).pitch_l_q8 = smlawb((*plc).pitch_l_q8, (*plc).pitch_l_q8, 655);
            let max_q8: i32 = lsh(smulbb(18, (*ch).fs_khz), 8);
            if (*plc).pitch_l_q8 > max_q8 {
                (*plc).pitch_l_q8 = max_q8;
            }
            lag = rshift_round((*plc).pitch_l_q8, 8);
            k += 1;
        }
    }
    let slpc: *mut i32 = (&raw mut s_ltp_q14[((*ch).ltp_mem_length - 16) as usize]);
    memcpy(
        slpc as *mut c_void,
        ((&raw mut (*ch).slpc_q14_buf) as *mut i32) as *const c_void,
        16usize.wrapping_mul(size_of::<i32>()),
    );
    {
        let mut i: i32 = 0;
        while i < (*ch).frame_length {
            let pred: i32 = lpc_predict(
                (&raw mut (*slpc.wrapping_offset((16 + i) as isize))) as *const i32,
                ((&raw mut a_q12) as *mut i16) as *const i16,
                (*ch).lpc_order,
            );
            (*slpc.wrapping_offset((16 + i) as isize)) =
                add_w(*slpc.wrapping_offset((16 + i) as isize), lsh(pred, 4));
            (*frame.wrapping_offset(i as isize)) = sat16(rshift_round(
                smulww(*slpc.wrapping_offset((16 + i) as isize), prev_gain_q10[1]),
                8,
            )) as i16;
            i += 1;
        }
    }
    memcpy(
        ((&raw mut (*ch).slpc_q14_buf) as *mut i32) as *mut c_void,
        (&raw mut (*slpc.wrapping_offset((*ch).frame_length as isize))) as *const c_void,
        16usize.wrapping_mul(size_of::<i32>()),
    );
    (*plc).rand_seed = rand_seed;
    (*plc).rand_scale_q14 = rand_scale_q14;
    for i in 0..4 {
        (*ctrl).pitch_l[i as usize] = lag;
    }
}

unsafe fn plc_glue_frames(ch: *mut ahopus_silk_channel, frame: *mut i16, length: i32) {
    let plc: *mut ahopus_silk_plc = (&raw mut (*ch).plc);
    if (*ch).loss_count != 0 {
        sum_sqr_shift(
            (&raw mut (*plc).conc_energy),
            (&raw mut (*plc).conc_energy_shift),
            frame as *const i16,
            length,
        );
        (*plc).last_frame_lost = 1;
        return;
    }
    if (*plc).last_frame_lost != 0 {
        let mut energy: i32 = 0;
        let mut energy_shift: i32 = 0;
        sum_sqr_shift(
            (&raw mut energy),
            (&raw mut energy_shift),
            frame as *const i16,
            length,
        );
        if energy_shift > (*plc).conc_energy_shift {
            (*plc).conc_energy >>= energy_shift - (*plc).conc_energy_shift;
        } else {
            if energy_shift < (*plc).conc_energy_shift {
                energy >>= (*plc).conc_energy_shift - energy_shift;
            }
        }
        if energy > (*plc).conc_energy {
            let lz: i32 = clz32((*plc).conc_energy) - 1;
            (*plc).conc_energy = lsh((*plc).conc_energy, lz);
            energy >>= if (24 - lz) > 0 { 24 - lz } else { 0 };
            let frac_q24: i32 = (*plc).conc_energy / (if energy > 1 { energy } else { 1 });
            let mut gain_q16: i32 = lsh(sqrt_approx(frac_q24), 4);
            let mut slope_q16: i32 = ((1 << 16) - gain_q16) / length;
            slope_q16 = lsh(slope_q16, 2);
            for i in 0..length {
                (*frame.wrapping_offset(i as isize)) =
                    smulwb(gain_q16, (*frame.wrapping_offset(i as isize)) as i32) as i16;
                gain_q16 += slope_q16;
                if gain_q16 > (1 << 16) {
                    break;
                }
            }
        }
    }
    (*plc).last_frame_lost = 0;
}

/* Comfort noise: tracks the background while all is well, and adds it to
the cover of lost frames. */
unsafe fn cng(ch: *mut ahopus_silk_channel, ctrl: *const frame_ctrl, frame: *mut i16, length: i32) {
    let c: *mut ahopus_silk_cng = (&raw mut (*ch).cng);
    if (*ch).fs_khz != (*c).fs_khz {
        cng_reset(ch);
        (*c).fs_khz = (*ch).fs_khz;
    }
    if ((*ch).loss_count == 0) && ((*ch).prev_signal_type == 0) {
        {
            let mut i: i32 = 0;
            while i < (*ch).lpc_order {
                (*c).smth_nlsf_q15[i as usize] = (((*c).smth_nlsf_q15[i as usize] as i32)
                    + smulwb(
                        ((*ch).prev_nlsf_q15[i as usize] as i32)
                            - ((*c).smth_nlsf_q15[i as usize] as i32),
                        16348,
                    )) as i16;
                i += 1;
            }
        }
        let mut max_gain: i32 = 0;
        let mut subfr: i32 = 0;
        {
            let mut i: i32 = 0;
            while i < (*ch).nb_subfr {
                if (*ctrl).gains_q16[i as usize] > max_gain {
                    max_gain = (*ctrl).gains_q16[i as usize];
                    subfr = i;
                }
                i += 1;
            }
        }
        memmove(
            (&raw mut (*c).exc_buf_q14[(*ch).subfr_length as usize]) as *mut c_void,
            ((&raw mut (*c).exc_buf_q14) as *mut i32) as *const c_void,
            ((((*ch).nb_subfr - 1) * (*ch).subfr_length) as usize).wrapping_mul(size_of::<i32>()),
        );
        memcpy(
            ((&raw mut (*c).exc_buf_q14) as *mut i32) as *mut c_void,
            (&raw mut (*ch).exc_q14[(subfr * (*ch).subfr_length) as usize]) as *const c_void,
            ((*ch).subfr_length as usize).wrapping_mul(size_of::<i32>()),
        );
        {
            let mut i: i32 = 0;
            while i < (*ch).nb_subfr {
                (*c).smth_gain_q16 +=
                    smulwb((*ctrl).gains_q16[i as usize] - (*c).smth_gain_q16, 4634);
                i += 1;
            }
        }
    }
    if (*ch).loss_count != 0 {
        let mut sig: [i32; 336] = [0; 336];
        let mut a_q12: [i16; 16] = [0; 16];
        let mut exc_mask: i32 = 255;
        while exc_mask > length {
            exc_mask >>= 1;
        }
        let mut seed: i32 = (*c).rand_seed;
        for i in 0..length {
            seed = silk_rand(seed);
            let idx: i32 = (seed >> 24) & exc_mask;
            sig[(16 + i) as usize] = (sat16(smulww(
                (*c).exc_buf_q14[idx as usize],
                (*c).smth_gain_q16 >> 4,
            )) as i16) as i32;
        }
        (*c).rand_seed = seed;
        nlsf2a(
            (&raw mut a_q12) as *mut i16,
            ((&raw mut (*c).smth_nlsf_q15) as *mut i16) as *const i16,
            (*ch).lpc_order,
        );
        memcpy(
            ((&raw mut sig) as *mut i32) as *mut c_void,
            ((&raw mut (*c).synth_state) as *mut i32) as *const c_void,
            size_of::<[i32; 16]>(),
        );
        for i in 0..length {
            let sum_q6: i32 = lpc_predict(
                (&raw mut sig[(16 + i) as usize]) as *const i32,
                ((&raw mut a_q12) as *mut i16) as *const i16,
                (*ch).lpc_order,
            );
            sig[(16 + i) as usize] = add_w(sig[(16 + i) as usize], lsh(sum_q6, 4));
            (*frame.wrapping_offset(i as isize)) =
                sat16(((*frame.wrapping_offset(i as isize)) as i32) + rshift_round(sum_q6, 6))
                    as i16;
        }
        memcpy(
            ((&raw mut (*c).synth_state) as *mut i32) as *mut c_void,
            (&raw mut sig[length as usize]) as *const c_void,
            size_of::<[i32; 16]>(),
        );
    } else {
        memset(
            ((&raw mut (*c).synth_state) as *mut i32) as *mut c_void,
            0,
            ((*ch).lpc_order as usize).wrapping_mul(size_of::<i32>()),
        );
    }
}

unsafe fn decode_frame(
    ch: *mut ahopus_silk_channel,
    rd: *mut ahopus_range,
    out: *mut i16,
    lost: bool,
    cond_coding: i32,
) -> i32 {
    let mut ctrl: frame_ctrl = std::mem::zeroed();
    let mut pulses: [i32; 320] = [0; 320];
    memset((&raw mut ctrl) as *mut c_void, 0, size_of::<frame_ctrl>());
    let mut l: i32 = (*ch).frame_length;
    if !lost {
        decode_indices(ch, rd, (*ch).frames_decoded, false, cond_coding);
        decode_pulses(
            rd,
            (&raw mut pulses) as *mut i32,
            (*ch).indices.signal_type as i32,
            (*ch).indices.quant_offset_type as i32,
            (*ch).frame_length,
        );
        decode_parameters(ch, (&raw mut ctrl), cond_coding);
        l = (*ch).frame_length;
        decode_core(
            ch,
            (&raw mut ctrl),
            out,
            ((&raw mut pulses) as *mut i32) as *const i32,
        );
        if (*ch).fs_khz != (*ch).plc.fs_khz {
            plc_reset(ch);
            (*ch).plc.fs_khz = (*ch).fs_khz;
        }
        plc_update(ch, (&raw mut ctrl) as *const frame_ctrl);
        (*ch).loss_count = 0;
        (*ch).prev_signal_type = (*ch).indices.signal_type as i32;
        (*ch).first_frame_after_reset = false;
    } else {
        if (*ch).fs_khz != (*ch).plc.fs_khz {
            plc_reset(ch);
            (*ch).plc.fs_khz = (*ch).fs_khz;
        }
        plc_conceal(ch, (&raw mut ctrl), out);
        (*ch).loss_count += 1;
    }
    let mv_len: i32 = (*ch).ltp_mem_length - (*ch).frame_length;
    memmove(
        ((&raw mut (*ch).out_buf) as *mut i16) as *mut c_void,
        (&raw mut (*ch).out_buf[(*ch).frame_length as usize]) as *const c_void,
        (mv_len as usize).wrapping_mul(size_of::<i16>()),
    );
    memcpy(
        (&raw mut (*ch).out_buf[mv_len as usize]) as *mut c_void,
        out as *const c_void,
        ((*ch).frame_length as usize).wrapping_mul(size_of::<i16>()),
    );
    plc_glue_frames(ch, out, l);
    cng(ch, (&raw mut ctrl) as *const frame_ctrl, out, l);
    (*ch).lag_prev = ctrl.pitch_l[((*ch).nb_subfr - 1) as usize];
    l
}

/* ---- the frame decoder ------------------------------------------------------------ */
unsafe fn stereo_decode_pred(rd: *mut ahopus_range, pred_q13: *mut i32) {
    let mut ix: [[i32; 3]; 2] = [[0; 3]; 2];
    let mut n: i32 = ahopus_icdf(
        rd,
        (&raw const ahopus_silk_stereo_pred_joint_icdf) as *const u8,
        8u32,
    );
    ix[0][2] = n / 5;
    ix[1][2] = n - (5 * ix[0][2]);
    {
        n = 0;
        while n < 2 {
            ix[n as usize][0] = ahopus_icdf(
                rd,
                (&raw const ahopus_silk_uniform3_icdf) as *const u8,
                8u32,
            );
            ix[n as usize][1] = ahopus_icdf(
                rd,
                (&raw const ahopus_silk_uniform5_icdf) as *const u8,
                8u32,
            );
            n += 1;
        }
    }
    {
        n = 0;
        while n < 2 {
            ix[n as usize][0] += 3 * ix[n as usize][2];
            let low_q13: i32 = ahopus_silk_stereo_pred_quant[ix[n as usize][0] as usize] as i32;
            let step_q13: i32 = smulwb(
                (ahopus_silk_stereo_pred_quant[(ix[n as usize][0] + 1) as usize] as i32) - low_q13,
                6554,
            );
            (*pred_q13.wrapping_offset(n as isize)) =
                smlabb(low_q13, step_q13, (2 * ix[n as usize][1]) + 1);
            n += 1;
        }
    }
    (*pred_q13) -= *pred_q13.add(1);
}

unsafe fn ms_to_lr(
    s: *mut ahopus_silk,
    x1: *mut i16,
    x2: *mut i16,
    pred_q13: *const i32,
    fs_khz: i32,
    frame_length: i32,
) {
    memcpy(
        x1 as *mut c_void,
        ((&raw mut (*s).s_mid) as *mut i16) as *const c_void,
        2usize.wrapping_mul(size_of::<i16>()),
    );
    memcpy(
        x2 as *mut c_void,
        ((&raw mut (*s).s_side) as *mut i16) as *const c_void,
        2usize.wrapping_mul(size_of::<i16>()),
    );
    memcpy(
        ((&raw mut (*s).s_mid) as *mut i16) as *mut c_void,
        (&raw mut (*x1.wrapping_offset(frame_length as isize))) as *const c_void,
        2usize.wrapping_mul(size_of::<i16>()),
    );
    memcpy(
        ((&raw mut (*s).s_side) as *mut i16) as *mut c_void,
        (&raw mut (*x2.wrapping_offset(frame_length as isize))) as *const c_void,
        2usize.wrapping_mul(size_of::<i16>()),
    );
    let mut pred0: i32 = (*s).pred_prev_q13[0] as i32;
    let mut pred1: i32 = (*s).pred_prev_q13[1] as i32;
    let denom_q16: i32 = (1 << 16) / (8 * fs_khz);
    let delta0: i32 = rshift_round(
        smulbb((*pred_q13) - ((*s).pred_prev_q13[0] as i32), denom_q16),
        16,
    );
    let delta1: i32 = rshift_round(
        smulbb(
            (*pred_q13.add(1)) - ((*s).pred_prev_q13[1] as i32),
            denom_q16,
        ),
        16,
    );
    for n in 0..frame_length {
        if n < (8 * fs_khz) {
            pred0 += delta0;
            pred1 += delta1;
        } else {
            pred0 = *pred_q13;
            pred1 = *pred_q13.add(1);
        }
        let mut sum: i32 = lsh(
            (((*x1.wrapping_offset(n as isize)) as i32)
                + ((*x1.wrapping_offset((n + 2) as isize)) as i32))
                + lsh((*x1.wrapping_offset((n + 1) as isize)) as i32, 1),
            9,
        );
        sum = smlawb(
            lsh((*x2.wrapping_offset((n + 1) as isize)) as i32, 8),
            sum,
            pred0,
        );
        sum = smlawb(
            sum,
            lsh((*x1.wrapping_offset((n + 1) as isize)) as i32, 11),
            pred1,
        );
        (*x2.wrapping_offset((n + 1) as isize)) = sat16(rshift_round(sum, 8)) as i16;
    }
    (*s).pred_prev_q13[0] = (*pred_q13) as i16;
    (*s).pred_prev_q13[1] = (*pred_q13.add(1)) as i16;
    for n in 0..frame_length {
        let sum: i32 = ((*x1.wrapping_offset((n + 1) as isize)) as i32)
            + ((*x2.wrapping_offset((n + 1) as isize)) as i32);
        let diff: i32 = ((*x1.wrapping_offset((n + 1) as isize)) as i32)
            - ((*x2.wrapping_offset((n + 1) as isize)) as i32);
        (*x1.wrapping_offset((n + 1) as isize)) = sat16(sum) as i16;
        (*x2.wrapping_offset((n + 1) as isize)) = sat16(diff) as i16;
    }
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_silk_decode(
    s: *mut ahopus_silk,
    rd: *mut ahopus_range,
    channels_api: i32,
    channels_internal: i32,
    internal_rate: i32,
    payload_ms: i32,
    lost: i32,
    first_frame: bool,
    out: *mut i16,
) -> i32 {
    let ch: *mut ahopus_silk_channel = (&raw mut (*s).ch) as *mut ahopus_silk_channel;
    let mut tmp1: [[i16; 322]; 2] = [[0; 322]; 2];
    let mut tmp2: [i16; 960] = [0; 960];
    let mut ms_pred_q13: [i32; 2] = [0, 0];
    let mut decode_only_middle: i32 = 0;
    let mut n_out_dec: i32 = 0;
    if first_frame {
        for n in 0..channels_internal {
            (*ch.wrapping_offset(n as isize)).frames_decoded = 0;
        }
    }
    if channels_internal > (*s).channels_internal {
        channel_init(&raw mut (*ch.add(1)));
    }
    let stereo_to_mono: bool = ((channels_internal == 1) && ((*s).channels_internal == 2))
        && (internal_rate == (1000 * (*ch).fs_khz));
    if (*ch).frames_decoded == 0 {
        for n in 0..channels_internal {
            match payload_ms {
                0 | 10 => {
                    (*ch.wrapping_offset(n as isize)).frames_per_packet = 1;
                    (*ch.wrapping_offset(n as isize)).nb_subfr = 2;
                }
                20 => {
                    (*ch.wrapping_offset(n as isize)).frames_per_packet = 1;
                    (*ch.wrapping_offset(n as isize)).nb_subfr = 4;
                }
                40 => {
                    (*ch.wrapping_offset(n as isize)).frames_per_packet = 2;
                    (*ch.wrapping_offset(n as isize)).nb_subfr = 4;
                }
                60 => {
                    (*ch.wrapping_offset(n as isize)).frames_per_packet = 3;
                    (*ch.wrapping_offset(n as isize)).nb_subfr = 4;
                }
                _ => {
                    return -1;
                }
            }
            let fs_khz: i32 = (internal_rate >> 10) + 1;
            if ((fs_khz != 8) && (fs_khz != 12)) && (fs_khz != 16) {
                return -1;
            }
            set_fs((&raw mut (*ch.wrapping_offset(n as isize))), fs_khz);
        }
    }
    if ((channels_api == 2) && (channels_internal == 2))
        && (((*s).channels_api == 1) || ((*s).channels_internal == 1))
    {
        (*s).pred_prev_q13[0] = {
            let slot = &raw mut (*s).pred_prev_q13[1];
            *slot = 0i16;
            *slot
        };
        (*s).s_side[0] = {
            let slot = &raw mut (*s).s_side[1];
            *slot = 0i16;
            *slot
        };
        (*ch.add(1)).resampler = (*ch).resampler;
    }
    (*s).channels_api = channels_api;
    (*s).channels_internal = channels_internal;
    if (lost == 0) && ((*ch).frames_decoded == 0) {
        /* Voice activity and redundancy flags, then the redundant (LBRR)
        frames, which are only read past. */
        for n in 0..channels_internal {
            {
                let mut i: i32 = 0;
                while i < (*ch.wrapping_offset(n as isize)).frames_per_packet {
                    (*ch.wrapping_offset(n as isize)).vad_flags[i as usize] =
                        ahopus_bit_logp(rd, 1u32);
                    i += 1;
                }
            }
            (*ch.wrapping_offset(n as isize)).lbrr_flag = ahopus_bit_logp(rd, 1u32);
        }
        for n in 0..channels_internal {
            memset(
                ((&raw mut (*ch.wrapping_offset(n as isize)).lbrr_flags) as *mut i32)
                    as *mut c_void,
                0,
                size_of::<[i32; 3]>(),
            );
            if (*ch.wrapping_offset(n as isize)).lbrr_flag != 0 {
                if (*ch.wrapping_offset(n as isize)).frames_per_packet == 1 {
                    (*ch.wrapping_offset(n as isize)).lbrr_flags[0] = 1;
                } else {
                    let sym: i32 = ahopus_icdf(
                        rd,
                        if (*ch.wrapping_offset(n as isize)).frames_per_packet == 2 {
                            (&raw const ahopus_silk_lbrr_flags_2_icdf) as *const u8
                        } else {
                            (&raw const ahopus_silk_lbrr_flags_3_icdf) as *const u8
                        },
                        8u32,
                    ) + 1;
                    {
                        let mut i: i32 = 0;
                        while i < (*ch.wrapping_offset(n as isize)).frames_per_packet {
                            (*ch.wrapping_offset(n as isize)).lbrr_flags[i as usize] =
                                (sym >> i) & 1;
                            i += 1;
                        }
                    }
                }
            }
        }
        {
            let mut i: i32 = 0;
            while i < (*ch).frames_per_packet {
                for n in 0..channels_internal {
                    if (*ch.wrapping_offset(n as isize)).lbrr_flags[i as usize] == 0 {
                        continue;
                    }
                    let mut pulses: [i32; 320] = [0; 320];
                    if (channels_internal == 2) && (n == 0) {
                        stereo_decode_pred(rd, (&raw mut ms_pred_q13) as *mut i32);
                        if (*ch.add(1)).lbrr_flags[i as usize] == 0 {
                            decode_only_middle = ahopus_icdf(
                                rd,
                                (&raw const ahopus_silk_mid_only_icdf) as *const u8,
                                8u32,
                            );
                        }
                    }
                    let cond: i32 = if (i > 0)
                        && ((*ch.wrapping_offset(n as isize)).lbrr_flags[(i - 1) as usize] != 0)
                    {
                        2
                    } else {
                        0
                    };
                    decode_indices(
                        (&raw mut (*ch.wrapping_offset(n as isize))),
                        rd,
                        i,
                        true,
                        cond,
                    );
                    decode_pulses(
                        rd,
                        (&raw mut pulses) as *mut i32,
                        (*ch.wrapping_offset(n as isize)).indices.signal_type as i32,
                        (*ch.wrapping_offset(n as isize)).indices.quant_offset_type as i32,
                        (*ch.wrapping_offset(n as isize)).frame_length,
                    );
                }
                i += 1;
            }
        }
    }
    if channels_internal == 2 {
        if lost == 0 {
            stereo_decode_pred(rd, (&raw mut ms_pred_q13) as *mut i32);
            if (*ch.add(1)).vad_flags[(*ch).frames_decoded as usize] == 0 {
                decode_only_middle = ahopus_icdf(
                    rd,
                    (&raw const ahopus_silk_mid_only_icdf) as *const u8,
                    8u32,
                );
            } else {
                decode_only_middle = 0;
            }
        } else {
            ms_pred_q13[0] = (*s).pred_prev_q13[0] as i32;
            ms_pred_q13[1] = (*s).pred_prev_q13[1] as i32;
        }
    }
    if ((channels_internal == 2) && (decode_only_middle == 0))
        && ((*s).prev_decode_only_middle == 1)
    {
        memset(
            ((&raw mut (*ch.add(1)).out_buf) as *mut i16) as *mut c_void,
            0,
            size_of::<[i16; 640]>(),
        );
        memset(
            ((&raw mut (*ch.add(1)).slpc_q14_buf) as *mut i32) as *mut c_void,
            0,
            size_of::<[i32; 16]>(),
        );
        (*ch.add(1)).lag_prev = 100;
        (*ch.add(1)).last_gain_index = 10i8;
        (*ch.add(1)).prev_signal_type = 0;
        (*ch.add(1)).first_frame_after_reset = true;
    }
    let has_side: bool = (if lost == 0 {
        (decode_only_middle == 0) as i32
    } else {
        ((*s).prev_decode_only_middle == 0) as i32
    }) != 0;
    for n in 0..channels_internal {
        if (n == 0) || has_side {
            let frame_index: i32 = (*ch).frames_decoded - n;
            let mut cond: i32 = 0;
            if frame_index <= 0 {
                cond = 0;
            } else {
                if (n > 0) && ((*s).prev_decode_only_middle != 0) {
                    cond = 1;
                } else {
                    cond = 2;
                }
            }
            n_out_dec = decode_frame(
                (&raw mut (*ch.wrapping_offset(n as isize))),
                rd,
                (&raw mut tmp1[n as usize][2]),
                lost != 0,
                cond,
            );
        } else {
            memset(
                (&raw mut tmp1[n as usize][2]) as *mut c_void,
                0,
                (n_out_dec as usize).wrapping_mul(size_of::<i16>()),
            );
        }
        (*ch.wrapping_offset(n as isize)).frames_decoded += 1;
    }
    if (channels_api == 2) && (channels_internal == 2) {
        ms_to_lr(
            s,
            (&raw mut tmp1[0]) as *mut i16,
            (&raw mut tmp1[1]) as *mut i16,
            ((&raw mut ms_pred_q13) as *mut i32) as *const i32,
            (*ch).fs_khz,
            n_out_dec,
        );
    } else {
        memcpy(
            ((&raw mut tmp1[0]) as *mut i16) as *mut c_void,
            ((&raw mut (*s).s_mid) as *mut i16) as *const c_void,
            2usize.wrapping_mul(size_of::<i16>()),
        );
        memcpy(
            ((&raw mut (*s).s_mid) as *mut i16) as *mut c_void,
            (&raw mut tmp1[0][n_out_dec as usize]) as *const c_void,
            2usize.wrapping_mul(size_of::<i16>()),
        );
    }
    let n_out: i32 = (n_out_dec * 48) / (*ch).fs_khz;
    let res_out: *mut i16 = if channels_api == 2 {
        (&raw mut tmp2) as *mut i16
    } else {
        out
    };
    {
        let mut n: i32 = 0;
        while n
            < (if channels_api < channels_internal {
                channels_api
            } else {
                channels_internal
            })
        {
            resample(
                (&raw mut (*ch.wrapping_offset(n as isize)).resampler),
                res_out,
                (&raw mut tmp1[n as usize][1]) as *const i16,
                n_out_dec,
            );
            if channels_api == 2 {
                for i in 0..n_out {
                    (*out.wrapping_offset((n + (2 * i)) as isize)) =
                        *res_out.wrapping_offset(i as isize);
                }
            }
            n += 1;
        }
    }
    if (channels_api == 2) && (channels_internal == 1) {
        if stereo_to_mono {
            resample(
                (&raw mut (*ch.add(1)).resampler),
                res_out,
                (&raw mut tmp1[0][1]) as *const i16,
                n_out_dec,
            );
            for i in 0..n_out {
                (*out.wrapping_offset((1 + (2 * i)) as isize)) =
                    *res_out.wrapping_offset(i as isize);
            }
        } else {
            for i in 0..n_out {
                (*out.wrapping_offset((1 + (2 * i)) as isize)) =
                    *out.wrapping_offset((2 * i) as isize);
            }
        }
    }
    if lost != 0 {
        {
            let mut i: i32 = 0;
            while i < (*s).channels_internal {
                (*ch.wrapping_offset(i as isize)).last_gain_index = 10i8;
                i += 1;
            }
        }
    } else {
        (*s).prev_decode_only_middle = decode_only_middle;
    }
    n_out
}

// Table pointers refer only to immutable static arrays.
unsafe impl Sync for nlsf_cb {}
