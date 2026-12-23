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
/* Opus (RFC 6716) as Ogg holds it (RFC 7845): the range decoder, packet
framing, the switching between SILK, hybrid and CELT frames, the streams
of a multichannel packet and the identification header. */

/* ---- the range decoder ---------------------------------------------------------- */
unsafe fn read_byte(r: *mut ahopus_range) -> i32 {
    if (*r).offs < (*r).storage {
        (*(*r).buf.wrapping_offset(
            ({
                let slot = &raw mut (*r).offs;
                let prev = *slot;
                *slot = prev.wrapping_add(1);
                prev
            }) as isize,
        )) as i32
    } else {
        0
    }
}

unsafe fn read_byte_from_end(r: *mut ahopus_range) -> i32 {
    if (*r).end_offs < (*r).storage {
        (*(*r).buf.wrapping_offset((*r).storage.wrapping_sub({
            let slot = &raw mut (*r).end_offs;
            let prev = *slot;
            *slot = prev.wrapping_add(1);
            *slot
        }) as isize)) as i32
    } else {
        0
    }
}

unsafe fn normalize(r: *mut ahopus_range) {
    while (*r).rng <= ((1u32 << 31) >> 8) {
        (*r).nbits_total += 8;
        ({
            let slot = &raw mut (*r).rng;
            *slot <<= 8;
        });
        let mut sym: i32 = (*r).rem;
        (*r).rem = read_byte(r);
        sym = ((sym << 8) | (*r).rem) >> (8 - (((32 - 2) % 8) + 1));
        (*r).val = ((*r).val << 8).wrapping_add(255u32 & (!(sym as u32)))
            & (1u32 << 31).wrapping_sub(1u32);
    }
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_range_init(r: *mut ahopus_range, buf: *const u8, storage: u32) {
    (*r).buf = buf;
    (*r).storage = storage;
    (*r).end_offs = 0u32;
    (*r).end_window = 0u32;
    (*r).nend_bits = 0;
    (*r).nbits_total = (32 + 1) - (((32 - (((32 - 2) % 8) + 1)) / 8) * 8);
    (*r).offs = 0u32;
    (*r).rng = 1u32 << (((32 - 2) % 8) + 1);
    (*r).rem = read_byte(r);
    (*r).val = (*r)
        .rng
        .wrapping_sub(1u32)
        .wrapping_sub(((*r).rem >> (8 - (((32 - 2) % 8) + 1))) as u32);
    (*r).error = 0;
    normalize(r);
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_decode(r: *mut ahopus_range, ft: u32) -> u32 {
    (*r).ext = (*r).rng / ft;
    let s: u32 = (*r).val / (*r).ext;
    ft.wrapping_sub(if s.wrapping_add(1u32) < ft {
        s.wrapping_add(1u32)
    } else {
        ft
    })
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_decode_bin(r: *mut ahopus_range, bits: u32) -> u32 {
    (*r).ext = (*r).rng >> bits;
    let s: u32 = (*r).val / (*r).ext;
    (1u32 << bits).wrapping_sub(if s.wrapping_add(1u32) < (1u32 << bits) {
        s.wrapping_add(1u32)
    } else {
        1u32 << bits
    })
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_update(r: *mut ahopus_range, fl: u32, fh: u32, ft: u32) {
    let s: u32 = (*r).ext.wrapping_mul(ft.wrapping_sub(fh));
    ({
        let slot = &raw mut (*r).val;
        *slot = (*slot).wrapping_sub(s);
    });
    (*r).rng = if fl > 0u32 {
        (*r).ext.wrapping_mul(fh.wrapping_sub(fl))
    } else {
        (*r).rng.wrapping_sub(s)
    };
    normalize(r);
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_bit_logp(r: *mut ahopus_range, logp: u32) -> i32 {
    let s: u32 = (*r).rng >> logp;
    let ret: i32 = ((*r).val < s) as i32;
    if ret == 0 {
        ({
            let slot = &raw mut (*r).val;
            *slot = (*slot).wrapping_sub(s);
        });
    }
    (*r).rng = if ret != 0 {
        s
    } else {
        (*r).rng.wrapping_sub(s)
    };
    normalize(r);
    ret
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_icdf(r: *mut ahopus_range, icdf: *const u8, ftb: u32) -> i32 {
    let mut s: u32 = (*r).rng;
    let d: u32 = (*r).val;
    let rr: u32 = s >> ftb;
    let mut t: u32 = 0;
    let mut ret: i32 = -1;
    loop {
        t = s;
        s = rr.wrapping_mul(
            (*icdf.wrapping_offset(
                ({
                    let slot = &raw mut ret;
                    let prev = *slot;
                    *slot = prev + 1;
                    *slot
                }) as isize,
            )) as u32,
        );
        if !(d < s) {
            break;
        }
    }
    (*r).val = d.wrapping_sub(s);
    (*r).rng = t.wrapping_sub(s);
    normalize(r);
    ret
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_bits(r: *mut ahopus_range, bits: u32) -> u32 {
    let mut window: u32 = (*r).end_window;
    let mut available: i32 = (*r).nend_bits;
    if (available as u32) < bits {
        loop {
            window |= (read_byte_from_end(r) as u32) << available;
            available += 8;
            if !(available <= (32 - 8)) {
                break;
            }
        }
    }
    let ret: u32 = window
        & (if bits >= 32u32 {
            4294967295u32
        } else {
            (1u32 << bits).wrapping_sub(1u32)
        });
    window = if bits >= 32u32 { 0u32 } else { window >> bits };
    available -= bits as i32;
    (*r).end_window = window;
    (*r).nend_bits = available;
    (*r).nbits_total += bits as i32;
    ret
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_uint(r: *mut ahopus_range, mut ft: u32) -> u32 {
    ft = ft.wrapping_sub(1);
    let mut ftb: i32 = ahopus_ilog(ft);
    if ftb > 8 {
        ftb -= 8;
        let f: u32 = (ft >> ftb).wrapping_add(1u32);
        let s: u32 = ahopus_decode(r, f);
        ahopus_update(r, s, s.wrapping_add(1u32), f);
        let t: u32 = (s << ftb) | ahopus_bits(r, ftb as u32);
        if t <= ft {
            return t;
        }
        (*r).error = 1;
        return ft;
    }
    ft = ft.wrapping_add(1);
    let s: u32 = ahopus_decode(r, ft);
    ahopus_update(r, s, s.wrapping_add(1u32), ft);
    s
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_tell(r: *const ahopus_range) -> i32 {
    (*r).nbits_total - ahopus_ilog((*r).rng)
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_tell_frac(r: *const ahopus_range) -> u32 {
    let nbits: u32 = ((*r).nbits_total as u32) << 3;
    let mut l: i32 = ahopus_ilog((*r).rng);
    let mut rr: u32 = (*r).rng >> (l - 16);
    {
        let mut i: i32 = 3;
        while ({
            let slot = &raw mut i;
            let prev = *slot;
            *slot = prev - 1;
            prev
        }) > 0
        {
            rr = rr.wrapping_mul(rr) >> 15;
            let b: i32 = (rr >> 16) as i32;
            l = (l << 1) | b;
            rr >>= b;
        }
    }
    nbits.wrapping_sub(l as u32)
}

/* The Laplace-like distribution of CELT's coarse energy. */
#[no_mangle]
pub unsafe extern "C" fn ahopus_laplace(r: *mut ahopus_range, mut fs: u32, decay: i32) -> i32 {
    let mut val: i32 = 0;
    let mut fl: u32 = 0u32;
    let fm: u32 = ahopus_decode_bin(r, 15u32);
    if fm >= fs {
        val += 1;
        fl = fs;
        fs = (((32768 - (2 * 16)) as u32)
            .wrapping_sub(fs)
            .wrapping_mul((16384 - decay) as u32)
            >> 15)
            .wrapping_add(1u32);
        while (fs > 1u32) && (fm >= fl.wrapping_add(2u32.wrapping_mul(fs))) {
            fs = fs.wrapping_mul(2u32);
            fl = fl.wrapping_add(fs);
            fs = fs.wrapping_sub(2u32).wrapping_mul(decay as u32) >> 15;
            fs = fs.wrapping_add(1u32);
            val += 1;
        }
        if fs <= 1u32 {
            let di: i32 = (fm.wrapping_sub(fl) >> 1) as i32;
            val += di;
            fl = fl.wrapping_add(2u32.wrapping_mul(di as u32));
        }
        if fm < fl.wrapping_add(fs) {
            val = -val;
        } else {
            fl = fl.wrapping_add(fs);
        }
    }
    ahopus_update(
        r,
        fl,
        if fl.wrapping_add(fs) < 32768u32 {
            fl.wrapping_add(fs)
        } else {
            32768u32
        },
        32768u32,
    );
    val
}

/* ---- one Opus stream ------------------------------------------------------------- */
const MODE_SILK: i32 = 1000;
const MODE_HYBRID: i32 = 1001;
const MODE_CELT: i32 = 1002;
const BW_NB: i32 = 0;
const BW_MB: i32 = 1;

const BW_SWB: i32 = 3;
const BW_FB: i32 = 4;
#[repr(C)]
#[derive(Copy, Clone)]
struct stream_decoder {
    channels: i32,
    /* 1 or 2, as the stream is set up */
    stream_channels: i32,
    /* as the current packet says */
    mode: i32,
    prev_mode: i32,
    bandwidth: i32,
    frame_size: i32,
    prev_redundancy: bool,
    silk_rate: i32,
    silk_channels: i32,
    /* the SILK settings of the last packet, for loss cover */
    range_final: u32,
    /* the range decoder's state after the last frame */
    silk: ahopus_silk,
    celt: ahopus_celt,
}
unsafe fn stream_reset(st: *mut stream_decoder) {
    ahopus_silk_init(&raw mut (*st).silk);
    ahopus_celt_reset(&raw mut (*st).celt);
    (*st).stream_channels = (*st).channels;
    (*st).mode = {
        let slot = &raw mut (*st).prev_mode;
        *slot = 0;
        *slot
    };
    (*st).bandwidth = 0;
    (*st).frame_size = 960 / 8;
    (*st).prev_redundancy = false;
    (*st).silk_rate = 16000;
    (*st).silk_channels = (*st).channels;
}

unsafe fn stream_init(st: *mut stream_decoder, setup: *const ahopus_celt_setup, channels: i32) {
    (*st).channels = channels;
    ahopus_celt_init((&raw mut (*st).celt), setup, channels);
    stream_reset(st);
}

unsafe fn smooth_fade(
    in1: *const f32,
    in2: *const f32,
    out: *mut f32,
    overlap: i32,
    channels: i32,
    window: *const f32,
) {
    for c in 0..channels {
        for i in 0..overlap {
            let w: f32 =
                (*window.wrapping_offset(i as isize)) * (*window.wrapping_offset(i as isize));
            (*out.wrapping_offset(((i * channels) + c) as isize)) = (w
                * (*in2.wrapping_offset(((i * channels) + c) as isize)))
                + ((1f32 - w) * (*in1.wrapping_offset(((i * channels) + c) as isize)));
        }
    }
}

/* One Opus frame (or, with data NULL, a lost one) into pcm. Returns the
samples per channel, or -1 when the frame is damaged. */
unsafe fn decode_frame(
    st: *mut stream_decoder,
    mut data: *const u8,
    mut len: i32,
    pcm: *mut f32,
    mut frame_size: i32,
) -> i32 {
    let cc: i32 = (*st).channels;
    let mut pcm_transition: [f32; 480] = [0.0; 480];
    let mut redundant_audio: [f32; 480] = [0.0; 480];
    let mut pcm_silk: [i16; 11520] = [0; 11520];
    let mut dec: ahopus_range = ahopus_range {
        buf: std::ptr::null(),
        storage: 0,
        offs: 0,
        end_offs: 0,
        end_window: 0,
        nend_bits: 0,
        nbits_total: 0,
        rng: 0,
        val: 0,
        ext: 0,
        rem: 0,
        error: 0,
    };
    let mut redundant_rng: u32 = 0u32;
    let mut audiosize: i32 = 0;
    let mut mode: i32 = 0;
    let mut transition: i32 = 0;
    let mut redundancy: i32 = 0;
    let mut redundancy_bytes: i32 = 0;
    let mut celt_to_silk: i32 = 0;
    let ended_in_celt: bool = ((*st).prev_mode != MODE_SILK) || (*st).prev_redundancy;
    let mut celt_ok: bool = true;
    if len <= 1 {
        data = std::ptr::null();
        frame_size = if frame_size < (*st).frame_size {
            frame_size
        } else {
            (*st).frame_size
        };
    }
    if !data.is_null() {
        audiosize = (*st).frame_size;
        mode = (*st).mode;
        ahopus_range_init((&raw mut dec), data, len as u32);
    } else {
        audiosize = frame_size;
        if (*st).prev_mode == 0 {
            memset(
                pcm as *mut c_void,
                0,
                ((audiosize * cc) as usize).wrapping_mul(size_of::<f32>()),
            );
            return audiosize;
        }

        /* After a SILK frame that led into CELT, the cover is CELT's. */
        mode = if (*st).prev_redundancy {
            MODE_CELT
        } else {
            (*st).prev_mode
        };

        /* Cover in pieces of a size a frame can have, as libopus does. */
        if audiosize > 960 {
            let mut n: i32 = 0;
            while n < frame_size {
                let ret: i32 = decode_frame(
                    st,
                    std::ptr::null(),
                    0,
                    pcm.wrapping_offset((n * cc) as isize),
                    if (frame_size - n) < 960 {
                        frame_size - n
                    } else {
                        960
                    },
                );
                if ret <= 0 {
                    return -1;
                }
                n += ret;
            }
            return frame_size;
        }
        if audiosize < 960 {
            if audiosize > 480 {
                audiosize = 480;
            } else {
                if ((mode != MODE_SILK) && (audiosize > 240)) && (audiosize < 480) {
                    audiosize = 240;
                }
            }
        }
        frame_size = audiosize;
    }
    if ((!data.is_null()) && ((*st).prev_mode > 0))
        && ((((mode == MODE_CELT) && ((*st).prev_mode != MODE_CELT)) && (!(*st).prev_redundancy))
            || ((mode != MODE_CELT) && ((*st).prev_mode == MODE_CELT)))
    {
        transition = 1;
        if mode == MODE_CELT {
            decode_frame(
                st,
                std::ptr::null(),
                0,
                (&raw mut pcm_transition) as *mut f32,
                if 240 < audiosize { 240 } else { audiosize },
            );
        }
    }
    if audiosize > frame_size {
        return -1;
    }
    frame_size = audiosize;
    if mode != MODE_CELT {
        if (*st).prev_mode == MODE_CELT {
            ahopus_silk_init(&raw mut (*st).silk);
        }
        let mut payload_ms: i32 = (1000 * audiosize) / 48000;
        if payload_ms < 10 {
            payload_ms = 10;
        }
        if !data.is_null() {
            (*st).silk_channels = (*st).stream_channels;
            (*st).silk_rate = if mode == MODE_SILK {
                if (*st).bandwidth == BW_NB {
                    8000
                } else {
                    if (*st).bandwidth == BW_MB {
                        12000
                    } else {
                        16000
                    }
                }
            } else {
                16000
            };
        }
        let mut done: i32 = 0;
        loop {
            let mut n: i32 = ahopus_silk_decode(
                (&raw mut (*st).silk),
                if !data.is_null() {
                    (&raw mut dec)
                } else {
                    std::ptr::null_mut()
                },
                cc,
                (*st).silk_channels,
                (*st).silk_rate,
                payload_ms,
                std::ptr::eq(data, std::ptr::null_mut()) as i32,
                done == 0,
                ((&raw mut pcm_silk) as *mut i16).wrapping_offset((done * cc) as isize),
            );
            if n <= 0 {
                if !data.is_null() {
                    return -1;
                }
                n = frame_size;
                memset(
                    ((&raw mut pcm_silk) as *mut i16).wrapping_offset((done * cc) as isize)
                        as *mut c_void,
                    0,
                    ((n * cc) as usize).wrapping_mul(size_of::<i16>()),
                );
            }
            done += n;
            if !(done < frame_size) {
                break;
            }
        }
    }
    let mut start_band: i32 = 0;
    if ((mode != MODE_CELT) && (!data.is_null()))
        && (((ahopus_tell((&raw mut dec) as *const ahopus_range) + 17)
            + (20 * ((mode == MODE_HYBRID) as i32)))
            <= (8 * len))
    {
        redundancy = if mode == MODE_HYBRID {
            ahopus_bit_logp((&raw mut dec), 12u32)
        } else {
            1
        };
        if redundancy != 0 {
            celt_to_silk = ahopus_bit_logp((&raw mut dec), 1u32);
            redundancy_bytes = if mode == MODE_HYBRID {
                (ahopus_uint((&raw mut dec), 256u32) as i32) + 2
            } else {
                len - ((ahopus_tell((&raw mut dec) as *const ahopus_range) + 7) >> 3)
            };
            len -= redundancy_bytes;
            if (len * 8) < ahopus_tell((&raw mut dec) as *const ahopus_range) {
                len = 0;
                redundancy_bytes = 0;
                redundancy = 0;
            }
            dec.storage = dec.storage.wrapping_sub(redundancy_bytes as u32);
        }
    }
    if mode != MODE_CELT {
        start_band = 17;
    }
    static end_bands: [i32; 5] = [13, 17, 17, 19, 21];
    (*st).celt.end = end_bands[(*st).bandwidth as usize];
    (*st).celt.stream_channels = (*st).stream_channels;
    if redundancy != 0 {
        transition = 0;
    }
    if (transition != 0) && (mode != MODE_CELT) {
        decode_frame(
            st,
            std::ptr::null(),
            0,
            (&raw mut pcm_transition) as *mut f32,
            if 240 < audiosize { 240 } else { audiosize },
        );
    }
    if (redundancy != 0) && (celt_to_silk != 0) {
        (*st).celt.start = 0;
        ahopus_celt_decode(
            (&raw mut (*st).celt),
            data.wrapping_offset(len as isize),
            redundancy_bytes,
            (&raw mut redundant_audio) as *mut f32,
            240,
            std::ptr::null_mut(),
        );
        redundant_rng = (*st).celt.rng;
    }
    (*st).celt.start = start_band;
    if mode != MODE_SILK {
        let celt_frame_size: i32 = if 960 < frame_size { 960 } else { frame_size };
        if ((mode != (*st).prev_mode) && ((*st).prev_mode > 0)) && (!(*st).prev_redundancy) {
            ahopus_celt_reset(&raw mut (*st).celt);
        }
        celt_ok = ahopus_celt_decode(
            (&raw mut (*st).celt),
            data,
            len,
            pcm,
            celt_frame_size,
            if !data.is_null() {
                (&raw mut dec)
            } else {
                std::ptr::null_mut()
            },
        );
    } else {
        static silence: [u8; 2] = [255u8, 255u8];
        memset(
            pcm as *mut c_void,
            0,
            ((frame_size * cc) as usize).wrapping_mul(size_of::<f32>()),
        );
        if ((*st).prev_mode == MODE_HYBRID)
            && (!(((redundancy != 0) && (celt_to_silk != 0)) && (*st).prev_redundancy))
        {
            (*st).celt.start = 0;
            ahopus_celt_decode(
                (&raw mut (*st).celt),
                (&raw const silence) as *const u8,
                2,
                pcm,
                120,
                std::ptr::null_mut(),
            );
        }
    }
    if mode != MODE_CELT {
        {
            let mut i: i32 = 0;
            while i < (frame_size * cc) {
                (*pcm.wrapping_offset(i as isize)) = (*pcm.wrapping_offset(i as isize))
                    + ((1f32 / 32768f32) * (pcm_silk[i as usize] as f32));
                i += 1;
            }
        }
    }
    let window: *const f32 = (&raw const (*(*st).celt.setup).window) as *const f32;
    if (redundancy != 0) && (celt_to_silk == 0) {
        ahopus_celt_reset(&raw mut (*st).celt);
        (*st).celt.start = 0;
        ahopus_celt_decode(
            (&raw mut (*st).celt),
            data.wrapping_offset(len as isize),
            redundancy_bytes,
            (&raw mut redundant_audio) as *mut f32,
            240,
            std::ptr::null_mut(),
        );
        redundant_rng = (*st).celt.rng;
        smooth_fade(
            pcm.wrapping_offset((cc * (frame_size - 120)) as isize) as *const f32,
            ((&raw mut redundant_audio) as *mut f32).wrapping_offset((cc * 120) as isize)
                as *const f32,
            pcm.wrapping_offset((cc * (frame_size - 120)) as isize),
            120,
            cc,
            window,
        );
    }

    /* The CELT to SILK redundant frame leads in only where the frame before
    was not plain SILK, as libopus does (RFC 6716 leaves redundancy
    outside a switch of mode to the decoder). */
    if ((redundancy != 0) && (celt_to_silk != 0)) && ended_in_celt {
        memcpy(
            pcm as *mut c_void,
            ((&raw mut redundant_audio) as *mut f32) as *const c_void,
            ((120 * cc) as usize).wrapping_mul(size_of::<f32>()),
        );
        smooth_fade(
            ((&raw mut redundant_audio) as *mut f32).wrapping_offset((cc * 120) as isize)
                as *const f32,
            pcm.wrapping_offset((cc * 120) as isize) as *const f32,
            pcm.wrapping_offset((cc * 120) as isize),
            120,
            cc,
            window,
        );
    }
    if transition != 0 {
        if audiosize >= 240 {
            memcpy(
                pcm as *mut c_void,
                ((&raw mut pcm_transition) as *mut f32) as *const c_void,
                ((120 * cc) as usize).wrapping_mul(size_of::<f32>()),
            );
            smooth_fade(
                ((&raw mut pcm_transition) as *mut f32).wrapping_offset((cc * 120) as isize)
                    as *const f32,
                pcm.wrapping_offset((cc * 120) as isize) as *const f32,
                pcm.wrapping_offset((cc * 120) as isize),
                120,
                cc,
                window,
            );
        } else {
            smooth_fade(
                ((&raw mut pcm_transition) as *mut f32) as *const f32,
                pcm as *const f32,
                pcm,
                120,
                cc,
                window,
            );
        }
    }
    (*st).range_final = if len <= 1 {
        0u32
    } else {
        dec.rng ^ redundant_rng
    };
    (*st).prev_mode = mode;
    (*st).prev_redundancy = (redundancy != 0) && (celt_to_silk == 0);
    if celt_ok {
        audiosize
    } else {
        -1
    }
}

/* The frames of one stream's packet. self_delimited: the last frame's size
is coded too (every stream but the last of a multistream packet). */
unsafe fn parse_size(data: *const u8, len: i32, size: *mut i32) -> i32 {
    if len < 1 {
        return -1;
    }
    if ((*data) as i32) < 252 {
        (*size) = (*data) as i32;
        return 1;
    }
    if len < 2 {
        return -1;
    }
    (*size) = (4 * ((*data.add(1)) as i32)) + ((*data) as i32);
    2
}

unsafe fn samples_per_frame(toc: u8) -> i32 {
    if ((toc as i32) & 128) != 0 {
        return (48000 << (((toc as i32) >> 3) & 3)) / 400;
    }
    if ((toc as i32) & 96) == 96 {
        return if ((toc as i32) & 8) != 0 { 960 } else { 480 };
    }
    let s: i32 = ((toc as i32) >> 3) & 3;
    if s == 3 {
        2880
    } else {
        (48000 << s) / 100
    }
}

/* Returns the number of frames, or -1 for a malformed packet. */
unsafe fn parse_packet(
    mut data: *const u8,
    mut len: i32,
    self_delimited: bool,
    frames: *mut *const u8,
    size: *mut i32,
    packet_bytes: *mut i32,
) -> i32 {
    let start: *const u8 = data;
    if len < 1 {
        return -1;
    }
    let framesize: i32 = samples_per_frame(*data);
    let toc: u8 = *({
        let slot = &raw mut data;
        let prev = *slot;
        *slot = prev.wrapping_add(1);
        prev
    });
    len -= 1;
    let mut last_size: i32 = len;
    let mut count: i32 = 0;
    let mut bytes: i32 = 0;
    let mut pad: i32 = 0;
    let mut cbr: bool = false;
    match (toc as i32) & 3 {
        0 => {
            count = 1;
        }
        1 => {
            count = 2;
            cbr = true;
            if !self_delimited {
                if (len & 1) != 0 {
                    return -1;
                }
                last_size = len / 2;
                (*size) = last_size;
            }
        }
        2 => {
            count = 2;
            bytes = parse_size(data, len, (&raw mut (*size)));
            len -= bytes;
            if (bytes < 0) || ((*size) > len) {
                return -1;
            }
            data = data.wrapping_offset(bytes as isize);
            last_size = len - (*size);
        }
        _ => {
            if len < 1 {
                return -1;
            }
            let ch: u8 = *({
                let slot = &raw mut data;
                let prev = *slot;
                *slot = prev.wrapping_add(1);
                prev
            });
            count = (ch as i32) & 63;
            if (count <= 0) || ((framesize * count) > 5760) {
                return -1;
            }
            len -= 1;
            if ((ch as i32) & 64) != 0 {
                let mut p: i32 = 0;
                loop {
                    if len <= 0 {
                        return -1;
                    }
                    p = (*({
                        let slot = &raw mut data;
                        let prev = *slot;
                        *slot = prev.wrapping_add(1);
                        prev
                    })) as i32;
                    len -= 1;
                    len -= if p == 255 { 254 } else { p };
                    pad += if p == 255 { 254 } else { p };
                    if !(p == 255) {
                        break;
                    }
                }
            }
            if len < 0 {
                return -1;
            }
            cbr = ((ch as i32) & 128) == 0;
            if !cbr {
                last_size = len;
                {
                    let mut i: i32 = 0;
                    while i < (count - 1) {
                        bytes =
                            parse_size(data, len, (&raw mut (*size.wrapping_offset(i as isize))));
                        len -= bytes;
                        if (bytes < 0) || ((*size.wrapping_offset(i as isize)) > len) {
                            return -1;
                        }
                        data = data.wrapping_offset(bytes as isize);
                        last_size -= bytes + (*size.wrapping_offset(i as isize));
                        i += 1;
                    }
                }
                if last_size < 0 {
                    return -1;
                }
            } else {
                if !self_delimited {
                    last_size = len / count;
                    if (last_size * count) != len {
                        return -1;
                    }
                    {
                        let mut i: i32 = 0;
                        while i < (count - 1) {
                            (*size.wrapping_offset(i as isize)) = last_size;
                            i += 1;
                        }
                    }
                }
            }
        }
    }
    if self_delimited {
        bytes = parse_size(
            data,
            len,
            (&raw mut (*size.wrapping_offset((count - 1) as isize))),
        );
        len -= bytes;
        if (bytes < 0) || ((*size.wrapping_offset((count - 1) as isize)) > len) {
            return -1;
        }
        data = data.wrapping_offset(bytes as isize);
        if cbr {
            if ((*size.wrapping_offset((count - 1) as isize)) * count) > len {
                return -1;
            }
            {
                let mut i: i32 = 0;
                while i < (count - 1) {
                    (*size.wrapping_offset(i as isize)) =
                        *size.wrapping_offset((count - 1) as isize);
                    i += 1;
                }
            }
        } else {
            if (bytes + (*size.wrapping_offset((count - 1) as isize))) > last_size {
                return -1;
            }
        }
    } else {
        if last_size > 1275 {
            return -1;
        }
        (*size.wrapping_offset((count - 1) as isize)) = last_size;
    }
    for i in 0..count {
        (*frames.wrapping_offset(i as isize)) = data;
        data = data.wrapping_offset((*size.wrapping_offset(i as isize)) as isize);
    }

    /* A stream's padding follows its frames, before the next stream. */
    (*packet_bytes) = ((data).offset_from(start) as i32) + pad;
    count
}

/* One stream's packet into pcm (interleaved by the stream's channels).
Returns the samples per channel or -1. */
unsafe fn decode_stream(
    st: *mut stream_decoder,
    data: *const u8,
    len: i32,
    pcm: *mut f32,
    max_samples: i32,
    self_delimited: bool,
    packet_bytes: *mut i32,
) -> i32 {
    if data.is_null() || (len == 0) {
        /* A lost packet: cover it frame by frame. */
        (*packet_bytes) = 0;
        let mut n: i32 = 0;
        while n < max_samples {
            let ret: i32 = decode_frame(
                st,
                std::ptr::null(),
                0,
                pcm.wrapping_offset((n * (*st).channels) as isize),
                max_samples - n,
            );
            if ret <= 0 {
                return -1;
            }
            n += ret;
        }
        return n;
    }
    let toc: u8 = *data;
    (*st).mode = if ((toc as i32) & 128) != 0 {
        MODE_CELT
    } else {
        if ((toc as i32) & 96) == 96 {
            MODE_HYBRID
        } else {
            MODE_SILK
        }
    };
    if ((toc as i32) & 128) != 0 {
        let bw: i32 = 1 + (((toc as i32) >> 5) & 3);
        (*st).bandwidth = if bw == 1 { BW_NB } else { bw };
    } else {
        if ((toc as i32) & 96) == 96 {
            (*st).bandwidth = if ((toc as i32) & 16) != 0 {
                BW_FB
            } else {
                BW_SWB
            };
        } else {
            (*st).bandwidth = ((toc as i32) >> 5) & 3;
        }
    }
    (*st).frame_size = samples_per_frame(toc);
    (*st).stream_channels = if ((toc as i32) & 4) != 0 { 2 } else { 1 };
    let mut frames: [*const u8; 48] = [std::ptr::null(); 48];
    let mut size: [i32; 48] = [0; 48];
    let count: i32 = parse_packet(
        data,
        len,
        self_delimited,
        (&raw mut frames) as *mut *const u8,
        (&raw mut size) as *mut i32,
        packet_bytes,
    );
    if count < 0 {
        return -1;
    }
    if (count * (*st).frame_size) > max_samples {
        return -1;
    }
    let mut n: i32 = 0;
    for i in 0..count {
        let ret: i32 = decode_frame(
            st,
            frames[i as usize],
            size[i as usize],
            pcm.wrapping_offset((n * (*st).channels) as isize),
            max_samples - n,
        );
        if ret < 0 {
            return -1;
        }
        n += ret;
    }
    n
}

/* ---- the multistream decoder and Ogg header ---------------------------------------- */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahopus_decoder {
    setup: ahopus_celt_setup,
    streams: *mut stream_decoder,
    nb_streams: i32,
    nb_coupled: i32,
    channels: i32,
    mapping: [u8; 8],
    /* by output (WAV order) channel */
    gain: f32,
    last_samples: i32,
    ready: bool,
    error: *const std::ffi::c_char,
    buf: [f32; 11520],
}
#[no_mangle]
pub unsafe extern "C" fn ahopus_decoder_new() -> *mut ahopus_decoder {
    let d: *mut ahopus_decoder = calloc(1usize, size_of::<ahopus_decoder>()) as *mut ahopus_decoder;
    if d.is_null() {
        return std::ptr::null_mut();
    }
    ahopus_celt_setup_init(&raw mut (*d).setup);
    (*d).gain = 1f32;
    d
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_decoder_free(d: *mut ahopus_decoder) {
    if d.is_null() {
        return;
    }
    free((*d).streams as *mut c_void);
    free(d as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_decoder_reset(d: *mut ahopus_decoder) {
    {
        let mut s: i32 = 0;
        while s < (*d).nb_streams {
            stream_reset(&raw mut (*(*d).streams.wrapping_offset(s as isize)));
            s += 1;
        }
    }
    (*d).last_samples = 0;
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_final_range(d: *const ahopus_decoder) -> u32 {
    let mut r: u32 = 0u32;
    {
        let mut s: i32 = 0;
        while s < (*d).nb_streams {
            r ^= (*(*d).streams.wrapping_offset(s as isize)).range_final;
            s += 1;
        }
    }
    r
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_decoder_error(d: *const ahopus_decoder) -> *const std::ffi::c_char {
    (*d).error
}

/* Vorbis channel order to WAV order, and the speakers, by channel count. */
static wav_place: [[u8; 8]; 8] = [
    [0; 8],
    [0u8, 1u8, 0, 0, 0, 0, 0, 0],
    [0u8, 2u8, 1u8, 0, 0, 0, 0, 0],
    [0u8, 1u8, 2u8, 3u8, 0, 0, 0, 0],
    [0u8, 2u8, 1u8, 3u8, 4u8, 0, 0, 0],
    [0u8, 2u8, 1u8, 4u8, 5u8, 3u8, 0, 0],
    [0u8, 2u8, 1u8, 5u8, 6u8, 4u8, 3u8, 0],
    [0u8, 2u8, 1u8, 6u8, 7u8, 4u8, 5u8, 3u8],
];
static wav_mask: [u32; 8] = [4u32, 3u32, 7u32, 51u32, 55u32, 63u32, 1807u32, 1599u32];
#[no_mangle]
pub unsafe extern "C" fn ahopus_decoder_header(
    d: *mut ahopus_decoder,
    head: *const u8,
    len: usize,
    format: *mut ahopus_format,
) -> bool {
    (*d).ready = false;
    if (len < 19usize)
        || (memcmp(
            head as *const c_void,
            c"OpusHead".as_ptr() as *const c_void,
            8usize,
        ) != 0)
    {
        (*d).error = c"not an Opus stream".as_ptr();
        return false;
    }
    if ((*head.add(8)) as i32) >= 16 {
        (*d).error = c"Opus header of an unknown version".as_ptr();
        return false;
    }
    let channels: i32 = (*head.add(9)) as i32;
    let family: i32 = (*head.add(18)) as i32;
    let mut streams: i32 = 0;
    let mut coupled: i32 = 0;
    let mut map: [u8; 255] = [0; 255];
    if channels == 0 {
        (*d).error = c"damaged Opus header".as_ptr();
        return false;
    }
    if family == 0 {
        if channels > 2 {
            (*d).error = c"damaged Opus header".as_ptr();
            return false;
        }
        streams = 1;
        coupled = channels - 1;
        for c in 0..channels {
            map[c as usize] = c as u8;
        }
    } else {
        if family == 1 {
            if (channels > 8) || (len < 21usize.wrapping_add(channels as usize)) {
                (*d).error = if channels > 8 {
                    c"Opus with more than 8 channels is not supported".as_ptr()
                } else {
                    c"damaged Opus header".as_ptr()
                };
                return false;
            }
            streams = (*head.add(19)) as i32;
            coupled = (*head.add(20)) as i32;
            if ((streams < 1) || (coupled > streams)) || ((streams + coupled) > 255) {
                (*d).error = c"damaged Opus header".as_ptr();
                return false;
            }
            for c in 0..channels {
                map[c as usize] = *head.wrapping_offset((21 + c) as isize);
                if ((map[c as usize] as i32) != 255)
                    && ((map[c as usize] as i32) >= (streams + coupled))
                {
                    (*d).error = c"damaged Opus header".as_ptr();
                    return false;
                }
            }
        } else {
            (*d).error = c"Opus channel mapping family not supported".as_ptr();
            return false;
        }
    }
    let st: *mut stream_decoder =
        calloc(streams as usize, size_of::<stream_decoder>()) as *mut stream_decoder;
    if st.is_null() {
        (*d).error = c"out of memory".as_ptr();
        return false;
    }
    free((*d).streams as *mut c_void);
    (*d).streams = st;
    (*d).nb_streams = streams;
    (*d).nb_coupled = coupled;
    (*d).channels = channels;
    for s in 0..streams {
        stream_init(
            (&raw mut (*st.wrapping_offset(s as isize))),
            (&raw mut (*d).setup) as *const ahopus_celt_setup,
            if s < coupled { 2 } else { 1 },
        );
    }
    for c in 0..channels {
        (*d).mapping[wav_place[(channels - 1) as usize][c as usize] as usize] = map[c as usize];
    }
    let gain: i16 = (((*head.add(16)) as i32) | (((*head.add(17)) as i32) << 8)) as i16;
    (*d).gain = if (gain as i32) != 0 {
        (std::f64::consts::LN_2 * ((6.488_141E-4_f32 * (gain as f32)) as f64)).exp() as f32
    } else {
        1f32
    };
    (*d).last_samples = 0;
    (*d).error = std::ptr::null();
    (*d).ready = true;
    if !format.is_null() {
        memset(format as *mut c_void, 0, size_of::<ahopus_format>());
        (*format).sample_rate = 48000;
        (*format).channels = channels;
        (*format).channel_mask = wav_mask[(channels - 1) as usize];
        (*format).pre_skip = ((*head.add(10)) as i32) | (((*head.add(11)) as i32) << 8);
        (*format).input_rate = (((((*head.add(12)) as u32) | (((*head.add(13)) as u32) << 8))
            | (((*head.add(14)) as u32) << 16))
            | (((*head.add(15)) as u32) << 24)) as i32;
        (*format).gain = gain as i32;
        (*format).mapping_family = family;
        (*format).streams = streams;
        (*format).coupled = coupled;
    }
    true
}

/* Every stream of one packet (data NULL: a lost one, `frame_size` long)
into pcm. Returns the samples per channel, or -1 when the packet is
damaged. */
unsafe fn decode_streams(
    d: *mut ahopus_decoder,
    mut data: *const u8,
    mut len: i32,
    pcm: *mut f32,
    mut frame_size: i32,
) -> i32 {
    let nc: i32 = (*d).channels;
    let lost: bool = std::ptr::eq(data, std::ptr::null_mut());
    if !lost {
        /* Every stream's framing must hold, all of the same length, before
        any is decoded (libopus checks the same). */
        if len < ((2 * (*d).nb_streams) - 1) {
            return -1;
        }
        let mut p: *const u8 = data;
        let mut frames: [*const u8; 48] = [std::ptr::null(); 48];
        let mut left: i32 = len;
        let mut size: [i32; 48] = [0; 48];
        let mut duration: i32 = 0;
        {
            let mut s: i32 = 0;
            while s < (*d).nb_streams {
                let mut used: i32 = 0;
                if left <= 0 {
                    return -1;
                }
                let count: i32 = parse_packet(
                    p,
                    left,
                    s != ((*d).nb_streams - 1),
                    (&raw mut frames) as *mut *const u8,
                    (&raw mut size) as *mut i32,
                    (&raw mut used),
                );
                if count < 0 {
                    return -1;
                }
                let n: i32 = count * samples_per_frame(*p);
                if (s > 0) && (n != duration) {
                    return -1;
                }
                duration = n;
                p = p.wrapping_offset(used as isize);
                left -= used;
                s += 1;
            }
        }
    }
    let mut got: i32 = 0;
    {
        let mut s: i32 = 0;
        while s < (*d).nb_streams {
            let st: *mut stream_decoder = (&raw mut (*(*d).streams.wrapping_offset(s as isize)));
            let mut used: i32 = 0;
            if (!lost) && (len <= 0) {
                return -1;
            }
            let n: i32 = decode_stream(
                st,
                data,
                len,
                (&raw mut (*d).buf) as *mut f32,
                frame_size,
                s != ((*d).nb_streams - 1),
                (&raw mut used),
            );
            if (n <= 0) || ((s > 0) && (n != got)) {
                return -1;
            }
            if !lost {
                data = data.wrapping_offset(used as isize);
                len -= used;
            }
            got = {
                let slot = &raw mut frame_size;
                *slot = n;
                *slot
            };

            /* To the output channels that take this stream's channels. */
            for c in 0..nc {
                let m: i32 = (*d).mapping[c as usize] as i32;
                let mut src: i32 = 0;
                if m == 255 {
                    continue;
                }
                if s < (*d).nb_coupled {
                    if (m >> 1) != s {
                        continue;
                    }
                    src = m & 1;
                } else {
                    if m != (((*d).nb_coupled * 2) + (s - (*d).nb_coupled)) {
                        continue;
                    }
                    src = 0;
                }
                for i in 0..n {
                    (*pcm.wrapping_offset(((i * nc) + c) as isize)) =
                        (*d).buf[((i * (*st).channels) + src) as usize] * (*d).gain;
                }
            }
            s += 1;
        }
    }
    for c in 0..nc {
        if ((*d).mapping[c as usize] as i32) == 255 {
            for i in 0..got {
                (*pcm.wrapping_offset(((i * nc) + c) as isize)) = 0f32;
            }
        }
    }
    got
}

/* The length a packet states in its first byte (and its frame count), or
0 when that says nothing that can be. */
unsafe fn packet_duration(data: *const u8, len: usize) -> i32 {
    let count: i32 = if (((*data) as i32) & 3) == 0 {
        1
    } else {
        if (((*data) as i32) & 3) < 3 {
            2
        } else {
            if len >= 2usize {
                ((*data.add(1)) as i32) & 63
            } else {
                0
            }
        }
    };
    let samples: i32 = count * samples_per_frame(*data);
    if samples <= 5760 {
        samples
    } else {
        0
    }
}

#[no_mangle]
pub unsafe extern "C" fn ahopus_decode_packet(
    d: *mut ahopus_decoder,
    data: *const u8,
    len: usize,
    pcm: *mut f32,
    samples: *mut i32,
) -> bool {
    (*samples) = 0;
    if !(*d).ready {
        return false;
    }
    let lost: bool = std::ptr::eq(data, std::ptr::null_mut()) || (len == 0usize);
    let mut n: i32 = if lost {
        -1
    } else {
        decode_streams(
            d,
            data,
            (if len > (2147483647usize) {
                2147483647usize
            } else {
                len
            }) as i32,
            pcm,
            5760,
        )
    };
    if n > 0 {
        (*d).last_samples = n;
        (*samples) = n;
        return true;
    }

    /* Lost, or damaged (libopus refuses such a packet): covered for the
    length it states, or that of the packet before. */
    let cover: i32 = if lost {
        if (*d).last_samples != 0 {
            (*d).last_samples
        } else {
            960
        }
    } else {
        packet_duration(data, len)
    };
    if cover > 0 {
        n = decode_streams(d, std::ptr::null(), 0, pcm, cover);
        if n > 0 {
            (*samples) = n;
        }
    }
    lost && (n > 0)
}
