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
/* What the parts of the Opus decoder share: the range decoder, the tables
and the state of the SILK and CELT layers. */

/* ---- the range decoder (RFC 6716 section 4.1) ----------------------------- */

#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahopus_range {
    pub buf: *const u8,
    pub storage: u32,
    /* bytes; the end may be cut back for redundancy */
    pub offs: u32,
    /* next byte read from the front */
    pub end_offs: u32,
    /* bytes read from the back, as raw bits */
    pub end_window: u32,
    /* raw bits not yet used */
    pub nend_bits: i32,
    pub nbits_total: i32,
    pub rng: u32,
    pub val: u32,
    pub ext: u32,
    pub rem: i32,
    pub error: i32,
}

/* Number of bits in x: 0 for 0, else 1 + floor(log2(x)). */
pub(crate) unsafe fn ahopus_ilog(mut x: u32) -> i32 {
    let mut n: i32 = 0;
    while x != 0 {
        n += 1;
        x >>= 1;
    }
    n
}

/* ---- CELT tables (ahopus_tables.c) ----------------------------------------- */

/* ---- SILK tables (ahopus_tables.c) ------------------------------------------ */

/* ---- SILK ------------------------------------------------------------------ */

/* 20 ms at 16 kHz */

/* 20 ms at 16 kHz */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahopus_resampler {
    pub s_iir: [i32; 6],
    pub s_fir: [i16; 8],
    pub delay_buf: [i16; 16],
    pub fs_in_khz: i32,
    pub input_delay: i32,
    pub batch_size: i32,
    pub inv_ratio_q16: i32,
    pub copy: bool,
}

/* same rate in and out */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahopus_silk_plc {
    pub pitch_l_q8: i32,
    pub ltp_coef_q14: [i16; 5],
    pub prev_lpc_q12: [i16; 16],
    pub last_frame_lost: i32,
    pub rand_seed: i32,
    pub rand_scale_q14: i16,
    pub conc_energy: i32,
    pub conc_energy_shift: i32,
    pub prev_ltp_scale_q14: i16,
    pub prev_gain_q16: [i32; 2],
    pub fs_khz: i32,
    pub nb_subfr: i32,
    pub subfr_length: i32,
}
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahopus_silk_cng {
    pub exc_buf_q14: [i32; 320],
    pub smth_nlsf_q15: [i16; 16],
    pub synth_state: [i32; 16],
    pub smth_gain_q16: i32,
    pub rand_seed: i32,
    pub fs_khz: i32,
}

/* What one frame's side information says. */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahopus_silk_indices {
    pub gains_indices: [i8; 4],
    pub ltp_index: [i8; 4],
    pub nlsf_indices: [i8; 17],
    pub lag_index: i16,
    pub contour_index: i8,
    pub signal_type: i8,
    pub quant_offset_type: i8,
    pub nlsf_interp_coef_q2: i8,
    pub per_index: i8,
    pub ltp_scale_index: i8,
    pub seed: i8,
}

/* One channel of the SILK decoder. */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahopus_silk_channel {
    pub prev_gain_q16: i32,
    pub exc_q14: [i32; 320],
    pub slpc_q14_buf: [i32; 16],
    pub out_buf: [i16; 640],
    pub lag_prev: i32,
    pub last_gain_index: i8,
    pub fs_khz: i32,
    pub fs_api_hz: i32,
    pub nb_subfr: i32,
    pub frame_length: i32,
    pub subfr_length: i32,
    pub ltp_mem_length: i32,
    pub lpc_order: i32,
    pub prev_nlsf_q15: [i16; 16],
    pub first_frame_after_reset: bool,
    pub pitch_lag_low_bits_icdf: *const u8,
    pub pitch_contour_icdf: *const u8,
    pub frames_decoded: i32,
    pub frames_per_packet: i32,
    pub ec_prev_signal_type: i32,
    pub ec_prev_lag_index: i16,
    pub vad_flags: [i32; 3],
    pub lbrr_flag: i32,
    pub lbrr_flags: [i32; 3],
    pub indices: ahopus_silk_indices,
    pub cng: ahopus_silk_cng,
    pub loss_count: i32,
    pub prev_signal_type: i32,
    pub plc: ahopus_silk_plc,
    pub resampler: ahopus_resampler,
}
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahopus_silk {
    pub ch: [ahopus_silk_channel; 2],
    pub pred_prev_q13: [i16; 2],
    pub s_mid: [i16; 2],
    pub s_side: [i16; 2],
    pub channels_api: i32,
    pub channels_internal: i32,
    pub prev_decode_only_middle: i32,
}

/* Decodes one SILK frame (10 or 20 ms) of a packet. internal_rate is 8000,
12000 or 16000; payload_ms the length of the Opus frame (10, 20, 40, 60).
lost: 0 to decode, 1 to cover a lost frame. Writes 48 kHz samples,
interleaved by channels_api, as 16-bit values. Returns the samples per
channel written, or -1 on bad settings. */

/* ---- CELT ------------------------------------------------------------------ */

/* history kept for the post-filter and loss cover */

/* What every CELT decoder shares and never changes: the window and the
transform's twiddles. */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahopus_celt_setup {
    pub window: [f32; 120],
    pub tw_re: [f32; 480],
    pub tw_im: [f32; 480],
    /* e^(+2 pi i k / 480) */
    pub trig_re: [[f32; 480]; 4],
    pub trig_im: [[f32; 480]; 4],
}

/* e^(2 pi i (k + 1/8) / N), N = 1920 >> shift */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahopus_celt {
    pub setup: *const ahopus_celt_setup,
    pub channels: i32,
    /* output channels: 1 or 2 */
    pub stream_channels: i32,
    /* channels the packet holds */
    pub start: i32,
    pub end: i32,
    /* bands coded */
    pub decode_mem: [[f32; 2168]; 2],
    pub old_band_e: [f32; 42],
    pub old_log_e: [f32; 42],
    pub old_log_e2: [f32; 42],
    pub background_log_e: [f32; 42],
    pub preemph_mem: [f32; 2],
    pub postfilter_period: i32,
    pub postfilter_period_old: i32,
    pub postfilter_tapset: i32,
    pub postfilter_tapset_old: i32,
    pub postfilter_gain: f32,
    pub postfilter_gain_old: f32,
    pub rng: u32,
    pub loss_count: i32,
    pub last_pitch_index: i32,
    pub skip_plc: i32,
    pub lpc: [[f32; 24]; 2],
}

/* Decodes frame_size samples (120 << LM) to pcm, interleaved by the output
channels. data/len NULL/0 (or len <= 1) covers a lost frame. rd may be
NULL: a decoder of its own is made over data. Returns false on a damaged
frame (pcm then holds what could be made of it). */

/* The state of the range decoder after the last packet (for each stream,
that of its last frame, the streams combined by exclusive or), as RFC
6716's test vectors record it. For the tests. */
