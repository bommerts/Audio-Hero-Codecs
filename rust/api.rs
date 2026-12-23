//! Public constants, callbacks and C-compatible value types.
//! The API contracts for raw pointers and buffer lengths are in include/.
use std::ffi::c_void;

pub type ahmp3_mode = i32;
pub type ahreader_kind = i32;
pub type ahm4a_codec = i32;
pub type ahogg_codec = i32;

pub const fn encode_bound(frames: usize) -> Option<usize> {
    (frames / 576 + 8).checked_mul(1441)
}

// ahaac.h
pub const AHAAC_MAX_SAMPLES: usize = 1024;
pub const AHAAC_MAX_CHANNELS: usize = 2;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahaac_frame {
    pub sample_rate: i32,
    /* Hz */
    pub channels: i32,
    /* 1 or 2 */
    pub samples: i32,
    /* per channel: 1024, or 0 when the frame gave no sound */
    pub frame_bytes: i32,
    /* the whole ADTS frame, or the packet */
    pub sbr: bool,
    /* the stream carries HE-AAC data that is not decoded */
    pub ps: bool,
}

// ahalac.h
pub const AHALAC_MAX_CHANNELS: usize = 8;
pub const AHALAC_MAX_FRAME: usize = 65536;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahalac_format {
    pub sample_rate: i32,
    /* Hz */
    pub channels: i32,
    /* 1 to AHALAC_MAX_CHANNELS */
    pub bits: i32,
    /* per sample: 16, 20, 24 or 32 */
    pub frame_samples: i32,
    /* per channel in a full packet; the last packet
    of a file may hold fewer */
    pub channel_mask: u32,
}

// ahflac.h
pub const AHFLAC_MAX_CHANNELS: usize = 8;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahflac_format {
    pub sample_rate: i32,
    /* Hz; 0 until the file's header has been read */
    pub channels: i32,
    /* 1 to AHFLAC_MAX_CHANNELS */
    pub bits: i32,
    /* per sample: 4 to 32 */
    pub max_block: i32,
    /* most samples per channel one frame holds */
    pub max_frame_bytes: i32,
    /* most bytes one frame takes: hand ahflac_decode at
    least this much at a time, or all that is left */
    pub samples: u64,
}

// ahm4a.h
pub type ahm4a_read_fn =
    Option<unsafe extern "C" fn(*mut c_void, u64, *mut c_void, usize) -> usize>;
pub const AHM4A_AAC: i32 = 0;
pub const AHM4A_ALAC: i32 = 1;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahm4a_info {
    pub sample_rate: i32,
    /* Hz, as the track states it */
    pub channels: i32,
    pub packets: u64,
    /* in the track; packet_samples each */
    pub max_packet_bytes: i32,
    /* the biggest of them */
    pub config: *const u8,
    /* for AAC the AudioSpecificConfig, for
    ahaac_decoder_configure; for ALAC the 24-byte
    ALACSpecificConfig, for ahalac_decoder_configure */
    pub config_bytes: usize,
    /* For gapless playback: the decoded sound starts with `delay` samples
    that are not part of the music (the encoder's run-in), and `samples`
    are to be played after them (0 when the file does not say). Taken
    from the file's edit list, or else from an iTunes gapless tag. Both
    count in the track's own time units, `timescale` to the second:
    normally its sample rate, but not always (an HE-AAC track decodes
    at half the rate it counts in). */
    pub delay: u32,
    pub samples: u64,
    pub timescale: u32,
    pub codec: i32,
    pub packet_samples: u32,
}

// ahmix.h
pub const AHMIX_MAX_CHANNELS: usize = 8;
pub const AHMIX_FRONT_LEFT: u32 = 0x1;
pub const AHMIX_FRONT_RIGHT: u32 = 0x2;
pub const AHMIX_FRONT_CENTER: u32 = 0x4;
pub const AHMIX_LFE: u32 = 0x8;
pub const AHMIX_BACK_LEFT: u32 = 0x10;
pub const AHMIX_BACK_RIGHT: u32 = 0x20;
pub const AHMIX_FRONT_LEFT_OF_CENTER: u32 = 0x40;
pub const AHMIX_FRONT_RIGHT_OF_CENTER: u32 = 0x80;
pub const AHMIX_BACK_CENTER: u32 = 0x100;
pub const AHMIX_SIDE_LEFT: u32 = 0x200;
pub const AHMIX_SIDE_RIGHT: u32 = 0x400;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmix {
    pub channels: i32,
    pub left: [f32; 8],
    /* how much of each channel goes to the left */
    pub right: [f32; 8],
}

// ahmp3.h
pub const AHMP3_MAX_SAMPLES: usize = 1152;
pub const AHMP3_DECODER_DELAY: usize = 529;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_frame {
    pub version: i32,
    /* 1 = MPEG-1, 2 = MPEG-2, 25 = MPEG-2.5 */
    pub layer: i32,
    /* 1, 2 or 3 (3 is MP3) */
    pub sample_rate: i32,
    /* Hz */
    pub channels: i32,
    /* 1 or 2 */
    pub bitrate_kbps: i32,
    /* a free-format frame: worked out from its size by
    ahmp3_decode; 0 from ahmp3_parse_header */
    pub frame_bytes: i32,
    /* the whole frame, header included (free format: as
    for bitrate_kbps) */
    pub samples: i32,
    /* per channel: 1152, 576 (MPEG-2 Layer III) or 384 (Layer I) */
    pub crc_error: bool,
}
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_info {
    pub present: bool,
    pub frames: u32,
    /* audio frames in the file, 0 when not given */
    pub bytes: u32,
    /* audio bytes in the file, 0 when not given */
    pub encoder_delay: i32,
    /* samples the encoder added at the start, -1 when not given */
    pub encoder_padding: i32,
}
pub const AHMP3_JOINT_STEREO: i32 = 0;
pub const AHMP3_STEREO: i32 = 1;
pub const AHMP3_MONO: i32 = 2;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahmp3_encoder_config {
    pub sample_rate: i32,
    /* 32000, 44100, 48000; 16000, 22050, 24000; 8000, 11025, 12000 */
    pub channels: i32,
    /* channels in the input: 1 or 2 */
    pub bitrate_kbps: i32,
    /* constant bit rate, one the sample rate allows */
    pub mode: i32,
    pub vbr_quality: i32,
}

// ahogg.h
pub type ahogg_read_fn =
    Option<unsafe extern "C" fn(*mut c_void, u64, *mut c_void, usize) -> usize>;
pub const AHOGG_VORBIS: i32 = 0;
pub const AHOGG_FLAC: i32 = 1;
pub const AHOGG_OPUS: i32 = 2;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahogg_info {
    pub codec: i32,
    pub serial: u32,
    /* the stream's number in the file */
    pub headers: i32,
    /* header packets at the start of the stream: 3 for
    Vorbis, 2 for Opus; for FLAC the first packet
    and one per block of information after it */
    pub last_granule: i64,
    /* the granule position of the stream's last page
    that has one: where its sound ends, in samples
    per channel from the stream's start (Vorbis and
    FLAC count so; Opus counts at 48 kHz, its
    pre-skip included); -1 when no page has one */
    pub stream: i32,
    /* which stream of a chain this is, 0 for the first:
    streams of other kinds are not counted */
    pub streams: i32,
}

// ahopus.h
pub const AHOPUS_MAX_CHANNELS: usize = 8;
pub const AHOPUS_MAX_SAMPLES: usize = 5760;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahopus_format {
    pub sample_rate: i32,
    /* always 48000 */
    pub channels: i32,
    /* 1 to 8 */
    pub channel_mask: u32,
    /* WAVE_FORMAT_EXTENSIBLE speaker bits, in output order */
    pub pre_skip: i32,
    /* samples at the start to drop */
    pub input_rate: i32,
    /* the rate the encoder was fed, for information only; 0 if not stated */
    pub gain: i32,
    /* the header's output gain in 1/256 dB; the decoder applies it */
    pub mapping_family: i32,
    /* 0 or 1 */
    pub streams: i32,
    pub coupled: i32,
}

// ahreader.h
pub const AHREADER_MAX_CHANNELS: usize = 8;
pub type ahreader_read_fn =
    Option<unsafe extern "C" fn(*mut c_void, u64, *mut c_void, usize) -> usize>;
pub const AHREADER_MP3: i32 = 1;
pub const AHREADER_MP2: i32 = 2;
pub const AHREADER_MP1: i32 = 3;
pub const AHREADER_FLAC: i32 = 4;
pub const AHREADER_AAC: i32 = 5;
pub const AHREADER_M4A: i32 = 6;
pub const AHREADER_WAV: i32 = 7;
pub const AHREADER_ALAC: i32 = 8;
pub const AHREADER_VORBIS: i32 = 9;
pub const AHREADER_OGG_FLAC: i32 = 10;
pub const AHREADER_OPUS: i32 = 11;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahreader_info {
    pub kind: i32,
    pub name: *const std::ffi::c_char,
    /* "MP3", "FLAC" ... */
    pub sample_rate: i32,
    /* Hz, of the sound ahreader_read gives */
    pub channels: i32,
    /* 1 to 8 */
    pub channel_mask: u32,
    /* which speaker each channel is for, as ahmix.h
    numbers them; 0 when the file does not say */
    pub bits: i32,
    /* per sample of a FLAC (native or in Ogg), ALAC or
    whole-number WAV file, else 0 */
    pub samples: u64,
    /* per channel in the file; 0 when it cannot be told */
    pub samples_exact: bool,
    /* false: samples is worked out from the file's
    size and bit rate (an MP3 file without a
    length header) and may be a little off */
    pub half_rate: bool,
    /* an HE-AAC file, played as the plain AAC inside
    it: half the sample rate, no top treble. A
    caller that wants the whole sound hands such
    a file to the system's decoder. */
    pub parametric_stereo: bool,
    /* an HE-AAC v2 file that says it uses
    parametric stereo: it plays here in mono. An
    ADTS file cannot say so; one with half_rate
    set and one channel may use it too. */
    pub stream: i32,
}

// ahresample.h
pub const AHRESAMPLE_MAX_CHANNELS: usize = 8;
pub const AHRESAMPLE_MIN_RATE: usize = 1000;
pub const AHRESAMPLE_MAX_RATE: usize = 768000;

// ahvorbis.h
pub const AHVORBIS_MAX_CHANNELS: usize = 8;
pub const AHVORBIS_MAX_SAMPLES: usize = 4096;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahvorbis_format {
    pub sample_rate: i32,
    /* Hz */
    pub channels: i32,
    /* 1 to AHVORBIS_MAX_CHANNELS */
    pub channel_mask: u32,
    /* the speakers, as a WAV file's channel mask
    numbers them (and ahmix.h); the channels come
    out in that order */
    pub block_short: i32,
    /* the two transform sizes the stream uses: */
    pub block_long: i32,
    /* 64 to 8192 samples */
    pub bitrate: i32,
}

// ahwav.h
pub const AHWAV_MAX_CHANNELS: usize = 8;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahwav_format {
    pub sample_rate: i32,
    /* Hz; 0 until the header has been read */
    pub channels: i32,
    /* 1 to AHWAV_MAX_CHANNELS */
    pub bits: i32,
    /* per sample as stored: 8, 16, 24, 32 or 64 */
    pub is_float: bool,
    pub samples: u64,
    /* per channel in the file; 0 when the file does not say */
    pub channel_mask: u32,
}
