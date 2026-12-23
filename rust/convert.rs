use crate::{raw::*, Reader};
use std::io::{self, Read, Seek, SeekFrom, Write};
use std::ptr::NonNull;

const BLOCK: usize = 4096;
const BOUND: usize = encode_bound(BLOCK).unwrap();

#[derive(Clone, Copy, Debug, Default)]
pub enum Mode {
    #[default]
    JointStereo,
    Stereo,
    Mono,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Settings {
    /// Default is 128 kbps for CBR, uncapped for VBR.
    pub bitrate: Option<i32>,
    /// 1 through 10, or None for constant bitrate.
    pub quality: Option<i32>,
    pub rate: Option<i32>,
    pub mode: Mode,
}

fn invalid(reason: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidInput, reason)
}

fn wav_header(rate: u32, channels: u16, width: u16, size: u32) -> [u8; 44] {
    let mut h = [0; 44];
    let stride = channels * width;
    h[..4].copy_from_slice(b"RIFF");
    h[4..8].copy_from_slice(&(size + 36).to_le_bytes());
    h[8..16].copy_from_slice(b"WAVEfmt ");
    h[16..20].copy_from_slice(&16u32.to_le_bytes());
    h[20..22].copy_from_slice(&1u16.to_le_bytes());
    h[22..24].copy_from_slice(&channels.to_le_bytes());
    h[24..28].copy_from_slice(&rate.to_le_bytes());
    h[28..32].copy_from_slice(&(rate * u32::from(stride)).to_le_bytes());
    h[32..34].copy_from_slice(&stride.to_le_bytes());
    h[34..36].copy_from_slice(&(width * 8).to_le_bytes());
    h[36..40].copy_from_slice(b"data");
    h[40..].copy_from_slice(&size.to_le_bytes());
    h
}

/// Write PCM WAV or little-endian raw floats. Returns the frames written.
pub fn decode<R: Read, W: Write + Seek>(
    reader: &mut Reader<R>,
    mut output: W,
    raw_float: bool,
) -> io::Result<u64> {
    let info = *reader.info();
    let channels = info.channels as usize;
    let width = ((info.bits.clamp(16, 32) + 7) / 8) as u16;
    let mut samples = vec![0.0; BLOCK * channels];
    let mut bytes = Vec::with_capacity(samples.len() * 4);
    let mut frames = 0u64;
    let start = output.stream_position()?;
    if !raw_float {
        output.write_all(&[0; 44])?
    }
    loop {
        let n = reader.read(&mut samples)?;
        if n == 0 {
            break;
        }
        frames += n as u64;
        if !raw_float && frames > u64::from(u32::MAX - 36) / (channels as u64 * u64::from(width)) {
            return Err(invalid("audio exceeds the WAV size limit"));
        }
        bytes.clear();
        for &v in &samples[..n * channels] {
            if raw_float {
                bytes.extend(v.to_le_bytes());
            } else if width == 2 {
                bytes.extend(((v * 32768.0).round() as i16).to_le_bytes());
            } else {
                let scaled = (v as f64 * if width == 3 { 8388608.0 } else { 2147483648.0 }) as i32;
                bytes.extend_from_slice(&scaled.to_le_bytes()[..width as usize]);
            }
        }
        output.write_all(&bytes)?;
    }
    if frames == 0 {
        return Err(invalid("the file holds no sound"));
    }
    if !raw_float {
        let end = output.stream_position()?;
        let size = (frames * channels as u64 * u64::from(width)) as u32;
        output.seek(SeekFrom::Start(start))?;
        output.write_all(&wav_header(
            info.sample_rate as u32,
            channels as u16,
            width,
            size,
        ))?;
        output.seek(SeekFrom::Start(end))?;
    }
    output.flush()?;
    Ok(frames)
}

struct Encoder(NonNull<ahmp3_encoder>);
impl Drop for Encoder {
    fn drop(&mut self) {
        unsafe { ahmp3_encoder_free(self.0.as_ptr()) }
    }
}
struct Resampler(NonNull<ahresample>);
impl Drop for Resampler {
    fn drop(&mut self) {
        unsafe { ahresample_free(self.0.as_ptr()) }
    }
}

/// Encode the remaining frames, replacing the initial Xing/Info frame at EOF.
/// At most BLOCK frames are passed to the encoder per call.
pub fn encode<R: Read, W: Write + Seek>(
    reader: &mut Reader<R>,
    mut output: W,
    settings: Settings,
) -> io::Result<()> {
    let info = *reader.info();
    let input_channels = info.channels as usize;
    let channels = input_channels.min(2);
    let rate = settings.rate.unwrap_or_else(|| {
        [8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000]
            .into_iter()
            .find(|&r| r >= info.sample_rate)
            .unwrap_or(48000)
    });
    if settings.quality.is_some_and(|q| !(1..=10).contains(&q)) {
        return Err(invalid("VBR quality must be 1 through 10"));
    }
    let config = ahmp3_encoder_config {
        sample_rate: rate,
        channels: channels as i32,
        bitrate_kbps: settings
            .bitrate
            .unwrap_or(if settings.quality.is_some() { 0 } else { 128 }),
        mode: match settings.mode {
            Mode::JointStereo => AHMP3_JOINT_STEREO,
            Mode::Stereo => AHMP3_STEREO,
            Mode::Mono => AHMP3_MONO,
        },
        vbr_quality: settings.quality.unwrap_or(0),
    };
    let encoder = Encoder(
        NonNull::new(unsafe { ahmp3_encoder_new(&config) })
            .ok_or_else(|| invalid("unsupported MP3 rate or bitrate"))?,
    );
    let resampler = Resampler(
        NonNull::new(unsafe { ahresample_new(info.sample_rate, rate, channels as i32) })
            .ok_or_else(|| invalid("cannot convert sample rate"))?,
    );
    let mix = ahmix::new(info.channels, info.channel_mask)
        .ok_or_else(|| invalid("invalid channel count"))?;
    let mut pcm = vec![0.0; BLOCK * input_channels];
    let mut converted = vec![0.0; BLOCK * channels];
    let mut bytes = vec![0; BOUND];
    let start = output.stream_position()?;
    let e = encoder.0.as_ptr();
    let r = resampler.0.as_ptr();
    let header = unsafe { ahmp3_encoder_info_frame(e, bytes.as_mut_ptr(), BOUND) };
    output.write_all(&bytes[..header])?;
    let mut have_audio = false;
    loop {
        let frames = reader.read(&mut pcm)?;
        if frames == 0 && !have_audio {
            return Err(invalid("the file holds no sound"));
        }
        have_audio = true;
        if input_channels > 2 {
            mix.downmix(&mut pcm[..frames * input_channels]);
        }
        let mut pos = 0;
        loop {
            let made = if frames == 0 {
                unsafe { ahresample_flush(r, converted.as_mut_ptr(), BLOCK) }
            } else {
                let mut used = 0;
                let made = unsafe {
                    ahresample_process(
                        r,
                        pcm[pos * channels..].as_ptr(),
                        frames - pos,
                        &mut used,
                        converted.as_mut_ptr(),
                        BLOCK,
                    )
                };
                if made == 0 && used == 0 {
                    return Err(io::Error::other("resampler stalled"));
                }
                pos += used;
                made
            };
            if made != 0 {
                let n =
                    unsafe { ahmp3_encode(e, converted.as_ptr(), made, bytes.as_mut_ptr(), BOUND) };
                output.write_all(&bytes[..n])?;
            }
            if (frames == 0 && made == 0) || (frames != 0 && pos == frames) {
                break;
            }
        }
        if frames == 0 {
            break;
        }
    }
    let n = unsafe { ahmp3_encoder_flush(e, bytes.as_mut_ptr(), BOUND) };
    output.write_all(&bytes[..n])?;
    let end = output.stream_position()?;
    output.seek(SeekFrom::Start(start))?;
    let n = unsafe { ahmp3_encoder_info_frame(e, bytes.as_mut_ptr(), BOUND) };
    output.write_all(&bytes[..n])?;
    output.seek(SeekFrom::Start(end))?;
    output.flush()
}
