use super::ahmix;

#[no_mangle]
pub extern "C" fn ahmix_default_layout(channels: i32) -> u32 {
    // WAV channel masks in FLAC channel order.
    [0, 4, 3, 7, 0x33, 0x37, 0x3f, 0x70f, 0x63f]
        .get(channels as usize)
        .copied()
        .unwrap_or(0)
}

impl ahmix {
    pub fn new(channels: i32, mut layout: u32) -> Option<Self> {
        if !(1..=8).contains(&channels) {
            return None;
        }
        let mut mix = Self {
            channels,
            left: [0.0; 8],
            right: [0.0; 8],
        };
        if channels <= 2 {
            mix.left[0] = 1.0;
            mix.right[channels as usize - 1] = 1.0;
            return Some(mix);
        }
        if layout.count_ones() != channels as u32 {
            layout = ahmix_default_layout(channels)
        }
        const SIDE: f32 = std::f32::consts::FRAC_1_SQRT_2;
        for ch in 0..channels as usize {
            let speaker = 1u32 << layout.trailing_zeros();
            layout &= layout - 1;
            (mix.left[ch], mix.right[ch]) = match speaker {
                1 | 64 => (1.0, 0.0),
                2 | 128 => (0.0, 1.0),
                4 => (SIDE, SIDE),
                8 => (0.0, 0.0),
                16 | 512 => (SIDE, 0.0),
                32 | 1024 => (0.0, SIDE),
                _ => (0.5, 0.5),
            };
        }
        let peak = mix.left.iter().sum::<f32>().max(mix.right.iter().sum());
        if peak > 1.0 {
            for weight in mix.left.iter_mut().chain(&mut mix.right) {
                *weight /= peak
            }
        }
        Some(mix)
    }

    fn stereo(&self, frame: &[f32]) -> [f32; 2] {
        let mut out = [0.0; 2];
        for (ch, &v) in frame.iter().enumerate() {
            out[0] += v * self.left[ch];
            out[1] += v * self.right[ch];
        }
        out
    }

    pub(crate) fn downmix(&self, pcm: &mut [f32]) {
        let channels = self.channels as usize;
        assert!((3..=8).contains(&channels));
        for i in 0..pcm.len() / channels {
            let pair = self.stereo(&pcm[i * channels..(i + 1) * channels]);
            pcm[2 * i..2 * i + 2].copy_from_slice(&pair);
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ahmix_init(m: *mut ahmix, channels: i32, layout: u32) -> bool {
    let mix = ahmix::new(channels, layout);
    m.write(mix.unwrap_or_else(|| std::mem::zeroed()));
    mix.is_some()
}

#[no_mangle]
pub unsafe extern "C" fn ahmix_to_stereo(
    m: *const ahmix,
    input: *const f32,
    frames: usize,
    out: *mut f32,
) {
    if frames == 0 {
        return;
    }
    let mix = &*m;
    match mix.channels {
        1 => {
            // Work backwards to allow in-place expansion.
            for i in (0..frames).rev() {
                let v = input.add(i).read();
                out.add(2 * i).cast::<[f32; 2]>().write([v, v]);
            }
        }
        2 => std::ptr::copy(input, out, 2 * frames),
        3..=8 => {
            let channels = mix.channels as usize;
            for i in 0..frames {
                let frame = std::slice::from_raw_parts(input.add(i * channels), channels);
                let pair = mix.stereo(frame);
                out.add(2 * i).cast::<[f32; 2]>().write(pair);
            }
        }
        _ => (),
    }
}
