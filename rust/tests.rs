use super::*;
use std::io::Cursor;

fn wav(frames: usize, channels: u16, rate: u32) -> Vec<u8> {
    let size = frames * channels as usize * 2;
    let mut bytes = Vec::from(*b"RIFF");
    bytes.extend((size as u32 + 36).to_le_bytes());
    bytes.extend(b"WAVEfmt \x10\0\0\0\x01\0");
    bytes.extend(channels.to_le_bytes());
    bytes.extend(rate.to_le_bytes());
    bytes.extend((rate * channels as u32 * 2).to_le_bytes());
    bytes.extend((channels * 2).to_le_bytes());
    bytes.extend(b"\x10\0data");
    bytes.extend((size as u32).to_le_bytes());
    for i in 0..frames {
        let v = ((i as f32 * 0.1).sin() * 14000.0) as i16;
        for _ in 0..channels {
            bytes.extend(v.to_le_bytes())
        }
    }
    bytes
}

#[test]
fn wav_seek_and_raw_output() {
    let bytes = wav(8643, 2, 44100);
    let mut reader = Reader::open(Cursor::new(&bytes)).unwrap();
    assert_eq!(reader.info().samples, 8643);
    assert!(reader.read(&mut [0.0]).is_err());
    let mut out = Cursor::new(Vec::new());
    assert_eq!(decode(&mut reader, &mut out, false).unwrap(), 8643);
    assert_eq!(out.into_inner(), bytes);
    assert!(reader.seek(8642).unwrap());
    let mut raw = Cursor::new(Vec::new());
    assert_eq!(decode(&mut reader, &mut raw, true).unwrap(), 1);
    let expected =
        i16::from_le_bytes(bytes[bytes.len() - 2..].try_into().unwrap()) as f32 / 32768.0;
    assert_eq!(raw.into_inner(), expected.to_le_bytes().repeat(2));
}

#[test]
fn mp3_gapless_and_resampling() {
    for (channels, rate, settings, expected_channels, expected_rate) in [
        (2, 44100, Settings::default(), 2, 44100),
        (
            6,
            96000,
            Settings {
                mode: Mode::Mono,
                quality: Some(7),
                ..Settings::default()
            },
            1,
            48000,
        ),
        (
            1,
            22050,
            Settings {
                rate: Some(44100),
                mode: Mode::Stereo,
                ..Settings::default()
            },
            1,
            44100,
        ),
    ] {
        let mut reader = Reader::open(Cursor::new(wav(13333, channels, rate))).unwrap();
        let mut out = Cursor::new(Vec::new());
        encode(&mut reader, &mut out, settings).unwrap();
        let mut mp3 = Reader::open(out).unwrap();
        assert_eq!(mp3.info().channels, expected_channels);
        assert_eq!(mp3.info().sample_rate, expected_rate);
        let mut pcm = Cursor::new(Vec::new());
        let count = decode(&mut mp3, &mut pcm, true).unwrap();
        assert_eq!(count, (13333 * expected_rate as u64).div_ceil(rate as u64));
        assert!(pcm
            .into_inner()
            .as_chunks::<4>()
            .0
            .iter()
            .any(|s| f32::from_le_bytes(*s).abs() > 0.05));
    }
}

#[test]
fn rejects_bad_input_and_settings() {
    assert!(Reader::open(Cursor::new(b"not audio")).is_err());
    let mut reader = Reader::open(Cursor::new(wav(40, 1, 48000))).unwrap();
    for settings in [
        Settings {
            rate: Some(12345),
            ..Settings::default()
        },
        Settings {
            quality: Some(11),
            ..Settings::default()
        },
    ] {
        let mut out = Cursor::new(Vec::new());
        assert!(encode(&mut reader, &mut out, settings).is_err());
        assert!(out.into_inner().is_empty());
    }
}

#[test]
fn detects_he_aac() {
    for bytes in [
        include_bytes!("../tests/fixtures/he_aac.aac").as_slice(),
        include_bytes!("../tests/fixtures/he_aac.m4a").as_slice(),
    ] {
        let mut reader = Reader::open(Cursor::new(bytes)).unwrap();
        assert!(reader.info().half_rate);
        assert!(reader.read(&mut [0.0; 2048]).unwrap() > 0);
    }
}

#[test]
fn sequential_opus_with_short_reads() {
    // One packet per Ogg page, including a 20 ms Opus silence packet.
    fn page(index: u32, flags: u8, end: u64, payload: &[u8]) -> Vec<u8> {
        let mut page = Vec::from(*b"OggS");
        page.extend([0, flags]);
        page.extend(end.to_le_bytes());
        page.extend(42u32.to_le_bytes());
        page.extend(index.to_le_bytes());
        page.extend([0, 0, 0, 0, 1, payload.len() as u8]);
        page.extend(payload);
        let mut crc = 0u32;
        for &byte in &page {
            crc ^= u32::from(byte) << 24;
            for _ in 0..8 {
                crc = (crc << 1) ^ if crc >> 31 == 1 { 0x04c11db7 } else { 0 };
            }
        }
        page[22..26].copy_from_slice(&crc.to_le_bytes());
        page
    }
    struct Short<'a>(&'a [u8]);
    impl Read for Short<'_> {
        fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
            let n = bytes.len().min(3);
            self.0.read(&mut bytes[..n])
        }
    }
    let mut data = page(0, 2, 0, b"OpusHead\x01\x01\0\0\x80\xbb\0\0\0\0\0");
    data.extend(page(
        1,
        0,
        0,
        b"OpusTags\0\0\0\0\x01\0\0\0\x07\0\0\0TITLE=A",
    ));
    data.extend(page(2, 4, 960, &[0xf8, 0xff, 0xfe]));
    let mut stream = Reader::stream(Short(&data)).unwrap();
    assert_eq!(stream.info().kind, AHREADER_OPUS);
    assert_eq!(stream.comment(0), Some(b"TITLE=A".as_slice()));
    assert!(!stream.seek(10).unwrap());
    let mut pcm = [0.0; 1024];
    assert_eq!(stream.read(&mut pcm).unwrap(), 960);
    assert_eq!(stream.read(&mut pcm).unwrap(), 0);
}
