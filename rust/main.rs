use ahcodecs::{decode, encode, Mode, Reader, Settings};
use std::env;
use std::ffi::OsString;
use std::fs::{self, File};
use std::io::{self, BufWriter};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

const USAGE: &str = "usage: ahmp3 decode <in> <out.wav> [--raw-float]
       ahmp3 encode <in> <out.mp3> [--bitrate 128] [--vbr 1..10] [--stereo | --mono] [--rate 44100]
Input may be MPEG audio, WAV, FLAC, AAC, M4A or Ogg (Vorbis, FLAC or Opus).";

enum Command {
    Decode(bool),
    Encode(Settings),
}

fn parse(command: &str, flags: &[OsString]) -> Option<Command> {
    if command == "decode" {
        return match flags {
            [] => Some(Command::Decode(false)),
            [one] if one == "--raw-float" => Some(Command::Decode(true)),
            _ => None,
        };
    }
    if command != "encode" {
        return None;
    }
    let mut settings = Settings::default();
    let mut flags = flags.iter();
    while let Some(flag) = flags.next() {
        let mut number = || flags.next()?.to_str()?.parse::<i32>().ok();
        match flag.to_str()? {
            "--bitrate" => settings.bitrate = Some(number()?),
            "--vbr" => settings.quality = Some(number()?),
            "--rate" => settings.rate = Some(number()?),
            "--mono" => settings.mode = Mode::Mono,
            "--stereo" => settings.mode = Mode::Stereo,
            _ => return None,
        }
    }
    Some(Command::Encode(settings))
}

// Keep the previous destination intact until all writes and header updates succeed.
struct Pending(Option<PathBuf>);
impl Drop for Pending {
    fn drop(&mut self) {
        if let Some(path) = &self.0 {
            let _ = fs::remove_file(path);
        }
    }
}

fn convert(command: Command, input: &Path, output: &Path) -> io::Result<()> {
    let mut reader = Reader::open(File::open(input)?)?;
    let info = *reader.info();
    if info.half_rate {
        let extra = if info.parametric_stereo {
            ", mono with parametric stereo omitted"
        } else {
            ""
        };
        eprintln!(
            "{}: decoding the AAC core of HE-AAC at half the sample rate{extra}",
            input.display()
        );
    }
    if output.exists() && fs::canonicalize(input)? == fs::canonicalize(output)? {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "choose a different output file",
        ));
    }

    let path = output.with_file_name(format!(".ahmp3-{}.tmp", std::process::id()));
    let file = File::create_new(&path)?;
    let mut pending = Pending(Some(path.clone()));
    let writer = BufWriter::new(file);
    let frames = match command {
        Command::Decode(raw) => Some(decode(&mut reader, writer, raw)?),
        Command::Encode(settings) => {
            encode(&mut reader, writer, settings)?;
            None
        }
    };
    fs::rename(path, output)?;
    pending.0 = None;
    if let Some(frames) = frames {
        let plural = if info.channels == 1 { "" } else { "s" };
        println!(
            "{}: {} Hz, {} channel{plural}, {:.2} seconds",
            input.display(),
            info.sample_rate,
            info.channels,
            frames as f64 / info.sample_rate as f64
        );
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<_> = env::args_os().skip(1).collect();
    let command = match args.as_slice() {
        [cmd, _, _, flags @ ..] => cmd.to_str().and_then(|c| parse(c, flags)),
        _ => None,
    };
    let Some(command) = command else {
        eprintln!("{USAGE}");
        return ExitCode::from(2);
    };
    match convert(command, Path::new(&args[1]), Path::new(&args[2])) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{}: {e}", args[1].to_string_lossy());
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn options() {
        assert!(matches!(
            parse("decode", &["--raw-float".into()]),
            Some(Command::Decode(true))
        ));
        let args = [
            "--vbr",
            "7",
            "--mono",
            "--rate",
            "32000",
            "--bitrate",
            "192",
        ]
        .map(OsString::from);
        assert!(matches!(
            parse("encode", &args),
            Some(Command::Encode(Settings {
                quality: Some(7),
                rate: Some(32000),
                bitrate: Some(192),
                mode: Mode::Mono
            }))
        ));
        assert!(parse("encode", &["--rate".into()]).is_none());
        assert!(parse("encode", &["--vbr".into(), "bad".into()]).is_none());
    }

    #[test]
    fn conversion_preserves_destination_on_error() {
        let dir = env::temp_dir().join(format!("ahmp3-test-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let input = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/he_aac.aac");
        let out = dir.join("audio.mp3");
        fs::write(&out, b"previous").unwrap();
        let invalid = Settings {
            rate: Some(999),
            ..Settings::default()
        };
        assert!(convert(Command::Encode(invalid), &input, &out).is_err());
        assert_eq!(fs::read(&out).unwrap(), b"previous");
        convert(Command::Encode(Settings::default()), &input, &out).unwrap();
        let wav = dir.join("decoded.wav");
        convert(Command::Decode(false), &out, &wav).unwrap();
        assert!(fs::read(&wav).unwrap().starts_with(b"RIFF"));
        assert!(convert(Command::Decode(false), &out, &out).is_err());
        fs::remove_file(out).unwrap();
        fs::remove_file(wav).unwrap();
        fs::remove_dir(dir).unwrap();
    }
}
