//! Audio Hero Codecs. The reader accepts seekable files and in-memory cursors.
//! Conversion streams blocks through the codecs without loading the whole file.
mod convert;
mod memory;
#[path = "mod.rs"]
pub mod raw;
pub use convert::{decode, encode, Mode, Settings};

use raw::*;
use std::ffi::{c_void, CStr};
use std::io::{self, Read, Seek, SeekFrom};
use std::ptr::{self, NonNull};

struct Source<R> {
    input: R,
    seek: Option<fn(&mut R, u64) -> io::Result<u64>>,
    error: Option<io::Error>,
}

// The reader owns this callback's context until close. It never calls it
// concurrently. Initialize the buffer before handing it to arbitrary Read code.
unsafe extern "C" fn read_at<R: Read>(
    user: *mut c_void,
    offset: u64,
    buffer: *mut c_void,
    len: usize,
) -> usize {
    let source = &mut *user.cast::<Source<R>>();
    if len == 0 || source.error.is_some() {
        return 0;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        if let Some(seek) = source.seek {
            seek(&mut source.input, offset)?;
        }
        ptr::write_bytes(buffer.cast::<u8>(), 0, len);
        let bytes = std::slice::from_raw_parts_mut(buffer.cast::<u8>(), len);
        let mut total = 0;
        while total < len {
            match source.input.read(&mut bytes[total..]) {
                Ok(0) => break,
                Ok(n) if n <= len - total => {
                    total += n;
                    if source.seek.is_none() {
                        break;
                    }
                }
                Ok(_) => return Err(io::Error::other("invalid read count")),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e),
            }
        }
        Ok(total)
    }));
    source.error = Some(match result {
        Ok(Ok(n)) => return n,
        Ok(Err(e)) => e,
        Err(_) => io::Error::other("input reader panicked"),
    });
    0
}

/// Decodes one audio file, trimming encoder delay and padding when available.
/// Chained Ogg stops at a change of sample rate, channels or bit depth.
pub struct Reader<R> {
    handle: NonNull<ahreader>,
    source: NonNull<Source<R>>,
}

impl<R: Read + Seek> Reader<R> {
    pub fn open(mut input: R) -> io::Result<Self> {
        let len = input.seek(SeekFrom::End(0))?;
        Self::from_source(
            Source {
                input,
                seek: Some(|r, offset| r.seek(SeekFrom::Start(offset))),
                error: None,
            },
            Some(len),
        )
    }
}

impl<R: Read> Reader<R> {
    /// Read sequential Ogg audio from a source such as an internet radio
    /// stream. Short reads are supported. Seeking always returns false.
    pub fn stream(input: R) -> io::Result<Self> {
        Self::from_source(
            Source {
                input,
                seek: None,
                error: None,
            },
            None,
        )
    }

    fn from_source(source: Source<R>, len: Option<u64>) -> io::Result<Self> {
        let source = NonNull::from(Box::leak(Box::new(source)));
        let mut why = ptr::null();
        // The source allocation stays put even if the Reader moves.
        let callback: ahreader_read_fn = Some(read_at::<R>);
        let context = source.as_ptr().cast();
        let handle = unsafe {
            match len {
                Some(len) => ahreader_open(callback, context, len, &mut why),
                None => ahreader_open_stream(callback, context, &mut why),
            }
        };
        let Some(handle) = NonNull::new(handle) else {
            let source = unsafe { Box::from_raw(source.as_ptr()) };
            let message = if why.is_null() {
                "unsupported audio".into()
            } else {
                unsafe { CStr::from_ptr(why) }
                    .to_string_lossy()
                    .into_owned()
            };
            return Err(source
                .error
                .unwrap_or_else(|| io::Error::new(io::ErrorKind::InvalidData, message)));
        };
        let mut reader = Self { handle, source };
        reader.check_input()?;
        Ok(reader)
    }

    fn check_input(&mut self) -> io::Result<()> {
        match unsafe { self.source.as_mut() }.error.take() {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }

    /// Metadata for the current stream. Sample counts are per channel.
    pub fn info(&self) -> &ahreader_info {
        unsafe { &*ahreader_get_info(self.handle.as_ptr()) }
    }

    /// Read complete interleaved frames. Returns frames per channel, or zero at EOF.
    pub fn read(&mut self, pcm: &mut [f32]) -> io::Result<usize> {
        let channels = self.info().channels as usize;
        if !(1..=8).contains(&channels) || pcm.len() < channels {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "need room for a complete frame",
            ));
        }
        let n =
            unsafe { ahreader_read(self.handle.as_ptr(), pcm.as_mut_ptr(), pcm.len() / channels) };
        self.check_input()?;
        Ok(n)
    }

    /// Position the next read at a sample per channel. False means past the end.
    pub fn seek(&mut self, sample: u64) -> io::Result<bool> {
        let found = unsafe { ahreader_seek(self.handle.as_ptr(), sample) };
        self.check_input()?;
        Ok(found)
    }

    /// An Ogg comment, without a terminating zero. Tags may contain non-UTF8 bytes.
    pub fn comment(&self, index: i32) -> Option<&[u8]> {
        let mut text = ptr::null();
        let mut len = 0;
        unsafe {
            if !ahreader_comment(self.handle.as_ptr(), index, &mut text, &mut len) {
                return None;
            }
            Some(std::slice::from_raw_parts(text.cast(), len))
        }
    }
}

impl<R> Drop for Reader<R> {
    fn drop(&mut self) {
        unsafe {
            ahreader_close(self.handle.as_ptr());
            drop(Box::from_raw(self.source.as_ptr()));
        }
    }
}

#[cfg(test)]
mod tests;
