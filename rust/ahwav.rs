use super::*;

/* WAV reader: RIFF/WAVE and RF64, PCM and IEEE float, plain or extensible
format chunks. */
const ST_RIFF: i32 = 0;
const ST_CHUNK: i32 = 1;
const ST_DATA: i32 = 2;
const ST_DONE: i32 = 3;
const ST_ERROR: i32 = 4;
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahwav_decoder {
    state: i32,
    error: *const std::ffi::c_char,
    format: ahwav_format,
    have_format: bool,
    sample_bytes: i32,
    /* bytes one sample of one channel takes */
    rf64: bool,
    ds64_data: u64,
    /* data size from an RF64 ds64 chunk */
    have_ds64: bool,
    skip_pending: u64,
    /* bytes of a chunk still to pass over */
    data_left: u64,
    /* bytes of sound left in the data chunk */
    data_open: bool,
    /* the data chunk runs to the end of the file */
    consumed: u64,
    /* bytes used by earlier calls */
    data_start: u64,
    /* where the sound starts, from the first byte fed */
    data_size: u64,
    /* bytes of sound in all (not when data_open) */
    in_data: bool,
}

/* the data chunk has been reached */
unsafe fn le16(p: *const u8) -> u32 {
    ((*p) as u32) | (((*p.add(1)) as u32) << 8)
}

unsafe fn le32(p: *const u8) -> u32 {
    le16(p) | (le16(p.wrapping_add(2)) << 16)
}

unsafe fn le64(p: *const u8) -> u64 {
    (le32(p) as u64) | ((le32(p.wrapping_add(4)) as u64) << 32)
}

#[no_mangle]
pub unsafe extern "C" fn ahwav_decoder_new() -> *mut ahwav_decoder {
    calloc(1usize, size_of::<ahwav_decoder>()) as *mut ahwav_decoder
}

#[no_mangle]
pub unsafe extern "C" fn ahwav_decoder_free(d: *mut ahwav_decoder) {
    free(d as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahwav_decoder_error(d: *const ahwav_decoder) -> *const std::ffi::c_char {
    (*d).error
}

unsafe fn fail(d: *mut ahwav_decoder, why: *const std::ffi::c_char) -> usize {
    (*d).state = ST_ERROR;
    (*d).error = why;
    0usize
}

/* The fmt chunk: 16 bytes, or 40 for the extensible form whose real format
tag is the start of the sub-format GUID. */
unsafe fn read_format(d: *mut ahwav_decoder, p: *const u8, size: usize) -> bool {
    let mut tag: u32 = le16(p);
    let channels: u32 = le16(p.wrapping_add(2));
    let rate: u32 = le32(p.wrapping_add(4));
    let align: u32 = le16(p.wrapping_add(12));
    let bits: u32 = le16(p.wrapping_add(14));
    if tag == 65534u32 {
        if size < 40usize {
            return false;
        }
        tag = le16(p.wrapping_add(24));
        (*d).format.channel_mask = le32(p.wrapping_add(20));
    }
    if (tag != 1u32) && (tag != 3u32) {
        return false;
    }
    if (!(1u32..=8u32).contains(&channels) || (rate < 1u32)) || (rate > 768000u32) {
        return false;
    }

    /* The block size says how many bytes a sample takes; fall back on the
    bit count when it makes no sense. */
    let mut bytes: u32 = bits.wrapping_add(7u32) / 8u32;
    if align.is_multiple_of(channels) && ((align / channels) >= bytes) {
        bytes = align / channels;
    }
    if (tag == 1u32) && !(1u32..=4u32).contains(&bytes) {
        return false;
    }
    if ((tag == 3u32) && (bytes != 4u32)) && (bytes != 8u32) {
        return false;
    }
    (*d).format.sample_rate = rate as i32;
    (*d).format.channels = channels as i32;
    (*d).format.bits = (bytes as i32) * 8;
    (*d).format.is_float = tag == 3u32;
    (*d).sample_bytes = bytes as i32;
    (*d).have_format = true;
    true
}

unsafe fn convert(d: *const ahwav_decoder, p: *const u8, out: *mut f32, count: usize) {
    match (*d).sample_bytes {
        1 => {
            for i in 0usize..count {
                (*out.wrapping_add(i)) =
                    ((((*p.wrapping_add(i)) as i32) - 128) as f32) * (1f32 / 128f32);
            }
        }
        2 => {
            for i in 0usize..count {
                (*out.wrapping_add(i)) = ((le16(p.wrapping_add(2usize.wrapping_mul(i))) as i16)
                    as f32)
                    * (1f32 / 32768f32);
            }
        }
        3 => {
            for i in 0usize..count {
                let v: i32 = ((((((*p.wrapping_add(3usize.wrapping_mul(i))) as u32) << 8)
                    | (((*p.wrapping_add(3usize.wrapping_mul(i).wrapping_add(1usize))) as u32)
                        << 16))
                    | (((*p.wrapping_add(3usize.wrapping_mul(i).wrapping_add(2usize))) as u32)
                        << 24)) as i32)
                    >> 8;
                (*out.wrapping_add(i)) = (v as f32) * (1f32 / 8388608f32);
            }
        }
        4 => {
            if (*d).format.is_float {
                for i in 0usize..count {
                    let mut bits: u32 = le32(p.wrapping_add(4usize.wrapping_mul(i)));
                    memcpy(
                        out.wrapping_add(i) as *mut c_void,
                        (&raw mut bits) as *const c_void,
                        4usize,
                    );
                }
            } else {
                for i in 0usize..count {
                    (*out.wrapping_add(i)) = ((le32(p.wrapping_add(4usize.wrapping_mul(i))) as i32)
                        as f32)
                        * (1f32 / 2.147_483_6E9_f32);
                }
            }
        }
        _ => {
            for i in 0usize..count {
                let mut bits: u64 = le64(p.wrapping_add(8usize.wrapping_mul(i)));
                let mut v: f64 = 0.0;
                memcpy(
                    (&raw mut v) as *mut c_void,
                    (&raw mut bits) as *const c_void,
                    8usize,
                );
                (*out.wrapping_add(i)) = v as f32;
            }
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ahwav_decode(
    d: *mut ahwav_decoder,
    data: *const u8,
    len: usize,
    eof: bool,
    pcm: *mut f32,
    pcm_cap: usize,
    samples: *mut i32,
    format: *mut ahwav_format,
) -> usize {
    let mut pos: usize = 0usize;
    (*samples) = 0;
    {
        loop {
            if (*d).skip_pending != 0 {
                let n: usize = if (*d).skip_pending < (len.wrapping_sub(pos) as u64) {
                    (*d).skip_pending as usize
                } else {
                    len.wrapping_sub(pos)
                };
                ({
                    let slot = &raw mut (*d).skip_pending;
                    *slot = (*slot).wrapping_sub(n as u64);
                });
                pos = pos.wrapping_add(n);
                if (*d).skip_pending != 0 {
                    if eof && ((*d).state == ST_CHUNK) {
                        fail(d, c"the WAV file holds no sound".as_ptr());
                    }
                    break;
                }
            }
            if (*d).state == ST_RIFF {
                if len.wrapping_sub(pos) < 12usize {
                    if eof {
                        fail(d, c"not a WAV file".as_ptr());
                    }
                    break;
                }
                let p: *const u8 = data.wrapping_add(pos);
                (*d).rf64 = memcmp(
                    p as *const c_void,
                    c"RF64".as_ptr() as *const c_void,
                    4usize,
                ) == 0;
                if ((memcmp(
                    p as *const c_void,
                    c"RIFF".as_ptr() as *const c_void,
                    4usize,
                ) != 0)
                    && (!(*d).rf64))
                    || (memcmp(
                        p.wrapping_add(8) as *const c_void,
                        c"WAVE".as_ptr() as *const c_void,
                        4usize,
                    ) != 0)
                {
                    fail(d, c"not a WAV file".as_ptr());
                    break;
                }
                pos = pos.wrapping_add(12usize);
                (*d).state = ST_CHUNK;
            } else {
                if (*d).state == ST_CHUNK {
                    if len.wrapping_sub(pos) < 8usize {
                        if eof {
                            fail(d, c"the WAV file holds no sound".as_ptr());
                        }

                        /* the data chunk never came */
                        break;
                    }
                    let p: *const u8 = data.wrapping_add(pos);
                    let mut size: u64 = le32(p.wrapping_add(4)) as u64;
                    if (memcmp(
                        p as *const c_void,
                        c"fmt ".as_ptr() as *const c_void,
                        4usize,
                    ) == 0)
                        || (memcmp(
                            p as *const c_void,
                            c"ds64".as_ptr() as *const c_void,
                            4usize,
                        ) == 0)
                    {
                        /* Small chunks that are read whole. */
                        let fmt: bool = ((*p) as i32) == 102;
                        if (size < ((if fmt { 16u32 } else { 24u32 }) as u64)) || (size > 4096u64) {
                            fail(d, c"damaged WAV header".as_ptr());
                            break;
                        }
                        if (len.wrapping_sub(pos).wrapping_sub(8usize) as u64) < size {
                            if eof {
                                fail(d, c"damaged WAV header".as_ptr());
                            }
                            break;
                        }
                        if fmt {
                            if !read_format(d, p.wrapping_add(8), size as usize) {
                                fail(d, c"a kind of WAV file that is not supported".as_ptr());
                                break;
                            }
                        } else {
                            (*d).ds64_data = le64(p.wrapping_add(16));
                            (*d).have_ds64 = true;
                        }
                        pos = pos.wrapping_add(8usize);
                        (*d).skip_pending = size.wrapping_add(size & 1u64);
                    } else {
                        if memcmp(
                            p as *const c_void,
                            c"data".as_ptr() as *const c_void,
                            4usize,
                        ) == 0
                        {
                            if !(*d).have_format {
                                fail(d, c"damaged WAV header".as_ptr());
                                break;
                            }
                            pos = pos.wrapping_add(8usize);

                            /* A size of all ones means "see ds64" in RF64 and "unknown"
                            in a stream; 0 is also written by tools that could not
                            seek back to fill it in. */
                            if ((size == (4294967295u32 as u64)) && (*d).rf64) && (*d).have_ds64 {
                                size = (*d).ds64_data;
                            } else {
                                if (size == (4294967295u32 as u64)) || (size == 0u64) {
                                    (*d).data_open = true;
                                }
                            }
                            (*d).data_left = size;
                            let block: usize = ((*d).sample_bytes as usize)
                                .wrapping_mul((*d).format.channels as usize);
                            (*d).format.samples = if (*d).data_open {
                                0u64
                            } else {
                                size / (block as u64)
                            };
                            (*d).data_start = (*d).consumed.wrapping_add(pos as u64);
                            (*d).data_size = size;
                            (*d).in_data = true;
                            (*d).state = ST_DATA;
                        } else {
                            pos = pos.wrapping_add(8usize);
                            (*d).skip_pending = size.wrapping_add(size & 1u64);
                        }
                    }
                } else {
                    if (*d).state == ST_DATA {
                        let block: usize = ((*d).sample_bytes as usize)
                            .wrapping_mul((*d).format.channels as usize);
                        let mut frames: usize = len.wrapping_sub(pos) / block;
                        if (!(*d).data_open)
                            && ((frames as u64) > ((*d).data_left / (block as u64)))
                        {
                            frames = ((*d).data_left / (block as u64)) as usize;
                        }
                        let mut room: usize = pcm_cap / ((*d).format.channels as usize);
                        if room > ((1073741824u32 / 8u32) as usize) {
                            room = (1073741824u32 / 8u32) as usize;
                        }
                        if frames > room {
                            frames = room;
                        }
                        if frames != 0 {
                            convert(
                                d as *const ahwav_decoder,
                                data.wrapping_add(pos),
                                pcm,
                                frames.wrapping_mul((*d).format.channels as usize),
                            );
                            pos = pos.wrapping_add(frames.wrapping_mul(block));
                            if !(*d).data_open {
                                ({
                                    let slot = &raw mut (*d).data_left;
                                    *slot = (*slot).wrapping_sub(frames.wrapping_mul(block) as u64);
                                });
                            }
                            (*samples) = frames as i32;
                            break;
                        }
                        if room == 0 {
                            break;
                        }
                        if (!(*d).data_open) && ((*d).data_left < (block as u64)) {
                            /* The sound has ended; whatever follows is not needed. */
                            (*d).state = ST_DONE;
                        } else {
                            if eof {
                                pos = len;

                                /* a cut-off last sample */
                                (*d).state = ST_DONE;
                            }
                            break;
                        }
                    } else {
                        if (*d).state == ST_DONE {
                            pos = len;
                            break;
                        } else {
                            break;
                        }
                    }
                }
            }
        }
    }
    if !format.is_null() {
        if (*d).have_format {
            (*format) = (*d).format;
        } else {
            memset(format as *mut c_void, 0, size_of::<ahwav_format>());
        }
    }
    ({
        let slot = &raw mut (*d).consumed;
        *slot = (*slot).wrapping_add(pos as u64);
    });
    pos
}

#[no_mangle]
pub unsafe extern "C" fn ahwav_decoder_seek(
    d: *mut ahwav_decoder,
    sample: u64,
    offset: *mut u64,
) -> bool {
    if (!(*d).in_data) || ((*d).state == ST_ERROR) {
        return false;
    }
    let block: u64 = ((*d).sample_bytes as u64).wrapping_mul((*d).format.channels as u64);
    if sample > (u64::MAX / block) {
        return false;
    }
    let at: u64 = sample.wrapping_mul(block);
    if (!(*d).data_open) && (at > (*d).data_size) {
        return false;
    }
    (*d).data_left = if (*d).data_open {
        0u64
    } else {
        (*d).data_size.wrapping_sub(at)
    };
    (*d).skip_pending = 0u64;
    (*d).state = ST_DATA;
    (*d).consumed = (*d).data_start.wrapping_add(at);
    (*offset) = (*d).data_start.wrapping_add(at);
    true
}
