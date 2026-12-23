use super::*;

/* MP4 reader for AAC and Apple Lossless sound tracks, following ISO/IEC
14496-12 (the file format's boxes and sample tables) and 14496-14 (the
esds box that holds AAC's decoder settings). The moov box, which is the file's index, is read
whole; the sound itself is left where it is. */

/* the most index (moov box) read into memory */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahm4a {
    read: ahm4a_read_fn,
    user: *mut c_void,
    size: u64,
    info: ahm4a_info,
    config: [u8; 64],
    offsets: *mut u64,
    /* of every packet */
    sizes: *mut u32,
}

/* A run of bytes in memory. */
#[repr(C)]
#[derive(Copy, Clone)]
struct span {
    p: *const u8,
    len: usize,
}
unsafe fn be16(p: *const u8) -> u32 {
    (((*p) as u32) << 8) | ((*p.add(1)) as u32)
}

unsafe fn be32(p: *const u8) -> u32 {
    (be16(p) << 16) | be16(p.wrapping_add(2))
}

unsafe fn be64(p: *const u8) -> u64 {
    ((be32(p) as u64) << 32) | (be32(p.wrapping_add(4)) as u64)
}

/* Takes the next box off the front of `rest`: its four-letter type and its
contents. False when no whole box is left. */
unsafe fn next_box(rest: *mut span, kind_: *mut *const u8, body: *mut span) -> bool {
    if (*rest).len < 8usize {
        return false;
    }
    let mut size: u64 = be32((*rest).p) as u64;
    let mut head: usize = 8usize;
    if size == 1u64 {
        if (*rest).len < 16usize {
            return false;
        }
        size = be64((*rest).p.wrapping_add(8));
        head = 16usize;
    } else {
        if size == 0u64 {
            size = (*rest).len as u64;
        }
    }

    /* runs to the end */
    if (size < (head as u64)) || (size > ((*rest).len as u64)) {
        return false;
    }
    (*kind_) = (*rest).p.wrapping_add(4);
    (*body).p = (*rest).p.wrapping_add(head);
    (*body).len = (size as usize).wrapping_sub(head);
    ({
        let slot = &raw mut (*rest).p;
        *slot = (*slot).wrapping_add(size as usize);
    });
    ({
        let slot = &raw mut (*rest).len;
        *slot = (*slot).wrapping_sub(size as usize);
    });
    true
}

/* The first box of the given type directly inside `in`. */
unsafe fn find_box(mut input: span, want: *const std::ffi::c_char, out: *mut span) -> bool {
    let mut kind_: *const u8 = std::ptr::null();
    let mut body: span = std::mem::zeroed();
    while next_box((&raw mut input), (&raw mut kind_), (&raw mut body)) {
        if memcmp(kind_ as *const c_void, want as *const c_void, 4usize) == 0 {
            (*out) = body;
            return true;
        }
    }
    false
}

/* A descriptor of the esds box: a tag byte, then a length of 7 bits a byte. */
unsafe fn next_descriptor(rest: *mut span, tag: *mut i32, body: *mut span) -> bool {
    if (*rest).len < 2usize {
        return false;
    }
    (*tag) = (*(*rest).p) as i32;
    let mut at: usize = 1usize;
    let mut len: usize = 0usize;
    for _ in 0..4 {
        if at >= (*rest).len {
            return false;
        }
        let c: u8 = *(*rest).p.wrapping_add({
            let slot = &raw mut at;
            let prev = *slot;
            *slot = prev.wrapping_add(1);
            prev
        });
        len = (len << 7) | (((c as i32) & 127) as usize);
        if ((c as i32) & 128) == 0 {
            break;
        }
    }
    if len > (*rest).len.wrapping_sub(at) {
        return false;
    }
    (*body).p = (*rest).p.wrapping_add(at);
    (*body).len = len;
    ({
        let slot = &raw mut (*rest).p;
        *slot = (*slot).wrapping_add(at.wrapping_add(len));
    });
    ({
        let slot = &raw mut (*rest).len;
        *slot = (*slot).wrapping_sub(at.wrapping_add(len));
    });
    true
}

/* The AudioSpecificConfig inside an esds box, when the stream is AAC. */
unsafe fn read_esds(mut esds: span, m: *mut ahm4a) -> *const std::ffi::c_char {
    let mut tag: i32 = 0;
    let mut es: span = std::mem::zeroed();
    let mut dec: span = std::mem::zeroed();
    let mut specific: span = std::mem::zeroed();
    let mut rest: span = std::mem::zeroed();
    if esds.len < 4usize {
        return c"damaged MP4 sound description".as_ptr();
    }
    esds.p = esds.p.wrapping_add(4);
    esds.len = esds.len.wrapping_sub(4usize);
    if ((!next_descriptor((&raw mut esds), (&raw mut tag), (&raw mut es))) || (tag != 3))
        || (es.len < 3usize)
    {
        return c"damaged MP4 sound description".as_ptr();
    }

    /* Stream id, then flags that say which optional fields follow. */
    let mut skip: usize = 3usize;
    if (((*es.p.add(2)) as i32) & 128) != 0 {
        skip = skip.wrapping_add(2usize);
    }
    if (((*es.p.add(2)) as i32) & 64) != 0 {
        skip = skip.wrapping_add(
            (if es.len > skip {
                1u32.wrapping_add((*es.p.wrapping_add(skip)) as u32)
            } else {
                1u32
            }) as usize,
        );
    }
    if (((*es.p.add(2)) as i32) & 32) != 0 {
        skip = skip.wrapping_add(2usize);
    }
    if skip > es.len {
        return c"damaged MP4 sound description".as_ptr();
    }
    es.p = es.p.wrapping_add(skip);
    es.len = es.len.wrapping_sub(skip);
    if ((!next_descriptor((&raw mut es), (&raw mut tag), (&raw mut dec))) || (tag != 4))
        || (dec.len < 13usize)
    {
        return c"damaged MP4 sound description".as_ptr();
    }
    let object: i32 = (*dec.p) as i32;
    if (object == 105) || (object == 107) {
        return c"the MP4 file holds MP3 sound, not AAC".as_ptr();
    }
    if (((object != 64) && (object != 102)) && (object != 103)) && (object != 104) {
        return c"the MP4 file's sound is not AAC".as_ptr();
    }
    rest.p = dec.p.wrapping_add(13);
    rest.len = dec.len.wrapping_sub(13usize);
    if (((!next_descriptor((&raw mut rest), (&raw mut tag), (&raw mut specific))) || (tag != 5))
        || (specific.len < 2usize))
        || (specific.len > size_of::<[u8; 64]>())
    {
        return c"damaged MP4 sound description".as_ptr();
    }
    memcpy(
        ((&raw mut (*m).config) as *mut u8) as *mut c_void,
        specific.p as *const c_void,
        specific.len,
    );
    (*m).info.config = ((&raw mut (*m).config) as *mut u8) as *const u8;
    (*m).info.config_bytes = specific.len;
    std::ptr::null()
}

/* Apple Lossless settings: an 'alac' box holding a version and the 24-byte
ALACSpecificConfig, which gives the channels and the sample rate. */
unsafe fn read_alac(box_: span, m: *mut ahm4a) -> *const std::ffi::c_char {
    if box_.len < ((4 + 24) as usize) {
        return c"damaged Apple Lossless settings".as_ptr();
    }
    let c: *const u8 = box_.p.wrapping_add(4);
    let frame: u32 = be32(c);
    let rate: u32 = be32(c.wrapping_add(20));
    if (((frame == 0) || ((*c.add(9)) == 0)) || (rate == 0)) || (rate > 2147483647u32) {
        return c"damaged Apple Lossless settings".as_ptr();
    }
    memcpy(
        ((&raw mut (*m).config) as *mut u8) as *mut c_void,
        c as *const c_void,
        24usize,
    );
    (*m).info.config = ((&raw mut (*m).config) as *mut u8) as *const u8;
    (*m).info.config_bytes = 24usize;
    (*m).info.codec = AHM4A_ALAC;
    (*m).info.packet_samples = frame;
    (*m).info.channels = (*c.add(9)) as i32;
    (*m).info.sample_rate = rate as i32;
    std::ptr::null()
}

/* The sound description: an mp4a entry whose esds box describes AAC, or an
alac entry. */
unsafe fn read_description(stsd: span, m: *mut ahm4a) -> *const std::ffi::c_char {
    if stsd.len < 8usize {
        return c"damaged MP4 sound description".as_ptr();
    }
    let mut entries: span = span {
        p: stsd.p.wrapping_add(8),
        len: stsd.len.wrapping_sub(8usize),
    };
    let mut entry: span = std::mem::zeroed();
    let mut esds: span = std::mem::zeroed();
    let mut wave: span = std::mem::zeroed();
    let mut alac: span = std::mem::zeroed();
    let mut kind_: *const u8 = std::ptr::null();
    if !next_box((&raw mut entries), (&raw mut kind_), (&raw mut entry)) {
        return c"damaged MP4 sound description".as_ptr();
    }
    let lossless: bool = memcmp(
        kind_ as *const c_void,
        c"alac".as_ptr() as *const c_void,
        4usize,
    ) == 0;
    if ((!lossless)
        && (memcmp(
            kind_ as *const c_void,
            c"mp4a".as_ptr() as *const c_void,
            4usize,
        ) != 0))
        || (entry.len < 28usize)
    {
        return c"the MP4 file's sound is neither AAC nor Apple Lossless".as_ptr();
    }
    (*m).info.channels = be16(entry.p.wrapping_add(16)) as i32;
    (*m).info.sample_rate = be16(entry.p.wrapping_add(24)) as i32;

    /* QuickTime's later versions of the entry are longer. */
    let version: u32 = be16(entry.p.wrapping_add(8));
    let fixed: usize = (if version == 1u32 {
        28 + 16
    } else {
        if version == 2u32 {
            28 + 36
        } else {
            28
        }
    }) as usize;
    if entry.len < fixed {
        return c"damaged MP4 sound description".as_ptr();
    }
    if version == 2u32 {
        /* The short fields are placeholders: the rate is a 64-bit float
        and the channel count a 32-bit number further on. */
        let mut bits: u64 = be64(entry.p.wrapping_add(32));
        let mut rate: f64 = 0.0;
        memcpy(
            (&raw mut rate) as *mut c_void,
            (&raw mut bits) as *const c_void,
            size_of::<f64>(),
        );
        let channels: u32 = be32(entry.p.wrapping_add(40));
        (*m).info.sample_rate = if (1f64..=1.0E+6f64).contains(&rate) {
            (rate + 0.5f64) as i32
        } else {
            0
        };
        (*m).info.channels = if channels <= 64u32 {
            channels as i32
        } else {
            0
        };
    }
    let inside: span = span {
        p: entry.p.wrapping_add(fixed),
        len: entry.len.wrapping_sub(fixed),
    };
    if lossless {
        if find_box(inside, c"alac".as_ptr(), (&raw mut alac)) {
            return read_alac(alac, m);
        }
        if find_box(inside, c"wave".as_ptr(), (&raw mut wave))
            && find_box(wave, c"alac".as_ptr(), (&raw mut alac))
        {
            return read_alac(alac, m);
        }
        return c"damaged Apple Lossless settings".as_ptr();
    }
    (*m).info.codec = AHM4A_AAC;
    (*m).info.packet_samples = 1024u32;
    if find_box(inside, c"esds".as_ptr(), (&raw mut esds)) {
        return read_esds(esds, m);
    }
    if find_box(inside, c"wave".as_ptr(), (&raw mut wave))
        && find_box(wave, c"esds".as_ptr(), (&raw mut esds))
    {
        return read_esds(esds, m);
    }
    c"damaged MP4 sound description".as_ptr()
}

/* Works out where every packet lies from the sample tables: the size of
each (stsz), how many each chunk holds (stsc) and where chunks start
(stco or co64). */
unsafe fn read_tables(
    stbl: span,
    m: *mut ahm4a,
    duration: *mut u64,
    last: *mut u64,
) -> *const std::ffi::c_char {
    let mut stsz: span = std::mem::zeroed();
    let mut stsc: span = std::mem::zeroed();
    let mut stco: span = std::mem::zeroed();
    let mut stts: span = std::mem::zeroed();
    let mut wide: bool = false;
    if (((!find_box(stbl, c"stsz".as_ptr(), (&raw mut stsz)))
        || (!find_box(stbl, c"stsc".as_ptr(), (&raw mut stsc))))
        || (stsz.len < 12usize))
        || (stsc.len < 8usize)
    {
        return c"damaged MP4 index".as_ptr();
    }
    if !find_box(stbl, c"stco".as_ptr(), (&raw mut stco)) {
        if !find_box(stbl, c"co64".as_ptr(), (&raw mut stco)) {
            return c"damaged MP4 index".as_ptr();
        }
        wide = true;
    }
    if stco.len < 8usize {
        return c"damaged MP4 index".as_ptr();
    }
    let fixed_size: u32 = be32(stsz.p.wrapping_add(4));
    let count: u32 = be32(stsz.p.wrapping_add(8));
    let chunks: u32 = be32(stco.p.wrapping_add(4));
    let runs: u32 = be32(stsc.p.wrapping_add(4));
    if (fixed_size == 0) && ((stsz.len.wrapping_sub(12usize) / 4usize) < (count as usize)) {
        return c"damaged MP4 index".as_ptr();
    }
    if ((stco.len.wrapping_sub(8usize) / ((if wide { 8 } else { 4 }) as usize)) < (chunks as usize))
        || ((stsc.len.wrapping_sub(8usize) / 12usize) < (runs as usize))
    {
        return c"damaged MP4 index".as_ptr();
    }
    if ((count == 0) || (chunks == 0)) || (runs == 0) {
        return c"the MP4 file holds no sound".as_ptr();
    }

    /* With one size for all, the count is not tied to the box's length. */
    if (fixed_size != 0) && ((count as u64) > ((*m).size / (fixed_size as u64))) {
        return c"damaged MP4 index".as_ptr();
    }
    (*m).offsets = malloc((count as usize).wrapping_mul(size_of::<u64>())) as *mut u64;
    (*m).sizes = malloc((count as usize).wrapping_mul(size_of::<u32>())) as *mut u32;
    if ((*m).offsets).is_null() || ((*m).sizes).is_null() {
        return c"out of memory".as_ptr();
    }
    let mut packet: u32 = 0u32;
    let mut run: u32 = 0u32;
    let mut biggest: u32 = 0u32;
    {
        let mut chunk: u32 = 0u32;
        while (chunk < chunks) && (packet < count) {
            /* Each run of the table says how many packets every chunk from
            its first chunk on holds, until the next run takes over. */
            while (run.wrapping_add(1u32) < runs)
                && (be32(
                    stsc.p
                        .wrapping_add(8)
                        .wrapping_offset(12u32.wrapping_mul(run.wrapping_add(1u32)) as isize),
                ) <= chunk.wrapping_add(1u32))
            {
                run = run.wrapping_add(1);
            }
            let per_chunk: u32 = be32(
                stsc.p
                    .wrapping_add(8)
                    .wrapping_offset(12u32.wrapping_mul(run) as isize)
                    .wrapping_offset(4_isize),
            );
            let mut at: u64 = if wide {
                be64(
                    stco.p
                        .wrapping_add(8)
                        .wrapping_add(8usize.wrapping_mul(chunk as usize)),
                )
            } else {
                be32(
                    stco.p
                        .wrapping_add(8)
                        .wrapping_add(4usize.wrapping_mul(chunk as usize)),
                ) as u64
            };
            {
                let mut i: u32 = 0u32;
                while (i < per_chunk) && (packet < count) {
                    let bytes: u32 = if fixed_size != 0 {
                        fixed_size
                    } else {
                        be32(
                            stsz.p
                                .wrapping_add(12)
                                .wrapping_add(4usize.wrapping_mul(packet as usize)),
                        )
                    };
                    if (at > (*m).size) || ((bytes as u64) > (*m).size.wrapping_sub(at)) {
                        return c"damaged MP4 index".as_ptr();
                    }
                    (*(*m).offsets.wrapping_offset(packet as isize)) = at;
                    (*(*m).sizes.wrapping_offset(packet as isize)) = bytes;
                    at = at.wrapping_add(bytes as u64);
                    if bytes > biggest {
                        biggest = bytes;
                    }
                    ({
                        i = i.wrapping_add(1);
                        {
                            let slot = &raw mut packet;
                            let prev = *slot;
                            *slot = prev.wrapping_add(1);
                            prev
                        }
                    });
                }
            }
            chunk = chunk.wrapping_add(1);
        }
    }
    if packet < count {
        return c"damaged MP4 index".as_ptr();
    }
    (*m).info.packets = count as u64;
    (*m).info.max_packet_bytes = (if biggest > 2147483647u32 {
        2147483647u32
    } else {
        biggest
    }) as i32;

    /* The playing time of the packets together, in samples. */
    (*duration) = {
        let slot = &raw mut (*last);
        *slot = 0u64;
        *slot
    };
    if find_box(stbl, c"stts".as_ptr(), (&raw mut stts)) && (stts.len >= 8usize) {
        let mut entries: u32 = be32(stts.p.wrapping_add(4));
        if (stts.len.wrapping_sub(8usize) / 8usize) < (entries as usize) {
            entries = (stts.len.wrapping_sub(8usize) / 8usize) as u32;
        }
        for i in 0u32..entries {
            let times: u32 = be32(
                stts.p
                    .wrapping_add(8)
                    .wrapping_add(8usize.wrapping_mul(i as usize)),
            );
            let each: u32 = be32(
                stts.p
                    .wrapping_add(12)
                    .wrapping_add(8usize.wrapping_mul(i as usize)),
            );
            ({
                let slot = &raw mut (*duration);
                *slot = (*slot).wrapping_add((times as u64).wrapping_mul(each as u64));
            });
            if times != 0 {
                (*last) = each as u64;
            }
        }
    }
    std::ptr::null()
}

unsafe fn hex_field(p: *const u8, len: usize, field: i32, value: *mut u64) -> u32 {
    /* Fields of hex digits, a space before each. */
    let mut at: usize = 0usize;
    {
        let mut f: i32 = 0;
        loop {
            while (at < len) && (((*p.wrapping_add(at)) as i32) == 32) {
                at = at.wrapping_add(1);
            }
            let start: usize = at;
            let mut v: u64 = 0u64;
            while (at < len) && (((*p.wrapping_add(at)) as i32) != 32) {
                let c: u8 = *p.wrapping_add({
                    let slot = &raw mut at;
                    let prev = *slot;
                    *slot = prev.wrapping_add(1);
                    prev
                });
                let digit: i32 = if ((c as i32) >= 48) && ((c as i32) <= 57) {
                    (c as i32) - 48
                } else {
                    if ((c as i32) >= 65) && ((c as i32) <= 70) {
                        ((c as i32) - 65) + 10
                    } else {
                        if ((c as i32) >= 97) && ((c as i32) <= 102) {
                            ((c as i32) - 97) + 10
                        } else {
                            -1
                        }
                    }
                };
                if digit < 0 {
                    return 0u32;
                }
                v = (v << 4) | (digit as u64);
            }
            if at == start {
                return 0u32;
            }
            if f == field {
                (*value) = v;
                return 1u32;
            }
            f += 1;
        }
    }
}

/* An iTunes gapless tag: text in a '----' box named iTunSMPB, under
moov/udta/meta/ilst. Its fields are the delay, the padding and the
length in samples. */
unsafe fn read_itunes_gapless(moov: span, m: *mut ahm4a) {
    let mut udta: span = std::mem::zeroed();
    let mut meta: span = std::mem::zeroed();
    let mut ilst: span = std::mem::zeroed();
    let mut item: span = std::mem::zeroed();
    let mut name: span = std::mem::zeroed();
    let mut data: span = std::mem::zeroed();
    let mut kind_: *const u8 = std::ptr::null();
    if ((!find_box(moov, c"udta".as_ptr(), (&raw mut udta)))
        || (!find_box(udta, c"meta".as_ptr(), (&raw mut meta))))
        || (meta.len < 4usize)
    {
        return;
    }
    meta.p = meta.p.wrapping_add(4);
    meta.len = meta.len.wrapping_sub(4usize);
    if !find_box(meta, c"ilst".as_ptr(), (&raw mut ilst)) {
        return;
    }
    while next_box((&raw mut ilst), (&raw mut kind_), (&raw mut item)) {
        if ((memcmp(
            kind_ as *const c_void,
            c"----".as_ptr() as *const c_void,
            4usize,
        ) != 0)
            || (!find_box(item, c"name".as_ptr(), (&raw mut name))))
            || (!find_box(item, c"data".as_ptr(), (&raw mut data)))
        {
            continue;
        }
        if ((name.len != ((4 + 8) as usize))
            || (memcmp(
                name.p.wrapping_add(4) as *const c_void,
                c"iTunSMPB".as_ptr() as *const c_void,
                8usize,
            ) != 0))
            || (data.len < 8usize)
        {
            continue;
        }
        let mut delay: u64 = 0;
        let mut samples: u64 = 0;
        if ((hex_field(
            data.p.wrapping_add(8),
            data.len.wrapping_sub(8usize),
            1,
            (&raw mut delay),
        ) != 0)
            && (hex_field(
                data.p.wrapping_add(8),
                data.len.wrapping_sub(8usize),
                3,
                (&raw mut samples),
            ) != 0))
            && (delay < 100000u64)
        {
            (*m).info.delay = delay as u32;
            (*m).info.samples = samples;
        }
        return;
    }
}

/* Reads the index. Returns NULL when all is well, else what is wrong. */
unsafe fn read_index(moov: span, m: *mut ahm4a) -> *const std::ffi::c_char {
    let mut rest: span = moov;
    let mut trak: span = std::mem::zeroed();
    let mut mdia: span = std::mem::zeroed();
    let mut hdlr: span = std::mem::zeroed();
    let mut mdhd: span = std::mem::zeroed();
    let mut minf: span = std::mem::zeroed();
    let mut stbl: span = std::mem::zeroed();
    let mut stsd: span = std::mem::zeroed();
    let mut mvhd: span = std::mem::zeroed();
    let mut edts: span = std::mem::zeroed();
    let mut elst: span = std::mem::zeroed();
    let mut kind_: *const u8 = std::ptr::null();
    let mut problem: *const std::ffi::c_char = c"the MP4 file has no sound track".as_ptr();
    let mut movie_scale: u32 = 0u32;
    if find_box(moov, c"mvhd".as_ptr(), (&raw mut mvhd)) && (mvhd.len >= 24usize) {
        movie_scale = be32(
            mvhd.p
                .wrapping_offset((if ((*mvhd.p) as i32) == 1 { 20 } else { 12 }) as isize),
        );
    }
    if find_box(moov, c"mvex".as_ptr(), (&raw mut mvhd)) {
        return c"fragmented MP4 files are not supported".as_ptr();
    }
    while next_box((&raw mut rest), (&raw mut kind_), (&raw mut trak)) {
        if (memcmp(
            kind_ as *const c_void,
            c"trak".as_ptr() as *const c_void,
            4usize,
        ) != 0)
            || (!find_box(trak, c"mdia".as_ptr(), (&raw mut mdia)))
        {
            continue;
        }
        if ((!find_box(mdia, c"hdlr".as_ptr(), (&raw mut hdlr))) || (hdlr.len < 12usize))
            || (memcmp(
                hdlr.p.wrapping_add(8) as *const c_void,
                c"soun".as_ptr() as *const c_void,
                4usize,
            ) != 0)
        {
            continue;
        }
        if ((!find_box(mdia, c"minf".as_ptr(), (&raw mut minf)))
            || (!find_box(minf, c"stbl".as_ptr(), (&raw mut stbl))))
            || (!find_box(stbl, c"stsd".as_ptr(), (&raw mut stsd)))
        {
            continue;
        }
        problem = read_description(stsd, m);
        if !problem.is_null() {
            continue;
        }

        /* another track may be the one */
        let mut duration: u64 = 0u64;
        let mut last: u64 = 0u64;
        problem = read_tables(stbl, m, (&raw mut duration), (&raw mut last));
        if !problem.is_null() {
            return problem;
        }
        let mut media_scale: u32 = 0u32;
        let mut media_length: u64 = 0u64;
        if find_box(mdia, c"mdhd".as_ptr(), (&raw mut mdhd)) && (mdhd.len >= 24usize) {
            let wide: bool = ((*mdhd.p) as i32) == 1;
            media_scale = be32(
                mdhd.p
                    .wrapping_offset((if wide { 20 } else { 12 }) as isize),
            );
            media_length = if wide {
                if mdhd.len >= 32usize {
                    be64(mdhd.p.wrapping_add(24))
                } else {
                    0u64
                }
            } else {
                be32(mdhd.p.wrapping_add(16)) as u64
            };
        }
        (*m).info.timescale = if media_scale != 0 {
            media_scale
        } else {
            if (*m).info.sample_rate > 0 {
                (*m).info.sample_rate as u32
            } else {
                0u32
            }
        };

        /* The edit list: the first entry that plays something says where
        in the track the music starts and how long it runs. */
        if ((find_box(trak, c"edts".as_ptr(), (&raw mut edts))
            && find_box(edts, c"elst".as_ptr(), (&raw mut elst)))
            && (elst.len >= 8usize))
            && (media_scale != 0)
        {
            let wide: bool = ((*elst.p) as i32) == 1;
            let each: usize = (if wide { 20 } else { 12 }) as usize;
            let entries: u32 = be32(elst.p.wrapping_add(4));
            {
                let mut i: u32 = 0u32;
                while (i < entries)
                    && (8usize.wrapping_add(each.wrapping_mul((i as usize).wrapping_add(1usize)))
                        <= elst.len)
                {
                    let e: *const u8 = elst
                        .p
                        .wrapping_add(8)
                        .wrapping_add(each.wrapping_mul(i as usize));
                    let length: u64 = if wide { be64(e) } else { be32(e) as u64 };
                    let start: i64 = if wide {
                        be64(e.wrapping_add(8)) as i64
                    } else {
                        (be32(e.wrapping_add(4)) as i32) as i64
                    };
                    if start < 0i64 {
                        i = i.wrapping_add(1);
                        continue;
                    }

                    /* an empty stretch */
                    if ((start as u64) < duration) && (start < 100000i64) {
                        (*m).info.delay = start as u32;
                        (*m).info.samples = duration.wrapping_sub(start as u64);

                        /* The entry's length is in the file's time units, which
                        are often too coarse to count samples in; it only cuts
                        the end when it is clearly shorter. */
                        if movie_scale != 0 {
                            // When edit units are samples, the length is exact. Only a coarse
                            // movie clock needs the one-tick rounding allowance.
                            let ticks = u128::from(length) + u128::from(movie_scale < media_scale);
                            let frames = ticks * u128::from(media_scale) / u128::from(movie_scale);
                            let limit = u64::try_from(frames).unwrap_or(u64::MAX);
                            if limit < (*m).info.samples {
                                (*m).info.samples = limit;
                            }
                        }
                    }
                    break;
                }
            }
        }
        if ((*m).info.delay == 0) && ((*m).info.samples == 0) {
            read_itunes_gapless(moov, m);
        }
        if (*m).info.samples == 0 {
            /* Neither says how long: the track's own length does, when it
            ends inside the last packet (some encoders round the last
            packet up to a whole one, and ffmpeg cuts it there too). */
            if (media_length < duration) && (media_length > duration.wrapping_sub(last)) {
                duration = media_length;
            }
            (*m).info.samples = if duration > ((*m).info.delay as u64) {
                duration.wrapping_sub((*m).info.delay as u64)
            } else {
                0u64
            };
        }
        return std::ptr::null();
    }
    problem
}

#[no_mangle]
pub unsafe extern "C" fn ahm4a_open(
    read: ahm4a_read_fn,
    user: *mut c_void,
    size: u64,
    error: *mut *const std::ffi::c_char,
) -> *mut ahm4a {
    let mut problem: *const std::ffi::c_char = c"not an MP4 file".as_ptr();
    let mut moov: *mut u8 = std::ptr::null_mut();
    let mut found: bool = false;
    let m: *mut ahm4a = calloc(1usize, size_of::<ahm4a>()) as *mut ahm4a;
    if !error.is_null() {
        (*error) = std::ptr::null();
    }
    if !m.is_null() {
        (*m).read = read;
        (*m).user = user;
        (*m).size = size;

        /* Step from box to box at the top of the file until the index. */
        let mut at: u64 = 0u64;
        let mut known: bool = false;
        while at.wrapping_add(8u64) <= size {
            let mut head: [u8; 16] = [0; 16];
            if read.unwrap()(
                user,
                at,
                ((&raw mut head) as *mut u8) as *mut c_void,
                8usize,
            ) != 8usize
            {
                break;
            }
            let mut box_: u64 = be32(((&raw mut head) as *mut u8) as *const u8) as u64;
            let mut header: u64 = 8u64;
            if box_ == 1u64 {
                if read.unwrap()(
                    user,
                    at.wrapping_add(8u64),
                    ((&raw mut head) as *mut u8).wrapping_offset(8_isize) as *mut c_void,
                    8usize,
                ) != 8usize
                {
                    break;
                }
                box_ = be64(((&raw mut head) as *mut u8).wrapping_offset(8_isize) as *const u8);
                header = 16u64;
            } else {
                if box_ == 0u64 {
                    box_ = size.wrapping_sub(at);
                }
            }
            if (box_ < header) || (box_ > size.wrapping_sub(at)) {
                break;
            }
            if ((memcmp(
                ((&raw mut head) as *mut u8).wrapping_offset(4_isize) as *const c_void,
                c"ftyp".as_ptr() as *const c_void,
                4usize,
            ) == 0)
                || (memcmp(
                    ((&raw mut head) as *mut u8).wrapping_offset(4_isize) as *const c_void,
                    c"mdat".as_ptr() as *const c_void,
                    4usize,
                ) == 0))
                || (memcmp(
                    ((&raw mut head) as *mut u8).wrapping_offset(4_isize) as *const c_void,
                    c"free".as_ptr() as *const c_void,
                    4usize,
                ) == 0)
            {
                known = true;
            }
            if memcmp(
                ((&raw mut head) as *mut u8).wrapping_offset(4_isize) as *const c_void,
                c"moov".as_ptr() as *const c_void,
                4usize,
            ) == 0
            {
                let body: usize = box_.wrapping_sub(header) as usize;
                found = true;
                problem = c"damaged MP4 index".as_ptr();
                if box_.wrapping_sub(header) > (256u64 << 20) {
                    break;
                }
                moov = malloc(if body != 0 { body } else { 1usize }) as *mut u8;
                if moov.is_null() {
                    problem = c"out of memory".as_ptr();
                    break;
                }
                if read.unwrap()(user, at.wrapping_add(header), moov as *mut c_void, body) != body {
                    break;
                }
                let s: span = span {
                    p: (moov as *const u8),
                    len: body,
                };
                problem = read_index(s, m);
                break;
            }
            at = at.wrapping_add(box_);
        }
        if (!found) && known {
            problem = c"the MP4 file has no index".as_ptr();
        }
    } else {
        problem = c"out of memory".as_ptr();
    }
    free(moov as *mut c_void);
    if !problem.is_null() {
        if !error.is_null() {
            (*error) = problem;
        }
        ahm4a_close(m);
        return std::ptr::null_mut();
    }
    m
}

#[no_mangle]
pub unsafe extern "C" fn ahm4a_close(m: *mut ahm4a) {
    if m.is_null() {
        return;
    }
    free((*m).offsets as *mut c_void);
    free((*m).sizes as *mut c_void);
    free(m as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahm4a_get_info(m: *const ahm4a) -> *const ahm4a_info {
    (&raw const (*m).info)
}

#[no_mangle]
pub unsafe extern "C" fn ahm4a_packet(
    m: *const ahm4a,
    index: u64,
    offset: *mut u64,
    bytes: *mut u32,
) -> bool {
    if index >= (*m).info.packets {
        return false;
    }
    (*offset) = *(*m).offsets.wrapping_offset(index as isize);
    (*bytes) = *(*m).sizes.wrapping_offset(index as isize);
    true
}

#[no_mangle]
pub unsafe extern "C" fn ahm4a_read_packet(
    m: *const ahm4a,
    index: u64,
    buffer: *mut u8,
    room: usize,
) -> usize {
    let mut offset: u64 = 0;
    let mut bytes: u32 = 0;
    if ((!ahm4a_packet(m, index, (&raw mut offset), (&raw mut bytes))) || ((bytes as usize) > room))
        || (bytes == 0)
    {
        return 0usize;
    }
    (if (*m).read.unwrap()((*m).user, offset, buffer as *mut c_void, bytes as usize)
        == (bytes as usize)
    {
        bytes
    } else {
        0u32
    }) as usize
}
