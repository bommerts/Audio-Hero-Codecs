use super::*;

/* One reader over every decoder: tells the kind of file, decodes it a piece
at a time, trims gapless files, and seeks. */
const IN_START: i32 = 65536;
const IN_MAX: i32 = 67108864;
const PCM_FRAMES: i32 = 4096;
const HOLD_MAX: i32 = 4096;
const SCAN: i32 = 65536;
const JUNK_MAX: i32 = 4194304;
const M4A_PACKET_MAX: i32 = 16384;
const OGG_HOLD_MAX: i32 = 262144;

/* the window on the file, to begin with */

/* and the most it may grow to hold one frame */

/* samples per channel decoded per round */

/* most samples kept back for an MP3 file's padding */

/* bytes read at a time when walking frame headers */

/* bytes that may come before the first frame */

/* bytes of the biggest M4A packet read (AAC allows 768 per channel) */

/* samples held, read in order, until a page says where they lie */

/* The shape of the sound of one Ogg stream. */
#[repr(C)]
#[derive(Copy, Clone)]
struct ogg_shape {
    rate: i32,
    channels: i32,
    bits: i32,
    mask: u32,
}

/* One stream of a chained Ogg file read at random. */
#[repr(C)]
#[derive(Copy, Clone)]
struct ogg_stream {
    ok: bool,
    /* it can be played */
    shape: ogg_shape,
    first: i64,
    /* where the first sound decoded from its start lies */
    start: i64,
    /* where the sound played starts */
    play: u64,
    /* samples it plays; UINT64_MAX when not known */
    before: u64,
}

/* samples of the streams played before it */
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahreader {
    read: ahreader_read_fn,
    user: *mut c_void,
    size: u64,
    base: u64,
    /* where the file proper starts, past a tag in front */
    info: ahreader_info,
    input: *mut u8,
    /* a window on the file: in[0] lies in_off bytes in */
    in_cap: usize,
    in_len: usize,
    in_pos: usize,
    in_off: u64,
    junk_left: u64,
    /* bytes that may still pass without sound */
    pcm: *mut f32,
    /* decoded, not yet given out */
    pcm_cap: usize,
    pcm_len: usize,
    pcm_pos: usize,
    /* in samples per channel */
    skip: u64,
    /* samples to drop before the next one given out */
    left: u64,
    /* samples still to give, when the file says */
    hold: usize,
    /* samples kept back until the end is known: they are
    dropped there (the padding of an MP3 file) */
    ended: bool,
    mp3: *mut ahmp3_decoder,
    aac: *mut ahaac_decoder,
    flac: *mut ahflac_decoder,
    wav: *mut ahwav_decoder,
    alac: *mut ahalac_decoder,
    vorbis: *mut ahvorbis_decoder,
    opus: *mut ahopus_decoder,
    m4a: *mut ahm4a,
    ogg: *mut ahogg,
    ogg_lost: bool,
    /* Ogg: after a seek, where the sound decoded lies is
    not known until a page states it */
    ogg_first: i64,
    /* where the first sound decoded from the start lies */
    ogg_start: i64,
    /* where the sound played starts */
    ogg_target: i64,
    /* where a seek is to land */
    opus_pre_skip: i64,
    /* Opus: samples the header says to drop at the start */
    in_order: bool,
    /* opened with ahreader_open_stream */
    follow: bool,
    /* ahreader_follow_changes */
    ogg_changed: bool,
    /* the decoder is at a stream the info does not
    describe yet: it does from the next read on */
    ogg_over: bool,
    /* no further stream of a chain is to be played */
    ogg_waiting: bool,
    /* the sound ended at a stream of another shape;
    ahreader_follow_changes lets it go on */
    dec: ogg_shape,
    /* the sound the decoder gives */
    ogg_packet_max: usize,
    /* samples per channel in the biggest packet */
    ogg_place: i64,
    /* in order: the granule position at the end of the
    sound decoded; -1 until a page states one */
    ogg_held: usize,
    /* in order: samples decoded before then, kept in
    pcm after pcm_len */
    streams: *mut ogg_stream,
    /* read at random: the chain's streams */
    nstreams: i32,
    nfollowed: i32,
    ogg_cur: i32,
    comments: *mut u8,
    /* the comment header of the stream shown */
    comments_bytes: usize,
    ints: *mut i32,
    /* FLAC's and ALAC's whole numbers */
    packet: *mut u8,
    /* one M4A packet */
    packet_cap: usize,
    next_packet: u64,
    packet_samples: u64,
    /* M4A: per channel in a full packet */
    play_total: u64,
    /* M4A: samples to play in all */
    first_frame: u64,
    /* where the first frame of sound starts */
    frame_samples: i32,
    /* samples per frame (MPEG audio, ADTS) */
    lead: u64,
    /* samples the decoder gives before the music starts */
    no_walk: bool,
    /* frames do not state their size (free format) */
    scan: *mut u8,
    /* a second window, for walking frame headers */
    scan_off: u64,
    scan_len: usize,
}

/* ---- reading the file ---------------------------------------------------------- */
unsafe fn read_at(r: *mut ahreader, off: u64, buf: *mut c_void, n: usize) -> usize {
    let mut got: usize = 0usize;
    while (got < n) && (off.wrapping_add(got as u64) < (*r).size) {
        let mut want: usize = n.wrapping_sub(got);
        if (want as u64) > (*r).size.wrapping_sub(off).wrapping_sub(got as u64) {
            want = (*r).size.wrapping_sub(off).wrapping_sub(got as u64) as usize;
        }
        let k: usize = (*r).read.unwrap()(
            (*r).user,
            off.wrapping_add(got as u64),
            (buf as *mut u8).wrapping_add(got) as *mut c_void,
            want,
        );
        if (k == 0) || (k > want) {
            break;
        }
        got = got.wrapping_add(k);
    }
    got
}

unsafe fn set_window(r: *mut ahreader, off: u64) {
    (*r).in_off = off;
    (*r).in_len = {
        let slot = &raw mut (*r).in_pos;
        *slot = 0usize;
        *slot
    };
}

/* Brings more of the file into the window. False when the window cannot
take a frame that big. */
unsafe fn refill(r: *mut ahreader) -> bool {
    if (*r).in_pos != 0 {
        memmove(
            (*r).input as *mut c_void,
            (*r).input.wrapping_add((*r).in_pos) as *const c_void,
            (*r).in_len.wrapping_sub((*r).in_pos),
        );
        ({
            let slot = &raw mut (*r).in_off;
            *slot = (*slot).wrapping_add((*r).in_pos as u64);
        });
        ({
            let slot = &raw mut (*r).in_len;
            *slot = (*slot).wrapping_sub((*r).in_pos);
        });
        (*r).in_pos = 0usize;
    }
    if (*r).in_len == (*r).in_cap {
        if (*r).in_cap >= (IN_MAX as usize) {
            return false;
        }
        let grown: *mut u8 =
            realloc((*r).input as *mut c_void, (*r).in_cap.wrapping_mul(2usize)) as *mut u8;
        if grown.is_null() {
            return false;
        }
        (*r).input = grown;
        ({
            let slot = &raw mut (*r).in_cap;
            *slot = (*slot).wrapping_mul(2usize);
        });
    }
    let n: usize = read_at(
        r,
        (*r).in_off.wrapping_add((*r).in_len as u64),
        (*r).input.wrapping_add((*r).in_len) as *mut c_void,
        (*r).in_cap.wrapping_sub((*r).in_len),
    );

    /* A file shorter than was said ends where reading stops. */
    if n == 0 {
        (*r).size = (*r).in_off.wrapping_add((*r).in_len as u64);
    }
    ({
        let slot = &raw mut (*r).in_len;
        *slot = (*slot).wrapping_add(n);
    });
    true
}

/* A few bytes of the file at any place, for walking frame headers. */
unsafe fn peek(r: *mut ahreader, off: u64, n: usize) -> *const u8 {
    if (off > (*r).size) || ((n as u64) > (*r).size.wrapping_sub(off)) {
        return std::ptr::null();
    }
    if (off < (*r).scan_off)
        || (off.wrapping_add(n as u64) > (*r).scan_off.wrapping_add((*r).scan_len as u64))
    {
        if ((*r).scan).is_null() {
            (*r).scan = malloc(SCAN as usize) as *mut u8;
        }
        if ((*r).scan).is_null() {
            return std::ptr::null();
        }
        (*r).scan_off = off;
        (*r).scan_len = read_at(r, off, (*r).scan as *mut c_void, SCAN as usize);
        if (*r).scan_len < n {
            return std::ptr::null();
        }
    }
    (*r).scan
        .wrapping_offset(off.wrapping_sub((*r).scan_off) as isize) as *const u8
}

/* ---- decoding -------------------------------------------------------------------- */

/* Takes in `n` samples per channel just decoded to the end of pcm. */
unsafe fn append(r: *mut ahreader, mut n: usize) {
    let channels: usize = (*r).info.channels as usize;
    let at: *mut f32 = (*r).pcm.wrapping_add((*r).pcm_len.wrapping_mul(channels));
    if (*r).skip != 0 {
        let drop: usize = if (*r).skip < (n as u64) {
            (*r).skip as usize
        } else {
            n
        };
        memmove(
            at as *mut c_void,
            at.wrapping_add(drop.wrapping_mul(channels)) as *const c_void,
            n.wrapping_sub(drop)
                .wrapping_mul(channels)
                .wrapping_mul(size_of::<f32>()),
        );
        ({
            let slot = &raw mut (*r).skip;
            *slot = (*slot).wrapping_sub(drop as u64);
        });
        n = n.wrapping_sub(drop);
    }
    ({
        let slot = &raw mut (*r).pcm_len;
        *slot = (*slot).wrapping_add(n);
    });
}

/* Decodes the next packet of an M4A file. A packet that cannot be read or
decoded plays as silence, so that the sound after it keeps its place. */
unsafe fn decode_packet(r: *mut ahreader) -> bool {
    let info: *const ahm4a_info = ahm4a_get_info((*r).m4a as *const ahm4a);
    if (*r).next_packet >= (*info).packets {
        return false;
    }
    let channels: usize = (*r).info.channels as usize;
    let mut frame: usize = (*r).packet_samples as usize;
    let at: *mut f32 = (*r).pcm.wrapping_add((*r).pcm_len.wrapping_mul(channels));
    let mut n: i32 = 0;
    let bytes: usize = ahm4a_read_packet(
        (*r).m4a as *const ahm4a,
        {
            let slot = &raw mut (*r).next_packet;
            let prev = *slot;
            *slot = prev.wrapping_add(1);
            prev
        },
        (*r).packet,
        (*r).packet_cap,
    );
    if !((*r).alac).is_null() {
        if ((bytes != 0)
            && ahalac_decode_packet(
                (*r).alac,
                (*r).packet as *const u8,
                bytes,
                (*r).ints,
                frame.wrapping_mul(channels),
                (&raw mut n),
            ))
            && (n != 0)
        {
            ahalac_to_float(
                (*r).ints as *const i32,
                at,
                (n as usize).wrapping_mul(channels),
                (*r).info.bits,
            );
            frame = n as usize;
        } else {
            memset(
                at as *mut c_void,
                0,
                frame.wrapping_mul(channels).wrapping_mul(size_of::<f32>()),
            );
        }
        append(r, frame);
        return true;
    }
    let mut fr: ahaac_frame = std::mem::zeroed();
    if ((((bytes == 0)
        || (!ahaac_decode_packet(
            (*r).aac,
            (*r).packet as *const u8,
            bytes,
            at,
            (&raw mut n),
            (&raw mut fr),
        )))
        || (n == 0))
        || (fr.channels != (*r).info.channels))
        || (fr.sample_rate != (*r).info.sample_rate)
    {
        memset(
            at as *mut c_void,
            0,
            (1024usize)
                .wrapping_mul(channels)
                .wrapping_mul(size_of::<f32>()),
        );
    }
    append(r, 1024usize);
    true
}

/* Decodes one FLAC frame that came as an Ogg packet. Returns the samples
per channel it gave, as floats at `at`, which has room for `room`. */
unsafe fn ogg_flac_frame(
    r: *mut ahreader,
    data: *const u8,
    bytes: usize,
    at: *mut f32,
    mut room: usize,
) -> usize {
    let channels: usize = (*r).dec.channels as usize;
    let mut total: usize = 0usize;
    let mut pos: usize = 0usize;
    if room > (*r).ogg_packet_max {
        room = (*r).ogg_packet_max;
    }

    /* what ints holds */
    {
        loop {
            let mut n: i32 = 0;
            let used: usize = ahflac_decode(
                (*r).flac,
                data.wrapping_add(pos),
                bytes.wrapping_sub(pos),
                true,
                (*r).ints.wrapping_add(total.wrapping_mul(channels)),
                room.wrapping_sub(total).wrapping_mul(channels),
                (&raw mut n),
                std::ptr::null_mut(),
            );
            pos = pos.wrapping_add(used);
            total = total.wrapping_add(n as usize);
            if ((used == 0) && (n == 0)) || (total == room) {
                break;
            }
        }
    }
    ahflac_to_float(
        (*r).ints as *const i32,
        at,
        total.wrapping_mul(channels),
        (*r).dec.bits,
    );
    total
}

/* Where the first sound decoded from an Ogg stream's start lies: what is
decoded up to the first page that states a place (`granule`, from a page
that `last` says ends the stream), `got` samples, ends there. A stream
whose first such page is also its last states only where it ends; Opus
then still works back from it when it states more than it holds (RFC
7845 section 4.5). No such page: 0. */
unsafe fn ogg_first_place(opus: bool, granule: i64, got: i64, last: bool) -> i64 {
    if granule < 0i64 {
        return 0i64;
    }
    if (!last) || (opus && (granule > got)) {
        return granule - got;
    }
    0i64
}

/* Where the sound played starts: not before 0, and for Opus past the
header's pre-skip. */
unsafe fn ogg_start_place(first: i64, opus: bool, pre_skip: i64) -> i64 {
    let mut start: i64 = if first > 0i64 { first } else { 0i64 };
    if opus && ((first + pre_skip) > start) {
        start = first + pre_skip;
    }
    start
}

/* In order: room in pcm for one more packet after those held. False when
no more may be held. */
unsafe fn ogg_room(r: *mut ahreader) -> bool {
    let need: usize = (*r)
        .pcm_len
        .wrapping_add((*r).ogg_held)
        .wrapping_add((*r).ogg_packet_max);
    if need <= (*r).pcm_cap {
        return true;
    }
    if (*r).ogg_held >= (OGG_HOLD_MAX as usize) {
        return false;
    }
    let cap: usize = if (*r).pcm_cap.wrapping_mul(2usize) > need {
        (*r).pcm_cap.wrapping_mul(2usize)
    } else {
        need
    };
    let grown: *mut f32 = realloc(
        (*r).pcm as *mut c_void,
        cap.wrapping_mul((*r).dec.channels as usize)
            .wrapping_mul(size_of::<f32>()),
    ) as *mut f32;
    if grown.is_null() {
        return false;
    }
    (*r).pcm = grown;
    (*r).pcm_cap = cap;
    true
}

/* In order: where the sound held lies is now known from a page (granule;
`last`: the stream's last page), or never will be (-1). What lies before
the start goes, and after the end; the rest is let out. */
unsafe fn ogg_settle(r: *mut ahreader, granule: i64, last: bool) {
    let opus: bool = !std::ptr::eq((*r).opus, std::ptr::null_mut());
    let got: i64 = (*r).ogg_held as i64;
    let first: i64 = ogg_first_place(opus, granule, got, last);
    let start: i64 = ogg_start_place(first, opus, (*r).opus_pre_skip);
    let mut end: i64 = first + got;
    if ((granule >= 0i64) && last) && (granule < end) {
        end = granule;
    }
    let from: i64 = start - first;
    let to: i64 = end - first;
    let channels: usize = (*r).dec.channels as usize;
    if from < to {
        let kept: usize = (to - from) as usize;
        memmove(
            (*r).pcm.wrapping_add((*r).pcm_len.wrapping_mul(channels)) as *mut c_void,
            (*r).pcm.wrapping_add(
                (*r).pcm_len
                    .wrapping_add(from as usize)
                    .wrapping_mul(channels),
            ) as *const c_void,
            kept.wrapping_mul(channels).wrapping_mul(size_of::<f32>()),
        );
        ({
            let slot = &raw mut (*r).pcm_len;
            *slot = (*slot).wrapping_add(kept);
        });
    }
    if from > got {
        (*r).skip = (from - got) as u64;
    }

    /* the start lies further on */
    (*r).ogg_held = 0usize;
    (*r).ogg_place = if granule >= 0i64 {
        granule
    } else {
        first + got
    };
}

/* In order: lets out the first `keep` of the samples held from a stream's
last page; the rest go. */
unsafe fn ogg_let_out(r: *mut ahreader, keep: usize) {
    let held: usize = (*r).ogg_held;
    (*r).ogg_held = 0usize;
    append(r, if keep < held { keep } else { held });
}

/* Decodes the next packet of an Ogg file. After a seek the place of the
sound is not known until a page states it; what comes before goes. Read
in order, the sound at a stream's start is held until a page says where
it lies, and the stream's last page says where it ends. */
unsafe fn decode_ogg(r: *mut ahreader) -> bool {
    let mut data: *const u8 = std::ptr::null();
    let mut bytes: usize = 0;
    let mut granule: i64 = 0;
    let channels: usize = (*r).dec.channels as usize;
    let holding: bool = (*r).in_order && ((*r).ogg_place < 0i64);
    if ((*r).in_order && ((*r).ogg_held != 0)) && (!ogg_room(r)) {
        if holding {
            ogg_settle(r, -1_i64, false);
        } else {
            ogg_let_out(r, (*r).ogg_held);
        }
        return true;
    }
    if !ahogg_packet(
        (*r).ogg,
        (&raw mut data),
        (&raw mut bytes),
        (&raw mut granule),
    ) {
        /* A stream that ends before a page says where its sound lies or
        ends plays what was held. */
        if (*r).in_order && ((*r).ogg_held != 0) {
            if holding {
                ogg_settle(r, -1_i64, false);
            } else {
                ogg_let_out(r, (*r).ogg_held);
            }
            return true;
        }
        return false;
    }
    let at: *mut f32 = (*r).pcm.wrapping_add(
        (*r).pcm_len
            .wrapping_add((*r).ogg_held)
            .wrapping_mul(channels),
    );
    let mut n: i32 = 0;
    if !((*r).vorbis).is_null() {
        ahvorbis_decode_packet((*r).vorbis, data, bytes, at, (&raw mut n));
    } else {
        if !((*r).opus).is_null() {
            ahopus_decode_packet((*r).opus, data, bytes, at, (&raw mut n));
        } else {
            n = ogg_flac_frame(
                r,
                data,
                bytes,
                at,
                (*r).pcm_cap
                    .wrapping_sub((*r).pcm_len)
                    .wrapping_sub((*r).ogg_held),
            ) as i32;
        }
    }
    if (*r).ogg_lost {
        if granule >= 0i64 {
            (*r).ogg_lost = false;
            (*r).skip = if (*r).ogg_target > granule {
                ((*r).ogg_target - granule) as u64
            } else {
                0u64
            };
        }
        return true;
    }
    if !(*r).in_order {
        append(r, n as usize);
        return true;
    }
    let last: bool = ahogg_last_page((*r).ogg as *const ahogg);
    if holding {
        ({
            let slot = &raw mut (*r).ogg_held;
            *slot = (*slot).wrapping_add(n as usize);
        });
        if granule >= 0i64 {
            ogg_settle(r, granule, last);
        }
        return true;
    }
    if last {
        /* The stream's last page: its packets are held until the one that
        says where the sound ends, which may cut more than one. */
        ({
            let slot = &raw mut (*r).ogg_held;
            *slot = (*slot).wrapping_add(n as usize);
        });
        if granule < 0i64 {
            return true;
        }
        let keep: i64 = granule - (*r).ogg_place;
        (*r).ogg_place = granule;
        ogg_let_out(r, if keep > 0i64 { keep as usize } else { 0usize });
        return true;
    }
    (*r).ogg_place = if granule >= 0i64 {
        granule
    } else {
        (*r).ogg_place + (n as i64)
    };
    append(r, n as usize);
    true
}

/* Decodes a little more into pcm. False at the end of the file. `fr_mp3`
and `fr_aac` (optional) get the frame that gave sound. */
unsafe fn decode_more(
    r: *mut ahreader,
    fr_mp3: *mut ahmp3_frame,
    fr_aac: *mut ahaac_frame,
) -> bool {
    if (*r).pcm_pos != 0 {
        let channels: usize = (if (*r).info.channels != 0 {
            (*r).info.channels
        } else {
            8
        }) as usize;
        memmove(
            (*r).pcm as *mut c_void,
            (*r).pcm.wrapping_add((*r).pcm_pos.wrapping_mul(channels)) as *const c_void,
            (*r).pcm_len
                .wrapping_sub((*r).pcm_pos)
                .wrapping_mul(channels)
                .wrapping_mul(size_of::<f32>()),
        );
        ({
            let slot = &raw mut (*r).pcm_len;
            *slot = (*slot).wrapping_sub((*r).pcm_pos);
        });
        (*r).pcm_pos = 0usize;
    }
    if !((*r).m4a).is_null() {
        return decode_packet(r);
    }
    if !((*r).ogg).is_null() {
        return decode_ogg(r);
    }
    {
        loop {
            let data: *const u8 = (*r).input.wrapping_add((*r).in_pos) as *const u8;
            let have: usize = (*r).in_len.wrapping_sub((*r).in_pos);
            let mut used: usize = 0usize;
            let mut room: usize = (*r).pcm_cap.wrapping_sub((*r).pcm_len);
            let eof: bool = (*r).in_off.wrapping_add((*r).in_len as u64) >= (*r).size;

            /* Before the first frame the channel count is not known: the buffer
            has room for the most there can be. */
            let channels: usize = (if (*r).info.channels != 0 {
                (*r).info.channels
            } else {
                8
            }) as usize;
            let at: *mut f32 = (*r).pcm.wrapping_add((*r).pcm_len.wrapping_mul(channels));
            let mut n: i32 = 0;
            if !((*r).mp3).is_null() {
                let mut fr: ahmp3_frame = std::mem::zeroed();
                used = ahmp3_decode((*r).mp3, data, have, eof, at, (&raw mut n), (&raw mut fr));

                /* A frame of another shape than the file's first is left out. */
                if ((n != 0) && ((*r).info.channels != 0))
                    && ((fr.channels != (*r).info.channels)
                        || (fr.sample_rate != (*r).info.sample_rate))
                {
                    n = 0;
                }
                if (n != 0) && (!fr_mp3.is_null()) {
                    (*fr_mp3) = fr;
                }
            } else {
                if !((*r).aac).is_null() {
                    let mut fr: ahaac_frame = std::mem::zeroed();
                    used = ahaac_decode((*r).aac, data, have, eof, at, (&raw mut n), (&raw mut fr));
                    if ((n != 0) && ((*r).info.channels != 0))
                        && ((fr.channels != (*r).info.channels)
                            || (fr.sample_rate != (*r).info.sample_rate))
                    {
                        n = 0;
                    }
                    if (n != 0) && (!fr_aac.is_null()) {
                        (*fr_aac) = fr;
                    }
                } else {
                    if !((*r).flac).is_null() {
                        let mut f: ahflac_format = std::mem::zeroed();
                        if room > (PCM_FRAMES as usize) {
                            room = PCM_FRAMES as usize;
                        }
                        used = ahflac_decode(
                            (*r).flac,
                            data,
                            have,
                            eof,
                            (*r).ints,
                            room.wrapping_mul(channels),
                            (&raw mut n),
                            (&raw mut f),
                        );
                        if n != 0 {
                            ahflac_to_float(
                                (*r).ints as *const i32,
                                at,
                                (n as usize).wrapping_mul(f.channels as usize),
                                f.bits,
                            );
                        }
                        if !(ahflac_decoder_error((*r).flac as *const ahflac_decoder)).is_null() {
                            return false;
                        }
                    } else {
                        used = ahwav_decode(
                            (*r).wav,
                            data,
                            have,
                            eof,
                            at,
                            room.wrapping_mul(channels),
                            (&raw mut n),
                            std::ptr::null_mut(),
                        );
                        if !(ahwav_decoder_error((*r).wav as *const ahwav_decoder)).is_null() {
                            return false;
                        }
                    }
                }
            }
            ({
                let slot = &raw mut (*r).in_pos;
                *slot = (*slot).wrapping_add(used);
            });
            if n != 0 {
                append(r, n as usize);
                return true;
            }
            if used != 0 {
                if (used as u64) > (*r).junk_left {
                    return false;
                }
                ({
                    let slot = &raw mut (*r).junk_left;
                    *slot = (*slot).wrapping_sub(used as u64);
                });
                continue;
            }
            if eof || (!refill(r)) {
                return false;
            }
        }
    }
}

/* ---- walking frames -------------------------------------------------------------- */

/* Steps over the frames of an MPEG audio or ADTS file from the first one,
by the size each header states. True when frame `want` was reached:
*offset is where it starts. False at the end of the file: *count is the
number of frames there are. */
unsafe fn walk_frames(r: *mut ahreader, want: u64, offset: *mut u64, count: *mut u64) -> bool {
    let mut off: u64 = (*r).first_frame;
    let mut n: u64 = 0u64;
    let mut junk: u64 = 0u64;
    let adts: bool = ((*r).info.kind as u32) == (AHREADER_AAC as u32);
    while n < want {
        let p: *const u8 = peek(r, off, (if adts { 7 } else { 4 }) as usize);
        if p.is_null() {
            break;
        }
        let mut bytes: usize = 0usize;
        if adts {
            if (((*p) as i32) == 255) && ((((*p.add(1)) as i32) & 246) == 240) {
                bytes = ((((((*p.add(3)) as i32) & 3) as usize) << 11)
                    | (((*p.add(4)) as usize) << 3))
                    | ((((*p.add(5)) as i32) >> 5) as usize);
            }
            if bytes < 7usize {
                bytes = 0usize;
            }
        } else {
            let mut fr: ahmp3_frame = std::mem::zeroed();
            if ahmp3_parse_header(p, 4usize, (&raw mut fr)) && (fr.frame_bytes > 0) {
                bytes = fr.frame_bytes as usize;
            }
        }
        if bytes == 0 {
            /* Not a frame: a tag or damage. Look for the next one. */
            off = off.wrapping_add(1);
            if ({
                let slot = &raw mut junk;
                let prev = *slot;
                *slot = prev.wrapping_add(1);
                *slot
            }) > (IN_MAX as u64)
            {
                break;
            }
            continue;
        }
        off = off.wrapping_add(bytes as u64);
        n = n.wrapping_add(1);
    }
    if !count.is_null() {
        (*count) = n;
    }
    if n < want {
        return false;
    }
    (*offset) = off;
    true
}

/* ---- opening ---------------------------------------------------------------------- */
unsafe extern "C" fn m4a_read(
    user: *mut c_void,
    offset: u64,
    buffer: *mut c_void,
    bytes: usize,
) -> usize {
    let r: *mut ahreader = user as *mut ahreader;
    read_at(r, (*r).base.wrapping_add(offset), buffer, bytes)
}

/* Apple Lossless in an M4A file: every packet stands alone, and the
settings say all there is to know. */
unsafe fn open_alac(r: *mut ahreader) -> *const std::ffi::c_char {
    let info: *const ahm4a_info = ahm4a_get_info((*r).m4a as *const ahm4a);
    let mut f: ahalac_format = std::mem::zeroed();
    (*r).alac = ahalac_decoder_new();
    if ((*r).alac).is_null() {
        return c"out of memory".as_ptr();
    }
    if !ahalac_decoder_configure(
        (*r).alac,
        (*info).config,
        (*info).config_bytes,
        (&raw mut f),
    ) {
        return ahalac_decoder_error((*r).alac as *const ahalac_decoder);
    }
    let frame: usize = f.frame_samples as usize;
    let channels: usize = f.channels as usize;

    /* The biggest packet an encoder makes is the samples as they are, plus
    a few bytes; a bigger one, which only a damaged index claims, plays
    as silence. */
    let biggest: u64 = (frame as u64)
        .wrapping_mul(channels as u64)
        .wrapping_mul(5u64)
        .wrapping_add(64usize.wrapping_mul(channels) as u64)
        .wrapping_add(64u64);
    (*r).packet_cap = ((if ((*info).max_packet_bytes as u64) < biggest {
        (*info).max_packet_bytes as u64
    } else {
        biggest
    }) as usize)
        .wrapping_add(1usize);
    (*r).packet = malloc((*r).packet_cap) as *mut u8;
    (*r).ints = malloc(frame.wrapping_mul(channels).wrapping_mul(size_of::<i32>())) as *mut i32;
    (*r).pcm_cap = 2usize.wrapping_mul(frame);
    (*r).pcm = malloc(
        (*r).pcm_cap
            .wrapping_mul(channels)
            .wrapping_mul(size_of::<f32>()),
    ) as *mut f32;
    if (((*r).packet).is_null() || ((*r).ints).is_null()) || ((*r).pcm).is_null() {
        return c"out of memory".as_ptr();
    }

    /* A file whose first packets do not decode holds no sound to speak of. */
    let mut n: i32 = 0;
    {
        let mut i: u64 = 0u64;
        while ((i < (*info).packets) && (i < 16u64)) && (n == 0) {
            let bytes: usize =
                ahm4a_read_packet((*r).m4a as *const ahm4a, i, (*r).packet, (*r).packet_cap);
            if bytes != 0 {
                ahalac_decode_packet(
                    (*r).alac,
                    (*r).packet as *const u8,
                    bytes,
                    (*r).ints,
                    frame.wrapping_mul(channels),
                    (&raw mut n),
                );
            }
            i = i.wrapping_add(1);
        }
    }
    if n == 0 {
        return c"the M4A file holds no sound that could be decoded".as_ptr();
    }
    (*r).info.kind = AHREADER_ALAC;
    (*r).info.name = c"ALAC".as_ptr();
    (*r).info.sample_rate = f.sample_rate;
    (*r).info.channels = f.channels;
    (*r).info.channel_mask = f.channel_mask;
    (*r).info.bits = f.bits;
    (*r).packet_samples = frame as u64;
    let mut delay: u64 = (*info).delay as u64;
    let mut samples: u64 = (*info).samples;
    let decoded: u64 = (*info).packets.wrapping_mul(frame as u64);
    if ((*info).timescale > 0u32) && ((*info).timescale != (f.sample_rate as u32)) {
        delay = delay.wrapping_mul(f.sample_rate as u64) / ((*info).timescale as u64);
        samples = samples.wrapping_mul(f.sample_rate as u64) / ((*info).timescale as u64);
    }
    if delay > decoded {
        delay = decoded;
    }
    if (samples == 0) || (samples > decoded.wrapping_sub(delay)) {
        samples = decoded.wrapping_sub(delay);
    }
    (*r).lead = {
        let slot = &raw mut (*r).skip;
        *slot = delay;
        *slot
    };
    (*r).play_total = {
        let slot = &raw mut (*r).left;
        *slot = samples;
        *slot
    };
    (*r).info.samples = samples;
    (*r).info.samples_exact = true;
    std::ptr::null()
}

unsafe fn open_m4a(r: *mut ahreader) -> *const std::ffi::c_char {
    let mut error: *const std::ffi::c_char = std::ptr::null();
    (*r).m4a = ahm4a_open(
        Some(m4a_read),
        r as *mut c_void,
        (*r).size.wrapping_sub((*r).base),
        (&raw mut error),
    );
    if ((*r).m4a).is_null() {
        return if !error.is_null() {
            error
        } else {
            c"not an M4A file that can be read".as_ptr()
        };
    }
    let info: *const ahm4a_info = ahm4a_get_info((*r).m4a as *const ahm4a);
    if ((*info).codec as u32) == (AHM4A_ALAC as u32) {
        return open_alac(r);
    }
    (*r).aac = ahaac_decoder_new();

    /* No real AAC packet comes near this; a bigger one, which only a
    damaged index claims, plays as silence. */
    (*r).packet_cap = ((if (*info).max_packet_bytes < M4A_PACKET_MAX {
        (*info).max_packet_bytes
    } else {
        M4A_PACKET_MAX
    }) as usize)
        .wrapping_add(1usize);
    (*r).packet = malloc((*r).packet_cap) as *mut u8;
    (*r).pcm_cap = (2 * 1024) as usize;
    (*r).pcm = malloc(
        (*r).pcm_cap
            .wrapping_mul(2usize)
            .wrapping_mul(size_of::<f32>()),
    ) as *mut f32;
    if (((*r).aac).is_null() || ((*r).packet).is_null()) || ((*r).pcm).is_null() {
        return c"out of memory".as_ptr();
    }
    if !ahaac_decoder_configure((*r).aac, (*info).config, (*info).config_bytes) {
        let why: *const std::ffi::c_char = ahaac_decoder_error((*r).aac as *const ahaac_decoder);
        return if !why.is_null() {
            why
        } else {
            c"an M4A file of a kind that is not supported".as_ptr()
        };
    }

    /* The first packet that decodes tells the shape of the sound (an
    HE-AAC file states the full rate but plays at half of it). */
    let mut fr: ahaac_frame = ahaac_frame {
        sample_rate: 0,
        channels: 0,
        samples: 0,
        frame_bytes: 0,
        sbr: false,
        ps: false,
    };
    let mut n: i32 = 0;
    {
        let mut i: u64 = 0u64;
        while ((i < (*info).packets) && (i < 16u64)) && (n == 0) {
            let bytes: usize =
                ahm4a_read_packet((*r).m4a as *const ahm4a, i, (*r).packet, (*r).packet_cap);
            if bytes != 0 {
                ahaac_decode_packet(
                    (*r).aac,
                    (*r).packet as *const u8,
                    bytes,
                    (*r).pcm,
                    (&raw mut n),
                    (&raw mut fr),
                );
            }
            i = i.wrapping_add(1);
        }
    }
    if n == 0 {
        let why: *const std::ffi::c_char = ahaac_decoder_error((*r).aac as *const ahaac_decoder);
        return if !why.is_null() {
            why
        } else {
            c"the M4A file holds no sound that could be decoded".as_ptr()
        };
    }

    /* Start over with a new decoder: the noise that fills AAC's noise bands
    then begins as it does for anyone decoding the file from its start. */
    ahaac_decoder_free((*r).aac);
    (*r).aac = ahaac_decoder_new();
    if ((*r).aac).is_null()
        || (!ahaac_decoder_configure((*r).aac, (*info).config, (*info).config_bytes))
    {
        return c"out of memory".as_ptr();
    }
    (*r).info.kind = AHREADER_M4A;
    (*r).info.name = c"M4A".as_ptr();
    (*r).packet_samples = 1024u64;
    (*r).info.sample_rate = fr.sample_rate;
    (*r).info.channels = fr.channels;
    (*r).info.half_rate = fr.sbr;
    (*r).info.parametric_stereo = fr.ps;

    /* The file counts in its own time units, which are not always samples
    at the rate the sound decodes at. */
    let mut delay: u64 = (*info).delay as u64;
    let mut samples: u64 = (*info).samples;
    if ((*info).timescale > 0u32) && ((*info).timescale != (fr.sample_rate as u32)) {
        delay = delay.wrapping_mul(fr.sample_rate as u64) / ((*info).timescale as u64);
        samples = samples.wrapping_mul(fr.sample_rate as u64) / ((*info).timescale as u64);
    }
    let decoded: u64 = (*info).packets.wrapping_mul(1024u64);
    if delay > decoded {
        delay = decoded;
    }
    if (samples == 0) || (samples > decoded.wrapping_sub(delay)) {
        samples = decoded.wrapping_sub(delay);
    }
    (*r).lead = {
        let slot = &raw mut (*r).skip;
        *slot = delay;
        *slot
    };
    (*r).play_total = {
        let slot = &raw mut (*r).left;
        *slot = samples;
        *slot
    };
    (*r).info.samples = samples;
    (*r).info.samples_exact = true;
    std::ptr::null()
}

/* Sets up a new decoder for the stream the Ogg reader is at, from its
headers, and room for its sound. Returns what went wrong, or NULL. */
unsafe fn ogg_decoder(r: *mut ahreader, s: *mut ogg_shape) -> *const std::ffi::c_char {
    ahvorbis_decoder_free((*r).vorbis);
    ahopus_decoder_free((*r).opus);
    ahflac_decoder_free((*r).flac);
    (*r).vorbis = std::ptr::null_mut();
    (*r).opus = std::ptr::null_mut();
    (*r).flac = std::ptr::null_mut();
    memset(s as *mut c_void, 0, size_of::<ogg_shape>());
    let oi: *const ahogg_info = ahogg_get_info((*r).ogg as *const ahogg);
    let mut data: *const u8 = std::ptr::null();
    let mut bytes: usize = 0;
    let mut most: usize = 0;
    if ((*oi).codec as u32) == (AHOGG_VORBIS as u32) {
        (*r).vorbis = ahvorbis_decoder_new();
        if ((*r).vorbis).is_null() {
            return c"out of memory".as_ptr();
        }
        let mut f: ahvorbis_format = ahvorbis_format {
            sample_rate: 0,
            channels: 0,
            channel_mask: 0,
            block_short: 0,
            block_long: 0,
            bitrate: 0,
        };
        for i in 0..3 {
            if (!ahogg_header(
                (*r).ogg as *const ahogg,
                i,
                (&raw mut data),
                (&raw mut bytes),
            )) || (!ahvorbis_decoder_header((*r).vorbis, data, bytes, (&raw mut f)))
            {
                let why: *const std::ffi::c_char =
                    ahvorbis_decoder_error((*r).vorbis as *const ahvorbis_decoder);
                return if !why.is_null() {
                    why
                } else {
                    c"the Vorbis headers are damaged".as_ptr()
                };
            }
        }
        (*s) = ogg_shape {
            rate: f.sample_rate,
            channels: f.channels,
            bits: 0,
            mask: f.channel_mask,
        };
        most = 4096usize;
    } else {
        if ((*oi).codec as u32) == (AHOGG_OPUS as u32) {
            (*r).opus = ahopus_decoder_new();
            if ((*r).opus).is_null() {
                return c"out of memory".as_ptr();
            }
            let mut f: ahopus_format = ahopus_format {
                sample_rate: 0,
                channels: 0,
                channel_mask: 0,
                pre_skip: 0,
                input_rate: 0,
                gain: 0,
                mapping_family: 0,
                streams: 0,
                coupled: 0,
            };
            if (!ahogg_header(
                (*r).ogg as *const ahogg,
                0,
                (&raw mut data),
                (&raw mut bytes),
            )) || (!ahopus_decoder_header((*r).opus, data, bytes, (&raw mut f)))
            {
                let why: *const std::ffi::c_char =
                    ahopus_decoder_error((*r).opus as *const ahopus_decoder);
                return if !why.is_null() {
                    why
                } else {
                    c"the Opus header is damaged".as_ptr()
                };
            }
            (*s) = ogg_shape {
                rate: f.sample_rate,
                channels: f.channels,
                bits: 0,
                mask: f.channel_mask,
            };
            (*r).opus_pre_skip = f.pre_skip as i64;
            most = 5760usize;
        } else {
            /* The first packet carries FLAC's own stream information block: hand
            the decoder that, as a FLAC file would start. */
            if (!ahogg_header(
                (*r).ogg as *const ahogg,
                0,
                (&raw mut data),
                (&raw mut bytes),
            )) || (bytes < 51usize)
            {
                return c"the Ogg FLAC headers are damaged".as_ptr();
            }
            let mut head: [u8; 42] = [
                102u8, 76u8, 97u8, 67u8, 128u8, 0u8, 0u8, 34u8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            ];
            memcpy(
                ((&raw mut head) as *mut u8).wrapping_offset(8_isize) as *mut c_void,
                data.wrapping_add(17) as *const c_void,
                34usize,
            );
            (*r).flac = ahflac_decoder_new();
            if ((*r).flac).is_null() {
                return c"out of memory".as_ptr();
            }
            let mut f: ahflac_format = ahflac_format {
                sample_rate: 0,
                channels: 0,
                bits: 0,
                max_block: 0,
                max_frame_bytes: 0,
                samples: 0,
            };
            let mut pos: usize = 0usize;
            let mut used: usize = 0;
            let mut n: i32 = 0;
            loop {
                used = ahflac_decode(
                    (*r).flac,
                    ((&raw mut head) as *mut u8).wrapping_add(pos) as *const u8,
                    size_of::<[u8; 42]>().wrapping_sub(pos),
                    false,
                    std::ptr::null_mut(),
                    0usize,
                    (&raw mut n),
                    (&raw mut f),
                );
                pos = pos.wrapping_add(used);
                if !((used != 0) && (pos < size_of::<[u8; 42]>())) {
                    break;
                }
            }
            if ((!(ahflac_decoder_error((*r).flac as *const ahflac_decoder)).is_null())
                || (f.sample_rate == 0))
                || (f.max_block <= 0)
            {
                return c"the Ogg FLAC headers are damaged".as_ptr();
            }
            (*s) = ogg_shape {
                rate: f.sample_rate,
                channels: f.channels,
                bits: f.bits,
                mask: 0u32,
            };
            most = f.max_block as usize;
        }
    }
    if ((*s).rate <= 0) || ((*s).channels <= 0) {
        return c"the Ogg file holds no sound".as_ptr();
    }
    let channels: usize = (*s).channels as usize;
    let pcm: *mut f32 = realloc(
        (*r).pcm as *mut c_void,
        2usize
            .wrapping_mul(most)
            .wrapping_mul(channels)
            .wrapping_mul(size_of::<f32>()),
    ) as *mut f32;
    if pcm.is_null() {
        return c"out of memory".as_ptr();
    }
    (*r).pcm = pcm;
    (*r).pcm_cap = 2usize.wrapping_mul(most);
    if !((*r).flac).is_null() {
        let ints: *mut i32 = realloc(
            (*r).ints as *mut c_void,
            most.wrapping_mul(channels).wrapping_mul(size_of::<i32>()),
        ) as *mut i32;
        if ints.is_null() {
            return c"out of memory".as_ptr();
        }
        (*r).ints = ints;
    }
    (*r).ogg_packet_max = most;
    (*r).dec = *s;
    std::ptr::null()
}

unsafe fn ogg_reset_decoder(r: *mut ahreader) {
    if !((*r).vorbis).is_null() {
        ahvorbis_decoder_reset((*r).vorbis);
    } else {
        if !((*r).opus).is_null() {
            ahopus_decoder_reset((*r).opus);
        } else {
            if !((*r).flac).is_null() {
                ahflac_decoder_reset((*r).flac);
            }
        }
    }
}

/* Read at random: where the sound of the stream the Ogg reader is at
starts, and how much it plays. Leaves the reader at its first sound
packet. False when it holds no sound that can be decoded. */
unsafe fn ogg_measure(r: *mut ahreader, st: *mut ogg_stream) -> bool {
    let oi: *const ahogg_info = ahogg_get_info((*r).ogg as *const ahogg);
    let mut data: *const u8 = std::ptr::null();
    let mut bytes: usize = 0;
    let mut got: i64 = 0i64;
    let mut granule: i64 = -1_i64;
    let mut any: bool = false;
    let mut last: bool = false;
    {
        let mut packets: i32 = 0;
        while (packets < 100000) && (granule < 0i64) {
            if !ahogg_packet(
                (*r).ogg,
                (&raw mut data),
                (&raw mut bytes),
                (&raw mut granule),
            ) {
                break;
            }
            last = ahogg_last_page((*r).ogg as *const ahogg);
            let mut n: i32 = 0;
            if !((*r).vorbis).is_null() {
                any = ((any as i32)
                    | (ahvorbis_decode_packet((*r).vorbis, data, bytes, (*r).pcm, (&raw mut n))
                        as i32))
                    != 0;
            } else {
                if !((*r).opus).is_null() {
                    any = ((any as i32)
                        | (ahopus_decode_packet((*r).opus, data, bytes, (*r).pcm, (&raw mut n))
                            as i32))
                        != 0;
                } else {
                    n = ogg_flac_frame(r, data, bytes, (*r).pcm, (*r).pcm_cap) as i32;
                }
            }
            got += n as i64;
            any = ((any as i32) | ((n > 0) as i32)) != 0;
            packets += 1;
        }
    }
    if !any {
        return false;
    }
    let opus: bool = !std::ptr::eq((*r).opus, std::ptr::null_mut());
    (*st).first = ogg_first_place(opus, granule, got, last);
    (*st).start = ogg_start_place((*st).first, opus, (*r).opus_pre_skip);
    (*st).play = u64::MAX;
    if (*oi).last_granule >= 0i64 {
        (*st).play = if (*oi).last_granule > (*st).start {
            ((*oi).last_granule - (*st).start) as u64
        } else {
            0u64
        };
    }

    /* And back to the start. */
    ahogg_seek((*r).ogg, -1_i64);
    ogg_reset_decoder(r);
    true
}

/* Read at random: the streams played, and the length of them all. Without
ahreader_follow_changes the sound ends where a stream of another shape
starts. */
unsafe fn ogg_totals(r: *mut ahreader) {
    let a: *const ogg_shape = (&raw mut (*(*r).streams).shape) as *const ogg_shape;
    let mut total: u64 = 0u64;
    let mut known: bool = true;
    (*r).nfollowed = (*r).nstreams;
    {
        let mut k: i32 = 0;
        while k < (*r).nstreams {
            let st: *mut ogg_stream = (&raw mut (*(*r).streams.wrapping_offset(k as isize)));
            (*st).before = total;
            if !(*st).ok {
                k += 1;
                continue;
            }
            let b: *const ogg_shape = (&raw mut (*st).shape) as *const ogg_shape;
            if (!(*r).follow)
                && (((((*a).rate != (*b).rate) || ((*a).channels != (*b).channels))
                    || ((*a).bits != (*b).bits))
                    || ((*a).mask != (*b).mask))
            {
                (*r).nfollowed = k;
                break;
            }
            if (*st).play == u64::MAX {
                known = false;
            } else {
                total = total.wrapping_add((*st).play);
            }
            k += 1;
        }
    }
    (*r).info.samples = if known { total } else { 0u64 };
    (*r).info.samples_exact = known;
}

/* Read at random: plays stream k from its start. */
unsafe fn ogg_begin(r: *mut ahreader, k: i32) {
    let st: *const ogg_stream =
        (&raw mut (*(*r).streams.wrapping_offset(k as isize))) as *const ogg_stream;
    (*r).ogg_cur = k;
    (*r).ogg_first = (*st).first;
    (*r).ogg_start = (*st).start;
    (*r).play_total = (*st).play;
    (*r).left = (*st).play;
    (*r).skip = ((*st).start - (*st).first) as u64;
    (*r).ogg_lost = false;
}

/* The info describes the stream the decoder is at, from now on. */
unsafe fn ogg_show(r: *mut ahreader) {
    let oi: *const ahogg_info = ahogg_get_info((*r).ogg as *const ahogg);
    (*r).info.kind = if ((*oi).codec as u32) == (AHOGG_VORBIS as u32) {
        AHREADER_VORBIS
    } else {
        if ((*oi).codec as u32) == (AHOGG_OPUS as u32) {
            AHREADER_OPUS
        } else {
            AHREADER_OGG_FLAC
        }
    };
    (*r).info.name = if ((*oi).codec as u32) == (AHOGG_VORBIS as u32) {
        c"Vorbis".as_ptr()
    } else {
        if ((*oi).codec as u32) == (AHOGG_OPUS as u32) {
            c"Opus".as_ptr()
        } else {
            c"Ogg FLAC".as_ptr()
        }
    };
    (*r).info.sample_rate = (*r).dec.rate;
    (*r).info.channels = (*r).dec.channels;
    (*r).info.channel_mask = (*r).dec.mask;
    (*r).info.bits = (*r).dec.bits;
    (*r).info.stream = (*oi).stream;

    /* The comments: Vorbis's and Opus's second header; for FLAC the block
    of them, which the mapping puts right after the first packet. */
    free((*r).comments as *mut c_void);
    (*r).comments = std::ptr::null_mut();
    (*r).comments_bytes = 0usize;
    let mut data: *const u8 = std::ptr::null();
    let mut bytes: usize = 0;
    for i in 1..3 {
        if !ahogg_header(
            (*r).ogg as *const ahogg,
            i,
            (&raw mut data),
            (&raw mut bytes),
        ) {
            break;
        }
        if (((*oi).codec as u32) == (AHOGG_FLAC as u32))
            && ((bytes == 0) || ((((*data) as i32) & 127) != 4))
        {
            continue;
        }
        (*r).comments = malloc(if bytes != 0 { bytes } else { 1usize }) as *mut u8;
        if !((*r).comments).is_null() {
            memcpy((*r).comments as *mut c_void, data as *const c_void, bytes);
            (*r).comments_bytes = bytes;
        }
        break;
    }
    (*r).ogg_changed = false;
}

/* The stream played has ended: sets up the next one of the chain to play.
False when there is none. */
unsafe fn ogg_next(r: *mut ahreader) -> bool {
    if (*r).ogg_over {
        return false;
    }
    let mut moved: bool = false;
    if (*r).in_order {
        while !moved {
            /* Waiting, the decoder is at that stream already. */
            if !(*r).ogg_waiting {
                if !ahogg_next_stream((*r).ogg) {
                    break;
                }
                let mut s: ogg_shape = std::mem::zeroed();
                if !(ogg_decoder(r, (&raw mut s))).is_null() {
                    continue;
                }
            }

            /* damaged: on to the next */
            let s: *const ogg_shape = (&raw mut (*r).dec) as *const ogg_shape;
            (*r).ogg_waiting = (!(*r).follow)
                && (((((*s).rate != (*r).info.sample_rate)
                    || ((*s).channels != (*r).info.channels))
                    || ((*s).bits != (*r).info.bits))
                    || ((*s).mask != (*r).info.channel_mask));
            if (*r).ogg_waiting {
                break;
            }
            (*r).ogg_place = -1_i64;
            (*r).ogg_held = 0usize;
            (*r).skip = 0u64;
            (*r).left = u64::MAX;
            moved = true;
        }
    } else {
        {
            let mut k: i32 = (*r).ogg_cur + 1;
            while (k < (*r).nfollowed) && (!moved) {
                let mut s: ogg_shape = std::mem::zeroed();
                if (!(*(*r).streams.wrapping_offset(k as isize)).ok)
                    || (!ahogg_select_stream((*r).ogg, k))
                {
                    k += 1;
                    continue;
                }
                if !(ogg_decoder(r, (&raw mut s))).is_null() {
                    (*r).ogg_cur = -1;

                    /* no stream's decoder is in hand */
                    k += 1;
                    continue;
                }
                ogg_begin(r, k);
                moved = true;
                k += 1;
            }
        }
        (*r).ogg_waiting = (!moved) && ((*r).nfollowed < (*r).nstreams);
    }
    if !moved {
        (*r).ogg_over = true;
        return false;
    }
    (*r).pcm_len = {
        let slot = &raw mut (*r).pcm_pos;
        *slot = 0usize;
        *slot
    };
    (*r).ended = false;
    (*r).ogg_changed = true;
    true
}

/* Vorbis, FLAC or Opus in an Ogg file. The pages state where the sound
ends; the first page that states a place also tells where the sound
starts: the sound decoded up to it ends there. Opus drops the header's
pre-skip as well (RFC 7845). Each stream of a chain is measured so. */
unsafe fn open_ogg(r: *mut ahreader) -> *const std::ffi::c_char {
    let mut error: *const std::ffi::c_char = std::ptr::null();
    (*r).ogg = ahogg_open(
        Some(m4a_read),
        r as *mut c_void,
        (*r).size.wrapping_sub((*r).base),
        (&raw mut error),
    );
    if ((*r).ogg).is_null() {
        return if !error.is_null() {
            error
        } else {
            c"not an Ogg file that can be read".as_ptr()
        };
    }
    let n: i32 = (*ahogg_get_info((*r).ogg as *const ahogg)).streams;
    (*r).streams = calloc(n as usize, size_of::<ogg_stream>()) as *mut ogg_stream;
    if ((*r).streams).is_null() {
        return c"out of memory".as_ptr();
    }
    (*r).nstreams = n;
    for k in 0..n {
        let st: *mut ogg_stream = (&raw mut (*(*r).streams.wrapping_offset(k as isize)));
        if (k != 0) && (!ahogg_select_stream((*r).ogg, k)) {
            continue;
        }
        let mut why: *const std::ffi::c_char = ogg_decoder(r, (&raw mut (*st).shape));
        if why.is_null() && (!ogg_measure(r, st)) {
            why = c"the Ogg file holds no sound that could be decoded".as_ptr();
        }
        if (!why.is_null()) && (k == 0) {
            return why;
        }
        (*st).ok = why.is_null();
    }
    let mut s: ogg_shape = std::mem::zeroed();
    if (n > 1)
        && ((!ahogg_select_stream((*r).ogg, 0)) || (!(ogg_decoder(r, (&raw mut s))).is_null()))
    {
        return c"the Ogg file cannot be read again".as_ptr();
    }
    ogg_show(r);
    ogg_totals(r);
    ogg_begin(r, 0);
    std::ptr::null()
}

unsafe fn open_mpeg(r: *mut ahreader, tag: u64) -> *const std::ffi::c_char {
    (*r).mp3 = ahmp3_decoder_new();
    (*r).pcm_cap = (HOLD_MAX + (2 * 1152)) as usize;
    (*r).pcm = malloc(
        (*r).pcm_cap
            .wrapping_mul(2usize)
            .wrapping_mul(size_of::<f32>()),
    ) as *mut f32;
    if ((*r).mp3).is_null() || ((*r).pcm).is_null() {
        return c"out of memory".as_ptr();
    }
    (*r).junk_left = tag.wrapping_add(JUNK_MAX as u64);
    let mut fr: ahmp3_frame = std::mem::zeroed();
    if !decode_more(r, (&raw mut fr), std::ptr::null_mut()) {
        return c"no MPEG audio frames found".as_ptr();
    }
    (*r).info.kind = if fr.layer == 3 {
        AHREADER_MP3
    } else {
        if fr.layer == 2 {
            AHREADER_MP2
        } else {
            AHREADER_MP1
        }
    };
    (*r).info.name = if fr.layer == 3 {
        c"MP3".as_ptr()
    } else {
        if fr.layer == 2 {
            c"MP2".as_ptr()
        } else {
            c"MP1".as_ptr()
        }
    };
    (*r).info.sample_rate = fr.sample_rate;
    (*r).info.channels = fr.channels;
    (*r).frame_samples = fr.samples;
    (*r).first_frame = (*r)
        .in_off
        .wrapping_add((*r).in_pos as u64)
        .wrapping_sub(fr.frame_bytes as u64);
    let head: *const u8 = peek(r, (*r).first_frame, 4usize);
    let mut parsed: ahmp3_frame = std::mem::zeroed();
    (*r).no_walk = (head.is_null() || (!ahmp3_parse_header(head, 4usize, (&raw mut parsed))))
        || (parsed.frame_bytes <= 0);

    /* Gapless: the encoder's and the decoder's run-in go, and the padding. */
    let info: *const ahmp3_info = ahmp3_decoder_info((*r).mp3 as *const ahmp3_decoder);
    if ((fr.layer == 3) && (*info).present) && ((*info).encoder_delay >= 0) {
        (*r).lead = ((*info).encoder_delay as u64).wrapping_add(529u64);
        (*r).hold = if (*info).encoder_padding > 529 {
            ((*info).encoder_padding - 529) as usize
        } else {
            0usize
        };
        if (*r).hold > (HOLD_MAX as usize) {
            (*r).hold = HOLD_MAX as usize;
        }
    }

    /* The first frame is in pcm already, untrimmed. */
    let got: usize = (*r).pcm_len;
    (*r).pcm_len = 0usize;
    (*r).skip = (*r).lead;
    append(r, got);
    if (*info).present && ((*info).frames != 0) {
        let all: u64 = ((*info).frames as u64).wrapping_mul(fr.samples as u64);
        let cut: u64 = (*r).lead.wrapping_add((*r).hold as u64);
        (*r).info.samples = if all > cut {
            all.wrapping_sub(cut)
        } else {
            0u64
        };
        (*r).info.samples_exact = true;
    } else {
        if (fr.bitrate_kbps > 0) && ((*r).size > (*r).first_frame) {
            (*r).info.samples = ((*r).size.wrapping_sub((*r).first_frame).wrapping_mul(8u64)
                / 1000u64)
                .wrapping_mul(fr.sample_rate as u64)
                / (fr.bitrate_kbps as u64);
        }
    }
    std::ptr::null()
}

unsafe fn open_adts(r: *mut ahreader, tag: u64) -> *const std::ffi::c_char {
    (*r).aac = ahaac_decoder_new();
    (*r).pcm_cap = (2 * 1024) as usize;
    (*r).pcm = malloc(
        (*r).pcm_cap
            .wrapping_mul(2usize)
            .wrapping_mul(size_of::<f32>()),
    ) as *mut f32;
    if ((*r).aac).is_null() || ((*r).pcm).is_null() {
        return c"out of memory".as_ptr();
    }
    (*r).junk_left = tag.wrapping_add(JUNK_MAX as u64);
    let mut fr: ahaac_frame = std::mem::zeroed();
    if !decode_more(r, std::ptr::null_mut(), (&raw mut fr)) {
        let why: *const std::ffi::c_char = ahaac_decoder_error((*r).aac as *const ahaac_decoder);
        return if !why.is_null() {
            why
        } else {
            c"no AAC frames found".as_ptr()
        };
    }
    (*r).info.kind = AHREADER_AAC;
    (*r).info.name = c"AAC".as_ptr();
    (*r).info.sample_rate = fr.sample_rate;
    (*r).info.channels = fr.channels;
    (*r).info.half_rate = fr.sbr;
    (*r).info.parametric_stereo = fr.ps;
    (*r).frame_samples = 1024;
    (*r).first_frame = (*r)
        .in_off
        .wrapping_add((*r).in_pos as u64)
        .wrapping_sub(fr.frame_bytes as u64);

    /* An ADTS file does not say how long it is: count its frames. */
    let mut frames: u64 = 0u64;
    let mut end: u64 = 0;
    walk_frames(r, u64::MAX, (&raw mut end), (&raw mut frames));
    (*r).info.samples = frames.wrapping_mul(1024u64);
    (*r).info.samples_exact = true;
    std::ptr::null()
}

/* Where a FLAC file's frames start: past the marker and the blocks of
information that follow it. */
unsafe fn flac_first_frame(r: *mut ahreader, tag: u64, offset: *mut u64) -> bool {
    let mut off: u64 = tag.wrapping_add(4u64);
    for _ in 0..100000 {
        let p: *const u8 = peek(r, off, 4usize);
        if p.is_null() {
            return false;
        }
        off = off.wrapping_add(4u64.wrapping_add(
            ((((*p.add(1)) as u64) << 16) | (((*p.add(2)) as u64) << 8)) | ((*p.add(3)) as u64),
        ));
        if (((*p) as i32) & 128) != 0 {
            (*offset) = off;
            return off < (*r).size;
        }
    }
    false
}

unsafe fn open_flac(r: *mut ahreader, tag: u64) -> *const std::ffi::c_char {
    (*r).flac = ahflac_decoder_new();
    (*r).pcm_cap = PCM_FRAMES as usize;
    (*r).pcm = malloc(
        (*r).pcm_cap
            .wrapping_mul(8usize)
            .wrapping_mul(size_of::<f32>()),
    ) as *mut f32;
    (*r).ints = malloc(
        (PCM_FRAMES as usize)
            .wrapping_mul(8usize)
            .wrapping_mul(size_of::<i32>()),
    ) as *mut i32;
    if (((*r).flac).is_null() || ((*r).pcm).is_null()) || ((*r).ints).is_null() {
        return c"out of memory".as_ptr();
    }

    /* Decode one sample to learn the shape of the sound, then start over
    from the first frame. */
    let mut f: ahflac_format = ahflac_format {
        sample_rate: 0,
        channels: 0,
        bits: 0,
        max_block: 0,
        max_frame_bytes: 0,
        samples: 0,
    };
    {
        loop {
            let eof: bool = (*r).in_off.wrapping_add((*r).in_len as u64) >= (*r).size;
            let mut n: i32 = 0;
            let before: u64 = (*r).in_off.wrapping_add((*r).in_pos as u64);
            let used: usize = ahflac_decode(
                (*r).flac,
                (*r).input.wrapping_add((*r).in_pos) as *const u8,
                (*r).in_len.wrapping_sub((*r).in_pos),
                eof,
                (*r).ints,
                8usize,
                (&raw mut n),
                (&raw mut f),
            );
            ({
                let slot = &raw mut (*r).in_pos;
                *slot = (*slot).wrapping_add(used);
            });
            if !(ahflac_decoder_error((*r).flac as *const ahflac_decoder)).is_null() {
                return ahflac_decoder_error((*r).flac as *const ahflac_decoder);
            }
            if n != 0 {
                if !flac_first_frame(r, tag, (&raw mut (*r).first_frame)) {
                    (*r).first_frame = before;
                }
                break;
            }
            if used != 0 {
                continue;
            }
            if eof || (!refill(r)) {
                return c"the FLAC file holds no sound".as_ptr();
            }
        }
    }
    (*r).info.kind = AHREADER_FLAC;
    (*r).info.name = c"FLAC".as_ptr();
    (*r).info.sample_rate = f.sample_rate;
    (*r).info.channels = f.channels;
    (*r).info.bits = f.bits;
    (*r).info.samples = f.samples;
    (*r).info.samples_exact = f.samples != 0u64;
    ahflac_decoder_reset((*r).flac);
    set_window(r, (*r).first_frame);
    std::ptr::null()
}

unsafe fn open_wav(r: *mut ahreader) -> *const std::ffi::c_char {
    (*r).wav = ahwav_decoder_new();
    (*r).pcm_cap = PCM_FRAMES as usize;
    (*r).pcm = malloc(
        (*r).pcm_cap
            .wrapping_mul(8usize)
            .wrapping_mul(size_of::<f32>()),
    ) as *mut f32;
    if ((*r).wav).is_null() || ((*r).pcm).is_null() {
        return c"out of memory".as_ptr();
    }
    set_window(r, (*r).base);

    /* Read the header alone: no room for samples yet. */
    let mut f: ahwav_format = ahwav_format {
        sample_rate: 0,
        channels: 0,
        bits: 0,
        is_float: false,
        samples: 0,
        channel_mask: 0,
    };
    {
        loop {
            let eof: bool = (*r).in_off.wrapping_add((*r).in_len as u64) >= (*r).size;
            let mut n: i32 = 0;
            let used: usize = ahwav_decode(
                (*r).wav,
                (*r).input.wrapping_add((*r).in_pos) as *const u8,
                (*r).in_len.wrapping_sub((*r).in_pos),
                eof,
                (*r).pcm,
                0usize,
                (&raw mut n),
                (&raw mut f),
            );
            ({
                let slot = &raw mut (*r).in_pos;
                *slot = (*slot).wrapping_add(used);
            });
            if !(ahwav_decoder_error((*r).wav as *const ahwav_decoder)).is_null() {
                return ahwav_decoder_error((*r).wav as *const ahwav_decoder);
            }
            let mut at: u64 = 0;
            if (f.sample_rate != 0) && ahwav_decoder_seek((*r).wav, 0u64, (&raw mut at)) {
                set_window(r, (*r).base.wrapping_add(at));
                break;
            }
            if used != 0 {
                continue;
            }
            if eof || (!refill(r)) {
                return c"the WAV file holds no sound".as_ptr();
            }
        }
    }
    (*r).info.kind = AHREADER_WAV;
    (*r).info.name = c"WAV".as_ptr();
    (*r).info.sample_rate = f.sample_rate;
    (*r).info.channels = f.channels;
    (*r).info.channel_mask = f.channel_mask;
    (*r).info.bits = if f.is_float { 0 } else { f.bits };
    (*r).info.samples = f.samples;
    (*r).info.samples_exact = f.samples != 0u64;
    if f.samples != 0 {
        (*r).left = f.samples;
    }

    /* what follows the sound is not read */
    std::ptr::null()
}

#[no_mangle]
pub unsafe extern "C" fn ahreader_open(
    read: ahreader_read_fn,
    user: *mut c_void,
    size: u64,
    error: *mut *const std::ffi::c_char,
) -> *mut ahreader {
    let mut why: *const std::ffi::c_char = std::ptr::null();
    let r: *mut ahreader = calloc(1usize, size_of::<ahreader>()) as *mut ahreader;
    if !error.is_null() {
        (*error) = std::ptr::null();
    }
    if !r.is_null() {
        (*r).input = malloc(IN_START as usize) as *mut u8;
    }
    if r.is_null() || ((*r).input).is_null() {
        if !error.is_null() {
            (*error) = c"out of memory".as_ptr();
        }
        ahreader_close(r);
        return std::ptr::null_mut();
    }
    (*r).read = read;
    (*r).user = user;
    (*r).size = size;
    (*r).in_cap = IN_START as usize;
    (*r).left = u64::MAX;
    (*r).junk_left = u64::MAX;

    /* Past a tag at the front, the first bytes tell the kinds apart. */
    let mut head: [u8; 16] = [0; 16];
    let mut got: usize = read_at(
        r,
        0u64,
        ((&raw mut head) as *mut u8) as *mut c_void,
        size_of::<[u8; 16]>(),
    );
    let mut tag: u64 = ahmp3_id3v2_size(((&raw mut head) as *mut u8) as *const u8, got) as u64;
    if tag >= size {
        tag = 0u64;
    }
    if tag != 0 {
        got = read_at(
            r,
            tag,
            ((&raw mut head) as *mut u8) as *mut c_void,
            size_of::<[u8; 16]>(),
        );
    }
    if (got >= 12usize)
        && ((memcmp(
            ((&raw mut head) as *mut u8) as *const c_void,
            c"RIFF".as_ptr() as *const c_void,
            4usize,
        ) == 0)
            || (memcmp(
                ((&raw mut head) as *mut u8) as *const c_void,
                c"RF64".as_ptr() as *const c_void,
                4usize,
            ) == 0))
    {
        (*r).base = tag;
        why = open_wav(r);
    } else {
        if (got >= 4usize)
            && (memcmp(
                ((&raw mut head) as *mut u8) as *const c_void,
                c"fLaC".as_ptr() as *const c_void,
                4usize,
            ) == 0)
        {
            why = open_flac(r, tag);
        } else {
            if (got >= 12usize)
                && (memcmp(
                    ((&raw mut head) as *mut u8).wrapping_offset(4_isize) as *const c_void,
                    c"ftyp".as_ptr() as *const c_void,
                    4usize,
                ) == 0)
            {
                (*r).base = tag;
                why = open_m4a(r);
            } else {
                if (got >= 4usize)
                    && (memcmp(
                        ((&raw mut head) as *mut u8) as *const c_void,
                        c"OggS".as_ptr() as *const c_void,
                        4usize,
                    ) == 0)
                {
                    (*r).base = tag;
                    why = open_ogg(r);
                } else {
                    /* MPEG audio and ADTS both start with eleven 1 bits; ADTS has two
                    0 bits where MPEG audio names its layer. */
                    let mut adts: bool = false;
                    let p: *const u8 = peek(r, tag, 2usize);
                    {
                        let mut i: usize = 0usize;
                        while (!p.is_null()) && (i.wrapping_add(2usize) <= (*r).scan_len) {
                            if (((*p.wrapping_add(i)) as i32) == 255)
                                && ((((*p.wrapping_add(i.wrapping_add(1usize))) as i32) & 224)
                                    == 224)
                            {
                                adts = (((*p.wrapping_add(i.wrapping_add(1usize))) as i32) & 246)
                                    == 240;
                                break;
                            }
                            i = i.wrapping_add(1);
                        }
                    }
                    why = if adts {
                        open_adts(r, tag)
                    } else {
                        open_mpeg(r, tag)
                    };
                }
            }
        }
    }
    if why.is_null() && (((*r).info.sample_rate <= 0) || ((*r).info.channels <= 0)) {
        why = c"the file holds no sound".as_ptr();
    }
    if !why.is_null() {
        if !error.is_null() {
            (*error) = why;
        }
        ahreader_close(r);
        return std::ptr::null_mut();
    }
    (*r).junk_left = u64::MAX;
    r
}

#[no_mangle]
pub unsafe extern "C" fn ahreader_open_stream(
    read: ahreader_read_fn,
    user: *mut c_void,
    error: *mut *const std::ffi::c_char,
) -> *mut ahreader {
    let mut why: *const std::ffi::c_char = std::ptr::null();
    let r: *mut ahreader = calloc(1usize, size_of::<ahreader>()) as *mut ahreader;
    if !error.is_null() {
        (*error) = std::ptr::null();
    }
    if r.is_null() {
        if !error.is_null() {
            (*error) = c"out of memory".as_ptr();
        }
        return std::ptr::null_mut();
    }
    (*r).read = read;
    (*r).user = user;
    (*r).size = u64::MAX;
    (*r).left = u64::MAX;
    (*r).junk_left = u64::MAX;
    (*r).in_order = true;
    (*r).ogg_place = -1_i64;
    (*r).ogg = ahogg_open_stream(Some(m4a_read), r as *mut c_void, (&raw mut why));
    if ((*r).ogg).is_null() {
        if why.is_null() {
            why = c"not an Ogg stream that can be read".as_ptr();
        }
    } else {
        /* A stream whose headers the decoder refuses is passed over. */
        let mut s: ogg_shape = std::mem::zeroed();
        while !std::ptr::eq(
            {
                let slot = &raw mut why;
                *slot = ogg_decoder(r, (&raw mut s));
                *slot
            },
            std::ptr::null_mut(),
        ) && ahogg_next_stream((*r).ogg)
        {}
        if why.is_null() {
            ogg_show(r);
        }
    }
    if !why.is_null() {
        if !error.is_null() {
            (*error) = why;
        }
        ahreader_close(r);
        return std::ptr::null_mut();
    }
    r
}

#[no_mangle]
pub unsafe extern "C" fn ahreader_follow_changes(r: *mut ahreader, follow: bool) {
    (*r).follow = follow;
    if (!((*r).ogg).is_null()) && (!(*r).in_order) {
        ogg_totals(r);
    }
    if follow && (*r).ogg_waiting {
        (*r).ogg_over = false;
    }
}

/* it goes on */
unsafe fn le32(p: *const u8) -> u32 {
    ((((*p) as u32) | (((*p.add(1)) as u32) << 8)) | (((*p.add(2)) as u32) << 16))
        | (((*p.add(3)) as u32) << 24)
}

#[no_mangle]
pub unsafe extern "C" fn ahreader_comment(
    r: *const ahreader,
    index: i32,
    text: *mut *const std::ffi::c_char,
    bytes: *mut usize,
) -> bool {
    let p: *const u8 = (*r).comments as *const u8;
    let n: usize = (*r).comments_bytes;
    let mut at: usize = 0;
    if p.is_null() || (index < 0) {
        return false;
    }
    if (n >= 7usize)
        && (memcmp(
            p as *const c_void,
            c"\x03vorbis".as_ptr() as *const c_void,
            7usize,
        ) == 0)
    {
        at = 7usize;
    } else {
        if (n >= 8usize)
            && (memcmp(
                p as *const c_void,
                c"OpusTags".as_ptr() as *const c_void,
                8usize,
            ) == 0)
        {
            at = 8usize;
        } else {
            if (n >= 4usize) && ((((*p) as i32) & 127) == 4) {
                at = 4usize;
            } else {
                /* FLAC's block of comments */
                return false;
            }
        }
    }

    /* The vendor's name, then the comments, each with its length first. */
    if (n.wrapping_sub(at) < 4usize)
        || ((le32(p.wrapping_add(at)) as usize) > n.wrapping_sub(at).wrapping_sub(4usize))
    {
        return false;
    }
    at = at.wrapping_add(4u32.wrapping_add(le32(p.wrapping_add(at))) as usize);
    if n.wrapping_sub(at) < 4usize {
        return false;
    }
    let count: u32 = le32(p.wrapping_add(at));
    at = at.wrapping_add(4usize);
    for i in 0u32..count {
        if n.wrapping_sub(at) < 4usize {
            return false;
        }
        let len: u32 = le32(p.wrapping_add(at));
        at = at.wrapping_add(4usize);
        if (len as usize) > n.wrapping_sub(at) {
            return false;
        }
        if i == (index as u32) {
            (*text) = p.wrapping_add(at).cast();
            (*bytes) = len as usize;
            return true;
        }
        at = at.wrapping_add(len as usize);
    }
    false
}

#[no_mangle]
pub unsafe extern "C" fn ahreader_close(r: *mut ahreader) {
    if r.is_null() {
        return;
    }
    ahmp3_decoder_free((*r).mp3);
    ahaac_decoder_free((*r).aac);
    ahflac_decoder_free((*r).flac);
    ahwav_decoder_free((*r).wav);
    ahalac_decoder_free((*r).alac);
    ahvorbis_decoder_free((*r).vorbis);
    ahopus_decoder_free((*r).opus);
    ahm4a_close((*r).m4a);
    ahogg_close((*r).ogg);
    free((*r).input as *mut c_void);
    free((*r).pcm as *mut c_void);
    free((*r).ints as *mut c_void);
    free((*r).packet as *mut c_void);
    free((*r).scan as *mut c_void);
    free((*r).streams as *mut c_void);
    free((*r).comments as *mut c_void);
    free(r as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahreader_get_info(r: *const ahreader) -> *const ahreader_info {
    (&raw const (*r).info)
}

/* ---- reading ---------------------------------------------------------------------- */

/* Gives what the stream in hand has, as ahreader_read does. */
unsafe fn read_stream(r: *mut ahreader, pcm: *mut f32, max_frames: usize) -> usize {
    let mut given: usize = 0usize;
    let channels: usize = (*r).info.channels as usize;
    while (given < max_frames) && ((*r).left != 0) {
        let mut have: usize = (*r).pcm_len.wrapping_sub((*r).pcm_pos);
        if !(*r).ended {
            have = if have > (*r).hold {
                have.wrapping_sub((*r).hold)
            } else {
                0usize
            };
        }
        if have == 0 {
            if (*r).ended {
                break;
            }
            if !decode_more(r, std::ptr::null_mut(), std::ptr::null_mut()) {
                /* The end: what was kept back is the padding. */
                (*r).ended = true;
                let kept: usize = (*r).pcm_len.wrapping_sub((*r).pcm_pos);
                ({
                    let slot = &raw mut (*r).pcm_len;
                    *slot = (*slot).wrapping_sub(if kept < (*r).hold { kept } else { (*r).hold });
                });
            }
            continue;
        }
        let mut n: usize = max_frames.wrapping_sub(given);
        if n > have {
            n = have;
        }
        if (n as u64) > (*r).left {
            n = (*r).left as usize;
        }
        memcpy(
            pcm.wrapping_add(given.wrapping_mul(channels)) as *mut c_void,
            (*r).pcm.wrapping_add((*r).pcm_pos.wrapping_mul(channels)) as *const c_void,
            n.wrapping_mul(channels).wrapping_mul(size_of::<f32>()),
        );
        ({
            let slot = &raw mut (*r).pcm_pos;
            *slot = (*slot).wrapping_add(n);
        });
        given = given.wrapping_add(n);
        if (*r).left != u64::MAX {
            ({
                let slot = &raw mut (*r).left;
                *slot = (*slot).wrapping_sub(n as u64);
            });
        }
    }
    given
}

#[no_mangle]
pub unsafe extern "C" fn ahreader_read(
    r: *mut ahreader,
    pcm: *mut f32,
    max_frames: usize,
) -> usize {
    if max_frames == 0 {
        return 0usize;
    }
    {
        loop {
            /* A read gives the sound of one stream of a chain only. */
            if (*r).ogg_changed {
                ogg_show(r);
            }
            let given: usize = read_stream(r, pcm, max_frames);
            if ((given != 0) || ((*r).ogg).is_null()) || (!ogg_next(r)) {
                return given;
            }
        }
    }
}

/* ---- seeking ---------------------------------------------------------------------- */

/* Finds the first frame at or after file offset `off` and says where its
first sample lies. */
unsafe fn flac_probe(r: *mut ahreader, off: u64, sample: *mut u64) -> bool {
    ahflac_decoder_reset((*r).flac);
    set_window(r, off);
    {
        loop {
            let eof: bool = (*r).in_off.wrapping_add((*r).in_len as u64) >= (*r).size;
            let mut n: i32 = 0;
            let used: usize = ahflac_decode(
                (*r).flac,
                (*r).input.wrapping_add((*r).in_pos) as *const u8,
                (*r).in_len.wrapping_sub((*r).in_pos),
                eof,
                (*r).ints,
                (*r).info.channels as usize,
                (&raw mut n),
                std::ptr::null_mut(),
            );
            ({
                let slot = &raw mut (*r).in_pos;
                *slot = (*slot).wrapping_add(used);
            });
            if n != 0 {
                (*sample) = ahflac_decoder_position((*r).flac as *const ahflac_decoder)
                    .wrapping_sub(n as u64);
                return true;
            }
            if used != 0 {
                continue;
            }
            if eof || (!refill(r)) {
                return false;
            }
        }
    }
}

/* A FLAC frame says where it lies in the sound, so the place is found by
trying offsets: each try narrows the stretch of file the target is in. */
unsafe fn flac_seek(r: *mut ahreader, sample: u64) {
    let mut lo_off: u64 = (*r).first_frame;
    let mut lo_at: u64 = 0u64;
    let mut hi_off: u64 = (*r).size;
    let mut hi_at: u64 = (*r).info.samples;
    let near: u64 = ((*r).info.sample_rate as u64) / 2u64;
    {
        let mut tries: i32 = 0;
        while ((tries < 40) && (hi_at > lo_at))
            && (sample.wrapping_sub(lo_at) > 2u64.wrapping_mul(near))
        {
            /* Aim a little before the target, to land on a frame at or before it. */
            let aim: u64 = sample.wrapping_sub(near);
            let part: f64 = (aim.wrapping_sub(lo_at) as f64) / (hi_at.wrapping_sub(lo_at) as f64);
            let guess: u64 = lo_off.wrapping_add(
                ((hi_off.wrapping_sub(lo_off) as f64) * (if part < 1f64 { part } else { 1f64 }))
                    as u64,
            );
            if (guess <= lo_off) || (guess >= hi_off) {
                break;
            }
            let mut at: u64 = 0u64;
            if !flac_probe(r, guess, (&raw mut at)) {
                hi_off = guess;

                /* no frame from there on */
                tries += 1;
                continue;
            }
            if at > sample {
                hi_off = guess;
                if at < hi_at {
                    hi_at = at;
                }
                tries += 1;
                continue;
            }
            if at <= lo_at {
                break;
            }
            lo_off = guess;
            lo_at = at;
            tries += 1;
        }
    }
    ahflac_decoder_reset((*r).flac);
    set_window(r, lo_off);
    (*r).skip = sample.wrapping_sub(lo_at);
}

#[no_mangle]
pub unsafe extern "C" fn ahreader_seek(r: *mut ahreader, mut sample: u64) -> bool {
    if (*r).in_order {
        return false;
    }

    /* reading goes on */
    (*r).pcm_len = {
        let slot = &raw mut (*r).pcm_pos;
        *slot = 0usize;
        *slot
    };
    (*r).skip = 0u64;
    (*r).ended = false;
    (*r).ogg_over = {
        let slot = &raw mut (*r).ogg_waiting;
        *slot = false;
        *slot
    };
    if (*r).info.samples_exact && (sample >= (*r).info.samples) {
        (*r).ended = {
            let slot = &raw mut (*r).ogg_over;
            *slot = true;
            *slot
        };
        return false;
    }
    if !((*r).wav).is_null() {
        let mut at: u64 = 0;
        if !ahwav_decoder_seek((*r).wav, sample, (&raw mut at)) {
            (*r).ended = true;
            return false;
        }
        set_window(r, (*r).base.wrapping_add(at));
        if (*r).info.samples != 0 {
            (*r).left = (*r).info.samples.wrapping_sub(sample);
        }
    } else {
        if !((*r).m4a).is_null() {
            /* An AAC packet needs the one before it; start two back to be
            sure. An ALAC packet stands alone. */
            let at: u64 = sample.wrapping_add((*r).lead);
            let packet: u64 = at / (*r).packet_samples;
            let back: u64 = (if !((*r).aac).is_null() { 2 } else { 0 }) as u64;
            let first: u64 = if packet > back {
                packet.wrapping_sub(back)
            } else {
                0u64
            };
            if !((*r).aac).is_null() {
                ahaac_decoder_reset((*r).aac);
            }
            (*r).next_packet = first;
            (*r).skip = at.wrapping_sub(first.wrapping_mul((*r).packet_samples));
            (*r).left = (*r).play_total.wrapping_sub(sample);
        } else {
            if !((*r).ogg).is_null() {
                /* Back to a page a little before; the place is known once a page
                states it, and the sound up to the target goes. Opus starts 200 ms
                before the target, for its decoder to settle (RFC 7845 asks for at
                least 80; CELT's band energies settle by half each 20 ms frame),
                or from the very start when that is nearer. */

                /* First the stream of the chain it lies in. */
                let mut k: i32 = -1;
                {
                    let mut i: i32 = 0;
                    while ((i < (*r).nfollowed) && (k < 0))
                        && (sample <= ((i64::MAX as u64) / 2u64))
                    {
                        let st: *const ogg_stream =
                            (&raw mut (*(*r).streams.wrapping_offset(i as isize)))
                                as *const ogg_stream;
                        if (*st).ok
                            && (((*st).play == u64::MAX)
                                || (sample < (*st).before.wrapping_add((*st).play)))
                        {
                            k = i;
                        }
                        i += 1;
                    }
                }
                let mut s: ogg_shape = std::mem::zeroed();
                let mut moved: bool =
                    ((k >= 0) && (k != (*r).ogg_cur)) && ahogg_select_stream((*r).ogg, k);
                if moved && (!(ogg_decoder(r, (&raw mut s))).is_null()) {
                    (*r).ogg_cur = -1;

                    /* no stream's decoder is in hand */
                    moved = false;
                }
                if (k < 0) || ((k != (*r).ogg_cur) && (!moved)) {
                    (*r).ended = {
                        let slot = &raw mut (*r).ogg_over;
                        *slot = true;
                        *slot
                    };

                    /* no stream runs that long */
                    return false;
                }
                ogg_begin(r, k);
                (*r).ogg_changed =
                    (*ahogg_get_info((*r).ogg as *const ahogg)).stream != (*r).info.stream;
                sample = sample.wrapping_sub((*(*r).streams.wrapping_offset(k as isize)).before);
                let target: i64 = (*r).ogg_start + (sample as i64);
                let mut aim: i64 = target;
                ogg_reset_decoder(r);
                if !((*r).opus).is_null() {
                    aim = if (target - 9600i64) < (*r).ogg_start {
                        -1_i64
                    } else {
                        target - 9600i64
                    };
                }
                if (aim >= 0i64) && ahogg_seek((*r).ogg, aim) {
                    (*r).ogg_lost = true;
                    (*r).ogg_target = target;
                } else {
                    if aim < 0i64 {
                        ahogg_seek((*r).ogg, -1_i64);
                    }
                    (*r).ogg_lost = false;
                    (*r).skip = (target - (*r).ogg_first) as u64;
                }
                if (*r).play_total != u64::MAX {
                    (*r).left = (*r).play_total.wrapping_sub(sample);
                }
            } else {
                if !((*r).flac).is_null() {
                    flac_seek(r, sample);
                } else {
                    /* MPEG audio and ADTS: a frame leans on those before it (MP3's bit
                    reservoir reaches back several), so decoding starts early and
                    the run-up is dropped. */
                    let at: u64 = sample.wrapping_add((*r).lead);
                    let per: u64 = (*r).frame_samples as u64;
                    let frame: u64 = at / per;
                    let back: u64 = (if !((*r).mp3).is_null() { 10 } else { 2 }) as u64;
                    let mut first: u64 = if frame > back {
                        frame.wrapping_sub(back)
                    } else {
                        0u64
                    };
                    let mut off: u64 = (*r).first_frame;
                    if (first != 0) && (*r).no_walk {
                        first = 0u64;
                    }

                    /* no frame sizes to step by: from the start */
                    if (first != 0)
                        && (!walk_frames(r, first, (&raw mut off), std::ptr::null_mut()))
                    {
                        (*r).ended = true;
                        return false;
                    }
                    if !((*r).mp3).is_null() {
                        ahmp3_decoder_reset((*r).mp3);
                    } else {
                        ahaac_decoder_reset((*r).aac);
                    }
                    set_window(r, off);
                    (*r).skip = at.wrapping_sub(first.wrapping_mul(per));
                }
            }
        }
    }
    true
}
