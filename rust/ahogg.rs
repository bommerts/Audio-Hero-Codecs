use super::*;

/* Ogg reader, written from RFC 3533 (the Ogg page format), the Vorbis I
specification's appendix on Ogg, and the FLAC mapping onto Ogg.

An Ogg file is a run of pages. Each page belongs to one logical stream
(its serial number), carries a granule position (for sound, the place
of the end of the last packet that ends on it; -1 when none does) and a
list of segment sizes: a size under 255 ends a packet, and a page that
ends on 255 leaves its last packet to go on in the next page. A checksum
covers the whole page.

Streams that play together start with their first pages side by side (a
group); a chain is one group after another. A stream's first page that
comes after other pages therefore starts a new link of the chain. */
const WINDOW: i32 = 131072;
const PAGE_MAX: i32 = 65307;
const FIRST_PAGE_WITHIN: i32 = 65536;
const PACKET_MAX: i32 = 16777216;
const SEEK_CLOSE: i32 = 65536;

/* bytes of the file held at a time; two pages fit */

/* the first page must start this near the front */

/* a bigger packet is taken for damage and dropped */

/* a seek stops halving at this many bytes */
#[repr(C)]
#[derive(Copy, Clone)]
struct page_info {
    offset: u64,
    size: usize,
    segs: i32,
    flags: u8,
    /* 1: goes on from the page before; 2: first page; 4: last page */
    granule: i64,
    serial: u32,
    seq: u32,
}

/* One stream of a chain, in a file read at random. */
#[repr(C)]
#[derive(Copy, Clone)]
struct link_info {
    begin: u64,
    /* its first page */
    end: u64,
    /* where the next link of the chain starts */
    serial: u32,
    last_granule: i64,
}
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahogg {
    read: ahogg_read_fn,
    user: *mut c_void,
    size: u64,
    /* in order: UINT64_MAX until the stream ends */
    in_order: bool,
    info: ahogg_info,
    header: [*mut u8; 3],
    header_bytes: [usize; 3],
    first_page: u64,
    /* the stream's first page */
    audio_from: u64,
    /* pages from here on hold only sound packets */
    limit: u64,
    /* the stream's pages lie before this */
    links: *mut link_info,
    /* read at random: the chain's streams of this kind */
    nlinks: i32,
    links_cap: i32,
    window: *mut u8,
    /* window[0] lies window_off bytes in */
    window_off: u64,
    window_len: usize,
    page: *mut u8,
    /* the page packets are being taken from */
    cur: page_info,
    seg_at: i32,
    body_at: usize,
    last_end: i32,
    /* the last segment that ends a packet on this page, or -1 */
    next_page: u64,
    next_seq: u32,
    have_seq: bool,
    stream_ended: bool,
    past_first: bool,
    /* a page that is no stream's first has come since this
    stream's first page: another first page now starts
    a new link */
    packet: *mut u8,
    packet_len: usize,
    packet_cap: usize,
    partial: bool,
    /* a packet goes on from the page before */
    at_last: bool,
    /* the packet handed over ended on the stream's last page */
    broken: bool,
    /* the packet being gathered has lost a piece */
    held: bool,
    /* the packet in hand is to be handed over again */
    held_granule: i64,
}
static CRC_TABLE: [u32; 256] = {
    let mut table = [0; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = (i as u32) << 24;
        let mut bit = 0;
        while bit < 8 {
            crc = (crc << 1) ^ if crc >> 31 != 0 { 0x04c11db7 } else { 0 };
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
};
unsafe fn le32(p: *const u8) -> u32 {
    ((((*p) as u32) | (((*p.add(1)) as u32) << 8)) | (((*p.add(2)) as u32) << 16))
        | (((*p.add(3)) as u32) << 24)
}

/* ---- reading the file ---------------------------------------------------------- */

/* In order: the window holds the bytes from the earliest still wanted, and
grows by exactly what is asked for, so that nothing waits on bytes not
yet needed. Offsets never go back before the window or past its end. */
unsafe fn fetch_in_order(o: *mut ahogg, off: u64, n: usize) -> *const u8 {
    let have_end: u64 = (*o).window_off.wrapping_add((*o).window_len as u64);
    if (off < (*o).window_off) || (off > have_end) {
        return std::ptr::null();
    }
    if off.wrapping_add(n as u64) <= have_end {
        return (*o)
            .window
            .wrapping_offset(off.wrapping_sub((*o).window_off) as isize)
            as *const u8;
    }
    if (off > (*o).size) || ((n as u64) > (*o).size.wrapping_sub(off)) {
        return std::ptr::null();
    }

    /* past the end */
    if off.wrapping_sub((*o).window_off).wrapping_add(n as u64) > (WINDOW as u64) {
        let drop: usize = off.wrapping_sub((*o).window_off) as usize;
        memmove(
            (*o).window as *mut c_void,
            (*o).window.wrapping_add(drop) as *const c_void,
            (*o).window_len.wrapping_sub(drop),
        );
        (*o).window_off = off;
        ({
            let slot = &raw mut (*o).window_len;
            *slot = (*slot).wrapping_sub(drop);
        });
    }
    while (*o).window_len < (off.wrapping_sub((*o).window_off) as usize).wrapping_add(n) {
        let want: usize = (off.wrapping_sub((*o).window_off) as usize)
            .wrapping_add(n)
            .wrapping_sub((*o).window_len);
        let k: usize = (*o).read.unwrap()(
            (*o).user,
            (*o).window_off.wrapping_add((*o).window_len as u64),
            (*o).window.wrapping_add((*o).window_len) as *mut c_void,
            want,
        );
        if (k == 0) || (k > want) {
            (*o).size = (*o).window_off.wrapping_add((*o).window_len as u64);

            /* the stream has ended */
            return std::ptr::null();
        }
        ({
            let slot = &raw mut (*o).window_len;
            *slot = (*slot).wrapping_add(k);
        });
    }
    (*o).window
        .wrapping_offset(off.wrapping_sub((*o).window_off) as isize) as *const u8
}

/* n bytes of the file at off, or NULL past its end. */
unsafe fn fetch(o: *mut ahogg, off: u64, n: usize) -> *const u8 {
    if n > (WINDOW as usize) {
        return std::ptr::null();
    }
    if (*o).in_order {
        return fetch_in_order(o, off, n);
    }
    if (off > (*o).size) || ((n as u64) > (*o).size.wrapping_sub(off)) {
        return std::ptr::null();
    }
    if (off < (*o).window_off)
        || (off.wrapping_add(n as u64) > (*o).window_off.wrapping_add((*o).window_len as u64))
    {
        (*o).window_off = off;
        (*o).window_len = 0usize;
        let want: usize = if (*o).size.wrapping_sub(off) < (WINDOW as u64) {
            (*o).size.wrapping_sub(off) as usize
        } else {
            WINDOW as usize
        };
        while (*o).window_len < want {
            let k: usize = (*o).read.unwrap()(
                (*o).user,
                off.wrapping_add((*o).window_len as u64),
                (*o).window.wrapping_add((*o).window_len) as *mut c_void,
                want.wrapping_sub((*o).window_len),
            );
            if (k == 0) || (k > want.wrapping_sub((*o).window_len)) {
                break;
            }
            ({
                let slot = &raw mut (*o).window_len;
                *slot = (*slot).wrapping_add(k);
            });
        }
        if (*o).window_len < want {
            (*o).size = off.wrapping_add((*o).window_len as u64);
        }

        /* the file is shorter than said */
        if (*o).window_len < n {
            return std::ptr::null();
        }
    }
    (*o).window
        .wrapping_offset(off.wrapping_sub((*o).window_off) as isize) as *const u8
}

/* Reads the page at off, if a whole and sound one starts there. */
unsafe fn page_at(o: *mut ahogg, off: u64, pg: *mut page_info) -> *const u8 {
    let mut p: *const u8 = fetch(o, off, 27usize);
    if (p.is_null()
        || (memcmp(
            p as *const c_void,
            c"OggS".as_ptr() as *const c_void,
            4usize,
        ) != 0))
        || (((*p.add(4)) as i32) != 0)
    {
        return std::ptr::null();
    }
    let segs: i32 = (*p.add(26)) as i32;
    p = fetch(o, off, 27usize.wrapping_add(segs as usize));
    if p.is_null() {
        return std::ptr::null();
    }
    let mut size: usize = 27usize.wrapping_add(segs as usize);
    for i in 0..segs {
        size = size.wrapping_add((*p.wrapping_offset((27 + i) as isize)) as usize);
    }
    p = fetch(o, off, size);
    if p.is_null() {
        return std::ptr::null();
    }
    let mut crc: u32 = 0u32;
    for i in 0usize..size {
        crc = (crc << 8)
            ^ CRC_TABLE[((crc >> 24)
                ^ ((if (22usize..26usize).contains(&i) {
                    0
                } else {
                    (*p.wrapping_add(i)) as i32
                }) as u32)) as usize];
    }
    if crc != le32(p.wrapping_add(22)) {
        return std::ptr::null();
    }
    (*pg).offset = off;
    (*pg).size = size;
    (*pg).segs = segs;
    (*pg).flags = *p.add(5);
    (*pg).granule =
        ((le32(p.wrapping_add(6)) as u64) | ((le32(p.wrapping_add(10)) as u64) << 32)) as i64;
    if (*pg).granule < 0i64 {
        (*pg).granule = -1_i64;
    }

    /* only -1 has a meaning: none */
    (*pg).serial = le32(p.wrapping_add(14));
    (*pg).seq = le32(p.wrapping_add(18));
    p
}

/* In order: the bytes are looked at one by one, so that none is asked for
before it is needed. */
unsafe fn find_page_in_order(
    o: *mut ahogg,
    from: u64,
    limit: u64,
    pg: *mut page_info,
) -> *const u8 {
    for off in from..limit {
        let w: *const u8 = fetch(o, off, 4usize);
        if w.is_null() {
            return std::ptr::null();
        }
        if (((*w) as i32) != 79)
            || (memcmp(
                w as *const c_void,
                c"OggS".as_ptr() as *const c_void,
                4usize,
            ) != 0)
        {
            continue;
        }
        let p: *const u8 = page_at(o, off, pg);
        if !p.is_null() {
            return p;
        }
    }
    std::ptr::null()
}

/* Finds the first whole page that starts at or after `from` and before
`limit`. A page that may run past the window is looked at with the
window moved to start at it, so that checking it moves nothing. */
unsafe fn find_page(o: *mut ahogg, from: u64, limit: u64, pg: *mut page_info) -> *const u8 {
    if (*o).in_order {
        return find_page_in_order(o, from, limit, pg);
    }
    let mut off: u64 = from;
    while (off < limit) && (off < (*o).size) {
        let n: usize = if (*o).size.wrapping_sub(off) < (WINDOW as u64) {
            (*o).size.wrapping_sub(off) as usize
        } else {
            WINDOW as usize
        };
        let w: *const u8 = fetch(o, off, n);
        if w.is_null() {
            return std::ptr::null();
        }
        let mut i: usize = 0;
        let mut moved: bool = false;
        {
            i = 0usize;
            while (i.wrapping_add(4usize) <= n) && (off.wrapping_add(i as u64) < limit) {
                if (((*w.wrapping_add(i)) as i32) != 79)
                    || (memcmp(
                        w.wrapping_add(i) as *const c_void,
                        c"OggS".as_ptr() as *const c_void,
                        4usize,
                    ) != 0)
                {
                    i = i.wrapping_add(1);
                    continue;
                }
                if (i != 0) && (off.wrapping_add(n as u64) < (*o).size) {
                    let mut need: usize = PAGE_MAX as usize;
                    if (i.wrapping_add(27usize) <= n)
                        && (i
                            .wrapping_add(27usize)
                            .wrapping_add((*w.wrapping_add(i.wrapping_add(26usize))) as usize)
                            <= n)
                    {
                        need = 27usize
                            .wrapping_add((*w.wrapping_add(i.wrapping_add(26usize))) as usize);
                        {
                            let mut k: i32 = 0;
                            while k < ((*w.wrapping_add(i.wrapping_add(26usize))) as i32) {
                                need = need.wrapping_add(
                                    (*w.wrapping_add(
                                        i.wrapping_add(27usize).wrapping_add(k as usize),
                                    )) as usize,
                                );
                                k += 1;
                            }
                        }
                    }
                    if i.wrapping_add(need) > n {
                        off = off.wrapping_add(i as u64);
                        moved = true;
                        break;
                    }
                }
                let p: *const u8 = page_at(o, off.wrapping_add(i as u64), pg);
                if !p.is_null() {
                    return p;
                }
                i = i.wrapping_add(1);
            }
        }
        if moved {
            continue;
        }
        if (off.wrapping_add(n as u64) >= (*o).size) || (i == 0) {
            return std::ptr::null();
        }

        /* the end of the file */
        off = off.wrapping_add(i as u64);
    }

    /* the last few bytes may start a page */
    std::ptr::null()
}

/* The kind of stream a first page starts, or -1 for one not handled. */
unsafe fn codec_of(p: *const u8, pg: *const page_info) -> i32 {
    let body: *const u8 = p.wrapping_add(27).wrapping_offset((*pg).segs as isize);
    let first: usize = (if (*pg).segs != 0 {
        (*p.add(27)) as i32
    } else {
        0
    }) as usize;
    if (first >= 30usize)
        && (memcmp(
            body as *const c_void,
            c"\x01vorbis".as_ptr() as *const c_void,
            7usize,
        ) == 0)
    {
        return AHOGG_VORBIS;
    }
    if (first >= 51usize)
        && (memcmp(
            body as *const c_void,
            c"\x7fFLAC".as_ptr() as *const c_void,
            5usize,
        ) == 0)
    {
        return AHOGG_FLAC;
    }
    if (first >= 19usize)
        && (memcmp(
            body as *const c_void,
            c"OpusHead".as_ptr() as *const c_void,
            8usize,
        ) == 0)
    {
        return AHOGG_OPUS;
    }
    -1
}

/* ---- packets --------------------------------------------------------------------- */
unsafe fn start_over(o: *mut ahogg, off: u64) {
    (*o).next_page = off;
    (*o).seg_at = {
        let slot = &raw mut (*o).cur.segs;
        *slot = 0;
        *slot
    };
    (*o).packet_len = 0usize;
    (*o).partial = {
        let slot = &raw mut (*o).broken;
        *slot = false;
        *slot
    };
    (*o).have_seq = false;
    (*o).stream_ended = false;
    (*o).past_first = false;
    (*o).held = false;
}

/* Makes the page just found (at p) the one packets are taken from. */
unsafe fn take_page(o: *mut ahogg, p: *const u8, pg: *const page_info) {
    /* A page lost on the way breaks the packet that was going on. */
    if (*o).have_seq && ((*pg).seq != (*o).next_seq) {
        (*o).broken = (*o).partial;
    }
    (*o).next_seq = (*pg).seq.wrapping_add(1u32);
    (*o).have_seq = true;
    if (((*pg).flags as i32) & 1) != 0 {
        if !(*o).partial {
            (*o).broken = true;
        }
    } else {
        /* the start of this piece is not here */
        if (*o).partial {
            (*o).packet_len = 0usize;

            /* the packet before never ended */
            (*o).partial = {
                let slot = &raw mut (*o).broken;
                *slot = false;
                *slot
            };
        }
    }
    memcpy((*o).page as *mut c_void, p as *const c_void, (*pg).size);
    (*o).cur = *pg;
    (*o).seg_at = 0;
    (*o).body_at = 27usize.wrapping_add((*pg).segs as usize);
    (*o).last_end = -1;
    {
        let mut i: i32 = 0;
        while i < (*pg).segs {
            if ((*p.wrapping_offset((27 + i) as isize)) as i32) < 255 {
                (*o).last_end = i;
            }
            i += 1;
        }
    }
    if (((*pg).flags as i32) & 4) != 0 {
        (*o).stream_ended = true;
    }
}

/* Moves on to the stream's next page. False at the end of the stream. */
unsafe fn next_page(o: *mut ahogg) -> bool {
    {
        loop {
            if (*o).stream_ended {
                return false;
            }
            let mut pg: page_info = std::mem::zeroed();
            let p: *const u8 = find_page(o, (*o).next_page, (*o).limit, (&raw mut pg));
            if p.is_null() {
                return false;
            }
            if (((pg.flags as i32) & 2) != 0) && (*o).past_first {
                /* The next link of a chain: this stream has ended, without a
                last page. Its first page is left to be found again. */
                (*o).stream_ended = true;
                return false;
            }
            (*o).next_page = pg.offset.wrapping_add(pg.size as u64);
            if ((pg.flags as i32) & 2) == 0 {
                (*o).past_first = true;
            }
            if pg.serial != (*o).info.serial {
                continue;
            }
            if pg.offset < (*o).first_page {
                continue;
            }
            take_page(o, p, (&raw mut pg) as *const page_info);
            return true;
        }
    }
}

/* The next packet of the stream, headers included. */
unsafe fn any_packet(
    o: *mut ahogg,
    data: *mut *const u8,
    bytes: *mut usize,
    granule: *mut i64,
) -> bool {
    if (*o).held {
        (*o).held = false;
        (*data) = (*o).packet as *const u8;
        (*bytes) = (*o).packet_len;
        (*granule) = (*o).held_granule;
        return true;
    }
    {
        loop {
            if (*o).seg_at >= (*o).cur.segs {
                if !next_page(o) {
                    return false;
                }
                continue;
            }
            if !(*o).partial {
                (*o).packet_len = 0usize;
                (*o).broken =
                    ((*o).broken && ((((*o).cur.flags as i32) & 1) != 0)) && ((*o).seg_at == 0);
            }
            let mut done: bool = false;
            while ((*o).seg_at < (*o).cur.segs) && (!done) {
                let n: usize = (*(*o).page.wrapping_offset((27 + (*o).seg_at) as isize)) as usize;
                if !(*o).broken {
                    if (*o).packet_len.wrapping_add(n) > (PACKET_MAX as usize) {
                        (*o).broken = true;
                    } else {
                        if (*o).packet_len.wrapping_add(n) > (*o).packet_cap {
                            let mut cap: usize = if (*o).packet_cap != 0 {
                                (*o).packet_cap
                            } else {
                                (1 << 16) as usize
                            };
                            while cap < (*o).packet_len.wrapping_add(n) {
                                cap = cap.wrapping_mul(2usize);
                            }
                            let grown: *mut u8 =
                                realloc((*o).packet as *mut c_void, cap) as *mut u8;
                            if grown.is_null() {
                                (*o).broken = true;
                            } else {
                                (*o).packet = grown;
                                (*o).packet_cap = cap;
                            }
                        }
                        if !(*o).broken {
                            memcpy(
                                (*o).packet.wrapping_add((*o).packet_len) as *mut c_void,
                                (*o).page.wrapping_add((*o).body_at) as *const c_void,
                                n,
                            );
                            ({
                                let slot = &raw mut (*o).packet_len;
                                *slot = (*slot).wrapping_add(n);
                            });
                        }
                    }
                }
                ({
                    let slot = &raw mut (*o).body_at;
                    *slot = (*slot).wrapping_add(n);
                });
                done = n < (255usize);
                (*o).seg_at += 1;
            }
            if !done {
                (*o).partial = true;
                continue;
            }
            let keep: bool = !(*o).broken;
            let g: i64 = if ((*o).seg_at - 1) == (*o).last_end {
                (*o).cur.granule
            } else {
                -1_i64
            };
            (*o).partial = {
                let slot = &raw mut (*o).broken;
                *slot = false;
                *slot
            };
            if !keep {
                continue;
            }
            (*data) = (*o).packet as *const u8;
            (*bytes) = (*o).packet_len;
            (*granule) = g;
            (*o).at_last = (((*o).cur.flags as i32) & 4) != 0;
            return true;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ahogg_packet(
    o: *mut ahogg,
    data: *mut *const u8,
    bytes: *mut usize,
    granule: *mut i64,
) -> bool {
    any_packet(o, data, bytes, granule)
}

#[no_mangle]
pub unsafe extern "C" fn ahogg_last_page(o: *const ahogg) -> bool {
    (*o).at_last
}

/* ---- headers ----------------------------------------------------------------------- */
unsafe fn keep_header(o: *mut ahogg, index: i32, p: *const u8, n: usize) {
    if index >= 3 {
        return;
    }
    (*o).header[index as usize] = malloc(if n != 0 { n } else { 1usize }) as *mut u8;
    if !((*o).header[index as usize]).is_null() {
        memcpy(
            (*o).header[index as usize] as *mut c_void,
            p as *const c_void,
            n,
        );
        (*o).header_bytes[index as usize] = n;
    }
}

unsafe fn drop_headers(o: *mut ahogg) {
    for i in 0..3 {
        free((*o).header[i as usize] as *mut c_void);
        (*o).header[i as usize] = std::ptr::null_mut();
        (*o).header_bytes[i as usize] = 0usize;
    }
    (*o).info.headers = 0;
}

/* Reads the header packets of the stream whose first page is in hand:
three for Vorbis, two for Opus; for FLAC the first packet says how many
follow it (0: until the one marked last). Returns what went wrong, or
NULL; reading then goes on with the first sound packet. */
unsafe fn read_headers(o: *mut ahogg) -> *const std::ffi::c_char {
    drop_headers(o);
    let mut data: *const u8 = std::ptr::null();
    let mut bytes: usize = 0;
    let mut granule: i64 = 0;
    let mut want: i32 = if ((*o).info.codec as u32) == (AHOGG_OPUS as u32) {
        2
    } else {
        3
    };
    let mut after: u64 = 0u64;

    /* the end of the page the last header ends on */
    {
        let mut i: i32 = 0;
        while i < want {
            if !any_packet(o, (&raw mut data), (&raw mut bytes), (&raw mut granule)) {
                return c"the Ogg file's headers are damaged".as_ptr();
            }
            if (((((*o).info.codec as u32) == (AHOGG_FLAC as u32)) && (i != 0)) && (bytes != 0))
                && (((*data) as i32) == 255)
            {
                /* A frame: fewer headers than the first packet said (or it
                did not say). They end here, and the frame is sound. */
                (*o).held = true;
                (*o).held_granule = granule;
                break;
            }
            keep_header(o, i, data, bytes);
            (*o).info.headers = i + 1;
            after = (*o).cur.offset.wrapping_add((*o).cur.size as u64);
            if ((*o).info.codec as u32) == (AHOGG_FLAC as u32) {
                if i == 0 {
                    if ((bytes < 51usize) || (((*data.add(5)) as i32) != 1))
                        || (memcmp(
                            data.wrapping_add(9) as *const c_void,
                            c"fLaC".as_ptr() as *const c_void,
                            4usize,
                        ) != 0)
                    {
                        return c"an Ogg FLAC stream of an unknown kind".as_ptr();
                    }
                    let count: i32 = (((*data.add(7)) as i32) << 8) | ((*data.add(8)) as i32);
                    want = if count != 0 { 1 + count } else { 1 << 20 };
                    if (((*data.add(13)) as i32) & 128) != 0 {
                        want = 1;
                    }
                } else {
                    /* the stream information was the only block */
                    if ((want == (1 << 20)) && (bytes != 0)) && ((((*data) as i32) & 128) != 0) {
                        want = i + 1;
                    }
                }
            }
            i += 1;
        }
    }

    /* Pages after the one the last header ends on hold only sound. */
    (*o).audio_from = after;
    if (((*o).info.codec as u32) == (AHOGG_VORBIS as u32))
        && (((*o).header[0]).is_null() || ((*o).header[2]).is_null())
    {
        return c"out of memory".as_ptr();
    }
    if ((*o).header[0]).is_null() {
        return c"out of memory".as_ptr();
    }
    std::ptr::null()
}

/* ---- opening --------------------------------------------------------------------- */

/* The stream's last granule position: walk the pages near the end of the
file, going further back until one of the stream's is found. */
unsafe fn find_last_granule(o: *mut ahogg) -> i64 {
    let mut end: u64 = (*o).size;
    {
        let mut step: u64 = (1 << 16) as u64;
        while end > (*o).first_page {
            let from: u64 = if end.wrapping_sub((*o).first_page) > step {
                end.wrapping_sub(step)
            } else {
                (*o).first_page
            };
            let mut found: i64 = -1_i64;
            let mut pg: page_info = std::mem::zeroed();
            {
                let mut off: u64 = from;
                while !(find_page(o, off, end, (&raw mut pg))).is_null() {
                    if (pg.serial == (*o).info.serial) && (pg.granule != -1_i64) {
                        found = pg.granule;
                    }
                    off = pg.offset.wrapping_add(pg.size as u64);
                }
            }
            if found != -1_i64 {
                return found;
            }
            end = from;
            step = step.wrapping_mul(2u64);
        }
    }
    -1_i64
}

/* The serial number of the file's last page; false when none is found. */
unsafe fn last_serial(o: *mut ahogg, serial: *mut u32) -> bool {
    let mut end: u64 = (*o).size;
    {
        let mut step: u64 = (1 << 16) as u64;
        while end > (*o).first_page {
            let from: u64 = if end.wrapping_sub((*o).first_page) > step {
                end.wrapping_sub(step)
            } else {
                (*o).first_page
            };
            let mut found: bool = false;
            let mut pg: page_info = std::mem::zeroed();
            {
                let mut off: u64 = from;
                while !(find_page(o, off, end, (&raw mut pg))).is_null() {
                    (*serial) = pg.serial;
                    found = true;
                    off = pg.offset.wrapping_add(pg.size as u64);
                }
            }
            if found {
                return true;
            }
            end = from;
            step = step.wrapping_mul(2u64);
        }
    }
    false
}

unsafe fn add_link(o: *mut ahogg, l: *const link_info) -> bool {
    if (*o).nlinks == (*o).links_cap {
        let cap: i32 = if (*o).links_cap != 0 {
            (*o).links_cap * 2
        } else {
            4
        };
        let grown: *mut link_info = realloc(
            (*o).links as *mut c_void,
            (cap as usize).wrapping_mul(size_of::<link_info>()),
        ) as *mut link_info;
        if grown.is_null() {
            return false;
        }
        (*o).links = grown;
        (*o).links_cap = cap;
    }
    (*(*o).links.wrapping_offset(
        ({
            let slot = &raw mut (*o).nlinks;
            let prev = *slot;
            *slot = prev + 1;
            prev
        }) as isize,
    )) = *l;
    true
}

/* A chained file: walk its pages from `from` (where the first group
starts) and note each link that holds a stream of this kind. */
unsafe fn walk_links(o: *mut ahogg, from: u64) -> bool {
    let mut cur: link_info = link_info {
        begin: 0u64,
        end: 0,
        serial: 0,
        last_granule: 0,
    };
    let mut open: bool = false;
    let mut chosen: bool = false;
    let mut in_group: bool = false;
    let mut pg: page_info = std::mem::zeroed();
    let mut p: *const u8 = std::ptr::null();
    {
        let mut off: u64 = from;
        while !std::ptr::eq(
            {
                let slot = &raw mut p;
                *slot = find_page(o, off, (*o).size, (&raw mut pg));
                *slot
            },
            std::ptr::null_mut(),
        ) {
            if ((pg.flags as i32) & 2) != 0 {
                if !in_group {
                    /* A new group: the link before ends here. */
                    if chosen {
                        cur.end = pg.offset;
                        if !add_link(o, (&raw mut cur) as *const link_info) {
                            return false;
                        }
                    }
                    open = true;
                    chosen = false;
                    in_group = true;
                }
                if (!chosen) && (codec_of(p, (&raw mut pg) as *const page_info) == (*o).info.codec)
                {
                    chosen = true;
                    cur.begin = pg.offset;
                    cur.serial = pg.serial;
                    cur.last_granule = -1_i64;
                }
            } else {
                in_group = false;
                if (chosen && (pg.serial == cur.serial)) && (pg.granule != -1_i64) {
                    cur.last_granule = pg.granule;
                }
            }
            off = pg.offset.wrapping_add(pg.size as u64);
        }
    }
    if open && chosen {
        cur.end = (*o).size;
        if !add_link(o, (&raw mut cur) as *const link_info) {
            return false;
        }
    }
    true
}

unsafe fn new_ogg(read: ahogg_read_fn, user: *mut c_void, size: u64, in_order: bool) -> *mut ahogg {
    let o: *mut ahogg = calloc(1usize, size_of::<ahogg>()) as *mut ahogg;
    if !o.is_null() {
        (*o).window = malloc(WINDOW as usize) as *mut u8;
        (*o).page = malloc(PAGE_MAX as usize) as *mut u8;
    }
    if (o.is_null() || ((*o).window).is_null()) || ((*o).page).is_null() {
        ahogg_close(o);
        return std::ptr::null_mut();
    }
    (*o).read = read;
    (*o).user = user;
    (*o).size = size;
    (*o).limit = size;
    (*o).in_order = in_order;
    (*o).info.last_granule = -1_i64;
    o
}

unsafe fn failed(
    o: *mut ahogg,
    why: *const std::ffi::c_char,
    error: *mut *const std::ffi::c_char,
) -> *mut ahogg {
    if !error.is_null() {
        (*error) = why;
    }
    ahogg_close(o);
    std::ptr::null_mut()
}

#[no_mangle]
pub unsafe extern "C" fn ahogg_open(
    read: ahogg_read_fn,
    user: *mut c_void,
    size: u64,
    error: *mut *const std::ffi::c_char,
) -> *mut ahogg {
    let o: *mut ahogg = new_ogg(read, user, size, false);
    if o.is_null() {
        return failed(o, c"out of memory".as_ptr(), error);
    }

    /* The streams' first pages come first; take the first one whose sound
    can be decoded. */
    let mut pg: page_info = std::mem::zeroed();
    let mut p: *const u8 = find_page(o, 0u64, FIRST_PAGE_WITHIN as u64, (&raw mut pg));
    let group: u64 = if !p.is_null() { pg.offset } else { 0u64 };
    let mut found: bool = false;
    while ((!p.is_null()) && (((pg.flags as i32) & 2) != 0)) && (!found) {
        let codec: i32 = codec_of(p, (&raw mut pg) as *const page_info);
        if codec >= 0 {
            (*o).info.codec = codec;
            (*o).info.serial = pg.serial;
            (*o).first_page = pg.offset;
            found = true;
        } else {
            p = find_page(
                o,
                pg.offset.wrapping_add(pg.size as u64),
                (*o).size,
                (&raw mut pg),
            );
        }
    }
    if !found {
        return failed(
            o,
            if p.is_null() {
                c"not an Ogg file".as_ptr()
            } else {
                c"the Ogg file holds no Vorbis, FLAC or Opus sound".as_ptr()
            },
            error,
        );
    }
    start_over(o, (*o).first_page);
    let why: *const std::ffi::c_char = read_headers(o);
    if !why.is_null() {
        return failed(o, why, error);
    }

    /* The group's streams. When the file's last page belongs to none of
    them, the file is chained: walk it for its links. */
    let mut group_serials: [u32; 64] = [0; 64];
    let mut nserials: i32 = 0;
    {
        let mut off: u64 = group;
        while ((nserials < 64) && (!(find_page(o, off, (*o).size, (&raw mut pg))).is_null()))
            && (((pg.flags as i32) & 2) != 0)
        {
            group_serials[({
                let slot = &raw mut nserials;
                let prev = *slot;
                *slot = prev + 1;
                prev
            }) as usize] = pg.serial;
            off = pg.offset.wrapping_add(pg.size as u64);
        }
    }
    let mut last: u32 = 0;
    let mut chained: bool = last_serial(o, (&raw mut last));
    {
        let mut i: i32 = 0;
        while (i < nserials) && chained {
            chained = group_serials[i as usize] != last;
            i += 1;
        }
    }
    if chained {
        if !walk_links(o, group) {
            return failed(o, c"out of memory".as_ptr(), error);
        }

        /* The walk finds the stream taken above first. */
        chained = ((*o).nlinks > 1) && ((*(*o).links).begin == (*o).first_page);
    }
    if !chained {
        let mut only: link_info = link_info {
            begin: (*o).first_page,
            end: (*o).size,
            serial: (*o).info.serial,
            last_granule: find_last_granule(o),
        };
        (*o).nlinks = 0;
        if !add_link(o, (&raw mut only) as *const link_info) {
            return failed(o, c"out of memory".as_ptr(), error);
        }
    }
    (*o).limit = (*(*o).links).end;
    (*o).info.last_granule = (*(*o).links).last_granule;
    (*o).info.streams = (*o).nlinks;
    ahogg_seek(o, -1_i64);

    /* back to the first sound packet */
    if !error.is_null() {
        (*error) = std::ptr::null();
    }
    o
}

/* In order: passes over pages until the first page of a stream of kind
`want` (any handled when negative), and reads that stream's headers.
With `need_sound`, a first page counts only after a page that is no
stream's first: a new group, not another stream of the group in hand. */
unsafe fn next_in_order(
    o: *mut ahogg,
    want: i32,
    mut need_sound: bool,
    why: *mut *const std::ffi::c_char,
) -> bool {
    let mut pg: page_info = std::mem::zeroed();
    let mut p: *const u8 = std::ptr::null();
    (*why) = std::ptr::null();
    while !std::ptr::eq(
        {
            let slot = &raw mut p;
            *slot = find_page(o, (*o).next_page, (*o).limit, (&raw mut pg));
            *slot
        },
        std::ptr::null_mut(),
    ) {
        (*o).next_page = pg.offset.wrapping_add(pg.size as u64);
        if ((pg.flags as i32) & 2) == 0 {
            need_sound = false;
            continue;
        }
        let codec: i32 = codec_of(p, (&raw mut pg) as *const page_info);
        if (need_sound || (codec < 0)) || ((want >= 0) && (codec != want)) {
            continue;
        }
        (*o).info.codec = codec;
        (*o).info.serial = pg.serial;
        (*o).first_page = pg.offset;
        start_over(o, (*o).next_page);
        take_page(o, p, (&raw mut pg) as *const page_info);
        (*why) = read_headers(o);
        if (*why).is_null() {
            return true;
        }

        /* Damaged headers: look on from here (bytes are not read twice). */
        start_over(o, (*o).next_page);
        need_sound = true;
    }
    false
}

#[no_mangle]
pub unsafe extern "C" fn ahogg_open_stream(
    read: ahogg_read_fn,
    user: *mut c_void,
    error: *mut *const std::ffi::c_char,
) -> *mut ahogg {
    let o: *mut ahogg = new_ogg(read, user, u64::MAX, true);
    if o.is_null() {
        return failed(o, c"out of memory".as_ptr(), error);
    }

    /* A stream joined part way starts in the middle of a page. */
    let mut pg: page_info = std::mem::zeroed();
    if (find_page(
        o,
        0u64,
        (FIRST_PAGE_WITHIN + PAGE_MAX) as u64,
        (&raw mut pg),
    ))
    .is_null()
    {
        return failed(o, c"not an Ogg stream".as_ptr(), error);
    }
    (*o).next_page = pg.offset;
    let mut why: *const std::ffi::c_char = std::ptr::null();
    if !next_in_order(o, -1, false, (&raw mut why)) {
        return failed(
            o,
            if !why.is_null() {
                why
            } else {
                c"the Ogg stream ended before a Vorbis, FLAC or Opus stream started".as_ptr()
            },
            error,
        );
    }
    if !error.is_null() {
        (*error) = std::ptr::null();
    }
    o
}

#[no_mangle]
pub unsafe extern "C" fn ahogg_close(o: *mut ahogg) {
    if o.is_null() {
        return;
    }
    for i in 0..3 {
        free((*o).header[i as usize] as *mut c_void);
    }
    free((*o).links as *mut c_void);
    free((*o).window as *mut c_void);
    free((*o).page as *mut c_void);
    free((*o).packet as *mut c_void);
    free(o as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahogg_get_info(o: *const ahogg) -> *const ahogg_info {
    (&raw const (*o).info)
}

#[no_mangle]
pub unsafe extern "C" fn ahogg_header(
    o: *const ahogg,
    index: i32,
    data: *mut *const u8,
    bytes: *mut usize,
) -> bool {
    if (!(0..3).contains(&index) || (index >= (*o).info.headers))
        || ((*o).header[index as usize]).is_null()
    {
        return false;
    }
    (*data) = (*o).header[index as usize] as *const u8;
    (*bytes) = (*o).header_bytes[index as usize];
    true
}

/* ---- chains ------------------------------------------------------------------------- */

/* Read at random: moves to link `index`. */
unsafe fn select_link(o: *mut ahogg, index: i32) -> bool {
    let l: *const link_info =
        (&raw mut (*(*o).links.wrapping_offset(index as isize))) as *const link_info;
    (*o).info.serial = (*l).serial;
    (*o).info.stream = index;
    (*o).info.last_granule = (*l).last_granule;
    (*o).first_page = (*l).begin;
    (*o).limit = (*l).end;
    start_over(o, (*l).begin);
    (read_headers(o)).is_null()
}

/* reading goes on with the first sound packet */
#[no_mangle]
pub unsafe extern "C" fn ahogg_select_stream(o: *mut ahogg, index: i32) -> bool {
    if ((*o).in_order || (index < 0)) || (index >= (*o).nlinks) {
        return false;
    }
    let was: i32 = (*o).info.stream;
    if select_link(o, index) {
        return true;
    }
    select_link(o, was);

    /* it was read before */
    false
}

#[no_mangle]
pub unsafe extern "C" fn ahogg_next_stream(o: *mut ahogg) -> bool {
    if !(*o).in_order {
        {
            let mut k: i32 = (*o).info.stream + 1;
            while k < (*o).nlinks {
                if ahogg_select_stream(o, k) {
                    return true;
                }
                k += 1;
            }
        }

        /* None: reading stays at the end, not back at this stream's start. */
        (*o).held = false;
        (*o).stream_ended = true;
        (*o).seg_at = (*o).cur.segs;
        (*o).partial = false;
        return false;
    }

    /* What is left of this stream goes, up to the next group. */
    let mut why: *const std::ffi::c_char = std::ptr::null();
    if !next_in_order(o, (*o).info.codec, !(*o).past_first, (&raw mut why)) {
        return false;
    }
    (*o).info.stream += 1;
    true
}

/* ---- seeking ----------------------------------------------------------------------- */

/* Walks the pages from `from` while their granule positions stay at or
below `target`, and gives the best place to start reading: a page on
which a packet starts and ends, or else the page on which the packet
that ends on such a page started. The first granule position handed
over from there is then that page's. NO_PLACE when there is none. */
unsafe fn seek_scan(o: *mut ahogg, from: u64, target: i64) -> u64 {
    let mut best: u64 = u64::MAX;
    let mut last_start: u64 = u64::MAX;
    let mut pg: page_info = std::mem::zeroed();
    {
        let mut off: u64 = from;
        while !(find_page(o, off, (*o).limit, (&raw mut pg))).is_null() {
            if pg.serial != (*o).info.serial {
                off = pg.offset.wrapping_add(pg.size as u64);
                continue;
            }
            if pg.granule > target {
                break;
            }
            let p: *const u8 = fetch(o, pg.offset, pg.size);
            if p.is_null() {
                break;
            }
            let continued: bool = ((pg.flags as i32) & 1) != 0;
            let mut starts: bool = (!continued) && (pg.segs > 0);
            let mut ends: i32 = 0;
            for i in 0..pg.segs {
                if ((*p.wrapping_offset((27 + i) as isize)) as i32) < 255 {
                    ends += 1;
                    if (i + 1) < pg.segs {
                        starts = true;
                    }
                }
            }
            if pg.granule != -1_i64 {
                if ends > (if continued { 1 } else { 0 }) {
                    best = pg.offset;
                } else {
                    if last_start != u64::MAX {
                        best = last_start;
                    }
                }
            }
            if starts {
                last_start = pg.offset;
            }
            if ((pg.flags as i32) & 4) != 0 {
                break;
            }
            off = pg.offset.wrapping_add(pg.size as u64);
        }
    }
    best
}

/* The granule position of the first of the stream's pages that has one,
from `from` on and starting before `limit`; -2 when there is none. */
unsafe fn granule_after(o: *mut ahogg, from: u64, limit: u64) -> i64 {
    let mut pg: page_info = std::mem::zeroed();
    {
        let mut off: u64 = from;
        while !(find_page(o, off, limit, (&raw mut pg))).is_null() {
            if (pg.serial == (*o).info.serial) && (pg.granule != -1_i64) {
                return pg.granule;
            }
            off = pg.offset.wrapping_add(pg.size as u64);
        }
    }
    -2_i64
}

#[no_mangle]
pub unsafe extern "C" fn ahogg_seek(o: *mut ahogg, granule: i64) -> bool {
    if (*o).in_order {
        return false;
    }
    let mut place: u64 = u64::MAX;
    let end: u64 = if (*o).limit < (*o).size {
        (*o).limit
    } else {
        (*o).size
    };
    if ((granule >= 0i64) && ((*o).audio_from != 0)) && ((*o).audio_from < end) {
        /* Halve the stretch of file the place lies in, then walk. */
        let mut lo: u64 = (*o).audio_from;
        let mut hi: u64 = end;
        while hi.wrapping_sub(lo) > (SEEK_CLOSE as u64) {
            let mid: u64 = lo.wrapping_add(hi.wrapping_sub(lo) / 2u64);
            let g: i64 = granule_after(o, mid, hi);
            if (g >= 0i64) && (g <= granule) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        place = seek_scan(o, lo, granule);

        /* No place to start from there: look further back. */
        {
            let mut back: u64 = (SEEK_CLOSE * 4) as u64;
            while (place == u64::MAX) && (lo > (*o).audio_from) {
                lo = if lo.wrapping_sub((*o).audio_from) > back {
                    lo.wrapping_sub(back)
                } else {
                    (*o).audio_from
                };
                place = seek_scan(o, lo, granule);
                back = back.wrapping_mul(4u64);
            }
        }
    }
    if place != u64::MAX {
        start_over(o, place);
        (*o).past_first = true;
        return true;
    }

    /* From the start: past the headers again. */
    start_over(o, (*o).first_page);
    let mut data: *const u8 = std::ptr::null();
    let mut bytes: usize = 0;
    let mut g: i64 = 0;
    {
        let mut i: i32 = 0;
        while i < (*o).info.headers {
            if !any_packet(o, (&raw mut data), (&raw mut bytes), (&raw mut g)) {
                break;
            }
            i += 1;
        }
    }
    false
}
