use super::*;

/* Vorbis I decoder, written from the Vorbis I specification (xiph.org).

A Vorbis stream sets itself up in its third header: codebooks (Huffman
codes, some with tables of vector values), floors (the rough shape of
the spectrum: line segments, or the response of an LSP filter),
residues (the fine detail, cut into partitions, each coded with books
its class chooses), mappings (which floor and residue each channel uses,
and which channels are coupled) and modes (a block size and a mapping).
Each sound packet names a mode. Its spectrum, channel by channel, is
floor times residue; an inverse MDCT turns it to time, and it is
windowed and overlapped with the packet before. */
const MAX_ENTRIES: i32 = 1048576;
const MAX_VALUES: i32 = 4194304;
const MAX_X: i32 = 65;
const MAX_CLASSIFY: i32 = 32768;

/* entries in one codebook, and in all of them
together: each costs a byte while the setup
is read, and a used one 8 bytes of tree */

/* vector values in all the codebooks together */

/* points of a type 1 floor */

/* partitions in one residue: 8 channels of 4096 lines */

/* ---- reading bits ------------------------------------------------------------- */

/* Vorbis packs bits from the lowest of each byte up. Reading past the end
of the packet sets `end`, and every read after that gives 0. */
#[repr(C)]
#[derive(Copy, Clone)]
struct bits {
    p: *const u8,
    len: usize,
    pos: usize,
    /* pos counts bits */
    end: bool,
}
unsafe fn get(b: *mut bits, n: i32) -> u32
/* n = 0..32 */
{
    if (*b).end {
        return 0u32;
    }
    if n == 0 {
        return 0u32;
    }
    if (n as u64)
        > ((*b).len as u64)
            .wrapping_mul(8u64)
            .wrapping_sub((*b).pos as u64)
    {
        (*b).end = true;
        (*b).pos = (*b).len.wrapping_mul(8usize);
        return 0u32;
    }
    let byte: usize = (*b).pos >> 3;
    let mut w: u64 = 0u64;
    {
        let mut i: i32 = 0;
        while (i < 5) && (byte.wrapping_add(i as usize) < (*b).len) {
            w |= ((*(*b).p.wrapping_add(byte.wrapping_add(i as usize))) as u64) << (8 * i);
            i += 1;
        }
    }
    w >>= (*b).pos & 7usize;
    ({
        let slot = &raw mut (*b).pos;
        *slot = (*slot).wrapping_add(n as usize);
    });
    (w & (1u64 << n).wrapping_sub(1u64)) as u32
}

unsafe fn get1(b: *mut bits) -> i32 {
    if (*b).end || ((*b).pos >= (*b).len.wrapping_mul(8usize)) {
        (*b).end = true;
        return 0;
    }
    let v: i32 = (((*(*b).p.wrapping_add((*b).pos >> 3)) as i32) >> ((*b).pos & 7usize)) & 1;
    (*b).pos = (*b).pos.wrapping_add(1);
    v
}

unsafe fn ilog(mut x: u32) -> i32 {
    let mut n: i32 = 0;
    while x != 0 {
        n += 1;
        x >>= 1;
    }
    n
}

unsafe fn unpack_float(x: u32) -> f32 {
    let mut mantissa: f64 = (x & 2097151u32) as f64;
    let exponent: i32 = ((x & 2145386496u32) >> 21) as i32;
    if (x & 2147483648u32) != 0 {
        mantissa = -mantissa;
    }
    (mantissa * 2.0f64.powi(exponent - 788)) as f32
}

/* ---- the setup ---------------------------------------------------------------- */
#[repr(C)]
#[derive(Copy, Clone)]
struct book {
    dims: i32,
    entries: i32,
    single: i32,
    /* the one used entry of a book with only one, else -1 */
    tree: *mut i32,
    /* two children per node: 0 none yet, > 0 a node, < 0 entry -1 - value */
    values: *mut f32,
}

/* dims per entry; NULL when the book has no value table */
#[repr(C)]
#[derive(Copy, Clone)]
struct floor_setup {
    kind_: i32,
    /* type 0 */
    order: i32,
    rate: i32,
    bark_size: i32,
    amp_bits: i32,
    amp_offset: i32,
    nbooks: i32,
    booklist: [u8; 16],
    map: [*mut i32; 2],
    /* per block size: a bark-scale place for each line */

    /* type 1 */
    partitions: i32,
    mult: i32,
    values: i32,
    pclass: [u8; 31],
    cdim: [u8; 16],
    csub: [u8; 16],
    cmaster: [u8; 16],
    subbooks: [[i16; 8]; 16],
    x: [u16; 65],
    sorted: [u8; 65],
    low: [u8; 65],
    high: [u8; 65],
}
#[repr(C)]
#[derive(Copy, Clone)]
struct residue_setup {
    kind_: i32,
    begin: u32,
    end: u32,
    psize: u32,
    classes: i32,
    classbook: i32,
    books: [[i16; 8]; 64],
}
#[repr(C)]
#[derive(Copy, Clone)]
struct mapping_setup {
    submaps: i32,
    steps: i32,
    mag: [u8; 256],
    ang: [u8; 256],
    mux: [u8; 8],
    sfloor: [u8; 16],
    sres: [u8; 16],
}
#[repr(C)]
#[derive(Copy, Clone)]
struct mode_setup {
    blockflag: i32,
    mapping: i32,
}
#[repr(C)]
#[derive(Copy, Clone)]
pub struct ahvorbis_decoder {
    error: *const std::ffi::c_char,
    stage: i32,
    /* headers taken */
    format: ahvorbis_format,
    channels: i32,
    bs: [i32; 2],
    /* block sizes */
    books: *mut book,
    book_count: i32,
    values_total: usize,
    entries_total: usize,
    floors: *mut floor_setup,
    floor_count: i32,
    residues: *mut residue_setup,
    residue_count: i32,
    mappings: *mut mapping_setup,
    mapping_count: i32,
    modes: [mode_setup; 64],
    mode_count: i32,
    /* working space, sized once the block sizes are known */
    saved: [*mut f32; 8],
    /* the right half of the last block, windowed */
    spec: [*mut f32; 8],
    /* residue, then spectrum */
    curve: [*mut f32; 8],
    /* floor */
    flat: *mut f32,
    /* residue type 2, all channels interleaved */
    time: *mut f32,
    /* one block from the transform */
    slope: [*mut f32; 2],
    /* rising half of the window, per block size */
    twr: [*mut f32; 2],
    twi: [*mut f32; 2],
    /* MDCT twiddles, per block size */
    fft_cos: *mut f32,
    fft_sin: *mut f32,
    re: *mut f32,
    im: *mut f32,
    u: *mut f32,
    fft_order: *mut u16,
    fft_bits: i32,
    classes: *mut u8,
    prev_n: i32,
    primed: bool,
}
static channel_place: [[u8; 8]; 8] = [
    [0; 8],
    [0u8, 1u8, 0, 0, 0, 0, 0, 0],
    [0u8, 2u8, 1u8, 0, 0, 0, 0, 0],
    [0u8, 1u8, 2u8, 3u8, 0, 0, 0, 0],
    [0u8, 2u8, 1u8, 3u8, 4u8, 0, 0, 0],
    [0u8, 2u8, 1u8, 4u8, 5u8, 3u8, 0, 0],
    [0u8, 2u8, 1u8, 5u8, 6u8, 4u8, 3u8, 0],
    [0u8, 2u8, 1u8, 6u8, 7u8, 4u8, 5u8, 3u8],
];
static channel_mask: [u32; 8] = [4u32, 3u32, 7u32, 51u32, 55u32, 63u32, 1807u32, 1599u32];

/* centre */

/* left, right */

/* left, right, centre */

/* front left and right, back left and right */

/* front left, right and centre, back left and right */

/* the same and LFE */

/* front left, right and centre, LFE, back centre, side left and right */

/* front left, right and centre, LFE, back left and right, side left and right */
#[no_mangle]
pub unsafe extern "C" fn ahvorbis_decoder_new() -> *mut ahvorbis_decoder {
    calloc(1usize, size_of::<ahvorbis_decoder>()) as *mut ahvorbis_decoder
}

#[no_mangle]
pub unsafe extern "C" fn ahvorbis_decoder_free(d: *mut ahvorbis_decoder) {
    if d.is_null() {
        return;
    }
    {
        let mut i: i32 = 0;
        while i < (*d).book_count {
            free((*(*d).books.wrapping_offset(i as isize)).tree as *mut c_void);
            free((*(*d).books.wrapping_offset(i as isize)).values as *mut c_void);
            i += 1;
        }
    }
    free((*d).books as *mut c_void);
    {
        let mut i: i32 = 0;
        while i < (*d).floor_count {
            free((*(*d).floors.wrapping_offset(i as isize)).map[0] as *mut c_void);
            free((*(*d).floors.wrapping_offset(i as isize)).map[1] as *mut c_void);
            i += 1;
        }
    }
    free((*d).floors as *mut c_void);
    free((*d).residues as *mut c_void);
    free((*d).mappings as *mut c_void);
    for c in 0..8 {
        free((*d).saved[c as usize] as *mut c_void);
        free((*d).spec[c as usize] as *mut c_void);
        free((*d).curve[c as usize] as *mut c_void);
    }
    free((*d).flat as *mut c_void);
    free((*d).time as *mut c_void);
    for k in 0..2 {
        free((*d).slope[k as usize] as *mut c_void);
        free((*d).twr[k as usize] as *mut c_void);
        free((*d).twi[k as usize] as *mut c_void);
    }
    free((*d).fft_cos as *mut c_void);
    free((*d).fft_sin as *mut c_void);
    free((*d).re as *mut c_void);
    free((*d).im as *mut c_void);
    free((*d).u as *mut c_void);
    free((*d).fft_order as *mut c_void);
    free((*d).classes as *mut c_void);
    free(d as *mut c_void);
}

#[no_mangle]
pub unsafe extern "C" fn ahvorbis_decoder_reset(d: *mut ahvorbis_decoder) {
    (*d).primed = false;
}

#[no_mangle]
pub unsafe extern "C" fn ahvorbis_decoder_error(
    d: *const ahvorbis_decoder,
) -> *const std::ffi::c_char {
    (*d).error
}

unsafe fn fail(d: *mut ahvorbis_decoder, why: *const std::ffi::c_char) -> bool {
    if ((*d).error).is_null() {
        (*d).error = why;
    }
    false
}

/* ---- codebooks ---------------------------------------------------------------- */

/* The depths, 1 to 32, at or below `depth`. */
unsafe fn depths_from(depth: i32) -> u64 {
    (1u64 << 33).wrapping_sub(1u64) & (!(1u64 << depth).wrapping_sub(1u64))
}

/* The depths at which a child of a node has a free place below it. */
unsafe fn child_room(child: i32, depth: i32, room: *const u64) -> u64 {
    if child == 0 {
        depths_from(depth)
    } else {
        if child < 0 {
            0u64
        } else {
            *room.wrapping_offset(child as isize)
        }
    }
}

/* Gives the used entries their codewords, as the specification says: in
entry order, each takes the lowest codeword of its length still free
(the leftmost free place at that depth of the tree). Each node keeps the
depths at which its part of the tree has a free place, so finding one is
one walk down. A complete tree of `used` leaves has used - 1 nodes, so
more than that means the tree cannot come out complete. False when the
lengths do not make a complete tree. */
unsafe fn build_tree(k: *mut book, lengths: *const u8, used: i32) -> bool {
    let room: *mut u64 = malloc((used as usize).wrapping_mul(size_of::<u64>())) as *mut u64;
    (*k).tree = calloc((used as usize).wrapping_mul(2usize), size_of::<i32>()) as *mut i32;
    if room.is_null() || ((*k).tree).is_null() {
        free(room as *mut c_void);
        return false;
    }
    let mut nodes: i32 = 1;
    (*room) = depths_from(1);
    let mut ok: bool = true;
    {
        let mut e: i32 = 0;
        while (e < (*k).entries) && ok {
            let len: i32 = (*lengths.wrapping_offset(e as isize)) as i32;
            if len == 0 {
                e += 1;
                continue;
            }
            let want: u64 = 1u64 << len;
            if ((*room) & want) == 0 {
                ok = false;

                /* no codeword of that length is left */
                break;
            }
            let mut path: [i32; 33] = [0; 33];
            let mut node: i32 = 0;
            for depth in 0..len {
                path[depth as usize] = node;
                let side: i32 = if (child_room(
                    *(*k).tree.wrapping_offset((2 * node) as isize),
                    depth + 1,
                    room as *const u64,
                ) & want)
                    != 0
                {
                    0
                } else {
                    1
                };
                let slot: *mut i32 =
                    (&raw mut (*(*k).tree.wrapping_offset(((2 * node) + side) as isize)));
                if (depth + 1) == len {
                    (*slot) = (-1) - e;
                    break;
                }
                if (*slot) == 0 {
                    if nodes == used {
                        ok = false;
                        break;
                    }
                    (*slot) = {
                        let slot = &raw mut nodes;
                        let prev = *slot;
                        *slot = prev + 1;
                        prev
                    };
                }
                node = *slot;
            }
            {
                let mut depth: i32 = len - 1;
                while (depth >= 0) && ok {
                    let n: i32 = path[depth as usize];
                    (*room.wrapping_offset(n as isize)) = child_room(
                        *(*k).tree.wrapping_offset((2 * n) as isize),
                        depth + 1,
                        room as *const u64,
                    ) | child_room(
                        *(*k).tree.wrapping_offset(((2 * n) + 1) as isize),
                        depth + 1,
                        room as *const u64,
                    );
                    depth -= 1;
                }
            }
            e += 1;
        }
    }
    if ok && ((*room) != 0) {
        ok = false;
    }

    /* places left over: the tree is incomplete */
    free(room as *mut c_void);
    ok
}

/* Reads one codeword: the entry number, or -1 at the end of the packet. */
unsafe fn decode(k: *const book, b: *mut bits) -> i32 {
    if (*k).single >= 0 {
        get1(b);

        /* the one codeword is one bit, of either value */
        return if (*b).end { -1 } else { (*k).single };
    }
    if ((*k).tree).is_null() {
        return -1;
    }
    let mut node: i32 = 0;
    {
        loop {
            let bit: i32 = get1(b);
            if (*b).end {
                return -1;
            }
            let c: i32 = *(*k).tree.wrapping_offset(((2 * node) + bit) as isize);
            if c < 0 {
                return (-1) - c;
            }
            if c == 0 {
                return -1;
            }
            node = c;
        }
    }
}

/* The greatest whole number whose `dims`th power is at most `entries`. */
unsafe fn lookup1_values(entries: u64, dims: i32) -> u64 {
    let mut r: u64 = ((entries as f64).powf(1f64 / (dims as f64))).floor() as u64;
    {
        loop {
            /* (r + 1)^dims <= entries means r is too small. */
            let mut p: u64 = 1u64;
            let mut i: i32 = 0;
            {
                i = 0;
                while (i < dims) && (p <= entries) {
                    p = p.wrapping_mul(r.wrapping_add(1u64));
                    i += 1;
                }
            }
            if (i == dims) && (p <= entries) {
                r = r.wrapping_add(1);
            } else {
                break;
            }
        }
    }
    {
        loop {
            let mut p: u64 = 1u64;
            let mut i: i32 = 0;
            {
                i = 0;
                while (i < dims) && (p <= entries) {
                    p = p.wrapping_mul(r);
                    i += 1;
                }
            }
            if (r > 1u64) && ((i < dims) || (p > entries)) {
                r = r.wrapping_sub(1);
            } else {
                break;
            }
        }
    }
    r
}

unsafe fn read_book(d: *mut ahvorbis_decoder, b: *mut bits, k: *mut book) -> bool {
    (*k).single = -1;
    if get(b, 24) != 5653314u32 {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    (*k).dims = get(b, 16) as i32;
    (*k).entries = get(b, 24) as i32;
    if ((*b).end || ((*k).dims < 1)) || ((*k).entries < 1) {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    if ((*k).entries > MAX_ENTRIES)
        || ((*d).entries_total.wrapping_add((*k).entries as usize) > (MAX_ENTRIES as usize))
    {
        return fail(d, c"Vorbis codebooks too big to decode".as_ptr());
    }
    ({
        let slot = &raw mut (*d).entries_total;
        *slot = (*slot).wrapping_add((*k).entries as usize);
    });
    let lengths: *mut u8 = malloc((*k).entries as usize) as *mut u8;
    if lengths.is_null() {
        return fail(d, c"out of memory".as_ptr());
    }
    if get1(b) == 0 {
        let sparse: bool = get1(b) != 0;
        {
            let mut e: i32 = 0;
            while e < (*k).entries {
                (*lengths.wrapping_offset(e as isize)) = (if sparse && (get1(b) == 0) {
                    0
                } else {
                    (get(b, 5).wrapping_add(1u32) as u8) as i32
                }) as u8;
                e += 1;
            }
        }
    } else {
        let mut at: i32 = 0;
        let mut length: i32 = (get(b, 5) as i32) + 1;
        while (at < (*k).entries) && (!(*b).end) {
            let count: i32 = get(b, ilog(((*k).entries - at) as u32)) as i32;
            if (count > ((*k).entries - at)) || ((count != 0) && (length > 32)) {
                free(lengths as *mut c_void);
                return fail(d, c"damaged Vorbis setup header".as_ptr());
            }
            memset(
                lengths.wrapping_offset(at as isize) as *mut c_void,
                length,
                count as usize,
            );
            at += count;
            length += 1;
            if length > 33 {
                break;
            }
        }
        if at < (*k).entries {
            (*b).end = true;
        }
    }
    let mut used: i32 = 0;
    let mut last: i32 = -1;
    {
        let mut e: i32 = 0;
        while e < (*k).entries {
            if (*lengths.wrapping_offset(e as isize)) != 0 {
                used += 1;
                last = e;
            }
            e += 1;
        }
    }
    let mut ok: bool = !(*b).end;
    if ok && (used == 1) {
        /* A book with one entry: its codeword must be stated as one bit. */
        ok = ((*lengths.wrapping_offset(last as isize)) as i32) == 1;
        (*k).single = last;
    } else {
        if ok && (used > 1) {
            ok = build_tree(k, lengths as *const u8, used);
        }
    }
    free(lengths as *mut c_void);
    if !ok {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    let kind_: i32 = get(b, 4) as i32;
    if kind_ == 0 {
        return true;
    }
    if kind_ > 2 {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    let minimum: f32 = unpack_float(get(b, 32));
    let delta: f32 = unpack_float(get(b, 32));
    let value_bits: i32 = (get(b, 4) as i32) + 1;
    let sequence: bool = get1(b) != 0;
    let total: u64 = ((*k).entries as u64).wrapping_mul((*k).dims as u64);
    let count: u64 = if kind_ == 1 {
        lookup1_values((*k).entries as u64, (*k).dims)
    } else {
        total
    };
    if (*b).end {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    if ((*d).values_total as u64).wrapping_add(total) > (MAX_VALUES as u64) {
        return fail(d, c"Vorbis codebooks too big to decode".as_ptr());
    }
    ({
        let slot = &raw mut (*d).values_total;
        *slot = (*slot).wrapping_add(total as usize);
    });
    let mult: *mut u32 = malloc((count as usize).wrapping_mul(size_of::<u32>())) as *mut u32;
    (*k).values = malloc((total as usize).wrapping_mul(size_of::<f32>())) as *mut f32;
    if mult.is_null() || ((*k).values).is_null() {
        free(mult as *mut c_void);
        return fail(d, c"out of memory".as_ptr());
    }
    for i in 0u64..count {
        (*mult.wrapping_offset(i as isize)) = get(b, value_bits);
    }
    if (*b).end {
        free(mult as *mut c_void);
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    {
        let mut e: i32 = 0;
        while e < (*k).entries {
            let mut last_value: f32 = 0f32;
            let mut divisor: u64 = 1u64;
            {
                let mut i: i32 = 0;
                while i < (*k).dims {
                    let at: u64 = if kind_ == 1 {
                        ((e as u64) / divisor) % count
                    } else {
                        (e as u64)
                            .wrapping_mul((*k).dims as u64)
                            .wrapping_add(i as u64)
                    };
                    let v: f32 = ((((*mult.wrapping_offset(at as isize)) as f32) * delta)
                        + minimum)
                        + last_value;
                    (*(*k).values.wrapping_add(
                        (e as usize)
                            .wrapping_mul((*k).dims as usize)
                            .wrapping_add(i as usize),
                    )) = v;
                    if sequence {
                        last_value = v;
                    }
                    divisor = divisor.wrapping_mul(count);
                    i += 1;
                }
            }
            e += 1;
        }
    }
    free(mult as *mut c_void);
    true
}

/* ---- floors: setup ------------------------------------------------------------ */
unsafe fn bark(x: f64) -> f64 {
    ((13.1f64 * (7.4E-4_f64 * x).atan()) + (2.24_f64 * ((1.85E-8f64 * x) * x).atan()))
        + (1.0E-4f64 * x)
}

unsafe fn read_floor(d: *mut ahvorbis_decoder, b: *mut bits, f: *mut floor_setup) -> bool {
    (*f).kind_ = get(b, 16) as i32;
    if (*f).kind_ == 0 {
        (*f).order = get(b, 8) as i32;
        (*f).rate = get(b, 16) as i32;
        (*f).bark_size = get(b, 16) as i32;
        (*f).amp_bits = get(b, 6) as i32;
        (*f).amp_offset = get(b, 8) as i32;
        (*f).nbooks = (get(b, 4) as i32) + 1;
        {
            let mut i: i32 = 0;
            while i < (*f).nbooks {
                (*f).booklist[i as usize] = get(b, 8) as u8;
                if ((*f).booklist[i as usize] as i32) >= (*d).book_count {
                    return fail(d, c"damaged Vorbis setup header".as_ptr());
                }
                i += 1;
            }
        }
        if ((((*b).end || ((*f).order < 1)) || ((*f).rate < 1)) || ((*f).bark_size < 1))
            || ((*f).amp_bits > 32)
        {
            return fail(d, c"damaged Vorbis setup header".as_ptr());
        }
        for k in 0..2 {
            let n: i32 = (*d).bs[k as usize] / 2;
            (*f).map[k as usize] = malloc((n as usize).wrapping_mul(size_of::<i32>())) as *mut i32;
            if ((*f).map[k as usize]).is_null() {
                return fail(d, c"out of memory".as_ptr());
            }
            let scale: f64 = ((*f).bark_size as f64) / bark(0.5f64 * ((*f).rate as f64));
            for i in 0..n {
                let m: i32 = (bark((((*f).rate as f64) * (i as f64)) / (2f64 * (n as f64))) * scale)
                    .floor() as i32;
                (*(*f).map[k as usize].wrapping_offset(i as isize)) = if m < ((*f).bark_size - 1) {
                    m
                } else {
                    (*f).bark_size - 1
                };
            }
        }
        return true;
    }
    if (*f).kind_ != 1 {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    (*f).partitions = get(b, 5) as i32;
    let mut max_class: i32 = -1;
    {
        let mut i: i32 = 0;
        while i < (*f).partitions {
            (*f).pclass[i as usize] = get(b, 4) as u8;
            if ((*f).pclass[i as usize] as i32) > max_class {
                max_class = (*f).pclass[i as usize] as i32;
            }
            i += 1;
        }
    }
    {
        let mut c: i32 = 0;
        while c <= max_class {
            (*f).cdim[c as usize] = get(b, 3).wrapping_add(1u32) as u8;
            (*f).csub[c as usize] = get(b, 2) as u8;
            if (*f).csub[c as usize] != 0 {
                (*f).cmaster[c as usize] = get(b, 8) as u8;
                if ((*f).cmaster[c as usize] as i32) >= (*d).book_count {
                    return fail(d, c"damaged Vorbis setup header".as_ptr());
                }
            }
            {
                let mut j: i32 = 0;
                while j < (1 << ((*f).csub[c as usize] as i32)) {
                    (*f).subbooks[c as usize][j as usize] = ((get(b, 8) as i32) - 1) as i16;
                    if ((*f).subbooks[c as usize][j as usize] as i32) >= (*d).book_count {
                        return fail(d, c"damaged Vorbis setup header".as_ptr());
                    }
                    j += 1;
                }
            }
            c += 1;
        }
    }
    (*f).mult = (get(b, 2) as i32) + 1;
    let range_bits: i32 = get(b, 4) as i32;
    (*f).x[0] = 0u16;
    (*f).x[1] = (1 << range_bits) as u16;
    (*f).values = 2;
    {
        let mut i: i32 = 0;
        while i < (*f).partitions {
            let c: i32 = (*f).pclass[i as usize] as i32;
            {
                let mut j: i32 = 0;
                while j < ((*f).cdim[c as usize] as i32) {
                    if (*f).values == MAX_X {
                        return fail(d, c"damaged Vorbis setup header".as_ptr());
                    }
                    (*f).x[({
                        let slot = &raw mut (*f).values;
                        let prev = *slot;
                        *slot = prev + 1;
                        prev
                    }) as usize] = get(b, range_bits) as u16;
                    j += 1;
                }
            }
            i += 1;
        }
    }
    if (*b).end {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }

    /* The points in order of place, and each one's neighbours among the
    points before it in the list. */
    {
        let mut i: i32 = 0;
        while i < (*f).values {
            (*f).sorted[i as usize] = i as u8;
            i += 1;
        }
    }
    {
        let mut i: i32 = 1;
        while i < (*f).values {
            {
                let mut j: i32 = i;
                while (j > 0)
                    && (((*f).x[(*f).sorted[(j - 1) as usize] as usize] as i32)
                        >= ((*f).x[(*f).sorted[j as usize] as usize] as i32))
                {
                    if ((*f).x[(*f).sorted[(j - 1) as usize] as usize] as i32)
                        == ((*f).x[(*f).sorted[j as usize] as usize] as i32)
                    {
                        return fail(d, c"damaged Vorbis setup header".as_ptr());
                    }
                    (*f).sorted.swap(j as usize, (j - 1) as usize);
                    j -= 1;
                }
            }
            i += 1;
        }
    }
    {
        let mut i: i32 = 2;
        while i < (*f).values {
            let mut lo: i32 = 0;
            let mut hi: i32 = 1;
            for j in 0..i {
                if (((*f).x[j as usize] as i32) < ((*f).x[i as usize] as i32))
                    && (((*f).x[j as usize] as i32) > ((*f).x[lo as usize] as i32))
                {
                    lo = j;
                }
                if (((*f).x[j as usize] as i32) > ((*f).x[i as usize] as i32))
                    && (((*f).x[j as usize] as i32) < ((*f).x[hi as usize] as i32))
                {
                    hi = j;
                }
            }
            (*f).low[i as usize] = lo as u8;
            (*f).high[i as usize] = hi as u8;
            i += 1;
        }
    }
    true
}

unsafe fn read_residue(d: *mut ahvorbis_decoder, b: *mut bits, r: *mut residue_setup) -> bool {
    (*r).kind_ = get(b, 16) as i32;
    if (*r).kind_ > 2 {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    (*r).begin = get(b, 24);
    (*r).end = get(b, 24);
    (*r).psize = get(b, 24).wrapping_add(1u32);
    (*r).classes = (get(b, 6) as i32) + 1;
    (*r).classbook = get(b, 8) as i32;
    if (*b).end || ((*r).classbook >= (*d).book_count) {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }

    /* The classes a codeword names must fit the book's entries. */
    let cb: *const book =
        (&raw mut (*(*d).books.wrapping_offset((*r).classbook as isize))) as *const book;
    let mut combos: u64 = 1u64;
    {
        let mut i: i32 = 0;
        while i < (*cb).dims {
            combos = combos.wrapping_mul((*r).classes as u64);
            if combos > ((*cb).entries as u64) {
                return fail(d, c"damaged Vorbis setup header".as_ptr());
            }
            i += 1;
        }
    }
    let mut cascade: [u8; 64] = [0; 64];
    {
        let mut c: i32 = 0;
        while c < (*r).classes {
            let low: i32 = get(b, 3) as i32;
            let high: i32 = if get1(b) != 0 { get(b, 5) as i32 } else { 0 };
            cascade[c as usize] = ((high * 8) + low) as u8;
            c += 1;
        }
    }
    {
        let mut c: i32 = 0;
        while c < (*r).classes {
            for pass in 0..8 {
                (*r).books[c as usize][pass as usize] = -1_i16;
                if ((cascade[c as usize] as i32) & (1 << pass)) != 0 {
                    let k: i32 = get(b, 8) as i32;
                    if (k >= (*d).book_count)
                        || ((*(*d).books.wrapping_offset(k as isize)).values).is_null()
                    {
                        return fail(d, c"damaged Vorbis setup header".as_ptr());
                    }
                    (*r).books[c as usize][pass as usize] = k as i16;
                }
            }
            c += 1;
        }
    }
    if (*b).end {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    true
}

unsafe fn read_mapping(d: *mut ahvorbis_decoder, b: *mut bits, m: *mut mapping_setup) -> bool {
    if get(b, 16) != 0u32 {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    (*m).submaps = if get1(b) != 0 {
        (get(b, 4) as i32) + 1
    } else {
        1
    };
    (*m).steps = if get1(b) != 0 {
        (get(b, 8) as i32) + 1
    } else {
        0
    };
    let channel_bits: i32 = ilog(((*d).channels as u32).wrapping_sub(1u32));
    {
        let mut i: i32 = 0;
        while i < (*m).steps {
            (*m).mag[i as usize] = get(b, channel_bits) as u8;
            (*m).ang[i as usize] = get(b, channel_bits) as u8;
            if ((((*m).mag[i as usize] as i32) == ((*m).ang[i as usize] as i32))
                || (((*m).mag[i as usize] as i32) >= (*d).channels))
                || (((*m).ang[i as usize] as i32) >= (*d).channels)
            {
                return fail(d, c"damaged Vorbis setup header".as_ptr());
            }
            i += 1;
        }
    }
    if get(b, 2) != 0u32 {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    {
        let mut c: i32 = 0;
        while c < (*d).channels {
            (*m).mux[c as usize] = (if (*m).submaps > 1 {
                (get(b, 4) as u8) as i32
            } else {
                0
            }) as u8;
            if ((*m).mux[c as usize] as i32) >= (*m).submaps {
                return fail(d, c"damaged Vorbis setup header".as_ptr());
            }
            c += 1;
        }
    }
    {
        let mut s: i32 = 0;
        while s < (*m).submaps {
            get(b, 8);
            (*m).sfloor[s as usize] = get(b, 8) as u8;
            (*m).sres[s as usize] = get(b, 8) as u8;
            if (((*m).sfloor[s as usize] as i32) >= (*d).floor_count)
                || (((*m).sres[s as usize] as i32) >= (*d).residue_count)
            {
                return fail(d, c"damaged Vorbis setup header".as_ptr());
            }
            s += 1;
        }
    }
    if (*b).end {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    true
}

/* Sizes the working space and the transform's tables. */
unsafe fn set_up_transform(d: *mut ahvorbis_decoder) -> bool {
    let big: i32 = (*d).bs[1];
    let maxhalf: i32 = big / 4;
    {
        let mut c: i32 = 0;
        while c < (*d).channels {
            (*d).saved[c as usize] = calloc((big as usize) / 2usize, size_of::<f32>()) as *mut f32;
            (*d).spec[c as usize] =
                malloc(((big as usize) / 2usize).wrapping_mul(size_of::<f32>())) as *mut f32;
            (*d).curve[c as usize] =
                malloc(((big as usize) / 2usize).wrapping_mul(size_of::<f32>())) as *mut f32;
            if (((*d).saved[c as usize]).is_null() || ((*d).spec[c as usize]).is_null())
                || ((*d).curve[c as usize]).is_null()
            {
                return false;
            }
            c += 1;
        }
    }
    (*d).flat = malloc(
        ((big as usize) / 2usize)
            .wrapping_mul((*d).channels as usize)
            .wrapping_mul(size_of::<f32>()),
    ) as *mut f32;
    (*d).time = malloc((big as usize).wrapping_mul(size_of::<f32>())) as *mut f32;
    (*d).re = malloc((maxhalf as usize).wrapping_mul(size_of::<f32>())) as *mut f32;
    (*d).im = malloc((maxhalf as usize).wrapping_mul(size_of::<f32>())) as *mut f32;
    (*d).u = malloc(((big as usize) / 2usize).wrapping_mul(size_of::<f32>())) as *mut f32;
    (*d).fft_cos = malloc(((maxhalf as usize) / 2usize).wrapping_mul(size_of::<f32>())) as *mut f32;
    (*d).fft_sin = malloc(((maxhalf as usize) / 2usize).wrapping_mul(size_of::<f32>())) as *mut f32;
    (*d).fft_order = malloc((maxhalf as usize).wrapping_mul(size_of::<u16>())) as *mut u16;
    (*d).classes = malloc(MAX_CLASSIFY as usize) as *mut u8;
    if (((((((((*d).flat).is_null() || ((*d).time).is_null()) || ((*d).re).is_null())
        || ((*d).im).is_null())
        || ((*d).u).is_null())
        || ((*d).fft_cos).is_null())
        || ((*d).fft_sin).is_null())
        || ((*d).fft_order).is_null())
        || ((*d).classes).is_null()
    {
        return false;
    }
    for k in 0..2 {
        let half: i32 = (*d).bs[k as usize] / 2;
        let lines: i32 = half;
        (*d).slope[k as usize] = malloc((half as usize).wrapping_mul(size_of::<f32>())) as *mut f32;
        (*d).twr[k as usize] =
            malloc(((lines as usize) / 2usize).wrapping_mul(size_of::<f32>())) as *mut f32;
        (*d).twi[k as usize] =
            malloc(((lines as usize) / 2usize).wrapping_mul(size_of::<f32>())) as *mut f32;
        if (((*d).slope[k as usize]).is_null() || ((*d).twr[k as usize]).is_null())
            || ((*d).twi[k as usize]).is_null()
        {
            return false;
        }
        for i in 0..half {
            let s: f64 =
                (((((i as f64) + 0.5f64) / (half as f64)) * std::f64::consts::PI) / 2f64).sin();
            (*(*d).slope[k as usize].wrapping_offset(i as isize)) =
                (((std::f64::consts::PI / 2f64) * s) * s).sin() as f32;
        }
        {
            let mut j: i32 = 0;
            while j < (lines / 2) {
                let angle: f64 =
                    (std::f64::consts::PI * (((8 * j) + 1) as f64)) / (8f64 * (lines as f64));
                (*(*d).twr[k as usize].wrapping_offset(j as isize)) = (angle).cos() as f32;
                (*(*d).twi[k as usize].wrapping_offset(j as isize)) = (-(angle).sin()) as f32;
                j += 1;
            }
        }
    }
    (*d).fft_bits = ilog(maxhalf as u32) - 1;
    {
        let mut k: i32 = 0;
        while k < (maxhalf / 2) {
            (*(*d).fft_cos.wrapping_offset(k as isize)) =
                (((2f64 * std::f64::consts::PI) * (k as f64)) / (maxhalf as f64)).cos() as f32;
            (*(*d).fft_sin.wrapping_offset(k as isize)) =
                (((2f64 * std::f64::consts::PI) * (k as f64)) / (maxhalf as f64)).sin() as f32;
            k += 1;
        }
    }
    for i in 0..maxhalf {
        let mut r: i32 = 0;
        {
            let mut bit: i32 = 0;
            while bit < (*d).fft_bits {
                if (i & (1 << bit)) != 0 {
                    r |= (maxhalf >> 1) >> bit;
                }
                bit += 1;
            }
        }
        (*(*d).fft_order.wrapping_offset(i as isize)) = r as u16;
    }
    true
}

unsafe fn read_identification(d: *mut ahvorbis_decoder, b: *mut bits) -> bool {
    let version: u32 = get(b, 32);
    (*d).channels = get(b, 8) as i32;
    let rate: u32 = get(b, 32);
    let max_rate: i32 = get(b, 32) as i32;
    let nominal: i32 = get(b, 32) as i32;
    let min_rate: i32 = get(b, 32) as i32;
    let e0: i32 = get(b, 4) as i32;
    let e1: i32 = get(b, 4) as i32;
    let framing: bool = get1(b) != 0;
    if ((((((((*b).end || (version != 0u32)) || (!framing)) || ((*d).channels < 1))
        || (rate < 1u32))
        || (rate > 2147483647u32))
        || (e0 < 6))
        || (e1 > 13))
        || (e0 > e1)
    {
        return fail(d, c"damaged Vorbis header".as_ptr());
    }
    if (*d).channels > 8 {
        return fail(
            d,
            c"Vorbis with more than 8 channels is not supported".as_ptr(),
        );
    }
    (*d).bs[0] = 1 << e0;
    (*d).bs[1] = 1 << e1;
    (*d).format.sample_rate = rate as i32;
    (*d).format.channels = (*d).channels;
    (*d).format.channel_mask = channel_mask[((*d).channels - 1) as usize];
    (*d).format.block_short = (*d).bs[0];
    (*d).format.block_long = (*d).bs[1];
    (*d).format.bitrate = if nominal > 0 {
        nominal
    } else {
        if (max_rate > 0) && (min_rate > 0) {
            (((max_rate as i64) + (min_rate as i64)) / 2i64) as i32
        } else {
            0
        }
    };
    if !set_up_transform(d) {
        return fail(d, c"out of memory".as_ptr());
    }
    true
}

unsafe fn read_setup(d: *mut ahvorbis_decoder, b: *mut bits) -> bool {
    let mut count: i32 = (get(b, 8) as i32) + 1;
    (*d).books = calloc(count as usize, size_of::<book>()) as *mut book;
    if ((*d).books).is_null() {
        return fail(d, c"out of memory".as_ptr());
    }
    for i in 0..count {
        (*d).book_count = i + 1;
        if !read_book(d, b, (&raw mut (*(*d).books.wrapping_offset(i as isize)))) {
            return false;
        }
    }
    count = (get(b, 6) as i32) + 1;
    for _ in 0..count {
        if get(b, 16) != 0u32 {
            return fail(d, c"damaged Vorbis setup header".as_ptr());
        }
    }
    count = (get(b, 6) as i32) + 1;
    (*d).floors = calloc(count as usize, size_of::<floor_setup>()) as *mut floor_setup;
    if ((*d).floors).is_null() {
        return fail(d, c"out of memory".as_ptr());
    }
    for i in 0..count {
        (*d).floor_count = i + 1;
        if !read_floor(d, b, (&raw mut (*(*d).floors.wrapping_offset(i as isize)))) {
            return false;
        }
    }
    count = (get(b, 6) as i32) + 1;
    (*d).residues = calloc(count as usize, size_of::<residue_setup>()) as *mut residue_setup;
    if ((*d).residues).is_null() {
        return fail(d, c"out of memory".as_ptr());
    }
    (*d).residue_count = count;
    for i in 0..count {
        if !read_residue(
            d,
            b,
            (&raw mut (*(*d).residues.wrapping_offset(i as isize))),
        ) {
            return false;
        }
    }
    count = (get(b, 6) as i32) + 1;
    (*d).mappings = calloc(count as usize, size_of::<mapping_setup>()) as *mut mapping_setup;
    if ((*d).mappings).is_null() {
        return fail(d, c"out of memory".as_ptr());
    }
    (*d).mapping_count = count;
    for i in 0..count {
        if !read_mapping(
            d,
            b,
            (&raw mut (*(*d).mappings.wrapping_offset(i as isize))),
        ) {
            return false;
        }
    }
    (*d).mode_count = (get(b, 6) as i32) + 1;
    {
        let mut i: i32 = 0;
        while i < (*d).mode_count {
            let m: *mut mode_setup = (&raw mut (*d).modes[i as usize]);
            (*m).blockflag = get1(b);
            let window: u32 = get(b, 16);
            let transform: u32 = get(b, 16);
            (*m).mapping = get(b, 8) as i32;
            if ((window != 0) || (transform != 0)) || ((*m).mapping >= (*d).mapping_count) {
                return fail(d, c"damaged Vorbis setup header".as_ptr());
            }
            i += 1;
        }
    }
    if (get1(b) == 0) || (*b).end {
        return fail(d, c"damaged Vorbis setup header".as_ptr());
    }
    true
}

#[no_mangle]
pub unsafe extern "C" fn ahvorbis_decoder_header(
    d: *mut ahvorbis_decoder,
    packet: *const u8,
    len: usize,
    format: *mut ahvorbis_format,
) -> bool {
    static types: [u8; 3] = [1u8, 3u8, 5u8];
    if !((*d).error).is_null() {
        return false;
    }
    if (*d).stage >= 3 {
        return fail(d, c"a fourth Vorbis header".as_ptr());
    }
    if ((len < 7usize) || (((*packet) as i32) != (types[(*d).stage as usize] as i32)))
        || (memcmp(
            packet.wrapping_add(1) as *const c_void,
            c"vorbis".as_ptr() as *const c_void,
            6usize,
        ) != 0)
    {
        return fail(
            d,
            if (*d).stage != 0 {
                c"a Vorbis header is missing".as_ptr()
            } else {
                c"not a Vorbis stream".as_ptr()
            },
        );
    }
    let mut b: bits = bits {
        p: packet.wrapping_add(7),
        len: len.wrapping_sub(7usize),
        pos: 0usize,
        end: false,
    };
    let ok: bool = (if (*d).stage == 0 {
        read_identification(d, (&raw mut b)) as i32
    } else {
        if (*d).stage == 1 {
            1
        } else {
            read_setup(d, (&raw mut b)) as i32
        }
    }) != 0;
    if !ok {
        return false;
    }
    (*d).stage += 1;
    if !format.is_null() {
        (*format) = (*d).format;
    }
    true
}

/* ---- floors: decode ----------------------------------------------------------- */
#[no_mangle]
pub static ahvorbis_inverse_db: [f32; 256] = [
    1.064_986_3E-7_f32,
    1.1341951E-7f32,
    1.207_901_5E-7_f32,
    1.286_397_8E-7_f32,
    1.369_995E-7_f32,
    1.459_025E-7_f32,
    1.553_840_9E-7_f32,
    1.654_818_1E-7_f32,
    1.762_357_4E-7_f32,
    1.876_885_6E-7_f32,
    1.998_856E-7_f32,
    2.128_753E-7_f32,
    2.267_091_3E-7_f32,
    2.414_419_7E-7_f32,
    2.571_322_3E-7_f32,
    2.738_421_2E-7_f32,
    2.916_379_2E-7_f32,
    3.105_902_2E-7_f32,
    3.307741E-7f32,
    3.522_696_7E-7_f32,
    3.751_621_3E-7_f32,
    3.995_423E-7_f32,
    4.255_068E-7_f32,
    4.531_586_3E-7_f32,
    4.826_074_5E-7_f32,
    5.139_7E-7_f32,
    5.473_706_3E-7_f32,
    5.829_419E-7_f32,
    6.208_247E-7_f32,
    6.611_694E-7_f32,
    7.041_359E-7_f32,
    7.498_946_4E-7_f32,
    7.986_27E-7_f32,
    8.505_263E-7_f32,
    9.057_983E-7_f32,
    9.646_621E-7_f32,
    1.027_351_3E-6_f32,
    1.0941144E-6f32,
    1.165_216_1E-6_f32,
    1.240_938_4E-6_f32,
    1.321_581_6E-6_f32,
    1.407_465_4E-6_f32,
    1.498_930_5E-6_f32,
    1.596_339_4E-6_f32,
    1.700_078_5E-6_f32,
    1.810_559_2E-6_f32,
    1.928_219_5E-6_f32,
    2.053_526E-6_f32,
    2.186_975_7E-6_f32,
    2.3290977E-6f32,
    2.480_455_8E-6_f32,
    2.641_649_6E-6_f32,
    2.813_319E-6_f32,
    2.9961443E-6f32,
    3.190_850_5E-6_f32,
    3.398_21E-6_f32,
    3.619_045E-6_f32,
    3.854_230_7E-6_f32,
    4.104_700_6E-6_f32,
    4.371_447E-6_f32,
    4.6555283E-6f32,
    4.958_071E-6_f32,
    5.280_274E-6_f32,
    5.623_416E-6_f32,
    5.988_857E-6_f32,
    6.378_046_7E-6_f32,
    6.792_528_4E-6_f32,
    7.233_945_3E-6_f32,
    7.704_048E-6_f32,
    8.204_7E-6_f32,
    8.737_888E-6_f32,
    9.305_725E-6_f32,
    9.910_464E-6_f32,
    1.055_450_1E-5_f32,
    1.124_039_2E-5_f32,
    1.197_085_6E-5_f32,
    1.274_878_9E-5_f32,
    1.3577278E-5f32,
    1.445_960_6E-5_f32,
    1.539_927_1E-5_f32,
    1.640_000_5E-5_f32,
    1.746_576_9E-5_f32,
    1.860_079_3E-5_f32,
    1.980_957_7E-5_f32,
    2.109_691_4E-5_f32,
    2.246_791_2E-5_f32,
    2.392_800_2E-5_f32,
    2.548_297_7E-5_f32,
    2.713_900_5E-5_f32,
    2.890_265E-5_f32,
    3.078_091E-5_f32,
    3.278_122_7E-5_f32,
    3.491_153_3E-5_f32,
    3.718_028E-5_f32,
    3.959_646_7E-5_f32,
    4.216_966_8E-5_f32,
    4.491_009E-5_f32,
    4.7828602E-5f32,
    5.093_677_5E-5_f32,
    5.424_693E-5_f32,
    5.777_220_2E-5_f32,
    6.152_657E-5_f32,
    6.552_491E-5_f32,
    6.978_308_4E-5_f32,
    7.431_798_4E-5_f32,
    7.914_758E-5_f32,
    8.429_104E-5_f32,
    8.976_875E-5_f32,
    9.560_242E-5_f32,
    1.018_152_1E-4_f32,
    1.084_317_4E-4_f32,
    1.154_782_4E-4_f32,
    1.229_826_7E-4_f32,
    1.309_747_7E-4_f32,
    1.394_862_5E-4_f32,
    1.485_508_5E-4_f32,
    1.582_045_4E-4_f32,
    1.684_855_5E-4_f32,
    1.7943469E-4f32,
    1.910_953_6E-4_f32,
    2.035_138_2E-4_f32,
    2.167_393E-4_f32,
    2.308_242_3E-4_f32,
    2.458_244_9E-4_f32,
    2.617_995_5E-4_f32,
    2.788_127_5E-4_f32,
    2.969_315_7E-4_f32,
    3.162_278_7E-4_f32,
    3.367_781_5E-4_f32,
    3.586_638_8E-4_f32,
    3.819_718_8E-4_f32,
    4.0679457E-4f32,
    4.332_303_7E-4_f32,
    4.613_841E-4_f32,
    4.913_675E-4_f32,
    5.2329927E-4f32,
    5.573_062E-4_f32,
    5.935_231E-4_f32,
    6.320_936E-4_f32,
    6.731_706E-4_f32,
    7.169_17E-4_f32,
    7.635_063E-4_f32,
    8.131_232_5E-4_f32,
    8.659_645_7E-4_f32,
    9.222_398_5E-4_f32,
    9.821_722E-4_f32,
    0.001_045_999_2_f32,
    0.001_113_974_3_f32,
    0.001_186_366_5_f32,
    0.001_263_463_3_f32,
    0.0013455702f32,
    0.001_433_012_9_f32,
    0.001_526_138_2_f32,
    0.001_625_315_3_f32,
    0.001_730_937_4_f32,
    0.001_843_423_5_f32,
    0.001_963_219_6_f32,
    0.002_090_800_6_f32,
    0.0022266726f32,
    0.002_371_374_3_f32,
    0.002_525_479_5_f32,
    0.002_689_599_3_f32,
    0.002_864_384_8_f32,
    0.0030505287f32,
    0.003_248_769_f32,
    0.003_459_892_5_f32,
    0.003_684_735_9_f32,
    0.003_924_190_5_f32,
    0.004_179_206_7_f32,
    0.004_450_795_f32,
    0.004_740_033_f32,
    0.005_048_067_f32,
    0.0053761187f32,
    0.005725489f32,
    0.006_097_563_5_f32,
    0.006_493_817_5_f32,
    0.006_915_822_6_f32,
    0.007_365_251_4_f32,
    0.007_843_887_f32,
    0.008_353_627_f32,
    0.008_896_492_f32,
    0.009_474_637_f32,
    0.010090352f32,
    0.010_746_08_f32,
    0.011_444_421_f32,
    0.012188144f32,
    0.012_980_198_f32,
    0.013_823_725_f32,
    0.014_722_068_f32,
    0.015_678_791_f32,
    0.016_697_686_f32,
    0.017_782_796_f32,
    0.018_938_422_f32,
    0.020_169_148_f32,
    0.021_479_854_f32,
    0.022_875_736_f32,
    0.024_362_33_f32,
    0.025_945_531_f32,
    0.027_631_618_f32,
    0.029_427_277_f32,
    0.031_339_627_f32,
    0.033_376_25_f32,
    0.035_545_226_f32,
    0.037_855_156_f32,
    0.040_315_2_f32,
    0.042_935_107_f32,
    0.045_725_275_f32,
    0.048_696_756_f32,
    0.051_861_35_f32,
    0.055_231_59_f32,
    0.058_820_85_f32,
    0.062_643_364_f32,
    0.066_714_28_f32,
    0.071_049_75_f32,
    0.075666964f32,
    0.080_584_23_f32,
    0.085_821_05_f32,
    0.091_398_18_f32,
    0.097_337_745_f32,
    0.103_663_3_f32,
    0.110_399_93_f32,
    0.117_574_34_f32,
    0.125_214_98_f32,
    0.133_352_15_f32,
    0.142_018_12_f32,
    0.151_247_26_f32,
    0.161_076_17_f32,
    0.171_543_8_f32,
    0.182_691_68_f32,
    0.194_564_01_f32,
    0.207_207_87_f32,
    0.220_673_43_f32,
    0.235_014_02_f32,
    0.250_286_55_f32,
    0.266_551_58_f32,
    0.283_873_62_f32,
    0.302_321_3_f32,
    0.32196787f32,
    0.342_891_13_f32,
    0.365_174_14_f32,
    0.388_905_2_f32,
    0.414_178_46_f32,
    0.44109413f32,
    0.469_758_9_f32,
    0.50028646f32,
    0.532_797_93_f32,
    0.567_422_1_f32,
    0.604_296_4_f32,
    0.643_566_97_f32,
    0.685_389_6_f32,
    0.729_930_04_f32,
    0.777_365_f32,
    0.827_882_6_f32,
    0.881_683_05_f32,
    0.938_979_8_f32,
    1f32,
];
unsafe fn db_value(y: i32) -> f32 {
    ahvorbis_inverse_db[y.clamp(0, 255) as usize]
}

unsafe fn render_line(x0: i32, y0: i32, x1: i32, y1: i32, v: *mut f32, n: i32) {
    let dy: i32 = y1 - y0;
    let adx: i32 = x1 - x0;
    let mut ady: i32 = (dy).abs();
    let base: i32 = dy / adx;
    let sy: i32 = if dy < 0 { base - 1 } else { base + 1 };
    let mut y: i32 = y0;
    let mut err: i32 = 0;
    ady -= (base).abs() * adx;
    if x0 < n {
        (*v.wrapping_offset(x0 as isize)) = db_value(y);
    }
    {
        let mut x: i32 = x0 + 1;
        while (x < x1) && (x < n) {
            err += ady;
            if err >= adx {
                err -= adx;
                y += sy;
            } else {
                y += base;
            }
            (*v.wrapping_offset(x as isize)) = db_value(y);
            x += 1;
        }
    }
}

unsafe fn render_point(x0: i32, y0: i32, x1: i32, y1: i32, x: i32) -> i32 {
    /* Wide: damaged heights can be large. */
    let dy: i64 = (y1 as i64) - (y0 as i64);
    let off: i64 = ((if dy < 0i64 { -dy } else { dy }) * ((x - x0) as i64)) / ((x1 - x0) as i64);
    (if dy < 0i64 {
        (y0 as i64) - off
    } else {
        (y0 as i64) + off
    }) as i32
}

/* Decodes a type 1 floor into its curve. False when the channel is unused
in this packet. */
unsafe fn floor1_decode(
    d: *const ahvorbis_decoder,
    f: *const floor_setup,
    b: *mut bits,
    out: *mut f32,
    n: i32,
) -> bool {
    static ranges: [i32; 4] = [256, 128, 86, 64];
    if get1(b) == 0 {
        return false;
    }
    let range: i32 = ranges[((*f).mult - 1) as usize];
    let ybits: i32 = ilog((range as u32).wrapping_sub(1u32));
    let mut y: [i32; 65] = [0; 65];
    y[0] = get(b, ybits) as i32;
    y[1] = get(b, ybits) as i32;
    let mut offset: i32 = 2;
    {
        let mut p: i32 = 0;
        while p < (*f).partitions {
            let c: i32 = (*f).pclass[p as usize] as i32;
            let cbits: i32 = (*f).csub[c as usize] as i32;
            let csub: i32 = (1 << cbits) - 1;
            let mut cval: i32 = 0;
            if cbits != 0 {
                cval = decode(
                    (&raw mut (*(*d)
                        .books
                        .wrapping_offset((*f).cmaster[c as usize] as isize)))
                        as *const book,
                    b,
                );
                if cval < 0 {
                    return false;
                }
            }
            {
                let mut j: i32 = 0;
                while j < ((*f).cdim[c as usize] as i32) {
                    let k: i32 = (*f).subbooks[c as usize][(cval & csub) as usize] as i32;
                    cval >>= cbits;
                    y[(offset + j) as usize] = 0;
                    if k >= 0 {
                        y[(offset + j) as usize] = decode(
                            (&raw mut (*(*d).books.wrapping_offset(k as isize))) as *const book,
                            b,
                        );
                        if y[(offset + j) as usize] < 0 {
                            return false;
                        }
                    }
                    j += 1;
                }
            }
            offset += (*f).cdim[c as usize] as i32;
            p += 1;
        }
    }
    if (*b).end {
        return false;
    }

    /* Step 1: the values are differences from the line through the points
    before; turn them into heights. */
    let mut fy: [i32; 65] = [0; 65];
    let mut step2: [bool; 65] = [false; 65];
    fy[0] = y[0];
    fy[1] = y[1];
    step2[0] = {
        let slot = &raw mut step2[1];
        *slot = true;
        *slot
    };
    {
        let mut i: i32 = 2;
        while i < (*f).values {
            let lo: i32 = (*f).low[i as usize] as i32;
            let hi: i32 = (*f).high[i as usize] as i32;
            let predicted: i32 = render_point(
                (*f).x[lo as usize] as i32,
                fy[lo as usize],
                (*f).x[hi as usize] as i32,
                fy[hi as usize],
                (*f).x[i as usize] as i32,
            );
            let val: i32 = y[i as usize];
            let highroom: i32 = range - predicted;
            let lowroom: i32 = predicted;
            let room: i32 = (if highroom < lowroom {
                highroom
            } else {
                lowroom
            }) * 2;
            if val != 0 {
                step2[lo as usize] = {
                    let slot = &raw mut step2[hi as usize];
                    *slot = {
                        let slot = &raw mut step2[i as usize];
                        *slot = true;
                        *slot
                    };
                    *slot
                };
                if val >= room {
                    fy[i as usize] = if highroom > lowroom {
                        (val - lowroom) + predicted
                    } else {
                        ((predicted - val) + highroom) - 1
                    };
                } else {
                    fy[i as usize] = if (val & 1) != 0 {
                        predicted - ((val + 1) / 2)
                    } else {
                        predicted + (val / 2)
                    };
                }
            } else {
                step2[i as usize] = false;
                fy[i as usize] = predicted;
            }
            i += 1;
        }
    }
    {
        let mut i: i32 = 0;
        while i < (*f).values {
            fy[i as usize] = if fy[i as usize] < 0 {
                0
            } else {
                if fy[i as usize] >= range {
                    range - 1
                } else {
                    fy[i as usize]
                }
            };
            i += 1;
        }
    }

    /* Step 2: lines between the points that count, in order of place. */
    let mut px: [i32; 65] = [0; 65];
    let mut py: [i32; 65] = [0; 65];
    let mut count: i32 = 0;
    {
        let mut i: i32 = 0;
        while i < (*f).values {
            let k: i32 = (*f).sorted[i as usize] as i32;
            if step2[k as usize] {
                px[count as usize] = (*f).x[k as usize] as i32;
                py[({
                    let slot = &raw mut count;
                    let prev = *slot;
                    *slot = prev + 1;
                    prev
                }) as usize] = fy[k as usize] * (*f).mult;
            }
            i += 1;
        }
    }
    ahvorbis_floor1_lines(
        ((&raw mut px) as *mut i32) as *const i32,
        ((&raw mut py) as *mut i32) as *const i32,
        count,
        out,
        n,
    );
    true
}

#[no_mangle]
pub unsafe extern "C" fn ahvorbis_floor1_lines(
    x: *const i32,
    y: *const i32,
    count: i32,
    out: *mut f32,
    n: i32,
) {
    for i in 1..count {
        render_line(
            *x.wrapping_offset((i - 1) as isize),
            *y.wrapping_offset((i - 1) as isize),
            *x.wrapping_offset(i as isize),
            *y.wrapping_offset(i as isize),
            out,
            n,
        );
    }
    if (*x.wrapping_offset((count - 1) as isize)) < n {
        render_line(
            *x.wrapping_offset((count - 1) as isize),
            *y.wrapping_offset((count - 1) as isize),
            n,
            *y.wrapping_offset((count - 1) as isize),
            out,
            n,
        );
    }
}

/* Decodes a type 0 floor into its curve: the response of an LSP filter,
on a bark scale. 1 when the channel is used in this packet, 0 when not,
-1 when the packet names a book the floor does not have: the
specification calls the packet undecodable. */
unsafe fn floor0_decode(
    d: *const ahvorbis_decoder,
    f: *const floor_setup,
    b: *mut bits,
    blk: i32,
    out: *mut f32,
    n: i32,
) -> i32 {
    let amp: u32 = get(b, (*f).amp_bits);
    if (*b).end || (amp == 0) {
        return 0;
    }
    let which: i32 = get(b, ilog((*f).nbooks as u32)) as i32;
    if (*b).end {
        return 0;
    }
    if which >= (*f).nbooks {
        return -1;
    }
    let k: *const book = (&raw mut (*(*d)
        .books
        .wrapping_offset((*f).booklist[which as usize] as isize)))
        as *const book;
    if ((*k).values).is_null() {
        return 0;
    }
    let mut coef: [f64; 256] = [0.0; 256];
    let mut count: i32 = 0;
    let mut last: f32 = 0f32;
    while count < (*f).order {
        let e: i32 = decode(k, b);
        if e < 0 {
            return 0;
        }
        let v: *const f32 = (*k)
            .values
            .wrapping_add((e as usize).wrapping_mul((*k).dims as usize))
            as *const f32;
        {
            let mut j: i32 = 0;
            while (j < (*k).dims) && ((count + j) < (*f).order) {
                coef[(count + j) as usize] =
                    (((*v.wrapping_offset(j as isize)) + last) as f64).cos();
                j += 1;
            }
        }
        last += *v.wrapping_offset(((*k).dims - 1) as isize);
        count += (*k).dims;
    }
    let map: *const i32 = (*f).map[blk as usize] as *const i32;
    let top: f64 =
        ((amp as f64) * ((*f).amp_offset as f64)) / ((1f64 * 2.0f64.powi((*f).amp_bits)) - 1f64);
    let mut i: i32 = 0;
    while i < n {
        let w: f64 = ((std::f64::consts::PI * ((*map.wrapping_offset(i as isize)) as f64))
            / ((*f).bark_size as f64))
            .cos();
        let mut p: f64 = 0.0;
        let mut q: f64 = 0.0;
        if ((*f).order & 1) != 0 {
            p = 1f64 - (w * w);
            q = 0.25f64;
        } else {
            p = (1f64 - w) / 2f64;
            q = (1f64 + w) / 2f64;
        }
        {
            let mut j: i32 = 0;
            while ((2 * j) + 1) < (*f).order {
                p *= (4f64 * (coef[((2 * j) + 1) as usize] - w))
                    * (coef[((2 * j) + 1) as usize] - w);
                j += 1;
            }
        }
        {
            let mut j: i32 = 0;
            while (2 * j) < (*f).order {
                q *= (4f64 * (coef[(2 * j) as usize] - w)) * (coef[(2 * j) as usize] - w);
                j += 1;
            }
        }
        let value: f32 = if (p + q) > 0f64 {
            (0.11512925f64 * ((top / (p + q).sqrt()) - ((*f).amp_offset as f64))).exp() as f32
        } else {
            0f32
        };
        let here: i32 = *map.wrapping_offset(i as isize);
        loop {
            (*out.wrapping_offset(
                ({
                    let slot = &raw mut i;
                    let prev = *slot;
                    *slot = prev + 1;
                    prev
                }) as isize,
            )) = value;
            if !((i < n) && ((*map.wrapping_offset(i as isize)) == here)) {
                break;
            }
        }
    }
    1
}

/* ---- residues ------------------------------------------------------------------ */

/* Adds one partition's vectors from book k into v[0 .. psize). False at the
end of the packet. */
unsafe fn vq_partition(
    k: *const book,
    b: *mut bits,
    v: *mut f32,
    psize: usize,
    kind_: i32,
) -> bool {
    let dims: usize = (*k).dims as usize;
    if kind_ == 0 {
        let step: usize = psize / dims;
        for i in 0usize..step {
            let e: i32 = decode(k, b);
            if e < 0 {
                return false;
            }
            let val: *const f32 =
                (*k).values.wrapping_add((e as usize).wrapping_mul(dims)) as *const f32;
            for j in 0usize..dims {
                (*v.wrapping_add(i.wrapping_add(j.wrapping_mul(step)))) += *val.wrapping_add(j);
            }
        }
    } else {
        {
            let mut i: usize = 0usize;
            while i < psize {
                let e: i32 = decode(k, b);
                if e < 0 {
                    return false;
                }
                let val: *const f32 =
                    (*k).values.wrapping_add((e as usize).wrapping_mul(dims)) as *const f32;
                {
                    let mut j: usize = 0usize;
                    while (j < dims) && (i < psize) {
                        (*v.wrapping_add({
                            let slot = &raw mut i;
                            let prev = *slot;
                            *slot = prev.wrapping_add(1);
                            prev
                        })) += *val.wrapping_add(j);
                        j = j.wrapping_add(1);
                    }
                }
            }
        }
    }
    true
}

/* The passes over `count` vectors of `size` values: classes first, then
each partition with the book its class names for the pass. An end of
the packet stops it, keeping what was decoded. */
unsafe fn residue_passes(
    d: *mut ahvorbis_decoder,
    r: *const residue_setup,
    b: *mut bits,
    v: *mut *mut f32,
    skip: *const bool,
    count: i32,
    size: usize,
    kind_: i32,
) {
    let begin: usize = if ((*r).begin as usize) < size {
        (*r).begin as usize
    } else {
        size
    };
    let end: usize = if ((*r).end as usize) < size {
        (*r).end as usize
    } else {
        size
    };
    if end <= begin {
        return;
    }
    let parts: usize = end.wrapping_sub(begin) / ((*r).psize as usize);
    if parts == 0 {
        return;
    }
    let cb: *const book =
        (&raw mut (*(*d).books.wrapping_offset((*r).classbook as isize))) as *const book;
    let per_word: i32 = (*cb).dims;
    let cls: *mut u8 = (*d).classes;
    for pass in 0..8 {
        let mut p: usize = 0usize;
        while p < parts {
            if pass == 0 {
                for j in 0..count {
                    if *skip.wrapping_offset(j as isize) {
                        continue;
                    }
                    let mut t: i32 = decode(cb, b);
                    if t < 0 {
                        return;
                    }
                    {
                        let mut i: i32 = per_word - 1;
                        while i >= 0 {
                            if p.wrapping_add(i as usize) < parts {
                                (*cls.wrapping_add(
                                    (j as usize)
                                        .wrapping_mul(parts)
                                        .wrapping_add(p)
                                        .wrapping_add(i as usize),
                                )) = (t % (*r).classes) as u8;
                            }
                            t /= (*r).classes;
                            i -= 1;
                        }
                    }
                }
            }
            {
                let mut i: i32 = 0;
                while (i < per_word) && (p < parts) {
                    for j in 0..count {
                        if *skip.wrapping_offset(j as isize) {
                            continue;
                        }
                        let k: i32 = (*r).books[(*cls
                            .wrapping_add((j as usize).wrapping_mul(parts).wrapping_add(p)))
                            as usize][pass as usize] as i32;
                        if k < 0 {
                            continue;
                        }
                        if !vq_partition(
                            (&raw mut (*(*d).books.wrapping_offset(k as isize))) as *const book,
                            b,
                            (*v.wrapping_offset(j as isize))
                                .wrapping_add(begin)
                                .wrapping_add(p.wrapping_mul((*r).psize as usize)),
                            (*r).psize as usize,
                            kind_,
                        ) {
                            return;
                        }
                    }
                    ({
                        i += 1;
                        {
                            let slot = &raw mut p;
                            let prev = *slot;
                            *slot = prev.wrapping_add(1);
                            prev
                        }
                    });
                }
            }
        }
    }
}

unsafe fn residue_decode(
    d: *mut ahvorbis_decoder,
    r: *const residue_setup,
    b: *mut bits,
    ids: *const i32,
    skip: *const bool,
    count: i32,
    half: i32,
) {
    for i in 0..count {
        memset(
            (*d).spec[(*ids.wrapping_offset(i as isize)) as usize] as *mut c_void,
            0,
            (half as usize).wrapping_mul(size_of::<f32>()),
        );
    }
    if (*r).kind_ == 2 {
        /* All the vectors as one, interleaved; decoded unless all are to be
        left out. */
        let mut any: bool = false;
        for i in 0..count {
            any = ((any as i32) | ((!(*skip.wrapping_offset(i as isize))) as i32)) != 0;
        }
        if !any {
            return;
        }
        let size: usize = (half as usize).wrapping_mul(count as usize);
        memset(
            (*d).flat as *mut c_void,
            0,
            size.wrapping_mul(size_of::<f32>()),
        );
        let mut one: [*mut f32; 1] = [(*d).flat];
        let mut none: [bool; 1] = [false];
        residue_passes(
            d,
            r,
            b,
            (&raw mut one) as *mut *mut f32,
            ((&raw mut none) as *mut bool) as *const bool,
            1,
            size,
            1,
        );
        {
            let mut i: usize = 0usize;
            while i < (half as usize) {
                for j in 0..count {
                    (*(*d).spec[(*ids.wrapping_offset(j as isize)) as usize].wrapping_add(i)) =
                        *(*d)
                            .flat
                            .wrapping_add(i.wrapping_mul(count as usize).wrapping_add(j as usize));
                }
                i = i.wrapping_add(1);
            }
        }
        return;
    }
    let mut v: [*mut f32; 8] = [std::ptr::null_mut(); 8];
    for i in 0..count {
        v[i as usize] = (*d).spec[(*ids.wrapping_offset(i as isize)) as usize];
    }
    residue_passes(
        d,
        r,
        b,
        (&raw mut v) as *mut *mut f32,
        skip,
        count,
        half as usize,
        (*r).kind_,
    );
}

/* ---- the transform ------------------------------------------------------------- */

/* out[n] = sum of X[k] cos(pi/M (n + 1/2 + M/2)(k + 1/2)) over the M = N/2
lines, for n = 0 .. N-1.

The N outputs are a type IV cosine transform of the lines, unfolded. That
transform comes from one complex FFT of M/2 points: pair the lines up as
X[2j] + i X[M-1-2j], turn each by exp(-i pi (8j + 1) / 8M), transform,
turn again, and the real and imaginary parts are its outputs. */
unsafe fn imdct(d: *const ahvorbis_decoder, blk: i32, X: *const f32, out: *mut f32) {
    let M: i32 = (*d).bs[blk as usize] / 2;
    let half: i32 = M / 2;
    let shift: i32 = (*d).fft_bits - (ilog(half as u32) - 1);
    let maxhalf: i32 = (*d).bs[1] / 4;
    let wr: *const f32 = (*d).twr[blk as usize] as *const f32;
    let wi: *const f32 = (*d).twi[blk as usize] as *const f32;
    let re: *mut f32 = (*d).re;
    let im: *mut f32 = (*d).im;
    let u: *mut f32 = (*d).u;
    for j in 0..half {
        let a: f32 = *X.wrapping_offset((2 * j) as isize);
        let b: f32 = *X.wrapping_offset(((M - 1) - (2 * j)) as isize);
        let k: i32 = ((*(*d).fft_order.wrapping_offset(j as isize)) as i32) >> shift;
        (*re.wrapping_offset(k as isize)) =
            (a * (*wr.wrapping_offset(j as isize))) - (b * (*wi.wrapping_offset(j as isize)));
        (*im.wrapping_offset(k as isize)) =
            (a * (*wi.wrapping_offset(j as isize))) + (b * (*wr.wrapping_offset(j as isize)));
    }
    {
        let mut len: i32 = 2;
        while len <= half {
            let h: i32 = len / 2;
            let step: i32 = maxhalf / len;
            {
                let mut i: i32 = 0;
                while i < half {
                    for k in 0..h {
                        let c: f32 = *(*d).fft_cos.wrapping_offset((k * step) as isize);
                        let s: f32 = -(*(*d).fft_sin.wrapping_offset((k * step) as isize));
                        let tr: f32 = ((*re.wrapping_offset(((i + k) + h) as isize)) * c)
                            - ((*im.wrapping_offset(((i + k) + h) as isize)) * s);
                        let ti: f32 = ((*re.wrapping_offset(((i + k) + h) as isize)) * s)
                            + ((*im.wrapping_offset(((i + k) + h) as isize)) * c);
                        (*re.wrapping_offset(((i + k) + h) as isize)) =
                            (*re.wrapping_offset((i + k) as isize)) - tr;
                        (*im.wrapping_offset(((i + k) + h) as isize)) =
                            (*im.wrapping_offset((i + k) as isize)) - ti;
                        (*re.wrapping_offset((i + k) as isize)) += tr;
                        (*im.wrapping_offset((i + k) as isize)) += ti;
                    }
                    i += len;
                }
            }
            len <<= 1;
        }
    }
    for n in 0..half {
        (*u.wrapping_offset((2 * n) as isize)) = ((*re.wrapping_offset(n as isize))
            * (*wr.wrapping_offset(n as isize)))
            - ((*im.wrapping_offset(n as isize)) * (*wi.wrapping_offset(n as isize)));
        (*u.wrapping_offset(((M - 1) - (2 * n)) as isize)) = -(((*re.wrapping_offset(n as isize))
            * (*wi.wrapping_offset(n as isize)))
            + ((*im.wrapping_offset(n as isize)) * (*wr.wrapping_offset(n as isize))));
    }
    for n in 0..half {
        (*out.wrapping_offset(n as isize)) = *u.wrapping_offset((n + half) as isize);
    }
    {
        let mut n: i32 = half;
        while n < (3 * half) {
            (*out.wrapping_offset(n as isize)) =
                -(*u.wrapping_offset((((3 * half) - 1) - n) as isize));
            n += 1;
        }
    }
    {
        let mut n: i32 = 3 * half;
        while n < (4 * half) {
            (*out.wrapping_offset(n as isize)) = -(*u.wrapping_offset((n - (3 * half)) as isize));
            n += 1;
        }
    }
}

/* Multiplies a block by its window: zero, the rising slope, one, the
falling slope, zero. A long block next to a short one takes the short
slope on that side. */
unsafe fn apply_window(
    d: *const ahvorbis_decoder,
    blk: i32,
    prev_long: bool,
    next_long: bool,
    t: *mut f32,
) {
    let n: i32 = (*d).bs[blk as usize];
    let short_n: i32 = (*d).bs[0];
    let mut left_start: i32 = 0;
    let mut left_n: i32 = n / 2;
    let mut right_start: i32 = n / 2;
    let mut right_n: i32 = n / 2;
    let mut left: *const f32 = (*d).slope[blk as usize] as *const f32;
    let mut right: *const f32 = (*d).slope[blk as usize] as *const f32;
    if (blk != 0) && (!prev_long) {
        left_start = (n / 4) - (short_n / 4);
        left_n = short_n / 2;
        left = (*d).slope[0] as *const f32;
    }
    if (blk != 0) && (!next_long) {
        right_start = ((n * 3) / 4) - (short_n / 4);
        right_n = short_n / 2;
        right = (*d).slope[0] as *const f32;
    }
    for i in 0..left_start {
        (*t.wrapping_offset(i as isize)) = 0f32;
    }
    for i in 0..left_n {
        (*t.wrapping_offset((left_start + i) as isize)) *= *left.wrapping_offset(i as isize);
    }
    for i in 0..right_n {
        (*t.wrapping_offset((right_start + i) as isize)) *=
            *right.wrapping_offset(((right_n - 1) - i) as isize);
    }
    for i in (right_start + right_n)..n {
        (*t.wrapping_offset(i as isize)) = 0f32;
    }
}

/* ---- sound packets ------------------------------------------------------------- */
#[no_mangle]
pub unsafe extern "C" fn ahvorbis_decode_packet(
    d: *mut ahvorbis_decoder,
    data: *const u8,
    len: usize,
    pcm: *mut f32,
    samples: *mut i32,
) -> bool {
    (*samples) = 0;
    if (*d).stage < 3 {
        return false;
    }
    let mut b: bits = bits {
        p: data,
        len,
        pos: 0usize,
        end: false,
    };
    if (get1(&raw mut b) != 0) || b.end {
        return false;
    }

    /* not a sound packet */
    let m: i32 = get(
        (&raw mut b),
        ilog(((*d).mode_count as u32).wrapping_sub(1u32)),
    ) as i32;
    if b.end || (m >= (*d).mode_count) {
        return false;
    }
    let blk: i32 = (*d).modes[m as usize].blockflag;
    let mut prev_long: bool = true;
    let mut next_long: bool = true;
    if blk != 0 {
        prev_long = get1(&raw mut b) != 0;
        next_long = get1(&raw mut b) != 0;
    }
    if b.end {
        return false;
    }
    let mp: *const mapping_setup = (&raw mut (*(*d)
        .mappings
        .wrapping_offset((*d).modes[m as usize].mapping as isize)))
        as *const mapping_setup;
    let n: i32 = (*d).bs[blk as usize];
    let half: i32 = n / 2;
    let channels: i32 = (*d).channels;

    /* Floors, channel by channel. */
    let mut unused: [bool; 8] = [false; 8];
    let mut no_residue: [bool; 8] = [false; 8];
    for c in 0..channels {
        let f: *const floor_setup = (&raw mut (*(*d)
            .floors
            .wrapping_offset((*mp).sfloor[(*mp).mux[c as usize] as usize] as isize)))
            as *const floor_setup;
        let used: i32 = if (*f).kind_ == 0 {
            floor0_decode(
                d as *const ahvorbis_decoder,
                f,
                (&raw mut b),
                blk,
                (*d).curve[c as usize],
                half,
            )
        } else {
            floor1_decode(
                d as *const ahvorbis_decoder,
                f,
                (&raw mut b),
                (*d).curve[c as usize],
                half,
            ) as i32
        };
        if used < 0 {
            return false;
        }
        unused[c as usize] = {
            let slot = &raw mut no_residue[c as usize];
            *slot = used == 0;
            *slot
        };
    }

    /* A coupled pair needs both residues if either channel is used. */
    {
        let mut i: i32 = 0;
        while i < (*mp).steps {
            if (!no_residue[(*mp).mag[i as usize] as usize])
                || (!no_residue[(*mp).ang[i as usize] as usize])
            {
                no_residue[(*mp).mag[i as usize] as usize] = {
                    let slot = &raw mut no_residue[(*mp).ang[i as usize] as usize];
                    *slot = false;
                    *slot
                };
            }
            i += 1;
        }
    }

    /* Residues, submap by submap. */
    {
        let mut s: i32 = 0;
        while s < (*mp).submaps {
            let mut ids: [i32; 8] = [0; 8];
            let mut count: i32 = 0;
            let mut skip: [bool; 8] = [false; 8];
            for c in 0..channels {
                if ((*mp).mux[c as usize] as i32) == s {
                    ids[count as usize] = c;
                    skip[count as usize] = no_residue[c as usize];
                    count += 1;
                }
            }
            residue_decode(
                d,
                (&raw mut (*(*d)
                    .residues
                    .wrapping_offset((*mp).sres[s as usize] as isize)))
                    as *const residue_setup,
                (&raw mut b),
                ((&raw mut ids) as *mut i32) as *const i32,
                ((&raw mut skip) as *mut bool) as *const bool,
                count,
                half,
            );
            s += 1;
        }
    }

    /* Undo the coupling, last step first. */
    {
        let mut i: i32 = (*mp).steps - 1;
        while i >= 0 {
            let mag: *mut f32 = (*d).spec[(*mp).mag[i as usize] as usize];
            let ang: *mut f32 = (*d).spec[(*mp).ang[i as usize] as usize];
            for j in 0..half {
                let M: f32 = *mag.wrapping_offset(j as isize);
                let A: f32 = *ang.wrapping_offset(j as isize);
                let mut newm: f32 = 0.0;
                let mut newa: f32 = 0.0;
                if M > 0f32 {
                    if A > 0f32 {
                        newm = M;
                        newa = M - A;
                    } else {
                        newa = M;
                        newm = M + A;
                    }
                } else {
                    if A > 0f32 {
                        newm = M;
                        newa = M + A;
                    } else {
                        newa = M;
                        newm = M - A;
                    }
                }
                (*mag.wrapping_offset(j as isize)) = newm;
                (*ang.wrapping_offset(j as isize)) = newa;
            }
            i -= 1;
        }
    }

    /* Spectrum = floor times residue; then to time, windowed, and laid
    over the right half of the block before. */
    let prev_n: i32 = (*d).prev_n;
    let out_n: i32 = if (*d).primed {
        (prev_n / 4) + (n / 4)
    } else {
        0
    };
    let place: *const u8 = (&raw const channel_place[(channels - 1) as usize]) as *const u8;
    for c in 0..channels {
        let s: *mut f32 = (*d).spec[c as usize];
        let t: *mut f32 = (*d).time;
        if unused[c as usize] {
            memset(
                s as *mut c_void,
                0,
                (half as usize).wrapping_mul(size_of::<f32>()),
            );
        } else {
            for j in 0..half {
                (*s.wrapping_offset(j as isize)) *=
                    *(*d).curve[c as usize].wrapping_offset(j as isize);
            }
        }
        imdct(d as *const ahvorbis_decoder, blk, s as *const f32, t);
        apply_window(d as *const ahvorbis_decoder, blk, prev_long, next_long, t);
        let saved: *mut f32 = (*d).saved[c as usize];
        for i in 0..out_n {
            let mut v: f32 = if i < (prev_n / 2) {
                *saved.wrapping_offset(i as isize)
            } else {
                0f32
            };
            let y: i32 = (i - (prev_n / 4)) + (n / 4);
            if y >= 0 {
                v += *t.wrapping_offset(y as isize);
            }
            (*pcm.wrapping_add(
                (i as usize)
                    .wrapping_mul(channels as usize)
                    .wrapping_add((*place.wrapping_offset(c as isize)) as usize),
            )) = v;
        }
        memcpy(
            saved as *mut c_void,
            t.wrapping_offset(half as isize) as *const c_void,
            (half as usize).wrapping_mul(size_of::<f32>()),
        );
    }
    (*d).prev_n = n;
    (*d).primed = true;
    (*samples) = out_n;
    true
}
