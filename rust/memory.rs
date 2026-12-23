//! Allocation for variable-sized codec buffers. Each allocation records its
//! byte count so growth and release can use the original Rust layout.
use std::alloc::{self, Layout};
use std::ffi::c_void;
use std::ptr;

const HEADER: usize = 16;
fn layout(bytes: usize) -> Option<Layout> {
    Layout::from_size_align(bytes.checked_add(HEADER)?, HEADER).ok()
}
unsafe fn allocate(bytes: usize, clear: bool) -> *mut c_void {
    let Some(l) = layout(bytes) else {
        return ptr::null_mut();
    };
    let p = if clear {
        alloc::alloc_zeroed(l)
    } else {
        alloc::alloc(l)
    };
    if p.is_null() {
        return ptr::null_mut();
    }
    p.cast::<usize>().write(bytes);
    p.add(HEADER).cast()
}
pub unsafe fn malloc(bytes: usize) -> *mut c_void {
    allocate(bytes, false)
}
pub unsafe fn calloc(count: usize, width: usize) -> *mut c_void {
    count
        .checked_mul(width)
        .map_or(ptr::null_mut(), |n| allocate(n, true))
}
pub unsafe fn free(p: *mut c_void) {
    if !p.is_null() {
        let base = p.cast::<u8>().sub(HEADER);
        alloc::dealloc(base, layout(base.cast::<usize>().read()).unwrap());
    }
}
pub unsafe fn realloc(p: *mut c_void, bytes: usize) -> *mut c_void {
    if p.is_null() {
        return malloc(bytes);
    }
    let Some(l) = layout(bytes) else {
        return ptr::null_mut();
    };
    let base = p.cast::<u8>().sub(HEADER);
    let old = layout(base.cast::<usize>().read()).unwrap();
    let new = alloc::realloc(base, old, l.size());
    if new.is_null() {
        return ptr::null_mut();
    }
    new.cast::<usize>().write(bytes);
    new.add(HEADER).cast()
}
pub unsafe fn memset(p: *mut c_void, v: i32, n: usize) {
    if n != 0 {
        ptr::write_bytes(p.cast::<u8>(), v as u8, n)
    }
}
pub unsafe fn memcpy(p: *mut c_void, q: *const c_void, n: usize) {
    if n != 0 {
        ptr::copy_nonoverlapping(q.cast::<u8>(), p.cast::<u8>(), n)
    }
}
pub unsafe fn memmove(p: *mut c_void, q: *const c_void, n: usize) {
    if n != 0 {
        ptr::copy(q.cast::<u8>(), p.cast::<u8>(), n)
    }
}
pub unsafe fn memcmp(p: *const c_void, q: *const c_void, n: usize) -> i32 {
    if n == 0 {
        return 0;
    }
    let bytes = |v: *const c_void| std::slice::from_raw_parts(v.cast::<u8>(), n);
    bytes(p).cmp(bytes(q)) as i32
}
