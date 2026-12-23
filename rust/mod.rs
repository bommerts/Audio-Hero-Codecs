// The exported functions mirror the original signatures. Their pointer
// contracts are maintained together in the public and internal headers.
#![allow(clippy::too_many_arguments, clippy::missing_safety_doc)]
#![allow(
    non_camel_case_types,
    non_snake_case,
    non_upper_case_globals,
    unused_assignments,
    unused_imports
)]
//! Low-level codec entry points shared with existing C callers.
//!
//! # Safety
//! Follow the corresponding declarations in include/ for all buffer sizes,
//! lifetimes and allowed overlaps. Treat handles as opaque, exclusively
//! owned values. Use the matching free or close function exactly once.
//! Callbacks must remain valid until close and must never unwind.
use crate::memory::*;
#[path = "api.rs"]
mod api;
pub use api::*;
use std::ffi::c_void;
use std::mem::size_of;
#[path = "ahaac_internal_types.rs"]
mod m_ahaac_internal_types;
pub use m_ahaac_internal_types::*;
#[path = "ahalac_internal_types.rs"]
mod m_ahalac_internal_types;
pub use m_ahalac_internal_types::*;
#[path = "ahmp3_bitstream_types.rs"]
mod m_ahmp3_bitstream_types;
pub use m_ahmp3_bitstream_types::*;
#[path = "ahmp3_internal_types.rs"]
mod m_ahmp3_internal_types;
pub use m_ahmp3_internal_types::*;
#[path = "ahopus_internal_types.rs"]
mod m_ahopus_internal_types;
pub use m_ahopus_internal_types::*;
#[path = "ahaac_decode.rs"]
mod m_ahaac_decode;
pub use m_ahaac_decode::*;
#[path = "ahaac_tables.rs"]
mod m_ahaac_tables;
pub use m_ahaac_tables::*;
#[path = "ahalac.rs"]
mod m_ahalac;
pub use m_ahalac::*;
#[path = "ahflac.rs"]
mod m_ahflac;
pub use m_ahflac::*;
#[path = "ahm4a.rs"]
mod m_ahm4a;
pub use m_ahm4a::*;
#[path = "ahmix.rs"]
mod m_ahmix;
pub use m_ahmix::*;
#[path = "ahmp3_bitstream.rs"]
mod m_ahmp3_bitstream;
pub use m_ahmp3_bitstream::*;
#[path = "ahmp3_decode.rs"]
mod m_ahmp3_decode;
pub use m_ahmp3_decode::*;
#[path = "ahmp3_encode.rs"]
mod m_ahmp3_encode;
pub use m_ahmp3_encode::*;
#[path = "ahmp3_huff.rs"]
mod m_ahmp3_huff;
pub use m_ahmp3_huff::*;
#[path = "ahmp3_layer12.rs"]
mod m_ahmp3_layer12;
pub use m_ahmp3_layer12::*;
#[path = "ahmp3_tables.rs"]
mod m_ahmp3_tables;
pub use m_ahmp3_tables::*;
#[path = "ahogg.rs"]
mod m_ahogg;
pub use m_ahogg::*;
#[path = "ahopus.rs"]
mod m_ahopus;
pub use m_ahopus::*;
#[path = "ahopus_celt.rs"]
mod m_ahopus_celt;
pub use m_ahopus_celt::*;
#[path = "ahopus_silk.rs"]
mod m_ahopus_silk;
pub use m_ahopus_silk::*;
#[path = "ahopus_tables.rs"]
mod m_ahopus_tables;
pub use m_ahopus_tables::*;
#[path = "ahreader.rs"]
mod m_ahreader;
pub use m_ahreader::*;
#[path = "ahresample.rs"]
mod m_ahresample;
pub use m_ahresample::*;
#[path = "ahvorbis.rs"]
mod m_ahvorbis;
pub use m_ahvorbis::*;
#[path = "ahwav.rs"]
mod m_ahwav;
pub use m_ahwav::*;
