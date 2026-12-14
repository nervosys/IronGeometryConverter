//! Byte offsets and tag values of the Creo View formats.
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `layout.rs` (generated there from a layout
//! table): the element descriptors of the structure streams, the stream
//! identities and record tags of the geometry members, and the offsets of the
//! fixed-size records. The code was modified: only the constants this reader
//! uses are kept, and the per-record offset modules, which cadmpeg reads
//! through a `View`, are the field order of the cursor reads that follow
//! them.

/// Element descriptors (spec section 3.4), stream identities (4.5), record
/// tags and the exact-geometry tags (section 8).
pub(crate) mod token {
    pub(crate) const DESC_U8_LENGTH: u8 = 0x02;
    pub(crate) const DESC_U16_LENGTH: u8 = 0x04;
    pub(crate) const DESC_U8_LENGTH_U8_TYPE: u8 = 0x12;
    pub(crate) const DESC_U8_LENGTH_U16_TYPE: u8 = 0x22;
    pub(crate) const DESC_CHILDREN: u8 = 0x80;
    pub(crate) const DESC_U8_LENGTH_CHILDREN: u8 = 0x82;
    pub(crate) const DESC_U8_LENGTH_U8_TYPE_CHILDREN: u8 = 0x92;
    pub(crate) const STREAM_ATTRIBUTES: u32 = 0x0100_0000;
    pub(crate) const STREAM_SURFACE_TESSELLATION: u32 = 0x0100_0001;
    pub(crate) const STREAM_EDGE_TESSELLATION: u32 = 0x0100_0002;
    pub(crate) const STREAM_EXACT_F32: u32 = 0x0100_0003;
    pub(crate) const STREAM_EXACT_F64: u32 = 0x0100_0004;
    pub(crate) const STREAM_END_SENTINEL: u32 = 0x00ff_ffff;
    pub(crate) const ATTR_APPEARANCE_VALUES: u8 = 5;
    pub(crate) const ATTR_APPEARANCE_REFERENCE: u8 = 7;
    pub(crate) const TESS_PATCH_HEADER: u32 = 0x0100_000d;
    pub(crate) const TESS_VERTEX_BLOCK: u32 = 0x0100_0016;
    pub(crate) const TESS_TRIANGLE_FAN: u8 = 0x19;
    pub(crate) const TESS_TRIANGLE_STRIP: u8 = 0x1a;
    pub(crate) const TESS_TRIANGLE_LIST: u8 = 0x1b;
    pub(crate) const EDGE_TESS_INDEX_TABLE: u32 = 0x0100_000f;
    pub(crate) const TESS_LINE_STRIP: u8 = 0x1c;
    pub(crate) const TESS_LINE_SEGMENTS: u8 = 0x1d;
    pub(crate) const EXACT_SURFACE: u8 = 0x13;
    pub(crate) const EXACT_LOOP: u32 = 0x0100_0010;
    pub(crate) const EXACT_COEDGE: u8 = 0x11;
    pub(crate) const EXACT_SINGULAR_USE: u32 = 0x0100_0012;
    pub(crate) const EXACT_EDGE_CURVE: u8 = 0x14;
    pub(crate) const EXACT_PCURVE: u8 = 0x15;
}

/// The structure member header (spec 3.1): 10 signature bytes, then the
/// offset of the first stream and the stream count.
pub(crate) mod pvs_header {
    pub(crate) const LEN: usize = 18;
    pub(crate) const FIRST_STREAM_OFFSET: usize = 10;
    pub(crate) const STREAM_COUNT: usize = 14;
}

/// A stream directory entry (3.2): type, codec, name length; the name and
/// the stored length follow.
pub(crate) mod pvs_stream_entry_head {
    pub(crate) const LEN: usize = 3;
    pub(crate) const CODEC_VALUE: u8 = 1;
}

/// The geometry member header (4.1): 10 signature bytes, the version, the
/// directory length and the entry count.
pub(crate) mod ol_header {
    pub(crate) const LEN: usize = 22;
    pub(crate) const VERSION: usize = 10;
    pub(crate) const VERSION_VALUE: u32 = 1;
    pub(crate) const DIRECTORY_LENGTH: usize = 14;
    pub(crate) const ENTRY_COUNT: usize = 18;
}

/// A directory entry of a geometry member (4.2): stream id and offset.
pub(crate) mod ol_directory_entry {
    pub(crate) const LEN: usize = 8;
}

/// The 19-byte block that may precede the first stream (4.3).
pub(crate) mod ol_preamble_block {
    pub(crate) const LEN: usize = 19;
    pub(crate) const TAG_VALUE: u32 = 0x0100_00d4;
    pub(crate) const RESERVED: usize = 11;
    pub(crate) const RESERVED_VALUE: [u8; 8] = [0; 8];
}

/// A TLV header (4.4): tag and length.
pub(crate) mod tlv_header {
    pub(crate) const LEN: usize = 8;
}

/// The appearance values record (5.1): 14 `f32`.
pub(crate) mod appearance_values {
    pub(crate) const LEN: usize = 56;
}

/// A patch header (6.2): appearance, face reference, flag, reference count.
pub(crate) mod patch_header_head {
    pub(crate) const LEN: usize = 13;
    pub(crate) const APPEARANCE: usize = 0;
    pub(crate) const REF_COUNT: usize = 9;
}

/// A vertex block head (6.3): layout byte and vertex count.
pub(crate) mod vertex_block_head {
    pub(crate) const LEN: usize = 5;
}

/// An edge tessellation header (7.2).
pub(crate) mod edge_tessellation_header {
    pub(crate) const LEN: usize = 12;
}

/// A loop record (8.11) and a coedge record (8.12).
pub(crate) mod loop_record {
    pub(crate) const LEN: usize = 4;
}

pub(crate) mod coedge_record {
    pub(crate) const LEN: usize = 13;
}
