//! TLV framing of an expanded OL stream (spec 4.4) and the stream index
//! record every stream opens with (4.5).
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `ol/tlv.rs`. The code was modified:
//! `Cursor` and `Fault` for `View` and `CodecError`.

use crate::pvz::cursor::{Cursor, Res, bad, index_from_u32};
use crate::pvz::layout::{tlv_header, token};

/// Tag of the stream index record (4.5): the identity of the edge
/// tessellation stream.
const STREAM_INDEX_TAG: u32 = token::STREAM_EDGE_TESSELLATION;
/// Payload bytes of the stream index record.
const STREAM_INDEX_LEN: usize = 4;
/// Mask of the stream identity byte the stream index record repeats.
const STREAM_INDEX_MASK: u32 = 0xff;

/// One TLV record.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Record<'a> {
    pub(crate) tag: u32,
    pub(crate) payload: &'a [u8],
}

impl Record<'_> {
    /// Whether this is the tag-0, length-0 scope terminator.
    pub(crate) fn is_terminator(&self) -> bool {
        self.tag == 0 && self.payload.is_empty()
    }
}

/// Reads the next record, or `None` at the end of the stream.
pub(super) fn next<'a>(stream: &mut Cursor<'a>) -> Res<Option<Record<'a>>> {
    if stream.is_empty() {
        return Ok(None);
    }
    let header = stream.take(tlv_header::LEN)?;
    let mut header = Cursor::new(header);
    let tag = header.u32()?;
    let length = header.u32()?;
    let payload = stream.take(index_from_u32(length))?;
    Ok(Some(Record { tag, payload }))
}

/// Reads the stream index record of a stream with identity `stream_id` and
/// returns its value, or refuses a stream that does not open with one.
pub(super) fn stream_index(stream: &mut Cursor<'_>, stream_id: u32) -> Res<u32> {
    let first = next(stream)?
        .filter(|first| first.tag == STREAM_INDEX_TAG && first.payload.len() == STREAM_INDEX_LEN);
    let Some(first) = first else {
        return Err(bad(format!(
            "OL stream {stream_id:#010x} does not open with its stream index record"
        )));
    };
    let value = Cursor::new(first.payload).u32()?;
    let expected = stream_id & STREAM_INDEX_MASK;
    if value != expected {
        return Err(bad(format!(
            "OL stream {stream_id:#010x} states stream index {value}, not {expected}"
        )));
    }
    Ok(value)
}
