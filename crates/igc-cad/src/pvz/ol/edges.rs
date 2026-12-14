//! The edge tessellation stream (spec 7): the edge index table and one
//! sampled polyline per exact edge.
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `ol/edges.rs`. The code was modified:
//! `Cursor` and `Fault` for `View` and `CodecError`. The polylines are read
//! and validated as cadmpeg does, and, as there, not transferred; only their
//! counts are kept, for the provenance note.

use super::MemberResidue;
use super::tlv;
use crate::pvz::cursor::{Cursor, Res, bad, index_from_u32};
use crate::pvz::layout::{
    edge_tessellation_header as edge_header, token, vertex_block_head as vertex_block,
};

/// Tag of the edge header that opens an edge group (7.2); the singular-use
/// record of the exact stream (8.13) has the same tag.
const EDGE_HEADER: u32 = token::EXACT_SINGULAR_USE;
/// Vertex layout of an edge vertex block: positions only.
const LAYOUT_POSITION: u8 = 0;
/// Bytes of one edge vertex.
const VERTEX_LEN: usize = 12;
/// Bytes of one primitive vertex index.
const INDEX_LEN: usize = 4;

/// What one edge group holds, counted.
struct Group {
    edge: u32,
    points: usize,
    segments: usize,
    has_block: bool,
}

/// Reads the edge tessellation stream and adds its polylines to the
/// residue's counts.
pub(super) fn read(mut stream: Cursor<'_>, stream_id: u32, residue: &mut MemberResidue) -> Res<()> {
    tlv::stream_index(&mut stream, stream_id)?;
    let mut group: Option<Group> = None;
    while let Some(record) = tlv::next(&mut stream)? {
        match record.tag {
            token::EDGE_TESS_INDEX_TABLE => {
                let mut payload = Cursor::new(record.payload);
                let count = payload.u32()?;
                if index_from_u32(count).checked_mul(INDEX_LEN) != Some(payload.remaining()) {
                    return Err(bad(format!(
                        "an edge index table declares {count} values in {} bytes",
                        payload.remaining()
                    )));
                }
                residue.edge_index_tables += 1;
            }
            EDGE_HEADER => {
                if record.payload.len() != edge_header::LEN {
                    return Err(bad(format!(
                        "an edge header has {} bytes, not {}",
                        record.payload.len(),
                        edge_header::LEN
                    )));
                }
                let edge = Cursor::new(record.payload).u32()?;
                if let Some(done) = group.take() {
                    residue.add_polyline(&done);
                }
                group = Some(Group {
                    edge,
                    points: 0,
                    segments: 0,
                    has_block: false,
                });
            }
            token::TESS_VERTEX_BLOCK => {
                let current = group
                    .as_mut()
                    .ok_or_else(|| bad("an edge record precedes every edge header"))?;
                if current.has_block {
                    return Err(bad(format!(
                        "edge group of edge {} has a second vertex block",
                        current.edge
                    )));
                }
                current.points = count_points(record.payload)?;
                current.has_block = true;
            }
            tag if tag == u32::from(token::TESS_LINE_STRIP)
                || tag == u32::from(token::TESS_LINE_SEGMENTS) =>
            {
                let current = group
                    .as_mut()
                    .ok_or_else(|| bad("an edge record precedes every edge header"))?;
                current.segments += count_segments(record.payload, tag, current)?;
            }
            _ if record.is_terminator() => {}
            tag => residue.edge_records.count(tag),
        }
    }
    if let Some(done) = group {
        residue.add_polyline(&done);
    }
    Ok(())
}

impl MemberResidue {
    fn add_polyline(&mut self, group: &Group) {
        self.edge_polylines += 1;
        self.edge_points += group.points;
        self.edge_segments += group.segments;
    }
}

/// Validates an edge vertex block and returns its point count.
fn count_points(payload: &[u8]) -> Res<usize> {
    let mut view = Cursor::new(payload);
    let head = view.take(vertex_block::LEN)?;
    let mut head = Cursor::new(head);
    let layout = head.u8()?;
    let count = index_from_u32(head.u32()?);
    if layout != LAYOUT_POSITION || count.checked_mul(VERTEX_LEN) != Some(view.remaining()) {
        return Err(bad(format!(
            "an edge vertex block has layout {layout} and {count} vertices in {} bytes",
            view.remaining()
        )));
    }
    Ok(count)
}

/// Validates a line primitive and returns its segment count.
fn count_segments(payload: &[u8], tag: u32, group: &Group) -> Res<usize> {
    let mut view = Cursor::new(payload);
    let mut count = 0_usize;
    while !view.is_empty() {
        let index = view.u32()?;
        if index_from_u32(index) >= group.points {
            return Err(bad(format!(
                "a line primitive indexes point {index} of {} on edge {}",
                group.points, group.edge
            )));
        }
        count += 1;
    }
    if tag == u32::from(token::TESS_LINE_STRIP) {
        return Ok(count.saturating_sub(1));
    }
    if !count.is_multiple_of(2) {
        return Err(bad("line segments hold an odd number of indexes"));
    }
    Ok(count / 2)
}
