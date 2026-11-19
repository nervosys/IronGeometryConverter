//! Exact B-rep geometry stream of an `.ol` member (spec 8).
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `brep.rs`. [`parse`] reads the expanded
//! TLV payload of an exact-geometry stream into an [`model::ExactModel`]: the
//! face, edge-curve, and pcurve sections with their indexes checked.
//! [`emit`] resolves the derived topology of 8.17 to 8.20 (coedge sense, loop
//! traversal, face regions, vertices, and shells) and writes an
//! `iron_geom::brep::Brep`.

pub(crate) mod carrier;
pub(crate) mod emit;
pub(crate) mod eval;
pub(crate) mod flatten;
pub(crate) mod model;
pub(crate) mod records;
pub(crate) mod resolve;
pub(crate) mod topology;

use super::cursor::{Budget, Res};

pub(crate) use emit::emit;

/// Reads the expanded payload of the exact-geometry stream `stream_id`.
pub(crate) fn parse(budget: &Budget, stream_id: u32, payload: &[u8]) -> Res<model::ExactModel> {
    records::read_stream(budget, stream_id, payload)
}
