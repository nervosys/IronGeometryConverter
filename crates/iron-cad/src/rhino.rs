//! Rhino 3dm archives (openNURBS), read onto `iron_geom::Document`.
//!
//! This is a port of the reading half of cadmpeg-codec-rhino 0.6.12
//! (Apache-2.0, https://github.com/cadmpeg/cadmpeg): the chunk framing of
//! versions 2 to 5 and 50 to 90, the units, layers and materials, the object
//! attributes, B-reps (with the analytic surfaces recognised where they can
//! be, so that cylinders, spheres and tori mesh), curves, surfaces of
//! revolution and of sum, extrusions, meshes (raw and compressed), and
//! instance definitions and references. Its writer, fuzzer, history, views,
//! dimensions, annotations, hatches, morphs, cages, SubD, mesh modifiers
//! and polyedges are left out. Each module's documentation names the
//! cadmpeg files it follows and what it changes, as Apache-2.0 section 4(b)
//! asks.
//!
//! Exact B-reps go to `document.breps` and meshes to `document.meshes`, each
//! under a scene node. An instance reference is a node holding the
//! transform, with the geometry of its definition under it, shared between
//! the instances. The unit of the file is baked into the geometry in
//! millimetres when the file names one.
//!
//! # Limits
//!
//! Counts are checked against the remaining bytes and capped, nesting of
//! curves and of instances is bounded, instance definitions that contain
//! themselves are cut, the expansion of instances stops at a node budget,
//! and every inflated buffer is bounded by its declared size, by a cap and
//! by a budget shared by the whole archive. A file that exceeds a limit is
//! an error or a note, not a panic.
//!
//! # Not read
//!
//! Version 1 archives, the checksums, parameter-space curves of trims,
//! the pre-2002 B-rep layout, mesh data after the colours, analysis meshes,
//! SubD objects, points, point clouds and loose curves, and the materials of
//! version 2 and 3 archives. What a file held of these is counted in the
//! provenance record.

// A file is untrusted input: `!(x > 0.0)` is written on purpose where a NaN
// must be refused as well as a non-positive number. `chunks_exact` is the
// plain way to read little-endian arrays, and the indexed loops of the
// extrusion walk two parallel rings.
#![allow(clippy::neg_cmp_op_on_partial_ord, clippy::chunks_exact_to_as_chunks)]

mod brep;
mod build;
mod curve;
mod extrusion;
mod mesh;
mod scan;
mod surface;
#[cfg(test)]
mod testkit;
mod wire;

#[cfg(test)]
mod tests;

pub use build::read;
