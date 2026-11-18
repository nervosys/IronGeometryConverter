//! IGES 5.3 (fixed-format ASCII) read onto the engine's own B-rep.
//!
//! This is a port of the *reading* half of cadmpeg-codec-iges 0.6.12
//! (Apache-2.0, https://github.com/cadmpeg/cadmpeg) that produces geometry:
//! the card, Global, Directory and Parameter Data syntax, transformations,
//! curves, surfaces, trimmed and bounded surfaces, the 186-514 B-rep
//! hierarchy, subfigure instances and colours. Its writer, its binary and
//! compressed encodings, and everything that only draws (annotation, views,
//! drawings, dimensions) are left out. Each module's documentation names the
//! cadmpeg files it follows and what it changes, as Apache-2.0 section 4(b)
//! asks.
//!
//! The reader is [`read`]: bytes in, an `iron_geom::Document` out, whose
//! nodes carry `iron_geom::Brep`s that `Brep::tessellate` meshes. Where
//! cadmpeg refuses a face for the precision of a rotation matrix, this reader
//! judges the matrix by the digits written (see [`xf`]).
//!
//! # Modules
//!
//! - [`lex`]: cards, Global, Directory, Parameter Data.
//! - [`xf`]: vector algebra and the 124 transformation.
//! - [`seg`]: the curve vocabulary: lines, arcs and NURBS in chains.
//! - [`surf`]: surfaces with their IGES parametrisation.
//! - [`entity`]: reading curve and surface entities.
//! - [`orient`]: coherent face orientation for trimmed surfaces.
//! - [`topo`]: faces, loops, the 186-514 hierarchy and the B-rep builder.
//! - [`body`]: bodies, subfigures, colours, units and the document.

// A file is untrusted input: `!(x > 0.0)` is written on purpose where a NaN
// must be refused as well as a non-positive number.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod body;
pub mod entity;
pub mod lex;
pub mod orient;
pub mod seg;
pub mod surf;
pub mod topo;
pub mod xf;

#[cfg(test)]
mod tests;

pub use body::read;
