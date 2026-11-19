//! Native CAD readers, ported from cadmpeg onto the engine's own B-rep.
//!
//! cadmpeg (Apache-2.0) decodes many CAD formats into its own intermediate
//! representation. This crate ports the useful parts onto
//! `iron_geom::Brep`, so the geometry is tessellated, bounded and fixed here
//! rather than in a dependency (see `docs/PORTING.md`, phases 3 and 4). It is
//! Apache-2.0 only; see `NOTICE`.
//!
//! Not every format is a B-rep: [`usd`] reads the binary USD crate format and
//! USDZ packages into meshes, a node hierarchy and materials, and [`pvz`] reads
//! Creo View packages into a product tree of nodes carrying the exact B-rep or
//! the display mesh of each part.
//!
//! Formats move here one at a time; until a format's port reads the
//! reference files at least as well as cadmpeg, `iron-formats` keeps using
//! cadmpeg for it.

#![forbid(unsafe_code)]

pub mod acis;
pub mod brep;
pub mod common;
pub mod freecad;
pub mod iges;
pub mod pvz;
pub mod rhino;
pub mod sat;
pub mod usd;
