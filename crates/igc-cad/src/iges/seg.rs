//! Curve segments: the one curve vocabulary the IGES reader works in.
//!
//! Every IGES curve entity (line, arc, conic, copious data, spline, B-spline,
//! composite) is read into a [`Chain`] of [`Seg`]s in model space, joined end
//! to end. A chain is what trimming loops, ruled surfaces and the B-rep's
//! edges are made from.
//!
//! Follows cadmpeg-codec-iges 0.6.12 `entities/curve_conversion` (curves as
//! rational B-splines) and `entities/conics.rs` (arcs as rational quadratics).
//! Changes: arcs and ellipses stay arcs (the B-rep has circles) and become
//! NURBS only where an exact ellipse or a rational form is needed; no
//! tolerance bookkeeping.

pub use crate::common::seg::*;
