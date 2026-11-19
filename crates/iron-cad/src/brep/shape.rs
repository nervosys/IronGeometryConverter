//! What a shape file holds, as read: the location, curve and surface tables
//! and the TShape graph, before any of it becomes a B-rep.
//!
//! Follows cadmpeg-codec-freecad 0.6.12 `brep.rs`: `TextLocation`,
//! `TextCurve`, `TextSurface`, `TextTShape`, `TextTShapeGeometry`,
//! `TextShapeUse` and `TextOrientation` (the vocabulary), `ShapeSet` (the
//! tables together).
//!
//! Changes from cadmpeg:
//!
//! - cadmpeg keeps every table in full, with the 2-D curves, polygons and
//!   triangulations, to write the file back and to emit them as an IR. They
//!   are read here only far enough to find the end of the section and are
//!   counted ([`Tables::skipped`]); a B-rep has no use for them.
//! - A location is its transform, composed when read, not the list of factors.
//! - An edge keeps its 3-D curve representations and whether it has a
//!   parameter curve or a polygon; the other representations are dropped.
//! - Parameter ranges of trimmed curves and surfaces are dropped: the faces'
//!   loops trim, and the basis is what carries the geometry.

use crate::common::xf::{P3, Xf};
use iron_geom::nurbs::{NurbsCurve, NurbsSurface};

/// A 3-D curve as a shape file states it.
#[derive(Debug, Clone)]
pub enum Curve {
    Line {
        o: P3,
        d: P3,
    },
    Circle {
        c: P3,
        z: P3,
        x: P3,
        r: f64,
    },
    Ellipse {
        c: P3,
        z: P3,
        x: P3,
        a: f64,
        b: f64,
    },
    Parabola {
        v: P3,
        z: P3,
        x: P3,
        f: f64,
    },
    Hyperbola {
        c: P3,
        z: P3,
        x: P3,
        a: f64,
        b: f64,
    },
    Nurbs {
        curve: NurbsCurve<f64>,
        periodic: bool,
    },
    Trimmed {
        range: (f64, f64),
        basis: Box<Curve>,
    },
    Offset {
        dist: f64,
        dir: P3,
        basis: Box<Curve>,
    },
}

/// A surface as a shape file states it. `left` marks a left-handed frame:
/// the surface's own normal is then the reverse of the right-handed one.
#[derive(Debug, Clone)]
pub enum Surf {
    Plane {
        o: P3,
        z: P3,
        x: P3,
        left: bool,
    },
    Cylinder {
        o: P3,
        z: P3,
        x: P3,
        r: f64,
        left: bool,
    },
    Cone {
        o: P3,
        z: P3,
        x: P3,
        r: f64,
        angle: f64,
        left: bool,
    },
    Sphere {
        c: P3,
        z: P3,
        x: P3,
        r: f64,
        left: bool,
    },
    Torus {
        c: P3,
        z: P3,
        x: P3,
        big: f64,
        small: f64,
        left: bool,
    },
    Extrusion {
        dir: P3,
        basis: Curve,
    },
    Revolution {
        o: P3,
        axis: P3,
        basis: Curve,
    },
    Nurbs {
        surface: NurbsSurface<f64>,
    },
    Trimmed {
        basis: Box<Surf>,
    },
    Offset {
        dist: f64,
        basis: Box<Surf>,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Compound,
    CompSolid,
    Solid,
    Shell,
    Face,
    Wire,
    Edge,
    Vertex,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Orient {
    Forward,
    Reversed,
    Internal,
    External,
}

/// A use of a shape inside another: which TShape (zero-based), turned which
/// way, and placed by which location (`0` none, else one-based).
#[derive(Debug, Clone, Copy)]
pub struct Use {
    pub shape: usize,
    pub orient: Orient,
    pub loc: usize,
}

/// A 3-D curve an edge lies on: table index (one-based), location, range.
#[derive(Debug, Clone, Copy)]
pub struct CurveRep {
    pub curve: usize,
    pub loc: usize,
    pub range: [f64; 2],
}

#[derive(Debug, Clone)]
pub enum Geom {
    None,
    Vertex {
        p: P3,
    },
    Edge {
        degenerated: bool,
        curves: Vec<CurveRep>,
        /// Parameter curves on surfaces, which this reader does not use.
        pcurves: usize,
        /// Polygons, which it does not use either.
        polygons: usize,
    },
    Face {
        natural: bool,
        /// One-based surface, or `0` for a face with only a triangulation.
        surface: usize,
        loc: usize,
    },
}

#[derive(Debug, Clone)]
pub struct TShape {
    pub kind: Kind,
    pub geom: Geom,
    pub children: Vec<Use>,
}

/// What was in the file's tables but is not used.
#[derive(Debug, Clone, Copy, Default)]
pub struct Skipped {
    pub curve2ds: usize,
    pub polygons3d: usize,
    pub polygons_on_triangulations: usize,
    pub triangulations: usize,
}

/// A whole shape file, read.
#[derive(Debug)]
pub struct Tables {
    pub binary: bool,
    pub version: u8,
    pub locations: Vec<Xf>,
    pub curves: Vec<Curve>,
    pub surfaces: Vec<Surf>,
    pub tshapes: Vec<TShape>,
    pub roots: Vec<Use>,
    pub skipped: Skipped,
}
