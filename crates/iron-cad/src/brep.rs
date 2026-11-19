//! OpenCASCADE shape files (`.brep`, `.brp`) read onto the engine's B-rep:
//! the text format (`CASCADE Topology V1` to `V3`, what `BRepTools::Write`
//! and FreeCAD write) and the binary one (`Open CASCADE Topology V1` to `V4`,
//! what `BinTools::Write` writes). This is also the reader FreeCAD's `.FCStd`
//! uses for the shape of each object ([`crate::freecad`]).
//!
//! Ported from cadmpeg-codec-freecad 0.6.12's `brep.rs` (the parsers),
//! `topology_transfer.rs` and `topology_transfer/ring_order.rs` (the shape
//! graph as B-rep topology). Each submodule names the files it follows and
//! says where it changes them; the code is modified, not cadmpeg's.
//!
//! What is read: the Locations, Curve2ds (skipped), Curves, Polygon3D
//! (skipped), PolygonOnTriangulations (skipped), Surfaces, Triangulations
//! (skipped) and TShapes sections, in both encodings and every version.
//! Surfaces: plane, cylinder, cone, sphere, torus, Bezier and B-spline
//! (rational, periodic), trimmed, offset (of plane, cylinder, cone, sphere and
//! torus), extrusion and revolution (as the analytic surface they make where
//! they make one, else as an exact rational spline). Curves: line, circle,
//! ellipse, parabola, Bezier and B-spline (trimmed to the edge by knot
//! insertion), trimmed, and a polyline for hyperbola and offset curves.
//! Topology: compounds, compsolids, solids, shells, faces, wires, edges and
//! vertices, with orientations and locations composed down the graph.
//!
//! What is not read: parameter curves, polygons and triangulations (counted);
//! a face with no wire or no surface; wires, edges and vertices that bound no
//! face; an offset of a spline; a revolved skew line; the tolerances. A whole
//! sphere or torus (a face bounded only by its seams) is cut into hemispheres
//! or four patches so that it can be meshed, as the ACIS reader does.
//!
//! The reader is [`read`] (bytes in, a document out) and [`decode`] (the
//! B-reps, which FreeCAD places and colours before they become a document).

pub mod geom;
pub mod lex;
pub mod parse;
pub mod place;
pub mod shape;
pub mod topo;

#[cfg(test)]
pub(crate) mod tests;

use crate::acis::{self, Body};
use iron_core::{CoordinateFrame, Result};
use iron_geom::Document;
pub use topo::Part;

/// A shape file, decoded.
pub struct Decoded {
    pub parts: Vec<Part>,
    /// Things that were met and could not be done, with counts.
    pub notes: std::collections::BTreeMap<String, usize>,
    /// The distinct faces the shape has, as `TopExp` counts them.
    pub faces: usize,
    pub solids: usize,
    pub binary: bool,
    pub version: u8,
    pub skipped: shape::Skipped,
}

/// Decode shape bytes, text or binary, into B-reps in the shape's own frame.
pub fn decode(bytes: &[u8]) -> std::result::Result<Decoded, String> {
    let tables = parse::read(bytes)?;
    if tables.roots.is_empty() {
        return Err("the file holds no root shape".into());
    }
    let model = topo::build(&tables);
    if model.parts.is_empty() {
        let mut why: Vec<String> = model
            .notes
            .iter()
            .take(3)
            .map(|(k, n)| format!("{k} (x{n})"))
            .collect();
        if why.is_empty() {
            why.push("the shape has no face".into());
        }
        return Err(format!(
            "this shape yielded no geometry this build can mesh: {}",
            why.join("; ")
        ));
    }
    Ok(Decoded {
        parts: model.parts,
        notes: model.notes,
        faces: model.faces,
        solids: model.solids,
        binary: tables.binary,
        version: tables.version,
        skipped: tables.skipped,
    })
}

/// The parts as the bodies [`acis::add_bodies`] puts in a document, with the
/// face colours `colour` gives each (by the face's `TopExp` number).
pub fn bodies(parts: Vec<Part>, mut colour: impl FnMut(u32) -> Option<[f32; 3]>) -> Vec<Body> {
    parts
        .into_iter()
        .map(|p| Body {
            face_colours: p.face_index.iter().map(|i| colour(*i)).collect(),
            brep: p.brep,
        })
        .collect()
}

/// How many skipped-note kinds to copy into the provenance before summarising.
const NOTES_RECORDED: usize = 25;

/// Read OpenCASCADE shape bytes into a document: one B-rep node per solid, in
/// millimetres (the unit FreeCAD and OpenCASCADE draw in; a shape file does
/// not say).
pub fn read(bytes: &[u8], name: &str) -> Result<Document<f64>> {
    let d = decode(bytes).map_err(|e| acis::refuse("brep", e))?;
    let base = if name.is_empty() { "brep" } else { name };
    let mut doc = Document::new(CoordinateFrame::CAD_MM);
    doc.metadata.insert("cad_format".into(), "brep".into());
    doc.metadata.insert(
        "brep_encoding".into(),
        format!(
            "{} V{}",
            if d.binary { "binary" } else { "text" },
            d.version
        ),
    );
    let notes = d.notes;
    let (faces, solids) = (d.faces, d.solids);
    let skipped = d.skipped;
    let (binary, version) = (d.binary, d.version);
    let added = acis::add_bodies(&mut doc, bodies(d.parts, |_| None), base, None)?;
    doc.record(
        "import_brep",
        format!(
            "read by iron-cad (a port of cadmpeg 0.6.12's FreeCAD shape reader); {} V{version}; unit mm assumed; {} solid(s), {} face(s) in the shape, {} B-rep(s) with {} face(s), {} open drawn two-sided; not used: {} parameter curve(s), {} 3-D polygon(s), {} polygon(s) on a triangulation, {} triangulation(s)",
            if binary { "binary" } else { "text" },
            solids,
            faces,
            added.bodies,
            added.faces,
            added.open_bodies,
            skipped.curve2ds,
            skipped.polygons3d,
            skipped.polygons_on_triangulations,
            skipped.triangulations,
        ),
    );
    for (text, n) in notes.iter().take(NOTES_RECORDED) {
        doc.record("import_brep_skipped", format!("{text} (x{n})"));
    }
    if notes.len() > NOTES_RECORDED {
        doc.record(
            "import_brep_skipped",
            format!(
                "... and {} more kinds of note",
                notes.len() - NOTES_RECORDED
            ),
        );
    }
    Ok(doc)
}
