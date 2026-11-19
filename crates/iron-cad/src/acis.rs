//! ACIS entity streams: SAT text and SAB binary, decoded to `iron_geom`
//! B-reps. This is the reusable core; [`crate::sat`] is the file reader on
//! top of it, and a container that embeds an ACIS stream (Fusion 360's `.f3d`,
//! an Inventor part) hands its bytes to [`decode`] and the result to
//! [`add_bodies`].
//!
//! Ported from cadmpeg 0.6.12's `cadmpeg-asm` and `cadmpeg-codec-sat` crates.
//! Each submodule names the cadmpeg files it follows; this file follows
//! `cadmpeg-codec-sat` `lib.rs` (reading a stream end to end) and
//! `cadmpeg-codec-sat` `detect.rs` (what is and is not an ACIS stream). The
//! code was modified in the port, as each submodule says; it is not cadmpeg's.
//!
//! What is read: the topology (body, lump, shell, subshell, face, loop,
//! coedge, edge, vertex, point and their tolerant forms), the surfaces plane,
//! cone (cylinder included), sphere, torus and spline, the curves straight,
//! ellipse (circle included) and intcurve, body transforms, and face and body
//! colour attributes, for save formats from 1.0 up and ASM's. A spline surface
//! or intersection curve is read through the B-spline it stored.
//!
//! What is refused: a stream that is compressed, truncated, of an unknown
//! save format, or without a readable body. What is not read is counted:
//! wires, pcurves, constructions with no stored B-spline, and every other
//! attribute.

pub mod geom;
pub mod lex;
pub mod model;
pub mod shape;
pub mod spline;

#[cfg(test)]
pub mod fixtures;
#[cfg(test)]
mod tests;

use crate::common::srgb_to_linear;
use iron_core::{IronError, Location, Result};
use iron_geom::Document;
use iron_geom::scene::{GeometryRef, Material, Node};
pub use lex::Header;
pub use model::{Body, Model};
use std::collections::HashMap;

/// A decoded stream.
pub struct Decoded {
    pub header: Header,
    pub model: Model,
    /// Bytes after the stream's terminator that were not read.
    pub unread: usize,
}

/// Decode SAT text or SAB binary bytes into B-reps.
pub fn decode(bytes: &[u8]) -> std::result::Result<Decoded, String> {
    let stream = lex::parse(bytes)?;
    let model = model::build(&stream);
    if model.bodies.is_empty() {
        let mut why: Vec<String> = model
            .notes
            .iter()
            .take(3)
            .map(|(k, n)| format!("{k} (x{n})"))
            .collect();
        if stream.records.iter().all(|r| r.head() != "body") {
            why.insert(0, "the stream has no body record".into());
        } else if why.is_empty() {
            why.push("no face of any body could be read".into());
        }
        return Err(format!(
            "this ACIS stream yielded no geometry this build can mesh: {}",
            why.join("; ")
        ));
    }
    Ok(Decoded {
        header: stream.header,
        model,
        unread: stream.unread,
    })
}

/// What [`add_bodies`] put in the document.
#[derive(Debug, Clone, Copy, Default)]
pub struct Added {
    pub bodies: usize,
    pub faces: usize,
    /// Bodies with no closed shell, drawn two-sided.
    pub open_bodies: usize,
}

/// Add decoded bodies to a document: each B-rep, a scene node that places it
/// under `parent`, and a material per distinct face colour.
pub fn add_bodies(
    doc: &mut Document<f64>,
    bodies: Vec<Body>,
    base: &str,
    parent: Option<usize>,
) -> Result<Added> {
    let mut made: HashMap<[u32; 3], u32> = HashMap::new();
    let mut added = Added::default();
    let total = bodies.len();
    for (i, body) in bodies.into_iter().enumerate() {
        let name = if total == 1 {
            base.to_string()
        } else {
            format!("{base}-body{}", i + 1)
        };
        let Body {
            mut brep,
            face_colours,
        } = body;
        brep.name = name.clone();
        let open = brep.solids.is_empty() || brep.shells.iter().any(|s| !s.closed);
        let mut used: Vec<u32> = Vec::new();
        for (face, colour) in brep.faces.iter_mut().zip(&face_colours) {
            let Some(rgb) = colour else { continue };
            // `+ 0.0` turns -0.0 into 0.0, so the two zeros share a material.
            let linear = rgb.map(|c| srgb_to_linear(c) + 0.0);
            let index = *made.entry(linear.map(f32::to_bits)).or_insert_with(|| {
                let mut m = Material::named(format!("{base}-colour"));
                m.base_color = [linear[0], linear[1], linear[2], 1.0];
                doc.add_material(m);
                (doc.materials.len() - 1) as u32
            });
            face.material = Some(index);
            used.push(index);
        }
        added.faces += brep.faces.len();
        added.bodies += 1;
        let id = doc.add_brep(brep);
        let mut node = Node::new(name.clone());
        node.geometry.push(GeometryRef::Brep(id));
        if open {
            added.open_bodies += 1;
            // An open body has no inside: its materials are two-sided or a
            // culling renderer drops half of it.
            for m in used {
                if let Some(mat) = doc.materials.get_mut(m as usize) {
                    mat.double_sided = true;
                }
            }
            let mut m = Material::named(format!("{name}-surface"));
            m.double_sided = true;
            doc.add_material(m);
            node.material = Some(doc.materials[doc.materials.len() - 1].id);
        }
        doc.scene.add(node, parent)?;
    }
    Ok(added)
}

/// A refusal in the engine's error type.
pub fn refuse(format: &'static str, detail: String) -> IronError {
    IronError::parse(format, Location::Unknown, detail)
}
