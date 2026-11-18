//! Autodesk FBX, binary (7.x, including the 64-bit offsets of 7.5 and later)
//! and ASCII.
//!
//! The reader gives the bind-pose scene: meshes with their per-polygon-vertex
//! normals, UV sets, colours and per-face materials; the Model hierarchy with
//! the full FBX transform chain; PBR-approximated materials with texture file
//! names. Animation, skinning, blend shapes, cameras and lights are not read
//! and the import records that they were skipped.
//!
//! See `parse` for the container, and `scene` for the object graph.

mod parse;
mod scene;
#[cfg(test)]
mod tests;

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::{IronError, Result};
use iron_geom::Document;

/// Reads FBX.
pub struct FbxImporter;

impl Importer for FbxImporter {
    fn format(&self) -> Format {
        Format::Fbx
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let tree = parse::parse(bytes)?;
        if tree.version != 0 && tree.version < 7000 {
            return Err(IronError::refused(format!(
                "this is FBX {}.{}; only FBX 7.0 and later are read. FBX 6 stores materials and properties in a different layout; re-export the file from the authoring tool as FBX 7.4",
                tree.version / 1000,
                tree.version % 1000 / 100
            )));
        }
        scene::build(&tree, context)
    }
}
