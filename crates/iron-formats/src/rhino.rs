//! Rhino (`.3dm`), read through the engine's own port of cadmpeg's decoder,
//! [`iron_cad::rhino`].
//!
//! B-rep objects and extrusions become exact B-reps (`document.breps`), mesh
//! objects meshes, block instances nodes sharing one geometry; colours by
//! layer, object or material as linear materials; the file's unit baked into
//! millimetres (`CAD_MM`). Read only.
//!
//! The port has been checked only against hand-built archives (no real Rhino
//! files were to hand), so while the `native-cad` feature is on, a file the
//! port refuses is offered to cadmpeg's decoder, and the provenance says so.

use crate::fallback::port_or_cadmpeg;
use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::Result;
use iron_geom::Document;

/// Reads Rhino through [`iron_cad::rhino::read`].
pub struct RhinoImporter;

impl Importer for RhinoImporter {
    fn format(&self) -> Format {
        Format::Rhino
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let port = iron_cad::rhino::read(bytes, &context.object_name());
        port_or_cadmpeg(Format::Rhino, "import_rhino", bytes, context, port)
    }
}
