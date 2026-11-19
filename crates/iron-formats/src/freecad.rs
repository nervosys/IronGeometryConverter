//! FreeCAD (`.FCStd`), read through the engine's own port of cadmpeg's decoder,
//! [`iron_cad::freecad`].
//!
//! Each visible shape-owning object's B-rep goes into `document.breps`, placed
//! by its containers and links, with its shape colours as linear (per-face)
//! materials, in the `CAD_MM` frame. Read only.
//!
//! The port has been checked only against hand-built packages (no real FCStd
//! files were to hand), so while the `native-cad` feature is on, a file the
//! port refuses is offered to cadmpeg's decoder, and the provenance says so.

use crate::fallback::port_or_cadmpeg;
use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::Result;
use iron_geom::Document;

/// Reads FreeCAD through [`iron_cad::freecad::read`].
pub struct FreeCadImporter;

impl Importer for FreeCadImporter {
    fn format(&self) -> Format {
        Format::FreeCad
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let port = iron_cad::freecad::read(bytes, &context.object_name());
        port_or_cadmpeg(Format::FreeCad, "import_freecad", bytes, context, port)
    }
}
