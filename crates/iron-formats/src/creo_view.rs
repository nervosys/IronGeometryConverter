//! Creo View (`.pvz`), read through the engine's own port of cadmpeg's
//! decoder, [`iron_cad::pvz`].
//!
//! The product structure becomes scene nodes with their placements; each part
//! brings its exact B-rep (`document.breps`) where the package stores one and
//! its display mesh otherwise, with appearances as linear (per-face)
//! materials, in the `CAD_MM` frame. Read only.
//!
//! The port has been checked only against cadmpeg's own test packages (no real
//! Creo View files were to hand), so while the `native-cad` feature is on, a
//! file the port refuses is offered to cadmpeg's decoder, and the provenance
//! says so.

use crate::fallback::port_or_cadmpeg;
use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::Result;
use iron_geom::Document;

/// Reads Creo View through [`iron_cad::pvz::read`].
pub struct CreoViewImporter;

impl Importer for CreoViewImporter {
    fn format(&self) -> Format {
        Format::CreoView
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let port = iron_cad::pvz::read(bytes, &context.object_name());
        port_or_cadmpeg(Format::CreoView, "import_pvz", bytes, context, port)
    }
}
