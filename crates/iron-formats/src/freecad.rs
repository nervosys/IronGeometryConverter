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
        let refused = match iron_cad::freecad::read(bytes, &context.object_name()) {
            Ok(document) => return Ok(document),
            Err(e) => e,
        };
        fallback(bytes, context, refused)
    }
}

#[cfg(feature = "native-cad")]
fn fallback(
    bytes: &[u8],
    context: &ImportContext,
    refused: iron_core::IronError,
) -> Result<Document<f64>> {
    match crate::cad::CadImporter::new(Format::FreeCad).read(bytes, context) {
        Ok(mut document) => {
            document.record(
                "import_freecad",
                format!(
                    "the engine's FreeCAD reader refused the file ({refused}); read by cadmpeg"
                ),
            );
            Ok(document)
        }
        // The port's reason is the one to report: it is the reader of record.
        Err(_) => Err(refused),
    }
}

#[cfg(not(feature = "native-cad"))]
fn fallback(
    _bytes: &[u8],
    _context: &ImportContext,
    refused: iron_core::IronError,
) -> Result<Document<f64>> {
    Err(refused)
}
