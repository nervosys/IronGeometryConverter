//! ACIS (`.sat`, `.sab`, `.smt`, `.smb`), read through the engine's own port
//! of cadmpeg's decoder, [`iron_cad::sat`].
//!
//! The exact B-rep goes into `document.breps`, as the STEP and IGES readers
//! leave theirs, in the `CAD_MM` frame, with colour attributes as linear
//! materials. Read only.
//!
//! The port has been checked only against hand-written streams (no real ACIS
//! files were to hand), so while the `native-cad` feature is on, a file the
//! port refuses is offered to cadmpeg's decoder, and the provenance says so.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::Result;
use iron_geom::Document;

/// Reads ACIS through [`iron_cad::sat::read`].
pub struct SatImporter;

impl Importer for SatImporter {
    fn format(&self) -> Format {
        Format::Sat
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let refused = match iron_cad::sat::read(bytes, &context.object_name()) {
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
    match crate::cad::CadImporter::new(Format::Sat).read(bytes, context) {
        Ok(mut document) => {
            document.record(
                "import_sat",
                format!("the engine's ACIS reader refused the file ({refused}); read by cadmpeg"),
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
