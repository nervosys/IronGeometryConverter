//! OpenCascade B-rep (`.brep`, `.brp`), text or binary, read through the
//! engine's own port, [`igc_cad::brep`].
//!
//! The exact B-rep goes into `document.breps`, as the STEP, IGES and ACIS
//! readers leave theirs, in the `CAD_MM` frame (OpenCascade stores no unit, and
//! millimetres are its convention). Read only.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use igc_core::Result;
use igc_geom::Document;

/// Reads OpenCascade B-rep through [`igc_cad::brep::read`].
pub struct OcctBrepImporter;

impl Importer for OcctBrepImporter {
    fn format(&self) -> Format {
        Format::OcctBrep
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        igc_cad::brep::read(bytes, &context.object_name())
    }
}
