//! OpenCascade B-rep (`.brep`, `.brp`), text or binary, read through the
//! engine's own port, [`iron_cad::brep`].
//!
//! The exact B-rep goes into `document.breps`, as the STEP, IGES and ACIS
//! readers leave theirs, in the `CAD_MM` frame (OpenCascade stores no unit, and
//! millimetres are its convention). Read only.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::Result;
use iron_geom::Document;

/// Reads OpenCascade B-rep through [`iron_cad::brep::read`].
pub struct OcctBrepImporter;

impl Importer for OcctBrepImporter {
    fn format(&self) -> Format {
        Format::OcctBrep
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        iron_cad::brep::read(bytes, &context.object_name())
    }
}
