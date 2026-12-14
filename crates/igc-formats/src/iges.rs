//! IGES (`.igs`, `.iges`), read through the engine's own port of cadmpeg's
//! decoder, [`igc_cad::iges`].
//!
//! The file's exact B-rep is built in `igc-geom` and tessellated on read, so a
//! solid arrives as one closed mesh per body in the `CAD_MM` frame, with
//! directory and colour-definition colours as linear materials. What the
//! reader does not handle is listed, counted, in the provenance. Read only.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use igc_core::Result;
use igc_geom::Document;

/// Reads IGES through [`igc_cad::iges::read`].
pub struct IgesImporter;

impl Importer for IgesImporter {
    fn format(&self) -> Format {
        Format::Iges
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        igc_cad::iges::read(bytes, &context.object_name())
    }
}
