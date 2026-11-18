//! COLLADA digital asset exchange (`.dae`).
//!
//! Not yet implemented: see docs/PORTING.md, phase 2.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::{IronError, Result};
use iron_geom::Document;

/// Reads COLLADA.
pub struct ColladaImporter;

impl Importer for ColladaImporter {
    fn format(&self) -> Format {
        Format::Collada
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let _ = (bytes, context);
        Err(IronError::Unsupported {
            format: "COLLADA".into(),
            direction: "reading",
        })
    }
}
