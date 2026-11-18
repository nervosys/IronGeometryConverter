//! Autodesk 3D Studio `.3ds` files.
//!
//! Not yet implemented: see docs/PORTING.md, phase 2.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::{IronError, Result};
use iron_geom::Document;

/// Reads 3DS.
pub struct ThreeDsImporter;

impl Importer for ThreeDsImporter {
    fn format(&self) -> Format {
        Format::ThreeDs
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let _ = (bytes, context);
        Err(IronError::Unsupported {
            format: "3DS".into(),
            direction: "reading",
        })
    }
}
