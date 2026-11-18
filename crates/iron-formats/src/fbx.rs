//! Autodesk FBX, binary and ASCII.
//!
//! Not yet implemented: see docs/PORTING.md, phase 2.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::{IronError, Result};
use iron_geom::Document;

/// Reads FBX.
pub struct FbxImporter;

impl Importer for FbxImporter {
    fn format(&self) -> Format {
        Format::Fbx
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let _ = (bytes, context);
        Err(IronError::Unsupported {
            format: "FBX".into(),
            direction: "reading",
        })
    }
}
