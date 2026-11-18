//! VTK legacy (`.vtk`) and XML (`.vtp`, `.vtu`) files.
//!
//! Not yet implemented: see docs/PORTING.md, phase 2.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::{IronError, Result};
use iron_geom::Document;

/// Reads one of the VTK encodings; which one is fixed at construction.
pub struct VtkImporter {
    format: Format,
}

impl VtkImporter {
    /// Legacy `.vtk`, ASCII or binary.
    pub fn legacy() -> Self {
        Self {
            format: Format::VtkLegacy,
        }
    }
    /// XML polygonal data, `.vtp`.
    pub fn poly_data() -> Self {
        Self {
            format: Format::VtkPolyData,
        }
    }
    /// XML unstructured grid, `.vtu`.
    pub fn unstructured() -> Self {
        Self {
            format: Format::VtkUnstructured,
        }
    }
}

impl Importer for VtkImporter {
    fn format(&self) -> Format {
        self.format
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let _ = (bytes, context);
        Err(IronError::Unsupported {
            format: self.format.name().into(),
            direction: "reading",
        })
    }
}
