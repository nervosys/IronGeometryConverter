//! Binary USD: the crate format (`.usdc`, and `.usd` files that are binary)
//! and USDZ packages, read through the engine's own port of cadmpeg's decoder,
//! [`iron_cad::usd`].
//!
//! The document matches what [`crate::usda`] gives for the same stage: one mesh
//! per Mesh prim, the Xform hierarchy, `metersPerUnit` and `upAxis` as the
//! frame, preview-surface materials and per-face subset bindings. A package
//! whose root layer is text is read by the USDA reader. Read only.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use crate::usda::UsdaImporter;
use iron_cad::usd::UsdzContent;
use iron_core::Result;
use iron_geom::Document;

/// Reads USDC and USDZ through [`iron_cad::usd`].
pub struct UsdBinaryImporter;

impl Importer for UsdBinaryImporter {
    fn format(&self) -> Format {
        Format::UsdBinary
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let name = context.object_name();
        if !bytes.starts_with(b"PK") {
            return iron_cad::usd::read_usdc(bytes, &name);
        }
        match iron_cad::usd::read_usdz(bytes, &name)? {
            UsdzContent::Document(document) => Ok(document),
            UsdzContent::Text(text) => {
                let mut document = UsdaImporter.read(&text, context)?;
                document.record("import_usdz", "the package's root layer is USDA text");
                Ok(document)
            }
        }
    }
}
