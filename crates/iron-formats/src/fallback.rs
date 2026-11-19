//! The bridge for ported CAD readers that have only been checked against
//! hand-built or test-suite files: when the engine's own reader refuses a file
//! and the `native-cad` feature is on, cadmpeg's decoder is offered it, and the
//! document's provenance says so. Each use goes once real files have been
//! through the port, and the whole module goes with cadmpeg.

use crate::format::Format;
use crate::registry::ImportContext;
use iron_core::{IronError, Result};
use iron_geom::Document;

/// `port`'s result, or cadmpeg's reading of the file if the port refused it.
/// When both refuse, the port's reason is reported: it is the reader of
/// record. `operation` names the provenance record (`import_sat`, ...).
pub(crate) fn port_or_cadmpeg(
    format: Format,
    operation: &str,
    bytes: &[u8],
    context: &ImportContext,
    port: Result<Document<f64>>,
) -> Result<Document<f64>> {
    match port {
        Ok(document) => Ok(document),
        Err(refused) => cadmpeg(format, operation, bytes, context, refused),
    }
}

#[cfg(feature = "native-cad")]
fn cadmpeg(
    format: Format,
    operation: &str,
    bytes: &[u8],
    context: &ImportContext,
    refused: IronError,
) -> Result<Document<f64>> {
    use crate::registry::Importer;
    match crate::cad::CadImporter::new(format).read(bytes, context) {
        Ok(mut document) => {
            document.record(
                operation,
                format!(
                    "the engine's {} reader refused the file ({refused}); read by cadmpeg",
                    format.name()
                ),
            );
            Ok(document)
        }
        Err(_) => Err(refused),
    }
}

#[cfg(not(feature = "native-cad"))]
fn cadmpeg(
    _format: Format,
    _operation: &str,
    _bytes: &[u8],
    _context: &ImportContext,
    refused: IronError,
) -> Result<Document<f64>> {
    Err(refused)
}
