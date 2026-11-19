//! ACIS files (`.sat`, `.sab`, `.smt`, `.smb`) read into an
//! `iron_geom::Document`: one B-rep node per body, in millimetres.
//!
//! Follows cadmpeg-codec-sat 0.6.12 `lib.rs` (the codec entry point: detect a
//! stream, decode its records, build the model) and reads the way
//! `iron-formats`' `cad.rs` presents what cadmpeg decodes. The decoding itself
//! is [`crate::acis`]; this module builds the document.
//!
//! Changes from cadmpeg and from `cad.rs`:
//!
//! - The output is the engine's own B-rep, not a mesh: nodes carry
//!   `GeometryRef::Brep` as the STEP reader's do, and the tessellator meshes
//!   them. Faces carry their colour as a material index.
//! - Coordinates are put in millimetres at read time by the header's scale
//!   (millimetres per unit), so the document frame is `CAD_MM`.
//! - Colours are taken as sRGB and stored linear, as `cad.rs` stores cadmpeg's.
//!   A body with no closed shell is drawn two-sided.
//! - What was not read is counted in the document's provenance.

use crate::acis::{self, Decoded};
use iron_core::{CoordinateFrame, Result};
use iron_geom::Document;

/// How many skipped-record kinds to copy into the provenance before
/// summarising.
const SKIPPED_RECORDED: usize = 25;

/// Read SAT, SAB, SMT or SMB bytes into a document.
pub fn read(bytes: &[u8], name: &str) -> Result<Document<f64>> {
    let Decoded {
        header,
        model,
        unread,
    } = acis::decode(bytes).map_err(|d| acis::refuse("sat", d))?;
    let base = if name.is_empty() { "sat" } else { name };

    let mut doc = Document::new(CoordinateFrame::CAD_MM);
    doc.metadata.insert(
        "cad_format".into(),
        if header.binary { "sab" } else { "sat" }.into(),
    );
    doc.metadata
        .insert("acis_version".into(), header.version.to_string());
    if let Some(p) = &header.product {
        doc.metadata.insert("acis_product".into(), p.clone());
    }
    if let Some(v) = &header.product_version {
        doc.metadata
            .insert("acis_product_version".into(), v.clone());
    }

    let notes = model.notes;
    let skipped = model.skipped;
    let added = acis::add_bodies(&mut doc, model.bodies, base, None)?;
    doc.record(
        "import_sat",
        format!(
            "read by iron-cad (a port of cadmpeg 0.6.12's ACIS reader); save format {}{}; unit {} mm{}; {} bod{}, {} face(s), {} open drawn two-sided{}",
            header.version,
            if header.asm { " (ASM)" } else { "" },
            header.mm_per_unit,
            if header.unit_declared {
                ""
            } else {
                " (none declared: millimetres assumed)"
            },
            added.bodies,
            if added.bodies == 1 { "y" } else { "ies" },
            added.faces,
            added.open_bodies,
            if unread > 0 {
                format!("; {unread} byte(s) after the terminator not read")
            } else {
                String::new()
            },
        ),
    );
    if !skipped.is_empty() {
        let list: Vec<String> = skipped
            .iter()
            .take(SKIPPED_RECORDED)
            .map(|(k, n)| format!("{k} x{n}"))
            .collect();
        let more = skipped.len().saturating_sub(SKIPPED_RECORDED);
        doc.record(
            "import_sat_skipped",
            format!(
                "record types not read: {}{}",
                list.join(", "),
                if more > 0 {
                    format!(", and {more} more")
                } else {
                    String::new()
                }
            ),
        );
    }
    for (text, n) in notes.iter().take(SKIPPED_RECORDED) {
        doc.record("import_sat_skipped", format!("{text} (x{n})"));
    }
    if notes.len() > SKIPPED_RECORDED {
        doc.record(
            "import_sat_skipped",
            format!(
                "... and {} more kinds of note",
                notes.len() - SKIPPED_RECORDED
            ),
        );
    }
    Ok(doc)
}
