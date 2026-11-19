//! USD binary files: the USDC layer ("crate") and the USDZ package, read onto
//! `iron_geom::Document`.
//!
//! This is a port of the reading half of cadmpeg-codec-usd 0.6.12
//! (Apache-2.0, https://github.com/cadmpeg/cadmpeg) that produces meshes and
//! materials: the crate's sections, its value representations and its
//! integer and LZ4 compression, the USDZ package, composition of a layer's
//! own prims, transforms, meshes and `UsdPreviewSurface` materials. Its
//! writer, its text grammar, its B-rep (`BrepArray`) schema, its physics and
//! PhysX readers and its loss reports are left out. Each module's
//! documentation names the cadmpeg files it follows and what it changes, as
//! Apache-2.0 section 4(b) asks.
//!
//! The document matches what `iron-formats`' `usda.rs` makes of the same
//! stage (one `Mesh` per `Mesh` prim, the stage's up axis and unit as the
//! frame) and adds what a crate usually carries: the `Xform` hierarchy as
//! scene nodes with their transforms, normals, texture coordinates and
//! display colours as mesh attributes, and `UsdPreviewSurface` materials,
//! bound through `material:binding` or, per face, through `GeomSubset`s into
//! the `names::MATERIAL` attribute.
//!
//! # Entry points
//!
//! - [`read_usdc`]: a crate, to a document.
//! - [`read_usdz`]: a package. Its root layer, the first member, is a crate
//!   (a document) or text (`#usda`), which this crate has no reader for: the
//!   bytes come back for the text reader to take.
//!
//! # Limits
//!
//! Counts are checked against the bytes that follow them, every table and
//! array is charged to a budget of 1 GiB before it is allocated, an LZ4 block
//! is never expanded past the size its integers can need, nesting is bounded,
//! and a layer may name at most 2^20 prims once references are followed. A
//! file that exceeds a limit is an error, not a panic.
//!
//! # Modules
//!
//! - [`cursor`]: checked reads, the memory budget.
//! - [`framing`]: USD's chunked LZ4 framing over `iron_codec::lz4`.
//! - [`integers`]: the compressed integer coding.
//! - [`sections`]: the table of contents and the structural tables.
//! - [`value`]: value representations.
//! - [`stage`]: prims composed from their specs.
//! - [`xform`]: transform ops.
//! - [`mesh`]: meshes and their primvars.
//! - [`material`]: preview-surface materials.
//! - [`build`]: the document.

mod build;
mod cursor;
mod framing;
mod integers;
mod material;
mod mesh;
mod sections;
mod stage;
mod value;
mod xform;

#[cfg(test)]
mod testkit;
#[cfg(test)]
mod tests;

use cursor::Budget;
use iron_codec::zip::ZipArchive;
use iron_core::{IronError, Location, Result};
use iron_geom::Document;

/// The most bytes a member of a package may inflate to.
const MAX_MEMBER: usize = 1 << 30;

/// What the root layer of a USDZ package is.
#[derive(Debug)]
#[allow(clippy::large_enum_variant)] // the document is what callers want; boxing it is no gain
pub enum UsdzContent {
    /// The root layer is a crate, read into a document.
    Document(Document<f64>),
    /// The root layer is text (`.usda`): its bytes, for the text reader.
    Text(Vec<u8>),
}

/// Reads the USDC layer in `bytes` into a document.
///
/// The stage's own up axis and unit set the document's frame. `name` is the
/// file's name, for the provenance.
pub fn read_usdc(bytes: &[u8], name: &str) -> Result<Document<f64>> {
    build::read_layer(bytes, name, "", &Budget::new())
}

/// Reads the USDZ package in `bytes`: the root layer, which is its first
/// member, and the texture paths relative to it.
pub fn read_usdz(bytes: &[u8], name: &str) -> Result<UsdzContent> {
    let refuse = |what: String| IronError::parse("usdz", Location::Unknown, what);
    let zip = ZipArchive::new(bytes).map_err(|e| refuse(format!("not a package: {e}")))?;
    let root = zip
        .entries()
        .filter(|e| !e.is_dir())
        .min_by_key(|e| e.local_header_offset())
        .ok_or_else(|| refuse("the package has no member".to_owned()))?;
    let lower = root.name.to_ascii_lowercase();
    if ![".usda", ".usdc", ".usd"]
        .iter()
        .any(|ext| lower.ends_with(ext))
    {
        return Err(refuse(format!(
            "the first member `{}` is not a layer",
            root.name
        )));
    }
    let layer = zip
        .read(root, MAX_MEMBER)
        .map_err(|e| refuse(format!("member `{}`: {e}", root.name)))?;
    if layer.starts_with(b"PXR-USDC") {
        let dir = root.name.rsplit_once('/').map_or("", |(dir, _)| dir);
        let label = if name.is_empty() {
            root.name.as_str()
        } else {
            name
        };
        build::read_layer(&layer, label, dir, &Budget::new()).map(UsdzContent::Document)
    } else if layer.starts_with(b"#usda") || layer.starts_with(b"#sdf") {
        Ok(UsdzContent::Text(layer))
    } else {
        Err(refuse(format!(
            "the first member `{}` is not a USD layer",
            root.name
        )))
    }
}
