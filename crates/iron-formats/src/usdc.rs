//! Binary USD: the crate format (`.usdc`, and `.usd` files that are binary)
//! and USDZ packages, read through the engine's own port of cadmpeg's decoder,
//! [`iron_cad::usd`].
//!
//! The document matches what [`crate::usda`] gives for the same stage: one mesh
//! per Mesh prim, the Xform hierarchy, `metersPerUnit` and `upAxis` as the
//! frame, preview-surface materials and per-face subset bindings. A package
//! whose root layer is text is read by the USDA reader. Read only.
//!
//! ## Textures in a package
//!
//! A material's texture paths name members of the package, resolved against
//! the root layer's directory. [`UsdBinaryImporter::read_with_images`] gives
//! each path that names a member the way [`crate::gltf`] gives an embedded
//! image: the material's reference becomes `embedded:<n>`
//! ([`crate::gltf::embedded_reference`]) and the still-encoded bytes come back
//! as entry `n` of the returned [`EmbeddedImage`] list, so a viewer needs no
//! second look inside the zip. A path with no member keeps its path, and the
//! provenance says so. [`Importer::read`] returns the same document.

use crate::format::Format;
use crate::gltf::{EmbeddedImage, embedded_reference, sniff_mime};
use crate::registry::{ImportContext, Importer};
use crate::usda::UsdaImporter;
use iron_cad::usd::UsdzContent;
use iron_codec::zip::{ZipArchive, ZipEntry};
use iron_core::Result;
use iron_geom::Document;
use std::collections::HashMap;

/// The most bytes one texture member may inflate to.
const MAX_IMAGE: usize = 256 << 20;
/// The most bytes of texture members copied out of a package.
const MAX_IMAGES_TOTAL: usize = 1 << 30;

/// Reads USDC and USDZ through [`iron_cad::usd`].
pub struct UsdBinaryImporter;

/// The root layer of a package: its first member, as `iron_cad::usd` takes it.
fn root_member<'z>(zip: &'z ZipArchive<'_>) -> Option<&'z ZipEntry> {
    zip.entries()
        .filter(|e| !e.is_dir())
        .min_by_key(|e| e.local_header_offset())
}

impl UsdBinaryImporter {
    /// Reads `bytes` and returns the images its materials use, still encoded.
    ///
    /// Material texture slots that name a member of a `.usdz` package read
    /// `embedded:<i>` for entry `i` of the returned list. A crate or a text
    /// layer outside a package has no members, so its texture paths stay as
    /// they are and the list is empty.
    pub fn read_with_images(
        &self,
        bytes: &[u8],
        context: &ImportContext,
    ) -> Result<(Document<f64>, Vec<EmbeddedImage>)> {
        let name = context.object_name();
        if !bytes.starts_with(b"PK") {
            return Ok((iron_cad::usd::read_usdc(bytes, &name)?, Vec::new()));
        }
        let zip = ZipArchive::new(bytes).ok();
        let mut document = match iron_cad::usd::read_usdz(bytes, &name)? {
            UsdzContent::Document(document) => document,
            UsdzContent::Text(text) => {
                let dir = zip
                    .as_ref()
                    .and_then(root_member)
                    .and_then(|root| root.name.rsplit_once('/'))
                    .map_or("", |(dir, _)| dir);
                let mut document = UsdaImporter.read_in(&text, context, dir)?;
                document.record("import_usdz", "the package's root layer is USDA text");
                document
            }
        };
        let images = match &zip {
            Some(zip) => embed_textures(&mut document, zip),
            None => Vec::new(),
        };
        Ok((document, images))
    }
}

/// The mime type of image member `name`: the bytes' signature, or for the
/// formats it does not know, the file's extension.
fn image_mime(name: &str, data: &[u8]) -> String {
    let sniffed = sniff_mime(data);
    if sniffed != "application/octet-stream" {
        return sniffed.to_owned();
    }
    let ext = name.rsplit_once('.').map_or("", |(_, e)| e);
    match ext.to_ascii_lowercase().as_str() {
        "exr" => "image/x-exr",
        "hdr" => "image/vnd.radiance",
        "tga" => "image/x-tga",
        "bmp" => "image/bmp",
        "tif" | "tiff" => "image/tiff",
        "gif" => "image/gif",
        _ => sniffed,
    }
    .to_owned()
}

/// Replaces every texture path of `document` that names a member of `zip` with
/// `embedded:<n>`, and returns the members, in the order they were first used.
fn embed_textures(document: &mut Document<f64>, zip: &ZipArchive<'_>) -> Vec<EmbeddedImage> {
    let mut images: Vec<EmbeddedImage> = Vec::new();
    // Each path once, whether it was found, so a shared image is one entry.
    let mut seen: HashMap<String, Option<usize>> = HashMap::new();
    let mut missing: Vec<String> = Vec::new();
    let mut unreadable: Vec<String> = Vec::new();
    let mut total = 0usize;
    for material in &mut document.materials {
        for path in material.textures.values_mut() {
            let found = match seen.get(path.as_str()) {
                Some(found) => *found,
                None => {
                    let found = match zip.by_name(path).filter(|e| !e.is_dir()) {
                        None => {
                            missing.push(path.clone());
                            None
                        }
                        Some(entry) => {
                            let budget = MAX_IMAGE.min(MAX_IMAGES_TOTAL.saturating_sub(total));
                            match zip.read(entry, budget) {
                                Ok(data) => {
                                    total += data.len();
                                    images.push(EmbeddedImage {
                                        name: Some(entry.name.clone()),
                                        mime_type: image_mime(&entry.name, &data),
                                        bytes: data,
                                    });
                                    Some(images.len() - 1)
                                }
                                Err(e) => {
                                    unreadable.push(format!("{path} ({e})"));
                                    None
                                }
                            }
                        }
                    };
                    seen.insert(path.clone(), found);
                    found
                }
            };
            if let Some(index) = found {
                *path = embedded_reference(index);
            }
        }
    }
    let note = |list: &[String]| {
        let shown: Vec<&str> = list.iter().take(5).map(String::as_str).collect();
        format!(
            "{}{}",
            shown.join(", "),
            if list.len() > 5 { ", ..." } else { "" }
        )
    };
    if !images.is_empty() {
        document.record(
            "import_usdz",
            format!(
                "{} texture image(s) from the package, referenced as embedded:<n>",
                images.len()
            ),
        );
    }
    if !missing.is_empty() {
        document.record(
            "import_usdz",
            format!(
                "{} texture path(s) name no member of the package and are left as paths: {}",
                missing.len(),
                note(&missing)
            ),
        );
    }
    if !unreadable.is_empty() {
        document.record(
            "import_usdz",
            format!(
                "{} texture member(s) could not be read and are left as paths: {}",
                unreadable.len(),
                note(&unreadable)
            ),
        );
    }
    images
}

impl Importer for UsdBinaryImporter {
    fn format(&self) -> Format {
        Format::UsdBinary
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        self.read_with_images(bytes, context)
            .map(|(document, _)| document)
    }
}

#[cfg(test)]
mod tests;
