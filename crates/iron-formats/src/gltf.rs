//! glTF 2.0, in both the JSON and binary containers.
//!
//! glTF is the closest thing to a universal runtime format: Blender, Unreal,
//! Unity, Omniverse, Isaac Sim, every browser and every asset pipeline read it.
//! It is also the only widely supported format in this engine's list that
//! carries a real scene graph, instancing, PBR materials *and* a declared unit
//! (metres) at the same time — which makes it the natural interchange target
//! whenever the destination is a renderer or a simulator rather than a CAD
//! kernel.
//!
//! ## Structure
//!
//! The JSON is an index of *accessors*, each of which describes how to read a
//! typed array out of a byte range of a buffer. Positions, normals, texture
//! coordinates and indices are all accessors, so almost all of the reader is one
//! accessor decoder and a little plumbing. The decoder implements the whole of
//! the accessor model: interleaved views, sparse substitution, normalised
//! integers, and the column padding of small matrices.
//!
//! ## The coordinate frame is not negotiable
//!
//! glTF specifies Y-up, right-handed, metres, and — unusually — means it. So an
//! imported document is stamped with [`CoordinateFrame::GLTF`] and an exported
//! one is converted into it. That conversion is where the engine earns its keep:
//! sending a Z-up millimetre CAD part to a Y-up metre runtime is exactly the
//! trip that otherwise produces a model lying on its side at a thousand times
//! its size.
//!
//! ## What is read and written
//!
//! | glTF | Document | |
//! |---|---|---|
//! | node hierarchy, TRS or matrix | scene nodes | both ways |
//! | a mesh used by several nodes | one mesh, several nodes | both ways — instancing survives |
//! | `TRIANGLES`, `TRIANGLE_STRIP`, `TRIANGLE_FAN` | triangle mesh | strips and fans are unrolled on read |
//! | `POINTS` | point cloud | both ways |
//! | `NORMAL`, `TANGENT`, `TEXCOORD_n`, `COLOR_n` | `normal`, `tangent`, `uv`/`uvN`, `color`/`colorN` | both ways |
//! | `_NAME` application attributes | attribute `NAME` | both ways |
//! | per-primitive materials | per-node or per-face material | both ways |
//! | metallic-roughness PBR, alpha mode, texture URIs | [`Material`] | both ways |
//! | `KHR_materials_emissive_strength`, `KHR_materials_ior`, `KHR_mesh_quantization` | folded into the values | both ways |
//! | `KHR_materials_unlit` | material extra `unlit` = `true` | both ways |
//! | `extras` on nodes and materials | metadata / extras | both ways |
//!
//! Corner- and face-domain attributes — an OBJ's UV seams, flat normals, a
//! solver's per-face result — have no direct glTF equivalent, so the writer
//! splits vertices where the values differ rather than dropping the data.
//!
//! ## What is not, and why
//!
//! Everything below is reported in the document's provenance when a file
//! contains it, never dropped silently.
//!
//! - **Lines** (`LINES`, `LINE_LOOP`, `LINE_STRIP`). The document's curves are
//!   NURBS without scene identity, so a line primitive has nowhere to be placed.
//! - **Skins, animations, morph targets, cameras.** This engine moves vertices
//!   by optimisation, not by rig; `JOINTS_n` and `WEIGHTS_n` mean nothing
//!   without the skin they index.
//! - **Embedded images in the document.** [`Material`] holds texture
//!   *references*, and the document has nowhere to keep pixels. An image beside
//!   the file keeps its relative path and is written back out. An image carried
//!   inside the file (a GLB buffer view, or a `data:` URI) is referred to as
//!   `embedded:<glTF image index>`, and its still-encoded bytes are returned
//!   alongside the document by [`GltfImporter::read_with_images`]. The writer
//!   does not re-embed them.
//! - **Compression extensions** (Draco, meshopt). A file that *requires* one is
//!   refused by name, because reading it without would not fail: the compressed
//!   accessors carry no buffer view, which the specification defines as zeros,
//!   so every vertex would arrive at the origin.

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{
    CoordinateFrame, EntityId, IronError, Location, Mat4, Quat, Result, Transform, Vec2, Vec3, Vec4,
};
use iron_geom::attribute::{AttributeData, AttributeSet, Domain, names};
use iron_geom::{Document, GeometryRef, Material, Mesh, Node, PointCloud};
use serde_json::{Map, Value, json};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

/// The four bytes a GLB file begins with.
const GLB_MAGIC: &[u8; 4] = b"glTF";
const CHUNK_JSON: u32 = 0x4E4F_534A;
const CHUNK_BIN: u32 = 0x004E_4942;

/// The most elements an accessor may declare while carrying no data.
///
/// Every other accessor is bounded by the buffer it reads from — the bytes have
/// to exist. A view-less accessor is defined to read as zeros, so it names a
/// size the file does not back, and nothing else limits it.
///
/// 2^24 matches the ceilings `iron-encode` already uses for sample counts and
/// grid cells. A mesh with more than sixteen million vertices is not going to
/// arrive as an accessor with no buffer; it will arrive with one, and be
/// checked against it.
const MAX_IMPLIED_ELEMENTS: usize = 16_777_216;

/// The most *values* a view-less accessor may imply: four per element, so a
/// `MAT4` cannot use the element limit to ask for sixteen times as much.
const MAX_IMPLIED_VALUES: usize = 4 * MAX_IMPLIED_ELEMENTS;

/// The deepest node hierarchy the reader will build.
///
/// Real scenes are a few dozen levels deep at most. The limit exists because
/// placing a node costs its depth — `Scene::world_transform` walks to the root —
/// so a file nesting a hundred thousand nodes, each holding a triangle, makes
/// every later operation on the scene quadratic in the file's size.
const MAX_NODE_DEPTH: usize = 1024;

/// Extensions this reader implements. A file *requiring* anything else is
/// refused; one merely *using* something else is read, with the omission
/// recorded.
const SUPPORTED_EXTENSIONS: &[&str] = &[
    "KHR_materials_emissive_strength",
    "KHR_materials_ior",
    "KHR_materials_unlit",
    "KHR_mesh_quantization",
    "KHR_texture_transform",
];

const TARGET_ARRAY_BUFFER: u32 = 34962;
const TARGET_ELEMENT_ARRAY_BUFFER: u32 = 34963;

fn bad(detail: impl Into<String>) -> IronError {
    IronError::parse("gltf", Location::Unknown, detail)
}

/// A JSON number as an index or count, refusing what does not fit in `usize`
/// rather than truncating it.
fn json_usize(value: &Value) -> Option<usize> {
    value.as_u64().and_then(|n| usize::try_from(n).ok())
}

/// glTF component type codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ComponentType {
    I8,
    U8,
    I16,
    U16,
    U32,
    F32,
}

impl ComponentType {
    fn from_code(code: u64) -> Option<Self> {
        Some(match code {
            5120 => Self::I8,
            5121 => Self::U8,
            5122 => Self::I16,
            5123 => Self::U16,
            5125 => Self::U32,
            5126 => Self::F32,
            _ => return None,
        })
    }

    fn size(self) -> usize {
        match self {
            Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::U32 | Self::F32 => 4,
        }
    }

    fn read(self, bytes: &[u8], at: usize) -> f64 {
        let s = &bytes[at..at + self.size()];
        match self {
            Self::I8 => s[0] as i8 as f64,
            Self::U8 => s[0] as f64,
            Self::I16 => i16::from_le_bytes([s[0], s[1]]) as f64,
            Self::U16 => u16::from_le_bytes([s[0], s[1]]) as f64,
            Self::U32 => u32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f64,
            Self::F32 => f32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f64,
        }
    }

    /// Whether `normalized` may be set on this type. The specification allows
    /// it only on 8- and 16-bit integers.
    fn normalizable(self) -> bool {
        matches!(self, Self::I8 | Self::U8 | Self::I16 | Self::U16)
    }

    /// The specification's integer-to-float mapping for normalised data.
    /// Signed types clamp at -1 because the most negative value has no
    /// positive counterpart.
    fn normalize(self, raw: f64) -> f64 {
        match self {
            Self::I8 => (raw / 127.0).max(-1.0),
            Self::U8 => raw / 255.0,
            Self::I16 => (raw / 32767.0).max(-1.0),
            Self::U16 => raw / 65535.0,
            Self::U32 | Self::F32 => raw,
        }
    }

    fn is_unsigned_integer(self) -> bool {
        matches!(self, Self::U8 | Self::U16 | Self::U32)
    }
}

/// Where each component of one element sits, in bytes from its start.
struct Layout {
    element: usize,
    offsets: Vec<usize>,
}

/// The byte layout of an accessor element.
///
/// Vectors are packed. Matrices are stored column by column with every column
/// starting on a four-byte boundary, which only matters for `MAT2` and `MAT3`
/// of 8- and 16-bit components — rare, and silently misread by any decoder
/// that treats a matrix as a long vector.
fn layout(kind: &str, component: ComponentType) -> Option<Layout> {
    let (columns, rows) = match kind {
        "SCALAR" => (1, 1),
        "VEC2" => (1, 2),
        "VEC3" => (1, 3),
        "VEC4" => (1, 4),
        "MAT2" => (2, 2),
        "MAT3" => (3, 3),
        "MAT4" => (4, 4),
        _ => return None,
    };
    let size = component.size();
    let column_bytes = if columns > 1 {
        (rows * size).div_ceil(4) * 4
    } else {
        rows * size
    };
    let offsets = (0..columns)
        .flat_map(|c| (0..rows).map(move |r| c * column_bytes + r * size))
        .collect();
    Some(Layout {
        element: columns * column_bytes,
        offsets,
    })
}

/// A decoded accessor: `width` values per element, stored flat.
///
/// Flat rather than a `Vec` per element, which is what this replaced: that cost
/// one heap allocation per vertex on every attribute of every import.
struct Rows {
    values: Vec<f64>,
    width: usize,
}

impl Rows {
    fn len(&self) -> usize {
        self.values.len() / self.width.max(1)
    }

    fn vec2s(&self) -> Vec<Vec2<f64>> {
        self.values
            .chunks_exact(self.width)
            .map(|r| Vec2::new(r[0], r[1]))
            .collect()
    }

    fn vec3s(&self) -> Vec<Vec3<f64>> {
        self.values
            .chunks_exact(self.width)
            .map(|r| Vec3::new(r[0], r[1], r[2]))
            .collect()
    }

    /// As RGBA or a tangent: a three-wide accessor gets `w = 1`.
    fn vec4s(&self) -> Vec<Vec4<f64>> {
        self.values
            .chunks_exact(self.width)
            .map(|r| Vec4::new(r[0], r[1], r[2], r.get(3).copied().unwrap_or(1.0)))
            .collect()
    }

    fn into_attribute(self) -> AttributeData<f64> {
        match self.width {
            1 => AttributeData::Scalar(self.values),
            2 => AttributeData::Vec2(self.vec2s()),
            3 => AttributeData::Vec3(self.vec3s()),
            _ => AttributeData::Vec4(self.vec4s()),
        }
    }
}

/// Reads glTF (JSON) and GLB (binary).
pub struct GltfImporter {
    /// Whether to expect the binary container.
    pub binary: bool,
}

impl GltfImporter {
    pub fn json() -> Self {
        Self { binary: false }
    }

    pub fn glb() -> Self {
        Self { binary: true }
    }
}

/// An image stored inside a glTF file, still encoded.
///
/// Returned by [`GltfImporter::read_with_images`]. No decoding happens here:
/// `bytes` is the PNG or JPEG exactly as the file holds it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EmbeddedImage {
    /// The image's `name`, if the file gave one.
    pub name: Option<String>,
    /// `image/png`, `image/jpeg`, ... From the file's `mimeType`, the `data:`
    /// header, or failing both, the bytes' own signature.
    pub mime_type: String,
    /// The encoded image.
    pub bytes: Vec<u8>,
}

/// The texture reference a material uses for glTF image `index` when that
/// image is embedded in the file.
pub fn embedded_reference(index: usize) -> String {
    format!("embedded:{index}")
}

/// The image index in an `embedded:<n>` texture reference.
pub fn parse_embedded_reference(reference: &str) -> Option<usize> {
    reference.strip_prefix("embedded:")?.parse().ok()
}

pub(crate) fn sniff_mime(bytes: &[u8]) -> &'static str {
    if bytes.starts_with(b"\x89PNG") {
        "image/png"
    } else if bytes.starts_with(&[0xFF, 0xD8]) {
        "image/jpeg"
    } else if bytes.len() > 12 && &bytes[0..4] == b"RIFF" && &bytes[8..12] == b"WEBP" {
        "image/webp"
    } else {
        "application/octet-stream"
    }
}

/// One image's embedded bytes, if the image is embedded.
///
/// `budget` is how many more bytes may be copied out of the buffers. Images
/// may share a buffer view, and a file of thousands of image entries naming
/// one large view would otherwise copy it thousands of times. A legitimate
/// file's images occupy distinct bytes, so the buffers' total size is a bound
/// it never reaches; past it, the image is left unread.
fn embedded_image(assets: &Assets, image: &Value, budget: &mut usize) -> Option<EmbeddedImage> {
    let name = image["name"].as_str().map(str::to_string);
    let declared = image["mimeType"].as_str().map(str::to_string);
    let (bytes, header_mime) = if let Some(uri) = image["uri"].as_str() {
        let rest = uri.strip_prefix("data:")?;
        let (header, payload) = rest.split_once(',')?;
        let mime = header.split(';').next().filter(|m| !m.is_empty());
        let bytes = if header.ends_with(";base64") {
            decode_base64(payload)?
        } else {
            percent_decode_bytes(payload)
        };
        (bytes, mime.map(str::to_string))
    } else {
        let view = assets.json.pointer(&format!(
            "/bufferViews/{}",
            json_usize(&image["bufferView"])?
        ))?;
        let buffer = assets.buffers.get(json_usize(&view["buffer"])?)?;
        let start = match view.get("byteOffset") {
            None => 0,
            Some(v) => json_usize(v)?,
        };
        let end = start.checked_add(json_usize(&view["byteLength"])?)?;
        let slice = buffer.get(start..end)?;
        *budget = budget.checked_sub(slice.len())?;
        (slice.to_vec(), None)
    };
    let mime_type = declared
        .or(header_mime)
        .unwrap_or_else(|| sniff_mime(&bytes).to_string());
    Some(EmbeddedImage {
        name,
        mime_type,
        bytes,
    })
}

/// Split a GLB into its JSON and binary chunks.
fn split_glb(bytes: &[u8]) -> Result<(Value, Option<Vec<u8>>)> {
    if bytes.len() < 12 || &bytes[0..4] != GLB_MAGIC {
        return Err(IronError::parse(
            "glb",
            Location::Byte(0),
            "the file does not begin with the glTF magic",
        ));
    }
    let version = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
    if version != 2 {
        return Err(IronError::refused(format!(
            "this is a version {version} GLB container; only version 2, which carries glTF 2.0, is read"
        )));
    }
    let total = u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]) as usize;
    if total > bytes.len() {
        return Err(IronError::parse(
            "glb",
            Location::Byte(8),
            format!(
                "the header declares {total} bytes but the file is {}",
                bytes.len()
            ),
        ));
    }

    let mut at = 12usize;
    let mut json = None;
    let mut binary = None;
    let mut first = true;

    while at + 8 <= total {
        let length =
            u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]) as usize;
        let kind = u32::from_le_bytes([bytes[at + 4], bytes[at + 5], bytes[at + 6], bytes[at + 7]]);
        at += 8;
        let end = at
            .checked_add(length)
            .filter(|end| *end <= bytes.len())
            .ok_or_else(|| {
                IronError::parse(
                    "glb",
                    Location::Byte(at),
                    "a chunk claims to extend past the end of the file",
                )
            })?;
        if first && kind != CHUNK_JSON {
            return Err(IronError::parse(
                "glb",
                Location::Byte(at - 8),
                "the first chunk must be the JSON chunk",
            ));
        }
        first = false;
        let data = &bytes[at..end];
        match kind {
            CHUNK_JSON => {
                json = Some(
                    serde_json::from_slice::<Value>(data)
                        .map_err(|e| IronError::Json(format!("the GLB's JSON chunk: {e}")))?,
                );
            }
            // Only the first binary chunk is defined; later ones are skipped
            // like any other unknown chunk.
            CHUNK_BIN if binary.is_none() => binary = Some(data.to_vec()),
            // Unknown chunk types must be skipped, per the specification.
            _ => {}
        }
        // Chunks are padded to a four-byte boundary.
        at = end.div_ceil(4) * 4;
    }

    let json = json
        .ok_or_else(|| IronError::parse("glb", Location::Unknown, "the file has no JSON chunk"))?;
    Ok((json, binary))
}

/// Decode standard base64, for `data:` buffer URIs.
fn decode_base64(text: &str) -> Option<Vec<u8>> {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut lookup = [255u8; 256];
    for (i, c) in TABLE.iter().enumerate() {
        lookup[*c as usize] = i as u8;
    }

    let mut out = Vec::with_capacity(text.len() / 4 * 3);
    let mut accumulator = 0u32;
    let mut bits = 0u32;
    for byte in text.bytes() {
        if byte == b'=' || byte.is_ascii_whitespace() {
            continue;
        }
        let value = lookup[byte as usize];
        if value == 255 {
            return None;
        }
        accumulator = (accumulator << 6) | value as u32;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((accumulator >> bits) as u8);
        }
    }
    Some(out)
}

/// Encode standard base64.
fn encode_base64(bytes: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let b = [
            chunk[0],
            *chunk.get(1).unwrap_or(&0),
            *chunk.get(2).unwrap_or(&0),
        ];
        let triple = ((b[0] as u32) << 16) | ((b[1] as u32) << 8) | b[2] as u32;
        for i in 0..4 {
            if i <= chunk.len() {
                out.push(TABLE[((triple >> (18 - i * 6)) & 0x3F) as usize] as char);
            } else {
                out.push('=');
            }
        }
    }
    out
}

/// The buffers, byte views and accessors of one file.
struct Assets {
    json: Value,
    buffers: Vec<Vec<u8>>,
}

impl Assets {
    /// Decode one accessor.
    fn accessor(&self, index: usize) -> Result<Rows> {
        let accessor = self
            .json
            .pointer(&format!("/accessors/{index}"))
            .ok_or_else(|| IronError::not_found("accessor", index))?;

        let count = json_usize(&accessor["count"])
            .ok_or_else(|| bad(format!("accessor {index} has no valid count")))?;
        let kind = accessor["type"].as_str().unwrap_or("SCALAR");
        let component = accessor["componentType"]
            .as_u64()
            .and_then(ComponentType::from_code)
            .ok_or_else(|| {
                bad(format!(
                    "accessor {index} has an unrecognised componentType"
                ))
            })?;
        let layout = layout(kind, component)
            .ok_or_else(|| bad(format!("accessor {index} has unrecognised type `{kind}`")))?;
        let width = layout.offsets.len();
        let normalized = accessor["normalized"].as_bool().unwrap_or(false);
        if normalized && !component.normalizable() {
            return Err(bad(format!(
                "accessor {index} is marked normalized, which the specification allows only for 8- and 16-bit integers"
            )));
        }

        let mut values = match accessor.get("bufferView").filter(|v| !v.is_null()) {
            // A view-less accessor reads as zeros, which the specification
            // defines and which several exporters rely on — sparse accessors
            // most of all.
            //
            // It is also the one accessor path with nothing to bound it. Every
            // other one is checked against its buffer, because the data has to
            // come from somewhere; a view-less accessor declares elements it
            // does not carry, so the count stands alone.
            //
            // Measured before this check existed: a 231-byte glTF declaring
            // 500,000,000 VEC3 elements and no bufferView took **132 seconds**
            // to be refused, and was refused for an unrelated reason.
            None => {
                if count > MAX_IMPLIED_ELEMENTS || count.saturating_mul(width) > MAX_IMPLIED_VALUES
                {
                    return Err(bad(format!(
                        "accessor {index} declares {count} elements with no bufferView, \
                         above the {MAX_IMPLIED_ELEMENTS} limit for data a file does not carry"
                    )));
                }
                vec![0.0; count * width]
            }
            Some(view) => {
                let view = view.as_u64().ok_or_else(|| {
                    bad(format!(
                        "accessor {index} has a bufferView that is not an index"
                    ))
                })?;
                let offset = accessor["byteOffset"].as_u64().unwrap_or(0);
                self.read_view(index, view, offset, count, &layout, component, true)?
            }
        };

        if let Some(sparse) = accessor.get("sparse").filter(|s| s.is_object()) {
            self.apply_sparse(index, sparse, count, &layout, component, &mut values)?;
        }
        if normalized {
            for v in &mut values {
                *v = component.normalize(*v);
            }
        }
        Ok(Rows { values, width })
    }

    /// Read `count` elements from a buffer view, bounded by the view *and* by
    /// the buffer, with every offset computed in checked arithmetic.
    #[allow(clippy::too_many_arguments)]
    fn read_view(
        &self,
        owner: usize,
        view_index: u64,
        extra_offset: u64,
        count: usize,
        layout: &Layout,
        component: ComponentType,
        strided: bool,
    ) -> Result<Vec<f64>> {
        let view = self
            .json
            .pointer(&format!("/bufferViews/{view_index}"))
            .ok_or_else(|| IronError::not_found("bufferView", view_index))?;
        let buffer_index = json_usize(&view["buffer"])
            .ok_or_else(|| bad(format!("bufferView {view_index} names no buffer")))?;
        let buffer = self
            .buffers
            .get(buffer_index)
            .ok_or_else(|| IronError::not_found("buffer", buffer_index))?;

        let view_offset = match view.get("byteOffset") {
            None => 0,
            Some(v) => json_usize(v)
                .ok_or_else(|| bad(format!("bufferView {view_index} has an invalid byteOffset")))?,
        };
        let view_length = json_usize(&view["byteLength"])
            .ok_or_else(|| bad(format!("bufferView {view_index} has no byteLength")))?;
        let extra = usize::try_from(extra_offset)
            .map_err(|_| bad(format!("accessor {owner} has an invalid byteOffset")))?;

        // A non-zero stride means the data is interleaved with other
        // attributes — very common in exported assets, and silently wrong to
        // ignore.
        let stride = if strided {
            json_usize(&view["byteStride"]).unwrap_or(0)
        } else {
            0
        };
        let stride = if stride == 0 { layout.element } else { stride };
        if stride < layout.element {
            return Err(bad(format!(
                "bufferView {view_index} has a byteStride of {stride}, shorter than the {}-byte elements accessor {owner} reads from it",
                layout.element
            )));
        }

        let span = if count == 0 {
            0
        } else {
            (count - 1)
                .checked_mul(stride)
                .and_then(|n| n.checked_add(layout.element))
                .ok_or_else(|| {
                    bad(format!(
                        "accessor {owner} declares {count} elements, more than any buffer can hold"
                    ))
                })?
        };
        let fits_view = extra
            .checked_add(span)
            .is_some_and(|end| end <= view_length);
        let fits_buffer = view_offset
            .checked_add(view_length)
            .is_some_and(|end| end <= buffer.len());
        if !fits_view || !fits_buffer {
            return Err(IronError::parse(
                "gltf",
                Location::Byte(view_offset.saturating_add(extra)),
                format!(
                    "accessor {owner} needs {span} bytes at offset {extra} of bufferView {view_index}, \
                     which is {view_length} bytes at offset {view_offset} of a {}-byte buffer",
                    buffer.len()
                ),
            ));
        }

        let start = view_offset + extra;
        let mut values = Vec::with_capacity(count * layout.offsets.len());
        for row in 0..count {
            let base = start + row * stride;
            for offset in &layout.offsets {
                values.push(component.read(buffer, base + offset));
            }
        }
        Ok(values)
    }

    /// Substitute a sparse accessor's values into its base.
    ///
    /// Ignoring `sparse` is the easy mistake: the base reads perfectly well, so
    /// the file loads, and the substituted values — usually the ones that make
    /// a morph target or a corrected mesh differ from its default — are simply
    /// not there.
    fn apply_sparse(
        &self,
        owner: usize,
        sparse: &Value,
        count: usize,
        layout: &Layout,
        component: ComponentType,
        values: &mut [f64],
    ) -> Result<()> {
        let n = json_usize(&sparse["count"])
            .ok_or_else(|| bad(format!("accessor {owner} has a sparse block with no count")))?;
        if n == 0 || n > count {
            return Err(bad(format!(
                "accessor {owner} substitutes {n} sparse values into {count} elements"
            )));
        }
        let indices = &sparse["indices"];
        let index_type = indices["componentType"]
            .as_u64()
            .and_then(ComponentType::from_code)
            .filter(|c| c.is_unsigned_integer())
            .ok_or_else(|| {
                bad(format!(
                    "accessor {owner}'s sparse indices are not an unsigned integer type"
                ))
            })?;
        let index_view = indices["bufferView"].as_u64().ok_or_else(|| {
            bad(format!(
                "accessor {owner}'s sparse indices have no bufferView"
            ))
        })?;
        let positions = self.read_view(
            owner,
            index_view,
            indices["byteOffset"].as_u64().unwrap_or(0),
            n,
            &Layout {
                element: index_type.size(),
                offsets: vec![0],
            },
            index_type,
            false,
        )?;

        let replacement = &sparse["values"];
        let value_view = replacement["bufferView"].as_u64().ok_or_else(|| {
            bad(format!(
                "accessor {owner}'s sparse values have no bufferView"
            ))
        })?;
        let substitutes = self.read_view(
            owner,
            value_view,
            replacement["byteOffset"].as_u64().unwrap_or(0),
            n,
            layout,
            component,
            false,
        )?;

        let width = layout.offsets.len();
        for (k, at) in positions.iter().enumerate() {
            let at = *at as usize;
            if at >= count {
                return Err(bad(format!(
                    "accessor {owner} has a sparse index {at} past its {count} elements"
                )));
            }
            values[at * width..(at + 1) * width]
                .copy_from_slice(&substitutes[k * width..(k + 1) * width]);
        }
        Ok(())
    }

    /// An accessor that a semantic requires to have one of `widths`
    /// components per element.
    fn typed(&self, index: usize, semantic: &str, widths: &[usize]) -> Result<Rows> {
        let rows = self.accessor(index)?;
        if !widths.contains(&rows.width) {
            let wanted: Vec<String> = widths.iter().map(usize::to_string).collect();
            return Err(bad(format!(
                "{semantic} uses accessor {index}, which has {} component(s) per element; {semantic} needs {}",
                rows.width,
                wanted.join(" or ")
            )));
        }
        Ok(rows)
    }

    /// An index accessor: scalar, unsigned, not normalised.
    fn indices(&self, index: usize) -> Result<Vec<u32>> {
        let accessor = self
            .json
            .pointer(&format!("/accessors/{index}"))
            .ok_or_else(|| IronError::not_found("accessor", index))?;
        let unsigned = accessor["componentType"]
            .as_u64()
            .and_then(ComponentType::from_code)
            .is_some_and(ComponentType::is_unsigned_integer);
        if !unsigned
            || accessor["type"].as_str() != Some("SCALAR")
            || accessor["normalized"].as_bool() == Some(true)
        {
            return Err(bad(format!(
                "accessor {index} is used for indices but is not unsigned integer scalars"
            )));
        }
        Ok(self
            .accessor(index)?
            .values
            .into_iter()
            .map(|v| v as u32)
            .collect())
    }
}

/// Refuse what is not glTF 2.x.
fn check_version(json: &Value) -> Result<()> {
    let version = json["asset"]["version"].as_str().ok_or_else(|| {
        bad("the document has no asset.version, which every glTF 2.0 file carries")
    })?;
    let parse = |text: &str| -> Option<(u32, u32)> {
        let mut parts = text.split('.');
        Some((parts.next()?.parse().ok()?, parts.next()?.parse().ok()?))
    };
    let (major, _) = parse(version)
        .ok_or_else(|| bad(format!("asset.version `{version}` is not MAJOR.MINOR")))?;
    if major != 2 {
        return Err(IronError::refused(format!(
            "this is glTF {version}; only glTF 2.x is read, and 1.0 is a different format rather than an older edition of this one"
        )));
    }
    if let Some(minimum) = json["asset"]["minVersion"].as_str()
        && parse(minimum).is_some_and(|v| v > (2, 0))
    {
        return Err(IronError::refused(format!(
            "the file needs a reader for glTF {minimum} or later; this one implements 2.0"
        )));
    }
    Ok(())
}

/// Refuse a file that requires an extension this reader does not implement,
/// and return the ones it merely uses, for the record.
fn check_extensions(json: &Value) -> Result<Vec<String>> {
    let listed = |key: &str| -> Vec<String> {
        json[key]
            .as_array()
            .map(|a| {
                a.iter()
                    .filter_map(Value::as_str)
                    .map(str::to_string)
                    .collect()
            })
            .unwrap_or_default()
    };
    let missing: Vec<String> = listed("extensionsRequired")
        .into_iter()
        .filter(|e| !SUPPORTED_EXTENSIONS.contains(&e.as_str()))
        .collect();
    if !missing.is_empty() {
        return Err(IronError::refused(format!(
            "the file requires {}, which this reader does not implement. Reading it anyway would not \
             fail loudly — a Draco- or meshopt-compressed mesh, for one, would arrive with every \
             vertex at the origin — so it is refused",
            missing.join(", ")
        )));
    }
    Ok(listed("extensionsUsed")
        .into_iter()
        .filter(|e| !SUPPORTED_EXTENSIONS.contains(&e.as_str()))
        .collect())
}

/// Resolve every buffer: the GLB's binary chunk, a data URI, or a file beside
/// the document.
fn resolve_buffers(
    json: &Value,
    binary: bool,
    mut embedded: Option<Vec<u8>>,
    context: &ImportContext,
) -> Result<Vec<Vec<u8>>> {
    let mut buffers = Vec::new();
    for (i, buffer) in json["buffers"].as_array().into_iter().flatten().enumerate() {
        match buffer["uri"].as_str() {
            // Only the first buffer of a GLB may omit its URI; it is the
            // binary chunk.
            None if binary && i == 0 => buffers.push(embedded.take().unwrap_or_default()),
            None => {
                return Err(bad(format!(
                    "buffer {i} has no uri, which only the first buffer of a GLB may omit"
                )));
            }
            Some(uri) if uri.starts_with("data:") => {
                let (header, payload) = uri.split_once(',').unwrap_or((uri, ""));
                if !header.ends_with(";base64") {
                    return Err(bad(format!("buffer {i} has a data URI that is not base64")));
                }
                buffers.push(decode_base64(payload).ok_or_else(|| {
                    bad(format!(
                        "buffer {i} has a data URI that is not valid base64"
                    ))
                })?);
            }
            Some(uri) => {
                let decoded = percent_decode(uri);
                buffers.push(context.sidecar(&decoded).map_err(|e| {
                    IronError::refused(format!(
                        "buffer {i} refers to `{decoded}`, which could not be read: {e}"
                    ))
                })?);
            }
        }
    }
    Ok(buffers)
}

/// glTF attribute semantics, as engine attribute names.
fn uv_name(set: u32) -> String {
    if set == 0 {
        names::UV.to_string()
    } else {
        format!("{}{set}", names::UV)
    }
}

fn color_name(set: u32) -> String {
    if set == 0 {
        names::COLOR.to_string()
    } else {
        format!("{}{set}", names::COLOR)
    }
}

/// The set number in `uv`, `uv1`, `color2`..., if `name` is one.
fn set_number(name: &str, stem: &str) -> Option<u32> {
    let rest = name.strip_prefix(stem)?;
    if rest.is_empty() {
        Some(0)
    } else if rest.bytes().all(|b| b.is_ascii_digit()) {
        rest.parse().ok().filter(|n| *n > 0)
    } else {
        None
    }
}

/// Whether an engine attribute name is one the writer maps to a glTF semantic,
/// so that an application attribute spelled the same keeps its underscore.
fn is_semantic_name(name: &str) -> bool {
    name == names::NORMAL
        || name == names::TANGENT
        || set_number(name, names::UV).is_some()
        || set_number(name, names::COLOR).is_some()
}

/// Read a primitive's vertex attributes. Returns the attributes and the
/// semantics present but not read.
fn read_attributes(
    assets: &Assets,
    attributes: &Value,
    vertices: usize,
) -> Result<(AttributeSet<f64>, BTreeSet<String>)> {
    let mut set = AttributeSet::new();
    let mut unread = BTreeSet::new();
    let Some(map) = attributes.as_object() else {
        return Ok((set, unread));
    };

    for (key, accessor) in map {
        if key == "POSITION" {
            continue;
        }
        let index = json_usize(accessor)
            .ok_or_else(|| bad(format!("attribute {key} does not name an accessor")))?;
        let parsed_set =
            |prefix: &str| key.strip_prefix(prefix).and_then(|n| n.parse::<u32>().ok());

        let (name, widths, colour): (String, &[usize], bool) = if key == "NORMAL" {
            (names::NORMAL.into(), &[3], false)
        } else if key == "TANGENT" {
            (names::TANGENT.into(), &[4], false)
        } else if let Some(n) = parsed_set("TEXCOORD_") {
            (uv_name(n), &[2], false)
        } else if let Some(n) = parsed_set("COLOR_") {
            (color_name(n), &[3, 4], true)
        } else if let Some(custom) = key.strip_prefix('_').filter(|c| !c.is_empty()) {
            // Application-specific attributes carry a leading underscore in
            // glTF; the engine's own names do not. One underscore is removed,
            // and the writer adds one, so the mapping is a bijection — except
            // that a name which would collide with a semantic keeps it.
            let name = if is_semantic_name(custom) {
                key.clone()
            } else {
                custom.to_string()
            };
            (name, &[1, 2, 3, 4], false)
        } else {
            // JOINTS_n and WEIGHTS_n index a skin this engine does not model.
            unread.insert(key.clone());
            continue;
        };

        let rows = assets.typed(index, key, widths)?;
        if rows.len() != vertices {
            return Err(bad(format!(
                "attribute {key} has {} values for {vertices} vertices",
                rows.len()
            )));
        }
        let data = if colour {
            AttributeData::Vec4(rows.vec4s())
        } else {
            rows.into_attribute()
        };
        set.set(name, Domain::Vertex, data);
    }
    Ok((set, unread))
}

/// Turn a primitive's index list into triangles.
///
/// Strips and fans follow the specification's own formulas, which keep a
/// consistent winding: a strip alternates which pair it swaps, and getting that
/// wrong turns every second triangle inside out. Triangles with a repeated
/// index are dropped from strips and fans — there they are restart joints, not
/// geometry — and counted. Plain triangle lists are kept as written.
fn assemble(mode: u64, list: &[u32]) -> (Vec<u32>, usize) {
    let mut out = Vec::with_capacity(list.len().saturating_mul(3));
    let mut dropped = 0;
    let mut push = |t: [u32; 3], out: &mut Vec<u32>| {
        if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] {
            dropped += 1;
        } else {
            out.extend_from_slice(&t);
        }
    };
    match mode {
        5 => {
            for i in 0..list.len().saturating_sub(2) {
                let t = if i % 2 == 0 {
                    [list[i], list[i + 1], list[i + 2]]
                } else {
                    [list[i], list[i + 2], list[i + 1]]
                };
                push(t, &mut out);
            }
        }
        6 => {
            for i in 0..list.len().saturating_sub(2) {
                push([list[i + 1], list[i + 2], list[0]], &mut out);
            }
        }
        _ => {
            for t in list.as_chunks::<3>().0 {
                out.extend_from_slice(t);
            }
        }
    }
    (out, dropped)
}

/// Look up a material's texture slot. `None` when the slot is empty;
/// `Some(None)` when it names an image this document cannot hold a reference
/// to — one embedded in the file.
fn texture_uri(json: &Value, images: &[Option<String>], info: &Value) -> Option<Option<String>> {
    let texture = json.pointer(&format!("/textures/{}", json_usize(&info["index"])?))?;
    let source = json_usize(&texture["source"]).or_else(|| {
        // Image-format extensions (WebP, KTX2) name their source inside.
        texture["extensions"]
            .as_object()?
            .values()
            .find_map(|e| json_usize(&e["source"]))
    });
    Some(source.and_then(|s| images.get(s).cloned().flatten()))
}

fn read_material(
    json: &Value,
    images: &[Option<String>],
    entry: &Value,
    index: usize,
    embedded_images: &mut usize,
) -> Material {
    let mut material = Material::named(
        entry["name"]
            .as_str()
            .map(str::to_string)
            .unwrap_or_else(|| format!("material{index}")),
    );

    // Anything the file carried for the application, first, so that the
    // values this reader interprets win a name clash.
    if let Some(extras) = entry["extras"].as_object() {
        for (k, v) in extras {
            let text = v
                .as_str()
                .map(str::to_string)
                .unwrap_or_else(|| v.to_string());
            material.extras.insert(k.clone(), text);
        }
    }

    // A factor the file leaves out takes the glTF default, 1 for all three, not
    // the engine's own material defaults.
    let pbr = &entry["pbrMetallicRoughness"];
    material.base_color = [1.0; 4];
    if let Some(color) = pbr["baseColorFactor"].as_array() {
        for (k, v) in color.iter().take(4).enumerate() {
            material.base_color[k] = v.as_f64().unwrap_or(1.0) as f32;
        }
    }
    material.metallic = pbr["metallicFactor"].as_f64().unwrap_or(1.0) as f32;
    material.roughness = pbr["roughnessFactor"].as_f64().unwrap_or(1.0) as f32;
    if let Some(emissive) = entry["emissiveFactor"].as_array() {
        for (k, v) in emissive.iter().take(3).enumerate() {
            material.emissive[k] = v.as_f64().unwrap_or(0.0) as f32;
        }
    }
    // Core glTF caps emissive at 1; the extension carries the multiplier that
    // makes a light-emitting surface brighter than white. The engine's value is
    // the product, so it is folded in here and split back out by the writer.
    let extensions = &entry["extensions"];
    if let Some(strength) =
        extensions["KHR_materials_emissive_strength"]["emissiveStrength"].as_f64()
    {
        for e in &mut material.emissive {
            *e *= strength as f32;
        }
    }
    if let Some(ior) = extensions["KHR_materials_ior"]["ior"].as_f64() {
        material.ior = ior as f32;
    }
    if extensions["KHR_materials_unlit"].is_object() {
        material.extras.insert("unlit".into(), "true".into());
    }
    material.double_sided = entry["doubleSided"].as_bool().unwrap_or(false);

    // The engine reads a material whose alpha is below 1 and that names no mode
    // as blended, as every other format means it; a glTF file that says OPAQUE
    // (the default) over such an alpha keeps saying so.
    match entry["alphaMode"].as_str() {
        Some(mode @ ("MASK" | "BLEND")) => {
            material.extras.insert("alpha_mode".into(), mode.into());
        }
        _ if material.base_color[3] < 1.0 => {
            material.extras.insert("alpha_mode".into(), "OPAQUE".into());
        }
        _ => {}
    }
    if entry["alphaMode"].as_str() == Some("MASK") {
        let cutoff = entry["alphaCutoff"].as_f64().unwrap_or(0.5);
        material
            .extras
            .insert("alpha_cutoff".into(), cutoff.to_string());
    }

    let slots = [
        ("base_color", &pbr["baseColorTexture"]),
        ("metallic_roughness", &pbr["metallicRoughnessTexture"]),
        ("normal", &entry["normalTexture"]),
        ("occlusion", &entry["occlusionTexture"]),
        ("emissive", &entry["emissiveTexture"]),
    ];
    for (slot, info) in slots {
        if !info.is_object() {
            continue;
        }
        match texture_uri(json, images, info) {
            Some(Some(uri)) => {
                material.textures.insert(slot.into(), uri);
            }
            Some(None) => *embedded_images += 1,
            None => {}
        }
        if let Some(set) = info["texCoord"].as_u64().filter(|n| *n != 0) {
            material
                .extras
                .insert(format!("{slot}_texcoord"), set.to_string());
        }
        // KHR_texture_transform's offset, rotation, scale and texCoord, kept as
        // the extension's own JSON so a viewer can apply it and the writer can
        // put it back unchanged.
        let transform = &info["extensions"]["KHR_texture_transform"];
        if transform.is_object() {
            material
                .extras
                .insert(format!("{slot}_transform"), transform.to_string());
        }
    }
    if let Some(scale) = entry["normalTexture"]["scale"]
        .as_f64()
        .filter(|s| *s != 1.0)
    {
        material
            .extras
            .insert("normal_scale".into(), scale.to_string());
    }
    if let Some(strength) = entry["occlusionTexture"]["strength"]
        .as_f64()
        .filter(|s| *s != 1.0)
    {
        material
            .extras
            .insert("occlusion_strength".into(), strength.to_string());
    }
    material
}

/// Whether a mesh's primitives are one vertex set drawn in several parts:
/// identical attribute accessors, every part a triangle mode, no morph targets.
fn shares_vertices(list: &[Value]) -> bool {
    list.len() > 1
        && json_usize(&list[0]["attributes"]["POSITION"]).is_some()
        && list.iter().all(|p| {
            matches!(p["mode"].as_u64().unwrap_or(4), 4..=6)
                && p["attributes"] == list[0]["attributes"]
                && p["targets"].as_array().is_none_or(Vec::is_empty)
        })
}

/// Read primitives that share their vertices as one mesh, with each face
/// tagged by the material its primitive used — `-1` where it named none, which
/// is the convention the OBJ reader already follows.
fn read_shared(
    assets: &Assets,
    list: &[Value],
    name: &str,
    document: &mut Document<f64>,
    omitted: &mut Omissions,
) -> Result<Primitive> {
    let first = &list[0];
    let position_accessor = json_usize(&first["attributes"]["POSITION"])
        .ok_or_else(|| bad(format!("mesh `{name}` has no POSITION")))?;
    let positions = assets.typed(position_accessor, "POSITION", &[3])?.vec3s();
    let (attributes, unread) = read_attributes(assets, &first["attributes"], positions.len())?;
    omitted.unread_attributes.extend(unread);

    let mut triangles = Vec::new();
    let mut face_material = Vec::new();
    for primitive in list {
        let mode = primitive["mode"].as_u64().unwrap_or(4);
        let indices = match json_usize(&primitive["indices"]) {
            Some(i) => assets.indices(i)?,
            None => (0..positions.len() as u32).collect(),
        };
        let (part, degenerate) = assemble(mode, &indices);
        omitted.degenerate += degenerate;
        let material = json_usize(&primitive["material"]).map_or(-1, |m| m as i64);
        face_material.extend(std::iter::repeat_n(material, part.len() / 3));
        triangles.extend(part);
    }

    let mut mesh = Mesh::from_triangles(positions, triangles);
    mesh.name = name.to_string();
    mesh.attributes = attributes;
    mesh.attributes.set(
        names::MATERIAL,
        Domain::Face,
        AttributeData::Int(face_material),
    );
    mesh.validate()?;
    Ok(Primitive {
        geometry: GeometryRef::Mesh(document.add_mesh(mesh)),
        material: json_usize(&first["material"]),
    })
}

/// One primitive, read: what it became, and which material it asked for.
struct Primitive {
    geometry: GeometryRef,
    material: Option<usize>,
}

/// What a file contained that the document does not hold, for the record.
#[derive(Default)]
struct Omissions {
    lines: usize,
    morph_targets: usize,
    degenerate: usize,
    embedded_images: usize,
    revisited_nodes: usize,
    unread_attributes: BTreeSet<String>,
    notes: Vec<String>,
}

impl Importer for GltfImporter {
    fn format(&self) -> Format {
        if self.binary {
            Format::Glb
        } else {
            Format::Gltf
        }
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        self.read_with_images(bytes, context).map(|(doc, _)| doc)
    }
}

impl GltfImporter {
    /// Read the document and the images the file embeds.
    ///
    /// The second value is indexed by glTF image index: `Some` for an image
    /// stored in a buffer view or a `data:` URI, `None` for one referenced by
    /// file path (which the material keeps as a relative path). A material
    /// texture slot refers to entry `i` as `"embedded:<i>"`.
    #[allow(clippy::type_complexity)]
    pub fn read_with_images(
        &self,
        bytes: &[u8],
        context: &ImportContext,
    ) -> Result<(Document<f64>, Vec<Option<EmbeddedImage>>)> {
        let (json, embedded) = if self.binary {
            split_glb(bytes)?
        } else {
            (
                serde_json::from_slice::<Value>(bytes)
                    .map_err(|e| IronError::Json(format!("the glTF document: {e}")))?,
                None,
            )
        };

        check_version(&json)?;
        let unread_extensions = check_extensions(&json)?;
        let buffers = resolve_buffers(&json, self.binary, embedded, context)?;
        let assets = Assets { json, buffers };
        let json = &assets.json;
        let mut document = Document::new(CoordinateFrame::GLTF);
        let mut omitted = Omissions::default();

        // Images: a URI beside the file is a reference the document can keep;
        // an image inside the file's own buffers is not.
        let mut budget: usize = assets.buffers.iter().map(Vec::len).sum();
        let embedded_images: Vec<Option<EmbeddedImage>> = json["images"]
            .as_array()
            .into_iter()
            .flatten()
            .map(|image| embedded_image(&assets, image, &mut budget))
            .collect();
        let images: Vec<Option<String>> = json["images"]
            .as_array()
            .into_iter()
            .flatten()
            .enumerate()
            .map(|(i, image)| {
                if embedded_images[i].is_some() {
                    Some(embedded_reference(i))
                } else {
                    image["uri"]
                        .as_str()
                        .filter(|u| !u.starts_with("data:"))
                        .map(percent_decode)
                }
            })
            .collect();

        let mut material_ids = Vec::new();
        for (i, entry) in json["materials"]
            .as_array()
            .into_iter()
            .flatten()
            .enumerate()
        {
            let material = read_material(json, &images, entry, i, &mut omitted.embedded_images);
            material_ids.push(document.add_material(material));
        }

        // Meshes. A glTF mesh is a list of primitives, each of which is what
        // this engine calls a mesh (or a point cloud); they are kept separate
        // because each has its own material.
        let mut mesh_primitives: Vec<Vec<Primitive>> = Vec::new();
        for (mesh_index, entry) in json["meshes"].as_array().into_iter().flatten().enumerate() {
            let base_name = entry["name"]
                .as_str()
                .map(str::to_string)
                .unwrap_or_else(|| format!("mesh{mesh_index}"));
            let list = entry["primitives"]
                .as_array()
                .map(Vec::as_slice)
                .unwrap_or(&[]);
            let mut placed = Vec::new();

            // Primitives that share every vertex attribute are one surface
            // split by material — what this writer emits for a per-face
            // material, and a common layout elsewhere. Read as separate
            // meshes, each would carry a full copy of the shared vertices,
            // most of them unused.
            if shares_vertices(list) {
                let merged = read_shared(&assets, list, &base_name, &mut document, &mut omitted)?;
                mesh_primitives.push(vec![merged]);
                continue;
            }

            for (p, primitive) in list.iter().enumerate() {
                let name = if list.len() > 1 {
                    format!("{base_name}_{p}")
                } else {
                    base_name.clone()
                };
                let mode = primitive["mode"].as_u64().unwrap_or(4);
                match mode {
                    0 | 4 | 5 | 6 => {}
                    1..=3 => {
                        omitted.lines += 1;
                        continue;
                    }
                    other => {
                        omitted.notes.push(format!(
                            "primitive {p} of `{base_name}` declares mode {other}, which glTF does not define, and was skipped"
                        ));
                        continue;
                    }
                }
                let Some(position_accessor) = json_usize(&primitive["attributes"]["POSITION"])
                else {
                    omitted.notes.push(format!(
                        "primitive {p} of `{base_name}` has no POSITION and was skipped"
                    ));
                    continue;
                };

                let positions = assets.typed(position_accessor, "POSITION", &[3])?.vec3s();
                let (attributes, unread) =
                    read_attributes(&assets, &primitive["attributes"], positions.len())?;
                omitted.unread_attributes.extend(unread);
                if primitive["targets"]
                    .as_array()
                    .is_some_and(|t| !t.is_empty())
                {
                    omitted.morph_targets += 1;
                }

                let geometry = if mode == 0 {
                    let mut cloud = PointCloud::from_points(positions).with_name(name);
                    cloud.attributes = attributes;
                    cloud.validate()?;
                    GeometryRef::PointCloud(document.add_cloud(cloud))
                } else {
                    let list: Vec<u32> = match json_usize(&primitive["indices"]) {
                        Some(i) => assets.indices(i)?,
                        // An unindexed primitive draws its vertices in order.
                        None => (0..positions.len() as u32).collect(),
                    };
                    let (triangles, degenerate) = assemble(mode, &list);
                    omitted.degenerate += degenerate;
                    let mut mesh = Mesh::from_triangles(positions, triangles);
                    mesh.name = name;
                    mesh.attributes = attributes;
                    mesh.validate()?;
                    GeometryRef::Mesh(document.add_mesh(mesh))
                };
                placed.push(Primitive {
                    geometry,
                    material: json_usize(&primitive["material"]),
                });
            }
            mesh_primitives.push(placed);
        }

        let nodes = json["nodes"].as_array().map(Vec::as_slice).unwrap_or(&[]);
        let roots = scene_roots(json, nodes, &mut omitted)?;
        build_nodes(
            &mut document,
            nodes,
            &roots,
            &mesh_primitives,
            &material_ids,
            &mut omitted,
        )?;

        // Geometry that no node references is still real; place it at the root
        // so an exporter does not silently write nothing.
        let placed: HashSet<EntityId> = document
            .scene
            .nodes
            .iter()
            .flat_map(|n| n.geometry.iter().map(|g| g.id()))
            .collect();
        let orphans: Vec<(GeometryRef, String)> = document
            .meshes
            .iter()
            .map(|m| (GeometryRef::Mesh(m.id), m.name.clone()))
            .chain(
                document
                    .clouds
                    .iter()
                    .map(|c| (GeometryRef::PointCloud(c.id), c.name.clone())),
            )
            .filter(|(g, _)| !placed.contains(&g.id()))
            .collect();
        for (geometry, name) in orphans {
            let mut node = Node::new(name);
            node.geometry.push(geometry);
            document.scene.add(node, None)?;
        }

        for key in ["generator", "copyright"] {
            if let Some(value) = json["asset"][key].as_str() {
                document.metadata.insert(key.into(), value.to_string());
            }
        }
        record_omissions(&mut document, json, omitted, unread_extensions);
        document.record(
            "import_gltf",
            format!(
                "{} mesh primitive(s), {} point primitive(s), {} node(s), {} material(s)",
                document.meshes.len(),
                document.clouds.len(),
                document.scene.len(),
                document.materials.len()
            ),
        );
        Ok((document, embedded_images))
    }
}

/// The nodes to start from: the default scene's, or every node nobody claims
/// as a child when the file has no scene.
fn scene_roots(json: &Value, nodes: &[Value], omitted: &mut Omissions) -> Result<Vec<usize>> {
    let scenes = json["scenes"].as_array().map(Vec::as_slice).unwrap_or(&[]);
    if scenes.is_empty() {
        // Without a scene, a node that is someone's child is not a root.
        // Treating every node as one — what this reader used to do — placed
        // each child twice: once under its parent and once on its own.
        let children: HashSet<usize> = nodes
            .iter()
            .flat_map(|n| n["children"].as_array().into_iter().flatten())
            .filter_map(json_usize)
            .collect();
        return Ok((0..nodes.len()).filter(|i| !children.contains(i)).collect());
    }

    // `scene` names the default. Without it, the specification leaves the
    // choice to the application; the first is the only defensible one.
    let chosen = match json.get("scene") {
        None => 0,
        Some(v) => json_usize(v).ok_or_else(|| bad("`scene` is not an index"))?,
    };
    let scene = scenes
        .get(chosen)
        .ok_or_else(|| IronError::not_found("scene", chosen))?;
    if scenes.len() > 1 {
        omitted.notes.push(format!(
            "the file holds {} scenes; scene {chosen} was read and the others were not",
            scenes.len()
        ));
    }
    scene["nodes"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|v| json_usize(v).ok_or_else(|| bad("a scene lists a node that is not an index")))
        .collect()
}

fn node_transform(entry: &Value) -> Transform<f64> {
    if let Some(matrix) = entry["matrix"].as_array() {
        let mut values = [0.0f64; 16];
        for (i, v) in matrix.iter().take(16).enumerate() {
            values[i] = v.as_f64().unwrap_or(0.0);
        }
        return Transform::from_mat4(&Mat4::from_column_major(values));
    }
    let read3 = |key: &str, fallback: Vec3<f64>| -> Vec3<f64> {
        entry[key]
            .as_array()
            .map(|a| {
                Vec3::new(
                    a.first().and_then(Value::as_f64).unwrap_or(fallback.x()),
                    a.get(1).and_then(Value::as_f64).unwrap_or(fallback.y()),
                    a.get(2).and_then(Value::as_f64).unwrap_or(fallback.z()),
                )
            })
            .unwrap_or(fallback)
    };
    let rotation = entry["rotation"]
        .as_array()
        .map(|a| {
            // glTF stores quaternions as (x, y, z, w), which is the order this
            // engine uses too — chosen for exactly this reason.
            Quat::new(
                a.first().and_then(Value::as_f64).unwrap_or(0.0),
                a.get(1).and_then(Value::as_f64).unwrap_or(0.0),
                a.get(2).and_then(Value::as_f64).unwrap_or(0.0),
                a.get(3).and_then(Value::as_f64).unwrap_or(1.0),
            )
        })
        .unwrap_or_else(Quat::identity);
    Transform {
        translation: read3("translation", Vec3::zero()),
        rotation,
        scale: read3("scale", Vec3::one()),
    }
}

/// Build the scene graph, iteratively.
///
/// This was recursive, and a 120-byte file whose two nodes listed each other as
/// children overflowed the stack — which is not an error a caller can catch,
/// but the end of the process, and of whatever host application had loaded the
/// plugin that called it. A node reached a second time is now skipped and
/// counted, which turns both a cycle and a node with two parents into a
/// forest, and depth is bounded by [`MAX_NODE_DEPTH`].
fn build_nodes(
    document: &mut Document<f64>,
    nodes: &[Value],
    roots: &[usize],
    mesh_primitives: &[Vec<Primitive>],
    material_ids: &[EntityId],
    omitted: &mut Omissions,
) -> Result<()> {
    let mut visited = vec![false; nodes.len()];
    // (glTF node, parent in the document, depth)
    let mut stack: Vec<(usize, Option<usize>, usize)> =
        roots.iter().rev().map(|r| (*r, None, 0)).collect();

    while let Some((index, parent, depth)) = stack.pop() {
        let entry = nodes
            .get(index)
            .ok_or_else(|| IronError::not_found("node", index))?;
        if visited[index] {
            omitted.revisited_nodes += 1;
            continue;
        }
        visited[index] = true;
        if depth >= MAX_NODE_DEPTH {
            return Err(bad(format!(
                "the node hierarchy is nested more than {MAX_NODE_DEPTH} levels deep"
            )));
        }

        let name = entry["name"]
            .as_str()
            .map(str::to_string)
            .unwrap_or_else(|| format!("node{index}"));
        let mut node = Node::new(name.clone());
        node.transform = node_transform(entry);
        if let Some(extras) = entry["extras"].as_object() {
            for (k, v) in extras {
                let text = v
                    .as_str()
                    .map(str::to_string)
                    .unwrap_or_else(|| v.to_string());
                node.metadata.insert(k.clone(), text);
            }
        }

        // Group the mesh's primitives by material. One material — the common
        // case — goes on the node itself. Several cannot, because a node has
        // one material; each group becomes a child node, so every primitive
        // keeps the material it was authored with instead of all of them
        // inheriting the first.
        let mut groups: Vec<(Option<EntityId>, Vec<GeometryRef>)> = Vec::new();
        if let Some(mesh) = json_usize(&entry["mesh"]).and_then(|m| mesh_primitives.get(m)) {
            for primitive in mesh {
                let material = primitive
                    .material
                    .and_then(|m| material_ids.get(m).copied());
                match groups.iter_mut().find(|(m, _)| *m == material) {
                    Some((_, list)) => list.push(primitive.geometry),
                    None => groups.push((material, vec![primitive.geometry])),
                }
            }
        }
        let split = groups.len() > 1;
        if !split && let Some((material, geometry)) = groups.pop() {
            node.material = material;
            node.geometry = geometry;
        }

        let placed = document.scene.add(node, parent)?;
        if split {
            for (k, (material, geometry)) in groups.into_iter().enumerate() {
                let mut part = Node::new(format!("{name}_{k}"));
                part.material = material;
                part.geometry = geometry;
                document.scene.add(part, Some(placed))?;
            }
        }

        let children: Vec<usize> = entry["children"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(json_usize)
            .collect();
        for child in children.into_iter().rev() {
            stack.push((child, Some(placed), depth + 1));
        }
    }
    Ok(())
}

fn record_omissions(
    document: &mut Document<f64>,
    json: &Value,
    omitted: Omissions,
    unread_extensions: Vec<String>,
) {
    let mut lines = omitted.notes;
    let count = |key: &str| json[key].as_array().map_or(0, Vec::len);
    if omitted.lines > 0 {
        lines.push(format!(
            "{} line primitive(s) skipped: the document has no placeable polyline geometry",
            omitted.lines
        ));
    }
    for (key, what) in [
        ("animations", "animation(s)"),
        ("skins", "skin(s)"),
        ("cameras", "camera(s)"),
    ] {
        if count(key) > 0 {
            lines.push(format!("{} {what} not read", count(key)));
        }
    }
    if omitted.morph_targets > 0 {
        lines.push(format!(
            "morph targets on {} primitive(s) not read; the base shape was",
            omitted.morph_targets
        ));
    }
    if !omitted.unread_attributes.is_empty() {
        let list: Vec<String> = omitted.unread_attributes.into_iter().collect();
        lines.push(format!("attributes not read: {}", list.join(", ")));
    }
    if omitted.embedded_images > 0 {
        lines.push(format!(
            "{} texture slot(s) name an image the file does not contain",
            omitted.embedded_images
        ));
    }
    if omitted.degenerate > 0 {
        lines.push(format!(
            "{} zero-area joint triangle(s) dropped while unrolling strips and fans",
            omitted.degenerate
        ));
    }
    if omitted.revisited_nodes > 0 {
        lines.push(format!(
            "{} node reference(s) skipped because the node had already been placed — a cycle or a second parent",
            omitted.revisited_nodes
        ));
    }
    if !unread_extensions.is_empty() {
        lines.push(format!(
            "extensions used but not read: {}",
            unread_extensions.join(", ")
        ));
    }
    for line in lines {
        document.record("import_gltf", line);
    }
}

/// Decode the percent-escapes a glTF URI may contain.
///
/// Works on bytes. The version this replaced sliced the `str` at `i + 1..i + 3`,
/// which panics when a `%` is followed by a multi-byte character — the slice
/// ends inside it.
fn percent_decode(text: &str) -> String {
    String::from_utf8_lossy(&percent_decode_bytes(text)).into_owned()
}

/// Percent-decode to raw bytes: a `data:` URI without `;base64` can carry
/// binary (`%89PNG...`), which a detour through UTF-8 would corrupt.
fn percent_decode_bytes(text: &str) -> Vec<u8> {
    let bytes = text.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%'
            && i + 3 <= bytes.len()
            && let Some(v) = std::str::from_utf8(&bytes[i + 1..i + 3])
                .ok()
                .and_then(|h| u8::from_str_radix(h, 16).ok())
        {
            out.push(v);
            i += 3;
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    out
}

/// Escape a relative reference for use as a glTF URI. Absolute URIs and data
/// URIs are passed through.
fn percent_encode(text: &str) -> String {
    if text.starts_with("data:") || text.contains("://") {
        return text.to_string();
    }
    let mut out = String::with_capacity(text.len());
    for byte in text.bytes() {
        if byte.is_ascii_alphanumeric() || b"-._~/".contains(&byte) {
            out.push(byte as char);
        } else {
            out.push_str(&format!("%{byte:02X}"));
        }
    }
    out
}

/// Writes glTF or GLB.
pub struct GltfExporter {
    pub binary: bool,
}

impl GltfExporter {
    pub fn json() -> Self {
        Self { binary: false }
    }

    pub fn glb() -> Self {
        Self { binary: true }
    }
}

/// The binary payload being assembled.
#[derive(Default)]
struct Payload {
    buffer: Vec<u8>,
    views: Vec<Value>,
    accessors: Vec<Value>,
}

fn accessor_type(width: usize) -> &'static str {
    match width {
        1 => "SCALAR",
        2 => "VEC2",
        3 => "VEC3",
        _ => "VEC4",
    }
}

impl Payload {
    fn view(&mut self, bytes: &[u8], target: u32) -> usize {
        // Accessor byte offsets must be aligned to their component size;
        // padding each view to four bytes satisfies every type used here.
        while !self.buffer.len().is_multiple_of(4) {
            self.buffer.push(0);
        }
        let offset = self.buffer.len();
        self.buffer.extend_from_slice(bytes);
        self.views.push(json!({
            "buffer": 0,
            "byteOffset": offset,
            "byteLength": bytes.len(),
            "target": target,
        }));
        self.views.len() - 1
    }

    /// Write `values` as `f32`, `width` per element. With `bounds`, record the
    /// per-component minimum and maximum — required on `POSITION`, and computed
    /// from the `f32` values actually stored, because a validator compares the
    /// declaration against those, not against the `f64` they came from.
    fn floats(&mut self, values: &[f64], width: usize, bounds: bool) -> usize {
        let mut bytes = Vec::with_capacity(values.len() * 4);
        let mut min = vec![f64::INFINITY; width];
        let mut max = vec![f64::NEG_INFINITY; width];
        for (i, v) in values.iter().enumerate() {
            let stored = *v as f32;
            bytes.extend_from_slice(&stored.to_le_bytes());
            let axis = i % width;
            min[axis] = min[axis].min(stored as f64);
            max[axis] = max[axis].max(stored as f64);
        }
        let view = self.view(&bytes, TARGET_ARRAY_BUFFER);
        let mut accessor = json!({
            "bufferView": view,
            "componentType": 5126,
            "count": values.len() / width,
            "type": accessor_type(width),
        });
        if bounds {
            accessor["min"] = json!(min);
            accessor["max"] = json!(max);
        }
        self.accessors.push(accessor);
        self.accessors.len() - 1
    }

    fn indices(&mut self, values: &[u32]) -> usize {
        let mut bytes = Vec::with_capacity(values.len() * 4);
        for i in values {
            bytes.extend_from_slice(&i.to_le_bytes());
        }
        let view = self.view(&bytes, TARGET_ELEMENT_ARRAY_BUFFER);
        self.accessors.push(json!({
            "bufferView": view,
            "componentType": 5125,
            "count": values.len(),
            "type": "SCALAR",
        }));
        self.accessors.len() - 1
    }
}

/// One attribute on its way out, flattened to `width` values per element of
/// its domain.
struct Channel {
    semantic: String,
    width: usize,
    domain: Domain,
    values: Vec<f64>,
}

fn numeric(data: &AttributeData<f64>) -> Option<(usize, Vec<f64>)> {
    Some(match data {
        AttributeData::Scalar(v) => (1, v.clone()),
        AttributeData::Vec2(v) => (2, v.iter().flat_map(|x| x.c).collect()),
        AttributeData::Vec3(v) => (3, v.iter().flat_map(|x| x.c).collect()),
        AttributeData::Vec4(v) => (4, v.iter().flat_map(|x| x.c).collect()),
        AttributeData::Int(_) | AttributeData::Bool(_) | AttributeData::Text(_) => return None,
    })
}

/// The attributes a primitive can carry, named as glTF names them.
///
/// `sizes` gives the element count of each domain, so an attribute whose length
/// disagrees with its domain is left out rather than read past its end.
fn channels(attributes: &AttributeSet<f64>, sizes: &[(Domain, usize)]) -> Vec<Channel> {
    let mut out = Vec::new();
    let mut uv_sets: BTreeMap<u32, Channel> = BTreeMap::new();
    let mut color_sets: BTreeMap<u32, Channel> = BTreeMap::new();

    for (name, attribute) in attributes.iter() {
        let Some(&(_, expected)) = sizes.iter().find(|(d, _)| *d == attribute.domain) else {
            continue;
        };
        let Some((width, values)) = numeric(&attribute.data) else {
            continue;
        };
        if values.len() != expected * width {
            continue;
        }
        let channel = |semantic: String| Channel {
            semantic,
            width,
            domain: attribute.domain,
            values: values.clone(),
        };
        match (name, width) {
            (n, 3) if n == names::NORMAL => out.push(channel("NORMAL".into())),
            (n, 4) if n == names::TANGENT => out.push(channel("TANGENT".into())),
            (n, 2) if set_number(n, names::UV).is_some() => {
                uv_sets.insert(
                    set_number(n, names::UV).unwrap_or(0),
                    channel(n.to_string()),
                );
            }
            (n, 3 | 4) if set_number(n, names::COLOR).is_some() => {
                color_sets.insert(
                    set_number(n, names::COLOR).unwrap_or(0),
                    channel(n.to_string()),
                );
            }
            (n, _) => out.push(channel(format!("_{n}"))),
        }
    }

    // TEXCOORD_n and COLOR_n must be numbered from zero without gaps. A set
    // that would break the run is written as an application attribute under
    // its own name instead, so it survives rather than invalidating the file.
    for (sets, prefix) in [(uv_sets, "TEXCOORD_"), (color_sets, "COLOR_")] {
        let mut next = 0;
        for (number, mut channel) in sets {
            if number == next {
                channel.semantic = format!("{prefix}{number}");
                next += 1;
            } else {
                channel.semantic = format!("_{}", channel.semantic);
            }
            out.push(channel);
        }
    }
    out
}

/// One primitive's worth of output: the attribute accessors, the index
/// accessor if any, the mode, and the material its faces asked for.
#[derive(Clone)]
struct Part {
    attributes: Value,
    indices: Option<usize>,
    mode: u32,
    material: Option<usize>,
    /// Whether `material` came from a per-face material attribute. If so it is
    /// authoritative, `None` included: a face that named no material keeps
    /// none, rather than inheriting the node's.
    from_faces: bool,
}

/// Write a mesh's data, once, however many nodes place it.
fn mesh_parts(payload: &mut Payload, source: &Mesh<f64>, material_count: usize) -> Vec<Part> {
    // glTF draws triangles; n-gons are fanned here rather than by the caller,
    // so a quad mesh exports correctly without ceremony.
    let mesh = source.triangulated();
    let corners = mesh.indices.len();
    let faces = corners / 3;
    if faces == 0 {
        return Vec::new();
    }
    let vertices = mesh.num_vertices();
    let channels = channels(
        &mesh.attributes,
        &[
            (Domain::Vertex, vertices),
            (Domain::Corner, corners),
            (Domain::Face, faces),
        ],
    );

    // glTF attributes are per vertex. A corner- or face-domain value — a UV
    // seam, a flat normal, a per-face field — has to become per vertex, which
    // means splitting each vertex once per distinct combination of values its
    // corners carry. Dropping such attributes, which this writer used to do,
    // lost every texture coordinate an OBJ had.
    let split = channels.iter().any(|c| c.domain != Domain::Vertex);
    let (positions, vertex_values, indices) = if !split {
        let positions: Vec<f64> = mesh.positions.iter().flat_map(|p| p.c).collect();
        let values: Vec<Vec<f64>> = channels.iter().map(|c| c.values.clone()).collect();
        (positions, values, mesh.indices.clone())
    } else {
        let mut seen: HashMap<Vec<u64>, u32> = HashMap::new();
        let mut positions = Vec::new();
        let mut values: Vec<Vec<f64>> = vec![Vec::new(); channels.len()];
        let mut indices = Vec::with_capacity(corners);
        for c in 0..corners {
            let v = mesh.indices[c] as usize;
            let element = |channel: &Channel| match channel.domain {
                Domain::Vertex => v,
                Domain::Corner => c,
                _ => c / 3,
            };
            let mut key = vec![v as u64];
            for channel in &channels {
                let e = element(channel);
                key.extend(
                    channel.values[e * channel.width..(e + 1) * channel.width]
                        .iter()
                        .map(|x| x.to_bits()),
                );
            }
            let next = positions.len() as u32 / 3;
            let index = *seen.entry(key).or_insert_with(|| {
                positions.extend_from_slice(&mesh.positions[v].c);
                for (k, channel) in channels.iter().enumerate() {
                    let e = element(channel);
                    values[k].extend_from_slice(
                        &channel.values[e * channel.width..(e + 1) * channel.width],
                    );
                }
                next
            });
            indices.push(index);
        }
        (positions, values, indices)
    };

    let mut attributes = json!({ "POSITION": payload.floats(&positions, 3, true) });
    for (channel, values) in channels.iter().zip(&vertex_values) {
        attributes[&channel.semantic] = json!(payload.floats(values, channel.width, false));
    }

    // A per-face material splits the mesh into one primitive per material,
    // sharing the vertex data.
    let face_material = mesh
        .attributes
        .get(names::MATERIAL)
        .filter(|a| a.domain == Domain::Face)
        .and_then(|a| a.data.as_ints())
        .filter(|m| m.len() == faces);
    let mut groups: Vec<(Option<usize>, Vec<u32>)> = Vec::new();
    for f in 0..faces {
        let material = face_material
            .map(|m| m[f])
            .filter(|i| *i >= 0 && (*i as usize) < material_count)
            .map(|i| i as usize);
        let triangle = &indices[f * 3..f * 3 + 3];
        match groups.iter_mut().find(|(m, _)| *m == material) {
            Some((_, list)) => list.extend_from_slice(triangle),
            None => groups.push((material, triangle.to_vec())),
        }
    }
    groups
        .into_iter()
        .map(|(material, list)| Part {
            attributes: attributes.clone(),
            indices: Some(payload.indices(&list)),
            mode: 4,
            material,
            from_faces: face_material.is_some(),
        })
        .collect()
}

fn cloud_parts(payload: &mut Payload, cloud: &PointCloud<f64>) -> Vec<Part> {
    if cloud.positions.is_empty() {
        return Vec::new();
    }
    let positions: Vec<f64> = cloud.positions.iter().flat_map(|p| p.c).collect();
    let mut attributes = json!({ "POSITION": payload.floats(&positions, 3, true) });
    for channel in channels(&cloud.attributes, &[(Domain::Vertex, cloud.len())]) {
        attributes[&channel.semantic] =
            json!(payload.floats(&channel.values, channel.width, false));
    }
    vec![Part {
        attributes,
        indices: None,
        mode: 0,
        material: None,
        from_faces: false,
    }]
}

/// Images and textures, one per distinct URI.
#[derive(Default)]
struct TextureTable {
    images: Vec<Value>,
    textures: Vec<Value>,
    by_uri: HashMap<String, usize>,
}

impl TextureTable {
    fn texture(&mut self, uri: &str) -> usize {
        if let Some(t) = self.by_uri.get(uri) {
            return *t;
        }
        self.images.push(json!({ "uri": percent_encode(uri) }));
        self.textures
            .push(json!({ "source": self.images.len() - 1 }));
        let t = self.textures.len() - 1;
        self.by_uri.insert(uri.to_string(), t);
        t
    }
}

/// Extras the writer turns back into glTF fields rather than passing through.
fn is_interpreted_extra(key: &str) -> bool {
    matches!(
        key,
        "alpha_mode" | "alpha_cutoff" | "normal_scale" | "occlusion_strength" | "unlit"
    ) || key.ends_with("_texcoord")
        || key.ends_with("_transform")
}

fn material_json(
    material: &Material,
    table: &mut TextureTable,
    used: &mut BTreeSet<&'static str>,
) -> Value {
    let mut transformed = false;
    let mut texture = |slot: &str| -> Option<Value> {
        let uri = material.textures.get(slot)?;
        // Pixels held by the source file are not in the document.
        if parse_embedded_reference(uri).is_some() {
            return None;
        }
        let mut info = json!({ "index": table.texture(uri) });
        if let Some(set) = material
            .extras
            .get(&format!("{slot}_texcoord"))
            .and_then(|s| s.parse::<u64>().ok())
        {
            info["texCoord"] = json!(set);
        }
        if let Some(transform) = material
            .extras
            .get(&format!("{slot}_transform"))
            .and_then(|s| serde_json::from_str::<Value>(s).ok())
            .filter(Value::is_object)
        {
            info["extensions"] = json!({ "KHR_texture_transform": transform });
            transformed = true;
        }
        Some(info)
    };

    let mut pbr = json!({
        "baseColorFactor": material.base_color,
        "metallicFactor": material.metallic,
        "roughnessFactor": material.roughness,
    });
    if let Some(info) = texture("base_color") {
        pbr["baseColorTexture"] = info;
    }
    if let Some(info) = texture("metallic_roughness") {
        pbr["metallicRoughnessTexture"] = info;
    }
    let mut out = json!({ "pbrMetallicRoughness": pbr });
    if !material.name.is_empty() {
        out["name"] = json!(material.name);
    }
    if material.double_sided {
        out["doubleSided"] = json!(true);
    }
    if let Some(mut info) = texture("normal") {
        if let Some(scale) = material
            .extras
            .get("normal_scale")
            .and_then(|s| s.parse::<f64>().ok())
        {
            info["scale"] = json!(scale);
        }
        out["normalTexture"] = info;
    }
    if let Some(mut info) = texture("occlusion") {
        if let Some(strength) = material
            .extras
            .get("occlusion_strength")
            .and_then(|s| s.parse::<f64>().ok())
        {
            info["strength"] = json!(strength);
        }
        out["occlusionTexture"] = info;
    }
    if let Some(info) = texture("emissive") {
        out["emissiveTexture"] = info;
    }

    // Core glTF caps each emissive component at 1. Brighter is written as a
    // factor and a strength, which multiply back to the engine's value.
    if transformed {
        used.insert("KHR_texture_transform");
    }
    let peak = material.emissive.iter().copied().fold(0.0f32, f32::max);
    let mut extensions = Map::new();
    if peak > 1.0 {
        let factor: Vec<f32> = material.emissive.iter().map(|e| e / peak).collect();
        out["emissiveFactor"] = json!(factor);
        extensions.insert(
            "KHR_materials_emissive_strength".into(),
            json!({ "emissiveStrength": peak }),
        );
        used.insert("KHR_materials_emissive_strength");
    } else if peak > 0.0 {
        out["emissiveFactor"] = json!(material.emissive);
    }
    if (material.ior - 1.5).abs() > 1e-6 {
        extensions.insert("KHR_materials_ior".into(), json!({ "ior": material.ior }));
        used.insert("KHR_materials_ior");
    }
    if material
        .extras
        .get("unlit")
        .is_some_and(|v| v.eq_ignore_ascii_case("true"))
    {
        extensions.insert("KHR_materials_unlit".into(), json!({}));
        used.insert("KHR_materials_unlit");
    }
    if !extensions.is_empty() {
        out["extensions"] = Value::Object(extensions);
    }

    let mode = match material.extras.get("alpha_mode").map(String::as_str) {
        Some(mode @ ("MASK" | "BLEND" | "OPAQUE")) => Some(mode),
        // Translucent with no mode said: blended, or glTF's default would make
        // it opaque and the alpha a reader brought would be lost.
        _ if material.base_color[3] < 1.0 => Some("BLEND"),
        _ => None,
    };
    if let Some(mode @ ("MASK" | "BLEND")) = mode {
        out["alphaMode"] = json!(mode);
        if mode == "MASK"
            && let Some(cutoff) = material
                .extras
                .get("alpha_cutoff")
                .and_then(|s| s.parse::<f64>().ok())
        {
            out["alphaCutoff"] = json!(cutoff);
        }
    }

    let extras: Map<String, Value> = material
        .extras
        .iter()
        .filter(|(k, _)| !is_interpreted_extra(k))
        .map(|(k, v)| (k.clone(), json!(v)))
        .collect();
    if !extras.is_empty() {
        out["extras"] = Value::Object(extras);
    }
    out
}

/// Add `key: list` only when the list is non-empty: every top-level array in
/// glTF has a minimum length of one, so an empty one makes the file invalid.
fn insert_nonempty(root: &mut Value, key: &str, list: Vec<Value>) {
    if !list.is_empty() {
        root[key] = Value::Array(list);
    }
}

impl Exporter for GltfExporter {
    fn format(&self) -> Format {
        if self.binary {
            Format::Glb
        } else {
            Format::Gltf
        }
    }

    fn write(&self, document: &Document<f64>, _: &ExportContext) -> Result<Vec<u8>> {
        // glTF is defined to be Y-up, right-handed and in metres, so the
        // document is converted rather than written as-is. This is the single
        // most valuable thing this writer does.
        let mut converted = document.clone();
        converted.convert_frame(CoordinateFrame::GLTF)?;

        let material_index: HashMap<EntityId, usize> = converted
            .materials
            .iter()
            .enumerate()
            .map(|(i, m)| (m.id, i))
            .collect();
        let meshes_by_id: HashMap<EntityId, &Mesh<f64>> =
            converted.meshes.iter().map(|m| (m.id, m)).collect();
        let clouds_by_id: HashMap<EntityId, &PointCloud<f64>> =
            converted.clouds.iter().map(|c| (c.id, c)).collect();

        let mut payload = Payload::default();
        let mut parts: HashMap<GeometryRef, Vec<Part>> = HashMap::new();
        let mut mesh_index: HashMap<Vec<(GeometryRef, Option<usize>)>, usize> = HashMap::new();
        let mut meshes: Vec<Value> = Vec::new();
        let mut nodes: Vec<Value> = Vec::new();

        // The scene graph is written as it is: one glTF node per document
        // node, same parents, same local transforms. This writer used to bake
        // every placement into a flat list and copy the mesh once per
        // placement — which discarded the hierarchy and the instancing that
        // are the reason to choose glTF at all.
        for node in &converted.scene.nodes {
            let mut out = json!({ "name": node.name });
            let t = &node.transform;
            if t.translation != Vec3::zero() {
                out["translation"] = json!(t.translation.c);
            }
            if t.rotation != Quat::identity() {
                let q = &t.rotation;
                out["rotation"] = json!([q.x, q.y, q.z, q.w]);
            }
            if t.scale != Vec3::one() {
                out["scale"] = json!(t.scale.c);
            }
            if !node.children.is_empty() {
                out["children"] = json!(node.children);
            }
            if !node.metadata.is_empty() {
                out["extras"] = json!(node.metadata);
            }

            let node_material = node.material.and_then(|m| material_index.get(&m).copied());
            let mut primitives = Vec::new();
            let mut key = Vec::new();
            for geometry in &node.geometry {
                let list = parts.entry(*geometry).or_insert_with(|| match geometry {
                    GeometryRef::Mesh(id) => meshes_by_id
                        .get(id)
                        .map(|m| mesh_parts(&mut payload, m, converted.materials.len()))
                        .unwrap_or_default(),
                    GeometryRef::PointCloud(id) => clouds_by_id
                        .get(id)
                        .map(|c| cloud_parts(&mut payload, c))
                        .unwrap_or_default(),
                    // Curves, surfaces and B-reps have no glTF primitive; a
                    // B-rep read from STEP arrives with its tessellation as a
                    // mesh beside it.
                    _ => Vec::new(),
                });
                if list.is_empty() {
                    continue;
                }
                for part in list.iter() {
                    let mut primitive = json!({
                        "attributes": part.attributes,
                        "mode": part.mode,
                    });
                    if let Some(i) = part.indices {
                        primitive["indices"] = json!(i);
                    }
                    let material = if part.from_faces {
                        part.material
                    } else {
                        node_material
                    };
                    if let Some(m) = material {
                        primitive["material"] = json!(m);
                    }
                    primitives.push(primitive);
                }
                key.push((*geometry, node_material));
            }

            if !primitives.is_empty() {
                let index = *mesh_index.entry(key).or_insert_with(|| {
                    let name = node
                        .geometry
                        .iter()
                        .find_map(|g| match g {
                            GeometryRef::Mesh(id) => meshes_by_id.get(id).map(|m| m.name.clone()),
                            GeometryRef::PointCloud(id) => {
                                clouds_by_id.get(id).map(|c| c.name.clone())
                            }
                            _ => None,
                        })
                        .unwrap_or_default();
                    meshes.push(json!({ "name": name, "primitives": primitives }));
                    meshes.len() - 1
                });
                out["mesh"] = json!(index);
            }
            nodes.push(out);
        }

        let mut table = TextureTable::default();
        let mut used = BTreeSet::new();
        let materials: Vec<Value> = converted
            .materials
            .iter()
            .map(|m| material_json(m, &mut table, &mut used))
            .collect();

        let mut scene = json!({});
        if !converted.scene.roots.is_empty() {
            scene["nodes"] = json!(converted.scene.roots);
        }
        let mut root = json!({
            "asset": {
                "version": "2.0",
                "generator": "IronGeometryConverter",
            },
            "scene": 0,
            "scenes": [scene],
        });
        if let Some(copyright) = converted.metadata.get("copyright") {
            root["asset"]["copyright"] = json!(copyright);
        }
        insert_nonempty(&mut root, "nodes", nodes);
        insert_nonempty(&mut root, "meshes", meshes);
        insert_nonempty(&mut root, "materials", materials);
        insert_nonempty(&mut root, "textures", table.textures);
        insert_nonempty(&mut root, "images", table.images);
        if !used.is_empty() {
            root["extensionsUsed"] = json!(used);
        }

        let Payload {
            buffer,
            views,
            accessors,
        } = payload;
        let has_data = !buffer.is_empty();
        insert_nonempty(&mut root, "accessors", accessors);
        insert_nonempty(&mut root, "bufferViews", views);

        if self.binary {
            if has_data {
                root["buffers"] = json!([{ "byteLength": buffer.len() }]);
            }
            write_glb(&root, &buffer)
        } else {
            if has_data {
                root["buffers"] = json!([{
                    "byteLength": buffer.len(),
                    "uri": format!(
                        "data:application/octet-stream;base64,{}",
                        encode_base64(&buffer)
                    ),
                }]);
            }
            serde_json::to_vec_pretty(&root)
                .map_err(|e| IronError::Json(format!("writing the glTF document: {e}")))
        }
    }
}

fn write_glb(json: &Value, binary: &[u8]) -> Result<Vec<u8>> {
    let mut json_bytes = serde_json::to_vec(json)
        .map_err(|e| IronError::Json(format!("writing the GLB JSON chunk: {e}")))?;
    // Chunks are padded to four bytes — JSON with spaces, binary with zeros.
    while json_bytes.len() % 4 != 0 {
        json_bytes.push(b' ');
    }
    let mut binary_bytes = binary.to_vec();
    while !binary_bytes.len().is_multiple_of(4) {
        binary_bytes.push(0);
    }

    let total = 12
        + 8
        + json_bytes.len()
        + if binary_bytes.is_empty() {
            0
        } else {
            8 + binary_bytes.len()
        };
    let total32 = u32::try_from(total).map_err(|_| {
        IronError::refused(format!(
            "the model is {total} bytes as GLB, past the format's 4 GiB limit; write .gltf instead"
        ))
    })?;
    let mut out = Vec::with_capacity(total);
    out.extend_from_slice(GLB_MAGIC);
    out.extend_from_slice(&2u32.to_le_bytes());
    out.extend_from_slice(&total32.to_le_bytes());

    out.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
    out.extend_from_slice(&CHUNK_JSON.to_le_bytes());
    out.extend_from_slice(&json_bytes);

    if !binary_bytes.is_empty() {
        out.extend_from_slice(&(binary_bytes.len() as u32).to_le_bytes());
        out.extend_from_slice(&CHUNK_BIN.to_le_bytes());
        out.extend_from_slice(&binary_bytes);
    }
    Ok(out)
}

#[cfg(test)]
mod tests;
