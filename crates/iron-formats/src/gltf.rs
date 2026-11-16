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
//! well-tested accessor decoder and a little plumbing.
//!
//! ## The coordinate frame is not negotiable
//!
//! glTF specifies Y-up, right-handed, metres, and — unusually — means it. So an
//! imported document is stamped with [`CoordinateFrame::GLTF`] and an exported
//! one is converted into it. That conversion is where the engine earns its keep:
//! sending a Z-up millimetre CAD part to a Y-up metre runtime is exactly the
//! trip that otherwise produces a model lying on its side at a thousand times
//! its size.

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{
    CoordinateFrame, IronError, Location, Mat4, Quat, Result, Transform, Vec2, Vec3,
};
use iron_geom::attribute::{AttributeData, Domain, names};
use iron_geom::{Document, GeometryRef, Material, Mesh, Node};
use serde_json::{Value, json};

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
}

/// How many components an accessor's `type` string has.
fn components_of(kind: &str) -> Option<usize> {
    Some(match kind {
        "SCALAR" => 1,
        "VEC2" => 2,
        "VEC3" => 3,
        "VEC4" => 4,
        "MAT4" => 16,
        _ => return None,
    })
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

/// Split a GLB into its JSON and binary chunks.
fn split_glb(bytes: &[u8]) -> Result<(Value, Vec<u8>)> {
    if bytes.len() < 12 || &bytes[0..4] != GLB_MAGIC {
        return Err(IronError::parse(
            "glb",
            Location::Byte(0),
            "the file does not begin with the glTF magic",
        ));
    }
    let total = u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]) as usize;
    if total > bytes.len() {
        return Err(IronError::parse(
            "glb",
            Location::Byte(8),
            format!("the header declares {total} bytes but the file is {}", bytes.len()),
        ));
    }

    let mut at = 12usize;
    let mut json = None;
    let mut binary = Vec::new();

    while at + 8 <= total {
        let length =
            u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]) as usize;
        let kind = u32::from_le_bytes([bytes[at + 4], bytes[at + 5], bytes[at + 6], bytes[at + 7]]);
        at += 8;
        if at + length > bytes.len() {
            return Err(IronError::parse(
                "glb",
                Location::Byte(at),
                "a chunk claims to extend past the end of the file",
            ));
        }
        let data = &bytes[at..at + length];
        match kind {
            CHUNK_JSON => {
                json = Some(
                    serde_json::from_slice::<Value>(data)
                        .map_err(|e| IronError::Json(format!("the GLB's JSON chunk: {e}")))?,
                );
            }
            CHUNK_BIN => binary = data.to_vec(),
            // Unknown chunk types must be skipped, per the specification.
            _ => {}
        }
        at += length;
        // Chunks are padded to a four-byte boundary.
        at = at.div_ceil(4) * 4;
    }

    let json = json.ok_or_else(|| {
        IronError::parse("glb", Location::Unknown, "the file has no JSON chunk")
    })?;
    Ok((json, binary))
}

/// Decode standard base64, for `data:` buffer URIs.
fn decode_base64(text: &str) -> Option<Vec<u8>> {
    const TABLE: &[u8; 64] =
        b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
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
    const TABLE: &[u8; 64] =
        b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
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
    /// Read one accessor as rows of components.
    fn accessor(&self, index: usize) -> Result<Vec<Vec<f64>>> {
        let accessor = self
            .json
            .pointer(&format!("/accessors/{index}"))
            .ok_or_else(|| IronError::not_found("accessor", index))?;

        let count = accessor["count"].as_u64().unwrap_or(0) as usize;
        let kind = accessor["type"].as_str().unwrap_or("SCALAR");
        let components = components_of(kind).ok_or_else(|| {
            IronError::parse(
                "gltf",
                Location::Unknown,
                format!("accessor {index} has unrecognised type `{kind}`"),
            )
        })?;
        let component_type = accessor["componentType"]
            .as_u64()
            .and_then(ComponentType::from_code)
            .ok_or_else(|| {
                IronError::parse(
                    "gltf",
                    Location::Unknown,
                    format!("accessor {index} has an unrecognised componentType"),
                )
            })?;

        // A sparse or view-less accessor reads as zeros, which the
        // specification defines and which several exporters rely on.
        //
        // It is also the one accessor path with nothing to bound it. Every
        // other one is checked against `buffer.len()` a few lines below,
        // because the data has to come from somewhere; a view-less accessor
        // declares elements it does not carry, so there is no buffer to compare
        // against and the count stands alone.
        //
        // Measured before this check existed: a 231-byte glTF declaring
        // 500,000,000 VEC3 elements and no bufferView took **132 seconds** to
        // be refused, and was refused for an unrelated reason — half a billion
        // separate heap allocations, since this is a `Vec` per element, before
        // anything looked at whether the file made sense.
        let Some(view_index) = accessor["bufferView"].as_u64() else {
            if count > MAX_IMPLIED_ELEMENTS {
                return Err(IronError::parse(
                    "gltf",
                    Location::Unknown,
                    format!(
                        "accessor {index} declares {count} elements with no bufferView, \
                         above the {MAX_IMPLIED_ELEMENTS} limit for data a file does not carry"
                    ),
                ));
            }
            return Ok(vec![vec![0.0; components]; count]);
        };

        let view = self
            .json
            .pointer(&format!("/bufferViews/{view_index}"))
            .ok_or_else(|| IronError::not_found("bufferView", view_index))?;
        let buffer_index = view["buffer"].as_u64().unwrap_or(0) as usize;
        let buffer = self.buffers.get(buffer_index).ok_or_else(|| {
            IronError::not_found("buffer", buffer_index)
        })?;

        let view_offset = view["byteOffset"].as_u64().unwrap_or(0) as usize;
        let accessor_offset = accessor["byteOffset"].as_u64().unwrap_or(0) as usize;
        let element = component_type.size() * components;
        // A non-zero stride means the data is interleaved with other
        // attributes — very common in exported assets, and silently wrong to
        // ignore.
        let stride = view["byteStride"].as_u64().unwrap_or(0) as usize;
        let stride = if stride == 0 { element } else { stride };

        let base = view_offset + accessor_offset;
        let needed = base + if count == 0 { 0 } else { (count - 1) * stride + element };
        if needed > buffer.len() {
            return Err(IronError::parse(
                "gltf",
                Location::Byte(base),
                format!(
                    "accessor {index} needs {needed} bytes but its buffer is {}",
                    buffer.len()
                ),
            ));
        }

        Ok((0..count)
            .map(|row| {
                (0..components)
                    .map(|c| component_type.read(buffer, base + row * stride + c * component_type.size()))
                    .collect()
            })
            .collect())
    }

    fn vec3_accessor(&self, index: usize) -> Result<Vec<Vec3<f64>>> {
        Ok(self
            .accessor(index)?
            .into_iter()
            .map(|r| Vec3::new(r[0], *r.get(1).unwrap_or(&0.0), *r.get(2).unwrap_or(&0.0)))
            .collect())
    }
}

impl Importer for GltfImporter {
    fn format(&self) -> Format {
        if self.binary { Format::Glb } else { Format::Gltf }
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let (json, embedded) = if self.binary {
            split_glb(bytes)?
        } else {
            (
                serde_json::from_slice::<Value>(bytes)
                    .map_err(|e| IronError::Json(format!("the glTF document: {e}")))?,
                Vec::new(),
            )
        };

        // Resolve every buffer: embedded (GLB), a data URI, or a sidecar file.
        let mut buffers = Vec::new();
        if let Some(list) = json["buffers"].as_array() {
            for (i, buffer) in list.iter().enumerate() {
                match buffer["uri"].as_str() {
                    None => buffers.push(embedded.clone()),
                    Some(uri) if uri.starts_with("data:") => {
                        let payload = uri.split(",").nth(1).unwrap_or("");
                        buffers.push(decode_base64(payload).ok_or_else(|| {
                            IronError::parse(
                                "gltf",
                                Location::Unknown,
                                format!("buffer {i} has a data URI that is not valid base64"),
                            )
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
        }

        let assets = Assets { json, buffers };
        let mut document = Document::new(CoordinateFrame::GLTF);

        // Materials.
        let mut material_ids = Vec::new();
        if let Some(list) = assets.json["materials"].as_array() {
            for (i, entry) in list.iter().enumerate() {
                let mut material = Material::named(
                    entry["name"].as_str().unwrap_or(&format!("material{i}")).to_string(),
                );
                let pbr = &entry["pbrMetallicRoughness"];
                if let Some(color) = pbr["baseColorFactor"].as_array() {
                    for (k, v) in color.iter().take(4).enumerate() {
                        material.base_color[k] = v.as_f64().unwrap_or(1.0) as f32;
                    }
                }
                if let Some(v) = pbr["metallicFactor"].as_f64() {
                    material.metallic = v as f32;
                }
                if let Some(v) = pbr["roughnessFactor"].as_f64() {
                    material.roughness = v as f32;
                }
                if let Some(emissive) = entry["emissiveFactor"].as_array() {
                    for (k, v) in emissive.iter().take(3).enumerate() {
                        material.emissive[k] = v.as_f64().unwrap_or(0.0) as f32;
                    }
                }
                material.double_sided = entry["doubleSided"].as_bool().unwrap_or(false);
                material_ids.push(document.add_material(material));
            }
        }

        // Meshes. A glTF mesh is a list of primitives, each of which is what
        // this engine calls a mesh; they are kept separate because each has its
        // own material.
        let mut mesh_primitives: Vec<Vec<(iron_core::EntityId, Option<usize>)>> = Vec::new();
        if let Some(list) = assets.json["meshes"].as_array() {
            for (mesh_index, entry) in list.iter().enumerate() {
                let base_name = entry["name"]
                    .as_str()
                    .map(str::to_string)
                    .unwrap_or_else(|| format!("mesh{mesh_index}"));
                let mut primitives = Vec::new();

                for (p, primitive) in entry["primitives"]
                    .as_array()
                    .map(Vec::as_slice)
                    .unwrap_or(&[])
                    .iter()
                    .enumerate()
                {
                    // Mode 4 is TRIANGLES. Other modes describe strips, fans,
                    // lines and points; reading them as triangles would produce
                    // geometry that is wrong rather than absent.
                    let mode = primitive["mode"].as_u64().unwrap_or(4);
                    if mode != 4 {
                        document.record(
                            "import_gltf",
                            format!("primitive {p} of `{base_name}` uses mode {mode}, which is not triangles, and was skipped"),
                        );
                        continue;
                    }

                    let Some(position_accessor) = primitive["attributes"]["POSITION"].as_u64()
                    else {
                        continue;
                    };
                    let positions = assets.vec3_accessor(position_accessor as usize)?;

                    let indices = match primitive["indices"].as_u64() {
                        Some(i) => assets
                            .accessor(i as usize)?
                            .into_iter()
                            .map(|r| r[0] as u32)
                            .collect(),
                        // An unindexed primitive draws its vertices in order.
                        None => (0..positions.len() as u32).collect(),
                    };

                    let mut mesh = Mesh::from_triangles(positions, indices);
                    mesh.name = if entry["primitives"].as_array().map_or(1, Vec::len) > 1 {
                        format!("{base_name}_{p}")
                    } else {
                        base_name.clone()
                    };

                    if let Some(a) = primitive["attributes"]["NORMAL"].as_u64() {
                        mesh.attributes.set(
                            names::NORMAL,
                            Domain::Vertex,
                            AttributeData::Vec3(assets.vec3_accessor(a as usize)?),
                        );
                    }
                    if let Some(a) = primitive["attributes"]["TEXCOORD_0"].as_u64() {
                        let uv = assets
                            .accessor(a as usize)?
                            .into_iter()
                            .map(|r| Vec2::new(r[0], *r.get(1).unwrap_or(&0.0)))
                            .collect();
                        mesh.attributes
                            .set(names::UV, Domain::Vertex, AttributeData::Vec2(uv));
                    }

                    mesh.validate()?;
                    let id = document.add_mesh(mesh);
                    primitives.push((id, primitive["material"].as_u64().map(|m| m as usize)));
                }
                mesh_primitives.push(primitives);
            }
        }

        // Nodes, preserving the hierarchy.
        let node_list = assets.json["nodes"].as_array().cloned().unwrap_or_default();
        let roots: Vec<usize> = assets.json["scenes"]
            .as_array()
            .and_then(|s| s.first())
            .and_then(|s| s["nodes"].as_array())
            .map(|n| n.iter().filter_map(|v| v.as_u64()).map(|v| v as usize).collect())
            .unwrap_or_else(|| (0..node_list.len()).collect());

        for root in roots {
            add_node(
                &mut document,
                &node_list,
                &mesh_primitives,
                &material_ids,
                root,
                None,
            )?;
        }

        // Geometry that no node references is still real; place it at the root
        // so an exporter does not silently write nothing.
        let placed: std::collections::HashSet<_> = document
            .scene
            .flatten()
            .into_iter()
            .map(|(g, _)| g.id())
            .collect();
        let orphans: Vec<_> = document
            .meshes
            .iter()
            .map(|m| m.id)
            .filter(|id| !placed.contains(id))
            .collect();
        for id in orphans {
            let name = document.mesh(id).map(|m| m.name.clone()).unwrap_or_default();
            let mut node = Node::new(name);
            node.geometry.push(GeometryRef::Mesh(id));
            document.scene.add(node, None)?;
        }

        if let Some(generator) = assets.json["asset"]["generator"].as_str() {
            document
                .metadata
                .insert("generator".into(), generator.to_string());
        }
        document.record(
            "import_gltf",
            format!(
                "{} mesh primitive(s), {} node(s), {} material(s)",
                document.meshes.len(),
                document.scene.len(),
                document.materials.len()
            ),
        );
        Ok(document)
    }
}

/// Decode the percent-escapes a glTF URI may contain.
fn percent_decode(text: &str) -> String {
    let bytes = text.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            if let Ok(v) = u8::from_str_radix(&text[i + 1..i + 3], 16) {
                out.push(v);
                i += 3;
                continue;
            }
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn add_node(
    document: &mut Document<f64>,
    nodes: &[Value],
    mesh_primitives: &[Vec<(iron_core::EntityId, Option<usize>)>],
    material_ids: &[iron_core::EntityId],
    index: usize,
    parent: Option<usize>,
) -> Result<()> {
    let Some(entry) = nodes.get(index) else {
        return Ok(());
    };

    let transform = if let Some(matrix) = entry["matrix"].as_array() {
        let mut values = [0.0f64; 16];
        for (i, v) in matrix.iter().take(16).enumerate() {
            values[i] = v.as_f64().unwrap_or(0.0);
        }
        Transform::from_mat4(&Mat4::from_column_major(values))
    } else {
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
                // glTF stores quaternions as (x, y, z, w), which is the order
                // this engine uses too — chosen for exactly this reason.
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
    };

    let mut node = Node::new(
        entry["name"]
            .as_str()
            .map(str::to_string)
            .unwrap_or_else(|| format!("node{index}")),
    );
    node.transform = transform;

    if let Some(mesh_index) = entry["mesh"].as_u64() {
        if let Some(primitives) = mesh_primitives.get(mesh_index as usize) {
            for (id, material) in primitives {
                node.geometry.push(GeometryRef::Mesh(*id));
                if node.material.is_none() {
                    node.material = material.and_then(|m| material_ids.get(m).copied());
                }
            }
        }
    }

    let placed = document.scene.add(node, parent)?;
    if let Some(children) = entry["children"].as_array() {
        for child in children.iter().filter_map(Value::as_u64) {
            add_node(
                document,
                nodes,
                mesh_primitives,
                material_ids,
                child as usize,
                Some(placed),
            )?;
        }
    }
    Ok(())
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

impl Exporter for GltfExporter {
    fn format(&self) -> Format {
        if self.binary { Format::Glb } else { Format::Gltf }
    }

    fn write(&self, document: &Document<f64>, _: &ExportContext) -> Result<Vec<u8>> {
        // glTF is defined to be Y-up, right-handed and in metres, so the
        // document is converted rather than written as-is. This is the single
        // most valuable thing this writer does.
        let mut converted = document.clone();
        converted.convert_frame(CoordinateFrame::GLTF)?;

        let mut buffer: Vec<u8> = Vec::new();
        let mut views = Vec::new();
        let mut accessors = Vec::new();
        let mut meshes = Vec::new();
        let mut nodes = Vec::new();
        let mut roots = Vec::new();

        let push_view = |buffer: &mut Vec<u8>, views: &mut Vec<Value>, bytes: &[u8]| -> usize {
            // Accessor byte offsets must be aligned to their component size;
            // padding each view to four bytes satisfies every type used here.
            while buffer.len() % 4 != 0 {
                buffer.push(0);
            }
            let offset = buffer.len();
            buffer.extend_from_slice(bytes);
            views.push(json!({
                "buffer": 0,
                "byteOffset": offset,
                "byteLength": bytes.len(),
            }));
            views.len() - 1
        };

        for (geometry, matrix) in converted.scene.flatten() {
            let GeometryRef::Mesh(id) = geometry else {
                continue;
            };
            let Some(source) = converted.mesh(id) else {
                continue;
            };

            // glTF draws triangles; n-gons are fanned here rather than by the
            // caller, so a quad mesh exports correctly without ceremony.
            let mesh = source.triangulated();
            if mesh.num_faces() == 0 {
                continue;
            }

            let mut positions = Vec::with_capacity(mesh.num_vertices() * 12);
            let mut min = [f64::INFINITY; 3];
            let mut max = [f64::NEG_INFINITY; 3];
            for p in &mesh.positions {
                for axis in 0..3 {
                    let v = p.c[axis];
                    min[axis] = min[axis].min(v);
                    max[axis] = max[axis].max(v);
                    positions.extend_from_slice(&(v as f32).to_le_bytes());
                }
            }
            let position_view = push_view(&mut buffer, &mut views, &positions);
            accessors.push(json!({
                "bufferView": position_view,
                "componentType": 5126,
                "count": mesh.num_vertices(),
                "type": "VEC3",
                // POSITION accessors are required to carry min and max; several
                // loaders reject the file without them.
                "min": min,
                "max": max,
            }));
            let position_accessor = accessors.len() - 1;

            let mut index_bytes = Vec::with_capacity(mesh.indices.len() * 4);
            for i in &mesh.indices {
                index_bytes.extend_from_slice(&i.to_le_bytes());
            }
            let index_view = push_view(&mut buffer, &mut views, &index_bytes);
            accessors.push(json!({
                "bufferView": index_view,
                "componentType": 5125,
                "count": mesh.indices.len(),
                "type": "SCALAR",
            }));
            let index_accessor = accessors.len() - 1;

            let mut attributes = json!({ "POSITION": position_accessor });
            if let Some(normals) = mesh
                .attributes
                .get(names::NORMAL)
                .filter(|a| a.domain == Domain::Vertex)
                .and_then(|a| a.data.as_vec3())
            {
                let mut bytes = Vec::with_capacity(normals.len() * 12);
                for n in normals {
                    for axis in 0..3 {
                        bytes.extend_from_slice(&(n.c[axis] as f32).to_le_bytes());
                    }
                }
                let view = push_view(&mut buffer, &mut views, &bytes);
                accessors.push(json!({
                    "bufferView": view,
                    "componentType": 5126,
                    "count": normals.len(),
                    "type": "VEC3",
                }));
                attributes["NORMAL"] = json!(accessors.len() - 1);
            }
            if let Some(uv) = mesh
                .attributes
                .get(names::UV)
                .filter(|a| a.domain == Domain::Vertex)
                .and_then(|a| a.data.as_vec2())
            {
                let mut bytes = Vec::with_capacity(uv.len() * 8);
                for t in uv {
                    for axis in 0..2 {
                        bytes.extend_from_slice(&(t.c[axis] as f32).to_le_bytes());
                    }
                }
                let view = push_view(&mut buffer, &mut views, &bytes);
                accessors.push(json!({
                    "bufferView": view,
                    "componentType": 5126,
                    "count": uv.len(),
                    "type": "VEC2",
                }));
                attributes["TEXCOORD_0"] = json!(accessors.len() - 1);
            }

            meshes.push(json!({
                "name": mesh.name,
                "primitives": [{
                    "attributes": attributes,
                    "indices": index_accessor,
                    "mode": 4,
                }],
            }));

            // The placement is baked into the node, so the mesh data stays in
            // object space and instancing could be reconstructed later.
            nodes.push(json!({
                "name": mesh.name,
                "mesh": meshes.len() - 1,
                "matrix": matrix.to_column_major().to_vec(),
            }));
            roots.push(nodes.len() - 1);
        }

        let materials: Vec<Value> = converted
            .materials
            .iter()
            .map(|m| {
                json!({
                    "name": m.name,
                    "doubleSided": m.double_sided,
                    "emissiveFactor": m.emissive,
                    "pbrMetallicRoughness": {
                        "baseColorFactor": m.base_color,
                        "metallicFactor": m.metallic,
                        "roughnessFactor": m.roughness,
                    },
                })
            })
            .collect();

        let mut root = json!({
            "asset": {
                "version": "2.0",
                "generator": "IronGeometryConverter",
            },
            "scene": 0,
            "scenes": [{ "nodes": roots }],
            "nodes": nodes,
            "meshes": meshes,
            "accessors": accessors,
            "bufferViews": views,
        });
        if !materials.is_empty() {
            root["materials"] = json!(materials);
        }

        if self.binary {
            root["buffers"] = json!([{ "byteLength": buffer.len() }]);
            write_glb(&root, &buffer)
        } else {
            root["buffers"] = json!([{
                "byteLength": buffer.len(),
                "uri": format!(
                    "data:application/octet-stream;base64,{}",
                    encode_base64(&buffer)
                ),
            }]);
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
    while binary_bytes.len() % 4 != 0 {
        binary_bytes.push(0);
    }

    let total = 12 + 8 + json_bytes.len() + if binary_bytes.is_empty() { 0 } else { 8 + binary_bytes.len() };
    let mut out = Vec::with_capacity(total);
    out.extend_from_slice(GLB_MAGIC);
    out.extend_from_slice(&2u32.to_le_bytes());
    out.extend_from_slice(&(total as u32).to_le_bytes());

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
mod tests {
    use super::*;
    use iron_geom::primitives;

    /// Every accessor but one is bounded by the buffer it reads from. A
    /// view-less accessor reads as zeros by definition, so it declares elements
    /// the file does not carry and nothing limited it.
    ///
    /// Measured before the fix: this 231-byte document took **132 seconds** to
    /// be refused, and then refused for an unrelated reason — half a billion
    /// separate heap allocations, because the zero-fill is a `Vec` per element.
    /// After: 837µs, refused for the actual reason.
    ///
    /// Found by auditing every allocation in the workspace whose size comes
    /// from input, after the same defect turned up in three crates. This one
    /// the fuzzers had not reached.
    #[test]
    fn a_viewless_accessor_cannot_declare_unbounded_elements() {
        let json = r#"{"asset":{"version":"2.0"},
          "accessors":[{"type":"VEC3","componentType":5126,"count":500000000}],
          "meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],
          "nodes":[{"mesh":0}],"scenes":[{"nodes":[0]}],"scene":0}"#;

        let started = std::time::Instant::now();
        let error = GltfImporter::json()
            .read(json.as_bytes(), &ImportContext::default())
            .expect_err("an accessor declaring 500 million elements with no buffer was accepted");
        let elapsed = started.elapsed();

        let said = format!("{error}");
        assert!(said.contains("no bufferView"), "{said}");
        // The refusal must be cheap, not merely eventual. Generous enough not
        // to be flaky on a loaded machine, and four orders of magnitude below
        // what it cost before.
        assert!(
            elapsed < std::time::Duration::from_secs(5),
            "refusing took {elapsed:?}, which means it allocated first"
        );
    }

    /// The limit must not reject a view-less accessor of an ordinary size,
    /// which the specification defines and exporters do rely on.
    #[test]
    fn a_small_viewless_accessor_still_reads_as_zeros() {
        let json = r#"{"asset":{"version":"2.0"},
          "accessors":[{"type":"VEC3","componentType":5126,"count":3}],
          "meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],
          "nodes":[{"mesh":0}],"scenes":[{"nodes":[0]}],"scene":0}"#;

        let doc = GltfImporter::json()
            .read(json.as_bytes(), &ImportContext::default())
            .expect("a three-element view-less accessor was refused");
        assert_eq!(doc.meshes[0].num_vertices(), 3);
        assert_eq!(doc.meshes[0].positions[0], Vec3::new(0.0, 0.0, 0.0));
    }

    fn cad_document() -> Document<f64> {
        // A Z-up millimetre part: the case the frame conversion exists for.
        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        let mut mesh = primitives::box_mesh::<f64>(Vec3::new(100.0, 50.0, 25.0));
        mesh.compute_vertex_normals();
        doc.add_mesh_node(mesh.with_name("bracket"), None).unwrap();
        doc
    }

    fn round_trip(binary: bool) -> Document<f64> {
        let doc = cad_document();
        let exporter = if binary { GltfExporter::glb() } else { GltfExporter::json() };
        let bytes = exporter.write(&doc, &ExportContext::default()).unwrap();
        let importer = if binary { GltfImporter::glb() } else { GltfImporter::json() };
        importer.read(&bytes, &ImportContext::default()).unwrap()
    }

    #[test]
    fn both_containers_round_trip() {
        for binary in [false, true] {
            let back = round_trip(binary);
            assert_eq!(back.meshes.len(), 1, "binary = {binary}");
            assert_eq!(back.meshes[0].num_faces(), 12);
            assert_eq!(back.frame, CoordinateFrame::GLTF);
        }
    }

    #[test]
    fn a_z_up_millimetre_part_arrives_y_up_in_metres() {
        // The conversion that otherwise leaves a part on its side at a thousand
        // times its size.
        let back = round_trip(true);
        let bounds = back.bounds();

        // 100 x 50 x 25 mm becomes 0.1 x 0.05 x 0.025 m, with the CAD Z axis
        // becoming glTF's Y.
        let extents = bounds.extents();
        assert!((extents.x() - 0.1).abs() < 1e-6, "{extents:?}");
        assert!((extents.y() - 0.025).abs() < 1e-6, "height moved to Y: {extents:?}");
        assert!((extents.z() - 0.05).abs() < 1e-6, "{extents:?}");
    }

    #[test]
    fn the_conversion_does_not_turn_the_solid_inside_out() {
        let back = round_trip(true);
        let mut mesh = back.meshes[0].clone();
        let matrix = back.scene.world_transform(0);
        mesh.transform(&matrix);
        assert!(
            mesh.signed_volume() > 0.0,
            "volume came back {}",
            mesh.signed_volume()
        );
    }

    #[test]
    fn vertex_normals_survive_the_round_trip() {
        let back = round_trip(true);
        let normals = back.meshes[0].attributes.vec3(names::NORMAL).unwrap();
        assert_eq!(normals.len(), back.meshes[0].num_vertices());
        assert!(normals.iter().all(|n| (n.length() - 1.0).abs() < 1e-5));
    }

    #[test]
    fn quads_are_triangulated_on_export_because_gltf_draws_triangles() {
        let mut doc = Document::new(CoordinateFrame::GLTF);
        doc.add_mesh_node(primitives::box_quads::<f64>(Vec3::splat(1.0)), None)
            .unwrap();

        let bytes = GltfExporter::glb()
            .write(&doc, &ExportContext::default())
            .unwrap();
        let back = GltfImporter::glb()
            .read(&bytes, &ImportContext::default())
            .unwrap();

        assert_eq!(back.meshes[0].num_faces(), 12);
        assert!((back.meshes[0].surface_area() - 6.0).abs() < 1e-5);
    }

    #[test]
    fn the_node_hierarchy_is_preserved() {
        let json = r#"{
            "asset": {"version": "2.0"},
            "scene": 0,
            "scenes": [{"nodes": [0]}],
            "nodes": [
                {"name": "parent", "translation": [1, 0, 0], "children": [1]},
                {"name": "child", "translation": [0, 2, 0]}
            ]
        }"#;
        let doc = GltfImporter::json()
            .read(json.as_bytes(), &ImportContext::default())
            .unwrap();

        assert_eq!(doc.scene.len(), 2);
        let child = doc.scene.find_by_name("child").unwrap();
        let world = doc.scene.world_transform(child).transform_point(Vec3::zero());
        assert!((world - Vec3::new(1.0, 2.0, 0.0)).length() < 1e-12, "{world:?}");
    }

    #[test]
    fn interleaved_attributes_are_read_with_their_stride() {
        // Position and normal interleaved in one buffer with a 24-byte stride.
        // Ignoring byteStride reads the normals as positions.
        let mut data: Vec<u8> = Vec::new();
        for i in 0..3u32 {
            for v in [i as f32, 0.0, 0.0, 0.0, 1.0, 0.0] {
                data.extend_from_slice(&v.to_le_bytes());
            }
        }
        let json = json!({
            "asset": {"version": "2.0"},
            "buffers": [{"byteLength": data.len(), "uri": format!("data:application/octet-stream;base64,{}", encode_base64(&data))}],
            "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": data.len(), "byteStride": 24}],
            "accessors": [
                {"bufferView": 0, "byteOffset": 0, "componentType": 5126, "count": 3, "type": "VEC3"},
                {"bufferView": 0, "byteOffset": 12, "componentType": 5126, "count": 3, "type": "VEC3"}
            ],
            "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1}, "mode": 4}]}],
            "nodes": [{"mesh": 0}],
            "scenes": [{"nodes": [0]}]
        });

        let doc = GltfImporter::json()
            .read(json.to_string().as_bytes(), &ImportContext::default())
            .unwrap();
        let mesh = &doc.meshes[0];
        assert_eq!(mesh.positions[2], Vec3::new(2.0, 0.0, 0.0));
        assert_eq!(mesh.attributes.vec3(names::NORMAL).unwrap()[0], Vec3::unit_y());
    }

    #[test]
    fn a_non_triangle_primitive_is_skipped_and_reported() {
        let json = json!({
            "asset": {"version": "2.0"},
            "meshes": [{"name": "strip", "primitives": [{"attributes": {"POSITION": 0}, "mode": 5}]}],
            "nodes": [{"mesh": 0}],
            "scenes": [{"nodes": [0]}]
        });
        let doc = GltfImporter::json()
            .read(json.to_string().as_bytes(), &ImportContext::default())
            .unwrap();

        assert_eq!(doc.meshes.len(), 0);
        assert!(
            doc.provenance.iter().any(|e| e.detail.contains("mode 5")),
            "the skip must be on the record: {:?}",
            doc.provenance
        );
    }

    #[test]
    fn materials_round_trip_their_pbr_parameters() {
        let mut doc = cad_document();
        let mut material = Material::named("anodised");
        material.base_color = [0.2, 0.3, 0.9, 1.0];
        material.metallic = 0.9;
        material.roughness = 0.35;
        doc.add_material(material);

        let bytes = GltfExporter::glb()
            .write(&doc, &ExportContext::default())
            .unwrap();
        let back = GltfImporter::glb()
            .read(&bytes, &ImportContext::default())
            .unwrap();

        let m = &back.materials[0];
        assert_eq!(m.name, "anodised");
        assert!((m.metallic - 0.9).abs() < 1e-6);
        assert!((m.base_color[2] - 0.9).abs() < 1e-6);
    }

    #[test]
    fn base64_round_trips_including_the_padded_lengths() {
        for length in 0..16 {
            let bytes: Vec<u8> = (0..length as u8).collect();
            let encoded = encode_base64(&bytes);
            assert_eq!(decode_base64(&encoded).unwrap(), bytes, "length {length}");
        }
    }

    #[test]
    fn a_truncated_glb_is_reported_rather_than_read_as_garbage() {
        let bytes = GltfExporter::glb()
            .write(&cad_document(), &ExportContext::default())
            .unwrap();
        let err = GltfImporter::glb()
            .read(&bytes[..bytes.len() / 2], &ImportContext::default())
            .unwrap_err();
        assert!(err.to_string().contains("declares"), "{err}");
    }

    #[test]
    fn a_missing_external_buffer_explains_which_file_is_missing() {
        let json = json!({
            "asset": {"version": "2.0"},
            "buffers": [{"byteLength": 12, "uri": "geometry.bin"}],
        });
        let err = GltfImporter::json()
            .read(json.to_string().as_bytes(), &ImportContext::default())
            .unwrap_err();
        assert!(err.to_string().contains("geometry.bin"), "{err}");
    }
}
