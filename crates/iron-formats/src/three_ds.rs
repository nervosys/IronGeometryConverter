//! Autodesk 3D Studio `.3ds` files.
//!
//! A 3DS file is a tree of chunks: a `u16` id and a `u32` length that counts the
//! six header bytes, then the body, which is either data, more chunks, or a
//! little of both (a name or a count followed by sub-chunks). Every length is
//! checked against the chunk that contains it, and recursion is bounded, so a
//! corrupt or hostile file is an error and not a crash.
//!
//! ## Where the geometry ends up
//!
//! 3DS stores vertices already in *world* space. Each mesh also carries a
//! `MESH_MATRIX` (the object's local frame in world space), and the keyframer
//! carries a pivot and a position per node; lib3ds and assimp use those to
//! recover object-local coordinates by multiplying with the inverse. This reader
//! does not: it keeps the vertices exactly where the file puts them and gives
//! every node an identity transform, so the world placement is right by
//! construction and no inverse (which does not exist for a degenerate matrix) is
//! ever needed. The mesh matrix, pivot and first position key are kept as node
//! metadata (`3ds.mesh_matrix`, `3ds.pivot`, `3ds.position`) for a caller that
//! wants the local frame back.
//!
//! The keyframer's parent links build the node tree. Instance nodes (a node
//! whose `INSTANCE_NAME` is set) carry no geometry of their own, because the
//! world-space vertices are those of the first instance; they appear as empty
//! nodes marked `3ds.instance`.
//!
//! ## Smoothing groups
//!
//! Each face has a 32-bit smoothing-group mask. Two faces are smoothed together
//! at a shared vertex when their masks share a bit; mask 0 means flat. Vertices
//! are split by `(vertex, mask)` (and per face for mask 0), as assimp does, and
//! each copy gets the area-weighted normal of the faces that smooth into it.
//! With no `SMOOTH_GROUP` chunk no normals are written and nothing is split.
//!
//! ## Other conventions
//!
//! * `MASTER_SCALE` multiplies positions; the unit stays unitless, because 3DS
//!   does not declare one.
//! * Texture coordinates are per vertex with `v` pointing up, the same as OBJ,
//!   and are stored unchanged.
//! * Colours end up linear, as the document holds them. Every colour chunk is
//!   decoded as sRGB: the so-called linear twin (0x12/0x13) that writers put
//!   beside the main chunk holds the same display values in real files (all
//!   four materials of F3D's `iflamigm.3ds`, for one), and F3D and lib3ds read
//!   them as display colours. The main chunk (0x10/0x11) wins when both appear.
//! * Ignored (and noted in provenance): lights, cameras, rotation and scale
//!   tracks, and every animation key after the first position.

use crate::format::{Format, reserve_for};
use crate::registry::{ImportContext, Importer};
use iron_core::{CoordinateFrame, IronError, Location, Result, Vec2, Vec3};
use iron_geom::attribute::{AttributeData, Domain, names};
use iron_geom::{Document, GeometryRef, Material, Mesh, Node};
use std::collections::HashMap;

/// Reads 3DS.
pub struct ThreeDsImporter;

const MAIN: u16 = 0x4D4D;
const MDATA: u16 = 0x3D3D;
const MASTER_SCALE: u16 = 0x0100;
const NAMED_OBJECT: u16 = 0x4000;
const TRI_OBJECT: u16 = 0x4100;
const POINT_ARRAY: u16 = 0x4110;
const FACE_ARRAY: u16 = 0x4120;
const MSH_MAT_GROUP: u16 = 0x4130;
const TEX_VERTS: u16 = 0x4140;
const SMOOTH_GROUP: u16 = 0x4150;
const MESH_MATRIX: u16 = 0x4160;
const N_LIGHT: u16 = 0x4600;
const N_CAMERA: u16 = 0x4700;
const MAT_ENTRY: u16 = 0xAFFF;
const MAT_NAME: u16 = 0xA000;
const MAT_AMBIENT: u16 = 0xA010;
const MAT_DIFFUSE: u16 = 0xA020;
const MAT_SPECULAR: u16 = 0xA030;
const MAT_SHININESS: u16 = 0xA040;
const MAT_TRANSPARENCY: u16 = 0xA050;
const MAT_TWO_SIDE: u16 = 0xA081;
const MAT_SELF_ILPCT: u16 = 0xA084;
const MAT_TEXMAP: u16 = 0xA200;
const MAT_BUMPMAP: u16 = 0xA230;
const MAT_SELFI_MAP: u16 = 0xA33D;
const MAT_MAPNAME: u16 = 0xA300;
const KFDATA: u16 = 0xB000;
const OBJECT_NODE_TAG: u16 = 0xB002;
const NODE_HDR: u16 = 0xB010;
const INSTANCE_NAME: u16 = 0xB011;
const PIVOT: u16 = 0xB013;
const POS_TRACK: u16 = 0xB020;
const NODE_ID: u16 = 0xB030;

/// Deepest chunk nesting accepted. Real files nest about six levels.
const MAX_DEPTH: usize = 32;

fn fail(offset: usize, detail: impl Into<String>) -> IronError {
    IronError::parse("3ds", Location::Byte(offset), detail)
}

/// A bounds-checked cursor over one chunk body.
struct Cursor<'a> {
    data: &'a [u8],
    pos: usize,
    base: usize,
}

impl<'a> Cursor<'a> {
    fn new(data: &'a [u8], base: usize) -> Self {
        Self { data, pos: 0, base }
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self
            .pos
            .checked_add(n)
            .filter(|e| *e <= self.data.len())
            .ok_or_else(|| fail(self.base + self.pos, "data runs past the end of its chunk"))?;
        let out = &self.data[self.pos..end];
        self.pos = end;
        Ok(out)
    }

    fn u8(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }

    fn u16(&mut self) -> Result<u16> {
        let b = self.take(2)?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    }

    fn u32(&mut self) -> Result<u32> {
        let b = self.take(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    fn f32(&mut self) -> Result<f32> {
        Ok(f32::from_bits(self.u32()?))
    }

    /// A NUL-terminated string. An unterminated one runs to the end of the chunk.
    fn cstring(&mut self) -> String {
        let rest = &self.data[self.pos..];
        let len = rest.iter().position(|b| *b == 0).unwrap_or(rest.len());
        let s = rest[..len].iter().map(|b| *b as char).collect();
        self.pos = (self.pos + len + 1).min(self.data.len());
        s
    }

    fn remaining(&self) -> usize {
        self.data.len() - self.pos
    }

    fn rest(&self) -> (&'a [u8], usize) {
        (&self.data[self.pos..], self.base + self.pos)
    }
}

type Child<'a> = (u16, &'a [u8], usize);

/// Split a body into `(id, body, absolute offset of body)` children.
fn children(body: &[u8], base: usize) -> Result<Vec<Child<'_>>> {
    let mut out = Vec::new();
    let mut at = 0usize;
    // Fewer than six bytes left is padding, not a chunk.
    while body.len() - at >= 6 {
        let id = u16::from_le_bytes([body[at], body[at + 1]]);
        let len =
            u32::from_le_bytes([body[at + 2], body[at + 3], body[at + 4], body[at + 5]]) as usize;
        if len < 6 {
            return Err(fail(
                base + at,
                format!("chunk 0x{id:04X} claims length {len}, shorter than its own header"),
            ));
        }
        if len > body.len() - at {
            return Err(fail(
                base + at,
                format!(
                    "chunk 0x{id:04X} claims length {len} but only {} bytes remain in its parent",
                    body.len() - at
                ),
            ));
        }
        out.push((id, &body[at + 6..at + len], base + at + 6));
        at += len;
    }
    Ok(out)
}

#[derive(Default)]
struct Obj {
    name: String,
    points: Vec<[f32; 3]>,
    faces: Vec<[u16; 3]>,
    smoothing: Vec<u32>,
    uvs: Vec<[f32; 2]>,
    groups: Vec<(String, Vec<u16>)>,
    matrix: Option<[f32; 12]>,
    has_mesh: bool,
}

#[derive(Default)]
struct Mat {
    name: String,
    ambient: Option<[f32; 3]>,
    diffuse: Option<[f32; 3]>,
    specular: Option<[f32; 3]>,
    /// Whether the value came from the main chunk (0x10/0x11), which wins
    /// over the twin (0x12/0x13) 3DS writes beside it.
    primary: [bool; 3],
    shininess: Option<f32>,
    transparency: Option<f32>,
    self_illum: Option<f32>,
    two_sided: bool,
    textures: Vec<(&'static str, String)>,
}

#[derive(Default)]
struct Tag {
    name: String,
    id: u16,
    parent: u16,
    pivot: Option<[f32; 3]>,
    position: Option<[f32; 3]>,
    instance: Option<String>,
}

#[derive(Default)]
struct Parser {
    master_scale: Option<f32>,
    objects: Vec<Obj>,
    materials: Vec<Mat>,
    tags: Vec<Tag>,
    cur_obj: Option<Obj>,
    cur_mat: Option<Mat>,
    cur_tag: Option<Tag>,
    lights: usize,
    cameras: usize,
}

/// A colour chunk's value, made linear: floats (0x10, 0x13) or bytes (0x11,
/// 0x12), all holding display (sRGB) values.
fn colour(c: &mut Cursor, id: u16) -> Result<[f32; 3]> {
    let rgb = if id == 0x0010 || id == 0x0013 {
        [c.f32()?, c.f32()?, c.f32()?]
    } else {
        [
            c.u8()? as f32 / 255.0,
            c.u8()? as f32 / 255.0,
            c.u8()? as f32 / 255.0,
        ]
    };
    Ok(rgb.map(srgb_to_linear))
}

fn srgb_to_linear(c: f32) -> f32 {
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

fn percent(c: &mut Cursor, id: u16) -> Result<f32> {
    if id == 0x0031 {
        c.f32()
    } else {
        Ok(c.u16()? as f32)
    }
}

impl Parser {
    fn walk(&mut self, body: &[u8], base: usize, parent: u16, depth: usize) -> Result<()> {
        if depth > MAX_DEPTH {
            return Err(fail(
                base,
                format!("chunks nest deeper than {MAX_DEPTH} levels"),
            ));
        }
        for (id, data, at) in children(body, base)? {
            let mut c = Cursor::new(data, at);
            let in_material = self.cur_mat.is_some();
            match id {
                MDATA | KFDATA => self.walk(data, at, id, depth + 1)?,
                TRI_OBJECT => {
                    if let Some(o) = self.cur_obj.as_mut() {
                        o.has_mesh = true;
                    }
                    self.walk(data, at, id, depth + 1)?;
                }
                MAT_AMBIENT | MAT_DIFFUSE | MAT_SPECULAR | MAT_SHININESS | MAT_TRANSPARENCY
                | MAT_SELF_ILPCT | MAT_TEXMAP | MAT_BUMPMAP | MAT_SELFI_MAP
                    if in_material =>
                {
                    self.walk(data, at, id, depth + 1)?;
                }
                MASTER_SCALE => self.master_scale = Some(c.f32()?),
                NAMED_OBJECT => {
                    let name = c.cstring();
                    let saved = self.cur_obj.replace(Obj {
                        name,
                        ..Obj::default()
                    });
                    let (rest, rest_at) = c.rest();
                    let result = self.walk(rest, rest_at, id, depth + 1);
                    let finished = std::mem::replace(&mut self.cur_obj, saved);
                    result?;
                    if let Some(o) = finished
                        && o.has_mesh
                    {
                        self.objects.push(o);
                    }
                }
                N_LIGHT if parent == NAMED_OBJECT => self.lights += 1,
                N_CAMERA if parent == NAMED_OBJECT => self.cameras += 1,
                POINT_ARRAY => {
                    let n = c.u16()? as usize;
                    let mut points = Vec::with_capacity(reserve_for(n, c.remaining() / 12));
                    for _ in 0..n {
                        points.push([c.f32()?, c.f32()?, c.f32()?]);
                    }
                    if let Some(o) = self.cur_obj.as_mut() {
                        o.points = points;
                    }
                }
                FACE_ARRAY => {
                    let n = c.u16()? as usize;
                    let mut faces = Vec::with_capacity(reserve_for(n, c.remaining() / 8));
                    for _ in 0..n {
                        let f = [c.u16()?, c.u16()?, c.u16()?];
                        let _flags = c.u16()?;
                        faces.push(f);
                    }
                    if let Some(o) = self.cur_obj.as_mut() {
                        o.faces = faces;
                    }
                    let (rest, rest_at) = c.rest();
                    self.walk(rest, rest_at, id, depth + 1)?;
                }
                MSH_MAT_GROUP => {
                    let name = c.cstring();
                    let n = c.u16()? as usize;
                    let mut list = Vec::with_capacity(reserve_for(n, c.remaining() / 2));
                    for _ in 0..n {
                        list.push(c.u16()?);
                    }
                    if let Some(o) = self.cur_obj.as_mut() {
                        o.groups.push((name, list));
                    }
                }
                TEX_VERTS => {
                    let n = c.u16()? as usize;
                    let mut uvs = Vec::with_capacity(reserve_for(n, c.remaining() / 8));
                    for _ in 0..n {
                        uvs.push([c.f32()?, c.f32()?]);
                    }
                    if let Some(o) = self.cur_obj.as_mut() {
                        o.uvs = uvs;
                    }
                }
                SMOOTH_GROUP => {
                    let mut groups = Vec::with_capacity(c.remaining() / 4);
                    while c.remaining() >= 4 {
                        groups.push(c.u32()?);
                    }
                    if let Some(o) = self.cur_obj.as_mut() {
                        o.smoothing = groups;
                    }
                }
                MESH_MATRIX => {
                    let mut m = [0f32; 12];
                    for v in &mut m {
                        *v = c.f32()?;
                    }
                    if let Some(o) = self.cur_obj.as_mut() {
                        o.matrix = Some(m);
                    }
                }
                MAT_ENTRY => {
                    let saved = self.cur_mat.replace(Mat::default());
                    let result = self.walk(data, at, id, depth + 1);
                    let finished = std::mem::replace(&mut self.cur_mat, saved);
                    result?;
                    if let Some(m) = finished {
                        self.materials.push(m);
                    }
                }
                MAT_NAME if in_material => {
                    let name = c.cstring();
                    if let Some(m) = self.cur_mat.as_mut() {
                        m.name = name;
                    }
                }
                0x0010..=0x0013 if in_material => {
                    let rgb = colour(&mut c, id)?;
                    let primary = id == 0x0010 || id == 0x0011;
                    if let Some(m) = self.cur_mat.as_mut() {
                        let index = match parent {
                            MAT_AMBIENT => 0,
                            MAT_DIFFUSE => 1,
                            MAT_SPECULAR => 2,
                            _ => continue,
                        };
                        if primary || !m.primary[index] {
                            match index {
                                0 => m.ambient = Some(rgb),
                                1 => m.diffuse = Some(rgb),
                                _ => m.specular = Some(rgb),
                            }
                            m.primary[index] |= primary;
                        }
                    }
                }
                0x0030 | 0x0031 if in_material => {
                    let p = percent(&mut c, id)?;
                    if let Some(m) = self.cur_mat.as_mut() {
                        match parent {
                            MAT_SHININESS => m.shininess = Some(p),
                            MAT_TRANSPARENCY => m.transparency = Some(p),
                            MAT_SELF_ILPCT => m.self_illum = Some(p),
                            _ => {}
                        }
                    }
                }
                MAT_TWO_SIDE => {
                    if let Some(m) = self.cur_mat.as_mut() {
                        m.two_sided = true;
                    }
                }
                MAT_MAPNAME if in_material => {
                    let file = c.cstring();
                    let slot = match parent {
                        MAT_TEXMAP => Some("base_color"),
                        MAT_BUMPMAP => Some("normal"),
                        MAT_SELFI_MAP => Some("emissive"),
                        _ => None,
                    };
                    if let (Some(slot), Some(m)) = (slot, self.cur_mat.as_mut())
                        && !file.is_empty()
                    {
                        m.textures.push((slot, file));
                    }
                }
                OBJECT_NODE_TAG => {
                    let saved = self.cur_tag.replace(Tag {
                        id: self.tags.len().min(u16::MAX as usize) as u16,
                        parent: u16::MAX,
                        ..Tag::default()
                    });
                    let result = self.walk(data, at, id, depth + 1);
                    let finished = std::mem::replace(&mut self.cur_tag, saved);
                    result?;
                    if let Some(t) = finished {
                        self.tags.push(t);
                    }
                }
                NODE_HDR if self.cur_tag.is_some() => {
                    let name = c.cstring();
                    let _flags1 = c.u16()?;
                    let _flags2 = c.u16()?;
                    let parent_id = c.u16()?;
                    if let Some(t) = self.cur_tag.as_mut() {
                        t.name = name;
                        t.parent = parent_id;
                    }
                }
                INSTANCE_NAME => {
                    let name = c.cstring();
                    if let Some(t) = self.cur_tag.as_mut() {
                        t.instance = Some(name);
                    }
                }
                NODE_ID => {
                    let node_id = c.u16()?;
                    if let Some(t) = self.cur_tag.as_mut() {
                        t.id = node_id;
                    }
                }
                PIVOT => {
                    let v = [c.f32()?, c.f32()?, c.f32()?];
                    if let Some(t) = self.cur_tag.as_mut() {
                        t.pivot = Some(v);
                    }
                }
                POS_TRACK => {
                    // flags, 8 reserved bytes, key count, then keys: frame,
                    // flags, optional spline parameters (one f32 per set low
                    // bit), then the vector. Only the first key is kept.
                    let _flags = c.u16()?;
                    c.take(8)?;
                    let count = c.u32()?;
                    if count > 0 {
                        c.u32()?;
                        let key_flags = c.u16()?;
                        for bit in 0..5 {
                            if key_flags & (1 << bit) != 0 {
                                c.f32()?;
                            }
                        }
                        let v = [c.f32()?, c.f32()?, c.f32()?];
                        if let Some(t) = self.cur_tag.as_mut() {
                            t.position = Some(v);
                        }
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Turn a parsed object into a mesh: scale, split by smoothing group, attach
/// UVs, normals and per-face material indices. `None` when it has no faces.
fn build_mesh(
    obj: &Obj,
    scale: f64,
    material_index: &HashMap<&str, i64>,
) -> Result<Option<Mesh<f64>>> {
    if obj.faces.is_empty() {
        return Ok(None);
    }
    let n = obj.points.len();
    for f in &obj.faces {
        if f.iter().any(|i| *i as usize >= n) {
            return Err(IronError::parse(
                "3ds",
                Location::Unknown,
                format!(
                    "object `{}` has a face that indexes past its {n} points",
                    obj.name
                ),
            ));
        }
    }
    let point = |i: usize| -> [f64; 3] {
        let p = obj.points[i];
        [
            p[0] as f64 * scale,
            p[1] as f64 * scale,
            p[2] as f64 * scale,
        ]
    };
    let uv_of = |i: usize| -> Vec2<f64> {
        obj.uvs
            .get(i)
            .map(|u| Vec2::new(u[0] as f64, u[1] as f64))
            .unwrap_or(Vec2::zero())
    };

    let smooth = obj.smoothing.len() == obj.faces.len();
    let mut positions: Vec<Vec3<f64>> = Vec::new();
    let mut uvs: Vec<Vec2<f64>> = Vec::new();
    let mut normals: Vec<Vec3<f64>> = Vec::new();
    let mut indices: Vec<u32> = Vec::with_capacity(obj.faces.len() * 3);

    if smooth {
        // Unnormalised, so its length is twice the area and larger faces vote
        // harder.
        let face_normals: Vec<[f64; 3]> = obj
            .faces
            .iter()
            .map(|f| {
                let (a, b, c) = (
                    point(f[0] as usize),
                    point(f[1] as usize),
                    point(f[2] as usize),
                );
                cross(
                    [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
                    [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
                )
            })
            .collect();
        let mut incident: Vec<Vec<u32>> = vec![Vec::new(); n];
        for (fi, f) in obj.faces.iter().enumerate() {
            for v in f {
                incident[*v as usize].push(fi as u32);
            }
        }
        let mut seen: HashMap<(u16, u32, u32), u32> = HashMap::new();
        for (fi, f) in obj.faces.iter().enumerate() {
            let sg = obj.smoothing[fi];
            for v in f {
                // Mask 0 is flat: the corner belongs to this face alone.
                let key = (*v, sg, if sg == 0 { fi as u32 } else { u32::MAX });
                let index = *seen.entry(key).or_insert_with(|| {
                    let mut sum = [0.0; 3];
                    if sg == 0 {
                        sum = face_normals[fi];
                    } else {
                        for g in &incident[*v as usize] {
                            if obj.smoothing[*g as usize] & sg != 0 {
                                let fnormal = face_normals[*g as usize];
                                for k in 0..3 {
                                    sum[k] += fnormal[k];
                                }
                            }
                        }
                    }
                    let p = point(*v as usize);
                    positions.push(Vec3::new(p[0], p[1], p[2]));
                    uvs.push(uv_of(*v as usize));
                    normals.push(Vec3::new(sum[0], sum[1], sum[2]).normalize_or(Vec3::unit_z()));
                    (positions.len() - 1) as u32
                });
                indices.push(index);
            }
        }
    } else {
        positions = (0..n)
            .map(|i| {
                let p = point(i);
                Vec3::new(p[0], p[1], p[2])
            })
            .collect();
        uvs = (0..n).map(uv_of).collect();
        indices.extend(obj.faces.iter().flatten().map(|i| *i as u32));
    }

    let mut mesh = Mesh::from_triangles(positions, indices);
    mesh.name = obj.name.clone();
    if !obj.uvs.is_empty() {
        mesh.attributes
            .set(names::UV, Domain::Vertex, AttributeData::Vec2(uvs));
    }
    if smooth {
        mesh.attributes
            .set(names::NORMAL, Domain::Vertex, AttributeData::Vec3(normals));
    }
    let mut per_face = vec![-1i64; obj.faces.len()];
    let mut any = false;
    for (name, list) in &obj.groups {
        if let Some(index) = material_index.get(name.as_str()) {
            for f in list {
                if let Some(slot) = per_face.get_mut(*f as usize) {
                    *slot = *index;
                    any = true;
                }
            }
        }
    }
    if any {
        mesh.attributes
            .set(names::MATERIAL, Domain::Face, AttributeData::Int(per_face));
    }
    mesh.validate()?;
    Ok(Some(mesh))
}

fn to_material(m: &Mat) -> Material {
    let mut out = Material::named(m.name.clone());
    if let Some(d) = m.diffuse {
        out.base_color = [d[0], d[1], d[2], 1.0];
    }
    if let Some(t) = m.transparency {
        out.base_color[3] = (1.0 - t / 100.0).clamp(0.0, 1.0);
    }
    if let Some(s) = m.shininess {
        out.roughness = (1.0 - s / 100.0).clamp(0.0, 1.0);
    }
    if let Some(p) = m.self_illum {
        let d = m.diffuse.unwrap_or([1.0; 3]);
        let k = (p / 100.0).clamp(0.0, 1.0);
        if k > 0.0 {
            out.emissive = [d[0] * k, d[1] * k, d[2] * k];
        }
    }
    out.double_sided = m.two_sided;
    for (slot, file) in &m.textures {
        out.textures
            .entry((*slot).to_string())
            .or_insert_with(|| file.clone());
    }
    for (key, value) in [("ambient", m.ambient), ("specular", m.specular)] {
        if let Some(v) = value {
            out.extras.insert(key.into(), join3(v));
        }
    }
    out
}

fn join3(v: [f32; 3]) -> String {
    format!("{} {} {}", v[0], v[1], v[2])
}

type Pending = Option<(u16, u16, Node<f64>)>;

impl Importer for ThreeDsImporter {
    fn format(&self) -> Format {
        Format::ThreeDs
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        if bytes.len() < 6 || u16::from_le_bytes([bytes[0], bytes[1]]) != MAIN {
            return Err(fail(0, "missing the 0x4D4D main chunk"));
        }
        let main_len = u32::from_le_bytes([bytes[2], bytes[3], bytes[4], bytes[5]]) as usize;
        if main_len < 6 || main_len > bytes.len() {
            return Err(fail(
                0,
                format!(
                    "main chunk claims length {main_len} but the file is {} bytes",
                    bytes.len()
                ),
            ));
        }

        let mut parser = Parser::default();
        parser.walk(&bytes[6..main_len], 6, MAIN, 1)?;

        let mut document = Document::new(
            context
                .assume_frame
                .unwrap_or(CoordinateFrame::UNITLESS_Z_UP),
        );

        let mut material_index: HashMap<&str, i64> = HashMap::new();
        let mut material_ids = Vec::new();
        for (i, m) in parser.materials.iter().enumerate() {
            material_index.entry(m.name.as_str()).or_insert(i as i64);
            material_ids.push(document.add_material(to_material(m)));
        }

        let scale = parser
            .master_scale
            .filter(|s| s.is_finite() && *s > 0.0)
            .map_or(1.0, f64::from);

        let mut mesh_nodes: Vec<Node<f64>> = Vec::new();
        for obj in &parser.objects {
            let Some(mesh) = build_mesh(obj, scale, &material_index)? else {
                continue;
            };
            let material = mesh
                .attributes
                .get(names::MATERIAL)
                .and_then(|a| a.data.as_ints())
                .and_then(|ids| ids.iter().copied().find(|i| *i >= 0))
                .and_then(|i| material_ids.get(i as usize).copied());
            let id = document.add_mesh(mesh);
            let mut node = Node::new(obj.name.clone());
            node.geometry.push(GeometryRef::Mesh(id));
            node.material = material;
            if let Some(m) = obj.matrix {
                let text: Vec<String> = m.iter().map(f32::to_string).collect();
                node.metadata
                    .insert("3ds.mesh_matrix".into(), text.join(" "));
            }
            mesh_nodes.push(node);
        }

        // Node tree from the keyframer, when there is one.
        let mut object_slot: HashMap<&str, usize> = HashMap::new();
        for (i, node) in mesh_nodes.iter().enumerate() {
            object_slot.entry(node.name.as_str()).or_insert(i);
        }
        let mut taken = vec![false; mesh_nodes.len()];
        let mut built: Vec<(u16, u16, Node<f64>)> = Vec::new();
        for tag in &parser.tags {
            let mut node = match object_slot.get(tag.name.as_str()) {
                Some(slot) if tag.instance.is_none() && !taken[*slot] => {
                    taken[*slot] = true;
                    mesh_nodes[*slot].clone()
                }
                _ => Node::new(tag.name.clone()),
            };
            if let Some(i) = &tag.instance {
                node.metadata.insert("3ds.instance".into(), i.clone());
            }
            if let Some(p) = tag.pivot {
                node.metadata.insert("3ds.pivot".into(), join3(p));
            }
            if let Some(p) = tag.position {
                node.metadata.insert("3ds.position".into(), join3(p));
            }
            built.push((tag.id, tag.parent, node));
        }
        // Meshes the keyframer never mentions become roots.
        for (i, node) in mesh_nodes.iter().enumerate() {
            if !taken[i] {
                built.push((u16::MAX, u16::MAX, node.clone()));
            }
        }

        // Insert parents before children; whatever cannot be placed (missing
        // parent, cycle) becomes a root rather than being dropped.
        let mut index_of: HashMap<u16, usize> = HashMap::new();
        let mut pending: Vec<Pending> = built.into_iter().map(Some).collect();
        loop {
            let mut progress = false;
            for slot in pending.iter_mut() {
                let ready = match slot {
                    Some((_, parent, _)) => *parent == u16::MAX || index_of.contains_key(parent),
                    None => false,
                };
                if ready && let Some((id, parent, node)) = slot.take() {
                    let parent_index = if parent == u16::MAX {
                        None
                    } else {
                        index_of.get(&parent).copied()
                    };
                    let at = document.scene.add(node, parent_index)?;
                    if id != u16::MAX {
                        index_of.entry(id).or_insert(at);
                    }
                    progress = true;
                }
            }
            if !progress {
                break;
            }
        }
        let mut orphans = 0;
        for (_, _, node) in pending.into_iter().flatten() {
            document.scene.add(node, None)?;
            orphans += 1;
        }

        document.record(
            "import_3ds",
            format!(
                "{} mesh(es), {} material(s), {} node(s); vertices kept in the world space the file stores them in, nodes carry identity transforms (mesh matrix, pivot and first position key are in node metadata); master scale {scale}; texture coordinates per vertex, v up; {} light(s) and {} camera(s) ignored, as are rotation/scale tracks and later keys{}",
                document.meshes.len(),
                document.materials.len(),
                document.scene.len(),
                parser.lights,
                parser.cameras,
                if orphans > 0 {
                    format!("; {orphans} node(s) with an unresolvable parent became roots")
                } else {
                    String::new()
                }
            ),
        );
        Ok(document)
    }
}

#[cfg(test)]
mod tests;
