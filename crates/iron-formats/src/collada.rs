//! COLLADA digital asset exchange (`.dae`), versions 1.4.x and 1.5.
//!
//! ## What is read
//!
//! * `<asset>`: the `meter` attribute becomes the document unit when it is one
//!   the engine knows (0.01 is centimetres), and otherwise scales the scene
//!   roots to metres; `<up_axis>` becomes the coordinate frame.
//! * `<geometry>` meshes: `<source>` float arrays through their accessors,
//!   `<vertices>`, and the primitives `<triangles>`, `<polylist>`,
//!   `<polygons>`, `<trifans>` and `<tristrips>`, all triangulated. Normals,
//!   the lowest-numbered texture-coordinate set and colours become per-corner
//!   attributes (`normal`, `uv`, `color`); texture V is kept as authored, as the
//!   OBJ reader does. Primitives that name different `material` symbols share
//!   one mesh whose per-face `material` attribute indexes the document's
//!   materials, as the glTF reader's multi-primitive meshes do.
//! * Visual scenes: nodes with `<matrix>`, `<translate>`, `<rotate>`,
//!   `<scale>` and `<lookat>` composed in file order, `<instance_geometry>` and
//!   `<instance_controller>` (the skin's bind-pose geometry, unskinned) with
//!   `<bind_material>`, and `<instance_node>`.
//! * Materials: `<library_materials>` through `<instance_effect>` to
//!   `profile_COMMON` phong, blinn, lambert and constant shading, with colour or
//!   texture diffuse and emission, transparency in all `opaque` modes,
//!   shininess, specular and refraction index, and `double_sided`.
//!
//! ## What is not read
//!
//! Animations, cameras, lights, skinning weights, morph targets, physics, line
//! and spline primitives and polygon holes are not modelled; each is counted in
//! the document's provenance.

use crate::format::{Format, reserve_for};
use crate::registry::{ImportContext, Importer};
use iron_codec::xml::{Document as Xml, Node, ParsingOptions};
use iron_core::{
    Axis, CoordinateFrame, EntityId, IronError, LengthUnit, Location, Mat4, Result, Transform,
    Vec2, Vec3, Vec4,
};
use iron_geom::attribute::{AttributeData, Domain, names};
use iron_geom::{Document, GeometryRef, Material, Mesh, Node as SceneNode};
use std::collections::{BTreeSet, HashMap};

/// Elements the parser will build before giving up on an untrusted file.
const NODES_LIMIT: u32 = 50_000_000;
/// Deepest scene nesting, which bounds `instance_node` cycles.
const MAX_DEPTH: usize = 512;
/// Most scene nodes one file may expand to, which bounds instancing bombs.
const MAX_SCENE_NODES: usize = 1_000_000;

fn bad(detail: impl Into<String>) -> IronError {
    IronError::parse("collada", Location::Unknown, detail)
}

/// Reads COLLADA.
pub struct ColladaImporter;

impl Importer for ColladaImporter {
    fn format(&self) -> Format {
        Format::Collada
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let _ = context;
        let text = std::str::from_utf8(bytes)
            .map_err(|_| bad("the file is not valid UTF-8 text"))?
            .trim_start_matches('\u{feff}');
        let options = ParsingOptions {
            nodes_limit: NODES_LIMIT,
            ..ParsingOptions::default()
        };
        let xml = Xml::parse_with_options(text, options)
            .map_err(|e| bad(format!("the XML is malformed: {e}")))?;
        let root = xml.root_element();
        if root.tag_name().name() != "COLLADA" {
            return Err(bad(format!(
                "the root element is `{}`, not COLLADA",
                root.tag_name().name()
            )));
        }
        Reader::new(root).read()
    }
}

// ---- XML helpers ----

type X<'a, 'b> = Node<'a, 'b>;

fn kids<'a, 'b>(n: X<'a, 'b>, name: &'static str) -> impl Iterator<Item = X<'a, 'b>> {
    n.children()
        .filter(move |c| c.is_element() && c.tag_name().name() == name)
}

fn kid<'a, 'b>(n: X<'a, 'b>, name: &'static str) -> Option<X<'a, 'b>> {
    kids(n, name).next()
}

fn text<'a>(n: X<'a, '_>) -> &'a str {
    n.text().unwrap_or("")
}

fn local_ref(url: &str) -> Option<&str> {
    url.trim().strip_prefix('#')
}

fn parse_floats(s: &str, limit: usize, what: &str) -> Result<Vec<f64>> {
    let mut out = Vec::with_capacity(reserve_for(limit, s.len() / 2 + 1));
    for token in s.split_ascii_whitespace().take(limit) {
        out.push(
            token
                .parse::<f64>()
                .map_err(|_| bad(format!("`{token}` in {what} is not a number")))?,
        );
    }
    Ok(out)
}

fn parse_ints(s: &str, what: &str) -> Result<Vec<i64>> {
    let mut out = Vec::with_capacity(reserve_for(usize::MAX, s.len() / 2 + 1));
    for token in s.split_ascii_whitespace() {
        out.push(
            token
                .parse::<i64>()
                .map_err(|_| bad(format!("`{token}` in {what} is not an integer")))?,
        );
    }
    Ok(out)
}

fn attr_usize(n: X<'_, '_>, name: &str, what: &str) -> Result<Option<usize>> {
    match n.attribute(name) {
        None => Ok(None),
        Some(v) => v
            .trim()
            .parse::<usize>()
            .map(Some)
            .map_err(|_| bad(format!("{what}: `{name}=\"{v}\"` is not a count"))),
    }
}

// ---- geometry ----

/// A `<source>`: a float array seen through an accessor.
struct Source {
    data: Vec<f64>,
    offset: usize,
    stride: usize,
    count: usize,
    slots: Vec<usize>,
}

impl Source {
    fn read(n: X<'_, '_>) -> Result<Option<Self>> {
        let id = n.attribute("id").unwrap_or("?");
        let Some(array) = kid(n, "float_array") else {
            return Ok(None);
        };
        let declared = attr_usize(array, "count", "float_array")?.unwrap_or(usize::MAX);
        let data = parse_floats(text(array), declared, &format!("source `{id}`"))?;
        if declared != usize::MAX && data.len() < declared {
            return Err(bad(format!(
                "source `{id}` declares {declared} values but holds {}",
                data.len()
            )));
        }
        let Some(accessor) = kid(n, "technique_common").and_then(|t| kid(t, "accessor")) else {
            return Err(bad(format!("source `{id}` has no accessor")));
        };
        let count = attr_usize(accessor, "count", "accessor")?
            .ok_or_else(|| bad(format!("the accessor of `{id}` has no count")))?;
        let offset = attr_usize(accessor, "offset", "accessor")?.unwrap_or(0);
        let stride = attr_usize(accessor, "stride", "accessor")?.unwrap_or(1);
        if stride == 0 {
            return Err(bad(format!("the accessor of `{id}` has stride 0")));
        }
        let mut slots: Vec<usize> = kids(accessor, "param")
            .enumerate()
            .filter(|(_, p)| p.attribute("name").is_some())
            .map(|(i, _)| i)
            .collect();
        if slots.is_empty() {
            slots = (0..stride.min(4)).collect();
        }
        if slots.iter().any(|s| *s >= stride) {
            return Err(bad(format!(
                "the accessor of `{id}` has more parameters than its stride"
            )));
        }
        if count > 0 {
            let last = slots.iter().copied().max().unwrap_or(0);
            let end = (count - 1)
                .checked_mul(stride)
                .and_then(|v| v.checked_add(offset))
                .and_then(|v| v.checked_add(last));
            if end.is_none_or(|e| e >= data.len()) {
                return Err(bad(format!(
                    "the accessor of `{id}` reads past its {} values",
                    data.len()
                )));
            }
        }
        Ok(Some(Self {
            data,
            offset,
            stride,
            count,
            slots,
        }))
    }

    /// Component `k` of element `i`; the accessor was validated on reading.
    fn at(&self, i: usize, k: usize) -> f64 {
        let slot = self
            .slots
            .get(k)
            .or(self.slots.last())
            .copied()
            .unwrap_or(0);
        self.data[self.offset + i * self.stride + slot]
    }

    fn vec3(&self, i: usize) -> Vec3<f64> {
        Vec3::new(self.at(i, 0), self.at(i, 1), self.at(i, 2))
    }
}

/// One mesh, decoded, before any instance has said which materials it uses.
struct Geom {
    name: String,
    positions: Vec<Vec3<f64>>,
    indices: Vec<u32>,
    normals: Option<Vec<Vec3<f64>>>,
    uvs: Option<Vec<Vec2<f64>>>,
    colors: Option<Vec<Vec4<f64>>>,
    /// Per face, an index into `symbols`.
    face_symbol: Vec<usize>,
    symbols: Vec<Option<String>>,
}

struct Input<'a> {
    semantic: &'a str,
    source: &'a str,
    offset: usize,
    set: usize,
}

fn read_input<'a>(n: X<'a, '_>) -> Option<Input<'a>> {
    Some(Input {
        semantic: n.attribute("semantic")?,
        source: local_ref(n.attribute("source")?)?,
        offset: n
            .attribute("offset")
            .and_then(|o| o.trim().parse().ok())
            .unwrap_or(0),
        set: n
            .attribute("set")
            .and_then(|o| o.trim().parse().ok())
            .unwrap_or(0),
    })
}

#[derive(Default)]
struct Notes {
    skipped_primitives: BTreeSet<String>,
    holes: usize,
    degenerate: usize,
}

type AttributeInput<'s> = (&'s str, usize, usize, &'s Source);

/// Append a primitive's values to an attribute, back-filling earlier corners.
fn merge<T: Clone>(slot: &mut Option<Vec<T>>, new: Vec<T>, start: usize, fill: T, present: bool) {
    if !present {
        return;
    }
    let list = slot.get_or_insert_with(Vec::new);
    list.resize(start, fill);
    list.extend(new);
}

fn read_geom(geometry: X<'_, '_>, mesh: X<'_, '_>, notes: &mut Notes) -> Result<Option<Geom>> {
    let gid = geometry.attribute("id").unwrap_or("?");
    let mut sources: HashMap<&str, Source> = HashMap::new();
    for s in kids(mesh, "source") {
        if let (Some(id), Some(source)) = (s.attribute("id"), Source::read(s)?) {
            sources.insert(id, source);
        }
    }
    let mut vertices: HashMap<&str, Vec<Input<'_>>> = HashMap::new();
    for v in kids(mesh, "vertices") {
        if let Some(id) = v.attribute("id") {
            vertices.insert(id, kids(v, "input").filter_map(read_input).collect());
        }
    }

    let mut geom = Geom {
        name: geometry
            .attribute("name")
            .or(Some(gid))
            .unwrap_or("geometry")
            .to_string(),
        positions: Vec::new(),
        indices: Vec::new(),
        normals: None,
        uvs: None,
        colors: None,
        face_symbol: Vec::new(),
        symbols: Vec::new(),
    };
    // Where each `<vertices>` element's positions start in `geom.positions`.
    let mut bases: HashMap<&str, usize> = HashMap::new();

    for prim in mesh.children().filter(|c| c.is_element()) {
        let kind = prim.tag_name().name();
        if !matches!(
            kind,
            "triangles" | "polylist" | "polygons" | "trifans" | "tristrips"
        ) {
            if matches!(kind, "lines" | "linestrips") {
                notes.skipped_primitives.insert(kind.to_string());
            }
            continue;
        }
        let inputs: Vec<Input<'_>> = kids(prim, "input").filter_map(read_input).collect();
        let stride = inputs.iter().map(|i| i.offset).max().map_or(0, |m| m + 1);
        if stride == 0 {
            return Err(bad(format!("a {kind} of `{gid}` has no inputs")));
        }
        let vertex = inputs
            .iter()
            .find(|i| i.semantic == "VERTEX")
            .ok_or_else(|| bad(format!("a {kind} of `{gid}` has no VERTEX input")))?;
        let vertex_inputs = vertices.get(vertex.source).ok_or_else(|| {
            bad(format!(
                "`{gid}` refers to the missing vertices `{}`",
                vertex.source
            ))
        })?;
        let position_source = vertex_inputs
            .iter()
            .find(|i| i.semantic == "POSITION")
            .and_then(|i| sources.get(i.source))
            .ok_or_else(|| {
                bad(format!(
                    "the vertices `{}` of `{gid}` have no POSITION source",
                    vertex.source
                ))
            })?;
        let base = match bases.get(vertex.source) {
            Some(b) => *b,
            None => {
                let b = geom.positions.len();
                geom.positions
                    .extend((0..position_source.count).map(|i| position_source.vec3(i)));
                bases.insert(vertex.source, b);
                b
            }
        };

        // Attribute inputs, whether on the primitive or inside `<vertices>`.
        let mut attribute_inputs: Vec<AttributeInput<'_>> = Vec::new();
        for i in &inputs {
            if i.semantic != "VERTEX"
                && let Some(s) = sources.get(i.source)
            {
                attribute_inputs.push((i.semantic, i.set, i.offset, s));
            }
        }
        for i in vertex_inputs {
            if i.semantic != "POSITION"
                && let Some(s) = sources.get(i.source)
            {
                attribute_inputs.push((i.semantic, i.set, vertex.offset, s));
            }
        }
        let pick = |semantic: &str| {
            attribute_inputs
                .iter()
                .filter(|a| a.0 == semantic)
                .min_by_key(|a| a.1)
                .copied()
        };
        let (normal, texcoord, color) = (pick("NORMAL"), pick("TEXCOORD"), pick("COLOR"));

        // The index streams: one per `<p>`, or the single one of a polylist.
        let streams: Vec<Vec<i64>> = if kind == "polylist" {
            vec![parse_ints(kid(prim, "p").map_or("", text), "a polylist")?]
        } else {
            kids(prim, "p")
                .map(|p| parse_ints(text(p), "a primitive"))
                .collect::<Result<_>>()?
        };
        let declared = attr_usize(prim, "count", kind)?;

        // Triangulate: each entry is a (stream, corner) triple member.
        let mut corners: Vec<(usize, usize)> = Vec::new();
        let mut degenerate = 0usize;
        let mut emit = |stream: usize, first: usize, n: usize, strip: bool| {
            if n < 3 {
                degenerate += 1;
                return;
            }
            for t in 0..n - 2 {
                let (a, b, c) = if strip {
                    if t % 2 == 0 {
                        (t, t + 1, t + 2)
                    } else {
                        (t + 1, t, t + 2)
                    }
                } else {
                    (0, t + 1, t + 2)
                };
                for k in [a, b, c] {
                    corners.push((stream, first + k));
                }
            }
        };
        match kind {
            "triangles" => {
                let available = streams.first().map_or(0, Vec::len) / stride;
                let want = declared.unwrap_or(available / 3);
                if want.checked_mul(3).is_none_or(|n| n > available) {
                    return Err(bad(format!(
                        "a triangles of `{gid}` declares {want} triangles but holds {available} corners"
                    )));
                }
                for t in 0..want {
                    emit(0, t * 3, 3, false);
                }
            }
            "polylist" => {
                let vcount = parse_ints(kid(prim, "vcount").map_or("", text), "a vcount")?;
                let total = streams[0].len() / stride;
                if declared.is_some_and(|c| vcount.len() < c) {
                    return Err(bad(format!(
                        "a polylist of `{gid}` has fewer vcount entries than its count"
                    )));
                }
                let mut at = 0usize;
                for v in vcount.iter().take(declared.unwrap_or(usize::MAX)) {
                    let n = usize::try_from(*v).map_err(|_| bad("a negative vcount entry"))?;
                    if at.checked_add(n).is_none_or(|e| e > total) {
                        return Err(bad(format!(
                            "the vcount of a polylist of `{gid}` runs past its indices"
                        )));
                    }
                    emit(0, at, n, false);
                    at += n;
                }
            }
            "polygons" | "trifans" => {
                for (s, stream) in streams.iter().enumerate() {
                    emit(s, 0, stream.len() / stride, false);
                }
                notes.holes += kids(prim, "ph").count();
            }
            _ => {
                for (s, stream) in streams.iter().enumerate() {
                    emit(s, 0, stream.len() / stride, true);
                }
            }
        }
        notes.degenerate += degenerate;

        // Resolve every corner.
        let symbol = prim.attribute("material").map(str::to_string);
        let symbol_index = match geom.symbols.iter().position(|s| *s == symbol) {
            Some(i) => i,
            None => {
                geom.symbols.push(symbol);
                geom.symbols.len() - 1
            }
        };
        let start = geom.indices.len();
        let faces = corners.len() / 3;
        let mut new_normals = Vec::new();
        let mut new_uvs = Vec::new();
        let mut new_colors = Vec::new();
        let fetch = |stream: usize, corner: usize, offset: usize| -> Result<usize> {
            let v = streams[stream][corner * stride + offset];
            usize::try_from(v).map_err(|_| bad(format!("`{gid}` has a negative index {v}")))
        };
        for &(stream, corner) in &corners {
            let v = fetch(stream, corner, vertex.offset)?;
            if v >= position_source.count {
                return Err(bad(format!(
                    "`{gid}` has a vertex index {v} but only {} vertices",
                    position_source.count
                )));
            }
            let index = u32::try_from(base + v).map_err(|_| bad("too many vertices"))?;
            geom.indices.push(index);
            for (what, slot) in [(0, normal), (1, texcoord), (2, color)] {
                let Some((_, _, offset, src)) = slot else {
                    continue;
                };
                let i = fetch(stream, corner, offset)?;
                if i >= src.count {
                    return Err(bad(format!(
                        "`{gid}` has an attribute index {i} but only {} values",
                        src.count
                    )));
                }
                match what {
                    0 => new_normals.push(src.vec3(i)),
                    1 => new_uvs.push(Vec2::new(src.at(i, 0), src.at(i, 1))),
                    _ => {
                        let alpha = if src.slots.len() > 3 {
                            src.at(i, 3)
                        } else {
                            1.0
                        };
                        new_colors.push(Vec4::new(src.at(i, 0), src.at(i, 1), src.at(i, 2), alpha));
                    }
                }
            }
        }
        geom.face_symbol
            .extend(std::iter::repeat_n(symbol_index, faces));
        merge(
            &mut geom.normals,
            new_normals,
            start,
            Vec3::zero(),
            normal.is_some(),
        );
        merge(
            &mut geom.uvs,
            new_uvs,
            start,
            Vec2::zero(),
            texcoord.is_some(),
        );
        let white = Vec4::new(1.0, 1.0, 1.0, 1.0);
        merge(&mut geom.colors, new_colors, start, white, color.is_some());

        // Pad attributes this primitive lacks but earlier ones had.
        let total = geom.indices.len();
        if let Some(v) = geom.normals.as_mut() {
            v.resize(total, Vec3::zero());
        }
        if let Some(v) = geom.uvs.as_mut() {
            v.resize(total, Vec2::zero());
        }
        if let Some(v) = geom.colors.as_mut() {
            v.resize(total, white);
        }
    }

    if geom.indices.is_empty() {
        return Ok(None);
    }
    Ok(Some(geom))
}

// ---- matrices ----

type M4 = [[f64; 4]; 4];

fn identity() -> M4 {
    let mut m = [[0.0; 4]; 4];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

fn mul(a: &M4, b: &M4) -> M4 {
    let mut r = [[0.0; 4]; 4];
    for (i, row) in r.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    r
}

fn to_transform(m: &M4) -> Transform<f64> {
    let mut cm = [0.0; 16];
    for c in 0..4 {
        for r in 0..4 {
            cm[c * 4 + r] = m[r][c];
        }
    }
    Transform::from_mat4(&Mat4::from_column_major(cm))
}

/// The matrix of a node's transform elements, composed in file order.
fn node_matrix(node: X<'_, '_>, notes: &mut Vec<String>) -> Result<M4> {
    let mut m = identity();
    for e in node.children().filter(|c| c.is_element()) {
        let name = e.tag_name().name();
        let want = match name {
            "matrix" => 16,
            "translate" | "scale" => 3,
            "rotate" => 4,
            "lookat" => 9,
            "skew" => {
                notes.push("skew transforms not read".into());
                continue;
            }
            _ => continue,
        };
        let t = parse_floats(text(e), want, &format!("a {name}"))?;
        if t.len() < want {
            return Err(bad(format!(
                "a {name} needs {want} numbers, found {}",
                t.len()
            )));
        }
        let mut a = identity();
        match name {
            "matrix" => {
                for (i, v) in t.iter().enumerate() {
                    a[i / 4][i % 4] = *v;
                }
            }
            "translate" => {
                for (i, v) in t.iter().enumerate() {
                    a[i][3] = *v;
                }
            }
            "scale" => {
                for (i, v) in t.iter().enumerate() {
                    a[i][i] = *v;
                }
            }
            "rotate" => {
                let len = (t[0] * t[0] + t[1] * t[1] + t[2] * t[2]).sqrt();
                if len > 0.0 {
                    let (x, y, z) = (t[0] / len, t[1] / len, t[2] / len);
                    let (s, c) = t[3].to_radians().sin_cos();
                    let k = 1.0 - c;
                    a = [
                        [c + x * x * k, x * y * k - z * s, x * z * k + y * s, 0.0],
                        [y * x * k + z * s, c + y * y * k, y * z * k - x * s, 0.0],
                        [z * x * k - y * s, z * y * k + x * s, c + z * z * k, 0.0],
                        [0.0, 0.0, 0.0, 1.0],
                    ];
                }
            }
            _ => {
                // lookat: eye, target, up, as the view matrix.
                let norm = |v: [f64; 3]| {
                    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                    if l > 0.0 {
                        [v[0] / l, v[1] / l, v[2] / l]
                    } else {
                        v
                    }
                };
                let cross = |p: [f64; 3], q: [f64; 3]| {
                    [
                        p[1] * q[2] - p[2] * q[1],
                        p[2] * q[0] - p[0] * q[2],
                        p[0] * q[1] - p[1] * q[0],
                    ]
                };
                let f = norm([t[3] - t[0], t[4] - t[1], t[5] - t[2]]);
                let s = norm(cross(f, [t[6], t[7], t[8]]));
                let u = cross(s, f);
                let dot = |p: [f64; 3]| -(p[0] * t[0] + p[1] * t[1] + p[2] * t[2]);
                a = [
                    [s[0], s[1], s[2], dot(s)],
                    [u[0], u[1], u[2], dot(u)],
                    [-f[0], -f[1], -f[2], -dot(f)],
                    [0.0, 0.0, 0.0, 1.0],
                ];
            }
        }
        m = mul(&m, &a);
    }
    Ok(m)
}

// ---- materials ----

fn luminance(c: [f32; 4]) -> f32 {
    0.212_671 * c[0] + 0.715_160 * c[1] + 0.072_169 * c[2]
}

/// A colour or a texture reference, as a shading element holds it.
enum Channel {
    Color([f32; 4]),
    Texture(String),
}

fn channel(element: X<'_, '_>) -> Option<Channel> {
    if let Some(c) = kid(element, "color") {
        let v = parse_floats(text(c), 4, "a colour").ok()?;
        if v.len() < 3 {
            return None;
        }
        return Some(Channel::Color([
            v[0] as f32,
            v[1] as f32,
            v[2] as f32,
            v.get(3).copied().unwrap_or(1.0) as f32,
        ]));
    }
    kid(element, "texture")
        .and_then(|t| t.attribute("texture"))
        .map(|t| Channel::Texture(t.to_string()))
}

fn float_of(element: X<'_, '_>) -> Option<f32> {
    kid(element, "float").and_then(|f| text(f).trim().parse::<f32>().ok())
}

/// The path an `<image>` names, as a plain relative or absolute path.
fn image_path(image: X<'_, '_>) -> Option<String> {
    let init = kid(image, "init_from")?;
    // 1.5 wraps the path in `<ref>`; 1.4 holds it directly.
    let raw = match kid(init, "ref") {
        Some(r) => text(r),
        None => text(init),
    };
    let raw = raw.trim();
    if raw.is_empty() {
        return None;
    }
    let raw = raw
        .strip_prefix("file:///")
        .map(|r| {
            if r.as_bytes().get(1) == Some(&b':') {
                r.to_string()
            } else {
                format!("/{r}")
            }
        })
        .or_else(|| raw.strip_prefix("file://").map(str::to_string))
        .unwrap_or_else(|| raw.to_string());
    Some(percent_decode(&raw).replace('\\', "/"))
}

fn percent_decode(s: &str) -> String {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%'
            && i + 2 < b.len()
            && let (Some(h), Some(l)) = (
                (b[i + 1] as char).to_digit(16),
                (b[i + 2] as char).to_digit(16),
            )
        {
            out.push((h * 16 + l) as u8);
            i += 3;
        } else {
            out.push(b[i]);
            i += 1;
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn read_effect(
    mut material: Material,
    effect: X<'_, '_>,
    images: &HashMap<String, String>,
) -> Material {
    let Some(profile) = kid(effect, "profile_COMMON") else {
        material
            .extras
            .insert("effect_profile".into(), "no profile_COMMON".into());
        return material;
    };
    let params: HashMap<&str, X<'_, '_>> = profile
        .descendants()
        .filter(|n| n.is_element() && n.tag_name().name() == "newparam")
        .filter_map(|n| n.attribute("sid").map(|s| (s, n)))
        .collect();
    let resolve = |name: &str| -> Option<String> {
        let mut current = name;
        for _ in 0..4 {
            let Some(p) = params.get(current) else { break };
            if let Some(sampler) = kid(*p, "sampler2D") {
                if let Some(i) = kid(sampler, "instance_image").and_then(|i| i.attribute("url")) {
                    return local_ref(i).and_then(|i| images.get(i)).cloned();
                }
                match kid(sampler, "source") {
                    Some(s) => current = text(s).trim(),
                    None => break,
                }
            } else if let Some(surface) = kid(*p, "surface") {
                let init = kid(surface, "init_from")?;
                let id = kid(init, "ref").map_or_else(|| text(init), text).trim();
                return images.get(id).cloned();
            } else {
                break;
            }
        }
        images.get(name).cloned()
    };

    material.double_sided = profile.descendants().any(|d| {
        d.is_element()
            && d.tag_name().name() == "double_sided"
            && matches!(text(d).trim(), "1" | "true")
    });
    let shader = kid(profile, "technique").and_then(|t| {
        t.children().find(|c| {
            c.is_element()
                && matches!(
                    c.tag_name().name(),
                    "phong" | "blinn" | "lambert" | "constant"
                )
        })
    });
    let Some(shader) = shader else {
        return material;
    };
    let model = shader.tag_name().name();
    material.extras.insert("shading_model".into(), model.into());
    let slot = |name: &'static str| kid(shader, name);

    let apply = |material: &mut Material, field: &str, ch: Option<Channel>| match ch {
        Some(Channel::Color(c)) => Some(c),
        Some(Channel::Texture(t)) => {
            if let Some(path) = resolve(&t) {
                material.textures.insert(field.into(), path);
            }
            None
        }
        None => None,
    };

    material.base_color = [1.0, 1.0, 1.0, 1.0];
    if model == "constant" {
        material.extras.insert("unlit".into(), "true".into());
        if let Some(c) = apply(
            &mut material,
            "emissive",
            slot("emission").and_then(channel),
        ) {
            material.base_color = [c[0], c[1], c[2], 1.0];
            material.emissive = [c[0], c[1], c[2]];
        }
    } else {
        if let Some(c) = apply(
            &mut material,
            "base_color",
            slot("diffuse").and_then(channel),
        ) {
            material.base_color = [c[0], c[1], c[2], 1.0];
        } else if !material.textures.contains_key("base_color") {
            material.base_color = [0.8, 0.8, 0.8, 1.0];
        }
        if let Some(c) = apply(
            &mut material,
            "emissive",
            slot("emission").and_then(channel),
        ) {
            material.emissive = [c[0], c[1], c[2]];
        }
    }
    if matches!(model, "phong" | "blinn") {
        if let Some(Channel::Color(c)) = slot("specular").and_then(channel) {
            material
                .extras
                .insert("specular".into(), format!("{} {} {}", c[0], c[1], c[2]));
        }
        if let Some(s) = slot("shininess").and_then(float_of) {
            material.extras.insert("shininess".into(), s.to_string());
            // A Blinn-Phong exponent as a roughness, by the usual mapping.
            material.roughness = (2.0 / (s.max(0.0) + 2.0)).sqrt().clamp(0.0, 1.0);
        }
    }
    if let Some(r) = slot("reflectivity").and_then(float_of) {
        material.extras.insert("reflectivity".into(), r.to_string());
    }
    if let Some(i) = slot("index_of_refraction").and_then(float_of)
        && i > 0.0
    {
        material.ior = i;
    }

    let transparent = slot("transparent");
    let transparency = slot("transparency").and_then(float_of);
    if transparent.is_some() || transparency.is_some() {
        let amount = transparency.unwrap_or(1.0);
        let mode = transparent
            .and_then(|t| t.attribute("opaque"))
            .unwrap_or("A_ONE");
        let color = match transparent.and_then(channel) {
            Some(Channel::Color(c)) => c,
            _ => [0.0, 0.0, 0.0, 1.0],
        };
        let alpha = match mode {
            "RGB_ZERO" => 1.0 - luminance(color) * amount,
            "RGB_ONE" => luminance(color) * amount,
            "A_ZERO" => 1.0 - color[3] * amount,
            _ => color[3] * amount,
        };
        material.base_color[3] = alpha.clamp(0.0, 1.0);
    }
    material
}

// ---- the reader ----

type Pending<'a, 'b> = Vec<(X<'a, 'b>, Option<usize>, usize)>;

struct Reader<'a, 'b> {
    root: X<'a, 'b>,
    document: Document<f64>,
    ids: HashMap<&'a str, X<'a, 'b>>,
    geometry_nodes: HashMap<&'a str, X<'a, 'b>>,
    material_index: HashMap<&'a str, usize>,
    material_names: Vec<String>,
    geoms: HashMap<String, Option<Geom>>,
    meshes: HashMap<(String, Vec<i64>), EntityId>,
    notes: Notes,
    ignored: Vec<String>,
    /// Cameras, lights and controllers instanced.
    counts: [usize; 3],
}

impl<'a, 'b> Reader<'a, 'b> {
    fn new(root: X<'a, 'b>) -> Self {
        Self {
            root,
            document: Document::new(CoordinateFrame::GLTF),
            ids: HashMap::new(),
            geometry_nodes: HashMap::new(),
            material_index: HashMap::new(),
            material_names: Vec::new(),
            geoms: HashMap::new(),
            meshes: HashMap::new(),
            notes: Notes::default(),
            ignored: Vec::new(),
            counts: [0; 3],
        }
    }

    fn read(mut self) -> Result<Document<f64>> {
        for n in self.root.descendants().filter(|n| n.is_element()) {
            if let Some(id) = n.attribute("id") {
                self.ids.entry(id).or_insert(n);
                if n.tag_name().name() == "geometry" {
                    self.geometry_nodes.entry(id).or_insert(n);
                }
            }
        }
        let scale = self.read_asset();
        self.read_materials();

        let scene = kid(self.root, "scene")
            .and_then(|s| kid(s, "instance_visual_scene"))
            .and_then(|i| i.attribute("url"))
            .and_then(local_ref)
            .and_then(|id| self.ids.get(id).copied())
            .or_else(|| {
                kid(self.root, "library_visual_scenes").and_then(|l| kid(l, "visual_scene"))
            });
        if let Some(scene) = scene {
            let mut stack: Pending<'a, 'b> = kids(scene, "node").map(|n| (n, None, 0)).collect();
            stack.reverse();
            self.expand(&mut stack)?;
        }

        if self.document.meshes.is_empty() {
            // No scene placed anything: show the library's geometry.
            let mut ids: Vec<(usize, &'a str)> = self
                .geometry_nodes
                .iter()
                .map(|(id, n)| (n.range().start, *id))
                .collect();
            ids.sort();
            for (_, id) in ids {
                let (mesh, material) = self.instantiate(id, &HashMap::new())?;
                if let Some(mesh) = mesh {
                    let name = self
                        .document
                        .mesh(mesh)
                        .map(|m| m.name.clone())
                        .unwrap_or_default();
                    let mut node = SceneNode::new(name);
                    node.geometry.push(GeometryRef::Mesh(mesh));
                    node.material = material;
                    self.document.scene.add(node, None)?;
                }
            }
        }

        if scale != 1.0 {
            let roots = self.document.scene.roots.clone();
            for r in roots {
                if let Some(n) = self.document.scene.get_mut(r) {
                    let t = n.transform.translation;
                    n.transform.translation =
                        Vec3::new(t.x() * scale, t.y() * scale, t.z() * scale);
                    let s = n.transform.scale;
                    n.transform.scale = Vec3::new(s.x() * scale, s.y() * scale, s.z() * scale);
                }
            }
            self.document.record(
                "import_collada",
                format!("scene scaled by {scale} to metres"),
            );
        }
        self.finish();
        Ok(self.document)
    }

    /// Unit and axis; returns the scale still to apply to the roots.
    fn read_asset(&mut self) -> f64 {
        let asset = kid(self.root, "asset");
        let meter = asset
            .and_then(|a| kid(a, "unit"))
            .and_then(|u| u.attribute("meter"))
            .and_then(|m| m.trim().parse::<f64>().ok())
            .filter(|m| m.is_finite() && *m > 0.0)
            .unwrap_or(1.0);
        let known = [
            LengthUnit::Metre,
            LengthUnit::Centimetre,
            LengthUnit::Millimetre,
            LengthUnit::Kilometre,
            LengthUnit::Inch,
            LengthUnit::Foot,
            LengthUnit::Yard,
            LengthUnit::Mile,
            LengthUnit::Micrometre,
            LengthUnit::Nanometre,
        ]
        .into_iter()
        .find(|u| ((u.to_metres() - meter) / meter).abs() < 1e-6);
        let (unit, scale) = match known {
            Some(u) => (u, 1.0),
            None => (LengthUnit::Metre, meter),
        };
        let up = asset
            .and_then(|a| kid(a, "up_axis"))
            .map_or("Y_UP", |u| text(u).trim());
        self.document.frame = match up {
            "Z_UP" => CoordinateFrame {
                right: Axis::XPos,
                up: Axis::ZPos,
                forward: Axis::YPos,
                unit,
            },
            "X_UP" => CoordinateFrame {
                right: Axis::YNeg,
                up: Axis::XPos,
                forward: Axis::ZNeg,
                unit,
            },
            _ => CoordinateFrame::GLTF.with_unit(unit),
        };
        if let Some(a) = asset {
            for (element, key) in [
                ("authoring_tool", "generator"),
                ("author", "author"),
                ("copyright", "copyright"),
            ] {
                if let Some(v) = a
                    .descendants()
                    .find(|d| d.is_element() && d.tag_name().name() == element)
                    .map(|d| text(d).trim())
                    .filter(|v| !v.is_empty())
                {
                    self.document.metadata.insert(key.into(), v.to_string());
                }
            }
        }
        scale
    }

    fn read_materials(&mut self) {
        let mut images: HashMap<String, String> = HashMap::new();
        for image in self
            .root
            .descendants()
            .filter(|n| n.is_element() && n.tag_name().name() == "image")
        {
            if let (Some(id), Some(path)) = (image.attribute("id"), image_path(image)) {
                images.insert(id.to_string(), path);
            }
        }
        let library = kid(self.root, "library_materials");
        for m in library.into_iter().flat_map(|l| kids(l, "material")) {
            let id = m.attribute("id").unwrap_or("");
            let name = m.attribute("name").unwrap_or(id).to_string();
            let mut material = Material::named(name.clone());
            let effect = kid(m, "instance_effect")
                .and_then(|i| i.attribute("url"))
                .and_then(local_ref)
                .and_then(|e| self.ids.get(e).copied());
            if let Some(effect) = effect {
                material = read_effect(material, effect, &images);
            }
            let index = self.document.materials.len();
            self.document.add_material(material);
            if !id.is_empty() {
                self.material_index.entry(id).or_insert(index);
            }
            self.material_names.push(name);
        }
    }

    /// The geometry an instance refers to, following a controller to its source.
    fn geometry_id(&self, url: &str) -> Option<&'a str> {
        let mut id = local_ref(url)?;
        for _ in 0..8 {
            let node = *self.ids.get(id)?;
            match node.tag_name().name() {
                "geometry" => return node.attribute("id"),
                "controller" => {
                    let inner = kid(node, "skin").or_else(|| kid(node, "morph"))?;
                    id = local_ref(inner.attribute("source")?)?;
                }
                _ => return None,
            }
        }
        None
    }

    fn resolve_symbol(&self, symbol: &str, bind: &HashMap<String, usize>) -> i64 {
        if let Some(i) = bind.get(symbol) {
            return *i as i64;
        }
        if let Some(i) = self.material_index.get(symbol) {
            return *i as i64;
        }
        self.material_names
            .iter()
            .position(|n| n == symbol)
            .map_or(-1, |i| i as i64)
    }

    /// The mesh for one instance of a geometry, and the node-level material.
    fn instantiate(
        &mut self,
        geometry: &str,
        bind: &HashMap<String, usize>,
    ) -> Result<(Option<EntityId>, Option<EntityId>)> {
        if !self.geoms.contains_key(geometry) {
            let decoded = match self.geometry_nodes.get(geometry).copied() {
                Some(g) => match kid(g, "mesh") {
                    Some(mesh) => read_geom(g, mesh, &mut self.notes)?,
                    None => {
                        self.ignored.push(format!(
                            "geometry `{geometry}` is not a mesh and was skipped"
                        ));
                        None
                    }
                },
                None => None,
            };
            self.geoms.insert(geometry.to_string(), decoded);
        }
        let Some(Some(geom)) = self.geoms.get(geometry) else {
            return Ok((None, None));
        };
        let resolved: Vec<i64> = geom
            .symbols
            .iter()
            .map(|s| s.as_deref().map_or(-1, |s| self.resolve_symbol(s, bind)))
            .collect();
        let uniform = resolved.iter().all(|m| *m == resolved[0]);
        let node_material = if uniform && resolved[0] >= 0 {
            self.document
                .materials
                .get(resolved[0] as usize)
                .map(|m| m.id)
        } else {
            None
        };
        let key = (
            geometry.to_string(),
            if uniform {
                Vec::new()
            } else {
                resolved.clone()
            },
        );
        if let Some(id) = self.meshes.get(&key) {
            return Ok((Some(*id), node_material));
        }
        let mut mesh = Mesh::from_triangles(geom.positions.clone(), geom.indices.clone());
        mesh.name = geom.name.clone();
        if let Some(n) = &geom.normals {
            mesh.attributes.set(
                names::NORMAL,
                Domain::Corner,
                AttributeData::Vec3(n.clone()),
            );
        }
        if let Some(u) = &geom.uvs {
            mesh.attributes
                .set(names::UV, Domain::Corner, AttributeData::Vec2(u.clone()));
        }
        if let Some(c) = &geom.colors {
            mesh.attributes
                .set(names::COLOR, Domain::Corner, AttributeData::Vec4(c.clone()));
        }
        if !uniform {
            let per_face = geom.face_symbol.iter().map(|s| resolved[*s]).collect();
            mesh.attributes
                .set(names::MATERIAL, Domain::Face, AttributeData::Int(per_face));
        }
        mesh.validate()?;
        let id = self.document.add_mesh(mesh);
        self.meshes.insert(key, id);
        Ok((Some(id), node_material))
    }

    fn expand(&mut self, stack: &mut Pending<'a, 'b>) -> Result<()> {
        while let Some((xml, parent, depth)) = stack.pop() {
            if depth >= MAX_DEPTH {
                return Err(bad(format!(
                    "the node hierarchy is nested more than {MAX_DEPTH} levels deep, or instances itself"
                )));
            }
            if self.document.scene.len() >= MAX_SCENE_NODES {
                return Err(bad("the scene expands to too many nodes"));
            }
            let name = xml
                .attribute("name")
                .or(xml.attribute("id"))
                .map(str::to_string)
                .unwrap_or_else(|| format!("node{}", self.document.scene.len()));
            let mut node = SceneNode::new(name.clone());
            let mut skipped = Vec::new();
            node.transform = to_transform(&node_matrix(xml, &mut skipped)?);
            self.ignored.extend(skipped);
            if let Some(id) = xml.attribute("id") {
                node.metadata.insert("collada_id".into(), id.to_string());
            }

            // Geometry instances, grouped by material as the glTF reader does.
            let mut groups: Vec<(Option<EntityId>, Vec<GeometryRef>)> = Vec::new();
            for inst in xml.children().filter(|c| c.is_element()) {
                let kind = inst.tag_name().name();
                match kind {
                    "instance_camera" => self.counts[0] += 1,
                    "instance_light" => self.counts[1] += 1,
                    "instance_geometry" | "instance_controller" => {
                        if kind == "instance_controller" {
                            self.counts[2] += 1;
                        }
                        let Some(geometry) =
                            inst.attribute("url").and_then(|u| self.geometry_id(u))
                        else {
                            continue;
                        };
                        let mut bind = HashMap::new();
                        for im in inst.descendants().filter(|d| {
                            d.is_element() && d.tag_name().name() == "instance_material"
                        }) {
                            if let (Some(s), Some(t)) =
                                (im.attribute("symbol"), im.attribute("target"))
                                && let Some(i) =
                                    local_ref(t).and_then(|t| self.material_index.get(t))
                            {
                                bind.insert(s.to_string(), *i);
                            }
                        }
                        let (mesh, material) = self.instantiate(geometry, &bind)?;
                        if let Some(mesh) = mesh {
                            match groups.iter_mut().find(|(m, _)| *m == material) {
                                Some((_, l)) => l.push(GeometryRef::Mesh(mesh)),
                                None => groups.push((material, vec![GeometryRef::Mesh(mesh)])),
                            }
                        }
                    }
                    _ => {}
                }
            }
            let split = groups.len() > 1;
            if !split && let Some((material, geometry)) = groups.pop() {
                node.material = material;
                node.geometry = geometry;
            }
            let placed = self.document.scene.add(node, parent)?;
            if split {
                for (k, (material, geometry)) in groups.into_iter().enumerate() {
                    let mut part = SceneNode::new(format!("{name}_{k}"));
                    part.material = material;
                    part.geometry = geometry;
                    self.document.scene.add(part, Some(placed))?;
                }
            }

            // Children and instanced nodes, in file order.
            let mut next: Vec<X<'a, 'b>> = Vec::new();
            for c in xml.children().filter(|c| c.is_element()) {
                match c.tag_name().name() {
                    "node" => next.push(c),
                    "instance_node" => {
                        if let Some(target) = c
                            .attribute("url")
                            .and_then(local_ref)
                            .and_then(|id| self.ids.get(id).copied())
                            .filter(|t| t.tag_name().name() == "node")
                        {
                            next.push(target);
                        }
                    }
                    _ => {}
                }
            }
            for c in next.into_iter().rev() {
                stack.push((c, Some(placed), depth + 1));
            }
        }
        Ok(())
    }

    fn finish(&mut self) {
        let count = |name: &str, needs: Option<&'static str>| {
            self.root
                .descendants()
                .filter(|n| {
                    n.is_element()
                        && n.tag_name().name() == name
                        && needs.is_none_or(|c| kid(*n, c).is_some())
                })
                .count()
        };
        let mut lines = std::mem::take(&mut self.ignored);
        lines.sort();
        lines.dedup();
        let mut say = |n: usize, what: &str| {
            if n > 0 {
                lines.push(format!("{n} {what}"));
            }
        };
        say(count("animation", Some("channel")), "animation(s) not read");
        say(self.counts[0], "camera instance(s) not read");
        say(self.counts[1], "light instance(s) not read");
        say(
            self.counts[2],
            "controller instance(s) placed as unskinned bind-pose geometry",
        );
        say(count("morph", None), "morph controller(s) not read");
        say(self.notes.holes, "polygon hole(s) not read");
        say(
            self.notes.degenerate,
            "polygon(s) with fewer than three corners dropped",
        );
        for k in &self.notes.skipped_primitives {
            lines.push(format!(
                "`{k}` primitives skipped: the document has no placeable polyline geometry"
            ));
        }
        let summary = format!(
            "{} mesh(es), {} node(s), {} material(s)",
            self.document.meshes.len(),
            self.document.scene.len(),
            self.document.materials.len()
        );
        self.document.record("import_collada", summary);
        for l in lines {
            self.document.record("import_collada", l);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(text: &str) -> Result<Document<f64>> {
        ColladaImporter.read(text.as_bytes(), &ImportContext::default())
    }

    const HEADER: &str = r#"<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">"#;

    fn geometry(prims: &str) -> String {
        format!(
            r##"<library_geometries><geometry id="g" name="quad"><mesh>
<source id="pos"><float_array id="pa" count="12">0 0 0 1 0 0 1 1 0 0 1 0</float_array>
<technique_common><accessor source="#pa" count="4" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<vertices id="v"><input semantic="POSITION" source="#pos"/></vertices>
{prims}</mesh></geometry></library_geometries>"##
        )
    }

    fn instance(extra: &str) -> String {
        format!(
            r##"<library_visual_scenes><visual_scene id="s"><node id="n" name="n">{extra}<instance_geometry url="#g"/></node></visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#s"/></scene>"##
        )
    }

    fn file(body: &str) -> String {
        format!("{HEADER}{body}</COLLADA>")
    }

    const TRI: &str = r##"<triangles count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>"##;

    #[test]
    fn minimal_triangle() {
        let d = read(&file(&format!("{}{}", geometry(TRI), instance("")))).unwrap();
        assert_eq!(d.meshes.len(), 1);
        assert_eq!(d.meshes[0].num_faces(), 1);
        assert_eq!(d.meshes[0].num_vertices(), 4);
        assert_eq!(d.scene.len(), 1);
        d.validate().unwrap();
    }

    #[test]
    fn polylist_quad_is_two_triangles() {
        let p = r##"<polylist count="1"><input semantic="VERTEX" source="#v" offset="0"/><vcount>4</vcount><p>0 1 2 3</p></polylist>"##;
        let d = read(&file(&format!("{}{}", geometry(p), instance("")))).unwrap();
        assert_eq!(d.meshes[0].indices, vec![0, 1, 2, 0, 2, 3]);
    }

    #[test]
    fn polygons_and_strips() {
        let p = r##"<polygons count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2 3</p></polygons>"##;
        let d = read(&file(&format!("{}{}", geometry(p), instance("")))).unwrap();
        assert_eq!(d.meshes[0].num_faces(), 2);
        let p = r##"<tristrips count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2 3</p></tristrips>"##;
        let d = read(&file(&format!("{}{}", geometry(p), instance("")))).unwrap();
        assert_eq!(d.meshes[0].indices, vec![0, 1, 2, 2, 1, 3]);
    }

    #[test]
    fn two_materials_become_per_face_materials() {
        let prims = r##"<triangles count="1" material="a"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
<triangles count="1" material="b"><input semantic="VERTEX" source="#v" offset="0"/><p>0 2 3</p></triangles>"##;
        let materials = r##"<library_effects><effect id="e1"><profile_COMMON><technique sid="t"><lambert><diffuse><color>1 0 0 1</color></diffuse></lambert></technique></profile_COMMON></effect>
<effect id="e2"><profile_COMMON><technique sid="t"><phong><diffuse><color>0 1 0 1</color></diffuse><shininess><float>98</float></shininess></phong></technique></profile_COMMON></effect></library_effects>
<library_materials><material id="m1"><instance_effect url="#e1"/></material><material id="m2" name="green"><instance_effect url="#e2"/></material></library_materials>"##;
        let scene = r##"<library_visual_scenes><visual_scene id="s"><node id="n"><instance_geometry url="#g"><bind_material><technique_common>
<instance_material symbol="a" target="#m1"/><instance_material symbol="b" target="#m2"/></technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#s"/></scene>"##;
        let d = read(&file(&format!("{materials}{}{scene}", geometry(prims)))).unwrap();
        assert_eq!(d.meshes.len(), 1);
        assert_eq!(d.materials.len(), 2);
        assert_eq!(d.materials[0].base_color, [1.0, 0.0, 0.0, 1.0]);
        assert_eq!(d.materials[1].name, "green");
        let m = d.meshes[0].attributes.get(names::MATERIAL).unwrap();
        assert_eq!(m.data.as_ints().unwrap(), &[0, 1]);
    }

    #[test]
    fn single_material_goes_on_the_node() {
        let prims = r##"<triangles count="1" material="a"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>"##;
        let materials = r##"<library_materials><material id="m1"><instance_effect url="#e1"/></material></library_materials>
<library_effects><effect id="e1"><profile_COMMON><technique><constant><emission><color>1 1 0 1</color></emission></constant></technique></profile_COMMON></effect></library_effects>"##;
        let scene = r##"<library_visual_scenes><visual_scene id="s"><node><instance_geometry url="#g"><bind_material><technique_common>
<instance_material symbol="a" target="#m1"/></technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#s"/></scene>"##;
        let d = read(&file(&format!("{materials}{}{scene}", geometry(prims)))).unwrap();
        assert!(d.meshes[0].attributes.get(names::MATERIAL).is_none());
        assert_eq!(d.scene.nodes[0].material, Some(d.materials[0].id));
        assert_eq!(d.materials[0].emissive, [1.0, 1.0, 0.0]);
    }

    #[test]
    fn transforms_compose_in_order_and_match_a_matrix() {
        let trs = "<translate>1 2 3</translate><rotate>0 0 1 90</rotate><scale>2 2 2</scale>";
        let d = read(&file(&format!("{}{}", geometry(TRI), instance(trs)))).unwrap();
        // (1,0,0) scales to (2,0,0), rotates onto +y, then translates.
        let p = d
            .scene
            .world_transform(0)
            .transform_point(Vec3::new(1.0, 0.0, 0.0));
        assert!((p.x() - 1.0).abs() < 1e-9);
        assert!((p.y() - 4.0).abs() < 1e-9);
        assert!((p.z() - 3.0).abs() < 1e-9);
        let matrix = "<matrix>0 -2 0 1  2 0 0 2  0 0 2 3  0 0 0 1</matrix>";
        let e = read(&file(&format!("{}{}", geometry(TRI), instance(matrix)))).unwrap();
        let q = e
            .scene
            .world_transform(0)
            .transform_point(Vec3::new(1.0, 0.0, 0.0));
        assert!((q.x() - p.x()).abs() < 1e-9 && (q.y() - p.y()).abs() < 1e-9);
        assert!((q.z() - p.z()).abs() < 1e-9);
    }

    #[test]
    fn z_up_and_unit() {
        let asset =
            r#"<asset><unit meter="0.01" name="centimeter"/><up_axis>Z_UP</up_axis></asset>"#;
        let d = read(&file(&format!("{asset}{}{}", geometry(TRI), instance("")))).unwrap();
        assert_eq!(d.frame.up, Axis::ZPos);
        assert_eq!(d.frame.unit, LengthUnit::Centimetre);
        let odd = asset.replace("0.01", "0.3");
        let d = read(&file(&format!("{odd}{}{}", geometry(TRI), instance("")))).unwrap();
        assert_eq!(d.frame.unit, LengthUnit::Metre);
        assert!((d.scene.nodes[0].transform.scale.x() - 0.3).abs() < 1e-12);
    }

    #[test]
    fn instance_node_reuses_a_library_node() {
        let nodes = r##"<library_nodes><node id="part"><instance_geometry url="#g"/></node></library_nodes>
<library_visual_scenes><visual_scene id="s">
<node id="a"><translate>1 0 0</translate><instance_node url="#part"/></node>
<node id="b"><translate>0 5 0</translate><instance_node url="#part"/></node></visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#s"/></scene>"##;
        let d = read(&file(&format!("{}{nodes}", geometry(TRI)))).unwrap();
        assert_eq!(d.meshes.len(), 1);
        assert_eq!(d.scene.flatten().len(), 2);
        // A node that instances itself is an error, not a hang.
        let cyc = r##"<library_nodes><node id="x"><instance_node url="#x"/></node></library_nodes>
<library_visual_scenes><visual_scene id="s"><node><instance_node url="#x"/></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#s"/></scene>"##;
        assert!(read(&file(cyc)).is_err());
    }

    #[test]
    fn texture_path_resolves_through_sampler_and_surface() {
        let extra = r##"<library_images><image id="img"><init_from>textures/my%20tex.png</init_from></image></library_images>
<library_effects><effect id="e"><profile_COMMON>
<newparam sid="surf"><surface type="2D"><init_from>img</init_from></surface></newparam>
<newparam sid="samp"><sampler2D><source>surf</source></sampler2D></newparam>
<technique sid="t"><blinn><diffuse><texture texture="samp" texcoord="UV"/></diffuse>
<transparent opaque="RGB_ZERO"><color>0.5 0.5 0.5 1</color></transparent><transparency><float>1</float></transparency></blinn></technique></profile_COMMON></effect></library_effects>
<library_materials><material id="m"><instance_effect url="#e"/></material></library_materials>"##;
        let d = read(&file(&format!("{extra}{}{}", geometry(TRI), instance("")))).unwrap();
        assert_eq!(d.materials[0].textures["base_color"], "textures/my tex.png");
        assert!((d.materials[0].base_color[3] - 0.5).abs() < 1e-6);
    }

    #[test]
    fn malformed_input_is_an_error() {
        let bad_prims = [
            r##"<triangles count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 9</p></triangles>"##,
            r##"<triangles count="5"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>"##,
            r##"<triangles count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 -1</p></triangles>"##,
            r##"<triangles count="1"><input semantic="VERTEX" source="#nope" offset="0"/><p>0 1 2</p></triangles>"##,
            r##"<polylist count="1"><input semantic="VERTEX" source="#v" offset="0"/><vcount>9</vcount><p>0 1 2</p></polylist>"##,
        ];
        for p in bad_prims {
            assert!(
                read(&file(&format!("{}{}", geometry(p), instance("")))).is_err(),
                "{p}"
            );
        }
        let short = file(
            r##"<library_geometries><geometry id="g"><mesh><source id="pos"><float_array id="pa" count="30">0 0 0</float_array>
<technique_common><accessor source="#pa" count="10" stride="3"/></technique_common></source>
<vertices id="v"><input semantic="POSITION" source="#pos"/></vertices></mesh></geometry></library_geometries>"##,
        );
        assert!(read(&short).is_err());
        assert!(read("<notcollada/>").is_err());
        assert!(read("garbage").is_err());
    }

    #[test]
    fn truncation_never_panics() {
        let p = r##"<polylist count="1"><input semantic="VERTEX" source="#v" offset="0"/><vcount>4</vcount><p>0 1 2 3</p></polylist>"##;
        let text = file(&format!(
            "{}{}",
            geometry(p),
            instance("<translate>1 2 3</translate>")
        ));
        for end in 0..text.len() {
            if text.is_char_boundary(end) {
                let _ = ColladaImporter.read(&text.as_bytes()[..end], &ImportContext::default());
            }
        }
    }
}
