//! From the FBX node tree to a [`Document`].
//!
//! FBX is a graph, not a tree. `Objects` holds every Model, Geometry,
//! Material, Texture and Video by numeric id; `Connections` says which hangs
//! from which, with `OO` (object to object) and `OP` (object to a named
//! property of another). The scene hierarchy is the Model-to-Model `OO`
//! connections, a mesh is the Geometry connected to a Model, a Model's
//! materials are the Material objects connected to it in order, and a texture
//! reaches a material through an `OP` connection whose property name says what
//! it is for.

use super::parse::{Node, Prop, Tree};
use crate::registry::ImportContext;
use iron_core::{
    Axis, CoordinateFrame, EntityId, IronError, LengthUnit, Location, Mat4, Quat, Result,
    Transform, Vec2, Vec3, Vec4,
};
use iron_geom::attribute::{AttributeData, Domain, names};
use iron_geom::{Document, GeometryRef, Material, Mesh, Node as SceneNode};
use std::borrow::Cow;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::Path;

// ---------------------------------------------------------------------------
// Properties
// ---------------------------------------------------------------------------

type PropMap<'a> = HashMap<&'a str, &'a [Prop]>;

/// Add the `P` records of a node's `Properties70` to `out`.
fn collect_props<'a>(node: &'a Node, out: &mut PropMap<'a>) {
    let Some(list) = node.child("Properties70") else {
        return;
    };
    for p in list.children_named("P") {
        if let Some(name) = p.text() {
            out.insert(name, p.props.get(4..).unwrap_or(&[]));
        }
    }
}

/// An object's own properties over the defaults its type's template gives.
struct Props<'a> {
    own: PropMap<'a>,
    template: Option<&'a PropMap<'a>>,
}

impl<'a> Props<'a> {
    fn get(&self, key: &str) -> Option<&'a [Prop]> {
        self.own
            .get(key)
            .or_else(|| self.template.and_then(|t| t.get(key)))
            .copied()
    }

    fn f64(&self, key: &str) -> Option<f64> {
        self.get(key)?.first()?.as_f64()
    }

    fn i64(&self, key: &str) -> Option<i64> {
        self.get(key)?.first()?.as_i64()
    }

    fn bool(&self, key: &str) -> Option<bool> {
        self.f64(key).map(|v| v != 0.0)
    }

    fn vec3(&self, key: &str) -> Option<[f64; 3]> {
        let v = self.get(key)?;
        Some([
            v.first()?.as_f64()?,
            v.get(1)?.as_f64()?,
            v.get(2)?.as_f64()?,
        ])
    }
}

// ---------------------------------------------------------------------------
// The object graph
// ---------------------------------------------------------------------------

struct Obj<'a> {
    id: i64,
    /// `Model`, `Geometry`, `Material`, ...
    class: &'a str,
    name: String,
    /// `Mesh`, `LimbNode`, `Camera`, ...
    sub: &'a str,
    node: &'a Node,
}

struct Conn<'a> {
    src: i64,
    dst: i64,
    /// The destination property of an `OP` connection.
    prop: Option<&'a str>,
}

struct Graph<'a> {
    objects: HashMap<i64, Obj<'a>>,
    order: Vec<i64>,
    conns: Vec<Conn<'a>>,
    by_dst: HashMap<i64, Vec<usize>>,
    templates: HashMap<&'a str, PropMap<'a>>,
    /// Objects with no usable id.
    unnamed: usize,
}

/// The name part of `Cube\0\x01Model` (binary) or `Model::Cube` (ASCII).
fn object_name(raw: &str) -> String {
    if let Some(i) = raw.find("\u{0}\u{1}") {
        raw[..i].to_string()
    } else if let Some(i) = raw.find("::") {
        raw[i + 2..].to_string()
    } else {
        raw.to_string()
    }
}

impl<'a> Graph<'a> {
    fn new(tree: &'a Tree, objects_node: &'a Node) -> Self {
        let mut graph = Graph {
            objects: HashMap::new(),
            order: Vec::new(),
            conns: Vec::new(),
            by_dst: HashMap::new(),
            templates: HashMap::new(),
            unnamed: 0,
        };

        if let Some(definitions) = tree.section("Definitions") {
            for object_type in definitions.children_named("ObjectType") {
                let (Some(name), Some(template)) = (
                    object_type.text(),
                    object_type
                        .child("PropertyTemplate")
                        .filter(|_| object_type.prop(0).is_some()),
                ) else {
                    continue;
                };
                let mut map = PropMap::new();
                collect_props(template, &mut map);
                graph.templates.entry(name).or_insert(map);
            }
        }

        for node in &objects_node.children {
            let Some(id) = node.prop(0).and_then(Prop::as_i64) else {
                graph.unnamed += 1;
                continue;
            };
            let obj = Obj {
                id,
                class: &node.name,
                name: object_name(node.prop(1).and_then(Prop::as_str).unwrap_or("")),
                sub: node.prop(2).and_then(Prop::as_str).unwrap_or(""),
                node,
            };
            if graph.objects.contains_key(&id) {
                continue;
            }
            graph.order.push(id);
            graph.objects.insert(id, obj);
        }

        if let Some(connections) = tree.section("Connections") {
            for c in connections.children_named("C") {
                let kind = c.text().unwrap_or("");
                if kind != "OO" && kind != "OP" {
                    continue;
                }
                let (Some(src), Some(dst)) = (
                    c.prop(1).and_then(Prop::as_i64),
                    c.prop(2).and_then(Prop::as_i64),
                ) else {
                    continue;
                };
                let prop = if kind == "OP" {
                    c.prop(3).and_then(Prop::as_str)
                } else {
                    None
                };
                graph.by_dst.entry(dst).or_default().push(graph.conns.len());
                graph.conns.push(Conn { src, dst, prop });
            }
        }
        graph
    }

    fn props(&self, obj: &Obj<'a>) -> Props<'_> {
        let mut own = PropMap::new();
        collect_props(obj.node, &mut own);
        Props {
            own,
            template: self.templates.get(obj.class),
        }
    }

    /// Objects of `class` connected into `dst`, in connection order.
    fn sources<'s>(
        &'s self,
        dst: i64,
        class: &'s str,
    ) -> impl Iterator<Item = (&'s Obj<'a>, Option<&'a str>)> + 's {
        self.by_dst
            .get(&dst)
            .into_iter()
            .flatten()
            .filter_map(move |i| {
                let c = &self.conns[*i];
                self.objects
                    .get(&c.src)
                    .filter(|o| o.class == class)
                    .map(|o| (o, c.prop))
            })
    }
}

// ---------------------------------------------------------------------------
// What was left out
// ---------------------------------------------------------------------------

#[derive(Default)]
struct Notes {
    /// Object kinds that were not read, counted.
    unread: BTreeMap<String, usize>,
    dropped_polygons: usize,
    bad_geometry: usize,
    dropped_layers: Vec<String>,
    embedded_media: usize,
    texture_transforms: usize,
    unknown_texture_slots: Vec<String>,
    extra_parents: usize,
    cycles: usize,
    orphan_geometry: usize,
    spheric_order: usize,
    unnamed_objects: usize,
    lines: Vec<String>,
}

impl Notes {
    fn unread(&mut self, what: String) {
        *self.unread.entry(what).or_default() += 1;
    }
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq)]
enum Mapping {
    Corner,
    Vertex,
    Poly,
    All,
}

/// One `LayerElement*`: values, how they are indexed and what they attach to.
struct Layer<'a> {
    mapping: Mapping,
    data: Cow<'a, [f64]>,
    index: Option<Cow<'a, [i64]>>,
    width: usize,
}

impl Layer<'_> {
    /// Which element of `data` item `item` of the mapped domain uses.
    fn element(&self, item: usize) -> Option<usize> {
        let item = if self.mapping == Mapping::All {
            0
        } else {
            item
        };
        let e = match &self.index {
            Some(index) => usize::try_from(*index.get(item)?).ok()?,
            None => item,
        };
        (e.checked_add(1)?.checked_mul(self.width)? <= self.data.len()).then_some(e)
    }
}

fn mapping_of(el: &Node) -> std::result::Result<Mapping, String> {
    match el.child("MappingInformationType").and_then(Node::text) {
        Some("ByPolygonVertex") => Ok(Mapping::Corner),
        Some("ByVertice" | "ByVertex") => Ok(Mapping::Vertex),
        Some("ByPolygon") => Ok(Mapping::Poly),
        Some("AllSame") => Ok(Mapping::All),
        Some(other) => Err(format!("mapping `{other}`")),
        None => Err("no mapping".to_string()),
    }
}

fn read_layer<'a>(
    el: &'a Node,
    data: &str,
    index: &str,
    width: usize,
) -> std::result::Result<Layer<'a>, String> {
    let mapping = mapping_of(el)?;
    let data_prop = el.child(data).and_then(|n| n.prop(0));
    let values = data_prop
        .and_then(Prop::as_f64s)
        .ok_or_else(|| format!("no `{data}` array"))?;
    let indexed = match el.child("ReferenceInformationType").and_then(Node::text) {
        Some("IndexToDirect" | "Index") => true,
        Some("Direct") => false,
        _ => el.child(index).is_some(),
    };
    let index = if indexed {
        Some(
            el.child(index)
                .and_then(|n| n.prop(0))
                .and_then(Prop::as_i64s)
                .ok_or_else(|| format!("no `{index}` array"))?,
        )
    } else {
        None
    };
    Ok(Layer {
        mapping,
        data: values,
        index,
        width,
    })
}

/// The triangles of a mesh, and where each corner came from in the file.
#[derive(Default)]
struct Tris {
    vertices: Vec<u32>,
    /// Position in `PolygonVertexIndex` of each triangle corner: what
    /// per-polygon-vertex layers are indexed by.
    corner: Vec<u32>,
    /// The polygon each triangle came from.
    poly: Vec<u32>,
}

/// The values of one layer laid out on the mesh it belongs to.
fn layer_attribute<T: Clone>(
    layer: &Layer<'_>,
    vertices: usize,
    tris: &Tris,
    make: impl Fn(&[f64]) -> T,
) -> Option<(Domain, Vec<T>)> {
    let w = layer.width;
    let at = |item: usize| -> Option<T> {
        let e = layer.element(item)?;
        Some(make(&layer.data[e * w..e * w + w]))
    };
    match layer.mapping {
        Mapping::Vertex => (0..vertices)
            .map(at)
            .collect::<Option<Vec<_>>>()
            .map(|v| (Domain::Vertex, v)),
        Mapping::Corner => tris
            .corner
            .iter()
            .map(|c| at(*c as usize))
            .collect::<Option<Vec<_>>>()
            .map(|v| (Domain::Corner, v)),
        Mapping::Poly => tris
            .poly
            .iter()
            .map(|p| at(*p as usize))
            .collect::<Option<Vec<_>>>()
            .map(|v| (Domain::Face, v)),
        Mapping::All => at(0).map(|v| (Domain::Corner, vec![v; tris.corner.len()])),
    }
}

/// Which of a model's materials each triangle uses.
enum Slots {
    /// No material layer.
    None,
    All(i64),
    PerFace(Vec<i64>),
}

/// A geometry read once, ready to be placed on any number of models.
struct Parsed {
    mesh: Mesh<f64>,
    slots: Slots,
}

fn parse_geometry(node: &Node, name: &str, notes: &mut Notes) -> Option<Parsed> {
    let coords = node
        .child("Vertices")
        .and_then(|n| n.prop(0))
        .and_then(Prop::as_f64s)?;
    if coords.len() % 3 != 0 {
        notes.bad_geometry += 1;
        return None;
    }
    let positions: Vec<Vec3<f64>> = coords
        .as_chunks::<3>()
        .0
        .iter()
        .map(|c| Vec3::new(c[0], c[1], c[2]))
        .collect();
    let raw = node
        .child("PolygonVertexIndex")
        .and_then(|n| n.prop(0))
        .and_then(Prop::as_i64s)?;

    // Fan-triangulate. A negative index closes its polygon and is stored as the
    // bitwise complement of the last vertex.
    let mut tris = Tris::default();
    let mut polygon: Vec<(u32, u32)> = Vec::new();
    let mut poly_index = 0u32;
    let mut dropped = 0usize;
    for (corner, value) in raw.iter().enumerate() {
        let (vertex, closes) = if *value < 0 {
            (!*value, true)
        } else {
            (*value, false)
        };
        match usize::try_from(vertex) {
            Ok(v) if v < positions.len() => polygon.push((v as u32, corner as u32)),
            // An index outside the vertex list poisons its polygon.
            _ => polygon.push((u32::MAX, corner as u32)),
        }
        if !closes {
            continue;
        }
        if polygon.len() < 3 || polygon.iter().any(|(v, _)| *v == u32::MAX) {
            dropped += 1;
        } else {
            for k in 1..polygon.len() - 1 {
                for (v, c) in [polygon[0], polygon[k], polygon[k + 1]] {
                    tris.vertices.push(v);
                    tris.corner.push(c);
                }
                tris.poly.push(poly_index);
            }
        }
        polygon.clear();
        poly_index += 1;
    }
    if !polygon.is_empty() {
        dropped += 1;
    }
    notes.dropped_polygons += dropped;
    if tris.vertices.is_empty() {
        return None;
    }

    let vertices = positions.len();
    let mut mesh = Mesh::from_triangles(positions, std::mem::take(&mut tris.vertices));
    mesh.name = name.to_string();

    let mut dropped = Vec::new();
    let mut dropped_layer = |kind: &str, why: String| {
        dropped.push(format!("{kind} ({why})"));
    };

    let mut uv_sets = 0usize;
    let mut color_sets = 0usize;
    let mut slots = Slots::None;
    let mut have_normals = false;
    for el in &node.children {
        match el.name.as_str() {
            "LayerElementNormal" if !have_normals => {
                match read_layer(el, "Normals", "NormalsIndex", 3) {
                    Ok(layer) => {
                        match layer_attribute(&layer, vertices, &tris, |v| {
                            Vec3::new(v[0], v[1], v[2])
                        }) {
                            Some((domain, values)) => {
                                mesh.attributes.set(
                                    names::NORMAL,
                                    domain,
                                    AttributeData::Vec3(values),
                                );
                                have_normals = true;
                            }
                            None => dropped_layer("normals", "indices out of range".into()),
                        }
                    }
                    Err(why) => dropped_layer("normals", why),
                }
            }
            "LayerElementUV" => match read_layer(el, "UV", "UVIndex", 2) {
                Ok(layer) => {
                    match layer_attribute(&layer, vertices, &tris, |v| Vec2::new(v[0], v[1])) {
                        Some((domain, values)) => {
                            let name = if uv_sets == 0 {
                                names::UV.to_string()
                            } else {
                                format!("{}{uv_sets}", names::UV)
                            };
                            uv_sets += 1;
                            mesh.attributes
                                .set(name, domain, AttributeData::Vec2(values));
                        }
                        None => dropped_layer("uv", "indices out of range".into()),
                    }
                }
                Err(why) => dropped_layer("uv", why),
            },
            "LayerElementColor" => match read_layer(el, "Colors", "ColorIndex", 4) {
                Ok(layer) => {
                    match layer_attribute(&layer, vertices, &tris, |v| {
                        Vec4::new(v[0], v[1], v[2], v[3])
                    }) {
                        Some((domain, values)) => {
                            let name = if color_sets == 0 {
                                names::COLOR.to_string()
                            } else {
                                format!("{}{color_sets}", names::COLOR)
                            };
                            color_sets += 1;
                            mesh.attributes
                                .set(name, domain, AttributeData::Vec4(values));
                        }
                        None => dropped_layer("colour", "indices out of range".into()),
                    }
                }
                Err(why) => dropped_layer("colour", why),
            },
            "LayerElementMaterial" if matches!(slots, Slots::None) => {
                let found = mapping_of(el).and_then(|mapping| {
                    let materials = el
                        .child("Materials")
                        .and_then(|n| n.prop(0))
                        .and_then(Prop::as_i64s)
                        .ok_or_else(|| "no `Materials` array".to_string())?;
                    let pick = |item: usize| materials.get(item).copied().unwrap_or(-1);
                    Ok(match mapping {
                        Mapping::All => Slots::All(pick(0)),
                        Mapping::Poly => {
                            Slots::PerFace(tris.poly.iter().map(|p| pick(*p as usize)).collect())
                        }
                        Mapping::Corner => Slots::PerFace(
                            tris.corner
                                .as_chunks::<3>()
                                .0
                                .iter()
                                .map(|c| pick(c[0] as usize))
                                .collect(),
                        ),
                        Mapping::Vertex => Slots::PerFace(
                            mesh.indices
                                .as_chunks::<3>()
                                .0
                                .iter()
                                .map(|c| pick(c[0] as usize))
                                .collect(),
                        ),
                    })
                });
                match found {
                    Ok(s) => slots = s,
                    Err(why) => dropped_layer("material", why),
                }
            }
            "LayerElementTangent"
            | "LayerElementBinormal"
            | "LayerElementSmoothing"
            | "LayerElementVisibility"
            | "LayerElementUserData"
            | "LayerElementPolygonGroup" => {
                notes.unread(format!(
                    "{} layer",
                    el.name.trim_start_matches("LayerElement")
                ));
            }
            _ => {}
        }
    }

    notes.dropped_layers.extend(dropped);
    if mesh.validate().is_err() {
        notes.bad_geometry += 1;
        return None;
    }
    Some(Parsed { mesh, slots })
}

// ---------------------------------------------------------------------------
// Transforms
// ---------------------------------------------------------------------------

fn translation(v: [f64; 3]) -> Mat4<f64> {
    Mat4::from_translation(Vec3::new(v[0], v[1], v[2]))
}

fn axis_rotation(axis: usize, degrees: f64) -> Mat4<f64> {
    let unit = match axis {
        0 => Vec3::unit_x(),
        1 => Vec3::unit_y(),
        _ => Vec3::unit_z(),
    };
    let q = Quat::from_axis_angle(unit, degrees.to_radians());
    Mat4::from_linear_translation(q.to_mat3(), Vec3::zero())
}

/// The matrix of an Euler triple. The order name lists the axes in the order
/// they are applied, so `XYZ` is `Rz * Ry * Rx`.
fn euler_matrix(degrees: [f64; 3], order: i64) -> Mat4<f64> {
    let sequence: [usize; 3] = match order {
        1 => [0, 2, 1],
        2 => [1, 2, 0],
        3 => [1, 0, 2],
        4 => [2, 0, 1],
        5 => [2, 1, 0],
        _ => [0, 1, 2],
    };
    sequence.iter().fold(Mat4::identity(), |m, axis| {
        axis_rotation(*axis, degrees[*axis]) * m
    })
}

/// The node's local matrix and, when it has one, its geometric transform.
///
/// The FBX SDK's chain, from the documentation of `FbxNode`:
///
/// ```text
/// T * Roff * Rp * Rpre * R * Rpost^-1 * Rp^-1 * Soff * Sp * S * Sp^-1
/// ```
///
/// The geometric transform moves the node's own geometry and is not inherited
/// by its children.
fn local_matrices(p: &Props<'_>, notes: &mut Notes) -> (Mat4<f64>, Option<Mat4<f64>>) {
    let vector = |key: &str, default: f64| p.vec3(key).unwrap_or([default; 3]);
    let neg = |v: [f64; 3]| [-v[0], -v[1], -v[2]];

    let mut order = p.i64("RotationOrder").unwrap_or(0);
    if order == 6 {
        // Spheric XYZ interpolates differently but poses the same.
        notes.spheric_order += 1;
        order = 0;
    }
    let rotation_pivot = vector("RotationPivot", 0.0);
    let scaling_pivot = vector("ScalingPivot", 0.0);
    // Pre- and post-rotation belong to the node only while its rotation is
    // active, which a file that never says is taken to mean.
    let active = p.bool("RotationActive").unwrap_or(true);

    let mut m = translation(vector("Lcl Translation", 0.0))
        * translation(vector("RotationOffset", 0.0))
        * translation(rotation_pivot);
    if active {
        m = m * euler_matrix(vector("PreRotation", 0.0), 0);
    }
    m = m * euler_matrix(vector("Lcl Rotation", 0.0), order);
    if active {
        // A rotation matrix's inverse is its transpose.
        m = m * euler_matrix(vector("PostRotation", 0.0), 0).transpose();
    }
    let s = vector("Lcl Scaling", 1.0);
    m = m
        * translation(neg(rotation_pivot))
        * translation(vector("ScalingOffset", 0.0))
        * translation(scaling_pivot)
        * Mat4::from_scale(Vec3::new(s[0], s[1], s[2]))
        * translation(neg(scaling_pivot));

    let gt = vector("GeometricTranslation", 0.0);
    let gr = vector("GeometricRotation", 0.0);
    let gs = vector("GeometricScaling", 1.0);
    let geometric = (gt != [0.0; 3] || gr != [0.0; 3] || gs != [1.0; 3]).then(|| {
        translation(gt) * euler_matrix(gr, order) * Mat4::from_scale(Vec3::new(gs[0], gs[1], gs[2]))
    });
    (m, geometric)
}

// ---------------------------------------------------------------------------
// Frame and units
// ---------------------------------------------------------------------------

fn axis_from(index: Option<i64>, sign: Option<i64>, default: (i64, i64)) -> Axis {
    let i = index.unwrap_or(default.0);
    let positive = sign.unwrap_or(default.1) >= 0;
    match (i, positive) {
        (0, true) => Axis::XPos,
        (0, false) => Axis::XNeg,
        (2, true) => Axis::ZPos,
        (2, false) => Axis::ZNeg,
        (_, true) => Axis::YPos,
        (_, false) => Axis::YNeg,
    }
}

/// The frame the file's `GlobalSettings` describes, and a uniform scale to put
/// on the roots when the unit is not one the engine names.
fn frame_of(tree: &Tree, context: &ImportContext, notes: &mut Notes) -> (CoordinateFrame, f64) {
    let default = CoordinateFrame::GLTF.with_unit(LengthUnit::Centimetre);
    let Some(settings) = tree.section("GlobalSettings") else {
        return (context.assume_frame.unwrap_or(default), 1.0);
    };
    let mut own = PropMap::new();
    collect_props(settings, &mut own);
    let p = Props {
        own,
        template: None,
    };

    // FBX names the up axis, the axis toward the viewer ("front") and the one
    // that points right ("coord"). The frame names forward, which is away from
    // the viewer.
    let right = axis_from(p.i64("CoordAxis"), p.i64("CoordAxisSign"), (0, 1));
    let up = axis_from(p.i64("UpAxis"), p.i64("UpAxisSign"), (1, 1));
    let forward = axis_from(p.i64("FrontAxis"), p.i64("FrontAxisSign"), (2, 1)).opposite();

    // One FBX unit is `UnitScaleFactor` centimetres.
    let mut factor = p.f64("UnitScaleFactor").unwrap_or(1.0);
    if !(factor.is_finite() && factor > 0.0) {
        notes.lines.push(format!(
            "UnitScaleFactor {factor} is not a positive number; taken as 1 (centimetres)"
        ));
        factor = 1.0;
    }
    let metres = factor / 100.0;
    let known = [
        LengthUnit::Metre,
        LengthUnit::Centimetre,
        LengthUnit::Millimetre,
        LengthUnit::Kilometre,
        LengthUnit::Inch,
        LengthUnit::Foot,
    ]
    .into_iter()
    .find(|u| (u.to_metres() - metres).abs() <= 1e-9 * u.to_metres());
    let (unit, scale) = match known {
        Some(unit) => (unit, 1.0),
        None => {
            notes.lines.push(format!(
                "UnitScaleFactor {factor} matches no known unit; coordinates scaled by {factor} into centimetres"
            ));
            (LengthUnit::Centimetre, factor)
        }
    };

    let frame = CoordinateFrame {
        right,
        up,
        forward,
        unit,
    };
    if !frame.is_valid() {
        notes.lines.push(format!(
            "the file's axes ({right:?} right, {up:?} up, {forward:?} forward) are not perpendicular; Y-up assumed"
        ));
        return (default.with_unit(unit), scale);
    }
    (frame, scale)
}

// ---------------------------------------------------------------------------
// Materials and textures
// ---------------------------------------------------------------------------

/// The slot a texture connected to this material property fills.
fn texture_slot(property: &str) -> Option<&'static str> {
    Some(match property {
        "DiffuseColor" | "Maya|baseColor" | "base_color" => "base_color",
        "NormalMap" | "Maya|normalCamera" => "normal",
        "Bump" => "bump",
        "EmissiveColor" | "Maya|emissionColor" => "emissive",
        "SpecularColor" | "SpecularFactor" => "specular",
        "TransparentColor" | "TransparencyFactor" | "Opacity" => "opacity",
        "ShininessExponent" | "Shininess" => "shininess",
        "ReflectionColor" => "reflection",
        "DisplacementColor" => "displacement",
        "AmbientColor" => "ambient",
        _ => return None,
    })
}

fn is_absolute(path: &str) -> bool {
    path.starts_with('/') || path.as_bytes().get(1) == Some(&b':')
}

fn clean_path(raw: &str) -> String {
    let path = raw.replace('\\', "/");
    if is_absolute(&path) && !Path::new(&path).exists() {
        // A path from the machine the file was made on is no use here.
        return path.rsplit('/').next().unwrap_or(&path).to_string();
    }
    path
}

/// The file a Texture or Video object names.
fn file_of(node: &Node) -> Option<String> {
    let text = |name: &str| {
        node.child(name)
            .and_then(Node::text)
            .map(str::trim)
            .filter(|s| !s.is_empty())
    };
    let raw = text("RelativeFilename")
        .or_else(|| text("FileName"))
        .or_else(|| text("Filename"))?;
    Some(clean_path(raw))
}

fn has_content(video: &Node) -> bool {
    video
        .child("Content")
        .and_then(|n| n.prop(0))
        .is_some_and(|p| match p {
            Prop::Raw(b) => !b.is_empty(),
            Prop::Str(s) => !s.is_empty(),
            _ => false,
        })
}

fn color3(v: [f64; 3], factor: f64) -> [f32; 3] {
    [
        (v[0] * factor) as f32,
        (v[1] * factor) as f32,
        (v[2] * factor) as f32,
    ]
}

fn read_material(graph: &Graph<'_>, obj: &Obj<'_>, notes: &mut Notes) -> Material {
    let p = graph.props(obj);
    let mut material = Material::named(if obj.name.is_empty() {
        "material".to_string()
    } else {
        obj.name.clone()
    });

    // Diffuse: FBX 7 says `DiffuseColor`, files from older SDKs `Diffuse`.
    let diffuse = p
        .vec3("DiffuseColor")
        .or_else(|| p.vec3("Diffuse"))
        .unwrap_or([0.8; 3]);
    let rgb = color3(diffuse, p.f64("DiffuseFactor").unwrap_or(1.0));

    // Opacity and transparency are two spellings of one thing, and exporters
    // write either or both (Blender writes both, consistently). The least
    // opaque reading wins.
    let mut alpha = p.f64("Opacity");
    if let Some(t) = p.f64("TransparencyFactor") {
        let from_factor = 1.0 - t;
        alpha = Some(alpha.map_or(from_factor, |a| a.min(from_factor)));
    }
    if alpha.is_none()
        && let Some(c) = p.vec3("TransparentColor")
    {
        // No scalar at all: the colour is how transparent, per channel.
        alpha = Some(1.0 - (c[0] + c[1] + c[2]) / 3.0);
    }
    let alpha = alpha.unwrap_or(1.0).clamp(0.0, 1.0) as f32;
    material.base_color = [rgb[0], rgb[1], rgb[2], alpha];

    let emissive = p
        .vec3("EmissiveColor")
        .or_else(|| p.vec3("Emissive"))
        .unwrap_or([0.0; 3]);
    material.emissive = color3(emissive, p.f64("EmissiveFactor").unwrap_or(1.0));

    if let Some(model) = obj
        .node
        .child("ShadingModel")
        .and_then(Node::text)
        .filter(|s| !s.is_empty())
    {
        material
            .extras
            .insert("fbx_shading_model".into(), model.to_ascii_lowercase());
    }
    if let Some(s) = p.vec3("SpecularColor").or_else(|| p.vec3("Specular")) {
        let c = color3(s, p.f64("SpecularFactor").unwrap_or(1.0));
        material.extras.insert(
            "specular_color".into(),
            format!("{} {} {}", c[0], c[1], c[2]),
        );
    }
    if let Some(n) = p.f64("ShininessExponent").or_else(|| p.f64("Shininess")) {
        material.extras.insert("shininess".into(), n.to_string());
        // Blinn-Phong exponent to a GGX-style roughness.
        material.roughness = (2.0 / (n.max(0.0) + 2.0)).sqrt().clamp(0.0, 1.0) as f32;
    }

    for (texture, property) in graph
        .by_dst
        .get(&obj.id)
        .into_iter()
        .flatten()
        .filter_map(|i| {
            let c = &graph.conns[*i];
            let t = graph.objects.get(&c.src).filter(|o| o.class == "Texture")?;
            Some((t, c.prop?))
        })
    {
        let Some(slot) = texture_slot(property) else {
            if !notes.unknown_texture_slots.iter().any(|s| s == property) {
                notes.unknown_texture_slots.push(property.to_string());
            }
            continue;
        };
        if material.textures.contains_key(slot) {
            continue;
        }
        let video = graph.sources(texture.id, "Video").next().map(|(v, _)| v);
        if video.is_some_and(|v| has_content(v.node)) {
            notes.embedded_media += 1;
        }
        let Some(path) = file_of(texture.node).or_else(|| video.and_then(|v| file_of(v.node)))
        else {
            continue;
        };
        material.textures.insert(slot.into(), path);

        let tp = graph.props(texture);
        let moved = tp.vec3("Translation").is_some_and(|v| v != [0.0; 3])
            || tp.vec3("Rotation").is_some_and(|v| v != [0.0; 3])
            || tp.vec3("Scaling").is_some_and(|v| v != [1.0; 3]);
        if moved {
            notes.texture_transforms += 1;
        }
    }
    material
}

// ---------------------------------------------------------------------------
// The document
// ---------------------------------------------------------------------------

#[derive(PartialEq, Eq, Hash)]
struct MeshKey {
    geometry: i64,
    /// The model, when its geometric transform makes its copy its own.
    placed_by: Option<i64>,
    /// Document material per slot, when faces are tagged by it.
    materials: Vec<usize>,
}

struct Builder<'a> {
    graph: &'a Graph<'a>,
    document: Document<f64>,
    notes: Notes,
    material_of: HashMap<i64, usize>,
    parsed: HashMap<i64, Option<Parsed>>,
    uses: HashMap<i64, usize>,
    meshes: HashMap<MeshKey, EntityId>,
    used_geometry: HashSet<i64>,
}

/// Build the document.
pub(super) fn build(tree: &Tree, context: &ImportContext) -> Result<Document<f64>> {
    let objects = tree.section("Objects").ok_or_else(|| {
        IronError::parse(
            "fbx",
            Location::Unknown,
            "the file has no Objects section, so it holds no geometry",
        )
    })?;
    let graph = Graph::new(tree, objects);
    let mut notes = Notes {
        unnamed_objects: graph.unnamed,
        ..Notes::default()
    };

    let (frame, root_scale) = frame_of(tree, context, &mut notes);
    let mut builder = Builder {
        graph: &graph,
        document: Document::new(frame),
        notes,
        material_of: HashMap::new(),
        parsed: HashMap::new(),
        uses: HashMap::new(),
        meshes: HashMap::new(),
        used_geometry: HashSet::new(),
    };

    builder.read_materials();
    builder.build_scene()?;

    if root_scale != 1.0 {
        let roots = builder.document.scene.roots.clone();
        for r in roots {
            let t = &mut builder.document.scene.nodes[r].transform;
            t.translation *= root_scale;
            t.scale *= root_scale;
        }
    }
    builder.finish(tree);
    Ok(builder.document)
}

impl<'a> Builder<'a> {
    fn read_materials(&mut self) {
        let graph = self.graph;
        for id in &graph.order {
            let obj = &graph.objects[id];
            if obj.class != "Material" {
                continue;
            }
            let material = read_material(graph, obj, &mut self.notes);
            self.document.add_material(material);
            self.material_of
                .insert(*id, self.document.materials.len() - 1);
        }
    }

    fn build_scene(&mut self) -> Result<()> {
        let graph = self.graph;

        // The hierarchy: Model to Model `OO` connections, first parent wins.
        let mut parent_of: HashMap<i64, i64> = HashMap::new();
        let mut children: HashMap<i64, Vec<i64>> = HashMap::new();
        for c in &graph.conns {
            if c.prop.is_some() {
                continue;
            }
            let is_model = |id: i64| graph.objects.get(&id).is_some_and(|o| o.class == "Model");
            if !is_model(c.src) || !is_model(c.dst) || c.src == c.dst {
                continue;
            }
            if parent_of.contains_key(&c.src) {
                self.notes.extra_parents += 1;
                continue;
            }
            parent_of.insert(c.src, c.dst);
            children.entry(c.dst).or_default().push(c.src);
        }

        let models: Vec<i64> = graph
            .order
            .iter()
            .copied()
            .filter(|id| graph.objects[id].class == "Model")
            .collect();

        // How many models share each geometry, so the last one can take it.
        for model in &models {
            for (g, _) in graph.sources(*model, "Geometry") {
                if g.sub == "Mesh" {
                    *self.uses.entry(g.id).or_default() += 1;
                }
            }
        }

        let mut visited: HashSet<i64> = HashSet::new();
        let mut roots: Vec<i64> = models
            .iter()
            .copied()
            .filter(|m| !parent_of.contains_key(m))
            .collect();
        loop {
            for root in std::mem::take(&mut roots) {
                // Depth-first, children in connection order.
                let mut stack: Vec<(i64, Option<usize>)> = vec![(root, None)];
                while let Some((model, parent)) = stack.pop() {
                    if !visited.insert(model) {
                        continue;
                    }
                    let index = self.add_model(model, parent)?;
                    if let Some(kids) = children.get(&model) {
                        for kid in kids.iter().rev() {
                            stack.push((*kid, Some(index)));
                        }
                    }
                }
            }
            // A model never reached is in a parent cycle; it becomes a root.
            match models.iter().copied().find(|m| !visited.contains(m)) {
                Some(m) => {
                    self.notes.cycles += 1;
                    roots.push(m);
                }
                None => break,
            }
        }

        let unplaced = graph
            .order
            .iter()
            .filter(|id| {
                let o = &graph.objects[id];
                o.class == "Geometry" && o.sub == "Mesh" && !self.used_geometry.contains(id)
            })
            .count();
        self.notes.orphan_geometry = unplaced;
        Ok(())
    }

    fn add_model(&mut self, model: i64, parent: Option<usize>) -> Result<usize> {
        let graph = self.graph;
        let obj = &graph.objects[&model];
        let p = graph.props(obj);

        let name = if obj.name.is_empty() {
            format!("node{}", self.document.scene.len())
        } else {
            obj.name.clone()
        };
        let mut node = SceneNode::new(name);
        let (local, geometric) = local_matrices(&p, &mut self.notes);
        node.transform = Transform::from_mat4(&local);
        node.visible =
            p.f64("Visibility").is_none_or(|v| v != 0.0) && p.f64("Show").is_none_or(|v| v != 0.0);
        node.metadata.insert("fbx_id".into(), model.to_string());
        if !obj.sub.is_empty() && obj.sub != "Mesh" {
            node.metadata.insert("fbx_type".into(), obj.sub.to_string());
            if obj.sub != "Null" && obj.sub != "Root" {
                self.notes
                    .unread(format!("Model:{} (kept as an empty node)", obj.sub));
            }
        }

        let materials: Vec<usize> = graph
            .sources(model, "Material")
            .filter_map(|(m, _)| self.material_of.get(&m.id).copied())
            .collect();

        for (g, _) in graph.sources(model, "Geometry") {
            if g.sub != "Mesh" {
                self.notes.unread(format!("Geometry:{}", g.sub));
                continue;
            }
            self.used_geometry.insert(g.id);
            if let Some((mesh, material)) =
                self.instantiate(g, model, geometric.as_ref(), &materials, &obj.name)
            {
                node.geometry.push(GeometryRef::Mesh(mesh));
                if node.material.is_none() {
                    node.material = material;
                }
            }
        }
        self.document.scene.add(node, parent)
    }

    /// Place a geometry on a model: the mesh to reference and the node's own
    /// material, when one material covers every face.
    fn instantiate(
        &mut self,
        geometry: &Obj<'a>,
        model: i64,
        geometric: Option<&Mat4<f64>>,
        materials: &[usize],
        model_name: &str,
    ) -> Option<(EntityId, Option<EntityId>)> {
        let id = geometry.id;
        if !self.parsed.contains_key(&id) {
            let parsed = parse_geometry(geometry.node, &geometry.name, &mut self.notes);
            self.parsed.insert(id, parsed);
        }
        let remaining = self.uses.get_mut(&id).map(|n| {
            *n = n.saturating_sub(1);
            *n
        });
        let parsed = self.parsed.get(&id)?.as_ref()?;

        let doc_material = |slot: i64| -> Option<usize> {
            usize::try_from(slot)
                .ok()
                .and_then(|s| materials.get(s).copied())
        };
        let (per_face, single): (Option<Vec<i64>>, Option<usize>) = match &parsed.slots {
            Slots::None => (None, materials.first().copied()),
            Slots::All(s) => (None, doc_material(*s)),
            Slots::PerFace(v) => match v.first() {
                Some(first) if v.iter().all(|s| s == first) => (None, doc_material(*first)),
                _ if materials.is_empty() => (None, None),
                _ => (
                    Some(
                        v.iter()
                            .map(|s| doc_material(*s).map_or(-1, |m| m as i64))
                            .collect(),
                    ),
                    None,
                ),
            },
        };
        let node_material = single.map(|m| self.document.materials[m].id);

        let key = MeshKey {
            geometry: id,
            placed_by: geometric.map(|_| model),
            materials: if per_face.is_some() {
                materials.to_vec()
            } else {
                Vec::new()
            },
        };
        if let Some(mesh) = self.meshes.get(&key) {
            return Some((*mesh, node_material));
        }

        let mut mesh = if remaining == Some(0) {
            self.parsed.remove(&id)?.map(|p| p.mesh)?
        } else {
            parsed.mesh.clone()
        };
        if mesh.name.is_empty() {
            mesh.name = model_name.to_string();
        }
        if let Some(m) = geometric {
            mesh.transform(m);
        }
        if let Some(faces) = per_face {
            mesh.attributes
                .set(names::MATERIAL, Domain::Face, AttributeData::Int(faces));
        }
        let mesh_id = self.document.add_mesh(mesh);
        self.meshes.insert(key, mesh_id);
        Some((mesh_id, node_material))
    }

    fn finish(&mut self, tree: &Tree) {
        let graph = self.graph;
        for id in &graph.order {
            let o = &graph.objects[id];
            match o.class {
                "Model" | "Material" | "Texture" | "Video" | "Geometry" => {}
                other => {
                    let what = if o.sub.is_empty() {
                        other.to_string()
                    } else {
                        format!("{other}:{}", o.sub)
                    };
                    self.notes.unread(what);
                }
            }
        }

        let creator = tree
            .section("Creator")
            .or_else(|| {
                tree.section("FBXHeaderExtension")
                    .and_then(|h| h.child("Creator"))
            })
            .and_then(Node::text);
        if let Some(c) = creator {
            self.document
                .metadata
                .insert("creator".into(), c.to_string());
        }
        if tree.version != 0 {
            self.document
                .metadata
                .insert("fbx_version".into(), tree.version.to_string());
        }

        let doc = &mut self.document;
        let version = if tree.version == 0 {
            "FBX".to_string()
        } else {
            format!("FBX {}.{}", tree.version / 1000, tree.version % 1000 / 100)
        };
        doc.record(
            "import_fbx",
            format!(
                "{version} {}: {} mesh(es), {} node(s), {} material(s)",
                if tree.binary { "binary" } else { "ASCII" },
                doc.meshes.len(),
                doc.scene.len(),
                doc.materials.len(),
            ),
        );

        let n = &self.notes;
        let mut lines = n.lines.clone();
        if !n.unread.is_empty() {
            let list: Vec<String> = n.unread.iter().map(|(k, v)| format!("{k} x{v}")).collect();
            lines.push(format!(
                "not read (rest pose only; no animation, skinning, cameras or lights): {}",
                list.join(", ")
            ));
        }
        if n.dropped_polygons > 0 {
            lines.push(format!(
                "{} polygon(s) dropped: fewer than three corners, a vertex index out of range, or never closed",
                n.dropped_polygons
            ));
        }
        if n.bad_geometry > 0 {
            lines.push(format!(
                "{} geometry object(s) unreadable and skipped",
                n.bad_geometry
            ));
        }
        if !n.dropped_layers.is_empty() {
            lines.push(format!("layers dropped: {}", n.dropped_layers.join(", ")));
        }
        if n.embedded_media > 0 {
            lines.push(format!(
                "{} embedded texture image(s) not extracted; the texture's file name is kept",
                n.embedded_media
            ));
        }
        if n.texture_transforms > 0 {
            lines.push(format!(
                "{} texture UV transform(s) (translation, rotation, scaling) ignored",
                n.texture_transforms
            ));
        }
        if !n.unknown_texture_slots.is_empty() {
            lines.push(format!(
                "textures on material properties with no slot ignored: {}",
                n.unknown_texture_slots.join(", ")
            ));
        }
        if n.extra_parents > 0 {
            lines.push(format!(
                "{} second parent connection(s) ignored; the first parent wins",
                n.extra_parents
            ));
        }
        if n.cycles > 0 {
            lines.push(format!(
                "{} model(s) in a parent cycle were made roots",
                n.cycles
            ));
        }
        if n.orphan_geometry > 0 {
            lines.push(format!(
                "{} mesh geometry object(s) connected to no model, so not placed",
                n.orphan_geometry
            ));
        }
        if n.spheric_order > 0 {
            lines.push(format!(
                "{} model(s) use spheric XYZ rotation order, read as XYZ",
                n.spheric_order
            ));
        }
        if n.unnamed_objects > 0 {
            lines.push(format!(
                "{} object(s) with no numeric id skipped",
                n.unnamed_objects
            ));
        }
        for line in lines {
            doc.record("import_fbx", line);
        }
    }
}
