//! 3MF, the 3D Manufacturing Format: a zip package whose `3D/3dmodel.model`
//! part is an XML document of meshes, assemblies and materials.
//!
//! ## What is read
//!
//! | 3MF | Document |
//! |---|---|
//! | `<object>` with a `<mesh>` | a [`Mesh`], stored once and instanced by every use |
//! | `<components>` | child nodes, each with its 3x4 `transform` |
//! | `<build><item transform>` | a root node placing the object |
//! | `unit` | the document frame's length unit (default millimetre) |
//! | `<basematerials>` | [`Material`]s, picked per face by `pid`/`pindex`/`p1` |
//! | `<m:colorgroup>` (core 1.1+) | per-corner `color` attribute, linear RGBA |
//! | `<metadata>` | document metadata |
//!
//! A 3MF object that uses one base material throughout puts it on the node; one
//! that mixes several carries a per-face `material` attribute indexing the
//! document's material table, the same convention the glTF reader uses.
//!
//! Colours in a 3MF are sRGB; the document holds linear, so they are converted
//! here, once.
//!
//! ## What is not
//!
//! Recorded in the provenance when a file uses it: texture groups, composite
//! and multi-properties materials, the slice and beam-lattice extensions, and
//! components that live in another part of the package (production extension).
//!
//! A matrix with shear is not representable by a translate/rotate/scale node;
//! it is decomposed the way every reader here decomposes one, which drops it.
//!
//! ## Builds without the `threemf` feature
//!
//! The format is still named and detected, and reading one says that this build
//! cannot.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::Result;

/// Reads 3MF packages.
pub struct ThreeMfImporter;

impl Importer for ThreeMfImporter {
    fn format(&self) -> Format {
        Format::ThreeMf
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<iron_geom::Document<f64>> {
        read(bytes, context)
    }
}

#[cfg(not(feature = "threemf"))]
fn read(_bytes: &[u8], _context: &ImportContext) -> Result<iron_geom::Document<f64>> {
    Err(iron_core::IronError::refused(
        "this build cannot read 3MF: iron-formats was compiled without its `threemf` feature",
    ))
}

#[cfg(feature = "threemf")]
fn read(bytes: &[u8], context: &ImportContext) -> Result<iron_geom::Document<f64>> {
    imp::read(bytes, context)
}

#[cfg(feature = "threemf")]
mod imp {
    use crate::format::reserve_for;
    use crate::registry::ImportContext;
    use iron_core::{
        CoordinateFrame, EntityId, IronError, LengthUnit, Location, Mat4, Result, Transform, Vec3,
        Vec4,
    };
    use iron_geom::attribute::{AttributeData, Domain, names};
    use iron_geom::{Document, GeometryRef, Material, Mesh, Node};
    use roxmltree::Node as Xml;
    use std::collections::{BTreeSet, HashMap};
    use std::io::Read;

    /// The most a single XML part may inflate to. A zip declares its own sizes,
    /// so the limit is applied to what is actually read. The part is parsed
    /// into a DOM several times its own size, and a zip of repetitive XML
    /// compresses ~1000:1, so this stays well under available memory.
    const MAX_PART_BYTES: u64 = 256 << 20;
    /// The deepest component nesting followed; deeper is a cycle or an attack.
    const MAX_DEPTH: usize = 64;
    /// The most nodes a build may instantiate, so that components that
    /// reference components exponentially cannot ask for the moon.
    const MAX_NODES: usize = 1_000_000;

    fn bad(detail: impl Into<String>) -> IronError {
        IronError::parse("3mf", Location::Unknown, detail)
    }

    struct Triangle {
        v: [u32; 3],
        pid: Option<u32>,
        p: [Option<u32>; 3],
    }

    enum Body {
        Mesh {
            vertices: Vec<[f64; 3]>,
            triangles: Vec<Triangle>,
        },
        Components(Vec<(u32, [f64; 12])>),
        Empty,
    }

    struct Object {
        name: Option<String>,
        kind: Option<String>,
        pid: Option<u32>,
        pindex: Option<u32>,
        body: Body,
    }

    struct BuildItem {
        object: u32,
        transform: [f64; 12],
        part_number: Option<String>,
    }

    const IDENTITY: [f64; 12] = [1., 0., 0., 0., 1., 0., 0., 0., 1., 0., 0., 0.];

    pub(super) fn read(bytes: &[u8], _context: &ImportContext) -> Result<Document<f64>> {
        let xml = model_part(bytes)?;
        let parsed = roxmltree::Document::parse(&xml)
            .map_err(|e| bad(format!("the model part is not valid XML: {e}")))?;
        let root = parsed.root_element();
        if root.tag_name().name() != "model" {
            return Err(bad("the model part's root element is not <model>"));
        }

        let unit = match root.attribute("unit").unwrap_or("millimeter") {
            "micron" => LengthUnit::Micrometre,
            "millimeter" => LengthUnit::Millimetre,
            "centimeter" => LengthUnit::Centimetre,
            "inch" => LengthUnit::Inch,
            "foot" => LengthUnit::Foot,
            "meter" => LengthUnit::Metre,
            other => return Err(bad(format!("unknown unit `{other}`"))),
        };
        let mut document = Document::new(CoordinateFrame::CAD_MM.with_unit(unit));
        let mut omitted: BTreeSet<String> = BTreeSet::new();

        for meta in children(root, "metadata") {
            if let (Some(name), Some(text)) = (meta.attribute("name"), meta.text()) {
                document
                    .metadata
                    .insert(name.to_string(), text.trim().to_string());
            }
        }

        // Resources.
        let mut objects: HashMap<u32, Object> = HashMap::new();
        let mut object_order: Vec<u32> = Vec::new();
        // Resource id -> document material index per entry.
        let mut base_groups: HashMap<u32, Vec<usize>> = HashMap::new();
        let mut color_groups: HashMap<u32, Vec<[f32; 4]>> = HashMap::new();

        if let Some(resources) = child(root, "resources") {
            for res in resources.children().filter(Xml::is_element) {
                let id = res.attribute("id").and_then(|s| s.parse::<u32>().ok());
                match (res.tag_name().name(), id) {
                    ("basematerials", Some(id)) => {
                        let mut indices = Vec::new();
                        for base in children(res, "base") {
                            let mut material = Material::named(
                                base.attribute("name").unwrap_or("material").to_string(),
                            );
                            if let Some(c) = base.attribute("displaycolor").and_then(parse_color) {
                                material.base_color = c;
                            }
                            document.add_material(material);
                            indices.push(document.materials.len() - 1);
                        }
                        base_groups.insert(id, indices);
                    }
                    ("colorgroup", Some(id)) => {
                        let colors = children(res, "color")
                            .map(|c| {
                                c.attribute("color")
                                    .and_then(parse_color)
                                    .unwrap_or([1.0; 4])
                            })
                            .collect();
                        color_groups.insert(id, colors);
                    }
                    ("object", Some(id)) => {
                        objects.insert(id, read_object(res)?);
                        object_order.push(id);
                    }
                    (
                        kind @ ("texture2d"
                        | "texture2dgroup"
                        | "compositematerials"
                        | "multiproperties"
                        | "slicestack"
                        | "pbspecularDisplayProperties"
                        | "pbmetallicDisplayProperties"),
                        _,
                    ) => {
                        omitted.insert(kind.to_string());
                    }
                    _ => {}
                }
            }
        }

        // Build items; failing that, every object nobody uses as a component.
        let mut items: Vec<BuildItem> = Vec::new();
        if let Some(build) = child(root, "build") {
            for item in children(build, "item") {
                let Some(object) = item.attribute("objectid").and_then(|s| s.parse().ok()) else {
                    continue;
                };
                items.push(BuildItem {
                    object,
                    transform: parse_transform(item.attribute("transform"))?,
                    part_number: item.attribute("partnumber").map(str::to_string),
                });
            }
        }
        if items.is_empty() {
            let used: BTreeSet<u32> = objects
                .values()
                .filter_map(|o| match &o.body {
                    Body::Components(list) => Some(list.iter().map(|c| c.0)),
                    _ => None,
                })
                .flatten()
                .collect();
            for id in &object_order {
                if !used.contains(id) {
                    items.push(BuildItem {
                        object: *id,
                        transform: IDENTITY,
                        part_number: None,
                    });
                }
            }
            if !items.is_empty() {
                omitted.insert("a <build> section (every unreferenced object was placed)".into());
            }
        }

        let mut builder = Builder {
            document,
            objects: &objects,
            base_groups: &base_groups,
            color_groups: &color_groups,
            meshes: HashMap::new(),
            nodes: 0,
            sheared: 0,
            missing: BTreeSet::new(),
        };
        for item in &items {
            builder.place(
                item.object,
                None,
                item.transform,
                item.part_number.clone(),
                0,
            )?;
        }
        let Builder {
            mut document,
            sheared,
            missing,
            ..
        } = builder;

        let mut lines: Vec<String> = Vec::new();
        if !omitted.is_empty() {
            let list: Vec<String> = omitted.into_iter().collect();
            lines.push(format!("not read: {}", list.join(", ")));
        }
        if sheared > 0 {
            lines.push(format!(
                "{sheared} transform(s) contain shear, which a node cannot hold; it was dropped"
            ));
        }
        if !missing.is_empty() {
            let list: Vec<String> = missing.into_iter().collect();
            lines.push(format!(
                "objects not found or not readable: {}",
                list.join(", ")
            ));
        }
        if !lines.is_empty() {
            document.record("import_3mf_omitted", lines.join("; "));
        }
        document.record(
            "import_3mf",
            format!(
                "{} mesh(es), {} node(s), {} material(s), unit {}",
                document.meshes.len(),
                document.scene.len(),
                document.materials.len(),
                unit.name()
            ),
        );
        Ok(document)
    }

    /// The XML text of the package's model part.
    fn model_part(bytes: &[u8]) -> Result<String> {
        let mut archive = zip::ZipArchive::new(std::io::Cursor::new(bytes))
            .map_err(|e| bad(format!("not a readable zip package: {e}")))?;

        let find = |archive: &zip::ZipArchive<_>, wanted: &str| -> Option<String> {
            (0..archive.len())
                .filter_map(|i| archive.name_for_index(i).and_then(|n| n.ok()))
                .find(|n| n.trim_start_matches('/').eq_ignore_ascii_case(wanted))
                .map(|n| n.into_owned())
        };

        // The package relationships name the model part; the conventional path
        // is the fallback.
        let mut target = "3D/3dmodel.model".to_string();
        if let Some(rels_name) = find(&archive, "_rels/.rels")
            && let Ok(text) = read_part(&mut archive, &rels_name)
            && let Ok(rels) = roxmltree::Document::parse(&text)
            && let Some(t) = rels
                .descendants()
                .filter(|n| n.tag_name().name() == "Relationship")
                .find(|n| n.attribute("Type").is_some_and(|t| t.ends_with("/3dmodel")))
                .and_then(|n| n.attribute("Target"))
        {
            target = t.trim_start_matches('/').to_string();
        }
        let name = find(&archive, &target)
            .ok_or_else(|| bad(format!("the package has no `{target}` part")))?;
        read_part(&mut archive, &name)
    }

    fn read_part<R: std::io::Read + std::io::Seek>(
        archive: &mut zip::ZipArchive<R>,
        name: &str,
    ) -> Result<String> {
        let file = archive
            .by_name(name)
            .map_err(|e| bad(format!("reading `{name}`: {e}")))?;
        let mut text = String::new();
        let read = file
            .take(MAX_PART_BYTES + 1)
            .read_to_string(&mut text)
            .map_err(|e| bad(format!("reading `{name}`: {e}")))?;
        if read as u64 > MAX_PART_BYTES {
            return Err(IronError::refused(format!(
                "`{name}` inflates past {} MiB",
                MAX_PART_BYTES >> 20
            )));
        }
        Ok(text)
    }

    fn child<'a, 'i>(node: Xml<'a, 'i>, name: &str) -> Option<Xml<'a, 'i>> {
        node.children()
            .find(|c| c.is_element() && c.tag_name().name() == name)
    }

    fn children<'a, 'i>(
        node: Xml<'a, 'i>,
        name: &'static str,
    ) -> impl Iterator<Item = Xml<'a, 'i>> {
        node.children()
            .filter(move |c| c.is_element() && c.tag_name().name() == name)
    }

    fn num<T: std::str::FromStr>(node: Xml, attr: &str) -> Option<T> {
        node.attribute(attr).and_then(|s| s.trim().parse().ok())
    }

    fn parse_transform(text: Option<&str>) -> Result<[f64; 12]> {
        let Some(text) = text else {
            return Ok(IDENTITY);
        };
        let values: Vec<f64> = text
            .split_whitespace()
            .map(str::parse)
            .collect::<std::result::Result<_, _>>()
            .map_err(|_| bad(format!("a transform `{text}` is not twelve numbers")))?;
        <[f64; 12]>::try_from(values)
            .map_err(|_| bad(format!("a transform `{text}` is not twelve numbers")))
            .and_then(|m| {
                if m.iter().all(|v| v.is_finite()) {
                    Ok(m)
                } else {
                    Err(bad("a transform contains a non-finite number"))
                }
            })
    }

    /// `#RRGGBB` or `#RRGGBBAA` (sRGB) to linear RGBA.
    fn parse_color(text: &str) -> Option<[f32; 4]> {
        let hex = text.trim().strip_prefix('#')?;
        if !(hex.len() == 6 || hex.len() == 8) || !hex.is_ascii() {
            return None;
        }
        let byte = |i: usize| u8::from_str_radix(&hex[i..i + 2], 16).ok();
        let linear = |v: u8| {
            let c = f32::from(v) / 255.0;
            if c <= 0.04045 {
                c / 12.92
            } else {
                ((c + 0.055) / 1.055).powf(2.4)
            }
        };
        let alpha = if hex.len() == 8 {
            f32::from(byte(6)?) / 255.0
        } else {
            1.0
        };
        Some([linear(byte(0)?), linear(byte(2)?), linear(byte(4)?), alpha])
    }

    #[cfg(test)]
    pub(super) fn parse_color_for_test(text: &str) -> Option<[f32; 4]> {
        parse_color(text)
    }

    fn read_object(node: Xml) -> Result<Object> {
        let mut body = Body::Empty;
        if let Some(mesh) = child(node, "mesh") {
            let vertices_node = child(mesh, "vertices");
            let triangles_node = child(mesh, "triangles");
            let mut vertices = Vec::new();
            if let Some(v) = vertices_node {
                let count = v.children().filter(Xml::is_element).count();
                vertices.reserve(reserve_for(count, count));
                for vertex in children(v, "vertex") {
                    let coord = |a| {
                        num::<f64>(vertex, a)
                            .filter(|x| x.is_finite())
                            .ok_or_else(|| bad("a vertex has a missing or non-finite coordinate"))
                    };
                    vertices.push([coord("x")?, coord("y")?, coord("z")?]);
                }
            }
            let mut triangles = Vec::new();
            if let Some(t) = triangles_node {
                for tri in children(t, "triangle") {
                    let v = |a| {
                        num::<u32>(tri, a)
                            .filter(|i| (*i as usize) < vertices.len())
                            .ok_or_else(|| {
                                bad(format!(
                                    "a triangle's `{a}` is missing or names no vertex (the mesh has {})",
                                    vertices.len()
                                ))
                            })
                    };
                    triangles.push(Triangle {
                        v: [v("v1")?, v("v2")?, v("v3")?],
                        pid: num(tri, "pid"),
                        p: [num(tri, "p1"), num(tri, "p2"), num(tri, "p3")],
                    });
                }
            }
            body = Body::Mesh {
                vertices,
                triangles,
            };
        } else if let Some(components) = child(node, "components") {
            let mut list = Vec::new();
            for c in children(components, "component") {
                // A component in another package part (production extension)
                // cannot be followed from here.
                if c.attributes().any(|a| a.name() == "path") {
                    continue;
                }
                if let Some(id) = num::<u32>(c, "objectid") {
                    list.push((id, parse_transform(c.attribute("transform"))?));
                }
            }
            body = Body::Components(list);
        }
        Ok(Object {
            name: node.attribute("name").map(str::to_string),
            kind: node.attribute("type").map(str::to_string),
            pid: num(node, "pid"),
            pindex: num(node, "pindex"),
            body,
        })
    }

    struct Builder<'a> {
        document: Document<f64>,
        objects: &'a HashMap<u32, Object>,
        base_groups: &'a HashMap<u32, Vec<usize>>,
        color_groups: &'a HashMap<u32, Vec<[f32; 4]>>,
        /// Object id -> its mesh and the single material it uses throughout.
        meshes: HashMap<u32, Option<(EntityId, Option<EntityId>)>>,
        nodes: usize,
        sheared: usize,
        missing: BTreeSet<String>,
    }

    impl Builder<'_> {
        fn place(
            &mut self,
            id: u32,
            parent: Option<usize>,
            matrix: [f64; 12],
            label: Option<String>,
            depth: usize,
        ) -> Result<()> {
            let objects = self.objects;
            let Some(object) = objects.get(&id) else {
                self.missing.insert(id.to_string());
                return Ok(());
            };
            if depth > MAX_DEPTH {
                return Err(IronError::refused(format!(
                    "components nest deeper than {MAX_DEPTH} levels, or refer to themselves (object {id})"
                )));
            }
            self.nodes += 1;
            if self.nodes > MAX_NODES {
                return Err(IronError::refused(format!(
                    "the build expands to more than {MAX_NODES} nodes"
                )));
            }

            let name = object
                .name
                .clone()
                .or(label)
                .unwrap_or_else(|| format!("object{id}"));
            let mut node = Node::new(name);
            node.transform = self.transform(matrix);
            if let Some(kind) = &object.kind {
                node.metadata.insert("3mf_type".into(), kind.clone());
            }
            if let Some((mesh, material)) = self.mesh_for(id, object)? {
                node.geometry.push(GeometryRef::Mesh(mesh));
                node.material = material;
            }
            let placed = self.document.scene.add(node, parent)?;
            if let Body::Components(list) = &object.body {
                for (child, matrix) in list {
                    self.place(*child, Some(placed), *matrix, None, depth + 1)?;
                }
            }
            Ok(())
        }

        /// 3MF matrices are row-vector: `[x y z 1] * M`, so the first nine
        /// numbers are the images of the axes and the last three the offset.
        fn transform(&mut self, m: [f64; 12]) -> Transform<f64> {
            let mat = Mat4::from_column_major([
                m[0], m[1], m[2], 0.0, m[3], m[4], m[5], 0.0, m[6], m[7], m[8], 0.0, m[9], m[10],
                m[11], 1.0,
            ]);
            let t = Transform::from_mat4(&mat);
            let (back, want) = (t.to_mat4().to_column_major(), mat.to_column_major());
            let off = back
                .iter()
                .zip(want.iter())
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max);
            if off > 1e-6 {
                self.sheared += 1;
            }
            t
        }

        fn mesh_for(
            &mut self,
            id: u32,
            object: &Object,
        ) -> Result<Option<(EntityId, Option<EntityId>)>> {
            if let Some(found) = self.meshes.get(&id) {
                return Ok(*found);
            }
            let made = match &object.body {
                Body::Mesh {
                    vertices,
                    triangles,
                } if !triangles.is_empty() => {
                    Some(self.build_mesh(id, object, vertices, triangles)?)
                }
                _ => None,
            };
            self.meshes.insert(id, made);
            Ok(made)
        }

        fn build_mesh(
            &mut self,
            id: u32,
            object: &Object,
            vertices: &[[f64; 3]],
            triangles: &[Triangle],
        ) -> Result<(EntityId, Option<EntityId>)> {
            let positions = vertices
                .iter()
                .map(|v| Vec3::new(v[0], v[1], v[2]))
                .collect();
            let indices: Vec<u32> = triangles.iter().flat_map(|t| t.v).collect();
            let mut mesh = Mesh::from_triangles(positions, indices)
                .with_name(object.name.clone().unwrap_or_else(|| format!("object{id}")));

            let mut face_material: Vec<i64> = Vec::with_capacity(triangles.len());
            let mut corner_color: Vec<Vec4<f64>> = Vec::with_capacity(triangles.len() * 3);
            let (mut uses_material, mut uses_color) = (false, false);
            let white = [1.0f32; 4];
            for tri in triangles {
                let pid = tri.pid.or(object.pid);
                let p1 = tri.p[0].or(object.pindex).unwrap_or(0);
                let p = [p1, tri.p[1].unwrap_or(p1), tri.p[2].unwrap_or(p1)];
                let mut material = -1i64;
                let mut colors = [white; 3];
                if let Some(pid) = pid {
                    if let Some(group) = self.base_groups.get(&pid) {
                        if let Some(&m) = group.get(p[0] as usize) {
                            material = m as i64;
                            uses_material = true;
                        }
                    } else if let Some(group) = self.color_groups.get(&pid) {
                        for k in 0..3 {
                            if let Some(c) = group.get(p[k] as usize) {
                                colors[k] = *c;
                                uses_color = true;
                            }
                        }
                    }
                }
                face_material.push(material);
                for c in colors {
                    corner_color.push(Vec4::new(
                        f64::from(c[0]),
                        f64::from(c[1]),
                        f64::from(c[2]),
                        f64::from(c[3]),
                    ));
                }
            }

            let mut single = None;
            if uses_material {
                let first = face_material[0];
                if first >= 0 && face_material.iter().all(|m| *m == first) {
                    single = Some(self.document.materials[first as usize].id);
                } else {
                    mesh.attributes.set(
                        names::MATERIAL,
                        Domain::Face,
                        AttributeData::Int(face_material),
                    );
                }
            }
            if uses_color {
                mesh.attributes.set(
                    names::COLOR,
                    Domain::Corner,
                    AttributeData::Vec4(corner_color),
                );
            }
            mesh.validate()?;
            Ok((self.document.add_mesh(mesh), single))
        }
    }
}

#[cfg(all(test, feature = "threemf"))]
mod tests;
