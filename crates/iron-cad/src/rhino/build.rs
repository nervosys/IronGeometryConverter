//! The document of a 3dm archive: a node for each object under the scene
//! root, each instance reference a node that places the geometry of its
//! definition (shared, not copied), colours from the layer, the object or
//! the material, and a record of what was not read.
//!
//! Follows cadmpeg-codec-rhino 0.6.12 `decode.rs` (what an object is, from
//! its class), `instances.rs` (definitions, members and references:
//! translation scaled by the unit, the linear part kept; members are not
//! drawn on their own) and `presentation.rs`/`settings.rs` (the colour and
//! material sources, the layer's colour, visibility and parent).
//!
//! Changes from cadmpeg: the geometry is the engine's own (B-reps and
//! meshes), shared between the instances of a definition; a definition's
//! geometry is placed under each instance as child nodes, so an instance
//! of an instance is a node under a node; a cycle of definitions, a depth
//! over [`MAX_DEPTH`] and more than [`MAX_NODES`] nodes stop the expansion
//! (and are recorded); the colour of an object whose source is its material
//! is the material's diffuse colour (cadmpeg leaves the material unresolved),
//! and a layer colour of pure black, which is Rhino's default and not a
//! choice, is left to the renderer's default; a B-rep face that cannot be
//! built is drawn from the render mesh the file kept for it.

use super::brep as rbrep;
use super::curve;
use super::extrusion;
use super::mesh as rmesh;
use super::scan::{self, Archive, Attrs, Definition, Layer, Material as RMaterial};
use super::surface;
use super::wire::*;
use crate::acis::refuse;
use crate::common::srgb_to_linear;
use iron_core::{CoordinateFrame, EntityId, LengthUnit, Mat4, Result, Transform};
use iron_geom::scene::{GeometryRef, Material, Node};
use iron_geom::{Document, Mesh};
use std::collections::{BTreeMap, HashMap};

/// How deep instances may nest.
pub const MAX_DEPTH: usize = 24;
/// The most nodes an archive may expand to.
pub const MAX_NODES: usize = 1 << 17;
/// How many kinds of note to copy into the provenance.
const NOTES_RECORDED: usize = 25;

const POINT: Uuid = uuid(
    0xc310_1a1d,
    0xf157,
    0x11d3,
    [0xbf, 0xe7, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
const POINT_CLOUD: Uuid = uuid(
    0x2488_f347,
    0xf8fa,
    0x11d3,
    [0xbf, 0xec, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
const SUBD: Uuid = uuid(
    0xf09b_a4d9,
    0x455b,
    0x42c3,
    [0xba, 0x3b, 0xe6, 0xcc, 0xac, 0xef, 0x85, 0x3b],
);

/// The canonical text of an archive UUID.
pub fn uuid_text(u: &Uuid) -> String {
    let d1 = u32::from_le_bytes([u[0], u[1], u[2], u[3]]);
    let d2 = u16::from_le_bytes([u[4], u[5]]);
    let d3 = u16::from_le_bytes([u[6], u[7]]);
    format!(
        "{d1:08x}-{d2:04x}-{d3:04x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
        u[8], u[9], u[10], u[11], u[12], u[13], u[14], u[15]
    )
}

/// What an object is called when its class is not one this reader draws.
fn unread_label(id: &Uuid) -> &'static str {
    if [
        curve::LINE,
        curve::ARC,
        curve::POLYLINE,
        curve::POLYCURVE,
        curve::NURBS_CURVE,
    ]
    .contains(id)
    {
        "curve"
    } else if *id == POINT {
        "point"
    } else if *id == POINT_CLOUD {
        "point cloud"
    } else if *id == SUBD {
        "SubD"
    } else if [
        surface::NURBS_SURFACE,
        surface::PLANE_SURFACE,
        surface::REV_SURFACE,
        surface::SUM_SURFACE,
    ]
    .contains(id)
    {
        "surface object"
    } else {
        "object of another class"
    }
}

/// An object's colour: the sRGB bytes it shows, and how transparent.
#[derive(Debug, Clone, Copy, Default)]
struct Look {
    rgb: Option<[u8; 3]>,
    transparency: f64,
}

/// Geometry added for an object, shared by every node that shows it.
#[derive(Clone)]
struct Prep {
    refs: Vec<GeometryRef>,
    open: bool,
    kind: &'static str,
}

struct Builder<'a> {
    data: &'a [u8],
    ar: Ar,
    scale: f64,
    arch: &'a Archive,
    doc: Document<f64>,
    layers: HashMap<i32, &'a Layer>,
    layer_ids: HashMap<Uuid, &'a Layer>,
    materials: HashMap<i32, &'a RMaterial>,
    by_id: HashMap<Uuid, usize>,
    defs: HashMap<Uuid, &'a Definition>,
    prepared: HashMap<usize, Option<Prep>>,
    made: HashMap<([u8; 3], u32, bool), (EntityId, u32)>,
    plain: HashMap<bool, EntityId>,
    mesh_budget: usize,
    nodes: usize,
    read: BTreeMap<&'static str, usize>,
    unread: BTreeMap<String, usize>,
    notes: BTreeMap<String, usize>,
    counter: BTreeMap<&'static str, usize>,
    hidden: usize,
    fallback_faces: usize,
}

fn to_mat4(m: &[[f64; 4]; 4], scale: f64) -> Mat4<f64> {
    let mut cols = [0.0; 16];
    for col in 0..4 {
        for row in 0..4 {
            cols[col * 4 + row] = match (row, col) {
                (3, 3) => 1.0,
                (3, _) => 0.0,
                (r, 3) => m[r][3] * scale,
                (r, c) => m[r][c],
            };
        }
    }
    Mat4::from_column_major(cols)
}

impl<'a> Builder<'a> {
    fn env(&self) -> Env<'a> {
        Env {
            data: self.data,
            ar: self.ar,
            scale: self.scale,
            writer: self.arch.writer,
        }
    }

    fn note(&mut self, text: impl Into<String>) {
        *self.notes.entry(text.into()).or_default() += 1;
    }

    /// The material for a colour, made once. The second value is its index in
    /// the document's table.
    fn material(&mut self, rgb: [u8; 3], transparency: f64, two_sided: bool) -> (EntityId, u32) {
        let key = (rgb, (transparency * 1000.0) as u32, two_sided);
        if let Some(m) = self.made.get(&key) {
            return *m;
        }
        let lin = rgb.map(|c| srgb_to_linear(f32::from(c) / 255.0) + 0.0);
        let mut m = Material::named(format!("rhino-{:02x}{:02x}{:02x}", rgb[0], rgb[1], rgb[2]));
        m.base_color = [lin[0], lin[1], lin[2], (1.0 - transparency) as f32];
        m.double_sided = two_sided;
        let id = self.doc.add_material(m);
        let r = (id, (self.doc.materials.len() - 1) as u32);
        self.made.insert(key, r);
        r
    }

    /// The grey, two-sided material of an open body with no colour.
    fn plain(&mut self) -> EntityId {
        if let Some(m) = self.plain.get(&true) {
            return *m;
        }
        let mut m = Material::named("rhino-surface");
        m.double_sided = true;
        let id = self.doc.add_material(m);
        self.plain.insert(true, id);
        id
    }

    fn layer_visible(&self, l: &Layer) -> bool {
        let mut cur = l;
        for _ in 0..64 {
            if !cur.visible {
                return false;
            }
            match self.layer_ids.get(&cur.parent) {
                Some(p) if cur.parent != [0; 16] => cur = p,
                _ => return true,
            }
        }
        true
    }

    fn layer_path(&self, l: &Layer) -> String {
        let mut names = vec![l.name.clone()];
        let mut cur = l;
        for _ in 0..64 {
            match self.layer_ids.get(&cur.parent) {
                Some(p) if cur.parent != [0; 16] => {
                    names.push(p.name.clone());
                    cur = p;
                }
                _ => break,
            }
        }
        names.reverse();
        names.join("::")
    }

    /// What an object looks like: the material's colour when the material
    /// source gives one, else the colour the colour source names.
    fn look(&self, attrs: Option<&Attrs>, inherit: Option<Look>) -> Look {
        let Some(a) = attrs else {
            return inherit.unwrap_or_default();
        };
        let layer = self.layers.get(&a.layer);
        let mat_index = match a.material_source {
            0 => layer.map_or(-1, |l| l.material),
            1 => a.material,
            _ => -1,
        };
        if let Some(m) = self.materials.get(&mat_index) {
            return Look {
                rgb: Some([m.diffuse[0], m.diffuse[1], m.diffuse[2]]),
                transparency: m.transparency,
            };
        }
        if a.material_source == 3
            && let Some(l) = inherit
            && l.rgb.is_some()
        {
            return l;
        }
        let rgb = match a.colour_source {
            0 => layer
                .map(|l| [l.colour[0], l.colour[1], l.colour[2]])
                .filter(|c| *c != [0, 0, 0]),
            1 => Some([a.colour[0], a.colour[1], a.colour[2]]),
            3 => inherit.and_then(|l| l.rgb),
            _ => None,
        };
        Look {
            rgb,
            transparency: 0.0,
        }
    }

    /// The geometry of an object, added to the document once.
    fn prepare(&mut self, idx: usize) -> Option<Prep> {
        if let Some(p) = self.prepared.get(&idx) {
            return p.clone();
        }
        let p = self.prepare_now(idx);
        self.prepared.insert(idx, p.clone());
        p
    }

    fn prepare_now(&mut self, idx: usize) -> Option<Prep> {
        let arch = self.arch;
        let obj = arch.objects.get(idx)?;
        let class = &obj.class;
        let env = self.env();
        if class.id == rbrep::BREP {
            let raw = match rbrep::parse(&env, class) {
                Ok(r) => r,
                Err(e) => {
                    self.note(format!("a B-rep was not read: {e}"));
                    return None;
                }
            };
            let built = rbrep::build(&env, &raw);
            for n in &built.notes {
                self.note(n.clone());
            }
            let mut refs = Vec::new();
            for (f, why, mesh) in &built.failed {
                let drawn = mesh.as_ref().and_then(|m| {
                    let mut budget = self.mesh_budget;
                    let r = rmesh::decode(&env, m, &mut budget);
                    self.mesh_budget = budget;
                    r.ok()
                });
                match drawn {
                    Some(d) => {
                        let id = self.doc.add_mesh(d.mesh);
                        refs.push(GeometryRef::Mesh(id));
                        self.fallback_faces += 1;
                        self.note(format!(
                            "a B-rep face could not be built ({why}); its render mesh is drawn instead"
                        ));
                    }
                    None => self.note(format!(
                        "a B-rep face {f} could not be built and has no render mesh ({why})"
                    )),
                }
            }
            let mut brep = built.brep;
            let open = brep.solids.is_empty() || brep.shells.iter().any(|s| !s.closed);
            if !brep.faces.is_empty() {
                if brep.validate().is_err() {
                    self.note("a B-rep failed its own validation and was left out");
                } else {
                    for (face, c) in brep.faces.iter_mut().zip(&built.colours) {
                        if let Some(c) = c {
                            let (_, i) = self.material([c[0], c[1], c[2]], 0.0, open);
                            face.material = Some(i);
                        }
                    }
                    let id = self.doc.add_brep(brep);
                    refs.insert(0, GeometryRef::Brep(id));
                }
            }
            if refs.is_empty() {
                return None;
            }
            return Some(Prep {
                refs,
                open,
                kind: "B-rep",
            });
        }
        if class.id == extrusion::ON_EXTRUSION {
            return match extrusion::decode(&env, class) {
                Ok(b) => {
                    let open = b.solids.is_empty() || b.shells.iter().any(|s| !s.closed);
                    let id = self.doc.add_brep(b);
                    Some(Prep {
                        refs: vec![GeometryRef::Brep(id)],
                        open,
                        kind: "extrusion",
                    })
                }
                Err(e) => {
                    self.note(format!("an extrusion was not read: {e}"));
                    None
                }
            };
        }
        if class.id == rmesh::ON_MESH {
            let mut budget = self.mesh_budget;
            let r = rmesh::decode(&env, class, &mut budget);
            self.mesh_budget = budget;
            return match r {
                Ok(d) => {
                    for c in &d.dropped {
                        self.note(format!("a mesh's {c} were not read"));
                    }
                    if d.mesh.num_faces() == 0 {
                        self.note("a mesh with no faces was left out");
                        return None;
                    }
                    let open = !mesh_is_closed(&d.mesh);
                    let id = self.doc.add_mesh(d.mesh);
                    Some(Prep {
                        refs: vec![GeometryRef::Mesh(id)],
                        open,
                        kind: "mesh",
                    })
                }
                Err(e) => {
                    self.note(format!("a mesh was not read: {e}"));
                    None
                }
            };
        }
        None
    }

    fn node_for(&mut self, idx: usize) -> Option<(Node<f64>, Option<Prep>)> {
        let arch = self.arch;
        let obj = arch.objects.get(idx)?;
        let prep = self.prepare(idx);
        let attrs = obj.attrs.as_ref();
        let kind = prep.as_ref().map_or("object", |p| p.kind);
        let name = match attrs.map(|a| a.name.as_str()) {
            Some(n) if !n.is_empty() => n.to_string(),
            _ => {
                let c = self.counter.entry(kind).or_default();
                *c += 1;
                format!("{kind} {c}")
            }
        };
        let mut node = Node::new(name);
        if let Some(a) = attrs {
            let layer = self.layers.get(&a.layer).copied();
            node.visible = a.visible && layer.is_none_or(|l| self.layer_visible(l));
            if let Some(l) = layer {
                node.metadata
                    .insert("rhino_layer".into(), self.layer_path(l));
            }
            node.metadata
                .insert("rhino_object_id".into(), uuid_text(&a.id));
        }
        if !node.visible {
            self.hidden += 1;
        }
        node.metadata.insert("rhino_type".into(), kind.into());
        Some((node, prep))
    }

    /// Place one object: geometry as a node, an instance reference as a node
    /// with the geometry of its definition under it.
    fn place(
        &mut self,
        idx: usize,
        parent: Option<usize>,
        inherit: Option<Look>,
        depth: usize,
        stack: &mut Vec<Uuid>,
    ) -> Result<()> {
        if self.nodes >= MAX_NODES {
            self.note("the expansion of instances stopped at the node limit");
            return Ok(());
        }
        let arch = self.arch;
        let Some(obj) = arch.objects.get(idx) else {
            return Ok(());
        };
        let look = self.look(obj.attrs.as_ref(), inherit);
        if obj.class.id == scan::INSTANCE_REFERENCE {
            let env = self.env();
            let (def, m) = match scan::reference(&env, &obj.class) {
                Ok(r) => r,
                Err(e) => {
                    self.note(format!("an instance reference was not read: {e}"));
                    return Ok(());
                }
            };
            let Some(definition) = self.defs.get(&def).copied() else {
                self.note("an instance names a definition the file does not hold");
                return Ok(());
            };
            if depth >= MAX_DEPTH {
                self.note("an instance nests deeper than the limit and was left out");
                return Ok(());
            }
            if stack.contains(&def) {
                self.note("an instance definition that contains itself was cut short");
                return Ok(());
            }
            let Some((mut node, _)) = self.node_for(idx) else {
                return Ok(());
            };
            if node.name.starts_with("object ") && !definition.name.is_empty() {
                node.name = definition.name.clone();
            }
            node.transform = Transform::from_mat4(&to_mat4(&m, self.scale));
            node.metadata.insert("rhino_type".into(), "instance".into());
            self.nodes += 1;
            *self.read.entry("instance").or_default() += 1;
            let id = self.doc.scene.add(node, parent)?;
            stack.push(def);
            for member in &definition.members {
                if let Some(mi) = self.by_id.get(member).copied() {
                    self.place(mi, Some(id), Some(look), depth + 1, stack)?;
                } else {
                    self.note("an instance definition lists a member the file does not hold");
                }
            }
            stack.pop();
            return Ok(());
        }
        let Some((mut node, prep)) = self.node_for(idx) else {
            return Ok(());
        };
        let Some(prep) = prep else {
            *self
                .unread
                .entry(unread_label(&obj.class.id).to_string())
                .or_default() += 1;
            return Ok(());
        };
        *self.read.entry(prep.kind).or_default() += 1;
        node.geometry = prep.refs.clone();
        node.material = match look.rgb {
            Some(rgb) => Some(self.material(rgb, look.transparency, prep.open).0),
            None if prep.open => Some(self.plain()),
            None => None,
        };
        self.nodes += 1;
        self.doc.scene.add(node, parent)?;
        Ok(())
    }
}

/// Whether every edge of a triangle mesh is shared by exactly two triangles.
fn mesh_is_closed(m: &Mesh<f64>) -> bool {
    if m.indices.len() > 6_000_000 {
        return false;
    }
    let mut edges: Vec<u64> = Vec::with_capacity(m.indices.len());
    for t in m.indices.chunks_exact(3) {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let (lo, hi) = (a.min(b), a.max(b));
            edges.push((u64::from(lo) << 32) | u64::from(hi));
        }
    }
    edges.sort_unstable();
    let mut i = 0;
    while i < edges.len() {
        let mut j = i;
        while j < edges.len() && edges[j] == edges[i] {
            j += 1;
        }
        if j - i != 2 {
            return false;
        }
        i = j;
    }
    !edges.is_empty()
}

/// Read a 3dm archive into a document.
pub fn read(bytes: &[u8], name: &str) -> Result<Document<f64>> {
    let arch = scan::scan(bytes).map_err(|e| refuse("rhino", e))?;
    let mm = arch.units.and_then(|u| u.mm_per_unit());
    let frame = match mm {
        Some(_) => CoordinateFrame::CAD_MM,
        None => CoordinateFrame::CAD_MM.with_unit(LengthUnit::Unitless),
    };
    let mut doc = Document::new(frame);
    doc.metadata.insert("cad_format".into(), "rhino".into());
    doc.metadata
        .insert("rhino_archive_version".into(), arch.version.to_string());
    if let Some(u) = arch.units {
        doc.metadata.insert("rhino_unit".into(), u.name().into());
    }
    let mut b = Builder {
        data: bytes,
        ar: Ar {
            version: arch.version,
        },
        scale: mm.unwrap_or(1.0),
        arch: &arch,
        doc,
        layers: arch.layers.iter().map(|l| (l.index, l)).collect(),
        layer_ids: arch
            .layers
            .iter()
            .filter(|l| l.id != [0; 16])
            .map(|l| (l.id, l))
            .collect(),
        materials: arch.materials.iter().map(|m| (m.index, m)).collect(),
        by_id: arch
            .objects
            .iter()
            .enumerate()
            .filter_map(|(i, o)| o.attrs.as_ref().map(|a| (a.id, i)))
            .collect(),
        defs: arch.definitions.iter().map(|d| (d.id, d)).collect(),
        prepared: HashMap::new(),
        made: HashMap::new(),
        plain: HashMap::new(),
        mesh_budget: rmesh::MAX_TOTAL,
        nodes: 0,
        read: BTreeMap::new(),
        unread: BTreeMap::new(),
        notes: BTreeMap::new(),
        counter: BTreeMap::new(),
        hidden: 0,
        fallback_faces: 0,
    };
    let mut stack = Vec::new();
    for (i, object) in arch.objects.iter().enumerate() {
        if object
            .attrs
            .as_ref()
            .is_some_and(Attrs::is_definition_member)
        {
            continue;
        }
        b.place(i, None, None, 0, &mut stack)?;
    }
    let geometry_nodes = b
        .read
        .iter()
        .filter(|(k, _)| **k != "instance")
        .map(|(_, n)| n)
        .sum::<usize>();
    if geometry_nodes == 0 {
        let mut why: Vec<String> = b.notes.keys().take(3).cloned().collect();
        why.extend(b.unread.iter().take(3).map(|(k, n)| format!("{k} (x{n})")));
        if why.is_empty() {
            why.push("the archive holds no object".into());
        }
        return Err(refuse(
            "rhino",
            format!(
                "this 3dm file yielded no geometry this build can mesh: {}",
                why.join("; ")
            ),
        ));
    }
    let mut doc = b.doc;
    let read: Vec<String> = b.read.iter().map(|(k, n)| format!("{n} {k}")).collect();
    let unread: Vec<String> = b.unread.iter().map(|(k, n)| format!("{n} {k}")).collect();
    let unit = match (arch.units, mm) {
        (Some(u), Some(s)) => format!("unit {} (x{s} to mm)", u.name()),
        (Some(u), None) => format!("unit {} (kept as is)", u.name()),
        (None, _) => "no unit in the file (kept as is)".to_string(),
    };
    doc.record(
        "import_rhino",
        format!(
            "read by iron-cad (a port of cadmpeg 0.6.12's Rhino reader); 3dm version {}; {unit}; {} layer(s), {} material(s); read: {}; not read: {}; {} hidden node(s); {} B-rep face(s) drawn from their render mesh; {} damaged record(s)",
            arch.version,
            arch.layers.len(),
            arch.materials.len(),
            if read.is_empty() { "nothing".into() } else { read.join(", ") },
            if unread.is_empty() { "nothing".into() } else { unread.join(", ") },
            b.hidden,
            b.fallback_faces,
            arch.damaged.len(),
        ),
    );
    for d in arch.damaged.iter().take(NOTES_RECORDED) {
        doc.record("import_rhino_skipped", d.clone());
    }
    for (text, n) in b.notes.iter().take(NOTES_RECORDED) {
        doc.record("import_rhino_skipped", format!("{text} (x{n})"));
    }
    if b.notes.len() > NOTES_RECORDED {
        doc.record(
            "import_rhino_skipped",
            format!(
                "... and {} more kinds of note",
                b.notes.len() - NOTES_RECORDED
            ),
        );
    }
    if !name.is_empty() {
        doc.metadata.insert("source_name".into(), name.into());
    }
    Ok(doc)
}
