//! From an IGES file to an `iron_geom::Document`: faces gathered into B-rep
//! bodies, subfigure instances placed as nodes, colours made into materials,
//! units applied.
//!
//! Follows cadmpeg-codec-iges 0.6.12 `entities/structure.rs` (308 subfigure
//! definitions, 408 instances, 402 groups), `entities/presentation.rs`
//! (314 colour definitions and the Directory colour field) and `global.rs`
//! (the unit flag, unit name and model-space scale), and reads the way
//! `iron-formats`' `cad.rs` presents what cadmpeg decodes.
//!
//! Changes from cadmpeg and from `cad.rs`:
//!
//! - The output is the engine's own B-rep, not a mesh: nodes carry
//!   `GeometryRef::Brep` as the STEP reader's do, and the tessellator meshes
//!   them. Faces carry their colour as a material index.
//! - Coordinates are put in millimetres at read time (the unit flag or name,
//!   divided by the model-space scale, as cadmpeg's `length_factor_mm`), so
//!   the document frame is `CAD_MM`, as `cad.rs` gives it.
//! - Colours: a Directory colour of 1-8 is the standard palette and a
//!   negative one points at a 314 (percentages); both are taken as sRGB and
//!   stored linear, as `cad.rs` stores cadmpeg's. A body with no closed shell
//!   is drawn two-sided, as `cad.rs` does for open bodies.
//! - A subfigure is built once and placed at each instance: the document
//!   shares one B-rep between its nodes.
//! - What was not read is counted in the document's provenance.

use super::entity::Reader;
use super::lex::{IgesFile, Tok};
use super::topo::{Builder, FaceSpec};
use super::xf::*;
use iron_core::{CoordinateFrame, EntityId, IronError, Location, Mat4, Result, Transform, Vec4};
use iron_geom::scene::{GeometryRef, Material, Node};
use iron_geom::{Brep, Document};
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// Entity types the reader follows, or that only structure the file; any
/// other type in the Directory is counted as skipped.
const KNOWN: &[i64] = &[
    100, 102, 104, 106, 108, 110, 112, 114, 116, 118, 120, 122, 123, 124, 126, 128, 140, 141, 142,
    143, 144, 186, 190, 192, 194, 196, 198, 308, 314, 402, 406, 408, 502, 504, 508, 510, 514,
];

/// How many skipped-entity notes to copy into the provenance before
/// summarising.
const NOTES_RECORDED: usize = 25;
const MAX_NODES: usize = 100_000;
const MAX_INSTANCE_DEPTH: usize = 12;

/// The standard Directory colours 1-8, as sRGB.
fn standard_colour(n: i64) -> Option<[f32; 3]> {
    Some(match n {
        1 => [0.0, 0.0, 0.0],
        2 => [1.0, 0.0, 0.0],
        3 => [0.0, 1.0, 0.0],
        4 => [0.0, 0.0, 1.0],
        5 => [1.0, 1.0, 0.0],
        6 => [1.0, 0.0, 1.0],
        7 => [0.0, 1.0, 1.0],
        8 => [1.0, 1.0, 1.0],
        _ => return None,
    })
}

/// sRGB to linear, the convention of the document's materials.
fn srgb_to_linear(c: f32) -> f32 {
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

/// The materials made for IGES colours, one per distinct colour.
#[derive(Default)]
struct Colours {
    made: HashMap<[u32; 3], u32>,
    open: Option<u32>,
}

impl Colours {
    /// The sRGB colour a Directory colour field names.
    fn rgb(r: &mut Reader<'_>, field: i64) -> Option<([f32; 3], Option<String>)> {
        if let Some(c) = standard_colour(field) {
            return Some((c, None));
        }
        if field >= 0 {
            return None;
        }
        let (_, e, rec) = r.entity(-field)?;
        if e.kind != 314 {
            return None;
        }
        let pct = |i: usize| rec.real(i).map(|v| (v / 100.0).clamp(0.0, 1.0) as f32);
        let c = [pct(0)?, pct(1)?, pct(2)?];
        let name = match rec.tok(3) {
            Tok::Str(s) if !s.trim().is_empty() => Some(s.trim().to_string()),
            _ => None,
        };
        Some((c, name))
    }

    /// The document material index for a colour field, made on first use.
    fn index(
        &mut self,
        doc: &mut Document<f64>,
        r: &mut Reader<'_>,
        field: i64,
        base: &str,
    ) -> Option<u32> {
        let (rgb, name) = Self::rgb(r, field)?;
        // `+ 0.0` turns -0.0 into 0.0, so the two zeros share a material.
        let linear = rgb.map(|c| srgb_to_linear(c) + 0.0);
        let key = linear.map(f32::to_bits);
        Some(*self.made.entry(key).or_insert_with(|| {
            let mut m = Material::named(name.unwrap_or_else(|| format!("{base}-colour")));
            m.base_color = [linear[0], linear[1], linear[2], 1.0];
            doc.add_material(m);
            (doc.materials.len() - 1) as u32
        }))
    }

    /// The neutral two-sided material given to open bodies.
    fn open_surface(&mut self, doc: &mut Document<f64>, base: &str) -> u32 {
        *self.open.get_or_insert_with(|| {
            let mut m = Material::named(format!("{base}-surface"));
            m.double_sided = true;
            doc.add_material(m);
            (doc.materials.len() - 1) as u32
        })
    }
}

/// What a body is built from: the whole file's free entities or a subfigure's
/// members.
struct Container {
    members: Vec<usize>,
}

/// A subfigure definition (308).
struct Def {
    name: String,
    members: Vec<usize>,
}

struct Ctx<'a, 'f> {
    r: &'a mut Reader<'f>,
    doc: Document<f64>,
    colours: Colours,
    base_name: String,
    /// mm per file unit (after the model scale).
    factor: f64,
    root: Xf,
    defs: BTreeMap<usize, Def>,
    /// Built subfigure B-reps, by definition entry index.
    built: HashMap<usize, Option<EntityId>>,
    surface_users: BTreeSet<i64>,
    shell_users: BTreeSet<i64>,
    group_of: HashMap<i64, usize>,
    faces_total: usize,
    bodies: usize,
    open_bodies: usize,
    nodes: usize,
    unplaced: BTreeSet<usize>,
    /// The two-sided material of each open body, by B-rep.
    open_material: HashMap<EntityId, EntityId>,
}

/// Read IGES bytes into a document.
pub fn read(bytes: &[u8], name: &str) -> Result<Document<f64>> {
    let refuse = |detail: String| IronError::parse("iges", Location::Unknown, detail);
    let file = IgesFile::parse(bytes).map_err(refuse)?;
    let mut reader = Reader::new(&file);

    // Units: millimetres per file unit, over the model-space scale.
    let (unit_mm, unit_label, unit_known) = match file.global.unit_mm() {
        Some((mm, label)) => (mm, label, true),
        None => (1.0, "unspecified".to_string(), false),
    };
    let scale = file.global.scale.unwrap_or(1.0);
    let factor = unit_mm / scale;
    let factor = if factor.is_finite() && factor > 0.0 {
        factor
    } else {
        unit_mm
    };

    let mut doc = Document::new(CoordinateFrame::CAD_MM);
    doc.metadata.insert("cad_format".into(), "iges".into());
    if !file.global.product.is_empty() {
        doc.metadata
            .insert("iges_product".into(), file.global.product.clone());
    }
    if !file.global.file_name.is_empty() {
        doc.metadata
            .insert("iges_file_name".into(), file.global.file_name.clone());
    }
    if !file.global.system.is_empty() {
        doc.metadata
            .insert("iges_system".into(), file.global.system.clone());
    }
    if let Some(v) = file.global.version {
        doc.metadata.insert("iges_version".into(), v.to_string());
    }

    let mut ctx = Ctx {
        r: &mut reader,
        doc,
        colours: Colours::default(),
        base_name: if name.is_empty() {
            "iges".into()
        } else {
            name.into()
        },
        factor,
        root: Xf::scaling(factor),
        defs: BTreeMap::new(),
        built: HashMap::new(),
        surface_users: BTreeSet::new(),
        shell_users: BTreeSet::new(),
        group_of: HashMap::new(),
        faces_total: 0,
        bodies: 0,
        open_bodies: 0,
        nodes: 0,
        unplaced: BTreeSet::new(),
        open_material: HashMap::new(),
    };
    ctx.scan();
    ctx.build_scene()?;

    if ctx.bodies == 0 {
        let mut why: Vec<String> = ctx
            .r
            .notes
            .iter()
            .take(3)
            .map(|(k, n)| format!("{k} (x{n})"))
            .collect();
        if why.is_empty() {
            why.push("no surface, trimmed surface or B-rep entity found".into());
        }
        return Err(refuse(format!(
            "this IGES file yielded no geometry this build can mesh: {}",
            why.join("; ")
        )));
    }

    let Ctx {
        mut doc,
        r,
        faces_total,
        bodies,
        open_bodies,
        ..
    } = ctx;
    doc.record(
        "import_iges",
        format!(
            "read by iron-cad (a port of cadmpeg 0.6.12's IGES reader); {} entities; unit {} ({} mm, scale {}){}; {bodies} bod{}, {faces_total} face(s), {open_bodies} open drawn two-sided",
            file.entries.len(),
            unit_label,
            factor,
            scale,
            if unit_known { "" } else { ", no unit declared: millimetres assumed" },
            if bodies == 1 { "y" } else { "ies" },
        ),
    );
    let mut kinds: BTreeMap<i64, usize> = BTreeMap::new();
    for e in &file.entries {
        if !KNOWN.contains(&e.kind) {
            *kinds.entry(e.kind).or_default() += 1;
        }
    }
    if !kinds.is_empty() {
        let list: Vec<String> = kinds.iter().map(|(k, n)| format!("{k} x{n}")).collect();
        doc.record(
            "import_iges_skipped",
            format!("entity types not read: {}", list.join(", ")),
        );
    }
    for (text, n) in r.notes.iter().take(NOTES_RECORDED) {
        doc.record("import_iges_skipped", format!("{text} (x{n})"));
    }
    if r.notes.len() > NOTES_RECORDED {
        doc.record(
            "import_iges_skipped",
            format!(
                "... and {} more kinds of note",
                r.notes.len() - NOTES_RECORDED
            ),
        );
    }
    Ok(doc)
}

impl Ctx<'_, '_> {
    /// Index subfigures, the surfaces other entities use, groups.
    fn scan(&mut self) {
        let file = self.r.file;
        let mut member_of_def: BTreeSet<usize> = BTreeSet::new();
        for (idx, e) in file.entries.iter().enumerate() {
            match e.kind {
                308 => {
                    let Some(rec) = self.r.record(idx) else {
                        continue;
                    };
                    let n = (rec.int_or(2, 0).max(0) as usize).min(rec.len());
                    let name = rec
                        .text(1)
                        .map(|s| s.trim().to_string())
                        .unwrap_or_default();
                    let members: Vec<usize> = (0..n)
                        .filter_map(|i| rec.int(3 + i))
                        .filter_map(|de| file.entry(de).map(|(i, _)| i))
                        .collect();
                    member_of_def.extend(members.iter().copied());
                    self.defs.insert(idx, Def { name, members });
                }
                144 => {
                    if let Some(rec) = self.r.record(idx)
                        && let Some(s) = rec.int(0)
                    {
                        self.surface_users.insert(s);
                    }
                }
                143 => {
                    if let Some(rec) = self.r.record(idx)
                        && let Some(s) = rec.int(1)
                    {
                        self.surface_users.insert(s);
                    }
                }
                140 => {
                    if let Some(rec) = self.r.record(idx)
                        && let Some(s) = rec.int(4)
                    {
                        self.surface_users.insert(s);
                    }
                }
                510 => {
                    if let Some(rec) = self.r.record(idx)
                        && let Some(s) = rec.int(0)
                    {
                        self.surface_users.insert(s);
                    }
                }
                186 => {
                    if let Some(rec) = self.r.record(idx)
                        && let Some(s) = rec.int(0)
                    {
                        self.shell_users.insert(s);
                        let nv = (rec.int_or(2, 0).max(0) as usize).min(rec.len() / 2);
                        for i in 0..nv {
                            if let Some(v) = rec.int(3 + 2 * i) {
                                self.shell_users.insert(v);
                            }
                        }
                    }
                }
                402 if matches!(e.form, 1 | 7) => {
                    if let Some(rec) = self.r.record(idx) {
                        let n = (rec.int_or(0, 0).max(0) as usize).min(rec.len());
                        for i in 0..n {
                            if let Some(de) = rec.int(1 + i) {
                                self.group_of.entry(de).or_insert(idx);
                            }
                        }
                    }
                }
                _ => {}
            }
        }
        self.unplaced = member_of_def;
    }

    fn build_scene(&mut self) -> Result<()> {
        let file = self.r.file;
        // The free entities of the file.
        let root_members: Vec<usize> = (0..file.entries.len())
            .filter(|i| !self.unplaced.contains(i))
            .collect();
        let name = self.base_name.clone();
        let root = Container {
            members: root_members.clone(),
        };
        if let Some(id) = self.build_body(&root, &name) {
            let mut node = Node::new(name.clone());
            node.geometry.push(GeometryRef::Brep(id));
            node.material = self.open_material.get(&id).copied();
            self.attach(node, None)?;
        }
        // Subfigure instances among the free entities.
        for i in root_members {
            if file.entries[i].kind == 408 {
                self.place_instance(i, None, 0)?;
            }
        }
        Ok(())
    }

    fn attach(&mut self, node: Node<f64>, parent: Option<usize>) -> Result<usize> {
        self.nodes += 1;
        self.doc.scene.add(node, parent)
    }

    fn place_instance(&mut self, idx: usize, parent: Option<usize>, depth: usize) -> Result<()> {
        if depth >= MAX_INSTANCE_DEPTH || self.nodes >= MAX_NODES {
            self.r
                .note("a subfigure nesting or instance count was cut at its limit");
            return Ok(());
        }
        let Some(rec) = self.r.record(idx) else {
            return Ok(());
        };
        let entry = self.r.file.entries[idx].clone();
        let Some(def_idx) = rec
            .int(0)
            .and_then(|de| self.r.file.entry(de).map(|(i, _)| i))
        else {
            return Ok(());
        };
        if !self.defs.contains_key(&def_idx) {
            self.r
                .note("a subfigure instance names no subfigure definition");
            return Ok(());
        }
        let own = self.r.own_xf(&entry).unwrap_or(Xf::IDENTITY);
        let t = [
            rec.real_or(1, 0.0),
            rec.real_or(2, 0.0),
            rec.real_or(3, 0.0),
        ];
        let s = rec.real(4).filter(|s| *s > 0.0).unwrap_or(1.0);
        // x' = own (s x + t), in model units; the definition's B-rep is
        // already in millimetres, so only the translations scale.
        let local = Xf {
            r: Xf::scaling(s).r,
            t,
        };
        let placed = own.after(&local);
        let placement = Xf {
            r: placed.r,
            t: scl(placed.t, self.factor),
        };
        let name = self.defs[&def_idx].name.clone();
        let mut node = Node::new(if name.is_empty() {
            format!("{}-subfigure", self.base_name)
        } else {
            name.clone()
        });
        node.transform = to_transform(&placement);
        let brep = self.build_def(def_idx);
        if let Some(id) = brep {
            node.geometry.push(GeometryRef::Brep(id));
            node.material = self.open_material.get(&id).copied();
        }
        let at = self.attach(node, parent)?;
        // Instances nested in the definition.
        let members = self.defs[&def_idx].members.clone();
        for m in members {
            if self.r.file.entries[m].kind == 408 {
                self.place_instance(m, Some(at), depth + 1)?;
            }
        }
        Ok(())
    }

    fn build_def(&mut self, def_idx: usize) -> Option<EntityId> {
        if let Some(b) = self.built.get(&def_idx) {
            return *b;
        }
        // Guard against a definition that contains itself.
        self.built.insert(def_idx, None);
        let members = self.defs[&def_idx].members.clone();
        let name = {
            let n = &self.defs[&def_idx].name;
            if n.is_empty() {
                format!("{}-subfigure{}", self.base_name, def_idx)
            } else {
                n.clone()
            }
        };
        let id = self.build_body(&Container { members }, &name);
        self.built.insert(def_idx, id);
        id
    }

    /// The B-rep of a container's faces and solids; its id in the document.
    fn build_body(&mut self, c: &Container, name: &str) -> Option<EntityId> {
        let file = self.r.file;
        let root = self.root;
        // Faces from trimmed and bounded surfaces, grouped by 402.
        let mut specs: Vec<(FaceSpec, Option<usize>)> = Vec::new();
        let mut solids: Vec<i64> = Vec::new();
        for &i in &c.members {
            let e = &file.entries[i];
            let de = (2 * i + 1) as i64;
            if matches!(e.use_flag, 5 | 6) && !matches!(e.kind, 144 | 143 | 186 | 514) {
                continue;
            }
            match e.kind {
                144 => {
                    if let Some(spec) = self.r.trimmed_144(de, &root) {
                        specs.push((spec, self.group_of.get(&de).copied()));
                    }
                }
                143 => {
                    if let Some(spec) = self.r.bounded_143(de, &root) {
                        specs.push((spec, self.group_of.get(&de).copied()));
                    }
                }
                186 => solids.push(de),
                514 if !self.shell_users.contains(&de) => solids.push(de),
                108 | 114 | 118 | 120 | 122 | 128 | 140 | 190 | 192 | 194 | 196 | 198
                    if !self.surface_users.contains(&de) =>
                {
                    if let Some(spec) = self.r.untrimmed(de, &root) {
                        specs.push((spec, self.group_of.get(&de).copied()));
                    }
                }
                _ => {}
            }
        }
        if specs.is_empty() && solids.is_empty() {
            return None;
        }

        // The weld tolerance: a millionth of the model's size.
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for (spec, _) in &specs {
            for chain in &spec.loops {
                for s in chain {
                    for p in [s.start(), s.end()] {
                        for k in 0..3 {
                            lo[k] = lo[k].min(p[k]);
                            hi[k] = hi[k].max(p[k]);
                        }
                    }
                }
            }
        }
        let diag = if lo[0] <= hi[0] { dist(lo, hi) } else { 0.0 };
        let size = if diag > 0.0 {
            diag
        } else {
            self.r
                .file
                .global
                .max_coordinate
                .map_or(0.0, |m| m * self.factor)
        };
        let tol = (1e-6 * size).max(1e-9);
        let mut b = Builder::new(name, tol);

        // Group faces into shells.
        let mut groups: BTreeMap<Option<usize>, Vec<u32>> = BTreeMap::new();
        for (spec, group) in &specs {
            if let Some(f) = b.add_face(spec, None) {
                groups.entry(*group).or_default().push(f);
            }
        }
        let read = b.brep.faces.len();
        super::orient::orient(&mut b.brep, 0..read);
        for (_, faces) in groups {
            b.add_shell(faces);
        }
        for de in solids {
            if !b.msbo(self.r, de, &root) {
                self.r.note("a B-rep solid or shell could not be read");
            }
        }
        if b.brep.faces.is_empty() {
            return None;
        }
        if b.open_loops > 0 {
            self.r.note(format!(
                "{} trimming loop(s) did not close within tolerance and were closed through their end points",
                b.open_loops
            ));
        }
        if b.dropped_faces > 0 {
            self.r.note(format!(
                "{} face(s) had no usable boundary",
                b.dropped_faces
            ));
        }

        // Colours.
        let open = b.brep.solids.is_empty() || b.brep.shells.iter().any(|s| !s.closed);
        let colours: Vec<i64> = std::mem::take(&mut b.face_colours);
        let mut brep = b.brep;
        let mut used: BTreeSet<u32> = BTreeSet::new();
        for (i, field) in colours.iter().enumerate() {
            if let Some(m) = self.colours.index(&mut self.doc, self.r, *field, name) {
                brep.faces[i].material = Some(m);
                used.insert(m);
            }
        }
        self.faces_total += brep.faces.len();
        self.bodies += 1;
        let id = self.finish(brep, open, &used);
        Some(id)
    }

    fn finish(&mut self, brep: Brep<f64>, open: bool, used: &BTreeSet<u32>) -> EntityId {
        let name = brep.name.clone();
        let id = self.doc.add_brep(brep);
        if open {
            self.open_bodies += 1;
            // An open body has no inside: its materials are two-sided or a
            // culling renderer drops half of it.
            for m in used {
                if let Some(mat) = self.doc.materials.get_mut(*m as usize) {
                    mat.double_sided = true;
                }
            }
            let m = self.colours.open_surface(&mut self.doc, &name);
            let material = self.doc.materials[m as usize].id;
            self.open_material.insert(id, material);
        }
        id
    }
}

/// The scene transform of an affine map.
fn to_transform(x: &Xf) -> Transform<f64> {
    let col = |j: usize| Vec4::new(x.r[0][j], x.r[1][j], x.r[2][j], 0.0);
    Transform::from_mat4(&Mat4 {
        c: [
            col(0),
            col(1),
            col(2),
            Vec4::new(x.t[0], x.t[1], x.t[2], 1.0),
        ],
    })
}
