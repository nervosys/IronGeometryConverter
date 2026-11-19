//! FreeCAD documents (`.FCStd`): a ZIP archive holding `Document.xml` (the
//! objects and their properties), one OpenCASCADE shape file per shape
//! property (`*.brp`, read by [`crate::brep`]), `GuiDocument.xml` (how each
//! object is shown) and the binary side files its colour lists point at.
//!
//! Ported from cadmpeg-codec-freecad 0.6.12: `container.rs` (the archive and
//! its entries), `native.rs` (objects, properties and links), `placement.rs`
//! (the `Placement` property and its quaternion frame), `product.rs` (how
//! `App::Part`, groups and `App::Link` place what they hold, and
//! `linked_prototype_transform`), `design.rs` (`hide_intermediate_bodies`:
//! the members of a `PartDesign::Body` and a feature's tool shapes are not
//! shown) and `gui.rs` (`Visibility`, `ShapeColor`, `DiffuseColor`,
//! `ShapeAppearance` and the colour-list and material-list side files). The
//! code is modified, not cadmpeg's.
//!
//! What is read:
//!
//! - every object's `Shape` property, as a B-rep in millimetres (FreeCAD's
//!   own unit; the file records none), placed in the world by the
//!   `Placement` of the `App::Part`, assembly and group objects that hold it
//!   (the shape file already carries the object's own placement in its root
//!   location);
//! - `App::Link` objects as further uses of the shape they link, with the
//!   link's placement (`LinkTransform` true: on top of the linked object's;
//!   false: instead of it);
//! - visibility, from `GuiDocument.xml` and else from the object's own
//!   `Visibility`: a hidden object, the members of a `PartDesign::Body` and a
//!   feature's tool shapes are not part of the result;
//! - colour: `ShapeAppearance`, else `DiffuseColor` (one colour for the whole
//!   shape, or one per face in `TopExp` face order), else `ShapeColor`, as
//!   sRGB packed RGBA (stored linear in the document).
//!
//! What is not read: sketches, drawings, spreadsheets, constraints, the
//! feature tree and every other property, element maps, transparency, link
//! arrays, scaled links and links to other documents (each counted in a
//! provenance record), and GUI-only state.
//!
//! Changes from cadmpeg: cadmpeg transfers the whole document (features,
//! constraints, products) into its IR; this builds the displayed geometry
//! only, with every placement applied to it.
//!
//! The archive is hostile input: every entry is read with a size limit and
//! all reads draw on one total budget; counts of objects, instances and faces
//! are bounded; no entry name touches the file system.

use crate::acis;
use crate::brep::{self, Part};
use crate::common::xf::*;
use iron_codec::xml::{Document as Xml, Node, ParsingOptions};
use iron_codec::zip::ZipArchive;
use iron_core::{CoordinateFrame, Result};
use iron_geom::Document;
use std::collections::{BTreeMap, HashMap, HashSet};

/// The largest `Document.xml` or `GuiDocument.xml`.
const MAX_XML: usize = 128 << 20;
/// The largest shape file.
const MAX_SHAPE: usize = 256 << 20;
/// The largest colour or material side file.
const MAX_SIDE: usize = 64 << 20;
/// What every read of the archive may add up to.
const MAX_TOTAL: usize = 1 << 30;
/// XML nodes parsed.
const NODES_LIMIT: u32 = 20_000_000;
/// Objects read from a document.
const MAX_OBJECTS: usize = 200_000;
/// Shape uses (objects and links) built.
const MAX_INSTANCES: usize = 100_000;
/// B-rep faces built across the document.
const MAX_FACES: usize = 4_000_000;
/// How deep containers nest.
const MAX_DEPTH: usize = 64;
/// Distinct kinds of note kept before the rest are pooled.
const MAX_NOTES: usize = 60;

type Notes = BTreeMap<String, usize>;

fn note(notes: &mut Notes, text: impl Into<String>) {
    let mut text: String = text.into();
    if text.len() > 200 {
        let mut end = 200;
        while !text.is_char_boundary(end) {
            end -= 1;
        }
        text.truncate(end);
    }
    let key = if notes.len() >= MAX_NOTES && !notes.contains_key(&text) {
        "further notes of other kinds".to_string()
    } else {
        text
    };
    *notes.entry(key).or_default() += 1;
}

// ---- the document -------------------------------------------------------------------

#[derive(Default)]
struct Obj {
    name: String,
    kind: String,
    label: Option<String>,
    /// The `Shape` property's file.
    shape: Option<String>,
    /// Shape properties other than `Shape` (tool shapes), not read.
    tool_shapes: usize,
    placement: Option<Xf>,
    link_placement: Option<Xf>,
    /// `Group` and `ElementList`.
    members: Vec<String>,
    link: Option<String>,
    link_external: bool,
    link_transform: Option<bool>,
    scaled: bool,
    visible: Option<bool>,
}

/// How an object is shown, from `GuiDocument.xml`.
#[derive(Default, Clone)]
struct Look {
    visible: Option<bool>,
    shape_color: Option<u32>,
    diffuse: Option<String>,
    appearance: Option<(String, u32)>,
}

fn elements<'a, 'i>(n: Node<'a, 'i>) -> impl Iterator<Item = Node<'a, 'i>> {
    n.children().filter(|c| c.is_element())
}

fn named<'a, 'i>(n: Node<'a, 'i>, tag: &'a str) -> Option<Node<'a, 'i>> {
    elements(n).find(|c| c.tag_name().name() == tag)
}

fn parse_bool(s: &str) -> Option<bool> {
    match s {
        "true" | "True" | "1" => Some(true),
        "false" | "False" | "0" => Some(false),
        _ => None,
    }
}

fn number(n: Node, attr: &str) -> Option<f64> {
    n.attribute(attr)?
        .trim()
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
}

/// A `PropertyPlacement`'s frame: from a quaternion (`Q0`..`Q3`, x y z w) or
/// an axis and angle (`Ox`, `Oy`, `Oz`, `A`).
fn placement(n: Node) -> Option<Xf> {
    let pos = [number(n, "Px")?, number(n, "Py")?, number(n, "Pz")?];
    let q = if n.has_attribute("A") {
        let axis = [number(n, "Ox")?, number(n, "Oy")?, number(n, "Oz")?];
        let angle = number(n, "A")?;
        let axis = unit(axis).unwrap_or([0.0, 0.0, 1.0]);
        let (s, c) = (angle / 2.0).sin_cos();
        [axis[0] * s, axis[1] * s, axis[2] * s, c]
    } else {
        [
            number(n, "Q0")?,
            number(n, "Q1")?,
            number(n, "Q2")?,
            number(n, "Q3")?,
        ]
    };
    // Scaled first so no component overflows when squared (as cadmpeg does).
    let scale = q.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    if scale.is_nan() || scale <= 0.0 {
        return None;
    }
    let [x, y, z, w] = q.map(|v| v / scale);
    let norm = (x * x + y * y + z * z + w * w).sqrt();
    let [x, y, z, w] = [x / norm, y / norm, z / norm, w / norm];
    let xf = Xf {
        r: [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w),
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w),
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ],
        t: pos,
    };
    (finite(pos) && xf.r.iter().all(|r| finite(*r))).then_some(xf)
}

struct Parsed {
    objs: Vec<Obj>,
    program_version: Option<String>,
}

fn parse_document(root: Node, notes: &mut Notes) -> Parsed {
    let mut kinds: Vec<(String, String)> = Vec::new();
    let mut data: Vec<Node> = Vec::new();
    for sec in elements(root) {
        match sec.tag_name().name() {
            "Objects" => {
                for o in elements(sec).filter(|o| o.tag_name().name() == "Object") {
                    if kinds.len() >= MAX_OBJECTS {
                        note(notes, "objects beyond the limit were not read");
                        break;
                    }
                    if let (Some(n), Some(t)) = (o.attribute("name"), o.attribute("type")) {
                        kinds.push((n.to_string(), t.to_string()));
                    }
                }
            }
            "ObjectData" => data.extend(elements(sec).filter(|o| o.tag_name().name() == "Object")),
            _ => {}
        }
    }
    let by_name: HashMap<&str, Node> = data
        .iter()
        .filter_map(|o| Some((o.attribute("name")?, *o)))
        .collect();
    let mut objs = Vec::with_capacity(kinds.len());
    let mut seen: HashSet<&str> = HashSet::new();
    for (name, kind) in &kinds {
        if !seen.insert(name.as_str()) {
            note(
                notes,
                "an object name is declared twice; the first was kept",
            );
            continue;
        }
        let mut obj = Obj {
            name: name.clone(),
            kind: kind.clone(),
            ..Obj::default()
        };
        if let Some(props) = by_name
            .get(name.as_str())
            .and_then(|o| named(*o, "Properties"))
        {
            for p in elements(props).filter(|p| p.tag_name().name() == "Property") {
                read_property(&mut obj, p, notes);
            }
        }
        objs.push(obj);
    }
    Parsed {
        objs,
        program_version: root.attribute("ProgramVersion").map(str::to_string),
    }
}

fn read_property(obj: &mut Obj, p: Node, notes: &mut Notes) {
    let (Some(name), Some(ty)) = (p.attribute("name"), p.attribute("type")) else {
        return;
    };
    let Some(child) = elements(p).next() else {
        return;
    };
    match (name, ty) {
        (_, "Part::PropertyPartShape") => {
            let file = child.attribute("file").filter(|f| !f.is_empty());
            if name == "Shape" {
                obj.shape = file.map(str::to_string);
            } else if file.is_some() {
                obj.tool_shapes += 1;
            }
        }
        ("Placement", "App::PropertyPlacement") => match placement(child) {
            Some(x) => obj.placement = Some(x),
            None => note(notes, "a placement is not readable and was taken as none"),
        },
        ("LinkPlacement", "App::PropertyPlacement") => match placement(child) {
            Some(x) => obj.link_placement = Some(x),
            None => note(
                notes,
                "a link placement is not readable and was taken as none",
            ),
        },
        ("Label", "App::PropertyString") => {
            obj.label = child.attribute("value").map(str::to_string);
        }
        ("Visibility", "App::PropertyBool") => {
            obj.visible = child.attribute("value").and_then(parse_bool);
        }
        ("Group" | "ElementList", "App::PropertyLinkList" | "App::PropertyXLinkList") => {
            for l in elements(child) {
                if let Some(v) = l.attribute("value").or_else(|| l.attribute("name"))
                    && obj.members.len() < MAX_OBJECTS
                {
                    obj.members.push(v.to_string());
                }
            }
        }
        ("LinkTransform", "App::PropertyBool") => {
            obj.link_transform = child.attribute("value").and_then(parse_bool);
        }
        ("LinkedObject", "App::PropertyXLink" | "App::PropertyLink") => {
            if child.attribute("file").is_some_and(|f| !f.is_empty()) {
                obj.link_external = true;
            }
            obj.link = child
                .attribute("name")
                .or_else(|| child.attribute("value"))
                .filter(|v| !v.is_empty())
                .map(str::to_string);
        }
        ("Scale", _) => {
            if number(child, "value").is_some_and(|v| (v - 1.0).abs() > 1e-12) {
                obj.scaled = true;
            }
        }
        ("ScaleVector", _) => {
            let v = ["x", "y", "z"].map(|a| number(child, a).unwrap_or(1.0));
            if v.iter().any(|c| (c - 1.0).abs() > 1e-12) {
                obj.scaled = true;
            }
        }
        _ => {}
    }
}

fn parse_gui(root: Node) -> (HashMap<String, Look>, usize) {
    let mut looks = HashMap::new();
    let mut count = 0usize;
    for sec in elements(root).filter(|s| s.tag_name().name() == "ViewProviderData") {
        for vp in elements(sec).filter(|v| v.tag_name().name() == "ViewProvider") {
            count += 1;
            if count > MAX_OBJECTS {
                return (looks, count);
            }
            let (Some(name), Some(props)) = (vp.attribute("name"), named(vp, "Properties")) else {
                continue;
            };
            let mut look = Look::default();
            for p in elements(props).filter(|p| p.tag_name().name() == "Property") {
                let (Some(pn), Some(child)) = (p.attribute("name"), elements(p).next()) else {
                    continue;
                };
                match pn {
                    "Visibility" => look.visible = child.attribute("value").and_then(parse_bool),
                    "ShapeColor" => {
                        look.shape_color = child.attribute("value").and_then(|v| v.parse().ok());
                    }
                    "DiffuseColor" => {
                        look.diffuse = child
                            .attribute("file")
                            .filter(|f| !f.is_empty())
                            .map(str::to_string);
                    }
                    "ShapeAppearance" => {
                        let version = child
                            .attribute("version")
                            .and_then(|v| v.parse().ok())
                            .unwrap_or(0);
                        look.appearance = child
                            .attribute("file")
                            .filter(|f| !f.is_empty())
                            .map(|f| (f.to_string(), version));
                    }
                    _ => {}
                }
            }
            looks.insert(name.to_string(), look);
        }
    }
    (looks, count)
}

// ---- the archive ---------------------------------------------------------------------

struct Archive<'a> {
    zip: ZipArchive<'a>,
    spent: usize,
}

impl Archive<'_> {
    fn read(&mut self, name: &str, limit: usize) -> std::result::Result<Vec<u8>, String> {
        let entry = self
            .zip
            .by_name(name)
            .or_else(|| self.zip.by_name_ignore_case(name))
            .ok_or_else(|| format!("{name} is not in the archive"))?;
        if entry.is_dir() {
            return Err(format!("{name} is a folder"));
        }
        let size = usize::try_from(entry.uncompressed_size).unwrap_or(usize::MAX);
        if self.spent.saturating_add(size) > MAX_TOTAL {
            return Err(format!(
                "{name} would take the archive past the total read budget"
            ));
        }
        let bytes = self
            .zip
            .read(entry, limit)
            .map_err(|e| format!("{name}: {e}"))?;
        self.spent = self.spent.saturating_add(bytes.len());
        Ok(bytes)
    }
}

fn xml_text(bytes: &[u8]) -> std::result::Result<&str, String> {
    std::str::from_utf8(bytes)
        .map(|t| t.trim_start_matches('\u{feff}'))
        .map_err(|_| "it is not valid UTF-8 text".to_string())
}

// ---- colour ----------------------------------------------------------------------------

fn rgb(packed: u32) -> [f32; 3] {
    [
        ((packed >> 24) & 0xff) as f32 / 255.0,
        ((packed >> 16) & 0xff) as f32 / 255.0,
        ((packed >> 8) & 0xff) as f32 / 255.0,
    ]
}

fn u32_at(b: &[u8], at: usize) -> Option<u32> {
    let s = b.get(at..at.checked_add(4)?)?;
    Some(u32::from_le_bytes(s.try_into().ok()?))
}

/// `DiffuseColor`: a count, then that many packed colours.
fn colour_list(b: &[u8]) -> Option<Vec<u32>> {
    let n = u32_at(b, 0)? as usize;
    if n.checked_mul(4)?.checked_add(4)? > b.len() {
        return None;
    }
    (0..n).map(|i| u32_at(b, 4 + 4 * i)).collect()
}

/// `ShapeAppearance`: the diffuse colour of each material of the list.
fn material_diffuse(b: &[u8], version: u32) -> Option<Vec<u32>> {
    let (n, mut at) = match version {
        0 | 1 => {
            let h = u32_at(b, 0)? as i32;
            if h < 0 {
                (u32_at(b, 4)? as usize, 8)
            } else {
                (h as usize, 4)
            }
        }
        2 | 3 => (u32_at(b, 0)? as usize, 4),
        _ => return None,
    };
    if n.checked_mul(24)?.checked_add(at)? > b.len() {
        return None;
    }
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        out.push(u32_at(b, at + 4)?);
        at += 24;
    }
    Some(out)
}

/// The packed colours of an object: its material list, else its colour list,
/// else its one shape colour.
fn colours(look: &Look, arch: &mut Archive, notes: &mut Notes) -> Vec<u32> {
    if let Some((file, version)) = &look.appearance {
        match arch.read(file, MAX_SIDE) {
            Ok(b) => match material_diffuse(&b, *version) {
                Some(l) if !l.is_empty() => return l,
                Some(_) => {}
                None => note(notes, "a ShapeAppearance list is not readable"),
            },
            Err(e) => note(notes, format!("a colour file was not read: {e}")),
        }
    }
    if let Some(file) = &look.diffuse {
        match arch.read(file, MAX_SIDE) {
            Ok(b) => match colour_list(&b) {
                Some(l) if !l.is_empty() => return l,
                Some(_) => {}
                None => note(notes, "a DiffuseColor list is not readable"),
            },
            Err(e) => note(notes, format!("a colour file was not read: {e}")),
        }
    }
    look.shape_color.into_iter().collect()
}

// ---- placing ---------------------------------------------------------------------------------

fn is_container(kind: &str) -> bool {
    matches!(
        kind,
        "App::Part" | "Assembly::AssemblyObject" | "Assembly::AssemblyLink" | "App::LinkGroup"
    ) || kind.starts_with("App::DocumentObjectGroup")
}

fn is_body(kind: &str) -> bool {
    kind == "PartDesign::Body"
}

/// Where an object's container puts everything in it.
fn container_xf(
    index: usize,
    objs: &[Obj],
    parent: &HashMap<usize, usize>,
    notes: &mut Notes,
) -> Xf {
    let mut x = Xf::IDENTITY;
    let mut cur = index;
    for _ in 0..MAX_DEPTH {
        let Some(&p) = parent.get(&cur) else {
            return x;
        };
        if let Some(pl) = objs.get(p).and_then(|o| o.placement.as_ref()) {
            x = pl.after(&x);
        }
        cur = p;
    }
    note(notes, "containers nest deeper than are followed");
    x
}

// ---- reading -----------------------------------------------------------------------------------

/// One shape to place in the world.
struct Use {
    file: String,
    /// The object whose look colours it.
    look: String,
    name: String,
    /// The shape file's own transform to this use's: applied after the file's.
    xf: Xf,
}

enum Shape {
    Ready { parts: Vec<Part>, faces: usize },
    Failed,
}

/// Read an `.FCStd` archive into a document of B-reps, one node per displayed
/// shape, in millimetres.
pub fn read(bytes: &[u8], name: &str) -> Result<Document<f64>> {
    let fail = |d: String| acis::refuse("fcstd", d);
    let zip = ZipArchive::new(bytes).map_err(|e| fail(format!("not a ZIP archive: {e}")))?;
    let mut arch = Archive { zip, spent: 0 };
    let mut notes = Notes::new();

    // ---- Document.xml
    let doc_bytes = arch.read("Document.xml", MAX_XML).map_err(fail)?;
    let doc_text = xml_text(&doc_bytes).map_err(|e| fail(format!("Document.xml: {e}")))?;
    let options = ParsingOptions {
        nodes_limit: NODES_LIMIT,
        ..ParsingOptions::default()
    };
    let xml = Xml::parse_with_options(doc_text, options)
        .map_err(|e| fail(format!("Document.xml is malformed: {e}")))?;
    let root = xml.root_element();
    if root.tag_name().name() != "Document" {
        return Err(fail(format!(
            "Document.xml's root element is `{}`, not Document",
            root.tag_name().name()
        )));
    }
    let Parsed {
        objs,
        program_version,
    } = parse_document(root, &mut notes);

    // ---- GuiDocument.xml
    let mut looks: HashMap<String, Look> = HashMap::new();
    let mut gui_present = false;
    if arch.zip.by_name_ignore_case("GuiDocument.xml").is_some() {
        match arch.read("GuiDocument.xml", MAX_XML) {
            Ok(b) => match xml_text(&b).map(|t| {
                Xml::parse_with_options(
                    t,
                    ParsingOptions {
                        nodes_limit: NODES_LIMIT,
                        ..ParsingOptions::default()
                    },
                )
            }) {
                Ok(Ok(g)) => {
                    gui_present = true;
                    let (l, n) = parse_gui(g.root_element());
                    if n > MAX_OBJECTS {
                        note(&mut notes, "view providers beyond the limit were not read");
                    }
                    looks = l;
                }
                _ => note(
                    &mut notes,
                    "GuiDocument.xml is not readable; every object counts as shown and uncoloured",
                ),
            },
            Err(e) => note(&mut notes, format!("GuiDocument.xml was not read: {e}")),
        }
    }

    // ---- structure: who holds whom, which are bodies' members
    let index: HashMap<&str, usize> = objs
        .iter()
        .enumerate()
        .map(|(i, o)| (o.name.as_str(), i))
        .collect();
    let mut parent: HashMap<usize, usize> = HashMap::new();
    let mut body_member: HashSet<usize> = HashSet::new();
    for (i, o) in objs.iter().enumerate() {
        let body = is_body(&o.kind);
        if !(body || is_container(&o.kind)) {
            continue;
        }
        for m in &o.members {
            let Some(&mi) = index.get(m.as_str()) else {
                continue;
            };
            if mi == i {
                continue;
            }
            if body {
                body_member.insert(mi);
            } else {
                parent.entry(mi).or_insert(i);
            }
        }
    }
    let visible = |o: &Obj| -> bool {
        looks
            .get(&o.name)
            .and_then(|l| l.visible)
            .or(o.visible)
            .unwrap_or(true)
    };

    // ---- the shape uses
    let mut uses: Vec<Use> = Vec::new();
    let mut hidden = 0usize;
    let mut tool_shapes = 0usize;
    let mut members = 0usize;
    let mut links = 0usize;
    for (i, o) in objs.iter().enumerate() {
        tool_shapes += o.tool_shapes;
        let label = o.label.clone().unwrap_or_else(|| o.name.clone());
        if let Some(file) = &o.shape {
            if body_member.contains(&i) {
                members += 1;
            } else if !visible(o) {
                hidden += 1;
            } else if uses.len() < MAX_INSTANCES {
                uses.push(Use {
                    file: file.clone(),
                    look: o.name.clone(),
                    name: label.clone(),
                    xf: container_xf(i, &objs, &parent, &mut notes),
                });
            } else {
                note(&mut notes, "shape uses beyond the limit were not read");
            }
        }
        if o.kind == "App::Link" {
            links += 1;
            if !visible(o) || body_member.contains(&i) {
                continue;
            }
            if o.link_external {
                note(&mut notes, "a link to another document was not read");
                continue;
            }
            if o.scaled {
                note(&mut notes, "a scaled link was not read");
                continue;
            }
            let Some(&ti) = o.link.as_deref().and_then(|l| index.get(l)) else {
                note(&mut notes, "a link to nothing readable was not read");
                continue;
            };
            let Some(target) = objs.get(ti) else { continue };
            let Some(file) = &target.shape else {
                note(&mut notes, "a link to an object with no shape was not read");
                continue;
            };
            let on_top = o.link_transform.unwrap_or(false);
            let own = match (&o.link_placement, &o.placement) {
                (Some(lp), Some(p)) => Some(if on_top { lp } else { p }),
                (Some(lp), None) => Some(lp),
                (None, p) => p.as_ref(),
            };
            let own = own.copied().unwrap_or(Xf::IDENTITY);
            let local = if on_top {
                own
            } else {
                // The link's placement replaces the linked object's.
                let Some(inv) = target
                    .placement
                    .as_ref()
                    .map_or(Some(Xf::IDENTITY), brep::parse::inverse)
                else {
                    note(&mut notes, "a linked object's placement has no inverse");
                    continue;
                };
                own.after(&inv)
            };
            if uses.len() >= MAX_INSTANCES {
                note(&mut notes, "shape uses beyond the limit were not read");
                continue;
            }
            uses.push(Use {
                file: file.clone(),
                look: target.name.clone(),
                name: label,
                xf: container_xf(i, &objs, &parent, &mut notes).after(&local),
            });
        }
        if o.kind == "App::LinkElement" {
            note(&mut notes, "a link array element was not read");
        }
    }

    // ---- decode each shape file once, and build the document
    let mut remaining: HashMap<&str, usize> = HashMap::new();
    for u in &uses {
        *remaining.entry(u.file.as_str()).or_default() += 1;
    }
    let mut cache: HashMap<String, Shape> = HashMap::new();
    let mut skipped = brep::shape::Skipped::default();
    let mut doc = Document::new(CoordinateFrame::CAD_MM);
    doc.metadata.insert("cad_format".into(), "fcstd".into());
    if let Some(v) = &program_version {
        doc.metadata.insert("freecad_version".into(), v.clone());
    }
    if !name.is_empty() {
        doc.metadata.insert("source_name".into(), name.to_string());
    }
    let (mut bodies_made, mut faces_made, mut open) = (0usize, 0usize, 0usize);
    let mut faces_budget = MAX_FACES;
    let mut colour_cache: HashMap<String, Vec<u32>> = HashMap::new();
    for u in &uses {
        let left = remaining.entry(u.file.as_str()).or_default();
        *left = left.saturating_sub(1);
        let last = *left == 0;
        if !cache.contains_key(&u.file) {
            let shape = match arch.read(&u.file, MAX_SHAPE) {
                Err(e) => {
                    note(&mut notes, format!("{}: {e}", u.name));
                    Shape::Failed
                }
                Ok(b) => match brep::decode(&b) {
                    Err(e) => {
                        note(&mut notes, format!("{}: {e}", u.name));
                        Shape::Failed
                    }
                    Ok(d) => {
                        for (k, n) in d.notes {
                            *notes.entry(k).or_default() += n;
                        }
                        skipped.curve2ds += d.skipped.curve2ds;
                        skipped.polygons3d += d.skipped.polygons3d;
                        skipped.polygons_on_triangulations += d.skipped.polygons_on_triangulations;
                        skipped.triangulations += d.skipped.triangulations;
                        Shape::Ready {
                            parts: d.parts,
                            faces: d.faces,
                        }
                    }
                },
            };
            cache.insert(u.file.clone(), shape);
        }
        let shape = if last {
            cache.remove(&u.file).unwrap_or(Shape::Failed)
        } else {
            match cache.get(&u.file) {
                Some(Shape::Ready { parts, faces }) => Shape::Ready {
                    parts: parts.clone(),
                    faces: *faces,
                },
                _ => Shape::Failed,
            }
        };
        let Shape::Ready { mut parts, faces } = shape else {
            continue;
        };
        let count: usize = parts.iter().map(|p| p.brep.faces.len()).sum();
        if count > faces_budget {
            note(&mut notes, "shapes beyond the face limit were not read");
            continue;
        }
        faces_budget -= count;
        let mut placed = Vec::with_capacity(parts.len());
        for mut p in parts.drain(..) {
            if !u.xf.is_identity()
                && let Err(e) = brep::place::transform_brep(&mut p.brep, &u.xf)
            {
                note(&mut notes, format!("{}: {e}", u.name));
                continue;
            }
            placed.push(p);
        }
        let list = match colour_cache.get(&u.look) {
            Some(l) => l.clone(),
            None => {
                let l = looks
                    .get(&u.look)
                    .map(|look| colours(look, &mut arch, &mut notes))
                    .unwrap_or_default();
                colour_cache.insert(u.look.clone(), l.clone());
                l
            }
        };
        let usable = match list.len() {
            0 => None,
            1 => Some(false),
            n if n == faces => Some(true),
            _ => {
                note(
                    &mut notes,
                    "a colour list does not match the shape's face count and was not applied",
                );
                None
            }
        };
        let colour_of = |i: u32| -> Option<[f32; 3]> {
            match usable? {
                false => list.first().map(|c| rgb(*c)),
                true => list.get((i as usize).checked_sub(1)?).map(|c| rgb(*c)),
            }
        };
        let bodies = brep::bodies(placed, colour_of);
        let added = acis::add_bodies(&mut doc, bodies, &u.name, None)?;
        bodies_made += added.bodies;
        faces_made += added.faces;
        open += added.open_bodies;
    }

    if bodies_made == 0 {
        let mut why: Vec<String> = notes
            .iter()
            .take(3)
            .map(|(k, n)| format!("{k} (x{n})"))
            .collect();
        if why.is_empty() {
            why.push(if objs.is_empty() {
                "the document has no objects".into()
            } else {
                "no displayed object has a shape".into()
            });
        }
        return Err(fail(format!(
            "this document yielded no geometry this build can mesh: {}",
            why.join("; ")
        )));
    }
    doc.metadata.insert("unit_assumed".into(), "mm".into());
    doc.record(
        "import_freecad",
        format!(
            "read by iron-cad (a port of cadmpeg 0.6.12's FreeCAD reader); {} object(s), {} shape use(s), {} B-rep(s) with {} face(s), {} open drawn two-sided; unit mm assumed (FreeCAD stores no unit); GuiDocument.xml {}; not shown: {hidden} hidden object(s), {members} body member(s), {tool_shapes} tool shape(s); {links} link object(s); not used: {} parameter curve(s), {} 3-D polygon(s), {} polygon(s) on a triangulation, {} triangulation(s)",
            objs.len(),
            uses.len(),
            bodies_made,
            faces_made,
            open,
            if gui_present { "read" } else { "absent" },
            skipped.curve2ds,
            skipped.polygons3d,
            skipped.polygons_on_triangulations,
            skipped.triangulations,
        ),
    );
    for (text, n) in &notes {
        doc.record("import_freecad_skipped", format!("{text} (x{n})"));
    }
    Ok(doc)
}

#[cfg(test)]
mod tests;
