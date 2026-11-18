//! Native CAD formats, read through [cadmpeg](https://github.com/cadmpeg/cadmpeg).
//!
//! SolidWorks, CATIA V5, Siemens NX, Creo, Inventor, Fusion 360, Rhino,
//! FreeCAD, IGES, ACIS, Creo View and binary USD. Most of these are proprietary
//! and undocumented, and decoding them is years of byte-level work governed by
//! clean-room rules: format knowledge from legally possessed files and public
//! documentation, never from vendor SDKs or decompiled binaries. That work
//! exists, in the open, under Apache-2.0, so this module adapts it rather than
//! repeating it — the same reasoning that keeps a solid-modelling kernel out of
//! this engine.
//!
//! ## What arrives
//!
//! cadmpeg decodes to its own B-rep model, always in millimetres. This module
//! turns that into what the rest of the engine computes with:
//!
//! - **One closed mesh per body.** Each face is tessellated by
//!   `cadmpeg-tessellate`, which trims faces in their own parameter space and
//!   samples shared edges once, so neighbouring faces meet exactly. Those shared
//!   samples are welded here, which makes a solid body a closed surface that
//!   `volume` and `mass_properties` can use.
//! - **The assembly as a scene.** Occurrences become nodes with their
//!   placements, and a body used by several occurrences is stored once and
//!   instanced, as the scene graph is designed to do.
//! - **Display meshes as a fallback.** Where a format's exact geometry is not
//!   decoded yet (cadmpeg's support level is below L2, as for NX and Creo
//!   today), the display tessellation the CAD system saved in the file is used
//!   instead, and the provenance says so.
//! - **What was lost, said.** cadmpeg reports every construct it could not carry
//!   as a machine-readable loss. Those are recorded in the document's
//!   provenance rather than dropped.
//!
//! Exact surfaces are not copied into the engine's own `Brep`: the meshes are
//! tessellated *from* them, with trimming this engine does not implement. A
//! caller who needs the exact B-rep should hand the file to a kernel.
//!
//! ## Containment
//!
//! These decoders parse undocumented binary formats from files whose author is
//! unknown, and they are third-party code. Decoding therefore runs on its own
//! thread with a deep stack, inside `catch_unwind`: a panic in a decoder
//! becomes an error naming the file, not a crashed host application, and the
//! stack is large enough that legitimate deep structures do not overflow it.
//! An abort — an allocation failure, or a stack overflow past that depth — is
//! not something any in-process guard can catch, and running untrusted files
//! in a separate process remains the integrator's choice.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::{
    CoordinateFrame, EntityId, IronError, Location, Mat4, Result, Transform, Vec3, Vec4,
};
use iron_geom::attribute::names;
use iron_geom::scene::{GeometryRef, Material, Node};
use iron_geom::{AttributeData, Document, Domain, Mesh};
use std::collections::HashMap;

use cadmpeg_core::decode::{DecodeArena, DecodeContext, DecodePolicy, View};
use cadmpeg_ir::CadIr;
use cadmpeg_ir::codec::{Codec, DecodeOptions};
use cadmpeg_ir::ids::BodyId;
use cadmpeg_ir::products::{OccurrenceParent, PrototypeReference};
use cadmpeg_ir::report::decode::DecodeReport;
use cadmpeg_registry::{DETECTION_PREFIX_LEN, InputCatalog, headline_level};
use cadmpeg_tessellate::{Options, Tessellator};

/// The version of cadmpeg this build decodes with, for provenance.
pub const CADMPEG_VERSION: &str = "0.6.12";

/// Stack for the decoding thread. Generous on purpose: the cost is address
/// space, committed only as it is touched, and the benefit is that a deeply
/// nested but legitimate file does not overflow where the default 1–8 MB would.
const DECODE_STACK: usize = 64 * 1024 * 1024;

/// How many loss notes to copy into the provenance before summarising.
const LOSSES_RECORDED: usize = 25;

/// cadmpeg's codec ids that may answer for a format.
///
/// `.prt` is two unrelated formats — Siemens NX and PTC Creo — so either codec
/// is accepted for either variant and the bytes decide; a file is what its
/// contents say, whatever its extension guessed.
fn codec_ids(format: Format) -> &'static [&'static str] {
    match format {
        Format::Iges => &["iges"],
        Format::Sat => &["sat"],
        Format::FreeCad => &["fcstd"],
        Format::Rhino => &["rhino"],
        Format::SolidWorks => &["sldprt"],
        Format::Fusion360 => &["f3d"],
        Format::Inventor => &["inventor"],
        Format::NxPart | Format::CreoPart => &["nx", "creo"],
        Format::CatiaPart => &["catia"],
        Format::CreoView => &["pvz"],
        Format::UsdBinary => &["usd"],
        _ => &[],
    }
}

/// The engine's format for a cadmpeg codec id, for content-only detection.
pub fn format_for_codec(id: &str) -> Option<Format> {
    Some(match id {
        "iges" => Format::Iges,
        "sat" => Format::Sat,
        "fcstd" => Format::FreeCad,
        "rhino" => Format::Rhino,
        "sldprt" => Format::SolidWorks,
        "f3d" => Format::Fusion360,
        "inventor" => Format::Inventor,
        "nx" => Format::NxPart,
        "creo" => Format::CreoPart,
        "catia" => Format::CatiaPart,
        "pvz" => Format::CreoView,
        "usd" => Format::UsdBinary,
        // Read by the engine's own STEP reader, which keeps exact analytic
        // surfaces in its B-rep.
        "step" => Format::Step,
        _ => return None,
    })
}

/// Every format this module reads.
pub const FORMATS: &[Format] = &[
    Format::Sat,
    Format::FreeCad,
    Format::Rhino,
    Format::SolidWorks,
    Format::Fusion360,
    Format::Inventor,
    Format::NxPart,
    Format::CreoPart,
    Format::CatiaPart,
    Format::CreoView,
    Format::UsdBinary,
];

/// Identify a CAD file from its contents alone, when nothing else could.
///
/// The fallback for a file with no extension or a misleading one: cadmpeg's
/// detectors look inside containers (OLE compound files, ZIP archives) that a
/// signature check of the first kilobyte cannot see past.
pub fn sniff(bytes: &[u8]) -> Option<Format> {
    contained(|| {
        let catalog = InputCatalog::with_builtins();
        let arena = DecodeArena::new();
        let (ctx, _root) =
            DecodeContext::from_root_bytes(&[], &arena, &DecodePolicy::default()).ok()?;
        let prefix = View::over_retained(&bytes[..bytes.len().min(DETECTION_PREFIX_LEN)]);
        let candidates = catalog.candidates(&ctx, prefix).ok()?;
        candidates
            .first()
            .and_then(|(codec, _)| format_for_codec(codec.id().as_str()))
    })
    .ok()
    .flatten()
}

/// Reads one native CAD format through cadmpeg.
pub struct CadImporter {
    format: Format,
}

impl CadImporter {
    pub fn new(format: Format) -> Self {
        Self { format }
    }
}

impl Importer for CadImporter {
    fn format(&self) -> Format {
        self.format
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let format = self.format;
        contained(|| decode(format, bytes, context)).map_err(|panic| {
            IronError::parse(
                format.name(),
                Location::Unknown,
                format!(
                    "the {} decoder failed on this file ({panic}); this is a defect in \
                         the decoder, not necessarily in the file",
                    format.name()
                ),
            )
        })?
    }
}

/// Run `work` on a thread with a deep stack, turning a panic into an error.
fn contained<T: Send>(work: impl FnOnce() -> T + Send) -> std::result::Result<T, String> {
    std::thread::scope(|scope| {
        let handle = std::thread::Builder::new()
            .name("cad-decode".into())
            .stack_size(DECODE_STACK)
            .spawn_scoped(scope, move || {
                std::panic::catch_unwind(std::panic::AssertUnwindSafe(work))
            })
            .map_err(|e| format!("could not start the decoding thread: {e}"))?;
        match handle.join() {
            Ok(Ok(value)) => Ok(value),
            Ok(Err(payload)) | Err(payload) => Err(panic_message(payload.as_ref())),
        }
    })
}

fn panic_message(payload: &(dyn std::any::Any + Send)) -> String {
    payload
        .downcast_ref::<&str>()
        .map(|s| (*s).to_string())
        .or_else(|| payload.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "a panic with no message".to_string())
}

/// Choose a codec, decode, and translate.
fn decode(format: Format, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
    let refuse = |detail: String| IronError::parse(format.name(), Location::Unknown, detail);

    let catalog = InputCatalog::with_builtins();
    let arena = DecodeArena::new();
    let (ctx, _root) = DecodeContext::from_root_bytes(&[], &arena, &DecodePolicy::default())
        .map_err(|e| refuse(format!("could not prepare to decode: {e}")))?;
    let prefix = View::over_retained(&bytes[..bytes.len().min(DETECTION_PREFIX_LEN)]);
    let candidates = catalog
        .candidates(&ctx, prefix)
        .map_err(|e| refuse(format!("detection failed: {e}")))?;

    let wanted = codec_ids(format);
    // Content first: a codec for this format that recognises the bytes. If
    // none does, the extension may simply be wrong, so take whatever does
    // recognise them and say so — refusing a readable file because of its name
    // helps nobody.
    let chosen: Option<&dyn Codec> = candidates
        .iter()
        .find(|(codec, _)| wanted.contains(&codec.id().as_str()))
        .or_else(|| candidates.first())
        .map(|(codec, _)| *codec);
    let codec = match chosen {
        Some(codec) => codec,
        // Nothing claims the bytes. Try this format's own decoder anyway: a
        // detector can be conservative where the decoder is not, and the
        // decoder's own error says far more than "not recognised".
        None => catalog
            .descriptors()
            .find(|d| wanted.contains(&d.format_id().as_str()))
            .and_then(|d| d.codec())
            .ok_or_else(|| refuse(format!("this build has no {} decoder", format.name())))?,
    };
    let id = codec.id().as_str().to_string();

    let result = codec
        .decode(&mut std::io::Cursor::new(bytes), &DecodeOptions::default())
        .map_err(|e| refuse(format!("cadmpeg's {id} decoder refused the file: {e}")))?;

    let level = headline_level(&id).ok().flatten();
    let mut document = translate(result.ir(), context)?;
    record_report(&mut document, &id, level, result.report());
    if !wanted.contains(&id.as_str()) {
        document.record(
            "import_cad",
            format!(
                "the extension suggested {}, but the contents are {id}; read as {id}",
                format.name()
            ),
        );
    }

    if document.meshes.is_empty() {
        let depth = format!("{:?}", result.report().depth()).to_ascii_lowercase();
        // A decoder that reported an error has found something wrong with the
        // file itself; one that reported none simply did not get far enough.
        use cadmpeg_ir::report::Severity;
        let problem = result
            .report()
            .losses
            .iter()
            .find(|l| matches!(l.severity, Severity::Error | Severity::Blocking));
        let verdict = match problem {
            _ if id == "iges" && !has_iges_terminate(bytes) => {
                "The file has no Terminate section, so it is truncated".to_string()
            }
            Some(loss) => format!(
                "The decoder reported a problem with the file, so it may be damaged or \
                 truncated: {}",
                loss.message
            ),
            None => "The file is not necessarily damaged: decoding of this format is still \
                     partial"
                .to_string(),
        };
        return Err(refuse(format!(
            "cadmpeg opened this {id} file (decoded to {depth} depth; support level {}) but it \
             yielded no geometry this build can mesh{}. {verdict}",
            level.map_or_else(|| "unknown".to_string(), |l| format!("L{l}")),
            if result.report().geometry_transferred() {
                ""
            } else {
                ", and no exact geometry was transferred"
            }
        )));
    }
    Ok(document)
}

/// Whether an IGES file has its Terminate record: a line with `T` in column 73,
/// which every complete IGES file ends with.
fn has_iges_terminate(bytes: &[u8]) -> bool {
    bytes
        .split(|b| *b == b'\n')
        .any(|line| line.get(72) == Some(&b'T'))
}

/// The engine document for a decoded model.
fn translate(ir: &CadIr, context: &ImportContext) -> Result<Document<f64>> {
    let model = &ir.model;
    // cadmpeg's model space is canonical millimetres, whatever the file used,
    // so the unit is known and authoritative; `assume_frame` is not consulted.
    let mut document = Document::new(CoordinateFrame::CAD_MM);
    let base = context.object_name();

    // Which body each face belongs to: face -> shell -> region -> body.
    let mut shell_body = HashMap::new();
    for region in &model.regions {
        for shell in &region.shells {
            shell_body.insert(shell.clone(), region.body.clone());
        }
    }

    // Tessellate every face, gathered per body and welded at shared samples.
    let mut builders: HashMap<_, MeshBuilder> = HashMap::new();
    let mut tessellator = Tessellator::new(ir, Options::default());
    let (mut meshed, mut refused) = (0usize, 0usize);
    let mut first_refusal = None;
    let mut colours = Colours::default();
    for face in &model.faces {
        let Some(body) = shell_body.get(&face.shell) else {
            continue;
        };
        match tessellator.face(&face.id) {
            Ok(mesh) => {
                let builder = builders.entry(body.clone()).or_default();
                builder.current = face
                    .color
                    .map(|c| colours.index(&mut document, c, &format!("{base}-face-colour")));
                let corners: Vec<[f64; 3]> =
                    mesh.positions.iter().map(|p| [p.x, p.y, p.z]).collect();
                for t in &mesh.triangles {
                    builder.triangle(&corners, t[0], t[1], t[2]);
                }
                meshed += 1;
            }
            Err(refusal) => {
                refused += 1;
                first_refusal.get_or_insert_with(|| refusal.to_string());
            }
        }
    }

    // Display meshes, for bodies whose exact geometry produced nothing.
    let mut from_display = 0usize;
    let mut loose_display = MeshBuilder::default();
    for tessellation in &model.tessellations {
        let points: Vec<[f64; 3]> = tessellation
            .vertices()
            .iter()
            .map(|p| {
                let p = p.get();
                [p.x, p.y, p.z]
            })
            .collect();
        let target = match &tessellation.body {
            Some(body) if builders.get(body).is_some_and(|b| !b.is_empty()) => continue,
            Some(body) => builders.entry(body.clone()).or_default(),
            None if builders.values().any(|b| !b.is_empty()) => continue,
            None => &mut loose_display,
        };
        for t in tessellation.triangles() {
            target.triangle(&points, t[0] as usize, t[1] as usize, t[2] as usize);
        }
        from_display += 1;
    }

    // One mesh per body, in the body's own placement.
    let mut body_mesh = HashMap::new();
    let mut body_material = HashMap::new();
    let mut open_bodies = 0usize;
    for (index, body) in model.bodies.iter().enumerate() {
        let Some(builder) = builders.remove(&body.id) else {
            continue;
        };
        if builder.is_empty() {
            continue;
        }
        let name = body
            .name
            .clone()
            .unwrap_or_else(|| format!("{base}-{}", index + 1));
        let mut mesh = builder.finish(body.transform.map(|t| t.rows()));
        mesh.name = name.clone();
        mesh.validate()?;
        // An open body (trimmed surfaces with no shell, as IGES often carries)
        // has no inside, so nothing says which side faces the viewer: its
        // materials are two-sided, or a culling renderer drops half of it.
        let open = iron_geom::Adjacency::build(&mesh).boundary_edge_count() > 0;
        let face_materials: Vec<usize> = match mesh.attributes.get(names::MATERIAL) {
            Some(a) => match &a.data {
                AttributeData::Int(v) => {
                    v.iter().filter(|i| **i >= 0).map(|i| *i as usize).collect()
                }
                _ => Vec::new(),
            },
            None => Vec::new(),
        };
        body_mesh.insert(body.id.clone(), document.add_mesh(mesh));

        let body_index = match body.color {
            Some(color) => Some(colours.index(&mut document, color, &format!("{name}-colour"))),
            None if open => Some(colours.open_surface(&mut document, &base)),
            None => None,
        };
        if open {
            open_bodies += 1;
            for i in face_materials
                .into_iter()
                .chain(body_index.map(|i| i as usize))
            {
                if let Some(m) = document.materials.get_mut(i) {
                    m.double_sided = true;
                }
            }
        }
        if let Some(index) = body_index {
            body_material.insert(body.id.clone(), document.materials[index as usize].id);
        }
    }
    if !loose_display.is_empty() {
        let mut mesh = loose_display.finish(None);
        mesh.name = base.clone();
        mesh.validate()?;
        let id = document.add_mesh(mesh);
        let mut node = Node::new(base.clone());
        node.geometry.push(GeometryRef::Mesh(id));
        document.scene.add(node, None)?;
    }

    let placed = place_occurrences(ir, &mut document, &body_mesh, &body_material)?;

    // Bodies no occurrence placed sit at the root, as a part file's do.
    for body in &model.bodies {
        let Some(&id) = body_mesh.get(&body.id) else {
            continue;
        };
        if placed.contains_key(&body.id) {
            continue;
        }
        let mut node = Node::new(
            document
                .mesh(id)
                .map_or_else(String::new, |m| m.name.clone()),
        );
        node.geometry.push(GeometryRef::Mesh(id));
        node.material = body_material.get(&body.id).copied();
        document.scene.add(node, None)?;
    }

    document.record(
        "import_cad",
        format!(
            "{} bodies; {meshed} faces tessellated, {refused} refused{}; {from_display} display \
             tessellations used; {} occurrences placed; {open_bodies} open bodies drawn \
             two-sided",
            body_mesh.len(),
            first_refusal.map_or_else(String::new, |r| format!(" (first: {r})")),
            placed.values().sum::<usize>()
        ),
    );
    Ok(document)
}

/// Rebuild the assembly as scene nodes. Returns how often each body was placed.
///
/// Iterative rather than recursive, so a deep or malformed occurrence tree
/// costs passes, not stack; a cycle simply never becomes placeable and is
/// reported.
fn place_occurrences(
    ir: &CadIr,
    document: &mut Document<f64>,
    body_mesh: &HashMap<BodyId, EntityId>,
    body_material: &HashMap<BodyId, EntityId>,
) -> Result<HashMap<BodyId, usize>> {
    let model = &ir.model;
    let definitions: HashMap<_, _> = model
        .product_definitions
        .iter()
        .map(|d| (d.id.clone(), d))
        .collect();

    let mut placed: HashMap<BodyId, usize> = HashMap::new();
    let mut node_of = HashMap::new();
    let mut pending: Vec<_> = model.occurrences.iter().collect();
    pending.sort_by_key(|o| o.ordinal);

    loop {
        let before = pending.len();
        let mut waiting = Vec::new();
        for occurrence in pending {
            let parent = match &occurrence.parent {
                OccurrenceParent::Root {} => None,
                OccurrenceParent::Occurrence { occurrence: p } => match node_of.get(p) {
                    Some(&node) => Some(node),
                    None => {
                        waiting.push(occurrence);
                        continue;
                    }
                },
            };
            let definition = match &occurrence.prototype {
                PrototypeReference::Local { definition } => definitions.get(definition).copied(),
                _ => None,
            };
            let name = occurrence
                .name
                .clone()
                .or_else(|| {
                    definition.and_then(|d| d.label.clone().or_else(|| d.source_name.clone()))
                })
                .unwrap_or_else(|| "occurrence".to_string());

            let mut node = Node::new(name);
            node.transform = placement(
                occurrence.transform.rows(),
                occurrence.scale.map(|s| s.get()),
            );
            match &occurrence.prototype {
                PrototypeReference::External {
                    document: external,
                    object,
                } => {
                    node.metadata
                        .insert("external_reference".into(), format!("{external:?}"));
                    if let Some(object) = object {
                        node.metadata
                            .insert("external_object".into(), object.clone());
                    }
                }
                PrototypeReference::Unresolved {} => {
                    node.metadata
                        .insert("unresolved_reference".into(), "true".into());
                }
                PrototypeReference::Local { .. } => {}
            }
            if let Some(d) = definition
                && let Some(part) = &d.part_number
            {
                node.metadata.insert("part_number".into(), part.clone());
            }
            if occurrence.visible == Some(false) {
                node.metadata.insert("visible".into(), "false".into());
            }
            let index = document.scene.add(node, parent)?;
            node_of.insert(occurrence.id.clone(), index);

            // Each body of the definition as its own child, so that bodies
            // of different colours keep their own materials.
            for body in definition.map(|d| d.bodies.as_slice()).unwrap_or_default() {
                let Some(&mesh) = body_mesh.get(body) else {
                    continue;
                };
                let mut child = Node::new(
                    document
                        .mesh(mesh)
                        .map_or_else(String::new, |m| m.name.clone()),
                );
                child.geometry.push(GeometryRef::Mesh(mesh));
                child.material = body_material.get(body).copied();
                document.scene.add(child, Some(index))?;
                *placed.entry(body.clone()).or_default() += 1;
            }
        }
        if waiting.is_empty() {
            break;
        }
        if waiting.len() == before {
            // No progress: every remaining parent is missing or in a cycle.
            document.record(
                "import_cad",
                format!(
                    "{} occurrences were not placed: their containers are missing or form a cycle",
                    waiting.len()
                ),
            );
            break;
        }
        pending = waiting;
    }
    Ok(placed)
}

/// Records cadmpeg's own account of the decode.
fn record_report(document: &mut Document<f64>, id: &str, level: Option<u8>, report: &DecodeReport) {
    let level = level.map_or_else(|| "unscored".to_string(), |l| format!("L{l}"));
    document
        .metadata
        .insert("cad_format".into(), id.to_string());
    document
        .metadata
        .insert("cad_support_level".into(), level.clone());
    document.record(
        "import_cad",
        format!(
            "decoded as {id} by cadmpeg {CADMPEG_VERSION} (support level {level}); depth {:?}; \
             exact geometry transferred: {}; {} loss(es) reported",
            report.depth(),
            report.geometry_transferred(),
            report.losses.len()
        ),
    );
    for loss in report.losses.iter().take(LOSSES_RECORDED) {
        document.record(
            "import_cad_loss",
            format!("{:?}: {}", loss.severity, loss.message),
        );
    }
    if report.losses.len() > LOSSES_RECORDED {
        document.record(
            "import_cad_loss",
            format!(
                "... and {} more; `cadmpeg inspect` on the file lists them all",
                report.losses.len() - LOSSES_RECORDED
            ),
        );
    }
}

/// Accumulates triangles, welding vertices whose coordinates are identical.
///
/// Identical, not merely close: the tessellator samples a shared edge once and
/// hands both faces the same values, so exact equality joins what belongs
/// together and cannot join what does not. Tolerance welding is a modelling
/// decision and stays with `repair`.
#[derive(Default)]
struct MeshBuilder {
    positions: Vec<Vec3<f64>>,
    indices: Vec<u32>,
    lookup: HashMap<[u64; 3], u32>,
    /// The material index the next triangles take: their face's colour.
    current: Option<i64>,
    /// Each triangle's material index, `-1` for none.
    materials: Vec<i64>,
}

impl MeshBuilder {
    fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    /// Adds a triangle by index into `points`, skipping one that names a
    /// vertex that does not exist or that collapses to a line.
    fn triangle(&mut self, points: &[[f64; 3]], a: usize, b: usize, c: usize) {
        let (Some(pa), Some(pb), Some(pc)) = (points.get(a), points.get(b), points.get(c)) else {
            return;
        };
        let corners = [self.vertex(*pa), self.vertex(*pb), self.vertex(*pc)];
        if corners[0] == corners[1] || corners[1] == corners[2] || corners[0] == corners[2] {
            return;
        }
        self.indices.extend_from_slice(&corners);
        self.materials.push(self.current.unwrap_or(-1));
    }

    fn vertex(&mut self, p: [f64; 3]) -> u32 {
        // `+ 0.0` turns -0.0 into 0.0, so the two zeros weld.
        let key = p.map(|v| (v + 0.0).to_bits());
        if let Some(&index) = self.lookup.get(&key) {
            return index;
        }
        let index = self.positions.len() as u32;
        self.positions.push(Vec3::new(p[0], p[1], p[2]));
        self.lookup.insert(key, index);
        index
    }

    /// The finished mesh, with `rows` (a row-major affine matrix) applied.
    fn finish(mut self, rows: Option<[[f64; 4]; 4]>) -> Mesh<f64> {
        if let Some(m) = rows {
            for p in &mut self.positions {
                let [x, y, z] = p.c;
                *p = Vec3::new(
                    m[0][0] * x + m[0][1] * y + m[0][2] * z + m[0][3],
                    m[1][0] * x + m[1][1] * y + m[1][2] * z + m[1][3],
                    m[2][0] * x + m[2][1] * y + m[2][2] * z + m[2][3],
                );
            }
        }
        let mut mesh = Mesh::from_triangles(self.positions, self.indices);
        // Per-face colours, when any face had one, as STEP's B-reps carry them;
        // the rest of the mesh keeps its node's material.
        if self.materials.iter().any(|m| *m >= 0) && self.materials.len() == mesh.num_faces() {
            mesh.attributes.set(
                names::MATERIAL,
                Domain::Face,
                AttributeData::Int(self.materials),
            );
        }
        mesh
    }
}

/// The document materials made for CAD colours, one per distinct colour.
#[derive(Default)]
struct Colours {
    made: HashMap<[u32; 4], i64>,
    open: Option<i64>,
}

impl Colours {
    /// The index in the document's material table of the material for `color`,
    /// made (and named `name`) the first time the colour is seen.
    fn index(
        &mut self,
        document: &mut Document<f64>,
        color: cadmpeg_ir::topology::Color,
        name: &str,
    ) -> i64 {
        // `+ 0.0` turns -0.0 into 0.0, so the two zeros share a material.
        let rgba = [
            srgb_to_linear(color.r()) + 0.0,
            srgb_to_linear(color.g()) + 0.0,
            srgb_to_linear(color.b()) + 0.0,
            color.a() + 0.0,
        ];
        *self.made.entry(rgba.map(f32::to_bits)).or_insert_with(|| {
            let mut material = Material::named(name);
            material.base_color = rgba;
            document.add_material(material);
            document.materials.len() as i64 - 1
        })
    }

    /// The index of the neutral material given to uncoloured open bodies, made
    /// on first use: the engine's default colour, two-sided.
    fn open_surface(&mut self, document: &mut Document<f64>, base: &str) -> i64 {
        *self.open.get_or_insert_with(|| {
            let mut material = Material::named(format!("{base}-surface"));
            material.double_sided = true;
            document.add_material(material);
            document.materials.len() as i64 - 1
        })
    }
}

/// A row-major affine matrix, scaled per axis, as the engine's transform.
fn placement(rows: [[f64; 4]; 4], scale: [f64; 3]) -> Transform<f64> {
    let column = |j: usize| {
        let s = if j < 3 { scale[j] } else { 1.0 };
        Vec4::new(rows[0][j] * s, rows[1][j] * s, rows[2][j] * s, rows[3][j])
    };
    Transform::from_mat4(&Mat4 {
        c: [column(0), column(1), column(2), column(3)],
    })
}

/// sRGB-encoded colour component to linear, as `Material` stores colour.
fn srgb_to_linear(c: f32) -> f32 {
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Registry;
    use cadmpeg_ir::codec::write::EncodeInput;
    use cadmpeg_ir::codec::write::target::TargetRequest;
    use std::path::Path;

    /// cadmpeg's own 10 mm cube, written out by its encoder for `format`:
    /// a real file of that format, made without a CAD system.
    fn cube_as(format: &str) -> Vec<u8> {
        let ir = cadmpeg_ir::examples::unit_cube().expect("the example cube builds");
        let format = cadmpeg_registry::Format::from_name(format)
            .expect("registry loads")
            .expect("format is known");
        let mut bytes = Vec::new();
        cadmpeg_registry::build_encoder(format)
            .plan(EncodeInput::new(&ir, None), TargetRequest::Inherit)
            .expect("the cube encodes")
            .write_to(&mut bytes)
            .expect("the cube writes");
        bytes
    }

    fn read(bytes: &[u8], file_name: &str) -> (Document<f64>, Format) {
        let context = ImportContext::for_path(Path::new(file_name));
        let (document, detection) = Registry::with_builtins()
            .read(bytes, &context)
            .expect("the file reads");
        (document, detection.format)
    }

    fn assert_is_the_cube(document: &Document<f64>) {
        assert_eq!(document.frame, CoordinateFrame::CAD_MM);
        // cadmpeg's path gives a mesh; the engine's own IGES reader keeps the
        // exact B-rep, as the STEP reader does, and is tessellated here.
        let tessellated;
        let mesh = if document.breps.is_empty() {
            assert_eq!(document.meshes.len(), 1, "one body, one mesh");
            &document.meshes[0]
        } else {
            assert!(document.meshes.is_empty());
            assert_eq!(document.breps.len(), 1, "one body, one B-rep");
            tessellated =
                document.breps[0].tessellate(&iron_geom::TessellationOptions::default());
            &tessellated
        };
        // `volume` refuses an open mesh, so this also proves the faces were
        // welded into one closed surface rather than six loose patches.
        let volume = mesh.volume().expect("the cube is closed");
        assert!((volume - 1000.0).abs() < 1e-6, "volume {volume}");
        let b = mesh.bounds();
        for k in 0..3 {
            assert!(
                b.min.c[k].abs() < 1e-9 && (b.max.c[k] - 10.0).abs() < 1e-9,
                "{b:?}"
            );
        }
        assert!(document.scene.nodes.iter().any(|n| !n.geometry.is_empty()));
    }

    #[test]
    fn an_iges_solid_reads_as_a_closed_millimetre_mesh() {
        let bytes = cube_as("iges");
        let (document, format) = read(&bytes, "cube.igs");
        assert_eq!(format, Format::Iges);
        assert_is_the_cube(&document);
        assert_eq!(
            document.metadata.get("cad_format").map(String::as_str),
            Some("iges")
        );
    }

    #[test]
    fn a_face_colour_becomes_the_material_of_that_face_s_triangles() {
        use cadmpeg_ir::topology::Color;
        let mut ir = cadmpeg_ir::examples::unit_cube().expect("the example cube builds");
        let orange = Color::new(1.0, 0.5, 0.0, 1.0).unwrap();
        ir.model.faces[0].color = Some(orange);
        ir.model.faces[1].color = Some(orange);
        let document = translate(&ir, &ImportContext::default()).unwrap();
        // One material for the shared colour, linear, named for the faces.
        assert_eq!(document.materials.len(), 1);
        let m = &document.materials[0];
        assert!(
            (m.base_color[1] - 0.21404).abs() < 1e-4,
            "{:?}",
            m.base_color
        );
        let mesh = &document.meshes[0];
        let AttributeData::Int(v) = &mesh.attributes.get(names::MATERIAL).unwrap().data else {
            panic!("material is not an integer attribute");
        };
        assert_eq!(v.len(), mesh.num_faces());
        // Two of six square faces, two triangles each at least: a third of the
        // triangles or so are coloured and the rest are not.
        let coloured = v.iter().filter(|i| **i == 0).count();
        assert!(coloured > 0 && coloured < v.len(), "{v:?}");
        assert!(v.iter().all(|i| *i == 0 || *i == -1), "{v:?}");
    }

    #[test]
    fn an_uncoloured_cad_body_has_no_material_attribute() {
        let ir = cadmpeg_ir::examples::unit_cube().expect("the example cube builds");
        let document = translate(&ir, &ImportContext::default()).unwrap();
        assert!(document.meshes[0].attributes.get(names::MATERIAL).is_none());
        // A closed solid has an inside, so it gets no two-sided material either.
        assert!(document.materials.is_empty());
    }

    #[test]
    fn an_open_body_is_drawn_two_sided() {
        use cadmpeg_ir::topology::Color;
        // The cube with one face gone is an open sheet: its material, and the
        // neutral one an uncoloured open body is given, are two-sided.
        let mut ir = cadmpeg_ir::examples::unit_cube().expect("the example cube builds");
        ir.model.faces.remove(0);
        let document = translate(&ir, &ImportContext::default()).unwrap();
        assert_eq!(document.materials.len(), 1);
        assert!(document.materials[0].double_sided);

        ir.model.bodies[0].color = Color::new(0.0, 0.0, 1.0, 1.0);
        let document = translate(&ir, &ImportContext::default()).unwrap();
        assert_eq!(document.materials.len(), 1);
        assert!(document.materials[0].double_sided);
        assert_eq!(document.materials[0].base_color[2], 1.0);
    }

    #[test]
    fn iges_is_recognised_by_its_columns_without_an_extension() {
        let bytes = cube_as("iges");
        let detection = crate::detect(&bytes, None).unwrap();
        assert_eq!(detection.format, Format::Iges);
        assert_eq!(detection.confidence, crate::Confidence::Certain);
    }

    #[test]
    fn a_rhino_file_is_recognised_by_its_header() {
        // cadmpeg 0.6.12's Rhino encoder cannot yet write the example cube, so
        // the read path is exercised by the IGES tests and this checks routing.
        let head = b"3D Geometry File Format        7\0\0\0\0";
        let detection = crate::detect(head, Some(Path::new("part.bin"))).unwrap();
        assert_eq!(detection.format, Format::Rhino);
        assert_eq!(Format::candidates_for_extension("3dm"), &[Format::Rhino]);
    }

    #[test]
    fn a_wrong_extension_does_not_stop_a_readable_file() {
        // IGES bytes named .sldprt: detection's signature check wins first.
        let bytes = cube_as("iges");
        let (document, format) = read(&bytes, "cube.sldprt");
        assert_eq!(format, Format::Iges);
        assert_is_the_cube(&document);
        // And forced through the SolidWorks reader, cadmpeg's detection
        // routes it to the IGES decoder and the provenance says so.
        let document = CadImporter::new(Format::SolidWorks)
            .read(&bytes, &ImportContext::default())
            .unwrap();
        assert!(
            document
                .provenance
                .iter()
                .any(|r| r.detail.contains("the contents are iges")),
            "{:?}",
            document.provenance
        );
    }

    #[test]
    fn garbage_is_refused_with_an_error_for_every_format() {
        let junk: Vec<u8> = (0..4096u32)
            .map(|i| (i.wrapping_mul(2654435761) >> 13) as u8)
            .collect();
        for &format in FORMATS {
            let result = CadImporter::new(format).read(&junk, &ImportContext::default());
            assert!(result.is_err(), "{} accepted noise", format.name());
        }
        // Empty input too.
        for &format in FORMATS {
            assert!(
                CadImporter::new(format)
                    .read(&[], &ImportContext::default())
                    .is_err()
            );
        }
    }

    #[test]
    fn a_truncated_file_is_an_error_not_a_crash() {
        let bytes = cube_as("iges");
        for cut in [bytes.len() / 3, bytes.len() / 2, bytes.len() - 7] {
            let _ = CadImporter::new(Format::Iges).read(&bytes[..cut], &ImportContext::default());
        }
    }

    #[test]
    fn an_iges_file_cut_off_after_its_global_section_is_called_truncated() {
        // Start and Global sections only, as F3D's invalid_third_line.igs: the
        // decoder accepts it and finds nothing, and the reason is the file.
        let bytes = cube_as("iges");
        let text = String::from_utf8(bytes).unwrap();
        let head: String = text
            .lines()
            .filter(|l| matches!(l.as_bytes().get(72), Some(b'S' | b'G')))
            .map(|l| format!("{l}\n"))
            .collect();
        let error = CadImporter::new(Format::Iges)
            .read(head.as_bytes(), &ImportContext::default())
            .unwrap_err()
            .to_string();
        assert!(error.contains("truncated"), "{error}");
        assert!(has_iges_terminate(text.as_bytes()));
    }

    #[test]
    fn a_decoder_panic_is_contained() {
        let result = contained(|| -> u32 { panic!("decoder bug") });
        assert_eq!(result.unwrap_err(), "decoder bug");
    }

    #[test]
    fn every_cadmpeg_input_format_is_covered() {
        let catalog = InputCatalog::with_builtins();
        for descriptor in catalog.descriptors() {
            let id = descriptor.format_id();
            // cadmpeg's own neutral serialisation, not a CAD system's format.
            if id.as_str() == "cadir" {
                continue;
            }
            let format = format_for_codec(id.as_str())
                .unwrap_or_else(|| panic!("cadmpeg reads `{id}` but nothing maps it"));
            for ext in descriptor.extensions() {
                // `.usda` stays with the engine's own text USD reader.
                let expected = if *ext == "usda" { Format::Usda } else { format };
                assert!(
                    Format::candidates_for_extension(ext).contains(&expected),
                    "`.{ext}` does not lead to {}",
                    format.name()
                );
            }
        }
    }

    #[test]
    fn the_module_and_the_format_list_agree_on_what_is_native_cad() {
        for format in Format::ALL {
            assert_eq!(
                FORMATS.contains(format),
                format.is_native_cad(),
                "{}",
                format.name()
            );
        }
    }

    #[test]
    fn prt_is_offered_to_both_nx_and_creo() {
        let c = Format::candidates_for_extension("PRT");
        assert!(c.contains(&Format::NxPart) && c.contains(&Format::CreoPart));
        assert_eq!(codec_ids(Format::NxPart), codec_ids(Format::CreoPart));
    }
}
