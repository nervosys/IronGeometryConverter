//! The document of a package: the product tree as scene nodes, the geometry
//! of each member, and its materials.
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `decode.rs` (the order of work: open the
//! package, read the structure member, then each geometry member once, in the
//! order the definitions name them) and `model.rs` (definitions, the
//! expansion of the definition graph into occurrences, placements, and the
//! display geometry and appearances of a member). The code was modified:
//!
//! - an occurrence is a scene node whose `Transform` is its placement
//!   (translation in millimetres, rotation and scale from the basis; a basis
//!   that is not a uniformly scaled right-handed rotation is decomposed into
//!   the nearest translation, rotation and scale, which drops a shear);
//! - a geometry member is read once and shared by the nodes of every
//!   occurrence of the definitions that name it;
//! - a member's exact B-rep is its geometry when it has a face, and its
//!   display tessellation otherwise, as `iron-formats`' `cad.rs` presents what
//!   cadmpeg decodes. The display meshes of a member are merged into one mesh;
//!   when their appearances differ, each triangle carries its appearance in
//!   the `names::MATERIAL` attribute (a document material index, -1 for none),
//!   and otherwise the node carries it;
//! - appearances are materials: the base colour with its opacity, taken as
//!   sRGB and stored linear, and the emissive colour. A member read as an
//!   exact B-rep takes a colour only when all its meshes share one
//!   appearance, because the patch-to-face binding is an open item;
//! - what was not read is counted in the document's provenance.

use super::brep;
use super::cursor::{Budget, Res, bad};
use super::ol::{self, AppearanceTable, Container, MemberGeometry, Mesh, PackageResidue};
use super::package::Package;
use super::pvs::{self, ChildOccurrence, Definition, Placement, Structure};
use crate::common::srgb_to_linear;
use iron_core::{CoordinateFrame, EntityId, Mat4, Transform, Vec3};
use iron_geom::attribute::{AttributeData, Domain, names};
use iron_geom::{Document, GeometryRef, Material, Mesh as DocMesh, Node};
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// Millimetres per metre (spec 8.21).
const MILLIMETRES_PER_METRE: f64 = 1000.0;
/// Relative tolerance on the perpendicularity and the common length of the
/// three placement basis vectors (spec 3.10).
const EPS_BASIS_SIMILARITY: f64 = 1e-5;
/// Most notes copied into the provenance of one kind before summarising.
const NOTES_RECORDED: usize = 40;

/// The geometry of one member, as the nodes that use it attach it.
struct MemberOut {
    geometry: Vec<GeometryRef>,
    material: Option<EntityId>,
}

/// Counts of what the document holds, for the provenance.
#[derive(Default)]
struct Totals {
    members: usize,
    brep_faces: usize,
    meshes: usize,
    triangles: usize,
    exact_without_faces: usize,
}

/// One occurrence awaiting expansion.
struct Pending {
    node: usize,
    definition: usize,
    depth: usize,
    /// Definitions on the path from the root to this occurrence.
    path: Vec<usize>,
}

/// Reads the package in `bytes` into a document.
pub(super) fn read(bytes: &[u8], name: &str, budget: &Budget) -> Res<Document<f64>> {
    let package = Package::open(bytes, budget)?;
    let structure_bytes = package.member(package.structure_name(), budget)?;
    let declared = pvs::declared(&structure_bytes);
    let structure = pvs::read(budget, &structure_bytes).map_err(|fault| {
        if fault.is_limit() {
            fault
        } else {
            bad(format!(
                "the .pvs structure member {} did not decode ({fault}); the package carries no \
                 product structure, so none of its geometry members could be placed",
                package.structure_name()
            ))
        }
    })?;
    drop(structure_bytes);

    let base = if name.is_empty() { "pvz" } else { name };
    let mut doc = Document::new(CoordinateFrame::CAD_MM);
    doc.metadata.insert("cad_format".into(), "pvz".into());
    doc.metadata.insert(
        "pvz_structure_member".into(),
        package.structure_name().to_owned(),
    );
    match declared {
        Some(declared) => {
            doc.metadata
                .insert("pvz_structure_version".into(), declared.text().to_owned());
        }
        None => {
            doc.metadata
                .insert("pvz_structure_version".into(), "unknown".into());
        }
    }

    let mut notes: Vec<String> = structure.residue.notes();
    if declared.is_none() {
        notes.push(
            "the .pvs structure member declares no known signature or XML version; the package \
             was read without a declared structure grammar"
                .to_owned(),
        );
    }
    let (members, totals) = geometry_members(&package, &structure, &mut doc, &mut notes, budget)?;
    let expansion = expand(&structure, &members, &mut doc, &mut notes, budget)?;

    let unreferenced: Vec<&str> = package
        .geometry_names()
        .iter()
        .map(String::as_str)
        .filter(|member| {
            !structure
                .definitions
                .iter()
                .any(|definition| definition.geometry.as_deref() == Some(*member))
        })
        .collect();
    if !unreferenced.is_empty() {
        notes.push(format!(
            "{} .ol members are named by no definition and were not decoded: {}",
            unreferenced.len(),
            quoted(&unreferenced)
        ));
    }
    if totals.exact_without_faces > 0 {
        notes.push(format!(
            "{} exact-geometry streams held no bounded face",
            totals.exact_without_faces
        ));
    }

    doc.record(
        "import_pvz",
        format!(
            "read by iron-cad (a port of cadmpeg 0.6.12's Creo View reader) from {base}; \
             structure version {}; {} definitions, {} occurrences as nodes; {} geometry members \
             read ({} exact B-rep faces, {} display meshes with {} triangles)",
            doc.metadata
                .get("pvz_structure_version")
                .map_or("unknown", String::as_str),
            structure.definitions.len(),
            expansion,
            totals.members,
            totals.brep_faces,
            totals.meshes,
            totals.triangles,
        ),
    );
    if !notes.is_empty() {
        let shown = notes.len().min(NOTES_RECORDED);
        let mut list = notes[..shown].join("; ");
        if notes.len() > shown {
            list.push_str(&format!("; and {} more", notes.len() - shown));
        }
        doc.record("import_pvz_unread", format!("not read: {list}"));
    }
    Ok(doc)
}

fn quoted(names: &[&str]) -> String {
    names
        .iter()
        .map(|name| format!("{name:?}"))
        .collect::<Vec<_>>()
        .join(", ")
}

// ---------------------------------------------------------------------------
// Geometry members
// ---------------------------------------------------------------------------

/// Reads each geometry member a definition names once, in the order the
/// definitions name them, and adds its geometry to the document.
fn geometry_members(
    package: &Package<'_>,
    structure: &Structure,
    doc: &mut Document<f64>,
    notes: &mut Vec<String>,
    budget: &Budget,
) -> Res<(BTreeMap<String, MemberOut>, Totals)> {
    let mut order: Vec<&str> = Vec::new();
    let mut seen = BTreeSet::new();
    for definition in &structure.definitions {
        if let Some(member) = definition.geometry.as_deref()
            && seen.insert(member)
        {
            order.push(member);
        }
    }
    let mut out = BTreeMap::new();
    let mut totals = Totals::default();
    let mut residue = PackageResidue::default();
    let mut missing = Vec::new();
    let mut colours = Colours::default();
    for member in order {
        if !package.contains(member) {
            missing.push(member);
            continue;
        }
        let bytes = match package.member(member, budget) {
            Ok(bytes) => bytes,
            Err(fault) if fault.is_limit() => return Err(fault),
            Err(fault) => {
                notes.push(format!("geometry member {member:?} did not open: {fault}"));
                continue;
            }
        };
        let decoded = Container::open(budget, &bytes).and_then(|container| {
            let geometry = ol::decode(budget, &container)?;
            Ok((container, geometry))
        });
        let (container, geometry) = match decoded {
            Ok(pair) => pair,
            Err(fault) if fault.is_limit() => return Err(fault),
            Err(fault) => {
                notes.push(format!(
                    "geometry member {member:?} did not decode: {fault}"
                ));
                continue;
            }
        };
        residue.absorb(member, &geometry.residue);
        let exact = if container.has_exact() {
            exact_geometry(budget, member, &container, notes)?
        } else {
            None
        };
        let made = member_geometry(
            member,
            geometry,
            exact,
            doc,
            &mut colours,
            &mut totals,
            notes,
            budget,
        )?;
        if let Some(made) = made {
            totals.members += 1;
            out.insert(member.to_owned(), made);
        }
    }
    notes.extend(residue.notes());
    if !missing.is_empty() {
        notes.push(format!(
            "geometry elements name {} members that the package does not hold: {}",
            missing.len(),
            quoted(&missing)
        ));
    }
    Ok((out, totals))
}

/// The B-rep of the exact-geometry stream of `member`. A stream that does not
/// decode leaves the member its tessellation.
fn exact_geometry(
    budget: &Budget,
    member: &str,
    container: &Container<'_>,
    notes: &mut Vec<String>,
) -> Res<Option<iron_geom::Brep<f64>>> {
    let exact = match ol::exact_stream(budget, container) {
        Ok(Some(exact)) => exact,
        Ok(None) => return Ok(None),
        Err(fault) if fault.is_limit() => return Err(fault),
        Err(fault) => {
            notes.push(format!(
                "geometry member {member:?}: the exact-geometry stream was not expanded \
                 ({fault}); the member keeps its tessellation"
            ));
            return Ok(None);
        }
    };
    let stream_id = exact.stream_id;
    let result = brep::parse(budget, stream_id, &exact.payload)
        .and_then(|model| brep::emit(budget, &model, member));
    drop(exact);
    match result {
        Ok(emitted) => {
            for note in emitted.notes {
                notes.push(format!("geometry member {member:?}: {note}"));
            }
            Ok(Some(emitted.brep))
        }
        Err(fault) if fault.is_limit() => Err(fault),
        Err(fault) => {
            notes.push(format!(
                "geometry member {member:?}: exact-geometry stream {stream_id:#010x} did not \
                 decode into B-rep ({fault}); the member keeps its tessellation"
            ));
            Ok(None)
        }
    }
}

/// Materials made so far, so that equal appearances share one.
#[derive(Default)]
struct Colours {
    made: HashMap<(String, [u32; 7]), u32>,
}

/// Adds the geometry of one member to the document.
#[allow(clippy::too_many_arguments)]
fn member_geometry(
    member: &str,
    geometry: MemberGeometry,
    exact: Option<iron_geom::Brep<f64>>,
    doc: &mut Document<f64>,
    colours: &mut Colours,
    totals: &mut Totals,
    notes: &mut Vec<String>,
    budget: &Budget,
) -> Res<Option<MemberOut>> {
    let MemberGeometry {
        appearances,
        meshes,
        ..
    } = geometry;
    let accepted = accept_meshes(&meshes, notes, member);
    if let Some(mut brep) = exact {
        if brep.faces.is_empty() {
            totals.exact_without_faces += 1;
        } else {
            totals.brep_faces += brep.faces.len();
            let open = brep.solids.is_empty() || brep.shells.iter().any(|shell| !shell.closed);
            brep.name = member.to_owned();
            // One appearance over all the meshes colours the whole B-rep.
            let used: BTreeSet<Option<u32>> =
                accepted.iter().map(|(mesh, _)| mesh.appearance).collect();
            let mut material = None;
            if used.len() == 1
                && let Some(Some(base)) = used.iter().next().copied()
            {
                material = appearance_material(member, base, &appearances, doc, colours, open);
            } else if used.len() > 1 {
                notes.push(format!(
                    "geometry member {member:?}: its meshes use {} appearances, and the patch \
                     binding to the faces of the exact B-rep is an open item; the B-rep has no \
                     colour",
                    used.len()
                ));
            }
            if open && material.is_none() {
                let mut surface = Material::named(format!("{member}-surface"));
                surface.double_sided = true;
                doc.add_material(surface);
                material = doc.materials.last().map(|m| m.id);
            }
            let id = doc.add_brep(brep);
            return Ok(Some(MemberOut {
                geometry: vec![GeometryRef::Brep(id)],
                material,
            }));
        }
    }
    if accepted.is_empty() {
        return Ok(None);
    }
    Ok(Some(display_mesh(
        member,
        &accepted,
        &appearances,
        doc,
        colours,
        totals,
        notes,
        budget,
    )?))
}

/// Meshes with their positions in millimetres.
type Accepted<'m> = Vec<(&'m Mesh, Vec<Vec3<f64>>)>;

/// The meshes that have triangles and finite coordinates, with their
/// positions in millimetres.
fn accept_meshes<'m>(meshes: &'m [Mesh], notes: &mut Vec<String>, member: &str) -> Accepted<'m> {
    let mut accepted = Vec::new();
    let mut untriangulated = 0_usize;
    let mut rejected = Vec::new();
    for (index, mesh) in meshes.iter().enumerate() {
        if mesh.triangles.is_empty() {
            untriangulated += mesh.positions.len();
            continue;
        }
        let positions: Vec<Vec3<f64>> = mesh
            .positions
            .iter()
            .map(|p| {
                Vec3::new(
                    f64::from(p[0]) * MILLIMETRES_PER_METRE,
                    f64::from(p[1]) * MILLIMETRES_PER_METRE,
                    f64::from(p[2]) * MILLIMETRES_PER_METRE,
                )
            })
            .collect();
        if positions.iter().any(|p| !p.c.iter().all(|c| c.is_finite())) {
            rejected.push(format!("mesh {index}: a vertex position is not finite"));
            continue;
        }
        let count = positions.len();
        if mesh.triangles.iter().any(|t| {
            t.iter()
                .any(|i| usize::try_from(*i).map_or(true, |i| i >= count))
        }) {
            rejected.push(format!(
                "mesh {index}: a triangle indexes past the vertices"
            ));
            continue;
        }
        accepted.push((mesh, positions));
    }
    if untriangulated > 0 {
        notes.push(format!(
            "geometry member {member:?}: {untriangulated} vertices that no triangle primitive \
             indexes were not transferred; line primitives of the surface stream index them"
        ));
    }
    if !rejected.is_empty() {
        notes.push(format!(
            "geometry member {member:?}: {}",
            rejected.join("; ")
        ));
    }
    accepted
}

/// The merged display mesh of a member.
#[allow(clippy::too_many_arguments)]
fn display_mesh(
    member: &str,
    accepted: &[(&Mesh, Vec<Vec3<f64>>)],
    appearances: &AppearanceTable,
    doc: &mut Document<f64>,
    colours: &mut Colours,
    totals: &mut Totals,
    notes: &mut Vec<String>,
    budget: &Budget,
) -> Res<MemberOut> {
    let distinct: BTreeSet<Option<u32>> =
        accepted.iter().map(|(mesh, _)| mesh.appearance).collect();
    // A member whose meshes share one appearance (or have none) colours its node.
    let per_face = distinct.len() > 1;
    let vertices: usize = accepted.iter().map(|(_, positions)| positions.len()).sum();
    let triangles: usize = accepted.iter().map(|(mesh, _)| mesh.triangles.len()).sum();
    budget.charge(vertices, 24, "display mesh vertices")?;
    budget.charge(triangles, 12, "display mesh triangles")?;
    let with_normals = accepted.iter().all(|(mesh, _)| {
        mesh.normals
            .as_ref()
            .is_some_and(|n| n.len() == mesh.positions.len())
    });
    let mut positions: Vec<Vec3<f64>> = Vec::with_capacity(vertices);
    let mut indices: Vec<u32> = Vec::with_capacity(triangles * 3);
    let mut normals: Vec<Vec3<f64>> = Vec::new();
    let mut face_material: Vec<i64> = Vec::new();
    let mut slots: BTreeMap<Option<u32>, i64> = BTreeMap::new();
    let mut last_material = None;
    for (mesh, points) in accepted {
        let base = u32::try_from(positions.len()).unwrap_or(u32::MAX);
        positions.extend_from_slice(points);
        if with_normals && let Some(source) = &mesh.normals {
            normals.extend(
                source
                    .iter()
                    .map(|n| Vec3::new(f64::from(n[0]), f64::from(n[1]), f64::from(n[2]))),
            );
        }
        for triangle in &mesh.triangles {
            indices.extend(triangle.iter().map(|i| i.saturating_add(base)));
        }
        let slot = *slots.entry(mesh.appearance).or_insert_with(|| {
            match mesh
                .appearance
                .and_then(|base| appearance_material(member, base, appearances, doc, colours, true))
            {
                Some(id) => {
                    last_material = Some(id);
                    doc.materials
                        .iter()
                        .position(|m| m.id == id)
                        .map_or(-1, |index| index as i64)
                }
                None => -1,
            }
        });
        if per_face {
            face_material.extend(std::iter::repeat_n(slot, mesh.triangles.len()));
        }
    }
    let mut merged = DocMesh::from_triangles(positions, indices).with_name(member);
    if with_normals && normals.len() == merged.positions.len() {
        merged
            .attributes
            .set(names::NORMAL, Domain::Vertex, AttributeData::Vec3(normals));
    } else if !with_normals && accepted.iter().any(|(mesh, _)| mesh.normals.is_some()) {
        notes.push(format!(
            "geometry member {member:?}: only some of its meshes carry normals, so none were \
             transferred"
        ));
    }
    let mut node_material = None;
    if per_face {
        merged.attributes.set(
            names::MATERIAL,
            Domain::Face,
            AttributeData::Int(face_material),
        );
    } else {
        node_material = last_material;
    }
    totals.meshes += accepted.len();
    totals.triangles += triangles;
    let id = doc.add_mesh(merged);
    Ok(MemberOut {
        geometry: vec![GeometryRef::Mesh(id)],
        material: node_material,
    })
}

/// The document material of appearance `base` of a member, made once. `None`
/// when the appearance is undefined or its values lie outside their range.
/// A display mesh and an open B-rep have no inside, so their materials are
/// two-sided.
fn appearance_material(
    member: &str,
    base: u32,
    appearances: &AppearanceTable,
    doc: &mut Document<f64>,
    colours: &mut Colours,
    two_sided: bool,
) -> Option<EntityId> {
    let defined = appearances.defined.get(&base)?;
    let values = &defined.values;
    let channels = [
        values.base[0],
        values.base[1],
        values.base[2],
        values.opacity,
        values.emissive[0],
        values.emissive[1],
        values.emissive[2],
    ];
    if !channels.iter().all(|c| (0.0..=1.0).contains(c)) {
        return None;
    }
    let key = (defined.name.clone(), channels.map(|c| c.to_bits()));
    let index = match colours.made.get(&key) {
        Some(index) => *index,
        None => {
            let name = if defined.name.is_empty() {
                format!("{member}-appearance{base}")
            } else {
                defined.name.clone()
            };
            let mut material = Material::named(name);
            material.base_color = [
                srgb_to_linear(values.base[0]),
                srgb_to_linear(values.base[1]),
                srgb_to_linear(values.base[2]),
                values.opacity,
            ];
            material.emissive = values.emissive.map(srgb_to_linear);
            material.double_sided = two_sided;
            if values.opacity < 1.0 {
                material
                    .extras
                    .insert("alpha_mode".to_owned(), "BLEND".to_owned());
            }
            doc.add_material(material);
            let index = u32::try_from(doc.materials.len() - 1).ok()?;
            colours.made.insert(key, index);
            index
        }
    };
    let material = doc.materials.get_mut(index as usize)?;
    if two_sided {
        material.double_sided = true;
    }
    Some(material.id)
}

// ---------------------------------------------------------------------------
// The occurrence tree
// ---------------------------------------------------------------------------

/// Expands the definition graph from its roots into scene nodes (spec 3.11).
/// Returns the number of nodes.
fn expand(
    structure: &Structure,
    members: &BTreeMap<String, MemberOut>,
    doc: &mut Document<f64>,
    notes: &mut Vec<String>,
    budget: &Budget,
) -> Res<usize> {
    let definitions = &structure.definitions;
    let targeted: BTreeSet<usize> = definitions
        .iter()
        .flat_map(|definition| definition.occurrences.iter().map(|child| child.definition))
        .collect();
    let roots: Vec<usize> = (0..definitions.len())
        .filter(|index| !targeted.contains(index))
        .collect();
    if roots.len() != 1 && !definitions.is_empty() {
        notes.push(format!(
            "the structure has {} root definitions, not one; each root is placed as its own \
             root node",
            roots.len()
        ));
    }
    let max_nodes = budget.limits.occurrences;
    let max_depth = budget.limits.tree_depth;
    let (mut cycles, mut past_depth, mut not_similar, mut invalid) =
        (0_usize, 0_usize, 0_usize, 0_usize);
    let mut stopped = false;
    let mut stack: Vec<Pending> = Vec::new();
    for root in roots.iter().copied() {
        if doc.scene.nodes.len() >= max_nodes {
            stopped = true;
            break;
        }
        let node = add_node(
            doc,
            None,
            &definitions[root],
            None,
            members,
            budget,
            Transform::identity(),
        )?;
        stack.push(Pending {
            node,
            definition: root,
            depth: 1,
            path: vec![root],
        });
    }
    // Depth first, children in stored order.
    stack.reverse();
    'expand: while let Some(parent) = stack.pop() {
        let Some(definition) = definitions.get(parent.definition) else {
            continue;
        };
        if parent.depth >= max_depth {
            past_depth += definition.occurrences.len();
            continue;
        }
        let mut children = Vec::new();
        for child in &definition.occurrences {
            if doc.scene.nodes.len() + cycles >= max_nodes {
                stopped = true;
                break 'expand;
            }
            if parent.path.contains(&child.definition) {
                cycles += 1;
                continue;
            }
            let Some(target) = definitions.get(child.definition) else {
                continue;
            };
            let (transform, kind) = placement(&child.placement);
            match kind {
                PlacementKind::Similarity => {}
                PlacementKind::Affine => not_similar += 1,
                PlacementKind::Invalid => invalid += 1,
            }
            let node = add_node(
                doc,
                Some(parent.node),
                target,
                Some(child),
                members,
                budget,
                transform,
            )?;
            let mut path = parent.path.clone();
            path.push(child.definition);
            children.push(Pending {
                node,
                definition: child.definition,
                depth: parent.depth + 1,
                path,
            });
        }
        stack.extend(children.into_iter().rev());
    }
    if cycles > 0 {
        notes.push(format!(
            "{cycles} child occurrences close a definition cycle and were not expanded"
        ));
    }
    let mut truncation = Vec::new();
    if stopped {
        truncation.push(format!(
            "expansion stopped at the limit of {max_nodes} occurrences and cycle-closing child \
             occurrences"
        ));
    }
    if past_depth > 0 {
        truncation.push(format!(
            "{past_depth} child occurrences lie past the depth limit of {max_depth} \
             definitions and were not expanded"
        ));
    }
    if !truncation.is_empty() {
        notes.push(truncation.join("; "));
    }
    if not_similar > 0 {
        notes.push(format!(
            "{not_similar} placements have a basis that is not a uniformly scaled right-handed \
             rotation; each was decomposed into translation, rotation and scale, which drops \
             any shear"
        ));
    }
    if invalid > 0 {
        notes.push(format!(
            "{invalid} placements hold non-finite values; each occurrence was placed at the \
             identity"
        ));
    }
    Ok(doc.scene.nodes.len())
}

/// Adds the node of one occurrence of `definition`.
fn add_node(
    doc: &mut Document<f64>,
    parent: Option<usize>,
    definition: &Definition,
    child: Option<&ChildOccurrence>,
    members: &BTreeMap<String, MemberOut>,
    budget: &Budget,
    transform: Transform<f64>,
) -> Res<usize> {
    let feature = child.map(|child| &*child.feature_id).unwrap_or("");
    let name = if !definition.name.is_empty() {
        definition.name.to_string()
    } else if !feature.is_empty() {
        feature.to_owned()
    } else {
        "part".to_owned()
    };
    let mut node = Node::new(name);
    node.transform = transform;
    if !feature.is_empty() {
        node.metadata
            .insert("pvz_feature_id".into(), feature.to_owned());
    }
    for property in &definition.properties {
        let key = if property.stream.is_empty() {
            property.name.to_string()
        } else {
            format!("{}/{}", property.stream, property.name)
        };
        if key.trim().is_empty() {
            continue;
        }
        budget.charge(1, key.len() + property.value.len() + 64, "node properties")?;
        node.metadata
            .entry(format!("pvz_property:{key}"))
            .or_insert_with(|| property.value.to_string());
    }
    if let Some(made) = definition
        .geometry
        .as_deref()
        .and_then(|member| members.get(member))
    {
        node.geometry = made.geometry.clone();
        node.material = made.material;
    }
    budget.charge(1, std::mem::size_of::<Node<f64>>(), "scene nodes")?;
    doc.scene
        .add(node, parent)
        .map_err(|e| bad(format!("the scene refused a node: {e}")))
}

/// How a placement maps to a transform.
enum PlacementKind {
    /// A uniformly scaled right-handed rotation.
    Similarity,
    /// Any other finite basis.
    Affine,
    /// A non-finite value; the identity was used.
    Invalid,
}

/// Maps a placement to a node transform in millimetres (spec 3.10).
fn placement(placement: &Placement) -> (Transform<f64>, PlacementKind) {
    let [tx, ty, tz] = placement
        .translation
        .unwrap_or_default()
        .map(|value| value * MILLIMETRES_PER_METRE);
    let basis = placement
        .basis
        .unwrap_or([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
    if !(tx.is_finite() && ty.is_finite() && tz.is_finite() && basis.iter().all(|v| v.is_finite()))
    {
        return (Transform::identity(), PlacementKind::Invalid);
    }
    let [xx, xy, xz, yx, yy, yz, zx, zy, zz] = basis;
    // Columns are the child axes in parent coordinates.
    let columns = [
        xx, xy, xz, 0.0, yx, yy, yz, 0.0, zx, zy, zz, 0.0, tx, ty, tz, 1.0,
    ];
    let kind = if uniform_scale([[xx, xy, xz], [yx, yy, yz], [zx, zy, zz]]).is_some() {
        PlacementKind::Similarity
    } else {
        PlacementKind::Affine
    };
    let transform = Transform::from_mat4(&Mat4::from_column_major(columns));
    let finite = transform.translation.c.iter().all(|v| v.is_finite())
        && transform.scale.c.iter().all(|v| v.is_finite())
        && [
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        ]
        .iter()
        .all(|v| v.is_finite());
    if finite {
        (transform, kind)
    } else {
        (Transform::identity(), PlacementKind::Invalid)
    }
}

/// The common length of three mutually perpendicular, right-handed axes, or
/// `None` when the axes are not a uniformly scaled rotation.
fn uniform_scale(axes: [[f64; 3]; 3]) -> Option<f64> {
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let [x, y, z] = axes;
    let lengths = [dot(x, x).sqrt(), dot(y, y).sqrt(), dot(z, z).sqrt()];
    let scale = (lengths[0] + lengths[1] + lengths[2]) / 3.0;
    if !scale.is_finite() || scale <= 0.0 {
        return None;
    }
    let square = scale * scale;
    let equal = lengths
        .iter()
        .all(|length| (length - scale).abs() <= EPS_BASIS_SIMILARITY * scale);
    let perpendicular = [dot(x, y), dot(y, z), dot(z, x)]
        .iter()
        .all(|product| product.abs() <= EPS_BASIS_SIMILARITY * square);
    let cross = [
        x[1] * y[2] - x[2] * y[1],
        x[2] * y[0] - x[0] * y[2],
        x[0] * y[1] - x[1] * y[0],
    ];
    let right_handed = dot(cross, z) > 0.0;
    (equal && perpendicular && right_handed).then_some(scale)
}
