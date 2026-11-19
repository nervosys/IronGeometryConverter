//! The document of a layer: stage metadata, the prim hierarchy as scene
//! nodes, meshes and materials.
//!
//! Follows cadmpeg-codec-usd 0.6.12 `model.rs` (`metrics`, `build` and
//! `prim`: the walk from the root prims down, placements, visibility and
//! purpose) and `decode.rs`, and mirrors `iron-formats`' `usda.rs` for what
//! the document holds. The code was modified: cadmpeg writes occurrences of
//! its own B-rep model in millimetres; this writes scene nodes with
//! `iron_geom` transforms, one mesh per `Mesh` prim, in the units and up axis
//! the stage declares.
//!
//! - `upAxis` and `metersPerUnit` set the frame exactly as `usda.rs` does: a
//!   `Z` stage is `ISAAC_SIM`, any other `GLTF`, with the unit `metersPerUnit`
//!   names. A `metersPerUnit` that names no known unit scales the points and
//!   the translations into metres, and the provenance says so.
//! - A prim with no `visibility` of `invisible` and no `guide` or `proxy`
//!   purpose is visible; those that are not are kept as hidden nodes.
//! - Prims of types the reader has no use for (lights, cameras, skeletons,
//!   intrinsic shapes) are skipped with their children and counted.
//! - A mesh reached by several prims with the same sites (instances) is one
//!   mesh shared by several nodes.

use super::cursor::Budget;
use super::material::Materials;
use super::mesh::{self, BINDINGS, MeshNotes};
use super::sections::Layer;
use super::stage::Stage;
use super::xform::{Affine, IDENTITY, compose, invert, local_transform};
use iron_core::{
    CoordinateFrame, EntityId, IronError, LengthUnit, Location, Mat4, Result, Transform,
};
use iron_geom::{Document, GeometryRef, Node};
use std::collections::HashMap;

/// The deepest prim nesting read.
const MAX_DEPTH: usize = 4096;
/// The most prims visited: arcs can make a file name far more prims than it
/// has specs.
const MAX_PRIMS: usize = 1 << 20;

/// Where a prim stands: what it inherits from its parents.
struct Frame {
    paths: Vec<usize>,
    parent: Option<usize>,
    world: Affine,
    depth: usize,
    binding: Option<usize>,
    hidden: bool,
    purpose: Option<String>,
}

/// The known unit whose metre value matches, if any.
fn unit_from_metres(metres: f64) -> Option<LengthUnit> {
    [
        LengthUnit::Metre,
        LengthUnit::Centimetre,
        LengthUnit::Millimetre,
        LengthUnit::Kilometre,
        LengthUnit::Inch,
        LengthUnit::Foot,
    ]
    .into_iter()
    .find(|c| (c.to_metres() - metres).abs() <= 1e-9 * c.to_metres())
}

/// An affine map as a matrix, its translation scaled by `scale`.
fn to_mat4(m: &Affine, scale: f64) -> Mat4<f64> {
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

fn parse_error(what: impl Into<String>) -> IronError {
    IronError::parse("usdc", Location::Unknown, what)
}

/// Reads the USDC layer `data` into a document. `dir` is the directory of
/// the layer inside its package, for texture paths; empty for a lone file.
pub(crate) fn read_layer(
    data: &[u8],
    name: &str,
    dir: &str,
    budget: &Budget,
) -> Result<Document<f64>> {
    let layer = Layer::read(data, budget)?;
    let stage = Stage::new(&layer, budget);
    let root = stage
        .root()
        .ok_or_else(|| parse_error("the layer has no pseudo-root"))?;
    let root_spec = stage.layer.spec_at(root);

    // Stage metadata: the part that makes USD self-describing.
    let (mut up_axis, mut metres) = (None, None);
    let mut sublayers = 0usize;
    if let Some(spec) = root_spec {
        up_axis = stage.field_text(spec, "upAxis")?;
        if let Some(d) = stage.field(spec, "metersPerUnit")?
            && let Some(v) = d.reals().and_then(|v| v.first().copied())
        {
            metres = Some(v);
        }
        if let Some(d) = stage.field(spec, "subLayers")? {
            sublayers = d.texts().map_or(0, <[String]>::len);
        }
    }
    if let Some(v) = metres
        && !(v.is_finite() && v > 0.0)
    {
        return Err(parse_error(format!(
            "metersPerUnit `{v}` is not a positive number"
        )));
    }
    let up_z = up_axis.as_deref() == Some("Z");
    let metres_per_unit = metres.unwrap_or(1.0);
    // A `metersPerUnit` that matches no known unit must not be read as
    // metres: that is a scaling error. The coordinates are scaled into
    // metres instead, and the scaling is recorded.
    let (unit, scale) = match unit_from_metres(metres_per_unit) {
        Some(unit) => (unit, 1.0),
        None => (LengthUnit::Metre, metres_per_unit),
    };
    let frame = if up_z {
        CoordinateFrame::ISAAC_SIM.with_unit(unit)
    } else {
        CoordinateFrame::GLTF.with_unit(unit)
    };
    let mut doc = Document::new(frame);
    doc.metadata.insert("usd_format".into(), "usdc".into());
    doc.metadata.insert(
        "usd_version".into(),
        format!(
            "{}.{}.{}",
            layer.version[0], layer.version[1], layer.version[2]
        ),
    );
    if up_axis.is_some() {
        doc.metadata
            .insert("usd_up_axis".into(), if up_z { "Z" } else { "Y" }.into());
    }

    // The prims.
    let root_prim = stage.compose(&[root])?;
    let mut materials = Materials::default();
    let mut mesh_cache: HashMap<Vec<usize>, Option<EntityId>> = HashMap::new();
    let mut mesh_notes = MeshNotes::default();
    let mut stack: Vec<Frame> = Vec::new();
    for (_, paths) in stage.children(&root_prim)?.into_iter().rev() {
        stack.push(Frame {
            paths,
            parent: None,
            world: IDENTITY,
            depth: 1,
            binding: None,
            hidden: false,
            purpose: None,
        });
    }
    let (mut visited, mut meshes, mut groups, mut xform_errors) = (0usize, 0usize, 0usize, 0usize);
    while let Some(frame) = stack.pop() {
        visited += 1;
        if visited > MAX_PRIMS {
            return Err(parse_error(format!(
                "the stage names more than {MAX_PRIMS} prims"
            )));
        }
        if frame.depth > MAX_DEPTH {
            return Err(parse_error(format!(
                "prims nest deeper than {MAX_DEPTH} levels"
            )));
        }
        let prim = stage.compose(&frame.paths)?;
        if !stage.is_defined(&prim)? {
            continue;
        }
        if stage.prim_field(&prim, "active")?.is_some_and(
            |d| matches!(&d, super::value::Datum::Bool(b) if b.first() == Some(&false)),
        ) {
            continue;
        }
        let type_name = stage.type_name(&prim)?;
        let is_mesh = match type_name.as_deref() {
            None | Some("Xform" | "Scope" | "SkelRoot") => false,
            Some("Mesh") => true,
            // Consumed where they are used, or only describing.
            Some("Material" | "Shader" | "NodeGraph" | "GeomSubset") => continue,
            Some(other) => {
                *stage
                    .notes
                    .borrow_mut()
                    .skipped_types
                    .entry(other.to_owned())
                    .or_default() += 1;
                continue;
            }
        };

        // Placement.
        let local = match local_transform(&stage, &prim)? {
            Ok(local) => local,
            Err(_) => {
                xform_errors += 1;
                super::xform::LocalTransform {
                    matrix: IDENTITY,
                    resets_stack: false,
                }
            }
        };
        let placement = if local.resets_stack {
            match invert(&frame.world) {
                Some(inverse) => compose(&inverse, &local.matrix),
                None => {
                    xform_errors += 1;
                    local.matrix
                }
            }
        } else {
            local.matrix
        };
        let world = compose(&frame.world, &placement);

        // Visibility and purpose, which the children inherit.
        let hidden =
            frame.hidden || stage.attr_text(&prim, "visibility")?.as_deref() == Some("invisible");
        let purpose = match stage.attr_text(&prim, "purpose")? {
            Some(p) if p != "default" => Some(p),
            _ => frame.purpose.clone(),
        };
        let visible = !hidden && !matches!(purpose.as_deref(), Some("guide" | "proxy"));

        // Material binding, which the children inherit.
        let mut own_binding = None;
        for rel in BINDINGS {
            if let Some(target) = stage.targets(&prim, rel)?.first() {
                own_binding = Some(*target);
                break;
            }
        }
        let binding = own_binding.or(frame.binding);

        let mut node = Node::new(prim.name.clone());
        node.transform = Transform::from_mat4(&to_mat4(&placement, scale));
        node.visible = visible;
        if let Some(t) = &type_name {
            node.metadata.insert("usd_type".into(), t.clone());
        }
        if let Some(target) = if is_mesh { binding } else { own_binding }
            && let Some(index) = materials.resolve(&stage, &mut doc, target, dir)?
        {
            node.material = Some(doc.materials[index].id);
        }
        if is_mesh {
            if stage.has_property(&prim, "skel:skeleton")
                || stage.has_property(&prim, "primvars:skel:jointIndices")
            {
                stage
                    .notes
                    .borrow_mut()
                    .bump("skinned mesh(es), read in their bind pose");
            }
            if stage.has_property(&prim, "skel:blendShapes") {
                stage.notes.borrow_mut().bump("mesh(es) with blend shapes");
            }
            let key: Vec<usize> = prim.sites.iter().map(|s| s.spec).collect();
            let id = match mesh_cache.get(&key) {
                Some(id) => *id,
                None => {
                    let made = {
                        let mut bind =
                            |target: usize| materials.resolve(&stage, &mut doc, target, dir);
                        mesh::read(&stage, &prim, scale, &mut bind, &mut mesh_notes)?
                    };
                    let id = made.map(|m| doc.add_mesh(m));
                    mesh_cache.insert(key, id);
                    id
                }
            };
            if let Some(id) = id {
                node.geometry.push(GeometryRef::Mesh(id));
                meshes += 1;
            }
        } else {
            groups += 1;
        }
        let index = doc.scene.add(node, frame.parent)?;
        for (_, paths) in stage.children(&prim)?.into_iter().rev() {
            stack.push(Frame {
                paths,
                parent: Some(index),
                world,
                depth: frame.depth + 1,
                binding,
                hidden,
                purpose: purpose.clone(),
            });
        }
    }

    if doc.meshes.is_empty() {
        return Err(parse_error("the stage contains no Mesh prims"));
    }

    // Provenance: what was read, and what was not.
    if scale != 1.0 {
        doc.record(
            "import_usd",
            format!(
                "metersPerUnit {metres_per_unit} matches no known unit; coordinates scaled by {scale} into metres"
            ),
        );
    }
    let unit_note = format!("metersPerUnit {metres_per_unit}");
    doc.record(
        "import_usd",
        format!(
            "{name}: read by iron-cad (a port of cadmpeg 0.6.12's USDC reader), crate version {}.{}.{}; {} mesh(es) on {meshes} prim(s), {groups} group(s), {} material(s); stage declares {} up and {unit_note}",
            layer.version[0],
            layer.version[1],
            layer.version[2],
            doc.meshes.len(),
            doc.materials.len(),
            if up_z { "Z" } else { "Y" },
        ),
    );
    let notes = stage.notes.borrow();
    let mut unread: Vec<String> = Vec::new();
    if sublayers > 0 {
        unread.push(format!("{sublayers} sublayer(s) not opened"));
    }
    if !notes.external.is_empty() {
        let total: usize = notes.external.values().sum();
        let names: Vec<&str> = notes.external.keys().map(String::as_str).take(5).collect();
        unread.push(format!(
            "{total} reference(s) or payload(s) to other files not followed ({}{})",
            names.join(", "),
            if notes.external.len() > 5 {
                ", ..."
            } else {
                ""
            }
        ));
    }
    if notes.default_prim_references > 0 {
        unread.push(format!(
            "{} reference(s) to a default prim not followed",
            notes.default_prim_references
        ));
    }
    if notes.unselected_variants > 0 {
        unread.push(format!(
            "{} variant(s) not selected",
            notes.unselected_variants
        ));
    }
    if notes.animated > 0 {
        unread.push(format!(
            "{} animated attribute(s) read at their first time sample",
            notes.animated
        ));
    }
    if !notes.skipped_types.is_empty() {
        let list: Vec<String> = notes
            .skipped_types
            .iter()
            .map(|(t, n)| format!("{n} {t}"))
            .collect();
        unread.push(format!("prims of other types skipped: {}", list.join(", ")));
    }
    for (what, n) in &notes.unread_values {
        unread.push(format!("{n} value(s) of type {what}"));
    }
    for (what, n) in &notes.other {
        unread.push(format!("{n} {what}"));
    }
    if notes.cut_arcs > 0 {
        unread.push(format!(
            "{} composition arc(s) cut at the depth or size limit",
            notes.cut_arcs
        ));
    }
    if xform_errors > 0 {
        unread.push(format!(
            "{xform_errors} transform stack(s) that do not resolve, read as identity"
        ));
    }
    if mesh_notes.dropped_faces > 0 {
        unread.push(format!(
            "{} face(s) dropped (holes or fewer than three corners)",
            mesh_notes.dropped_faces
        ));
    }
    if mesh_notes.dropped_primvars > 0 {
        unread.push(format!(
            "{} primvar(s) whose interpolation or count fits no mesh element",
            mesh_notes.dropped_primvars
        ));
    }
    if mesh_notes.unread_subsets > 0 {
        unread.push(format!(
            "{} geometry subset(s) that are not of faces",
            mesh_notes.unread_subsets
        ));
    }
    if mesh_notes.subdivision {
        unread.push("subdivision surfaces read as their control cages".to_owned());
    }
    if !materials.unsupported.is_empty() {
        let list: Vec<String> = materials
            .unsupported
            .iter()
            .map(|(t, n)| format!("{n} x {}", if t.is_empty() { "(no id)" } else { t }))
            .collect();
        unread.push(format!(
            "surface shaders other than UsdPreviewSurface: {}",
            list.join(", ")
        ));
    }
    unread.push(
        "skeletons, skinning, blend shapes, physics, lights, cameras, collections and specializes arcs are not read"
            .to_owned(),
    );
    doc.record("import_usd", format!("not read: {}", unread.join("; ")));
    Ok(doc)
}
