//! The post-processing pipeline.
//!
//! ## The idea, and where it comes from
//!
//! This is assimp's best idea, restated. An importer's job is to report what a
//! file contains, faithfully and without improvement. But no two consumers want
//! the same thing: a renderer wants triangles and smooth normals, a slicer wants
//! a welded watertight solid, an FEA mesher wants consistent orientation and no
//! slivers, a CAD tool wants none of it touched. Building any of those
//! preferences into the readers would make the engine wrong for everyone else.
//!
//! So the readers stay faithful, and the adaptation is a declared, inspectable
//! sequence of steps run afterwards.
//!
//! ## What is different here
//!
//! Two things, both learned from what goes wrong with the original.
//!
//! **Order is checked, not left to the caller.** Several steps only work if
//! others ran first — welding before degenerate removal, repair before
//! orientation — and getting it wrong produces a mesh that is quietly worse
//! rather than an error. [`Pipeline::normalized`] sorts the requested steps into
//! a working order and says so.
//!
//! **Every step reports what it did.** A pipeline that silently deleted 40% of a
//! model is indistinguishable from one that did nothing, until much later.

use iron_core::{CoordinateFrame, Result};
use iron_geom::attribute::{AttributeData, names};
use iron_geom::{Adjacency, Document, Mesh};
use serde::{Deserialize, Serialize};

/// One adaptation that can be applied to a document.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Step {
    /// Check that the document is structurally sound, and fail if not.
    Validate,
    /// Merge vertices closer than the document's tolerance.
    WeldVertices,
    /// Drop faces with zero area or a repeated corner.
    RemoveDegenerates,
    /// Drop vertices no face uses.
    RemoveUnusedVertices,
    /// Fan every n-gon into triangles.
    Triangulate,
    /// Make neighbouring faces agree about which side is outside.
    UnifyWinding,
    /// Flip a closed mesh so it faces outward.
    OrientOutward,
    /// Reverse every face, for a consumer whose convention is the opposite.
    FlipWinding,
    /// Compute smooth per-vertex normals.
    GenerateVertexNormals,
    /// Compute flat per-face normals.
    GenerateFaceNormals,
    /// Flip the V coordinate.
    ///
    /// Needed constantly, because glTF, OpenGL and DirectX disagree about which
    /// corner of a texture is the origin.
    FlipTextureV,
    /// Bake the scene hierarchy into the vertices, leaving one flat node per
    /// mesh.
    PreTransformVertices,
    /// Split each mesh into its connected components.
    SplitComponents,
    /// Reorder vertices in first-use order.
    OptimizeVertexOrder,
    /// Drop every attribute except positions.
    DropAttributes,
}

impl Step {
    pub fn name(self) -> &'static str {
        match self {
            Self::Validate => "validate",
            Self::WeldVertices => "weld_vertices",
            Self::RemoveDegenerates => "remove_degenerates",
            Self::RemoveUnusedVertices => "remove_unused_vertices",
            Self::Triangulate => "triangulate",
            Self::UnifyWinding => "unify_winding",
            Self::OrientOutward => "orient_outward",
            Self::FlipWinding => "flip_winding",
            Self::GenerateVertexNormals => "generate_vertex_normals",
            Self::GenerateFaceNormals => "generate_face_normals",
            Self::FlipTextureV => "flip_texture_v",
            Self::PreTransformVertices => "pre_transform_vertices",
            Self::SplitComponents => "split_components",
            Self::OptimizeVertexOrder => "optimize_vertex_order",
            Self::DropAttributes => "drop_attributes",
        }
    }

    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|s| s.name() == name)
    }

    pub const ALL: &'static [Step] = &[
        Step::Validate,
        Step::PreTransformVertices,
        Step::SplitComponents,
        Step::WeldVertices,
        Step::RemoveDegenerates,
        Step::RemoveUnusedVertices,
        Step::Triangulate,
        Step::UnifyWinding,
        Step::OrientOutward,
        Step::FlipWinding,
        Step::OptimizeVertexOrder,
        Step::DropAttributes,
        Step::GenerateFaceNormals,
        Step::GenerateVertexNormals,
        Step::FlipTextureV,
    ];

    /// Where this step must sit relative to the others.
    ///
    /// Lower runs first. The dependencies this encodes are real:
    /// welding before degenerate removal (a crack's faces are not degenerate
    /// until the crack is closed); topology repair before orientation (the sign
    /// of the volume is meaningless on an open mesh); normal generation last
    /// (anything that moves or merges vertices invalidates them).
    pub fn stage(self) -> u8 {
        match self {
            Self::Validate => 0,
            Self::PreTransformVertices => 1,
            Self::SplitComponents => 2,
            Self::WeldVertices => 3,
            Self::RemoveDegenerates => 4,
            Self::RemoveUnusedVertices => 5,
            Self::Triangulate => 6,
            Self::UnifyWinding => 7,
            Self::OrientOutward => 8,
            Self::FlipWinding => 9,
            Self::OptimizeVertexOrder => 10,
            Self::DropAttributes => 11,
            Self::GenerateFaceNormals | Self::GenerateVertexNormals => 12,
            Self::FlipTextureV => 13,
        }
    }

    /// What this step is for, in one sentence, for the agent interface.
    pub fn describe(self) -> &'static str {
        match self {
            Self::Validate => "check that indices, attribute lengths and the scene graph are sound",
            Self::WeldVertices => {
                "merge coincident vertices, turning loose faces into a connected surface"
            }
            Self::RemoveDegenerates => {
                "drop zero-area faces, which are the usual source of NaN normals"
            }
            Self::RemoveUnusedVertices => "drop vertices no face refers to",
            Self::Triangulate => "fan every polygon into triangles",
            Self::UnifyWinding => "make neighbouring faces agree about which side is outside",
            Self::OrientOutward => "flip a closed mesh whose faces point inward",
            Self::FlipWinding => "reverse every face, for a consumer with the opposite convention",
            Self::GenerateVertexNormals => "compute smooth area-weighted per-vertex normals",
            Self::GenerateFaceNormals => "compute flat per-face normals",
            Self::FlipTextureV => {
                "flip the V texture coordinate between the two common conventions"
            }
            Self::PreTransformVertices => "bake the scene hierarchy into the vertex positions",
            Self::SplitComponents => "separate a multi-body mesh into one mesh per body",
            Self::OptimizeVertexOrder => "reorder vertices into first-use order for cache locality",
            Self::DropAttributes => "discard everything except positions",
        }
    }
}

/// What one step did.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct StepReport {
    pub step: String,
    /// What changed, in one sentence. Empty when nothing did.
    pub effect: String,
}

/// What a whole pipeline did.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PipelineReport {
    pub steps: Vec<StepReport>,
}

impl PipelineReport {
    pub fn changed_anything(&self) -> bool {
        self.steps.iter().any(|s| !s.effect.is_empty())
    }

    pub fn summary(&self) -> String {
        let changes: Vec<&str> = self
            .steps
            .iter()
            .filter(|s| !s.effect.is_empty())
            .map(|s| s.effect.as_str())
            .collect();
        if changes.is_empty() {
            format!("{} step(s) ran; nothing needed changing", self.steps.len())
        } else {
            changes.join("; ")
        }
    }
}

/// A sequence of steps.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Pipeline {
    pub steps: Vec<Step>,
    /// Convert the document into this frame before anything else.
    pub target_frame: Option<CoordinateFrame>,
}

impl Pipeline {
    pub fn new(steps: impl IntoIterator<Item = Step>) -> Self {
        Self {
            steps: steps.into_iter().collect(),
            target_frame: None,
        }
    }

    pub fn into_frame(mut self, frame: CoordinateFrame) -> Self {
        self.target_frame = Some(frame);
        self
    }

    /// The same steps, deduplicated and sorted into a working order.
    pub fn normalized(&self) -> Vec<Step> {
        let mut steps = self.steps.clone();
        steps.sort_by_key(|s| s.stage());
        steps.dedup();
        steps
    }

    /// Everything a renderer or a game engine wants.
    pub fn for_rendering() -> Self {
        Self::new([
            Step::Triangulate,
            Step::RemoveDegenerates,
            Step::GenerateVertexNormals,
            Step::OptimizeVertexOrder,
        ])
    }

    /// Everything a slicer or a 3D printer wants: one watertight, outward-facing
    /// solid.
    pub fn for_printing() -> Self {
        Self::new([
            Step::WeldVertices,
            Step::RemoveDegenerates,
            Step::RemoveUnusedVertices,
            Step::Triangulate,
            Step::UnifyWinding,
            Step::OrientOutward,
            Step::DropAttributes,
        ])
    }

    /// Everything a physics engine or an FEA mesher wants: separate, consistent,
    /// non-degenerate bodies.
    pub fn for_simulation() -> Self {
        Self::new([
            Step::PreTransformVertices,
            Step::WeldVertices,
            Step::RemoveDegenerates,
            Step::SplitComponents,
            Step::Triangulate,
            Step::UnifyWinding,
            Step::OrientOutward,
        ])
    }

    /// Nothing but a soundness check — the right pipeline when the destination
    /// is another CAD system and every alteration is a loss.
    pub fn faithful() -> Self {
        Self::new([Step::Validate])
    }

    /// Run the pipeline.
    pub fn apply(&self, document: &mut Document<f64>) -> Result<PipelineReport> {
        let mut report = PipelineReport::default();

        if let Some(frame) = self.target_frame {
            let before = document.frame;
            document.convert_frame(frame)?;
            report.steps.push(StepReport {
                step: "convert_frame".into(),
                effect: if before == frame {
                    String::new()
                } else {
                    format!(
                        "converted from {}, to {}",
                        before.unit.name(),
                        frame.unit.name()
                    )
                },
            });
        }

        for step in self.normalized() {
            let effect = apply_step(step, document)?;
            report.steps.push(StepReport {
                step: step.name().to_string(),
                effect,
            });
        }

        for entry in &report.steps {
            if !entry.effect.is_empty() {
                document.record(format!("postprocess.{}", entry.step), entry.effect.clone());
            }
        }
        Ok(report)
    }
}

fn apply_step(step: Step, document: &mut Document<f64>) -> Result<String> {
    let tolerance = document.tolerance();

    match step {
        Step::Validate => {
            document.validate()?;
            Ok(String::new())
        }

        Step::PreTransformVertices => {
            let placements = document.scene.flatten();
            let mut moved = 0usize;
            for (geometry, matrix) in &placements {
                if let iron_geom::GeometryRef::Mesh(id) = geometry
                    && *matrix != iron_core::Mat4::identity()
                    && let Some(mesh) = document.mesh_mut(*id)
                {
                    mesh.transform(matrix);
                    moved += 1;
                }
            }
            for node in &mut document.scene.nodes {
                node.transform = iron_core::Transform::identity();
            }
            Ok(if moved == 0 {
                String::new()
            } else {
                format!("baked {moved} placement(s) into vertex positions")
            })
        }

        Step::SplitComponents => {
            let mut produced = 0usize;
            let sources: Vec<_> = document.meshes.clone();
            let mut replacement = Vec::new();
            for mesh in &sources {
                let parts = iron_ops::repair::split_components(mesh);
                if parts.len() > 1 {
                    produced += parts.len() - 1;
                }
                for mut part in parts {
                    part.id = mesh.id;
                    replacement.push(part);
                }
            }
            if produced > 0 {
                // Re-add so each part gets its own id and node.
                let frame = document.frame;
                let mut rebuilt = Document::new(frame);
                rebuilt.metadata = document.metadata.clone();
                rebuilt.provenance = document.provenance.clone();
                rebuilt.materials = document.materials.clone();
                for part in replacement {
                    rebuilt.add_mesh_node(part, None)?;
                }
                *document = rebuilt;
            }
            Ok(if produced == 0 {
                String::new()
            } else {
                format!("separated {produced} additional connected bod(ies)")
            })
        }

        Step::WeldVertices => {
            let mut total = 0usize;
            for mesh in &mut document.meshes {
                total += iron_ops::repair::weld_vertices(mesh, tolerance.linear)?;
            }
            Ok(count_effect(total, "welded", "vertices"))
        }

        Step::RemoveDegenerates => {
            let mut total = 0usize;
            for mesh in &mut document.meshes {
                total +=
                    iron_ops::repair::remove_degenerate_faces(mesh, tolerance.linear_squared())?;
            }
            Ok(count_effect(total, "dropped", "degenerate faces"))
        }

        Step::RemoveUnusedVertices => {
            let mut total = 0usize;
            for mesh in &mut document.meshes {
                total += iron_ops::repair::remove_unused_vertices(mesh);
            }
            Ok(count_effect(total, "dropped", "unused vertices"))
        }

        Step::Triangulate => {
            let mut converted = 0usize;
            for mesh in &mut document.meshes {
                if !mesh.is_triangulated() {
                    *mesh = mesh.triangulated();
                    converted += 1;
                }
            }
            Ok(count_effect(converted, "triangulated", "mesh(es)"))
        }

        Step::UnifyWinding => {
            let mut total = 0usize;
            for mesh in &mut document.meshes {
                // A non-orientable mesh is a legitimate thing to hold; leaving
                // it alone is better than failing the whole pipeline.
                if let Ok(flipped) = iron_ops::repair::unify_winding(mesh) {
                    total += flipped;
                }
            }
            Ok(count_effect(total, "reoriented", "faces"))
        }

        Step::OrientOutward => {
            let mut total = 0usize;
            for mesh in &mut document.meshes {
                if iron_ops::repair::orient_outward(mesh).unwrap_or(false) {
                    total += 1;
                }
            }
            Ok(count_effect(
                total,
                "turned",
                "inside-out mesh(es) the right way out",
            ))
        }

        Step::FlipWinding => {
            for mesh in &mut document.meshes {
                mesh.reverse_winding();
            }
            Ok(count_effect(document.meshes.len(), "reversed", "mesh(es)"))
        }

        Step::GenerateVertexNormals => {
            for mesh in &mut document.meshes {
                mesh.compute_vertex_normals();
            }
            Ok(count_effect(
                document.meshes.len(),
                "computed normals for",
                "mesh(es)",
            ))
        }

        Step::GenerateFaceNormals => {
            for mesh in &mut document.meshes {
                mesh.compute_face_normals();
            }
            Ok(count_effect(
                document.meshes.len(),
                "computed face normals for",
                "mesh(es)",
            ))
        }

        Step::FlipTextureV => {
            let mut flipped = 0usize;
            for mesh in &mut document.meshes {
                if let Some(attribute) = mesh.attributes.get_mut(names::UV)
                    && let AttributeData::Vec2(values) = &mut attribute.data
                {
                    for uv in values.iter_mut() {
                        uv.c[1] = 1.0 - uv.c[1];
                    }
                    flipped += 1;
                }
            }
            Ok(count_effect(flipped, "flipped V on", "mesh(es)"))
        }

        Step::OptimizeVertexOrder => {
            let mut total = 0usize;
            for mesh in &mut document.meshes {
                if optimize_vertex_order(mesh) {
                    total += 1;
                }
            }
            Ok(count_effect(total, "reordered", "mesh(es)"))
        }

        Step::DropAttributes => {
            let mut dropped = 0usize;
            for mesh in &mut document.meshes {
                dropped += mesh.attributes.len();
                mesh.attributes = Default::default();
            }
            Ok(count_effect(dropped, "discarded", "attribute buffers"))
        }
    }
}

fn count_effect(n: usize, verb: &str, noun: &str) -> String {
    if n == 0 {
        String::new()
    } else {
        format!("{verb} {n} {noun}")
    }
}

/// Reorder vertices into the order faces first reference them.
///
/// A cheap, robust locality win: a GPU's post-transform cache and a CPU's data
/// cache both reward vertices that are used together being stored together, and
/// index order is a good proxy for that. It is not a full cache-optimising
/// reorder — those solve for a specific cache size and are worth doing when a
/// mesh is about to be rendered millions of times, not when it is passing
/// through a converter.
///
/// Returns whether the order changed.
fn optimize_vertex_order(mesh: &mut Mesh<f64>) -> bool {
    let mut order = Vec::with_capacity(mesh.num_vertices());
    let mut seen = vec![false; mesh.num_vertices()];
    for index in &mesh.indices {
        let i = *index as usize;
        if i < seen.len() && !seen[i] {
            seen[i] = true;
            order.push(i);
        }
    }
    // Unreferenced vertices keep their relative order at the end, so this step
    // reorders without also deleting — which is `RemoveUnusedVertices`'s job.
    for (i, used) in seen.iter().enumerate() {
        if !used {
            order.push(i);
        }
    }

    let already = order.iter().enumerate().all(|(new, old)| new == *old);
    if !already {
        mesh.remap_vertices(&order);
    }
    !already
}

/// A structural report for a mesh, as the pipeline sees it.
pub fn inspect(mesh: &Mesh<f64>) -> iron_geom::TopologyReport {
    Adjacency::build(mesh).report(mesh)
}

/// Suggest the steps that would fix what is wrong with a mesh.
///
/// The bridge between diagnosis and repair, and the thing an agent actually
/// wants: not "what is wrong" but "what should I run".
pub fn suggest(mesh: &Mesh<f64>) -> Vec<Step> {
    let report = inspect(mesh);
    let mut steps = Vec::new();

    if report.boundary_edges > 0 && report.vertices > report.faces {
        // Far more vertices than faces means nothing is shared: an STL-style
        // mesh whose "holes" are really unwelded seams.
        steps.push(Step::WeldVertices);
    }
    if report.inconsistent_edges > 0 {
        steps.push(Step::UnifyWinding);
    }
    // Only when the solid really is inside-out. Suggesting it for every closed
    // mesh would make the suggestion meaningless — it would appear on geometry
    // that is already correct, and a reader would learn to ignore it.
    if report.boundary_edges == 0 && report.non_manifold_edges == 0 && mesh.signed_volume() < 0.0 {
        steps.push(Step::OrientOutward);
    }
    if report.components > 1 {
        steps.push(Step::SplitComponents);
    }
    steps
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_core::Vec3;
    use iron_geom::attribute::Domain;
    use iron_geom::primitives;

    /// A cube with unshared vertices and one inverted face, as a bad STL gives.
    fn messy_document() -> Document<f64> {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let mut positions = Vec::new();
        let mut indices = Vec::new();
        for f in 0..cube.num_faces() {
            for i in cube.face(f) {
                positions.push(cube.position(*i));
                indices.push((positions.len() - 1) as u32);
            }
        }
        let mut mesh = Mesh::from_triangles(positions, indices);
        mesh.reverse_winding();

        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        doc.add_mesh_node(mesh, None).unwrap();
        doc
    }

    #[test]
    fn steps_are_sorted_into_a_working_order_regardless_of_how_they_are_given() {
        // Welding must precede degenerate removal; normals must come last.
        let pipeline = Pipeline::new([
            Step::GenerateVertexNormals,
            Step::RemoveDegenerates,
            Step::WeldVertices,
        ]);
        assert_eq!(
            pipeline.normalized(),
            vec![
                Step::WeldVertices,
                Step::RemoveDegenerates,
                Step::GenerateVertexNormals
            ]
        );
    }

    #[test]
    fn the_printing_preset_turns_a_bad_stl_into_a_solid() {
        let mut doc = messy_document();
        let report = Pipeline::for_printing().apply(&mut doc).unwrap();

        assert!(report.changed_anything(), "{}", report.summary());
        let mesh = &doc.meshes[0];
        assert!(Adjacency::build(mesh).is_watertight());
        assert!((mesh.volume().unwrap() - 8.0).abs() < 1e-9);
        assert!(report.summary().contains("welded"), "{}", report.summary());
    }

    #[test]
    fn a_faithful_pipeline_changes_nothing() {
        let mut doc = messy_document();
        let before = doc.meshes[0].clone();
        let report = Pipeline::faithful().apply(&mut doc).unwrap();

        assert!(!report.changed_anything());
        assert_eq!(doc.meshes[0], before);
    }

    #[test]
    fn every_step_records_what_it_did_in_the_provenance() {
        let mut doc = messy_document();
        Pipeline::for_printing().apply(&mut doc).unwrap();
        assert!(
            doc.provenance
                .iter()
                .any(|e| e.operation.starts_with("postprocess.")),
            "{:?}",
            doc.provenance
        );
    }

    #[test]
    fn pre_transform_bakes_the_hierarchy_and_leaves_identity_nodes() {
        let mut doc = Document::new(CoordinateFrame::GLTF);
        let id = doc.add_mesh(primitives::box_mesh::<f64>(Vec3::splat(1.0)));
        let mut node = iron_geom::Node::new("offset");
        node.transform = iron_core::Transform::from_translation(Vec3::new(10.0, 0.0, 0.0));
        node.geometry.push(iron_geom::GeometryRef::Mesh(id));
        doc.scene.add(node, None).unwrap();

        Pipeline::new([Step::PreTransformVertices])
            .apply(&mut doc)
            .unwrap();

        assert!((doc.mesh(id).unwrap().bounds().center().x() - 10.0).abs() < 1e-12);
        assert_eq!(
            doc.scene.nodes[0].transform,
            iron_core::Transform::identity()
        );
        assert!(
            (doc.bounds().center().x() - 10.0).abs() < 1e-12,
            "not applied twice"
        );
    }

    #[test]
    fn splitting_separates_a_two_body_document() {
        let mut combined = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let mut second = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        for p in &mut second.positions {
            *p += Vec3::new(20.0, 0.0, 0.0);
        }
        combined.append(&second);

        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        doc.add_mesh_node(combined, None).unwrap();

        Pipeline::new([Step::SplitComponents])
            .apply(&mut doc)
            .unwrap();
        assert_eq!(doc.meshes.len(), 2);
        assert_eq!(doc.scene.len(), 2);
        doc.validate().unwrap();
    }

    #[test]
    fn vertex_reordering_preserves_the_geometry() {
        // Built with its vertices deliberately out of first-use order, since a
        // primitive generated in ring order already happens to be in it.
        let source = primitives::sphere_mesh::<f64>(1.0, 16, 8);
        let n = source.num_vertices();
        let reversed: Vec<usize> = (0..n).rev().collect();
        let mut mesh = source.clone();
        mesh.remap_vertices(&reversed);

        let area = mesh.surface_area();
        let volume = mesh.signed_volume();

        assert!(
            optimize_vertex_order(&mut mesh),
            "this mesh is not in first-use order"
        );
        mesh.validate().unwrap();
        assert!((mesh.surface_area() - area).abs() < 1e-12);
        assert!((mesh.signed_volume() - volume).abs() < 1e-12);

        // And is idempotent.
        assert!(!optimize_vertex_order(&mut mesh));
    }

    #[test]
    fn flipping_v_is_its_own_inverse() {
        let mut doc = Document::new(CoordinateFrame::GLTF);
        let mut mesh = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let uv: Vec<iron_core::Vec2<f64>> = (0..8)
            .map(|i| iron_core::Vec2::new(0.0, i as f64 / 8.0))
            .collect();
        mesh.attributes
            .set(names::UV, Domain::Vertex, AttributeData::Vec2(uv.clone()));
        doc.add_mesh_node(mesh, None).unwrap();

        let pipeline = Pipeline::new([Step::FlipTextureV]);
        pipeline.apply(&mut doc).unwrap();
        assert!((doc.meshes[0].attributes.vec2(names::UV).unwrap()[1].y() - 0.875).abs() < 1e-12);

        pipeline.apply(&mut doc).unwrap();
        assert_eq!(
            doc.meshes[0].attributes.vec2(names::UV).unwrap(),
            uv.as_slice()
        );
    }

    #[test]
    fn a_frame_conversion_runs_before_everything_else() {
        let mut doc = messy_document();
        let report = Pipeline::for_printing()
            .into_frame(CoordinateFrame::GLTF)
            .apply(&mut doc)
            .unwrap();

        assert_eq!(report.steps[0].step, "convert_frame");
        assert_eq!(doc.frame, CoordinateFrame::GLTF);
        // 2 mm becomes 0.002 m, and the solid is still the right way out.
        assert!(doc.meshes[0].volume().unwrap() > 0.0);
        assert!((doc.bounds().extents().x() - 0.002).abs() < 1e-12);
    }

    #[test]
    fn suggestions_name_the_steps_that_would_fix_a_mesh() {
        let doc = messy_document();
        let steps = suggest(&doc.meshes[0]);
        assert!(steps.contains(&Step::WeldVertices), "{steps:?}");

        // A clean, correctly oriented cube needs nothing at all.
        let clean = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        assert!(suggest(&clean).is_empty(), "{:?}", suggest(&clean));

        // An inside-out one is told to turn round.
        let mut inverted = clean.clone();
        inverted.reverse_winding();
        assert_eq!(suggest(&inverted), vec![Step::OrientOutward]);
    }

    #[test]
    fn step_names_round_trip_and_every_variant_is_listed() {
        assert_eq!(Step::ALL.len(), 15);
        for step in Step::ALL {
            assert_eq!(Step::from_name(step.name()), Some(*step));
            assert!(!step.describe().is_empty());
        }
        assert_eq!(Step::from_name("nonsense"), None);
    }

    #[test]
    fn validation_failure_stops_the_pipeline() {
        let mut doc = Document::new(CoordinateFrame::GLTF);
        let bad = Mesh::<f64>::from_triangles(vec![Vec3::zero(); 3], vec![0, 1, 9]);
        doc.add_mesh_node(bad, None).unwrap();

        assert!(Pipeline::faithful().apply(&mut doc).is_err());
    }
}
