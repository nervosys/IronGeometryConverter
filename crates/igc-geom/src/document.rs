//! The document: everything one file, or one session, contains.

use crate::brep::Brep;
use crate::cloud::PointCloud;
use crate::mesh::Mesh;
use crate::nurbs::{NurbsCurve, NurbsSurface};
use crate::scene::{GeometryRef, Material, Node, Scene};
use igc_autodiff::Scalar;
use igc_core::{Aabb3, CoordinateFrame, EntityId, IdAllocator, IronError, Result, Tolerance};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// One step in a document's history.
///
/// ## Why provenance is part of the data model
///
/// Because an agent-driven pipeline makes decisions no one watched. A model that
/// arrives scaled by 1000 and rotated onto its side is the result of a chain of
/// individually reasonable conversions, and without a record the only way to
/// find the wrong one is to repeat the whole chain by hand.
///
/// Recording it also makes a conversion *auditable*, which is the difference
/// between a pipeline that can be used for a regulated part and one that cannot.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ProvenanceEntry {
    /// What was done, as an operation name from the ontology.
    pub operation: String,
    /// What it did, in one sentence.
    pub detail: String,
}

impl ProvenanceEntry {
    pub fn new(operation: impl Into<String>, detail: impl Into<String>) -> Self {
        Self {
            operation: operation.into(),
            detail: detail.into(),
        }
    }
}

/// A complete model: geometry, materials, placement, units and history.
///
/// Geometry lives in per-kind arenas and the scene refers to it by
/// [`EntityId`]. The arenas are separate rather than one heterogeneous list
/// because almost every consumer wants one kind at a time — an exporter asks for
/// meshes, a CAM tool asks for B-reps — and a single enum-typed arena would make
/// every such access a filter-and-match.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Document<S: Scalar = f64> {
    /// The units and axis convention every coordinate in this document is
    /// expressed in.
    pub frame: CoordinateFrame,
    pub meshes: Vec<Mesh<S>>,
    pub clouds: Vec<PointCloud<S>>,
    pub curves: Vec<NurbsCurve<S>>,
    pub surfaces: Vec<NurbsSurface<S>>,
    pub breps: Vec<Brep<S>>,
    pub materials: Vec<Material>,
    pub scene: Scene<S>,
    /// Document-level metadata: author, source application, part number.
    pub metadata: BTreeMap<String, String>,
    pub provenance: Vec<ProvenanceEntry>,
    ids: IdAllocator,
}

impl<S: Scalar> Default for Document<S> {
    fn default() -> Self {
        Self::new(CoordinateFrame::default())
    }
}

impl<S: Scalar> Document<S> {
    pub fn new(frame: CoordinateFrame) -> Self {
        Self {
            frame,
            meshes: Vec::new(),
            clouds: Vec::new(),
            curves: Vec::new(),
            surfaces: Vec::new(),
            breps: Vec::new(),
            materials: Vec::new(),
            scene: Scene::new(),
            metadata: BTreeMap::new(),
            provenance: Vec::new(),
            ids: IdAllocator::new(),
        }
    }

    /// Note that something was done to this document.
    pub fn record(&mut self, operation: impl Into<String>, detail: impl Into<String>) {
        self.provenance
            .push(ProvenanceEntry::new(operation, detail));
    }

    /// Add a mesh and return its id.
    pub fn add_mesh(&mut self, mut mesh: Mesh<S>) -> EntityId {
        let id = self.ids.allocate();
        mesh.id = id;
        self.meshes.push(mesh);
        id
    }

    pub fn add_cloud(&mut self, mut cloud: PointCloud<S>) -> EntityId {
        let id = self.ids.allocate();
        cloud.id = id;
        self.clouds.push(cloud);
        id
    }

    pub fn add_brep(&mut self, mut brep: Brep<S>) -> EntityId {
        let id = self.ids.allocate();
        brep.id = id;
        self.breps.push(brep);
        id
    }

    pub fn add_curve(&mut self, curve: NurbsCurve<S>) -> EntityId {
        let id = self.ids.allocate();
        self.curves.push(curve);
        id
    }

    pub fn add_surface(&mut self, surface: NurbsSurface<S>) -> EntityId {
        let id = self.ids.allocate();
        self.surfaces.push(surface);
        id
    }

    pub fn add_material(&mut self, mut material: Material) -> EntityId {
        let id = self.ids.allocate();
        material.id = id;
        self.materials.push(material);
        id
    }

    /// Add a mesh together with a scene node placing it at the origin.
    ///
    /// The common case, and worth one call: geometry that is in the arena but
    /// in no node is invisible to every exporter, which is a confusing way for
    /// an import to appear to have silently produced nothing.
    pub fn add_mesh_node(&mut self, mesh: Mesh<S>, parent: Option<usize>) -> Result<EntityId> {
        let name = if mesh.name.is_empty() {
            format!("mesh{}", self.meshes.len())
        } else {
            mesh.name.clone()
        };
        let id = self.add_mesh(mesh);
        let mut node = Node::new(name);
        node.id = self.ids.allocate();
        node.geometry.push(GeometryRef::Mesh(id));
        self.scene.add(node, parent)?;
        Ok(id)
    }

    pub fn mesh(&self, id: EntityId) -> Option<&Mesh<S>> {
        self.meshes.iter().find(|m| m.id == id)
    }

    pub fn mesh_mut(&mut self, id: EntityId) -> Option<&mut Mesh<S>> {
        self.meshes.iter_mut().find(|m| m.id == id)
    }

    pub fn cloud(&self, id: EntityId) -> Option<&PointCloud<S>> {
        self.clouds.iter().find(|c| c.id == id)
    }

    pub fn brep(&self, id: EntityId) -> Option<&Brep<S>> {
        self.breps.iter().find(|b| b.id == id)
    }

    pub fn material(&self, id: EntityId) -> Option<&Material> {
        self.materials.iter().find(|m| m.id == id)
    }

    /// Total geometry count across all arenas.
    pub fn geometry_count(&self) -> usize {
        self.meshes.len()
            + self.clouds.len()
            + self.curves.len()
            + self.surfaces.len()
            + self.breps.len()
    }

    pub fn is_empty(&self) -> bool {
        self.geometry_count() == 0
    }

    /// Bounds of everything, in world space.
    ///
    /// World space, not object space: an assembly whose parts are each a metre
    /// across but placed ten metres apart has ten-metre bounds, and every LOD
    /// threshold, tolerance and chunk size derived from this needs the former.
    pub fn bounds(&self) -> Aabb3<S> {
        let mut total = Aabb3::empty();
        for (geometry, matrix) in self.scene.flatten() {
            let local = match geometry {
                GeometryRef::Mesh(id) => self.mesh(id).map(Mesh::bounds),
                GeometryRef::PointCloud(id) => self.cloud(id).map(PointCloud::bounds),
                GeometryRef::Brep(id) => self.brep(id).map(Brep::bounds),
                GeometryRef::Curve(_) | GeometryRef::Surface(_) => None,
            };
            if let Some(b) = local {
                total = total.union(b.transformed(&matrix));
            }
        }

        // Geometry that no node references still exists and still has a size.
        // Ignoring it would make an imported-but-unplaced model report empty
        // bounds, which reads as a failed import.
        if total.is_empty() {
            for m in &self.meshes {
                total = total.union(m.bounds());
            }
            for c in &self.clouds {
                total = total.union(c.bounds());
            }
        }
        total
    }

    /// Tolerances scaled to this document's own size.
    pub fn tolerance(&self) -> Tolerance {
        Tolerance::for_bounds(&self.bounds())
    }

    /// Re-express the document in another coordinate frame.
    ///
    /// Applied to the scene roots rather than to vertices. For a document whose
    /// geometry is out of core or shared between instances that is the only
    /// correct place to put it — rewriting a hundred million coordinates to
    /// change the units would be both slow and destructive of the chunk store's
    /// deduplication.
    ///
    /// Records what it did, because a document that has silently been through
    /// two unit conversions looks exactly like one that has been through none.
    pub fn convert_frame(&mut self, target: CoordinateFrame) -> Result<()> {
        if !target.is_valid() {
            return Err(IronError::invalid_parameter(
                "frame",
                "the three axes must be mutually perpendicular",
            ));
        }
        if target == self.frame {
            return Ok(());
        }

        let m = self.frame.conversion_to::<S>(&target);
        self.scene.transform_roots(&m);
        let detail = format!(
            "{:?}/{} -> {:?}/{}{}",
            self.frame.up,
            self.frame.unit.name(),
            target.up,
            target.unit.name(),
            if self.frame.flips_winding(&target) {
                ", winding reversed"
            } else {
                ""
            }
        );
        self.frame = target;
        self.record("convert_frame", detail);
        Ok(())
    }

    /// Check every part of the document.
    pub fn validate(&self) -> Result<()> {
        if !self.frame.is_valid() {
            return Err(IronError::invalid_geometry(
                "the document's coordinate frame names two axes the same",
            ));
        }
        self.scene.validate()?;
        for m in &self.meshes {
            m.validate()?;
        }
        for c in &self.clouds {
            c.validate()?;
        }
        for b in &self.breps {
            b.validate()?;
        }
        for c in &self.curves {
            c.validate()?;
        }
        for s in &self.surfaces {
            s.validate()?;
        }

        // Every reference from the scene must resolve. A dangling one means an
        // exporter will silently write out fewer objects than the document
        // claims to hold.
        for (geometry, _) in self.scene.flatten() {
            let exists = match geometry {
                GeometryRef::Mesh(id) => self.mesh(id).is_some(),
                GeometryRef::PointCloud(id) => self.cloud(id).is_some(),
                GeometryRef::Brep(id) => self.brep(id).is_some(),
                // Curves and surfaces are addressed positionally by the readers
                // that produce them, so an id check would be meaningless.
                GeometryRef::Curve(_) | GeometryRef::Surface(_) => true,
            };
            if !exists {
                return Err(IronError::not_found(
                    "geometry referenced by the scene",
                    geometry.id(),
                ));
            }
        }
        Ok(())
    }

    /// A summary of what the document holds.
    pub fn statistics(&self) -> DocumentStatistics {
        DocumentStatistics {
            meshes: self.meshes.len(),
            point_clouds: self.clouds.len(),
            curves: self.curves.len(),
            surfaces: self.surfaces.len(),
            breps: self.breps.len(),
            materials: self.materials.len(),
            nodes: self.scene.len(),
            vertices: self.meshes.iter().map(Mesh::num_vertices).sum::<usize>()
                + self.clouds.iter().map(PointCloud::len).sum::<usize>(),
            faces: self.meshes.iter().map(Mesh::num_faces).sum(),
            unit: self.frame.unit.name(),
        }
    }
}

/// What a document contains, in numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct DocumentStatistics {
    pub meshes: usize,
    pub point_clouds: usize,
    pub curves: usize,
    pub surfaces: usize,
    pub breps: usize,
    pub materials: usize,
    pub nodes: usize,
    pub vertices: usize,
    pub faces: usize,
    pub unit: &'static str,
}

impl DocumentStatistics {
    pub fn summary(&self) -> String {
        format!(
            "{} mesh(es), {} cloud(s), {} b-rep(s): {} vertices, {} faces across {} node(s), in {}",
            self.meshes,
            self.point_clouds,
            self.breps,
            self.vertices,
            self.faces,
            self.nodes,
            self.unit
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives;
    use igc_core::{LengthUnit, Vec3};

    fn cube_document() -> Document<f64> {
        let mut doc = Document::new(CoordinateFrame::BLENDER);
        doc.add_mesh_node(primitives::box_mesh(Vec3::splat(2.0)), None)
            .unwrap();
        doc
    }

    #[test]
    fn a_fresh_document_validates_and_is_empty() {
        let doc = Document::<f64>::default();
        doc.validate().unwrap();
        assert!(doc.is_empty());
        assert!(doc.bounds().is_empty());
    }

    #[test]
    fn geometry_gets_distinct_ids() {
        let mut doc = Document::<f64>::default();
        let a = doc.add_mesh(primitives::box_mesh(Vec3::one()));
        let b = doc.add_mesh(primitives::box_mesh(Vec3::one()));
        assert_ne!(a, b);
        assert!(doc.mesh(a).is_some());
        assert!(doc.mesh(EntityId::new(999)).is_none());
    }

    #[test]
    fn bounds_are_taken_in_world_space_not_object_space() {
        let mut doc = Document::<f64>::default();
        let id = doc.add_mesh(primitives::box_mesh(Vec3::splat(1.0)));
        let mut node = Node::new("far");
        node.transform = igc_core::Transform::from_translation(Vec3::new(100.0, 0.0, 0.0));
        node.geometry.push(GeometryRef::Mesh(id));
        doc.scene.add(node, None).unwrap();

        let b = doc.bounds();
        assert!((b.max.x() - 100.5).abs() < 1e-12, "{b:?}");
    }

    #[test]
    fn unplaced_geometry_still_contributes_bounds() {
        // Otherwise an import that populated the arenas but not the scene looks
        // like an import that produced nothing at all.
        let mut doc = Document::<f64>::default();
        doc.add_mesh(primitives::box_mesh(Vec3::splat(4.0)));
        assert!(!doc.bounds().is_empty());
        assert!((doc.bounds().extents().x() - 4.0).abs() < 1e-12);
    }

    #[test]
    fn converting_the_frame_rescales_without_touching_vertices() {
        let mut doc = cube_document();
        let vertices_before = doc.meshes[0].positions.clone();

        doc.convert_frame(CoordinateFrame::UNREAL).unwrap();

        assert_eq!(
            doc.meshes[0].positions, vertices_before,
            "the conversion belongs on the scene, not in the buffers"
        );
        // A 2 m cube in Blender is a 200 cm cube in Unreal.
        assert!((doc.bounds().extents().x() - 200.0).abs() < 1e-9);
        assert_eq!(doc.frame, CoordinateFrame::UNREAL);
    }

    #[test]
    fn a_frame_conversion_is_recorded_and_mentions_the_winding_flip() {
        let mut doc = cube_document();
        doc.convert_frame(CoordinateFrame::UNREAL).unwrap();

        let entry = doc.provenance.last().unwrap();
        assert_eq!(entry.operation, "convert_frame");
        assert!(entry.detail.contains("centimetre"), "{}", entry.detail);
        assert!(
            entry.detail.contains("winding reversed"),
            "{}",
            entry.detail
        );
    }

    #[test]
    fn converting_to_the_same_frame_records_nothing() {
        let mut doc = cube_document();
        doc.convert_frame(CoordinateFrame::BLENDER).unwrap();
        assert!(doc.provenance.is_empty());
    }

    #[test]
    fn a_round_trip_through_two_frames_restores_the_original_size() {
        let mut doc = cube_document();
        let before = doc.bounds().extents().x();
        doc.convert_frame(CoordinateFrame::UNREAL).unwrap();
        doc.convert_frame(CoordinateFrame::BLENDER).unwrap();
        assert!((doc.bounds().extents().x() - before).abs() < 1e-9);
        assert_eq!(doc.provenance.len(), 2, "both steps are on the record");
    }

    #[test]
    fn an_invalid_target_frame_is_refused() {
        let mut doc = cube_document();
        let broken = CoordinateFrame {
            right: igc_core::Axis::XPos,
            up: igc_core::Axis::XNeg,
            forward: igc_core::Axis::YPos,
            unit: LengthUnit::Metre,
        };
        assert!(doc.convert_frame(broken).is_err());
        assert_eq!(doc.frame, CoordinateFrame::BLENDER, "unchanged on refusal");
    }

    #[test]
    fn a_scene_reference_to_missing_geometry_is_caught() {
        let mut doc = Document::<f64>::default();
        let mut node = Node::new("ghost");
        node.geometry.push(GeometryRef::Mesh(EntityId::new(42)));
        doc.scene.add(node, None).unwrap();

        let err = doc.validate().unwrap_err();
        assert!(err.to_string().contains("42"), "{err}");
    }

    #[test]
    fn statistics_describe_the_document() {
        let doc = cube_document();
        let s = doc.statistics();
        assert_eq!(s.meshes, 1);
        assert_eq!(s.vertices, 8);
        assert_eq!(s.faces, 12);
        assert_eq!(s.nodes, 1);
        assert!(s.summary().contains("metre"), "{}", s.summary());
    }
}
