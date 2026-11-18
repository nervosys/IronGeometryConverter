//! The scene graph: what geometry exists, where it is placed, and how it looks.

use iron_autodiff::Scalar;
use iron_core::{EntityId, IronError, Mat4, Result, Transform};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Which geometry arena a reference points into.
///
/// Geometry is referenced rather than owned by nodes, so that one mesh placed a
/// thousand times — bolts in an assembly, trees in a scene, a repeated PCB
/// footprint — is stored once. Every format worth supporting has this concept,
/// and an engine that inlined instances on import would turn a 2 MB assembly
/// into a 2 GB one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(tag = "kind", content = "id", rename_all = "snake_case")]
pub enum GeometryRef {
    Mesh(EntityId),
    PointCloud(EntityId),
    Curve(EntityId),
    Surface(EntityId),
    Brep(EntityId),
}

impl GeometryRef {
    pub fn id(self) -> EntityId {
        match self {
            Self::Mesh(id)
            | Self::PointCloud(id)
            | Self::Curve(id)
            | Self::Surface(id)
            | Self::Brep(id) => id,
        }
    }

    pub fn kind(self) -> &'static str {
        match self {
            Self::Mesh(_) => "mesh",
            Self::PointCloud(_) => "point_cloud",
            Self::Curve(_) => "curve",
            Self::Surface(_) => "surface",
            Self::Brep(_) => "brep",
        }
    }
}

/// A physically-based material.
///
/// The parameter set is metallic-roughness, because that is what glTF, USD,
/// Blender, Unreal and Isaac Sim all speak natively; anything else would need
/// converting at four of the five boundaries instead of one. Values are `f32`
/// and not part of the differentiable scalar family: appearance is not what this
/// engine optimises, and making colours differentiable would put them on the
/// tape of every geometric loss for no benefit.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Material {
    pub id: EntityId,
    pub name: String,
    /// Linear RGBA. Not sRGB — the conversion happens in the format readers,
    /// once, so that two files describing the same colour compare equal here.
    /// An alpha below 1 makes the material blended unless the `alpha_mode`
    /// extra says otherwise (`OPAQUE`, `MASK` with `alpha_cutoff`, or `BLEND`).
    pub base_color: [f32; 4],
    pub metallic: f32,
    pub roughness: f32,
    pub emissive: [f32; 3],
    /// Index of refraction, for formats that carry it.
    pub ior: f32,
    pub double_sided: bool,
    /// Texture references by slot name: `base_color`, `normal`, `roughness`,
    /// `metallic`, `metallic_roughness` (glTF's packed map: roughness in green,
    /// metalness in blue), `occlusion`, `emissive`.
    pub textures: BTreeMap<String, String>,
    /// Anything the source format carried that has no slot above.
    pub extras: BTreeMap<String, String>,
}

impl Default for Material {
    fn default() -> Self {
        Self {
            id: EntityId::NONE,
            name: String::new(),
            base_color: [0.8, 0.8, 0.8, 1.0],
            metallic: 0.0,
            roughness: 0.5,
            emissive: [0.0; 3],
            ior: 1.5,
            double_sided: false,
            textures: BTreeMap::new(),
            extras: BTreeMap::new(),
        }
    }
}

impl Material {
    pub fn named(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Self::default()
        }
    }
}

/// One node of the scene graph.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Node<S: Scalar = f64> {
    pub id: EntityId,
    pub name: String,
    /// Placement relative to the parent.
    pub transform: Transform<S>,
    pub parent: Option<usize>,
    pub children: Vec<usize>,
    /// Geometry attached here. A list rather than an option because CAD
    /// assemblies routinely attach several bodies to one placement, and USD
    /// prims can carry more than one.
    pub geometry: Vec<GeometryRef>,
    pub material: Option<EntityId>,
    /// Source-format data with no home elsewhere: part numbers, joint limits,
    /// physics flags, layer names. Preserved verbatim so a round trip through
    /// this engine does not silently strip what a pipeline downstream depends
    /// on.
    pub metadata: BTreeMap<String, String>,
    /// Whether the node is hidden. Carried rather than pruned, because a hidden
    /// construction body is still part of the document.
    pub visible: bool,
}

impl<S: Scalar> Node<S> {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            id: EntityId::NONE,
            name: name.into(),
            transform: Transform::identity(),
            parent: None,
            children: Vec::new(),
            geometry: Vec::new(),
            material: None,
            metadata: BTreeMap::new(),
            visible: true,
        }
    }
}

/// A tree of placements over shared geometry.
///
/// Stored as an arena with index links rather than boxed children. Two reasons:
/// a node can be reached in constant time by index, which is what the agent
/// interface and the C ABI both need; and the whole graph serialises as two flat
/// arrays, which chunks and memory-maps cleanly in `iron-store`.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Scene<S: Scalar = f64> {
    pub nodes: Vec<Node<S>>,
    pub roots: Vec<usize>,
}

impl<S: Scalar> Scene<S> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// Add a node, optionally under a parent. Returns its index.
    pub fn add(&mut self, node: Node<S>, parent: Option<usize>) -> Result<usize> {
        if let Some(p) = parent
            && p >= self.nodes.len()
        {
            return Err(IronError::not_found("node", p));
        }
        let index = self.nodes.len();
        let mut node = node;
        node.parent = parent;
        self.nodes.push(node);
        match parent {
            Some(p) => self.nodes[p].children.push(index),
            None => self.roots.push(index),
        }
        Ok(index)
    }

    pub fn get(&self, index: usize) -> Option<&Node<S>> {
        self.nodes.get(index)
    }

    pub fn get_mut(&mut self, index: usize) -> Option<&mut Node<S>> {
        self.nodes.get_mut(index)
    }

    pub fn find_by_name(&self, name: &str) -> Option<usize> {
        self.nodes.iter().position(|n| n.name == name)
    }

    /// The accumulated transform from the root down to `index`.
    ///
    /// Walks up to the root rather than caching. Caching would be faster and
    /// would need invalidating on every edit; the walk is `O(depth)`, and scene
    /// depth is small in every format this engine reads.
    pub fn world_transform(&self, index: usize) -> Mat4<S> {
        let mut chain = Vec::new();
        let mut cursor = Some(index);
        let mut guard = 0;
        while let Some(i) = cursor {
            // A malformed graph — from a hand-edited file or a buggy importer —
            // could contain a cycle. Bounding the walk turns that into a wrong
            // transform rather than a hang.
            guard += 1;
            if guard > self.nodes.len() + 1 {
                break;
            }
            chain.push(i);
            cursor = self.nodes[i].parent;
        }

        let mut m = Mat4::identity();
        for i in chain.into_iter().rev() {
            m = m * self.nodes[i].transform.to_mat4();
        }
        m
    }

    /// Every geometry reference in the scene, with its world placement.
    ///
    /// The form an exporter to a flat format wants: STL, PLY and OBJ have no
    /// concept of instancing, so the placements have to be baked, and doing it
    /// here means each writer does not reimplement the traversal.
    pub fn flatten(&self) -> Vec<(GeometryRef, Mat4<S>)> {
        let mut out = Vec::new();
        for index in 0..self.nodes.len() {
            let node = &self.nodes[index];
            if node.geometry.is_empty() {
                continue;
            }
            let m = self.world_transform(index);
            for g in &node.geometry {
                out.push((*g, m));
            }
        }
        out
    }

    /// Visit every node depth-first from the roots, with its depth.
    pub fn walk(&self) -> Vec<(usize, usize)> {
        let mut out = Vec::new();
        let mut stack: Vec<(usize, usize)> = self.roots.iter().rev().map(|r| (*r, 0)).collect();
        let mut visited = vec![false; self.nodes.len()];

        while let Some((index, depth)) = stack.pop() {
            if visited[index] {
                continue;
            }
            visited[index] = true;
            out.push((index, depth));
            for child in self.nodes[index].children.iter().rev() {
                stack.push((*child, depth + 1));
            }
        }
        out
    }

    /// Check that the graph is a forest with consistent parent and child links.
    pub fn validate(&self) -> Result<()> {
        for (i, node) in self.nodes.iter().enumerate() {
            if let Some(p) = node.parent {
                if p >= self.nodes.len() {
                    return Err(IronError::invalid_geometry(format!(
                        "node {i} names parent {p}, which does not exist"
                    )));
                }
                if !self.nodes[p].children.contains(&i) {
                    return Err(IronError::invalid_geometry(format!(
                        "node {i} claims parent {p}, but {p} does not list it as a child"
                    )));
                }
            } else if !self.roots.contains(&i) {
                return Err(IronError::invalid_geometry(format!(
                    "node {i} has no parent but is not a root"
                )));
            }
            for c in &node.children {
                if *c >= self.nodes.len() {
                    return Err(IronError::invalid_geometry(format!(
                        "node {i} names child {c}, which does not exist"
                    )));
                }
            }
        }

        // Every node must be reachable from a root exactly once; anything else
        // is a cycle or a detached subtree, either of which makes
        // `world_transform` meaningless.
        if self.walk().len() != self.nodes.len() {
            return Err(IronError::invalid_geometry(
                "some nodes are unreachable from any root, which means the graph contains a cycle or a detached subtree",
            ));
        }
        Ok(())
    }

    /// Multiply the whole scene by a matrix, by transforming the roots.
    ///
    /// This is how a unit or coordinate-frame conversion is applied to an entire
    /// document without touching a single vertex — which matters when the
    /// vertices are in a chunk store and the scene is 400 bytes.
    pub fn transform_roots(&mut self, m: &Mat4<S>) {
        let outer = Transform::from_mat4(m);
        for root in self.roots.clone() {
            self.nodes[root].transform = self.nodes[root].transform.then(&outer);
        }
    }
}

/// A scene holding a single piece of geometry at the origin.
///
/// The common case for the flat formats — an STL file is one mesh with no
/// hierarchy — and worth a constructor so importers do not each hand-roll it.
pub fn single_geometry_scene<S: Scalar>(name: &str, geometry: GeometryRef) -> Scene<S> {
    let mut scene = Scene::new();
    let mut node = Node::new(name);
    node.geometry.push(geometry);
    let _ = scene.add(node, None);
    scene
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_core::{Quat, Vec3};

    fn child_of(scene: &mut Scene<f64>, name: &str, parent: Option<usize>, t: Vec3<f64>) -> usize {
        let mut n = Node::new(name);
        n.transform = Transform::from_translation(t);
        scene.add(n, parent).unwrap()
    }

    #[test]
    fn world_transform_accumulates_down_the_chain() {
        let mut scene = Scene::<f64>::new();
        let a = child_of(&mut scene, "a", None, Vec3::new(1.0, 0.0, 0.0));
        let b = child_of(&mut scene, "b", Some(a), Vec3::new(0.0, 2.0, 0.0));
        let c = child_of(&mut scene, "c", Some(b), Vec3::new(0.0, 0.0, 3.0));

        let p = scene.world_transform(c).transform_point(Vec3::zero());
        assert_eq!(p, Vec3::new(1.0, 2.0, 3.0));
    }

    #[test]
    fn a_parent_rotation_applies_to_its_children() {
        let mut scene = Scene::<f64>::new();
        let mut parent = Node::new("parent");
        parent.transform = Transform::from_rotation(Quat::from_axis_angle(
            Vec3::unit_z(),
            std::f64::consts::FRAC_PI_2,
        ));
        let p = scene.add(parent, None).unwrap();
        let child = child_of(&mut scene, "child", Some(p), Vec3::new(1.0, 0.0, 0.0));

        let world = scene.world_transform(child).transform_point(Vec3::zero());
        assert!((world - Vec3::unit_y()).length() < 1e-12, "{world:?}");
    }

    #[test]
    fn instancing_stores_geometry_once_and_places_it_many_times() {
        let mut scene = Scene::<f64>::new();
        let mesh = GeometryRef::Mesh(EntityId::new(7));
        for i in 0..3 {
            let mut n = Node::new(format!("bolt{i}"));
            n.transform = Transform::from_translation(Vec3::new(i as f64, 0.0, 0.0));
            n.geometry.push(mesh);
            scene.add(n, None).unwrap();
        }

        let flat = scene.flatten();
        assert_eq!(flat.len(), 3);
        assert!(flat.iter().all(|(g, _)| *g == mesh), "one shared geometry");
        assert_eq!(
            flat[2].1.transform_point(Vec3::zero()),
            Vec3::new(2.0, 0.0, 0.0)
        );
    }

    #[test]
    fn walk_visits_every_node_depth_first() {
        let mut scene = Scene::<f64>::new();
        let a = child_of(&mut scene, "a", None, Vec3::zero());
        let b = child_of(&mut scene, "b", Some(a), Vec3::zero());
        let _c = child_of(&mut scene, "c", Some(b), Vec3::zero());
        let _d = child_of(&mut scene, "d", Some(a), Vec3::zero());

        let names: Vec<&str> = scene
            .walk()
            .iter()
            .map(|(i, _)| scene.nodes[*i].name.as_str())
            .collect();
        assert_eq!(names, vec!["a", "b", "c", "d"]);
        assert_eq!(scene.walk()[2].1, 2, "c is two levels deep");
    }

    #[test]
    fn a_cycle_is_reported_rather_than_hanging() {
        let mut scene = Scene::<f64>::new();
        let a = child_of(&mut scene, "a", None, Vec3::zero());
        let b = child_of(&mut scene, "b", Some(a), Vec3::zero());
        // Forge a cycle the constructors cannot produce.
        scene.nodes[a].parent = Some(b);
        scene.nodes[b].children.push(a);
        scene.roots.clear();

        assert!(scene.validate().is_err());
        // And the transform walk terminates instead of looping forever.
        let _ = scene.world_transform(a);
    }

    #[test]
    fn a_dangling_parent_reference_is_rejected() {
        let mut scene = Scene::<f64>::new();
        let a = child_of(&mut scene, "a", None, Vec3::zero());
        scene.nodes[a].parent = Some(99);
        let err = scene.validate().unwrap_err();
        assert!(err.to_string().contains("does not exist"), "{err}");
    }

    #[test]
    fn adding_under_a_nonexistent_parent_is_refused() {
        let mut scene = Scene::<f64>::new();
        assert!(scene.add(Node::new("orphan"), Some(5)).is_err());
    }

    #[test]
    fn transforming_the_roots_moves_the_whole_scene_without_touching_geometry() {
        let mut scene = Scene::<f64>::new();
        let a = child_of(&mut scene, "a", None, Vec3::new(1.0, 0.0, 0.0));
        let child = child_of(&mut scene, "child", Some(a), Vec3::new(0.0, 1.0, 0.0));

        scene.transform_roots(&Mat4::from_scale(Vec3::splat(100.0)));

        let world = scene.world_transform(child).transform_point(Vec3::zero());
        assert!(
            (world - Vec3::new(100.0, 100.0, 0.0)).length() < 1e-9,
            "{world:?}"
        );
        scene.validate().unwrap();
    }

    #[test]
    fn a_valid_scene_validates() {
        let mut scene = Scene::<f64>::new();
        let a = child_of(&mut scene, "a", None, Vec3::zero());
        let _ = child_of(&mut scene, "b", Some(a), Vec3::zero());
        scene.validate().unwrap();
    }
}
