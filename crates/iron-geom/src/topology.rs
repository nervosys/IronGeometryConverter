//! Derived connectivity: edges, adjacency, manifoldness and components.
//!
//! ## Why this is computed rather than stored
//!
//! A half-edge structure is roughly six times the size of the index buffer it
//! describes, and every edit invalidates it. Storing one inside [`Mesh`] would
//! mean either rebuilding it constantly or letting it go stale — and a stale
//! adjacency structure does not fail loudly, it reports neighbours that no
//! longer exist.
//!
//! So [`Adjacency`] is built on demand, from an immutable borrow, and dropped.
//! It cannot outlive the mesh state it describes, and the cost is paid only by
//! the operations that need it.
//!
//! ## What the diagnostics are for
//!
//! Every downstream consumer this engine feeds has a different idea of what
//! "valid" means. A renderer will draw anything. A physics engine needs a closed
//! volume to compute mass from. An FEA mesher needs manifold, consistently
//! oriented boundaries. A 3D printer's slicer needs watertightness and will
//! produce silent garbage without it.
//!
//! Rather than pick one definition, this module measures each property
//! separately, so an operation can state its own precondition and an agent can
//! be told exactly which one failed.
//!
//! [`Mesh`]: crate::Mesh

use crate::mesh::Mesh;
use iron_autodiff::Scalar;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// An undirected edge, identified by its endpoints in ascending order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct Edge {
    pub a: u32,
    pub b: u32,
}

impl Edge {
    /// Canonical form: the same two vertices always produce the same key,
    /// whichever order the two adjacent faces happened to list them in.
    pub fn new(a: u32, b: u32) -> Self {
        if a <= b { Self { a, b } } else { Self { a: b, b: a } }
    }

    pub fn contains(&self, v: u32) -> bool {
        self.a == v || self.b == v
    }
}

/// How a face uses an edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EdgeUse {
    pub face: u32,
    /// Whether the face traverses the edge from `a` to `b`.
    ///
    /// Two faces sharing an edge and traversing it in the *same* direction have
    /// inconsistent winding — one of them is inside-out relative to the other.
    /// This flag is what makes that detectable.
    pub forward: bool,
}

/// Connectivity derived from a mesh's index buffer.
#[derive(Debug, Clone, Default)]
pub struct Adjacency {
    edges: HashMap<Edge, Vec<EdgeUse>>,
    vertex_faces: Vec<Vec<u32>>,
    /// Neighbouring vertices, sorted, per vertex.
    ///
    /// Materialised at build time rather than searched for on demand. Deriving
    /// it per query means scanning every edge, which is `O(E)` per vertex and
    /// `O(V·E)` to visit them all — and visiting them all is exactly what a
    /// Laplacian does, once per iteration, inside an optimisation loop. Storing
    /// it costs one pass and turns that inner loop into a lookup.
    vertex_neighbors: Vec<Vec<u32>>,
}

impl Adjacency {
    /// Build the connectivity of `mesh`.
    pub fn build<S: Scalar>(mesh: &Mesh<S>) -> Self {
        let mut edges: HashMap<Edge, Vec<EdgeUse>> = HashMap::new();
        let mut vertex_faces = vec![Vec::new(); mesh.num_vertices()];

        for f in 0..mesh.num_faces() {
            let corners = mesh.face(f);
            for (k, v) in corners.iter().enumerate() {
                let w = corners[(k + 1) % corners.len()];
                // A face's own repeated vertex produces a zero-length edge that
                // belongs to no boundary; skipping it keeps degenerate faces from
                // being reported as holes.
                if *v != w {
                    edges
                        .entry(Edge::new(*v, w))
                        .or_default()
                        .push(EdgeUse {
                            face: f as u32,
                            forward: *v < w,
                        });
                }
                if let Some(list) = vertex_faces.get_mut(*v as usize) {
                    if list.last() != Some(&(f as u32)) {
                        list.push(f as u32);
                    }
                }
            }
        }

        let mut vertex_neighbors = vec![Vec::new(); mesh.num_vertices()];
        for edge in edges.keys() {
            if let Some(list) = vertex_neighbors.get_mut(edge.a as usize) {
                list.push(edge.b);
            }
            if let Some(list) = vertex_neighbors.get_mut(edge.b as usize) {
                list.push(edge.a);
            }
        }
        // Sorted so that anything built on this — smoothing weights, Laplacian
        // assembly — produces identical results run to run, whatever order the
        // edge map happened to iterate in.
        for list in &mut vertex_neighbors {
            list.sort_unstable();
            list.dedup();
        }

        Self {
            edges,
            vertex_faces,
            vertex_neighbors,
        }
    }

    pub fn edge_count(&self) -> usize {
        self.edges.len()
    }

    pub fn edges(&self) -> impl Iterator<Item = (&Edge, &[EdgeUse])> {
        self.edges.iter().map(|(e, u)| (e, u.as_slice()))
    }

    /// Faces touching a vertex.
    pub fn faces_around_vertex(&self, v: u32) -> &[u32] {
        self.vertex_faces
            .get(v as usize)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }

    /// Vertices joined to `v` by an edge, in ascending order.
    pub fn neighbors(&self, v: u32) -> &[u32] {
        self.vertex_neighbors
            .get(v as usize)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }

    /// Edges used by exactly one face: the mesh's boundary.
    pub fn boundary_edges(&self) -> Vec<Edge> {
        let mut out: Vec<Edge> = self
            .edges
            .iter()
            .filter(|(_, uses)| uses.len() == 1)
            .map(|(e, _)| *e)
            .collect();
        out.sort_unstable();
        out
    }

    pub fn boundary_edge_count(&self) -> usize {
        self.edges.values().filter(|u| u.len() == 1).count()
    }

    /// Edges used by three or more faces, where the surface branches.
    ///
    /// Legal in a CAD assembly and in a T-junction shell; fatal to anything
    /// that needs to decide which side is "inside", which is every solid
    /// operation, every slicer and every mass-properties computation.
    pub fn non_manifold_edges(&self) -> Vec<Edge> {
        let mut out: Vec<Edge> = self
            .edges
            .iter()
            .filter(|(_, uses)| uses.len() > 2)
            .map(|(e, _)| *e)
            .collect();
        out.sort_unstable();
        out
    }

    /// Shared edges whose two faces traverse them the same way.
    pub fn inconsistently_wound_edges(&self) -> Vec<Edge> {
        let mut out: Vec<Edge> = self
            .edges
            .iter()
            .filter(|(_, uses)| uses.len() == 2 && uses[0].forward == uses[1].forward)
            .map(|(e, _)| *e)
            .collect();
        out.sort_unstable();
        out
    }

    /// Every edge has exactly two faces.
    pub fn is_closed(&self) -> bool {
        self.edges.values().all(|u| u.len() == 2)
    }

    /// Every edge has one or two faces.
    pub fn is_edge_manifold(&self) -> bool {
        self.edges.values().all(|u| u.len() <= 2)
    }

    /// Closed, manifold and consistently wound — watertight in the sense a
    /// slicer or a physics engine means it.
    pub fn is_watertight(&self) -> bool {
        self.is_closed() && self.is_edge_manifold() && self.inconsistently_wound_edges().is_empty()
    }

    /// Group faces into connected components, by shared edges.
    ///
    /// Returns a component index per face. Used to split a multi-body import
    /// into the separate parts it actually contains — an STL of an assembly is
    /// one mesh as far as the file is concerned, and several bodies as far as
    /// anything downstream is concerned.
    pub fn face_components<S: Scalar>(&self, mesh: &Mesh<S>) -> Vec<u32> {
        let n = mesh.num_faces();
        let mut component = vec![u32::MAX; n];
        let mut next = 0u32;

        // Face-to-face links, via each shared edge.
        let mut links: Vec<Vec<u32>> = vec![Vec::new(); n];
        for uses in self.edges.values() {
            for (i, a) in uses.iter().enumerate() {
                for b in &uses[i + 1..] {
                    links[a.face as usize].push(b.face);
                    links[b.face as usize].push(a.face);
                }
            }
        }

        let mut stack = Vec::new();
        for seed in 0..n {
            if component[seed] != u32::MAX {
                continue;
            }
            component[seed] = next;
            stack.push(seed as u32);
            while let Some(f) = stack.pop() {
                for g in &links[f as usize] {
                    if component[*g as usize] == u32::MAX {
                        component[*g as usize] = next;
                        stack.push(*g);
                    }
                }
            }
            next += 1;
        }
        component
    }

    pub fn component_count<S: Scalar>(&self, mesh: &Mesh<S>) -> usize {
        self.face_components(mesh)
            .iter()
            .copied()
            .max()
            .map_or(0, |m| m as usize + 1)
    }

    /// `V - E + F`.
    ///
    /// For a closed, manifold surface this determines the genus, and so is a
    /// cheap check that a mesh is the shape it is supposed to be: a bracket that
    /// should have two bolt holes and reports genus 3 has an extra tunnel
    /// somewhere, which is a defect no amount of visual inspection reliably
    /// finds.
    pub fn euler_characteristic<S: Scalar>(&self, mesh: &Mesh<S>) -> i64 {
        mesh.num_vertices() as i64 - self.edge_count() as i64 + mesh.num_faces() as i64
    }

    /// Genus of a closed, manifold, connected surface, or `None` if it is not
    /// one — in which case the number would be meaningless.
    pub fn genus<S: Scalar>(&self, mesh: &Mesh<S>) -> Option<i64> {
        if !self.is_watertight() || self.component_count(mesh) != 1 {
            return None;
        }
        let chi = self.euler_characteristic(mesh);
        // chi = 2 - 2g for a connected orientable closed surface.
        if (2 - chi) % 2 != 0 {
            return None;
        }
        Some((2 - chi) / 2)
    }

    /// A complete structural report.
    pub fn report<S: Scalar>(&self, mesh: &Mesh<S>) -> TopologyReport {
        TopologyReport {
            vertices: mesh.num_vertices(),
            faces: mesh.num_faces(),
            edges: self.edge_count(),
            boundary_edges: self.boundary_edge_count(),
            non_manifold_edges: self.non_manifold_edges().len(),
            inconsistent_edges: self.inconsistently_wound_edges().len(),
            components: self.component_count(mesh),
            euler_characteristic: self.euler_characteristic(mesh),
            genus: self.genus(mesh),
        }
    }
}

/// What is structurally true of a mesh.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct TopologyReport {
    pub vertices: usize,
    pub faces: usize,
    pub edges: usize,
    pub boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub inconsistent_edges: usize,
    pub components: usize,
    pub euler_characteristic: i64,
    pub genus: Option<i64>,
}

impl TopologyReport {
    pub fn is_watertight(&self) -> bool {
        self.boundary_edges == 0 && self.non_manifold_edges == 0 && self.inconsistent_edges == 0
    }

    /// A one-line summary naming the first problem found, or confirming there
    /// is none. Written to be read by an agent deciding what to do next.
    pub fn summary(&self) -> String {
        if self.non_manifold_edges > 0 {
            format!(
                "{} non-manifold edge(s): the surface branches, so inside and outside are undefined",
                self.non_manifold_edges
            )
        } else if self.inconsistent_edges > 0 {
            format!(
                "{} edge(s) with inconsistent winding: some faces are inside-out relative to their neighbours",
                self.inconsistent_edges
            )
        } else if self.boundary_edges > 0 {
            format!(
                "{} boundary edge(s): the surface is open, so it encloses no volume",
                self.boundary_edges
            )
        } else {
            let genus = match self.genus {
                Some(0) => " and topologically a sphere".to_string(),
                Some(g) => format!(" and has genus {g}"),
                None => String::new(),
            };
            format!(
                "watertight: {} vertices, {} faces, {} component(s){genus}",
                self.vertices, self.faces, self.components
            )
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives;
    use iron_core::Vec3;

    #[test]
    fn a_cube_is_watertight_and_a_sphere_topologically() {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let adj = Adjacency::build(&cube);
        let report = adj.report(&cube);

        assert!(report.is_watertight());
        assert_eq!(report.components, 1);
        assert_eq!(report.euler_characteristic, 2);
        assert_eq!(report.genus, Some(0));
        assert!(report.summary().contains("sphere"), "{}", report.summary());
    }

    #[test]
    fn a_torus_has_genus_one() {
        let torus = primitives::torus_mesh::<f64>(2.0, 0.5, 16, 8);
        let adj = Adjacency::build(&torus);
        let report = adj.report(&torus);

        assert!(report.is_watertight(), "{}", report.summary());
        assert_eq!(report.euler_characteristic, 0);
        assert_eq!(report.genus, Some(1));
    }

    #[test]
    fn an_open_mesh_reports_its_boundary() {
        let mut open = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        open.indices.truncate(open.indices.len() - 3);

        let report = Adjacency::build(&open).report(&open);
        assert!(!report.is_watertight());
        assert_eq!(report.boundary_edges, 3);
        assert_eq!(report.genus, None, "genus is meaningless for an open mesh");
        assert!(report.summary().contains("open"), "{}", report.summary());
    }

    #[test]
    fn a_flipped_face_is_detected_as_inconsistent_winding() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        // Reverse one triangle only.
        cube.indices.swap(0, 1);

        let report = Adjacency::build(&cube).report(&cube);
        assert!(report.inconsistent_edges > 0);
        assert!(!report.is_watertight());
        assert!(
            report.summary().contains("inside-out"),
            "{}",
            report.summary()
        );
    }

    #[test]
    fn a_branching_surface_is_non_manifold() {
        // Three triangles sharing one edge — the classic T-junction.
        let m = crate::Mesh::<f64>::from_triangles(
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(0.0, -1.0, 0.0),
            ],
            vec![0, 1, 2, 0, 1, 3, 0, 1, 4],
        );
        let adj = Adjacency::build(&m);
        assert!(!adj.is_edge_manifold());
        assert_eq!(adj.non_manifold_edges().len(), 1);
        assert!(
            adj.report(&m).summary().contains("branches"),
            "{}",
            adj.report(&m).summary()
        );
    }

    #[test]
    fn two_disjoint_solids_are_two_components() {
        let mut a = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let mut b = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        for p in &mut b.positions {
            *p += Vec3::new(10.0, 0.0, 0.0);
        }
        a.append(&b);

        let adj = Adjacency::build(&a);
        assert_eq!(adj.component_count(&a), 2);
        assert!(adj.is_watertight());
        // Two spheres: chi = 4.
        assert_eq!(adj.euler_characteristic(&a), 4);
        assert_eq!(adj.genus(&a), None, "genus needs a single component");
    }

    #[test]
    fn neighbors_are_returned_in_a_deterministic_order() {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let adj = Adjacency::build(&cube);
        let first = adj.neighbors(0);
        assert!(!first.is_empty());
        assert!(first.windows(2).all(|w| w[0] < w[1]), "{first:?}");
        assert_eq!(adj.neighbors(0), first);
    }
}
