//! Spatial partitioning into independently loadable tiles.
//!
//! ## What makes a chunk streamable
//!
//! Splitting a vertex buffer into blocks is easy and useless: a face in block 40
//! can reference a vertex in block 3, so nothing can be drawn until everything
//! is resident. That is chunking for storage, not for streaming.
//!
//! A tile here is instead *self-contained*. Faces are partitioned by position,
//! each tile carries its own copy of the vertices its faces use, and the indices
//! are local to the tile. One tile can be fetched, decoded and rendered — or
//! meshed, or sliced, or collided against — with nothing else present. That is
//! the property 3D Tiles, Nanite clusters and every out-of-core renderer are
//! built on, and it is worth the one cost it imposes: vertices on a tile
//! boundary are duplicated into each tile that touches them.
//!
//! ## The boundary duplication, stated plainly
//!
//! Duplication is bounded by the surface area of the cuts, so it falls as tiles
//! get larger and rises as they get smaller. For the tile sizes this module
//! targets — tens of thousands of faces — it is a few per cent. It also means a
//! tiled model is **not** vertex-identical to its source, and welding it back
//! together is a real operation rather than a concatenation, which is why
//! [`TileSet::reassemble`] exists and says what it does.

use igc_autodiff::Scalar;
use igc_core::{Aabb3, IronError, Result, Vec3};
use igc_geom::Mesh;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// One independently loadable piece of a model.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Tile<S: Scalar = f64> {
    /// Where this tile sits in the octree, as a path of child indices from the
    /// root. The empty path is the root itself.
    pub path: Vec<u8>,
    /// Bounds of the geometry actually in the tile, which is tighter than the
    /// octree cell that produced it.
    pub bounds: Aabb3<S>,
    /// A complete, self-contained mesh.
    pub mesh: Mesh<S>,
}

impl<S: Scalar> Tile<S> {
    /// Depth in the tree. Used as the level-of-detail index.
    pub fn depth(&self) -> usize {
        self.path.len()
    }

    /// A stable name, for use as a filename or a cache key.
    pub fn name(&self) -> String {
        if self.path.is_empty() {
            "root".to_string()
        } else {
            self.path
                .iter()
                .map(|c| c.to_string())
                .collect::<Vec<_>>()
                .join("-")
        }
    }
}

/// A model split into tiles.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TileSet<S: Scalar = f64> {
    pub tiles: Vec<Tile<S>>,
    /// Bounds of the whole model, before splitting.
    pub bounds: Aabb3<S>,
    pub source_vertices: usize,
    pub source_faces: usize,
}

impl<S: Scalar> TileSet<S> {
    pub fn len(&self) -> usize {
        self.tiles.len()
    }

    pub fn is_empty(&self) -> bool {
        self.tiles.is_empty()
    }

    pub fn total_faces(&self) -> usize {
        self.tiles.iter().map(|t| t.mesh.num_faces()).sum()
    }

    pub fn total_vertices(&self) -> usize {
        self.tiles.iter().map(|t| t.mesh.num_vertices()).sum()
    }

    /// How many vertices the split added, as a fraction of the original.
    ///
    /// The number to look at when choosing a tile size. It is reported rather
    /// than merely bounded because the right trade depends on what the tiles are
    /// for: a renderer will accept 5% duplication for responsiveness, an archive
    /// format will not.
    pub fn duplication_ratio(&self) -> f64 {
        if self.source_vertices == 0 {
            return 0.0;
        }
        (self.total_vertices() as f64 - self.source_vertices as f64) / self.source_vertices as f64
    }

    /// Tiles whose bounds intersect a query box.
    ///
    /// The whole point of tiling: a viewer, a slicer or a collision query
    /// touches a fraction of a model and should fetch a fraction of it.
    pub fn intersecting(&self, query: &Aabb3<S>) -> Vec<&Tile<S>> {
        self.tiles
            .iter()
            .filter(|t| t.bounds.intersects(query))
            .collect()
    }

    /// Concatenate every tile back into one mesh.
    ///
    /// The result is geometrically identical to the source and *topologically*
    /// coarser: vertices duplicated across tile boundaries stay duplicated, so
    /// what was one closed surface comes back as a set of shells that meet
    /// without sharing vertices. Welding them is a separate operation with a
    /// tolerance, because deciding which near-coincident vertices were once the
    /// same one is a judgement, not a lookup.
    pub fn reassemble(&self) -> Mesh<S> {
        let mut out = Mesh::new();
        for tile in &self.tiles {
            out.append(&tile.mesh);
        }
        out
    }
}

/// Split a mesh into self-contained tiles by recursive octree subdivision.
///
/// Faces are assigned by their centroid, so every face lands in exactly one
/// tile and no face is split. A cell holding more than `max_faces` is divided
/// into eight; a cell that cannot be divided usefully — because its faces all
/// share a centroid, or the depth limit is reached — is emitted oversized
/// rather than recursed into forever.
pub fn partition<S: Scalar>(
    mesh: &Mesh<S>,
    max_faces: usize,
    max_depth: usize,
) -> Result<TileSet<S>> {
    if max_faces == 0 {
        return Err(IronError::invalid_parameter(
            "max_faces",
            "a tile must be allowed at least one face",
        ));
    }

    let bounds = mesh.bounds();
    let centroids: Vec<Vec3<f64>> = (0..mesh.num_faces())
        .map(|f| {
            let corners = mesh.face(f);
            let sum: Vec3<f64> = corners
                .iter()
                .map(|i| mesh.position(*i).to_f64())
                .fold(Vec3::zero(), |a, b| a + b);
            sum / corners.len() as f64
        })
        .collect();

    let mut tiles = Vec::new();
    let all: Vec<u32> = (0..mesh.num_faces() as u32).collect();
    subdivide(
        mesh,
        &centroids,
        &bounds.to_f64(),
        all,
        Vec::new(),
        max_faces,
        max_depth,
        &mut tiles,
    );

    // Deterministic order, so the same mesh always tiles the same way — which
    // is what makes tile chunk hashes stable across runs and machines.
    tiles.sort_by(|a: &Tile<S>, b: &Tile<S>| a.path.cmp(&b.path));

    Ok(TileSet {
        bounds,
        source_vertices: mesh.num_vertices(),
        source_faces: mesh.num_faces(),
        tiles,
    })
}

#[allow(clippy::too_many_arguments)]
fn subdivide<S: Scalar>(
    mesh: &Mesh<S>,
    centroids: &[Vec3<f64>],
    cell: &Aabb3<f64>,
    faces: Vec<u32>,
    path: Vec<u8>,
    max_faces: usize,
    max_depth: usize,
    out: &mut Vec<Tile<S>>,
) {
    if faces.is_empty() {
        return;
    }
    if faces.len() <= max_faces || path.len() >= max_depth {
        out.push(extract_tile(mesh, &faces, path));
        return;
    }

    let mid = cell.center();
    let mut buckets: [Vec<u32>; 8] = Default::default();
    for f in &faces {
        let c = centroids[*f as usize];
        let octant = (c.x() >= mid.x()) as usize
            | ((c.y() >= mid.y()) as usize) << 1
            | ((c.z() >= mid.z()) as usize) << 2;
        buckets[octant].push(*f);
    }

    // If every face landed in one octant the split achieved nothing, and
    // recursing would repeat that forever. Emit the cell as it stands.
    if buckets.iter().any(|b| b.len() == faces.len()) {
        out.push(extract_tile(mesh, &faces, path));
        return;
    }

    for (octant, bucket) in buckets.into_iter().enumerate() {
        if bucket.is_empty() {
            continue;
        }
        let child = octant_bounds(cell, octant);
        let mut child_path = path.clone();
        child_path.push(octant as u8);
        subdivide(
            mesh, centroids, &child, bucket, child_path, max_faces, max_depth, out,
        );
    }
}

fn octant_bounds(cell: &Aabb3<f64>, octant: usize) -> Aabb3<f64> {
    let mid = cell.center();
    let mut lo = cell.min;
    let mut hi = cell.max;
    for axis in 0..3 {
        if octant & (1 << axis) == 0 {
            hi.c[axis] = mid.c[axis];
        } else {
            lo.c[axis] = mid.c[axis];
        }
    }
    Aabb3::new(lo, hi)
}

/// Build a self-contained mesh from a subset of faces.
fn extract_tile<S: Scalar>(mesh: &Mesh<S>, faces: &[u32], path: Vec<u8>) -> Tile<S> {
    let mut remap: HashMap<u32, u32> = HashMap::new();
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    let mut sizes = Vec::new();

    for f in faces {
        let corners = mesh.face(*f as usize);
        sizes.push(corners.len() as u32);
        for i in corners {
            let local = *remap.entry(*i).or_insert_with(|| {
                positions.push(mesh.position(*i));
                (positions.len() - 1) as u32
            });
            indices.push(local);
        }
    }

    let mut tile_mesh = if sizes.iter().all(|s| *s == 3) {
        Mesh::from_triangles(positions, indices)
    } else {
        Mesh::from_polygons(positions, indices, &sizes)
    };
    tile_mesh.name = if path.is_empty() {
        "tile-root".to_string()
    } else {
        format!(
            "tile-{}",
            path.iter()
                .map(|c| c.to_string())
                .collect::<Vec<_>>()
                .join("-")
        )
    };

    Tile {
        bounds: tile_mesh.bounds(),
        path,
        mesh: tile_mesh,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_geom::primitives;

    fn grid_mesh(n: usize) -> Mesh<f64> {
        primitives::plane_mesh::<f64>(100.0, 100.0, n, n)
    }

    #[test]
    fn every_tile_is_independently_valid() {
        let mesh = grid_mesh(20);
        let tiles = partition(&mesh, 64, 8).unwrap();

        assert!(tiles.len() > 1, "a 800-face mesh should split");
        for tile in &tiles.tiles {
            tile.mesh.validate().unwrap();
            assert!(tile.mesh.num_faces() > 0);
            // Self-contained: no index reaches outside the tile's own vertices.
            let n = tile.mesh.num_vertices() as u32;
            assert!(tile.mesh.indices.iter().all(|i| *i < n));
        }
    }

    #[test]
    fn partitioning_preserves_every_face_and_the_total_area() {
        let mesh = grid_mesh(16);
        let tiles = partition(&mesh, 32, 8).unwrap();

        assert_eq!(tiles.total_faces(), mesh.num_faces());
        let area: f64 = tiles.tiles.iter().map(|t| t.mesh.surface_area()).sum();
        assert!((area - mesh.surface_area()).abs() < 1e-9);
    }

    #[test]
    fn reassembly_reproduces_the_geometry_but_not_the_topology() {
        let mesh = primitives::sphere_mesh::<f64>(1.0, 24, 12);
        let tiles = partition(&mesh, 16, 8).unwrap();
        let back = tiles.reassemble();

        assert_eq!(back.num_faces(), mesh.num_faces());
        assert!((back.surface_area() - mesh.surface_area()).abs() < 1e-9);
        // The documented cost: boundary vertices are duplicated, so the
        // reassembled mesh has more of them and is no longer closed.
        assert!(back.num_vertices() > mesh.num_vertices());
        assert!(!igc_geom::Adjacency::build(&back).is_closed());
    }

    #[test]
    fn duplication_falls_as_tiles_grow() {
        let mesh = grid_mesh(24);
        let small = partition(&mesh, 16, 10).unwrap();
        let large = partition(&mesh, 256, 10).unwrap();

        assert!(
            large.duplication_ratio() < small.duplication_ratio(),
            "small {} vs large {}",
            small.duplication_ratio(),
            large.duplication_ratio()
        );
        assert!(large.duplication_ratio() >= 0.0);
    }

    #[test]
    fn a_spatial_query_touches_only_nearby_tiles() {
        let mesh = grid_mesh(20);
        let tiles = partition(&mesh, 32, 8).unwrap();

        // A small box in one corner of a 100x100 plane.
        let corner = Aabb3::new(Vec3::new(-50.0, -1.0, -50.0), Vec3::new(-40.0, 1.0, -40.0));
        let hit = tiles.intersecting(&corner);

        assert!(!hit.is_empty(), "the corner must be covered");
        assert!(
            hit.len() < tiles.len(),
            "and a corner query must not fetch the whole model"
        );
    }

    #[test]
    fn tiling_is_deterministic() {
        let mesh = grid_mesh(12);
        let a = partition(&mesh, 24, 8).unwrap();
        let b = partition(&mesh, 24, 8).unwrap();
        assert_eq!(a, b, "tile hashes depend on this being stable");
    }

    #[test]
    fn degenerate_input_terminates_instead_of_recursing_forever() {
        // Every face shares a centroid, so no octree split can separate them.
        let mut positions = Vec::new();
        let mut indices = Vec::new();
        for i in 0..50u32 {
            positions.extend_from_slice(&[
                Vec3::new(-1.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            ]);
            indices.extend_from_slice(&[i * 3, i * 3 + 1, i * 3 + 2]);
        }
        let mesh = Mesh::<f64>::from_triangles(positions, indices);

        let tiles = partition(&mesh, 4, 8).unwrap();
        assert_eq!(tiles.total_faces(), 50);
        assert!(tiles.tiles.iter().any(|t| t.mesh.num_faces() > 4));
    }

    #[test]
    fn a_small_mesh_becomes_one_tile_at_the_root() {
        let mesh = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let tiles = partition(&mesh, 1000, 8).unwrap();
        assert_eq!(tiles.len(), 1);
        assert_eq!(tiles.tiles[0].depth(), 0);
        assert_eq!(tiles.tiles[0].name(), "root");
        assert_eq!(tiles.duplication_ratio(), 0.0);
    }

    #[test]
    fn a_zero_face_budget_is_refused() {
        let mesh = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        assert!(partition(&mesh, 0, 8).is_err());
    }
}
