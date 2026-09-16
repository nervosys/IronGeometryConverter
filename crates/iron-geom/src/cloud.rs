//! Point clouds.
//!
//! Given a first-class representation rather than being treated as a mesh with
//! no faces, because the pipeline this engine sits in front of increasingly
//! *starts* with one: a lidar sweep, a photogrammetry reconstruction, a depth
//! camera in a simulator. Those arrive with per-point intensity, return number,
//! classification and timestamp, all of which a mesh type would discard, and
//! they arrive at sizes where the difference between storing faces and not
//! storing them is the difference between fitting in memory and not.

use crate::attribute::{AttributeData, AttributeSet, Domain, names};
use iron_autodiff::Scalar;
use iron_core::{Aabb3, EntityId, IronError, Mat4, Result, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// An unordered set of points with attributes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PointCloud<S: Scalar = f64> {
    pub id: EntityId,
    pub name: String,
    pub positions: Vec<Vec3<S>>,
    /// Per-point attributes. The [`Domain::Vertex`] domain is reused, since a
    /// cloud has no faces or corners to distinguish it from.
    pub attributes: AttributeSet<S>,
}

impl<S: Scalar> Default for PointCloud<S> {
    fn default() -> Self {
        Self::new()
    }
}

impl<S: Scalar> PointCloud<S> {
    pub fn new() -> Self {
        Self {
            id: EntityId::NONE,
            name: String::new(),
            positions: Vec::new(),
            attributes: AttributeSet::new(),
        }
    }

    pub fn from_points(positions: Vec<Vec3<S>>) -> Self {
        Self {
            positions,
            ..Self::new()
        }
    }

    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = name.into();
        self
    }

    pub fn len(&self) -> usize {
        self.positions.len()
    }

    pub fn is_empty(&self) -> bool {
        self.positions.is_empty()
    }

    pub fn bounds(&self) -> Aabb3<S> {
        Aabb3::from_points(self.positions.iter().copied())
    }

    pub fn centroid(&self) -> Option<Vec3<S>> {
        if self.is_empty() {
            return None;
        }
        let sum: Vec3<S> = self.positions.iter().copied().sum();
        Some(sum / S::from_f64(self.len() as f64))
    }

    pub fn transform(&mut self, m: &Mat4<S>) {
        for p in &mut self.positions {
            *p = m.transform_point(*p);
        }
        if let Some(attr) = self.attributes.get_mut(names::NORMAL) {
            if let AttributeData::Vec3(values) = &mut attr.data {
                if let Some(nm) = m.linear().try_inverse(S::from_f64(1e-20)) {
                    let nm = nm.transpose();
                    for v in values.iter_mut() {
                        *v = nm.transform(*v).normalize_or(Vec3::unit_z());
                    }
                }
            }
        }
    }

    /// Keep one point per occupied voxel of side `size`.
    ///
    /// The standard first step on any scanned cloud, and the reason it is here
    /// rather than in an operations crate: a raw sweep is routinely 10-100x
    /// denser than anything downstream can use, and everything else — normal
    /// estimation, registration, meshing — is dramatically cheaper afterwards.
    ///
    /// The *first* point in each voxel is kept rather than the centroid. Keeping
    /// a real measurement means every attribute comes along unchanged and
    /// correctly associated; averaging would produce a position no sensor
    /// reported, paired with an intensity and a classification that have to be
    /// invented.
    pub fn voxel_downsample(&self, size: f64) -> Result<Self> {
        // An explicit finite check: `!(size > 0.0)` also rejects NaN, but only
        // as a side effect of the negation, which reads as a mistake.
        if !size.is_finite() || size <= 0.0 {
            return Err(IronError::invalid_parameter(
                "size",
                format!("voxel size must be positive, got {size}"),
            ));
        }

        let mut seen: HashMap<[i64; 3], usize> = HashMap::new();
        let mut keep = Vec::new();
        for (i, p) in self.positions.iter().enumerate() {
            let key = [
                (p.x().value() / size).floor() as i64,
                (p.y().value() / size).floor() as i64,
                (p.z().value() / size).floor() as i64,
            ];
            if seen.insert(key, i).is_none() {
                keep.push(i);
            }
        }
        // Sorted so the output order depends only on the input, not on hash
        // iteration order — the reproducibility the whole engine is built for.
        keep.sort_unstable();

        let mut out = self.clone();
        out.positions = keep.iter().map(|i| self.positions[*i]).collect();
        out.attributes.permute_domain(Domain::Vertex, &keep);
        Ok(out)
    }

    /// Keep every `step`-th point.
    ///
    /// Cruder than voxel downsampling and useful for a different reason: it
    /// preserves the *acquisition order*, so a scan line stays a scan line and
    /// a time-ordered sweep stays monotone.
    pub fn stride(&self, step: usize) -> Result<Self> {
        if step == 0 {
            return Err(IronError::invalid_parameter("step", "must be at least 1"));
        }
        let keep: Vec<usize> = (0..self.len()).step_by(step).collect();
        let mut out = self.clone();
        out.positions = keep.iter().map(|i| self.positions[*i]).collect();
        out.attributes.permute_domain(Domain::Vertex, &keep);
        Ok(out)
    }

    /// Indices of points within `radius` of `query`, by uniform grid lookup.
    ///
    /// Builds the grid per call. For a single query that is slower than a brute
    /// scan, and for the repeated queries that actually occur — normal
    /// estimation over every point — the caller should hoist a
    /// [`PointGrid`] out of the loop. The convenience form exists so that the
    /// agent interface has a one-shot spatial query.
    pub fn points_within(&self, query: Vec3<S>, radius: f64) -> Vec<usize> {
        PointGrid::build(self, radius).within(self, query, radius)
    }

    pub fn validate(&self) -> Result<()> {
        for (i, p) in self.positions.iter().enumerate() {
            if !p.is_finite() {
                return Err(IronError::invalid_geometry(format!(
                    "point {i} is not finite"
                )));
            }
        }
        self.attributes.validate(self.len(), 0, 0)
    }

    pub fn to_f64(&self) -> PointCloud<f64> {
        PointCloud {
            id: self.id,
            name: self.name.clone(),
            positions: self.positions.iter().map(|p| p.to_f64()).collect(),
            attributes: AttributeSet::new(),
        }
    }
}

/// A uniform spatial hash over a cloud.
///
/// Chosen over a k-d tree because scanned clouds are approximately uniformly
/// dense over the surfaces they sample, which is the case a grid handles
/// optimally and with no build-time sorting. It degrades on clouds with extreme
/// density variation; that trade is stated rather than hidden because the
/// failure mode — one cell holding most of the points — shows up as a slow
/// query, not a wrong answer.
pub struct PointGrid {
    cell: f64,
    cells: HashMap<[i64; 3], Vec<usize>>,
}

impl PointGrid {
    pub fn build<S: Scalar>(cloud: &PointCloud<S>, cell: f64) -> Self {
        let cell = if cell > 0.0 { cell } else { 1.0 };
        let mut cells: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
        for (i, p) in cloud.positions.iter().enumerate() {
            cells.entry(Self::key(cell, *p)).or_default().push(i);
        }
        Self { cell, cells }
    }

    fn key<S: Scalar>(cell: f64, p: Vec3<S>) -> [i64; 3] {
        [
            (p.x().value() / cell).floor() as i64,
            (p.y().value() / cell).floor() as i64,
            (p.z().value() / cell).floor() as i64,
        ]
    }

    /// Indices within `radius` of `query`, in ascending order.
    pub fn within<S: Scalar>(
        &self,
        cloud: &PointCloud<S>,
        query: Vec3<S>,
        radius: f64,
    ) -> Vec<usize> {
        let base = Self::key(self.cell, query);
        // How many cells out the radius reaches. Computed rather than assumed to
        // be one, so a query larger than the cell size still returns every
        // point instead of silently truncating at the neighbouring cells.
        let reach = (radius / self.cell).ceil() as i64;
        let r2 = radius * radius;

        let mut out = Vec::new();
        for dx in -reach..=reach {
            for dy in -reach..=reach {
                for dz in -reach..=reach {
                    let key = [base[0] + dx, base[1] + dy, base[2] + dz];
                    let Some(bucket) = self.cells.get(&key) else {
                        continue;
                    };
                    for i in bucket {
                        if (cloud.positions[*i] - query).length_squared().value() <= r2 {
                            out.push(*i);
                        }
                    }
                }
            }
        }
        out.sort_unstable();
        out
    }

    pub fn occupied_cells(&self) -> usize {
        self.cells.len()
    }
}

/// Estimate per-point normals from local neighbourhoods.
///
/// Fits a plane to the points within `radius` by taking the eigenvector of the
/// smallest eigenvalue of the covariance matrix — computed here by inverse
/// power iteration, which converges in a handful of steps for the 3x3 case and
/// avoids pulling in an eigensolver.
///
/// Normals from this are unoriented: a plane fit cannot tell inside from
/// outside, so the sign is arbitrary per point. Consistent orientation needs a
/// global propagation step or a viewpoint, and inventing one here would produce
/// a result that looks correct and shades wrong.
pub fn estimate_normals<S: Scalar>(cloud: &mut PointCloud<S>, radius: f64, min_neighbors: usize) {
    let grid = PointGrid::build(cloud, radius);
    let normals: Vec<Vec3<S>> = (0..cloud.len())
        .map(|i| {
            let p = cloud.positions[i];
            let neighbors = grid.within(cloud, p, radius);
            if neighbors.len() < min_neighbors.max(3) {
                return Vec3::unit_z();
            }

            let n = neighbors.len() as f64;
            let mean = neighbors
                .iter()
                .map(|j| cloud.positions[*j].to_f64())
                .fold(Vec3::<f64>::zero(), |a, b| a + b)
                / n;

            let mut cov = [[0.0f64; 3]; 3];
            for j in &neighbors {
                let d = cloud.positions[*j].to_f64() - mean;
                for (r, row) in cov.iter_mut().enumerate() {
                    for (c, entry) in row.iter_mut().enumerate() {
                        *entry += d.c[r] * d.c[c];
                    }
                }
            }

            Vec3::from_f64(smallest_eigenvector(cov))
        })
        .collect();

    cloud.attributes.set(
        names::NORMAL,
        Domain::Vertex,
        AttributeData::Vec3(normals),
    );
}

/// Eigenvector of the smallest eigenvalue of a symmetric 3x3 matrix.
///
/// By deflation: power-iterate to find the *largest* eigenvector, then iterate
/// again in the subspace orthogonal to it, and take the cross product of the
/// two. Cheaper and far shorter than a general symmetric eigensolver, and
/// numerically adequate because a covariance matrix is positive semi-definite
/// by construction.
fn smallest_eigenvector(m: [[f64; 3]; 3]) -> Vec3<f64> {
    let apply = |v: Vec3<f64>| {
        Vec3::new(
            m[0][0] * v.x() + m[0][1] * v.y() + m[0][2] * v.z(),
            m[1][0] * v.x() + m[1][1] * v.y() + m[1][2] * v.z(),
            m[2][0] * v.x() + m[2][1] * v.y() + m[2][2] * v.z(),
        )
    };

    let iterate = |seed: Vec3<f64>, project: Option<Vec3<f64>>| {
        let mut v = seed;
        for _ in 0..64 {
            let mut next = apply(v);
            if let Some(axis) = project {
                next = next - axis * next.dot(axis);
            }
            match next.try_normalize(1e-18) {
                Some(n) => v = n,
                None => return v,
            }
        }
        v
    };

    // Two seeds, so a seed that happens to be orthogonal to the dominant
    // eigenvector does not stall the iteration at zero.
    let first = iterate(Vec3::new(0.577, 0.577, 0.577), None);
    let second = iterate(Vec3::new(-0.577, 0.577, 0.211), Some(first));
    first.cross(second).normalize_or(Vec3::unit_z())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid_cloud(n: usize, spacing: f64) -> PointCloud<f64> {
        let mut pts = Vec::new();
        for i in 0..n {
            for j in 0..n {
                pts.push(Vec3::new(i as f64 * spacing, j as f64 * spacing, 0.0));
            }
        }
        PointCloud::from_points(pts)
    }

    #[test]
    fn voxel_downsampling_keeps_one_point_per_cell() {
        // Four points in a 0.1-wide cluster plus one far away: a voxel of 1.0
        // must collapse the cluster and keep the outlier.
        let cloud = PointCloud::from_points(vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.05, 0.0, 0.0),
            Vec3::new(0.0, 0.05, 0.0),
            Vec3::new(0.05, 0.05, 0.0),
            Vec3::new(5.0, 5.0, 5.0),
        ]);
        let out = cloud.voxel_downsample(1.0).unwrap();
        assert_eq!(out.len(), 2);
        // The kept point is a real measurement, not an average.
        assert_eq!(out.positions[0], Vec3::new(0.0, 0.0, 0.0));
    }

    #[test]
    fn downsampling_carries_attributes_with_the_points_it_keeps() {
        let mut cloud = PointCloud::from_points(vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.1, 0.0, 0.0),
            Vec3::new(5.0, 0.0, 0.0),
        ]);
        cloud.attributes.set(
            names::INTENSITY,
            Domain::Vertex,
            AttributeData::Scalar(vec![10.0, 20.0, 30.0]),
        );

        let out = cloud.voxel_downsample(1.0).unwrap();
        out.validate().unwrap();
        assert_eq!(
            out.attributes
                .get(names::INTENSITY)
                .unwrap()
                .data
                .as_scalars()
                .unwrap(),
            &[10.0, 30.0]
        );
    }

    #[test]
    fn a_non_positive_voxel_size_is_refused() {
        let cloud = grid_cloud(3, 1.0);
        assert!(cloud.voxel_downsample(0.0).is_err());
        assert!(cloud.voxel_downsample(-1.0).is_err());
    }

    #[test]
    fn radius_search_finds_everything_within_the_radius() {
        let cloud = grid_cloud(10, 1.0);
        let found = cloud.points_within(Vec3::new(5.0, 5.0, 0.0), 1.5);

        // The centre, four edge neighbours and four diagonals at 1.414.
        assert_eq!(found.len(), 9, "{found:?}");
        assert!(found.windows(2).all(|w| w[0] < w[1]), "must be sorted");
    }

    #[test]
    fn a_search_radius_larger_than_the_cell_still_finds_distant_points() {
        // The bug this guards against: assuming the radius fits in one ring of
        // neighbouring cells, and silently truncating the result when it does
        // not.
        let cloud = grid_cloud(10, 1.0);
        let grid = PointGrid::build(&cloud, 0.5);
        let found = grid.within(&cloud, Vec3::new(5.0, 5.0, 0.0), 3.0);
        let brute: Vec<usize> = (0..cloud.len())
            .filter(|i| (cloud.positions[*i] - Vec3::new(5.0, 5.0, 0.0)).length() <= 3.0)
            .collect();
        assert_eq!(found, brute);
    }

    #[test]
    fn normals_of_a_planar_cloud_are_perpendicular_to_the_plane() {
        let mut cloud = grid_cloud(8, 0.5);
        estimate_normals(&mut cloud, 1.2, 4);

        let normals = cloud.attributes.vec3(names::NORMAL).unwrap();
        assert_eq!(normals.len(), cloud.len());
        for n in normals {
            // Unoriented, so either sign is correct.
            assert!(n.z().abs() > 0.99, "{n:?} is not perpendicular to z");
        }
    }

    #[test]
    fn striding_preserves_acquisition_order() {
        let cloud = PointCloud::from_points(
            (0..10).map(|i| Vec3::new(i as f64, 0.0, 0.0)).collect(),
        );
        let out = cloud.stride(3).unwrap();
        assert_eq!(
            out.positions.iter().map(|p| p.x()).collect::<Vec<_>>(),
            vec![0.0, 3.0, 6.0, 9.0]
        );
        assert!(cloud.stride(0).is_err());
    }

    #[test]
    fn transforming_a_cloud_moves_its_bounds() {
        let mut cloud = grid_cloud(4, 1.0);
        cloud.transform(&Mat4::from_translation(Vec3::new(10.0, 0.0, 0.0)));
        assert!((cloud.bounds().min.x() - 10.0).abs() < 1e-12);
    }
}
