//! Losses that compare geometry against what a model produced.
//!
//! ## Why a second Chamfer distance
//!
//! [`igc_ops::chamfer_distance`] measures its mesh-to-cloud half at the mesh's
//! *vertices*, and says why in its own source: sampling the surface would be
//! more faithful but needs a random stream, and a loss that redraws its own
//! sample set every iteration jitters for reasons unrelated to the parameters.
//! An optimiser cannot converge against a moving target, so the faithful option
//! was the one that had to go.
//!
//! That trade-off is no longer forced. [`crate::sample_surface`] is *seeded*:
//! draw once, and the same points come back on every iteration. Faithful and
//! stable at the same time.
//!
//! ## What vertices get wrong
//!
//! Vertex density records the history of a mesh, not its shape. A flat region
//! someone subdivided for no reason carries a thousand vertices; a curved one
//! nobody touched carries four. Averaging over vertices therefore weights the
//! tessellation rather than the surface, and the error is not small — the test
//! in this module builds two halves of equal area, one finely tessellated and
//! one coarse, and the vertex-weighted mean comes out nearly double the true
//! value. An optimiser handed that loss pulls hardest wherever the mesh happens
//! to be dense.
//!
//! Area-weighted samples give every square millimetre the same expected weight,
//! which is what the quantity is supposed to mean.
//!
//! ## Why this lives here and not in `igc-ops`
//!
//! `igc-encode` depends on `igc-ops`; the reverse would be a cycle. So this
//! is offered alongside the original rather than replacing it, which is also
//! the conservative choice: `chamfer_distance` has callers and tests, and a
//! loss that silently changes its value between releases is its own kind of
//! defect.

use igc_autodiff::Scalar;
use igc_core::{IronError, Result};
use igc_geom::{Mesh, PointCloud};
use igc_ops::distance::distances_to_mesh;
use igc_ops::{Bvh, distances_to_cloud};

use crate::sample::SurfaceSamples;

/// Symmetric mean squared distance between a mesh and a point cloud, with the
/// mesh side measured on area-weighted surface samples.
///
/// `samples` must have been drawn from `mesh` — pass the same set every
/// iteration, or re-derive it with [`SurfaceSamples::reproject`] after the mesh
/// moves, which keeps them the same points on a changing surface.
///
/// Differentiable in both halves: the cloud is fixed, and the mesh's
/// contribution reaches its vertices through the barycentric weights the
/// samples carry.
pub fn sampled_chamfer<S: Scalar>(
    mesh: &Mesh<S>,
    cloud: &PointCloud<S>,
    samples: &SurfaceSamples<S>,
) -> Result<S> {
    if cloud.is_empty() {
        return Err(IronError::precondition(
            "sampled_chamfer",
            "a non-empty point cloud",
            "the cloud has no points",
        ));
    }
    if samples.is_empty() {
        return Err(IronError::precondition(
            "sampled_chamfer",
            "a non-empty sample set",
            "no surface samples were given; draw them with sample_surface",
        ));
    }

    // Cloud to mesh: every point of the cloud must be explained by the surface.
    let bvh = Bvh::build(mesh)?;
    let forward = distances_to_mesh(&cloud.positions, mesh, &bvh);
    let forward_term = mean_square(&forward);

    // Mesh to cloud, on the surface rather than at the vertices. Without this
    // half the mesh can grow arbitrarily — every extra triangle can only reduce
    // the cloud's distance to it — which is why the measure is symmetric.
    let backward = distances_to_cloud(&samples.positions, cloud);
    let backward_term = mean_square(&backward);

    Ok(forward_term + backward_term)
}

fn mean_square<S: Scalar>(values: &[S]) -> S {
    if values.is_empty() {
        return S::ZERO;
    }
    let total: S = values.iter().map(|d| *d * *d).sum();
    total / S::from_f64(values.len() as f64)
}

/// The mean distance from a mesh's surface to a cloud, area-weighted.
///
/// Reported rather than squared, for the cases where a number in the model's
/// own units is wanted instead of a loss.
pub fn mean_surface_distance<S: Scalar>(cloud: &PointCloud<S>, samples: &SurfaceSamples<S>) -> S {
    if samples.is_empty() {
        return S::ZERO;
    }
    let distances = distances_to_cloud(&samples.positions, cloud);
    let total: S = distances.iter().copied().sum();
    total / S::from_f64(distances.len() as f64)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sample::sample_surface;
    use igc_autodiff::{Tape, Var};
    use igc_core::Vec3;
    use igc_geom::primitives;

    /// A flat 2x1 sheet in the z=0 plane, in two halves of *equal area* and
    /// wildly unequal tessellation: x in [0,1] subdivided 8x8, x in [1,2] left
    /// as two triangles.
    ///
    /// The point of the fixture: any measure that weights vertices will be
    /// dominated by the left half, and any measure that weights area will not.
    fn lopsided_sheet() -> Mesh<f64> {
        let mut positions = Vec::new();
        let mut indices = Vec::new();

        // Dense half.
        let n = 8;
        for row in 0..=n {
            for column in 0..=n {
                positions.push(Vec3::new(
                    column as f64 / n as f64,
                    row as f64 / n as f64,
                    0.0,
                ));
            }
        }
        let at = |r: usize, c: usize| (r * (n + 1) + c) as u32;
        for row in 0..n {
            for column in 0..n {
                indices.extend_from_slice(&[
                    at(row, column),
                    at(row, column + 1),
                    at(row + 1, column + 1),
                ]);
                indices.extend_from_slice(&[
                    at(row, column),
                    at(row + 1, column + 1),
                    at(row + 1, column),
                ]);
            }
        }

        // Coarse half, sharing no vertices with the dense one — the fixture is
        // about weighting, not connectivity.
        let base = positions.len() as u32;
        positions.push(Vec3::new(1.0, 0.0, 0.0));
        positions.push(Vec3::new(2.0, 0.0, 0.0));
        positions.push(Vec3::new(2.0, 1.0, 0.0));
        positions.push(Vec3::new(1.0, 1.0, 0.0));
        indices.extend_from_slice(&[base, base + 1, base + 2]);
        indices.extend_from_slice(&[base, base + 2, base + 3]);

        Mesh::from_triangles(positions, indices)
    }

    /// A cloud lying on the coarse half only, so distance from the surface to
    /// it is zero on the right and grows to 1 across the left.
    fn cloud_over_the_coarse_half() -> PointCloud<f64> {
        let mut points = Vec::new();
        let n = 40;
        for i in 0..=n {
            for j in 0..=n {
                points.push(Vec3::new(
                    1.0 + i as f64 / n as f64,
                    j as f64 / n as f64,
                    0.0,
                ));
            }
        }
        PointCloud::from_points(points)
    }

    #[test]
    fn the_fixture_really_is_equal_area_and_unequal_tessellation() {
        // If this drifts, the comparison below stops meaning anything.
        let mesh = lopsided_sheet();
        assert!((mesh.surface_area() - 2.0).abs() < 1e-12);
        assert_eq!(mesh.num_faces(), 128 + 2);
        assert_eq!(mesh.num_vertices(), 81 + 4);
    }

    #[test]
    fn sampling_weights_area_where_vertices_weight_tessellation() {
        let mesh = lopsided_sheet();
        let cloud = cloud_over_the_coarse_half();

        // The truth: half the surface is on the cloud (distance 0) and half is
        // a unit square whose distance to x = 1 averages 0.5. So the area
        // weighted mean is 0.25.
        let samples = sample_surface(&mesh, 20_000, 1).unwrap();
        let sampled = mean_surface_distance(&cloud, &samples);
        assert!(
            (sampled - 0.25).abs() < 0.01,
            "area-weighted mean was {sampled}"
        );

        // The same quantity measured at vertices. 81 of the 85 vertices are on
        // the dense half, so it reports nearly the dense half's own mean.
        let at_vertices: Vec<f64> = igc_ops::distances_to_cloud(&mesh.positions, &cloud);
        let vertex_mean = at_vertices.iter().sum::<f64>() / at_vertices.len() as f64;

        assert!(
            vertex_mean > 0.45,
            "expected the vertex mean to be badly biased, got {vertex_mean}"
        );
        // Nearly double the truth: the bias is not a rounding difference.
        assert!(vertex_mean > sampled * 1.7);
    }

    #[test]
    fn the_loss_is_the_same_on_every_evaluation() {
        // The property that made vertices attractive in the first place, now
        // available without giving up faithfulness.
        let mesh = primitives::sphere_mesh::<f64>(1.0, 24, 12);
        let cloud = PointCloud::from_points(sample_surface(&mesh, 500, 99).unwrap().positions);
        let samples = sample_surface(&mesh, 400, 7).unwrap();

        let first = sampled_chamfer(&mesh, &cloud, &samples).unwrap();
        for _ in 0..5 {
            let again = sampled_chamfer(&mesh, &cloud, &samples).unwrap();
            assert_eq!(first, again, "the loss moved without the mesh moving");
        }
    }

    #[test]
    fn a_mesh_fitted_to_its_own_surface_scores_near_zero() {
        let mesh = primitives::sphere_mesh::<f64>(1.0, 32, 16);
        let cloud = PointCloud::from_points(sample_surface(&mesh, 4000, 3).unwrap().positions);
        let samples = sample_surface(&mesh, 2000, 11).unwrap();

        let loss = sampled_chamfer(&mesh, &cloud, &samples).unwrap();
        assert!(loss < 1e-3, "a mesh against its own samples scored {loss}");
    }

    #[test]
    fn moving_the_mesh_away_raises_the_loss() {
        let mesh = primitives::sphere_mesh::<f64>(1.0, 24, 12);
        let cloud = PointCloud::from_points(sample_surface(&mesh, 2000, 5).unwrap().positions);

        let here =
            sampled_chamfer(&mesh, &cloud, &sample_surface(&mesh, 1000, 2).unwrap()).unwrap();

        let mut moved = mesh.clone();
        for p in &mut moved.positions {
            *p += Vec3::new(0.3, 0.0, 0.0);
        }
        let there =
            sampled_chamfer(&moved, &cloud, &sample_surface(&moved, 1000, 2).unwrap()).unwrap();

        assert!(there > here * 10.0, "{here} -> {there}");
    }

    #[test]
    fn the_loss_differentiates_back_to_the_mesh() {
        let _tape = Tape::scope();
        let plain = primitives::sphere_mesh::<f64>(1.0, 16, 8);
        let cloud_points = sample_surface(&plain, 300, 4).unwrap().positions;

        let (mesh, vars) = plain.as_variables();
        let cloud = PointCloud::from_points(
            cloud_points
                .iter()
                .map(|p| p.map(Var::from_f64))
                .collect::<Vec<_>>(),
        );
        // Drawn from the tracked mesh so the barycentric weights are recorded.
        let samples = sample_surface(&mesh, 200, 6).unwrap();

        let loss = sampled_chamfer(&mesh, &cloud, &samples).unwrap();
        let gradients = loss.backward();
        assert!(
            vars.iter().any(|v| gradients.wrt(*v).abs() > 1e-9),
            "no gradient reached the mesh"
        );
    }

    #[test]
    fn an_empty_cloud_is_refused() {
        let mesh = primitives::sphere_mesh::<f64>(1.0, 8, 4);
        let samples = sample_surface(&mesh, 10, 0).unwrap();
        let err = sampled_chamfer(&mesh, &PointCloud::new(), &samples).unwrap_err();
        assert!(err.is_caller_correctable());
        assert!(format!("{err}").contains("no points"));
    }

    #[test]
    fn an_empty_sample_set_is_refused_rather_than_scored_as_perfect() {
        // Without the guard the mesh-to-cloud half would average nothing and
        // report zero, which reads as a flawless fit.
        let mesh = primitives::sphere_mesh::<f64>(1.0, 8, 4);
        let cloud = PointCloud::from_points(vec![Vec3::new(5.0, 0.0, 0.0)]);
        let empty = SurfaceSamples::<f64> {
            positions: Vec::new(),
            normals: Vec::new(),
            faces: Vec::new(),
            barycentric: Vec::new(),
            seed: 0,
        };
        let err = sampled_chamfer(&mesh, &cloud, &empty).unwrap_err();
        assert!(format!("{err}").contains("sample_surface"));
    }
}
