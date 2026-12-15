//! Turning a surface into a fixed-size set of points a network can eat.
//!
//! ## Why sampling, and not the vertices
//!
//! The vertices are the obvious point set and the wrong one. They are wherever
//! the modeller or the tessellator happened to put them, which means their
//! density encodes the *history* of the mesh rather than its shape: a flat
//! region that was subdivided for no reason gets a thousand points, a curved
//! one that was not gets four. A network trained on that learns the
//! tessellator. Area-weighted sampling gives every square millimetre of surface
//! the same expected number of points, so two meshes of the same object agree
//! whatever their topology.
//!
//! ## Why the sample count is exact
//!
//! Callers get exactly `count` points, always. Batched training has no way to
//! use a ragged tensor, and "approximately n" is how a silent truncation to the
//! shortest item in the batch gets introduced.
//!
//! ## The differentiability, which is the point
//!
//! A sample is chosen in two stages, and only the second one is differentiable:
//!
//! 1. **Which triangle, and where in it** — drawn from the integer stream in
//!    [`crate::rng`] and held in `f64`. Discrete and constant; it never touches
//!    the tape.
//! 2. **Where that is in space** — the barycentric combination of the
//!    triangle's three vertices, evaluated in `S`.
//!
//! So `∂p/∂vertex` is just the barycentric weight, and a loss measured on the
//! samples differentiates back to the mesh that produced them. This is the
//! reparameterisation that makes the encoding a *training signal* rather than a
//! snapshot: a model can say "this point should move there" and the engine
//! knows which vertices to move.
//!
//! Holding the choice fixed has a second payoff. [`igc_ops::chamfer_distance`]
//! documents why it measures at vertices rather than sampling: a loss that
//! redraws its own sample set every iteration jitters for reasons unrelated to
//! the parameters, and an optimiser cannot converge against a moving target.
//! A seeded sampler is both faithful *and* stable — draw once, reuse the same
//! `SurfaceSamples` across every step.

use igc_autodiff::Scalar;
use igc_core::{IronError, Result, Vec3};
use igc_geom::{Mesh, PointCloud};

use crate::rng;

/// Points drawn from a surface, with the provenance needed to differentiate
/// through them.
#[derive(Debug, Clone)]
pub struct SurfaceSamples<S: Scalar = f64> {
    /// The sampled positions, in the mesh's own space and units.
    pub positions: Vec<Vec3<S>>,
    /// The unit surface normal at each sample, taken from its triangle.
    pub normals: Vec<Vec3<S>>,
    /// Which triangle of the *triangulated* mesh each sample came from.
    pub faces: Vec<u32>,
    /// The barycentric coordinates of each sample within its triangle.
    ///
    /// `f64` rather than `S`, and deliberately: these are the constants that
    /// make the sample a fixed point on a moving surface. Re-deriving positions
    /// from them after the mesh has moved is exactly what an optimiser wants.
    pub barycentric: Vec<[f64; 3]>,
    /// The seed that produced this set.
    pub seed: u64,
}

impl<S: Scalar> SurfaceSamples<S> {
    pub fn len(&self) -> usize {
        self.positions.len()
    }

    pub fn is_empty(&self) -> bool {
        self.positions.is_empty()
    }

    /// The same samples as a point cloud, for the operations that take one.
    pub fn to_point_cloud(&self) -> PointCloud<S> {
        PointCloud::from_points(self.positions.clone())
    }

    /// Re-evaluate the sample positions against a mesh that has since moved.
    ///
    /// The choice of triangle and barycentric coordinate is kept; only the
    /// geometry is re-read. This is how a fitting loop keeps its loss
    /// comparable between iterations — the samples stay the *same* points on
    /// the surface as the surface deforms underneath them.
    pub fn reproject(&self, mesh: &Mesh<S>) -> Result<Self> {
        let triangulated = mesh.triangulated();
        let mut positions = Vec::with_capacity(self.len());
        let mut normals = Vec::with_capacity(self.len());

        for (i, &face) in self.faces.iter().enumerate() {
            let tri = triangulated.triangle(face as usize).ok_or_else(|| {
                IronError::precondition(
                    "reproject",
                    "a mesh with the same triangulation the samples were drawn from",
                    format!("triangle {face} no longer exists"),
                )
            })?;
            let b = self.barycentric[i];
            positions.push(barycentric_point(&tri, b));
            normals.push(triangle_normal(&tri));
        }

        Ok(Self {
            positions,
            normals,
            faces: self.faces.clone(),
            barycentric: self.barycentric.clone(),
            seed: self.seed,
        })
    }
}

/// The largest sample count that will be produced in one call.
///
/// Refused on the *requested* size rather than discovered as an allocation
/// failure part-way through, following the rule the subdivision limit
/// establishes: a caller that asks for something impossible should be told so
/// before any work is done.
pub const MAX_SAMPLES: usize = 16_777_216;

/// Draw `count` points from the surface of `mesh`, area-weighted.
///
/// Deterministic: the same mesh, count and seed give the same points, on every
/// platform and in every run.
pub fn sample_surface<S: Scalar>(
    mesh: &Mesh<S>,
    count: usize,
    seed: u64,
) -> Result<SurfaceSamples<S>> {
    if count == 0 {
        return Err(IronError::invalid_parameter(
            "count",
            "at least one sample was asked for; zero points is not an encoding",
        ));
    }
    if count > MAX_SAMPLES {
        return Err(IronError::invalid_parameter(
            "count",
            format!("{count} samples exceeds the limit of {MAX_SAMPLES}"),
        ));
    }

    let triangulated = mesh.triangulated();
    let face_count = triangulated.num_faces();
    if face_count == 0 {
        return Err(IronError::precondition(
            "sample_surface",
            "a mesh with at least one face",
            "the mesh has no faces, so it has no surface to sample",
        ));
    }

    // The cumulative area distribution, in f64. Degenerate triangles get a
    // zero-width interval and are therefore never selected — no special case
    // needed, and none that could be got wrong.
    let mut cumulative = Vec::with_capacity(face_count);
    let mut total = 0.0_f64;
    for f in 0..face_count {
        let area = triangulated.face_area(f).value();
        if !area.is_finite() {
            return Err(IronError::invalid_geometry(format!(
                "triangle {f} has a non-finite area, so the surface cannot be sampled"
            )));
        }
        total += area;
        cumulative.push(total);
    }

    if total <= 0.0 {
        return Err(IronError::precondition(
            "sample_surface",
            "a mesh with non-zero surface area",
            "every triangle is degenerate, so there is no area to sample in proportion to",
        ));
    }

    let mut positions = Vec::with_capacity(count);
    let mut normals = Vec::with_capacity(count);
    let mut faces = Vec::with_capacity(count);
    let mut barycentric = Vec::with_capacity(count);

    for i in 0..count {
        let index = i as u64;
        let face = select_face(&cumulative, total, rng::unit(seed, index * 3));
        let b = barycentric_draw(
            rng::unit(seed, index * 3 + 1),
            rng::unit(seed, index * 3 + 2),
        );

        // `select_face` can only return an index it found in `cumulative`, so
        // the triangle exists.
        let tri = triangulated
            .triangle(face)
            .ok_or_else(|| IronError::internal("a selected triangle was not present"))?;

        positions.push(barycentric_point(&tri, b));
        normals.push(triangle_normal(&tri));
        faces.push(face as u32);
        barycentric.push(b);
    }

    Ok(SurfaceSamples {
        positions,
        normals,
        faces,
        barycentric,
        seed,
    })
}

/// The triangle whose area interval contains `u`.
///
/// Binary search rather than a linear scan because this runs once per sample
/// and a million samples over a million triangles is the ordinary case, not the
/// pathological one.
fn select_face(cumulative: &[f64], total: f64, u: f64) -> usize {
    let target = u * total;
    let mut lo = 0usize;
    let mut hi = cumulative.len() - 1;
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if cumulative[mid] > target {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    lo
}

/// A uniform point in the standard triangle, from two uniform draws.
///
/// The square root is what makes it uniform in *area*. Folding the unit square
/// diagonally instead — the other well-known trick — is also correct but
/// correlates the two coordinates, which shows up as a visible seam when the
/// draws come from a low-discrepancy source.
fn barycentric_draw(u1: f64, u2: f64) -> [f64; 3] {
    let root = u1.sqrt();
    [1.0 - root, root * (1.0 - u2), root * u2]
}

/// The barycentric combination, evaluated in `S` so the gradient reaches the
/// vertices. The weights are lifted as constants.
fn barycentric_point<S: Scalar>(tri: &[Vec3<S>; 3], b: [f64; 3]) -> Vec3<S> {
    tri[0] * S::from_f64(b[0]) + tri[1] * S::from_f64(b[1]) + tri[2] * S::from_f64(b[2])
}

/// The unit normal of a triangle, or zero if it is degenerate.
///
/// Zero rather than an error: a degenerate triangle is never *selected* by the
/// area weighting, so this is only reachable through [`SurfaceSamples::reproject`]
/// when an optimiser has collapsed one mid-flight. Failing the whole loss
/// evaluation at that point would be worse than reporting a normal that is
/// honestly undefined.
fn triangle_normal<S: Scalar>(tri: &[Vec3<S>; 3]) -> Vec3<S> {
    let n = (tri[1] - tri[0]).cross(tri[2] - tri[0]);
    n.normalize_or(Vec3::zero())
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_autodiff::{Tape, Var};
    use igc_core::Vec3;
    use igc_geom::primitives;

    fn cube() -> Mesh<f64> {
        primitives::box_mesh::<f64>(Vec3::splat(2.0))
    }

    #[test]
    fn the_caller_gets_exactly_what_it_asked_for() {
        for n in [1, 7, 1000] {
            let s = sample_surface(&cube(), n, 0).unwrap();
            assert_eq!(s.len(), n);
            assert_eq!(s.normals.len(), n);
            assert_eq!(s.faces.len(), n);
            assert_eq!(s.barycentric.len(), n);
        }
    }

    #[test]
    fn the_same_seed_gives_the_same_points() {
        let a = sample_surface(&cube(), 500, 12345).unwrap();
        let b = sample_surface(&cube(), 500, 12345).unwrap();
        assert_eq!(a.positions, b.positions);
        assert_eq!(a.faces, b.faces);
    }

    #[test]
    fn a_different_seed_gives_different_points() {
        let a = sample_surface(&cube(), 500, 1).unwrap();
        let b = sample_surface(&cube(), 500, 2).unwrap();
        assert_ne!(a.positions, b.positions);
    }

    #[test]
    fn a_prefix_of_a_larger_draw_is_the_smaller_draw() {
        // Counter-based streaming, visible from the outside: asking for more
        // samples extends the set rather than reshuffling it. A caller can
        // raise its sample count without invalidating what it already has.
        let few = sample_surface(&cube(), 100, 99).unwrap();
        let many = sample_surface(&cube(), 1000, 99).unwrap();
        assert_eq!(few.positions, many.positions[..100]);
    }

    #[test]
    fn every_sample_lies_on_the_surface_it_was_drawn_from() {
        // A cube of side 2 centred at the origin: every surface point has at
        // least one coordinate at exactly ±1, and none outside.
        let s = sample_surface(&cube(), 2000, 7).unwrap();
        for p in &s.positions {
            let on_a_face = [p.x(), p.y(), p.z()]
                .iter()
                .any(|c| (c.abs() - 1.0).abs() < 1e-9);
            assert!(on_a_face, "{p:?} is not on the cube");
            assert!(p.x().abs() <= 1.0 + 1e-9);
            assert!(p.y().abs() <= 1.0 + 1e-9);
            assert!(p.z().abs() <= 1.0 + 1e-9);
        }
    }

    #[test]
    fn sampling_is_area_weighted_not_face_weighted() {
        // A box with one face subdivided into many triangles must not receive
        // more samples there. This is the whole reason not to sample vertices,
        // so it gets a direct test: a 4x1x1 slab has two faces of area 1 and
        // four of area 4, and the samples must follow the areas.
        let slab = primitives::box_mesh::<f64>(Vec3::new(4.0, 1.0, 1.0));
        let s = sample_surface(&slab, 200_000, 3).unwrap();

        // Total area 2*(4*1) + 2*(4*1) + 2*(1*1) = 18; the two small ends are
        // 2/18 of it.
        let ends = s
            .positions
            .iter()
            .filter(|p| (p.x().abs() - 2.0).abs() < 1e-9)
            .count() as f64
            / s.len() as f64;
        assert!(
            (ends - 2.0 / 18.0).abs() < 0.01,
            "ends got {ends} of the samples"
        );
    }

    #[test]
    fn samples_spread_over_every_face() {
        let s = sample_surface(&cube(), 10_000, 5).unwrap();
        let mut seen = std::collections::BTreeSet::new();
        for f in &s.faces {
            seen.insert(*f);
        }
        // A cube triangulates to 12 triangles, and none should be starved.
        assert_eq!(seen.len(), 12);
    }

    #[test]
    fn barycentric_coordinates_are_a_partition_of_unity() {
        let s = sample_surface(&cube(), 1000, 8).unwrap();
        for b in &s.barycentric {
            assert!((b[0] + b[1] + b[2] - 1.0).abs() < 1e-12);
            assert!(b.iter().all(|c| *c >= -1e-15));
        }
    }

    #[test]
    fn normals_are_unit_length_and_point_outward() {
        let s = sample_surface(&cube(), 1000, 9).unwrap();
        for (p, n) in s.positions.iter().zip(&s.normals) {
            assert!((n.length() - 1.0).abs() < 1e-9);
            // On a convex body centred at the origin the outward normal agrees
            // with the position.
            assert!(n.dot(*p) > 0.0, "normal {n:?} faces inward at {p:?}");
        }
    }

    #[test]
    fn a_loss_on_the_samples_differentiates_back_to_the_vertices() {
        // The claim the crate exists to make. The mean sampled position is a
        // weighted mean of the vertices, so its derivative with respect to one
        // vertex is that vertex's total barycentric weight over the count.
        let _tape = Tape::scope();
        let (mesh, vars) = cube().as_variables();

        let s = sample_surface(&mesh, 64, 4).unwrap();
        let n = Var::from_f64(s.len() as f64);
        let mean_x = s.positions.iter().map(|p| p.x()).sum::<Var>() / n;
        let g = mean_x.backward();

        // The expected weight for vertex 0, computed directly from the record
        // the sampler kept.
        let triangulated = mesh.triangulated();
        let mut expected = 0.0;
        for (i, &f) in s.faces.iter().enumerate() {
            let corners = triangulated.face(f as usize);
            for (c, &corner) in corners.iter().enumerate() {
                if corner == 0 {
                    expected += s.barycentric[i][c];
                }
            }
        }
        expected /= s.len() as f64;

        assert!(
            (g.wrt(vars[0]) - expected).abs() < 1e-12,
            "got {}, expected {expected}",
            g.wrt(vars[0])
        );
    }

    #[test]
    fn a_gradient_actually_reaches_some_vertex() {
        // Guards against the above passing vacuously because every weight is
        // zero, which is what a sampler that lost its tape connection would do.
        let _tape = Tape::scope();
        let (mesh, vars) = cube().as_variables();
        let s = sample_surface(&mesh, 256, 6).unwrap();
        let total = s.positions.iter().map(|p| p.x()).sum::<Var>();
        let g = total.backward();
        assert!(vars.iter().any(|v| g.wrt(*v).abs() > 1e-9));
    }

    #[test]
    fn reprojection_keeps_the_points_and_follows_the_surface() {
        // The stability property a fitting loop depends on: the samples stay
        // the same points on the surface while the surface moves.
        let mesh = cube();
        let s = sample_surface(&mesh, 200, 21).unwrap();

        let mut moved = mesh.clone();
        for p in &mut moved.positions {
            *p = *p * 3.0 + Vec3::new(10.0, 0.0, 0.0);
        }
        let again = s.reproject(&moved).unwrap();

        assert_eq!(again.faces, s.faces);
        assert_eq!(again.barycentric, s.barycentric);
        for (before, after) in s.positions.iter().zip(&again.positions) {
            let expected = *before * 3.0 + Vec3::new(10.0, 0.0, 0.0);
            assert!((*after - expected).length() < 1e-9);
        }
    }

    #[test]
    fn reprojection_is_what_a_fresh_draw_would_have_given() {
        // Reprojection must agree with sampling the moved mesh from scratch,
        // or the "same points" claim is only true of the bookkeeping.
        let mesh = cube();
        let s = sample_surface(&mesh, 300, 33).unwrap();

        let mut moved = mesh.clone();
        for p in &mut moved.positions {
            *p += Vec3::new(1.0, 2.0, 3.0);
        }

        let reprojected = s.reproject(&moved).unwrap();
        let fresh = sample_surface(&moved, 300, 33).unwrap();
        for (a, b) in reprojected.positions.iter().zip(&fresh.positions) {
            assert!((*a - *b).length() < 1e-12);
        }
    }

    #[test]
    fn samples_convert_into_a_cloud_the_rest_of_the_engine_accepts() {
        // `to_point_cloud` is the bridge from an encoding back into the ordinary
        // geometry operations, several of which take a `PointCloud` and nothing
        // else. Untested, it was a public method nobody had ever called.
        let mesh = cube();
        let samples = sample_surface(&mesh, 300, 12).unwrap();
        let cloud = samples.to_point_cloud();

        assert_eq!(cloud.len(), samples.len());
        for (a, b) in cloud.positions.iter().zip(&samples.positions) {
            assert_eq!(a, b);
        }

        // And it is genuinely usable downstream, by an operation that takes a
        // cloud and nothing else.
        let here = igc_ops::chamfer_distance(&mesh, &cloud).unwrap();

        let mut moved = mesh.clone();
        for p in &mut moved.positions {
            *p += Vec3::new(2.0, 0.0, 0.0);
        }
        let far = igc_ops::chamfer_distance(&moved, &cloud).unwrap();
        assert!(
            far > here * 50.0,
            "the loss did not discriminate: {here} vs {far}"
        );

        // Note what `here` is *not*: zero. These samples came off this very
        // mesh, and it still scores about 0.03, because `chamfer_distance`
        // measures its mesh-to-cloud half at the vertices — and a cube's
        // corners are the points furthest from any sample spread over its
        // faces. The same bias `crate::loss` measures head-on, seen from the
        // other side. `sampled_chamfer` on this data scores near zero.
        assert!(
            here > 1e-3,
            "expected the vertex-measured half to be visible"
        );
    }

    #[test]
    fn zero_samples_is_refused_with_a_reason() {
        let err = sample_surface(&cube(), 0, 0).unwrap_err();
        assert!(err.is_caller_correctable());
        assert!(format!("{err}").contains("zero points"));
    }

    #[test]
    fn an_absurd_count_is_refused_before_allocating() {
        let err = sample_surface(&cube(), MAX_SAMPLES + 1, 0).unwrap_err();
        assert!(format!("{err}").contains("exceeds the limit"));
    }

    #[test]
    fn a_mesh_with_no_faces_is_refused() {
        let mut points = Mesh::<f64>::new();
        points.positions = vec![Vec3::zero(), Vec3::one()];
        let err = sample_surface(&points, 10, 0).unwrap_err();
        assert!(format!("{err}").contains("no surface to sample"));
    }

    #[test]
    fn a_wholly_degenerate_mesh_is_refused() {
        let flat = Mesh::<f64>::from_triangles(vec![Vec3::<f64>::zero(); 3], vec![0, 1, 2]);
        let err = sample_surface(&flat, 10, 0).unwrap_err();
        assert!(format!("{err}").contains("no area"));
    }

    #[test]
    fn a_degenerate_triangle_beside_a_good_one_is_skipped_not_fatal() {
        let mesh = Mesh::from_triangles(
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                // A second "triangle" with no area at all.
                Vec3::new(5.0, 5.0, 5.0),
            ],
            vec![0, 1, 2, 3, 3, 3],
        );
        let s = sample_surface(&mesh, 500, 0).unwrap();
        assert!(
            s.faces.iter().all(|f| *f == 0),
            "the degenerate face was sampled"
        );
    }
}
