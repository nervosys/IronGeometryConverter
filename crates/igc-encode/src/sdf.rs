//! Signed distance to a surface — the encoding most generative 3D models are
//! actually trained on.
//!
//! ## Why the sign is the hard part
//!
//! The distance is a solved problem: [`igc_ops::Bvh`] finds the nearest
//! triangle and [`igc_ops::distance::closest_point_on_triangle`] measures to
//! it, differentiably. Deciding whether a query point is *inside* is where
//! implementations go wrong, and they go wrong quietly — an SDF with the wrong
//! sign in a pocket produces a training target that looks entirely plausible
//! and teaches a model that the pocket is solid.
//!
//! The tempting test is to compare against the nearest triangle's face normal.
//! It is wrong, and it is wrong exactly where geometry is interesting. At a
//! concave edge the nearest point is *on the edge*, shared by two faces whose
//! normals disagree; whichever the search happened to return decides the
//! answer, so the sign flips along a surface that does not exist. The same
//! happens at every vertex.
//!
//! This module uses the angle-weighted pseudonormal (Bærentzen & Aanæs, 2005),
//! which is the construction that makes the test exact rather than usually
//! right:
//!
//! | Where the nearest point lies | The normal to compare against |
//! |---|---|
//! | inside a triangle | that triangle's normal |
//! | on an edge | the sum of the two adjacent face normals |
//! | at a vertex | the incident face normals weighted by their angle at it |
//!
//! The angle weighting at a vertex is not a heuristic; it is the only weighting
//! for which the test is provably correct for every closed surface, and it is
//! the reason a vertex with many small triangles on one side does not outvote
//! the geometry.
//!
//! ## What is refused, and why
//!
//! A signed field requires a closed surface, because "inside" is otherwise not
//! defined — an open mesh has no interior, and any sign returned for one is
//! invented. [`SignedDistance::build`] refuses, the way
//! [`igc_ops::mass_properties`] refuses, and points callers at
//! [`unsigned_distances`], which is well defined for any mesh at all.
//!
//! It does **not** refuse an inside-out mesh, and an earlier version of this
//! module was wrong to. A closed surface bounds the same region whichever way
//! it is wound; the winding decides which way the face normals point, not which
//! side is inside. And the direction is recoverable from the surface itself,
//! because the sign of its own enclosed volume is exactly that fact. So the
//! field is computed correctly for either winding, by orienting the sign test
//! with [`SignedDistance::orientation`].
//!
//! The conformance harness is what settled that. The ontology can say a mesh is
//! watertight — closed, manifold and *consistently* wound — and has no way to
//! say it is wound *outward*, so a campaign reached a legal inside-out mesh and
//! this operation refused an action the schema permitted. The first instinct
//! was to declare the missing condition. The better answer was that the
//! condition should not exist: it was undeclarable because it was wrong, the
//! same way `compare` once refused to compare a mesh with itself when the
//! answer is plainly zero.

use igc_autodiff::Scalar;
use igc_core::{IronError, Result, Vec3};
use igc_geom::Mesh;
use igc_geom::topology::Adjacency;
use igc_ops::Bvh;
use igc_ops::distance::closest_point_on_triangle;

/// Everything needed to decide inside from outside, built once and reused.
///
/// Held in `f64`: this is the classification, not the measurement. The distance
/// it reports is recomputed in `S` so that gradients still reach the mesh.
#[derive(Debug)]
pub struct SignedDistance {
    bvh: Bvh,
    triangles: Vec<[Vec3<f64>; 3]>,
    face_normals: Vec<Vec3<f64>>,
    adjacency: Adjacency,
    indices: Vec<[u32; 3]>,
    /// `+1` when the surface is wound outward, `-1` when it is inside out.
    ///
    /// Measured once from the enclosed volume, which is the definition rather
    /// than a heuristic: a closed surface whose winding is reversed encloses
    /// the negative of the volume it otherwise would.
    orientation: f64,
}

impl SignedDistance {
    /// Prepare a signed field for `mesh`.
    ///
    /// Refuses an open or inside-out mesh, naming the repair in both cases.
    pub fn build<S: Scalar>(mesh: &Mesh<S>) -> Result<Self> {
        let triangulated = mesh.triangulated().to_f64();

        if triangulated.num_faces() == 0 {
            return Err(IronError::precondition(
                "signed_distance",
                "a mesh with at least one face",
                "the mesh has no faces",
            ));
        }

        let adjacency = Adjacency::build(&triangulated);
        if !adjacency.is_closed() {
            return Err(IronError::precondition(
                "signed_distance",
                "a closed surface, because 'inside' is undefined without one",
                format!(
                    "the mesh has {} boundary edge(s); use unsigned_distances for an open \
                     surface, or repair to close it",
                    adjacency.boundary_edge_count()
                ),
            ));
        }

        // Not a precondition: a reading. Which way the surface is wound decides
        // which way its normals point, and the sign of the volume it encloses
        // is precisely that fact, so the field can simply be oriented by it.
        let volume = triangulated.signed_volume();
        if volume == 0.0 {
            return Err(IronError::precondition(
                "signed_distance",
                "a surface enclosing some volume",
                "the mesh is closed but encloses nothing, so it has no inside to be on the \
                 wrong side of",
            ));
        }
        let orientation = if volume > 0.0 { 1.0 } else { -1.0 };

        let mut triangles = Vec::with_capacity(triangulated.num_faces());
        let mut face_normals = Vec::with_capacity(triangulated.num_faces());
        let mut indices = Vec::with_capacity(triangulated.num_faces());

        for f in 0..triangulated.num_faces() {
            let tri = triangulated
                .triangle(f)
                .ok_or_else(|| IronError::internal("a triangulated face was not a triangle"))?;
            triangles.push(tri);
            // Unnormalised would let a large triangle outvote a small one at a
            // shared edge; the pseudonormal is defined on unit normals.
            face_normals.push(
                (tri[1] - tri[0])
                    .cross(tri[2] - tri[0])
                    .normalize_or(Vec3::zero()),
            );
            let corners = triangulated.face(f);
            indices.push([corners[0], corners[1], corners[2]]);
        }

        Ok(Self {
            bvh: Bvh::build(&triangulated)?,
            triangles,
            face_normals,
            adjacency,
            indices,
            orientation,
        })
    }

    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    /// `+1` if the surface is wound outward, `-1` if it is inside out.
    ///
    /// Exposed because it is worth knowing: a model whose winding is reversed
    /// is usually a model something upstream got wrong, even though the field
    /// computed from it is correct.
    pub fn orientation(&self) -> f64 {
        self.orientation
    }

    /// `+1` outside, `-1` inside. Points exactly on the surface report `+1`,
    /// where the distance is zero and the sign is immaterial.
    pub fn sign_at(&self, query: Vec3<f64>) -> f64 {
        let (face, _) = self.bvh.nearest(query);
        self.sign_near(query, face)
    }

    /// The sign, given a nearest triangle the caller has already found.
    ///
    /// Split out so that a caller measuring the distance as well pays for one
    /// tree search rather than two. That is the whole cost of a grid: 64³ cells
    /// against a 100k-triangle mesh is 262,144 searches, and doing them twice
    /// doubles the slowest encoding in the crate for nothing.
    pub fn sign_near(&self, query: Vec3<f64>, face: usize) -> f64 {
        let tri = &self.triangles[face];
        let closest = closest_point_on_triangle(query, tri);
        let offset = query - closest;

        // Degenerate only when the query is *on* the surface.
        if offset.length_squared() <= 0.0 {
            return 1.0;
        }

        // The pseudonormal points along the winding; `orientation` turns that
        // into "away from the interior", which is what the sign of a distance
        // field means.
        let normal = self.pseudonormal(face, tri, closest) * self.orientation;
        if offset.dot(normal) >= 0.0 { 1.0 } else { -1.0 }
    }

    /// Signed distance, but only for the points that have a surface within
    /// `limit`. Everything further away reports `None`.
    ///
    /// The point of it is what it does *not* do. A query with nothing inside
    /// the limit has the root box rejected on sight and never touches the
    /// model, which turns the most expensive cells of a distance field into the
    /// cheapest. See [`igc_ops::Bvh::nearest_within`] for the measurements.
    ///
    /// `limit` is in the mesh's own units, not canonical ones.
    pub fn distances_within<S: Scalar>(
        &self,
        points: &[Vec3<S>],
        mesh: &Mesh<S>,
        limit: f64,
    ) -> Vec<Option<S>> {
        // Hoisted: triangulating per point would cost more than the search it
        // is here to accelerate.
        let triangulated = mesh.triangulated();
        points
            .iter()
            .map(|p| {
                let world = p.to_f64();
                let (face, _) = self.bvh.nearest_within(world, limit)?;
                let tri = triangulated.triangle(face)?;
                let magnitude = (closest_point_on_triangle(*p, &tri) - *p).length();
                Some(magnitude * S::from_f64(self.sign_near(world, face)))
            })
            .collect()
    }

    /// The normal the sign test must be taken against, chosen by where the
    /// closest point actually lies.
    fn pseudonormal(&self, face: usize, tri: &[Vec3<f64>; 3], closest: Vec3<f64>) -> Vec3<f64> {
        let b = barycentric(closest, tri);

        // Relative, because a tolerance in absolute units is a tolerance that
        // is wrong for every model but one. Barycentric coordinates are already
        // dimensionless, so this is a pure numerical epsilon.
        const EPS: f64 = 1e-9;
        let on_edge: Vec<usize> = (0..3).filter(|i| b[*i] <= EPS).collect();

        match on_edge.len() {
            // Strictly inside the triangle.
            0 => self.face_normals[face],

            // On the edge opposite corner `on_edge[0]`.
            1 => {
                let corners = self.indices[face];
                let (a, c) = match on_edge[0] {
                    0 => (corners[1], corners[2]),
                    1 => (corners[2], corners[0]),
                    _ => (corners[0], corners[1]),
                };
                self.edge_pseudonormal(a, c, face)
            }

            // At the one corner whose coordinate is not zero.
            _ => {
                let corner = (0..3).find(|i| b[*i] > EPS).unwrap_or(0);
                self.vertex_pseudonormal(self.indices[face][corner])
            }
        }
    }

    /// The sum of the normals of the faces sharing an edge.
    ///
    /// Unweighted, and that is the correct weighting: each of the two faces
    /// subtends the same dihedral wedge at an interior point of the edge.
    fn edge_pseudonormal(&self, a: u32, c: u32, fallback: usize) -> Vec3<f64> {
        let mut sum = Vec3::zero();
        let mut found = 0;
        for f in self.adjacency.faces_around_vertex(a) {
            let corners = self.indices[*f as usize];
            if corners.contains(&c) {
                sum += self.face_normals[*f as usize];
                found += 1;
            }
        }
        if found == 0 {
            // Unreachable on a closed mesh; falling back to the face normal is
            // better than returning a zero vector whose sign test is arbitrary.
            return self.face_normals[fallback];
        }
        sum.normalize_or(self.face_normals[fallback])
    }

    /// The incident face normals, weighted by the angle each subtends at the
    /// vertex.
    ///
    /// The weighting is what makes the test exact. An unweighted sum lets a
    /// vertex that happens to have been tessellated into many slivers on one
    /// side report the wrong side.
    fn vertex_pseudonormal(&self, v: u32) -> Vec3<f64> {
        let mut sum = Vec3::zero();
        for f in self.adjacency.faces_around_vertex(v) {
            let f = *f as usize;
            let corners = self.indices[f];
            let Some(at) = corners.iter().position(|c| *c == v) else {
                continue;
            };
            let tri = &self.triangles[f];
            let a = tri[at];
            let b = tri[(at + 1) % 3];
            let c = tri[(at + 2) % 3];
            sum += self.face_normals[f] * interior_angle(a, b, c);
        }
        sum.normalize_or(Vec3::zero())
    }
}

/// Signed distance from each query point to `mesh`.
///
/// Positive outside, negative inside. The magnitude is recomputed in `S`, so a
/// loss on the field differentiates back to the mesh's vertices; the sign is a
/// constant, which is correct — it is locally constant everywhere except on the
/// surface itself, a set of measure zero.
///
/// `field` must have been built from `mesh`.
pub fn signed_distances<S: Scalar>(
    points: &[Vec3<S>],
    mesh: &Mesh<S>,
    field: &SignedDistance,
) -> Vec<S> {
    let triangulated = mesh.triangulated();
    points
        .iter()
        .map(|p| {
            let world = p.to_f64();
            // One search, used for both the magnitude and the sign.
            let (face, _) = field.bvh.nearest(world);
            let magnitude = match triangulated.triangle(face) {
                Some(tri) => (closest_point_on_triangle(*p, &tri) - *p).length(),
                None => S::ZERO,
            };
            magnitude * S::from_f64(field.sign_near(world, face))
        })
        .collect()
}

/// Distance from each query point to `mesh`, unsigned.
///
/// Defined for any mesh, closed or not — which is why it is the operation an
/// open surface is directed to. Thin re-export of
/// [`igc_ops::distance::distances_to_mesh`] under a name that says what it
/// does *not* tell you.
pub fn unsigned_distances<S: Scalar>(points: &[Vec3<S>], mesh: &Mesh<S>, bvh: &Bvh) -> Vec<S> {
    igc_ops::distance::distances_to_mesh(points, mesh, bvh)
}

/// The barycentric coordinates of a point known to lie in a triangle's plane.
fn barycentric(p: Vec3<f64>, tri: &[Vec3<f64>; 3]) -> [f64; 3] {
    let v0 = tri[1] - tri[0];
    let v1 = tri[2] - tri[0];
    let v2 = p - tri[0];

    let d00 = v0.dot(v0);
    let d01 = v0.dot(v1);
    let d11 = v1.dot(v1);
    let d20 = v2.dot(v0);
    let d21 = v2.dot(v1);

    let denom = d00 * d11 - d01 * d01;
    if denom.abs() < f64::MIN_POSITIVE {
        // A degenerate triangle has no barycentric frame. Reporting the first
        // corner keeps the caller on the "at a vertex" path, which is the
        // conservative choice.
        return [1.0, 0.0, 0.0];
    }

    let v = (d11 * d20 - d01 * d21) / denom;
    let w = (d00 * d21 - d01 * d20) / denom;
    [1.0 - v - w, v, w]
}

/// The angle subtended at `a` by the triangle `a, b, c`.
fn interior_angle(a: Vec3<f64>, b: Vec3<f64>, c: Vec3<f64>) -> f64 {
    let u = (b - a).normalize_or(Vec3::zero());
    let v = (c - a).normalize_or(Vec3::zero());
    u.dot(v).clamp(-1.0, 1.0).acos()
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_autodiff::{Tape, Var};
    use igc_geom::primitives;

    fn cube() -> Mesh<f64> {
        primitives::box_mesh::<f64>(Vec3::splat(2.0))
    }

    /// A single triangle: a surface with a boundary, and so no interior.
    fn open_triangle() -> Mesh<f64> {
        Mesh::from_triangles(
            vec![Vec3::zero(), Vec3::unit_x(), Vec3::unit_y()],
            vec![0, 1, 2],
        )
    }

    fn sphere() -> Mesh<f64> {
        primitives::sphere_mesh::<f64>(1.0, 64, 32)
    }

    #[test]
    fn the_sign_is_negative_inside_and_positive_outside() {
        let mesh = cube();
        let field = SignedDistance::build(&mesh).unwrap();
        assert_eq!(field.sign_at(Vec3::zero()), -1.0);
        assert_eq!(field.sign_at(Vec3::new(0.5, 0.5, 0.5)), -1.0);
        assert_eq!(field.sign_at(Vec3::new(5.0, 0.0, 0.0)), 1.0);
        assert_eq!(field.sign_at(Vec3::new(1.5, 1.5, 1.5)), 1.0);
    }

    #[test]
    fn the_magnitude_matches_the_analytic_distance_for_a_sphere() {
        let mesh = sphere();
        let field = SignedDistance::build(&mesh).unwrap();

        // Far enough from the surface that the tessellation's faceting is a
        // small fraction of the distance being measured.
        let queries = vec![
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
            Vec3::new(0.0, 0.0, 0.25),
        ];
        let got = signed_distances(&queries, &mesh, &field);
        for (q, d) in queries.iter().zip(&got) {
            let exact = q.length() - 1.0;
            assert!((d - exact).abs() < 2e-3, "at {q:?}: {d} vs {exact}");
        }
    }

    #[test]
    fn the_sign_is_right_at_a_concave_edge() {
        // The case the naive nearest-face-normal test gets wrong. An L-shaped
        // solid has a reentrant edge; points just inside it are inside the
        // solid but nearest to a *shared edge* whose two faces disagree.
        let mesh = l_bracket();
        let field = SignedDistance::build(&mesh).unwrap();

        // The reentrant edge runs along z at (x, y) = (1, 1).
        // Just inside the material, on the diagonal that bisects the notch.
        for t in [0.02, 0.05, 0.1] {
            let inside = Vec3::new(1.0 - t, 1.0 - t, 0.5);
            assert_eq!(
                field.sign_at(inside),
                -1.0,
                "{inside:?} is inside the bracket but was called outside"
            );
        }

        // And just outside it, in the notch.
        for t in [0.02, 0.05, 0.1] {
            let outside = Vec3::new(1.0 + t, 1.0 + t, 0.5);
            assert_eq!(
                field.sign_at(outside),
                1.0,
                "{outside:?} is in the notch but was called inside"
            );
        }
    }

    #[test]
    fn the_sign_is_right_near_a_vertex() {
        // The other case the naive test gets wrong: the nearest point is a
        // corner, where every incident face has a different normal.
        let mesh = cube();
        let field = SignedDistance::build(&mesh).unwrap();

        let corner = Vec3::new(1.0, 1.0, 1.0);
        let outward = corner * 1.2;
        let inward = corner * 0.8;
        assert_eq!(field.sign_at(outward), 1.0);
        assert_eq!(field.sign_at(inward), -1.0);
    }

    #[test]
    fn the_field_is_continuous_across_the_surface() {
        // A sign error shows up as a discontinuity of twice the distance. This
        // walks a line clean through the solid and checks that consecutive
        // samples never jump by more than the step they are apart.
        let mesh = l_bracket();
        let field = SignedDistance::build(&mesh).unwrap();

        let steps = 400;
        let mut previous: Option<f64> = None;
        for i in 0..=steps {
            let t = -1.0 + 4.0 * (i as f64 / steps as f64);
            let p = Vec3::new(t, 0.5, 0.5);
            let d = signed_distances(&[p], &mesh, &field)[0];
            if let Some(prev) = previous {
                // A signed distance field is 1-Lipschitz, so the change cannot
                // exceed the distance travelled, plus room for the tessellation.
                assert!(
                    (d - prev).abs() < 4.0 / steps as f64 + 1e-9,
                    "jump of {} at t={t}",
                    (d - prev).abs()
                );
            }
            previous = Some(d);
        }
    }

    #[test]
    fn the_zero_set_is_the_surface() {
        let mesh = cube();
        let field = SignedDistance::build(&mesh).unwrap();
        let on_surface = vec![
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, -1.0, 0.3),
            Vec3::new(0.25, 0.5, 1.0),
        ];
        for d in signed_distances(&on_surface, &mesh, &field) {
            assert!(d.abs() < 1e-12, "{d} should be zero on the surface");
        }
    }

    #[test]
    fn the_field_differentiates_back_to_the_mesh() {
        // Moving the +x face outward must push the field at a point beyond it
        // down by exactly as much: d(distance)/d(face position) = -1.
        let _tape = Tape::scope();
        let (mesh, vars) = cube().as_variables();
        let field = SignedDistance::build(&mesh).unwrap();

        let query = Vec3::new(3.0, 0.0, 0.0).map(Var::from_f64);
        let d = signed_distances(&[query], &mesh, &field)[0];
        let g = d.backward();

        // The nearest point is on the +x face; the three vertices carrying it
        // share the derivative, and it sums to -1 in x.
        let total_x: f64 = (0..mesh.num_vertices())
            .filter(|v| mesh.positions[*v].x().value() > 0.0)
            .map(|v| g.wrt(vars[v * 3]))
            .sum();
        assert!((total_x + 1.0).abs() < 1e-9, "got {total_x}, expected -1");
    }

    #[test]
    fn the_field_gradient_matches_finite_differences() {
        // The check that separates "the tape recorded something" from "the tape
        // recorded the right thing". A single-query test can pass with a
        // gradient that is right only for the easy case; this uses queries
        // inside, outside, near a face and near a corner, and compares against
        // a central difference of the same loss.
        let mesh = primitives::sphere_mesh::<f64>(1.0, 16, 8);
        // Every query is nearer to one triangle than to any other. The centre
        // of a sphere is deliberately *not* here — see the test below for why
        // its gradient is undefined however correctly it is computed.
        let queries = vec![
            Vec3::new(0.4, 0.2, -0.3),
            Vec3::new(0.55, 0.1, 0.05),
            Vec3::new(1.6, 0.0, 0.0),
            Vec3::new(0.0, -1.3, 0.2),
            Vec3::new(0.7, 0.7, 0.7),
        ];

        // The loss, as a plain function of a mesh.
        let loss_of = |m: &Mesh<f64>| -> f64 {
            let field = SignedDistance::build(m).unwrap();
            signed_distances(&queries, m, &field)
                .iter()
                .map(|d| d * d)
                .sum()
        };

        let analytic: Vec<f64> = {
            let _tape = Tape::scope();
            let (tracked, vars) = mesh.as_variables();
            let field = SignedDistance::build(&tracked).unwrap();
            let lifted: Vec<Vec3<Var>> = queries.iter().map(|q| q.map(Var::from_f64)).collect();
            let loss: Var = signed_distances(&lifted, &tracked, &field)
                .iter()
                .map(|d| *d * *d)
                .sum();
            let g = loss.backward();
            vars.iter().map(|v| g.wrt(*v)).collect()
        };

        // A step small enough to be linear and large enough not to be noise.
        let h = 1e-7;
        let mut checked = 0;
        for i in (0..mesh.num_vertices() * 3).step_by(7) {
            let (vertex, axis) = (i / 3, i % 3);

            let mut forward = mesh.clone();
            forward.positions[vertex][axis] += h;
            let mut backward = mesh.clone();
            backward.positions[vertex][axis] -= h;

            let numeric = (loss_of(&forward) - loss_of(&backward)) / (2.0 * h);
            let tolerance = 1e-5 + 1e-4 * numeric.abs();
            assert!(
                (numeric - analytic[i]).abs() < tolerance,
                "vertex {vertex} axis {axis}: tape says {}, finite difference says {numeric}",
                analytic[i]
            );
            checked += 1;
        }
        assert!(checked > 20, "only {checked} coordinates were compared");
    }

    #[test]
    fn the_distance_is_defined_at_the_centre_but_its_gradient_is_not() {
        // Worth stating, because it looks like a bug the first time it bites.
        //
        // At the centre of a sphere every triangle is equidistant. The distance
        // is perfectly well defined and correct; which triangle *supplies* it is
        // an arbitrary tie-break inside the search. So the value is stable and
        // the derivative is not: an arbitrarily small vertex movement can hand
        // the role to a different triangle, and the gradient jumps to that one.
        //
        // This is not a defect in the tape. The distance to a surface is simply
        // not differentiable on the medial axis — the set of points with more
        // than one nearest point — and the centre of a sphere is the extreme
        // case of it. Encodings avoid the problem in practice by truncating:
        // a band around the surface excludes the medial axis, which is one more
        // reason `fit_to_field` truncates.
        let mesh = primitives::sphere_mesh::<f64>(1.0, 16, 8);
        let centre = Vec3::zero();

        let field = SignedDistance::build(&mesh).unwrap();
        let d = signed_distances(&[centre], &mesh, &field)[0];

        // The value is right: one radius inside, less the faceting of a coarse
        // tessellation.
        assert!(d < 0.0, "the centre must be inside");
        assert!(
            (d.abs() - 1.0).abs() < 0.05,
            "expected about one radius, got {d}"
        );

        // And it is stable under perturbation, even though its attribution is
        // not.
        let mut nudged = mesh.clone();
        nudged.positions[35][0] += 1e-7;
        let nudged_field = SignedDistance::build(&nudged).unwrap();
        let after = signed_distances(&[centre], &nudged, &nudged_field)[0];
        assert!((d - after).abs() < 1e-6, "{d} vs {after}");
    }

    #[test]
    fn an_open_mesh_is_refused_and_directed_somewhere_useful() {
        let open = open_triangle();
        let err = SignedDistance::build(&open).unwrap_err();
        assert!(err.is_caller_correctable());
        let text = format!("{err}");
        assert!(text.contains("unsigned_distances"), "{text}");
        assert!(text.contains("boundary edge"), "{text}");
    }

    #[test]
    fn an_open_mesh_still_has_an_unsigned_field() {
        let open = open_triangle();
        let bvh = Bvh::build(&open).unwrap();
        let d = unsigned_distances(&[Vec3::new(0.0, 0.0, 2.0)], &open, &bvh);
        assert!((d[0] - 2.0).abs() < 1e-12);
    }

    #[test]
    fn an_inside_out_mesh_gives_the_same_field() {
        // The defect the conformance harness found: this used to be refused.
        // A closed surface bounds the same region whichever way it is wound, so
        // the field must come out identical — not merely computable.
        let upright = cube();
        let mut inverted = upright.clone();
        inverted.reverse_winding();

        let a = SignedDistance::build(&upright).unwrap();
        let b = SignedDistance::build(&inverted).unwrap();
        assert_eq!(a.orientation(), 1.0);
        assert_eq!(b.orientation(), -1.0);

        let queries = vec![
            Vec3::zero(),
            Vec3::new(0.5, 0.25, -0.75),
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::new(1.2, 1.2, 1.2),
            Vec3::new(-0.9, 0.0, 0.0),
        ];
        let from_upright = signed_distances(&queries, &upright, &a);
        let from_inverted = signed_distances(&queries, &inverted, &b);

        for ((q, x), y) in queries.iter().zip(&from_upright).zip(&from_inverted) {
            assert!((x - y).abs() < 1e-12, "at {q:?}: {x} vs {y}");
        }
        // And the answers are the ones geometry gives, not merely consistent.
        assert!(
            (from_inverted[0] + 1.0).abs() < 1e-12,
            "the centre is 1 inside"
        );
        assert!(
            (from_inverted[2] - 2.0).abs() < 1e-12,
            "3 units out is 2 outside"
        );
    }

    #[test]
    fn an_inside_out_concave_solid_also_agrees() {
        // The cube is convex, where a wrong pseudonormal can still look right.
        // The bracket has a reentrant edge, which is where the orientation and
        // the pseudonormal have to compose correctly.
        let upright = l_bracket();
        let mut inverted = upright.clone();
        inverted.reverse_winding();

        let a = SignedDistance::build(&upright).unwrap();
        let b = SignedDistance::build(&inverted).unwrap();

        for i in 0..500 {
            let t = i as f64;
            let p = Vec3::new(
                -0.5 + 3.0 * ((t * 0.7).sin() * 0.5 + 0.5),
                -0.5 + 3.0 * ((t * 1.3).cos() * 0.5 + 0.5),
                0.5,
            );
            assert_eq!(a.sign_at(p), b.sign_at(p), "at {p:?}");
        }
    }

    #[test]
    fn a_closed_surface_enclosing_nothing_is_refused() {
        // The one orientation case that really has no answer: with no interior
        // there is no side to be inside of.
        let flat = Mesh::from_triangles(
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            ],
            // The same triangle twice, facing both ways: closed, zero volume.
            vec![0, 1, 2, 0, 2, 1],
        );
        let err = SignedDistance::build(&flat).unwrap_err();
        assert!(format!("{err}").contains("encloses nothing"), "{err}");
    }

    /// An L-shaped prism: a 2x2x1 block with one 1x1x1 quadrant removed, so it
    /// has exactly one reentrant (concave) vertical edge.
    fn l_bracket() -> Mesh<f64> {
        // Footprint, counter-clockwise viewed from +z.
        let outline = [
            (0.0, 0.0),
            (2.0, 0.0),
            (2.0, 1.0),
            (1.0, 1.0),
            (1.0, 2.0),
            (0.0, 2.0),
        ];
        let (z0, z1) = (0.0, 1.0);

        let mut positions = Vec::new();
        for (x, y) in outline {
            positions.push(Vec3::new(x, y, z0));
        }
        for (x, y) in outline {
            positions.push(Vec3::new(x, y, z1));
        }

        let n = outline.len() as u32;
        let mut indices = Vec::new();

        // Sides.
        for i in 0..n {
            let j = (i + 1) % n;
            let (a, b, c, d) = (i, j, j + n, i + n);
            indices.extend_from_slice(&[a, b, c]);
            indices.extend_from_slice(&[a, c, d]);
        }

        // The footprint is an L, so it fans correctly from the reflex vertex's
        // opposite corner. Vertex 0 sees every other, which a fan from vertex 3
        // (the reflex one) would not.
        for i in 1..n - 1 {
            // Bottom, wound to face -z.
            indices.extend_from_slice(&[0, i + 1, i]);
            // Top, wound to face +z.
            indices.extend_from_slice(&[n, n + i, n + i + 1]);
        }

        Mesh::from_triangles(positions, indices)
    }

    #[test]
    fn the_cached_sign_agrees_with_the_searching_one() {
        // `sign_near` exists only to save a tree search. If it ever disagreed
        // with `sign_at`, the grid encodings would differ from the point ones
        // for reasons no caller could see.
        let mesh = l_bracket();
        let field = SignedDistance::build(&mesh).unwrap();

        for i in 0..2000 {
            // A deterministic spread over and around the bracket.
            let t = i as f64;
            let p = Vec3::new(
                -0.5 + 3.0 * ((t * 0.7).sin() * 0.5 + 0.5),
                -0.5 + 3.0 * ((t * 1.3).cos() * 0.5 + 0.5),
                -0.5 + 2.0 * ((t * 2.1).sin() * 0.5 + 0.5),
            );
            let (face, _) = field.bvh.nearest(p);
            assert_eq!(field.sign_at(p), field.sign_near(p, face), "at {p:?}");
        }
    }

    #[test]
    fn the_primitive_sphere_is_outward_wound_at_every_tessellation() {
        for (segments, rings) in [(8, 4), (24, 12), (32, 16), (64, 32)] {
            let mesh = primitives::sphere_mesh::<f64>(1.0, segments, rings);
            let volume = mesh.signed_volume();
            assert!(
                volume > 0.0,
                "sphere {segments}x{rings} has signed volume {volume}"
            );
            SignedDistance::build(&mesh)
                .unwrap_or_else(|e| panic!("sphere {segments}x{rings}: {e}"));
        }
    }

    #[test]
    fn a_field_builds_the_same_from_a_tracked_mesh_as_from_a_plain_one() {
        // The property the whole `Scalar` design rests on: `Mesh<f64>` and
        // `Mesh<Var>` are the same mesh, so anything decided from the values
        // must be decided identically.
        let _tape = Tape::scope();
        let plain = primitives::sphere_mesh::<f64>(1.0, 24, 12);
        let (tracked, _vars) = plain.as_variables();

        assert_eq!(plain.num_vertices(), tracked.num_vertices());
        assert_eq!(plain.indices, tracked.indices);
        assert!(
            (plain.signed_volume() - tracked.signed_volume().value()).abs() < 1e-9,
            "plain {} vs tracked {}",
            plain.signed_volume(),
            tracked.signed_volume().value()
        );

        SignedDistance::build(&plain).expect("plain");
        SignedDistance::build(&tracked).expect("tracked");
    }

    #[test]
    fn the_test_bracket_is_actually_a_closed_solid() {
        // The fixture above is doing real work in three tests; if it were not
        // closed, or were wound inside out, those tests would be testing the
        // error path instead and still passing.
        let mesh = l_bracket();
        let adjacency = Adjacency::build(&mesh);
        assert!(adjacency.is_watertight(), "the bracket is not watertight");
        // 2x2x1 less a 1x1x1 quadrant.
        assert!((mesh.volume().unwrap() - 3.0).abs() < 1e-12);
    }
}
