//! Mass properties: what a physics engine and an FEA solver actually need.
//!
//! ## Why this is not just "volume"
//!
//! Handing a mesh to a rigid-body engine requires three things, and only the
//! first is commonly computed: the mass, the centre of mass, and the **inertia
//! tensor**. Get the third wrong and the body has the right weight in the right
//! place and spins incorrectly — which is the failure that looks like a physics
//! bug and is a geometry bug.
//!
//! Most engines will compute an inertia tensor for you from a convex hull or a
//! bounding box. For a bracket with a hole in it, or a scanned part, neither is
//! close.
//!
//! ## The method
//!
//! The divergence theorem, applied per triangle. Each face of a closed mesh,
//! together with the origin, forms a tetrahedron whose signed volume and second
//! moments have closed forms; summing them over the surface integrates the
//! solid. Faces on the far side contribute negative volume and cancel, which is
//! why the origin can be anywhere and why an inverted mesh produces a negative
//! mass rather than a plausible wrong one.
//!
//! Everything here is generic over the scalar type, so mass properties are
//! differentiable with respect to vertex positions. That is what lets an
//! optimiser target a *mass property* — "make this bracket 200 grams with its
//! centre of mass on the axis" is then an objective rather than an iteration of
//! guesses.

use igc_autodiff::{Scalar, scalar::stable_sum};
use igc_core::{IronError, Mat3, Result, Vec3};
use igc_geom::{Adjacency, Mesh};

/// The mass properties of a solid.
///
/// Reported for unit density unless a density is given; mass, inertia and the
/// products of inertia all scale linearly with it, so the caller can rescale
/// afterwards without recomputing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassProperties<S: Scalar = f64> {
    /// Enclosed volume, in cubic model units.
    pub volume: S,
    /// Mass, which is volume times density.
    pub mass: S,
    /// Centre of mass.
    pub centre_of_mass: Vec3<S>,
    /// Inertia tensor **about the centre of mass**, in the model's axes.
    ///
    /// About the centre of mass rather than the origin, because that is what
    /// every rigid-body engine's API asks for. An inertia tensor about the
    /// origin is a different matrix, and substituting one for the other gives a
    /// body that tumbles as though it were much larger than it is.
    pub inertia: Mat3<S>,
    /// Surface area.
    pub area: S,
}

impl<S: Scalar> MassProperties<S> {
    /// The inertia tensor about an arbitrary point, by the parallel-axis
    /// theorem.
    pub fn inertia_about(&self, point: Vec3<S>) -> Mat3<S> {
        let r = self.centre_of_mass - point;
        let shift = Mat3::from_diagonal(Vec3::splat(r.length_squared())) - Mat3::outer(r, r);
        self.inertia + shift.scaled(self.mass)
    }

    /// The diagonal of the inertia tensor: the moments about the model's own
    /// axes through the centre of mass.
    pub fn principal_moments_of_axes(&self) -> Vec3<S> {
        Vec3::new(
            self.inertia.at(0, 0),
            self.inertia.at(1, 1),
            self.inertia.at(2, 2),
        )
    }

    /// Radius of gyration about each model axis.
    ///
    /// The length at which a point mass would have the same moment. Structural
    /// engineers reason in these rather than in raw second moments, because the
    /// units are comparable with the part's own dimensions.
    pub fn radii_of_gyration(&self) -> Vec3<S> {
        if self.mass.value().abs() < 1e-30 {
            return Vec3::zero();
        }
        self.principal_moments_of_axes()
            .map(|i| (i / self.mass).max(S::ZERO).sqrt())
    }

    pub fn to_f64(&self) -> MassProperties<f64> {
        MassProperties {
            volume: self.volume.value(),
            mass: self.mass.value(),
            centre_of_mass: self.centre_of_mass.to_f64(),
            inertia: self.inertia.to_f64(),
            area: self.area.value(),
        }
    }
}

/// The second-moment integral over the canonical tetrahedron `(0, e1, e2, e3)`.
///
/// `∫ u u^T du` over that tetrahedron is `1/60` on the diagonal and `1/120` off
/// it. Every other tetrahedron is a linear image of this one, so its integral
/// follows by a change of variables — which is what keeps this to one matrix
/// multiply per face instead of a per-face derivation.
fn canonical_second_moment<S: Scalar>() -> Mat3<S> {
    let diagonal = S::from_f64(1.0 / 60.0);
    let off = S::from_f64(1.0 / 120.0);
    Mat3::from_columns(
        Vec3::new(diagonal, off, off),
        Vec3::new(off, diagonal, off),
        Vec3::new(off, off, diagonal),
    )
}

/// Compute mass properties, refusing an open mesh.
///
/// ## Why it refuses
///
/// The integral is only the volume of a solid when the surface encloses one. On
/// an open shell it still produces numbers — they are the integral over a
/// surface that does not bound anything, and they depend on where the origin
/// happens to be. Handing those to a physics engine yields a body whose
/// behaviour cannot be explained by looking at it.
pub fn mass_properties<S: Scalar>(mesh: &Mesh<S>, density: f64) -> Result<MassProperties<S>> {
    if !density.is_finite() || density <= 0.0 {
        return Err(IronError::invalid_parameter(
            "density",
            format!("must be a positive, finite number, got {density}"),
        ));
    }

    let boundary = Adjacency::build(mesh).boundary_edge_count();
    if boundary > 0 {
        return Err(IronError::precondition(
            "mass_properties",
            "a closed mesh, since an open surface encloses no solid to have a mass",
            format!("{boundary} boundary edge(s)"),
        ));
    }

    Ok(mass_properties_unchecked(mesh, density))
}

/// Compute mass properties without checking that the mesh is closed.
///
/// For callers that have already established closure, or that want the numbers
/// anyway — the sign of the volume is a useful diagnostic even on geometry that
/// is not a solid, because a negative value means the winding is inverted.
pub fn mass_properties_unchecked<S: Scalar>(mesh: &Mesh<S>, density: f64) -> MassProperties<S> {
    let triangulated = mesh.triangulated();
    let canonical = canonical_second_moment::<S>();
    let six = S::from_f64(6.0);
    let quarter = S::from_f64(0.25);

    let mut volume_terms = Vec::with_capacity(triangulated.num_faces());
    let mut moment_terms = Vec::with_capacity(triangulated.num_faces());
    // The second-moment matrix about the origin, accumulated per face.
    let mut covariance = Mat3::zero();

    for f in 0..triangulated.num_faces() {
        let Some([a, b, c]) = triangulated.triangle(f) else {
            continue;
        };

        // The tetrahedron (origin, a, b, c). Its signed volume is the scalar
        // triple product over six; faces on the far side of the solid give a
        // negative value and cancel, which is what makes the origin arbitrary.
        let basis = Mat3::from_columns(a, b, c);
        let determinant = basis.determinant();
        let tetra_volume = determinant / six;

        volume_terms.push(tetra_volume);
        // The tetrahedron's centroid is the mean of its four corners, one of
        // which is the origin.
        moment_terms.push((a + b + c) * quarter * tetra_volume);

        // Change of variables: ∫ x x^T dV = det(A) · A (∫ u u^T du) A^T.
        let transformed = basis * canonical * basis.transpose();
        covariance = covariance + transformed.scaled(determinant);
    }

    let volume = stable_sum(volume_terms);
    let moment: Vec3<S> = moment_terms.into_iter().sum();

    let centre = if volume.value().abs() > 1e-30 {
        moment / volume
    } else {
        // A degenerate or empty solid has no centre of mass; the origin is the
        // least surprising answer and keeps every downstream formula finite.
        Vec3::zero()
    };

    let mass = volume * S::from_f64(density);

    // The inertia tensor is trace(C)·I − C, scaled by density. The covariance
    // matrix C holds ∫ x x^T; inertia integrates |x|²δ − x x^T, and the trace
    // of C is exactly ∫ |x|².
    let trace = covariance.trace();
    let about_origin = Mat3::from_diagonal(Vec3::splat(trace)) - covariance;
    let about_origin = about_origin.scaled(S::from_f64(density));

    // Parallel axis, to move it from the origin to the centre of mass.
    let displacement =
        Mat3::from_diagonal(Vec3::splat(centre.length_squared())) - Mat3::outer(centre, centre);
    let inertia = about_origin - displacement.scaled(mass);

    MassProperties {
        volume,
        mass,
        centre_of_mass: centre,
        inertia,
        area: mesh.surface_area(),
    }
}

/// The principal moments of inertia and the axes they act about.
///
/// Returned in ascending order of moment, so the first axis is the one the body
/// spins about most easily.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrincipalAxes {
    /// Moments, ascending.
    pub moments: [f64; 3],
    /// The axis each moment acts about, in the same order.
    pub axes: [Vec3<f64>; 3],
}

impl PrincipalAxes {
    /// Whether the body is inertially symmetric about its long axis, to within
    /// `tolerance` as a fraction of the largest moment.
    ///
    /// Worth knowing before simulating: a body with two equal principal moments
    /// has no preferred orientation about that axis, and an integrator that
    /// assumes one will drift.
    pub fn is_axisymmetric(&self, tolerance: f64) -> bool {
        let scale = self.moments[2].abs().max(1e-30);
        (self.moments[1] - self.moments[0]).abs() / scale <= tolerance
            || (self.moments[2] - self.moments[1]).abs() / scale <= tolerance
    }
}

/// Diagonalise a symmetric inertia tensor.
///
/// By the cyclic Jacobi method: repeatedly zero the largest off-diagonal entry
/// with a plane rotation. For a symmetric 3x3 it converges in a handful of
/// sweeps, is unconditionally stable, and — unlike a characteristic-polynomial
/// solution — does not lose accuracy when two eigenvalues are close, which is
/// exactly the case for the axisymmetric parts that make up most of mechanical
/// engineering.
///
/// Computed in `f64` rather than generically: this is a numerical
/// decomposition, not part of the model, and its iteration count depends on the
/// values — so recording it on a tape would make the recorded computation differ
/// between otherwise identical calls.
pub fn principal_axes(inertia: &Mat3<f64>) -> PrincipalAxes {
    let mut a = *inertia;
    let mut rotation = Mat3::<f64>::identity();

    for _ in 0..32 {
        // The largest off-diagonal magnitude, and where it is.
        let mut p = 0;
        let mut q = 1;
        let mut largest = a.at(0, 1).abs();
        for (i, j) in [(0, 2), (1, 2)] {
            if a.at(i, j).abs() > largest {
                largest = a.at(i, j).abs();
                p = i;
                q = j;
            }
        }
        if largest < 1e-15 {
            break;
        }

        // The rotation angle that zeroes (p, q).
        let theta = 0.5 * (2.0 * a.at(p, q)).atan2(a.at(q, q) - a.at(p, p));
        let (sin, cos) = theta.sin_cos();

        let mut jacobi = Mat3::<f64>::identity();
        jacobi.set(p, p, cos);
        jacobi.set(q, q, cos);
        jacobi.set(p, q, sin);
        jacobi.set(q, p, -sin);

        a = jacobi.transpose() * a * jacobi;
        rotation = rotation * jacobi;
    }

    let mut pairs = [
        (a.at(0, 0), rotation.c[0]),
        (a.at(1, 1), rotation.c[1]),
        (a.at(2, 2), rotation.c[2]),
    ];
    // Ascending, so the first axis is the one the body spins about most easily.
    pairs.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));

    PrincipalAxes {
        moments: [pairs[0].0, pairs[1].0, pairs[2].0],
        axes: [pairs[0].1, pairs[1].1, pairs[2].1],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_autodiff::Tape;
    use igc_geom::primitives;
    use std::f64::consts::PI;

    fn approx(a: f64, b: f64, tolerance: f64, what: &str) {
        assert!(
            (a - b).abs() <= tolerance * b.abs().max(1.0),
            "{what}: got {a}, expected {b}"
        );
    }

    #[test]
    fn a_cube_matches_the_analytic_inertia_tensor() {
        // A solid cube of side s about its centre: I = m s² / 6 on each axis,
        // and zero products of inertia.
        let side = 2.0;
        let cube = primitives::box_mesh::<f64>(Vec3::splat(side));
        let properties = mass_properties(&cube, 1.0).unwrap();

        approx(properties.volume, side.powi(3), 1e-12, "volume");
        approx(properties.mass, side.powi(3), 1e-12, "mass");
        assert!(properties.centre_of_mass.length() < 1e-12);

        let expected = properties.mass * side * side / 6.0;
        for axis in 0..3 {
            approx(properties.inertia.at(axis, axis), expected, 1e-12, "moment");
        }
        for (i, j) in [(0, 1), (0, 2), (1, 2)] {
            assert!(
                properties.inertia.at(i, j).abs() < 1e-12,
                "a cube has no products of inertia, got {}",
                properties.inertia.at(i, j)
            );
        }
    }

    #[test]
    fn a_sphere_matches_the_analytic_inertia_tensor() {
        // I = 2 m r² / 5 about every axis.
        let radius = 1.5;
        let sphere = primitives::sphere_mesh::<f64>(radius, 96, 48);
        let properties = mass_properties(&sphere, 1.0).unwrap();

        approx(
            properties.volume,
            4.0 / 3.0 * PI * radius.powi(3),
            2e-3,
            "volume",
        );
        let expected = 0.4 * properties.mass * radius * radius;
        for axis in 0..3 {
            approx(properties.inertia.at(axis, axis), expected, 5e-3, "moment");
        }
    }

    #[test]
    fn a_cylinder_matches_the_analytic_inertia_tensor() {
        // About its own axis: I = m r² / 2. About a transverse axis:
        // I = m (3r² + h²) / 12. The difference between the two is what makes a
        // cylinder a good test — a wrong tensor usually gets one and not both.
        let (radius, height) = (1.0, 4.0);
        let cylinder = primitives::cylinder_mesh::<f64>(radius, height, 256);
        let properties = mass_properties(&cylinder, 1.0).unwrap();

        let axial = 0.5 * properties.mass * radius * radius;
        let transverse = properties.mass * (3.0 * radius * radius + height * height) / 12.0;

        approx(properties.inertia.at(2, 2), axial, 5e-3, "axial moment");
        approx(
            properties.inertia.at(0, 0),
            transverse,
            5e-3,
            "transverse moment",
        );
        approx(
            properties.inertia.at(1, 1),
            transverse,
            5e-3,
            "transverse moment",
        );
    }

    #[test]
    fn the_origin_does_not_affect_the_answer() {
        // The divergence-theorem formulation should be translation-covariant:
        // move the mesh, and only the centre of mass moves.
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let at_origin = mass_properties(&cube, 1.0).unwrap();

        let mut moved = cube.clone();
        let offset = Vec3::new(100.0, -37.0, 9.5);
        for p in &mut moved.positions {
            *p += offset;
        }
        let displaced = mass_properties(&moved, 1.0).unwrap();

        approx(displaced.volume, at_origin.volume, 1e-12, "volume");
        assert!((displaced.centre_of_mass - offset).length() < 1e-9);
        for i in 0..3 {
            for j in 0..3 {
                approx(
                    displaced.inertia.at(i, j),
                    at_origin.inertia.at(i, j),
                    1e-9,
                    "inertia is unchanged by translation",
                );
            }
        }
    }

    #[test]
    fn density_scales_mass_and_inertia_but_not_volume() {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let unit = mass_properties(&cube, 1.0).unwrap();
        // Aluminium, in grams per cubic centimetre.
        let aluminium = mass_properties(&cube, 2.7).unwrap();

        approx(aluminium.volume, unit.volume, 1e-12, "volume");
        approx(aluminium.mass, unit.mass * 2.7, 1e-12, "mass");
        approx(
            aluminium.inertia.at(0, 0),
            unit.inertia.at(0, 0) * 2.7,
            1e-12,
            "inertia",
        );
    }

    #[test]
    fn the_parallel_axis_theorem_round_trips() {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let properties = mass_properties(&cube, 1.0).unwrap();

        // A cube of side s about an axis through a face centre, parallel to an
        // edge: I = m s² / 6 + m (s/2)².
        let corner = Vec3::new(0.0, 0.0, -1.0);
        let shifted = properties.inertia_about(corner);
        let expected = properties.mass * 4.0 / 6.0 + properties.mass * 1.0;
        approx(shifted.at(0, 0), expected, 1e-9, "shifted moment");
    }

    #[test]
    fn an_open_mesh_is_refused_with_a_reason() {
        let plane = primitives::plane_mesh::<f64>(2.0, 2.0, 2, 2);
        let err = mass_properties(&plane, 1.0).unwrap_err();
        assert!(err.to_string().contains("encloses no solid"), "{err}");
        assert!(err.is_caller_correctable());

        // And the unchecked form still answers, for callers who want the sign.
        assert!(mass_properties_unchecked(&plane, 1.0).volume.is_finite());
    }

    #[test]
    fn a_non_positive_density_is_refused() {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        assert!(mass_properties(&cube, 0.0).is_err());
        assert!(mass_properties(&cube, -1.0).is_err());
        assert!(mass_properties(&cube, f64::NAN).is_err());
    }

    #[test]
    fn an_inverted_solid_reports_a_negative_mass_rather_than_a_plausible_one() {
        // The diagnostic that catches an inside-out import before it reaches a
        // physics engine.
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        cube.reverse_winding();
        let properties = mass_properties(&cube, 1.0).unwrap();
        assert!(properties.mass < 0.0, "got {}", properties.mass);
    }

    #[test]
    fn principal_axes_of_a_cube_are_degenerate_and_equal() {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let properties = mass_properties(&cube, 1.0).unwrap();
        let principal = principal_axes(&properties.inertia);

        let expected = properties.mass * 4.0 / 6.0;
        for moment in principal.moments {
            approx(moment, expected, 1e-9, "principal moment");
        }
        assert!(principal.is_axisymmetric(1e-6));
    }

    #[test]
    fn principal_axes_of_a_rotated_bar_recover_its_own_axes() {
        // A long bar, rotated 30 degrees about z. Its smallest principal moment
        // must lie along the bar, wherever the bar is pointing — which is the
        // whole point of computing principal axes rather than reading the
        // diagonal.
        use igc_core::{Mat4, Quat};

        let mut bar = primitives::box_mesh::<f64>(Vec3::new(10.0, 1.0, 1.0));
        let angle = 30f64.to_radians();
        bar.transform(&Mat4::from_linear_translation(
            Quat::from_axis_angle(Vec3::unit_z(), angle).to_mat3(),
            Vec3::zero(),
        ));

        let properties = mass_properties(&bar, 1.0).unwrap();
        let principal = principal_axes(&properties.inertia);

        // The easiest axis to spin about is the long one.
        let long_axis = Vec3::new(angle.cos(), angle.sin(), 0.0);
        let alignment = principal.axes[0].dot(long_axis).abs();
        assert!(alignment > 0.999, "got alignment {alignment}");
        assert!(principal.moments[0] < principal.moments[1]);

        // And it *is* inertially axisymmetric, which is worth asserting because
        // it is not obvious: the bar is a square prism, not a cylinder, but a
        // square cross-section has equal second moments about both transverse
        // axes, so it has no preferred orientation about its length either.
        assert!(principal.is_axisymmetric(1e-3));
        approx(
            principal.moments[1],
            principal.moments[2],
            1e-6,
            "the two transverse moments of a square bar are equal",
        );
    }

    #[test]
    fn radii_of_gyration_are_comparable_with_the_parts_own_size() {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let radii = mass_properties(&cube, 1.0).unwrap().radii_of_gyration();
        // s / sqrt(6) for a cube of side s.
        approx(radii.x(), 2.0 / 6f64.sqrt(), 1e-9, "radius of gyration");
    }

    #[test]
    fn mass_properties_are_differentiable_with_respect_to_the_shape() {
        // The property that makes "hit this mass and centre of mass" an
        // objective rather than a search.
        let _scope = Tape::scope();
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let (differentiable, params) = cube.as_variables();

        let properties = mass_properties_unchecked(&differentiable, 2.7);
        assert!((properties.mass.value() - 8.0 * 2.7).abs() < 1e-9);

        let gradients = properties.mass.backward();
        assert!(gradients.is_finite());
        assert!(
            gradients.norm(&params) > 0.0,
            "mass must depend on where the vertices are"
        );

        // And so does a component of the inertia tensor.
        let _scope2 = Tape::scope();
        let (again, params2) = cube.as_variables();
        let moment = mass_properties_unchecked(&again, 1.0).inertia.at(2, 2);
        let g = moment.backward();
        assert!(g.is_finite() && g.norm(&params2) > 0.0);
    }

    #[test]
    fn a_thin_walled_tube_differs_from_a_solid_cylinder() {
        // The case a convex hull or a bounding box gets badly wrong, and the
        // reason this is computed from the actual surface: a tube's mass is far
        // from its axis, so its axial moment is nearly m r² rather than m r²/2.
        let outer = primitives::cylinder_mesh::<f64>(1.0, 2.0, 128);
        let mut inner = primitives::cylinder_mesh::<f64>(0.9, 2.0, 128);
        // An inward-facing inner wall subtracts, which is exactly how a void is
        // represented in a closed surface.
        inner.reverse_winding();

        let mut tube = outer.clone();
        tube.append(&inner);

        let solid = mass_properties(&outer, 1.0).unwrap();
        let hollow = mass_properties_unchecked(&tube, 1.0);

        assert!(
            hollow.mass < solid.mass * 0.25,
            "the tube should be much lighter"
        );
        // Axial moment per unit mass: m r²/2 for the solid, closer to m r² here.
        let solid_ratio = solid.inertia.at(2, 2) / solid.mass;
        let hollow_ratio = hollow.inertia.at(2, 2) / hollow.mass;
        assert!(
            hollow_ratio > solid_ratio * 1.5,
            "solid {solid_ratio}, hollow {hollow_ratio}"
        );
    }
}
