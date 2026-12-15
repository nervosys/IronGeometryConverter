//! Putting a model into a canonical frame, and getting predictions back out of it.
//!
//! ## The problem this solves
//!
//! A network trained on geometry sees coordinates. A bracket in millimetres and
//! the same bracket in metres are the same shape and completely different
//! inputs, and a model asked to learn that they are the same will spend its
//! capacity learning to undo a unit conversion the caller already knew about.
//! Canonicalisation is not a nicety; without it the encoding is not a function
//! of the shape.
//!
//! ## Why the transform is recorded rather than applied and forgotten
//!
//! Every consumer eventually wants to come back. A predicted displacement, a
//! reconstructed surface, a sampled point — all of them arrive in canonical
//! space and mean nothing until they are returned to the units the part is
//! actually manufactured in. The engine's position everywhere else is that a
//! file which declares its units is authoritative; silently normalising and
//! discarding the transform would throw that away at precisely the boundary
//! where it is hardest to notice. So [`Normalization`] is a value the caller
//! keeps, it travels in the manifest beside the arrays, and [`Normalization::invert`]
//! is the documented way home.
//!
//! ## Why it is deliberately not differentiable
//!
//! `center` and `scale` are `f64`, captured once from the mesh's values and
//! lifted with `S::from_f64` wherever they are used, so they never reach the
//! tape. This is the same rule `igc_ops::Norm` follows, for the same reason: a
//! normaliser derived from the thing being optimised is a normaliser the
//! optimiser can cheat. If the scale were differentiable, a model could reduce
//! any distance-based loss by shrinking the geometry — improving the number
//! while making the shape worse, which is the exact failure normalisation is
//! supposed to prevent.

use igc_autodiff::Scalar;
use igc_core::{Aabb3, IronError, Result, Vec3};
use igc_geom::Mesh;
use serde::{Deserialize, Serialize};

/// Which canonical volume the geometry is fitted into.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Canonical {
    /// Fitted into `[-1, 1]³` — the longest axis just touches the faces.
    ///
    /// The right choice for anything laid out on a grid, because the grid and
    /// the model agree on where the boundary is and no resolution is spent on
    /// empty margin.
    UnitCube,
    /// Fitted into the unit sphere — the farthest point from the centre lands
    /// at radius 1.
    ///
    /// The right choice for anything rotation-equivariant, because a cube's
    /// bound depends on the object's orientation and a sphere's does not. A
    /// cube-normalised model that is then rotated no longer fits its own box.
    UnitSphere,
}

impl Canonical {
    pub fn as_str(self) -> &'static str {
        match self {
            Canonical::UnitCube => "unit_cube",
            Canonical::UnitSphere => "unit_sphere",
        }
    }
}

/// A recorded similarity transform between world units and canonical space.
///
/// `canonical = (world - center) / scale`, and `world = canonical * scale + center`.
/// Uniform and translation-only by construction: it never rotates, so a
/// prediction's orientation means the same thing in both spaces, and it never
/// scales one axis differently from another, so angles and aspect ratios — the
/// things element quality is made of — survive the round trip unchanged.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Normalization {
    center: Vec3<f64>,
    scale: f64,
    canonical: Canonical,
}

impl Normalization {
    /// Fit to a mesh's vertices.
    pub fn fit<S: Scalar>(mesh: &Mesh<S>, canonical: Canonical) -> Result<Self> {
        if mesh.num_vertices() == 0 {
            return Err(IronError::precondition(
                "normalization",
                "a mesh with at least one vertex",
                "the mesh is empty",
            ));
        }
        let points: Vec<Vec3<f64>> = mesh.positions.iter().map(|p| p.to_f64()).collect();
        Self::fit_points(&points, canonical)
    }

    /// Fit to an explicit set of points.
    ///
    /// Separate from [`Normalization::fit`] because a caller encoding a *pair*
    /// — a mesh and the scan it is being fitted to, say — must normalise both
    /// with one transform or the two encodings are not comparable. Fitting the
    /// union is how that is done.
    pub fn fit_points(points: &[Vec3<f64>], canonical: Canonical) -> Result<Self> {
        if points.is_empty() {
            return Err(IronError::precondition(
                "normalization",
                "at least one point",
                "no points were given",
            ));
        }
        if let Some(bad) = points.iter().find(|p| !p.is_finite()) {
            return Err(IronError::invalid_geometry(format!(
                "a coordinate is not finite ({bad:?}), so no canonical frame can be fitted"
            )));
        }

        let bounds = Aabb3::from_points(points.iter().copied());
        let center = bounds.center();

        let scale = match canonical {
            // Half the longest edge: the extreme along that axis lands on ±1.
            Canonical::UnitCube => bounds.extents().max_component() * 0.5,
            // The farthest vertex from the centre lands at radius 1. Measured
            // from the actual points, not from the box's corner radius, which
            // would leave every model strictly inside the sphere and waste the
            // outer shell.
            Canonical::UnitSphere => points
                .iter()
                .map(|p| (*p - center).length())
                .fold(0.0_f64, f64::max),
        };

        if !scale.is_finite() || scale <= 0.0 {
            return Err(IronError::precondition(
                "normalization",
                "geometry with non-zero extent",
                "every point is at the same position, so there is no scale to normalise by",
            ));
        }

        Ok(Self {
            center,
            scale,
            canonical,
        })
    }

    /// The world-space point that maps to the canonical origin.
    pub fn center(&self) -> Vec3<f64> {
        self.center
    }

    /// World units per canonical unit.
    ///
    /// Multiply a canonical distance by this to get a world distance. This is
    /// the number a caller needs to interpret a predicted SDF value in the
    /// units the part is made in.
    pub fn scale(&self) -> f64 {
        self.scale
    }

    pub fn canonical(&self) -> Canonical {
        self.canonical
    }

    /// World space to canonical space.
    pub fn apply<S: Scalar>(&self, p: Vec3<S>) -> Vec3<S> {
        let c = Vec3::new(
            S::from_f64(self.center.x()),
            S::from_f64(self.center.y()),
            S::from_f64(self.center.z()),
        );
        (p - c) / S::from_f64(self.scale)
    }

    /// Canonical space back to world space.
    pub fn invert<S: Scalar>(&self, u: Vec3<S>) -> Vec3<S> {
        let c = Vec3::new(
            S::from_f64(self.center.x()),
            S::from_f64(self.center.y()),
            S::from_f64(self.center.z()),
        );
        u * S::from_f64(self.scale) + c
    }

    /// A canonical distance expressed in world units.
    pub fn distance_to_world<S: Scalar>(&self, d: S) -> S {
        d * S::from_f64(self.scale)
    }

    /// A world distance expressed in canonical units.
    pub fn distance_to_canonical<S: Scalar>(&self, d: S) -> S {
        d / S::from_f64(self.scale)
    }

    /// A one-line description for a manifest or a log.
    pub fn summary(&self) -> String {
        let c = self.center;
        format!(
            "{} about ({:.6}, {:.6}, {:.6}) at {:.6} world units per canonical unit",
            self.canonical.as_str(),
            c.x(),
            c.y(),
            c.z(),
            self.scale
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_autodiff::{Tape, Var};
    use igc_geom::primitives;

    fn cube(size: f64) -> Mesh<f64> {
        primitives::box_mesh::<f64>(Vec3::splat(size))
    }

    #[test]
    fn a_cube_fills_the_canonical_cube() {
        let n = Normalization::fit(&cube(4.0), Canonical::UnitCube).unwrap();
        assert!((n.scale() - 2.0).abs() < 1e-12);

        let corner = Vec3::new(2.0, 2.0, 2.0);
        let u = n.apply(corner);
        assert!((u.x() - 1.0).abs() < 1e-12);
        assert!((u.y() - 1.0).abs() < 1e-12);
        assert!((u.z() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn the_unit_sphere_fit_puts_the_farthest_vertex_on_the_surface() {
        let n = Normalization::fit(&cube(2.0), Canonical::UnitSphere).unwrap();
        // A cube of side 2 has its corners at radius sqrt(3).
        assert!((n.scale() - 3.0_f64.sqrt()).abs() < 1e-12);

        let farthest = n.apply(Vec3::new(1.0, 1.0, 1.0)).length();
        assert!((farthest - 1.0).abs() < 1e-12);
    }

    #[test]
    fn the_sphere_fit_is_orientation_independent_where_the_cube_fit_is_not() {
        // The property that decides which normalisation a rotation-equivariant
        // model wants. A cube rotated 45 degrees about Z no longer fits the box
        // it was normalised into; its circumradius has not changed at all.
        let mesh = cube(2.0);
        let rotated: Vec<Vec3<f64>> = mesh
            .positions
            .iter()
            .map(|p| {
                let (s, c) = (
                    std::f64::consts::FRAC_PI_4.sin(),
                    std::f64::consts::FRAC_PI_4.cos(),
                );
                Vec3::new(p.x() * c - p.y() * s, p.x() * s + p.y() * c, p.z())
            })
            .collect();

        let upright_cube = Normalization::fit(&mesh, Canonical::UnitCube).unwrap();
        let turned_cube = Normalization::fit_points(&rotated, Canonical::UnitCube).unwrap();
        assert!((turned_cube.scale() - upright_cube.scale()).abs() > 0.4);

        let upright_ball = Normalization::fit(&mesh, Canonical::UnitSphere).unwrap();
        let turned_ball = Normalization::fit_points(&rotated, Canonical::UnitSphere).unwrap();
        assert!((turned_ball.scale() - upright_ball.scale()).abs() < 1e-12);
    }

    #[test]
    fn the_same_shape_in_different_units_normalises_identically() {
        // The headline claim: a model should not be able to tell millimetres
        // from metres, because they are the same shape.
        let millimetres = Normalization::fit(&cube(1000.0), Canonical::UnitCube).unwrap();
        let metres = Normalization::fit(&cube(1.0), Canonical::UnitCube).unwrap();

        let mm_corner = millimetres.apply(Vec3::splat(500.0));
        let m_corner = metres.apply(Vec3::splat(0.5));
        assert!((mm_corner - m_corner).length() < 1e-12);
    }

    #[test]
    fn translation_is_removed() {
        let mut moved = cube(2.0);
        for p in &mut moved.positions {
            *p += Vec3::new(100.0, -50.0, 7.0);
        }
        let n = Normalization::fit(&moved, Canonical::UnitCube).unwrap();
        assert!((n.center() - Vec3::new(100.0, -50.0, 7.0)).length() < 1e-12);
        assert!(n.apply(Vec3::new(100.0, -50.0, 7.0)).length() < 1e-12);
    }

    #[test]
    fn the_round_trip_is_exact_enough_to_trust() {
        let n = Normalization::fit(&cube(3.0), Canonical::UnitSphere).unwrap();
        for p in [
            Vec3::new(1.5, -0.25, 0.75),
            Vec3::new(-1.5, 1.5, -1.5),
            Vec3::new(0.0, 0.0, 0.0),
        ] {
            let back = n.invert(n.apply(p));
            assert!((back - p).length() < 1e-12, "{p:?} -> {back:?}");
        }
    }

    #[test]
    fn distances_convert_both_ways() {
        let n = Normalization::fit(&cube(10.0), Canonical::UnitCube).unwrap();
        assert!((n.scale() - 5.0).abs() < 1e-12);
        assert!((n.distance_to_world(0.2) - 1.0).abs() < 1e-12);
        assert!((n.distance_to_canonical(1.0) - 0.2).abs() < 1e-12);
    }

    #[test]
    fn the_transform_carries_no_derivative() {
        // The rule that stops a model lowering its loss by shrinking the part.
        // `apply` is differentiable in its argument, and *not* in the scale.
        let _tape = Tape::scope();
        let mesh = cube(4.0);
        let n = Normalization::fit(&mesh, Canonical::UnitCube).unwrap();

        let x = Var::variable(2.0);
        let u = n.apply(Vec3::new(x, Var::from_f64(0.0), Var::from_f64(0.0)));
        let g = u.x().backward();
        // d(canonical)/d(world) is exactly 1/scale, with no term from the scale
        // itself having been measured from this very vertex.
        assert!((g.wrt(x) - 0.5).abs() < 1e-12);
    }

    #[test]
    fn a_degenerate_model_is_refused_rather_than_divided_by_zero() {
        let points = vec![Vec3::new(1.0, 2.0, 3.0); 8];
        let err = Normalization::fit_points(&points, Canonical::UnitCube).unwrap_err();
        assert!(err.is_caller_correctable());
        assert!(format!("{err}").contains("same position"));
    }

    #[test]
    fn a_non_finite_coordinate_is_refused_where_it_arrives() {
        let points = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(f64::NAN, 0.0, 1.0)];
        let err = Normalization::fit_points(&points, Canonical::UnitCube).unwrap_err();
        assert!(format!("{err}").contains("finite"));
    }

    #[test]
    fn an_empty_mesh_is_refused() {
        let err = Normalization::fit(&Mesh::<f64>::new(), Canonical::UnitCube).unwrap_err();
        assert!(format!("{err}").contains("empty"));
    }
}
