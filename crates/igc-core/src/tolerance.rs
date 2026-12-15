//! Scale-relative tolerances.
//!
//! ## Why a type instead of a constant
//!
//! A fixed epsilon is wrong for geometry, and wrong in both directions at once.
//! `1e-9` is far below the noise floor of a bridge measured in metres, so a
//! weld that uses it merges nothing; it is enormous next to a MEMS feature
//! measured in micrometres, so the same weld collapses the part. Both models
//! arrive through the same importer on the same day.
//!
//! Tolerances here are therefore derived from the model's own size, and carried
//! alongside the geometry rather than hard-coded at each call site. The unit of
//! comparison is a fraction of the bounding diagonal, which is the one length
//! every model has and which scales exactly as the model does.

use crate::bounds::Aabb3;
use igc_autodiff::Scalar;
use serde::{Deserialize, Serialize};

/// The comparison thresholds a geometric operation works to.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Tolerance {
    /// Distances closer than this count as coincident, in model units.
    pub linear: f64,
    /// Angles closer than this count as parallel, in radians.
    pub angular: f64,
}

impl Tolerance {
    /// Roughly the precision an f32 pipeline can carry, relative to model size.
    ///
    /// `1e-6` of the diagonal is about 20 bits below the model's own magnitude,
    /// which leaves headroom under f32's 24-bit significand for the arithmetic
    /// between the comparison and whatever produced the numbers. It is also
    /// close to what CAD kernels use for their "model tolerance" default, so
    /// imported solids behave the way their authors expect.
    pub const RELATIVE_DEFAULT: f64 = 1e-6;

    /// One degree, the usual threshold for treating faces as coplanar when
    /// merging or for deciding a normal is smooth across an edge.
    pub const ANGULAR_DEFAULT: f64 = 0.017_453_292_519_943_295;

    pub fn new(linear: f64, angular: f64) -> Self {
        Self { linear, angular }
    }

    /// Tolerances scaled to a model of the given size.
    ///
    /// An empty or degenerate box falls back to an absolute epsilon rather than
    /// zero. A tolerance of exactly zero would make every coincidence test fail,
    /// which turns a welding pass into a no-op and a containment test into a
    /// coin flip on the last bit.
    pub fn for_bounds<S: Scalar>(bounds: &Aabb3<S>) -> Self {
        let diagonal = if bounds.is_empty() {
            0.0
        } else {
            bounds.diagonal().value()
        };
        let linear = if diagonal > 0.0 {
            diagonal * Self::RELATIVE_DEFAULT
        } else {
            Self::RELATIVE_DEFAULT
        };
        Self::new(linear, Self::ANGULAR_DEFAULT)
    }

    /// Tolerances for a model of a stated characteristic size.
    pub fn for_size(size: f64) -> Self {
        Self::new(
            if size > 0.0 {
                size * Self::RELATIVE_DEFAULT
            } else {
                Self::RELATIVE_DEFAULT
            },
            Self::ANGULAR_DEFAULT,
        )
    }

    /// A looser tolerance, by a stated factor.
    ///
    /// Used when an operation is knowingly approximate — a decimation target, a
    /// tessellation chord height — so the loosening is visible at the call site
    /// instead of buried in a second magic constant.
    pub fn scaled(self, factor: f64) -> Self {
        Self::new(self.linear * factor, self.angular * factor)
    }

    /// Whether two lengths are equal to within the linear tolerance.
    pub fn eq_length<S: Scalar>(&self, a: S, b: S) -> bool {
        (a.value() - b.value()).abs() <= self.linear
    }

    /// Whether a value is zero to within the linear tolerance.
    pub fn is_zero<S: Scalar>(&self, a: S) -> bool {
        a.value().abs() <= self.linear
    }

    /// Whether two unit vectors are parallel to within the angular tolerance.
    ///
    /// Compares the cosine rather than taking an `acos`, because `acos` loses
    /// most of its precision exactly where this test is used — near zero angle.
    pub fn is_parallel_cosine(&self, cos: f64) -> bool {
        cos >= self.angular.cos() - f64::EPSILON
    }

    /// The squared linear tolerance, for comparing against squared distances.
    pub fn linear_squared(&self) -> f64 {
        self.linear * self.linear
    }

    /// A grid spacing that maps coincident points to the same cell.
    ///
    /// Deliberately larger than the tolerance itself. A spatial hash with cells
    /// exactly one tolerance wide still separates two points a hair either side
    /// of a cell boundary, so welding would miss them; widening the cell means a
    /// candidate pair is always found and the exact test then decides.
    pub fn hash_cell_size(&self) -> f64 {
        self.linear * 2.0
    }
}

impl Default for Tolerance {
    fn default() -> Self {
        Self::new(Self::RELATIVE_DEFAULT, Self::ANGULAR_DEFAULT)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vector::Vec3;

    #[test]
    fn tolerance_tracks_model_size() {
        let bridge = Aabb3::from_points([Vec3::<f64>::zero(), Vec3::splat(100.0)]);
        let mems = Aabb3::from_points([Vec3::<f64>::zero(), Vec3::splat(1e-4)]);

        let t_bridge = Tolerance::for_bounds(&bridge);
        let t_mems = Tolerance::for_bounds(&mems);

        assert!(
            t_bridge.linear > t_mems.linear * 1e5,
            "scales with the model"
        );
        // A micrometre gap is nothing on a 100 m bridge and everything on a
        // 100 um part.
        assert!(t_bridge.is_zero(1e-6));
        assert!(!t_mems.is_zero(1e-6));
    }

    #[test]
    fn an_empty_or_flat_model_still_gets_a_usable_tolerance() {
        for b in [
            Aabb3::<f64>::empty(),
            Aabb3::from_points([Vec3::<f64>::zero()]),
        ] {
            let t = Tolerance::for_bounds(&b);
            assert!(t.linear > 0.0, "a zero tolerance makes every test fail");
            assert!(t.linear.is_finite());
        }
    }

    #[test]
    fn hash_cells_are_wider_than_the_tolerance_they_serve() {
        // Otherwise two points a hair apart can straddle a cell boundary and
        // never be compared.
        let t = Tolerance::for_size(1.0);
        assert!(t.hash_cell_size() > t.linear);
    }

    #[test]
    fn parallel_test_accepts_exactly_the_stated_angle() {
        let t = Tolerance::default();
        assert!(t.is_parallel_cosine(1.0));
        assert!(t.is_parallel_cosine((t.angular * 0.5).cos()));
        assert!(!t.is_parallel_cosine((t.angular * 2.0).cos()));
    }
}
