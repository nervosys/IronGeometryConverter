//! Axis-aligned boxes and bounding spheres.

use crate::matrix::Mat4;
use crate::vector::Vec3;
use igc_autodiff::Scalar;
use serde::{Deserialize, Serialize};

/// An axis-aligned bounding box.
///
/// Represented by its corners rather than centre-and-extent because the corner
/// form is what every file format stores, and because growing a box by a point
/// — the operation performed once per vertex on import — is then two
/// componentwise minimums with no arithmetic that could round the box *inwards*
/// and exclude the very point being added.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Aabb3<S: Scalar = f64> {
    pub min: Vec3<S>,
    pub max: Vec3<S>,
}

impl<S: Scalar> Aabb3<S> {
    pub fn new(min: Vec3<S>, max: Vec3<S>) -> Self {
        Self { min, max }
    }

    /// The empty box: inverted bounds, so that growing it by the first point
    /// yields exactly that point.
    ///
    /// Note that this is deliberately *not* `Default`-like zero. A box
    /// initialised to zeros would always contain the origin, which silently
    /// doubles the bounds of any model that does not straddle it — and that in
    /// turn wrecks every LOD threshold and spatial split computed from it.
    pub fn empty() -> Self {
        Self {
            min: Vec3::splat(S::from_f64(f64::INFINITY)),
            max: Vec3::splat(S::from_f64(f64::NEG_INFINITY)),
        }
    }

    pub fn from_points(points: impl IntoIterator<Item = Vec3<S>>) -> Self {
        let mut b = Self::empty();
        for p in points {
            b.grow(p);
        }
        b
    }

    /// Whether the box contains nothing.
    pub fn is_empty(&self) -> bool {
        (0..3).any(|i| self.min.c[i].value() > self.max.c[i].value())
    }

    #[inline]
    pub fn grow(&mut self, p: Vec3<S>) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }

    pub fn union(self, other: Self) -> Self {
        if self.is_empty() {
            return other;
        }
        if other.is_empty() {
            return self;
        }
        Self::new(self.min.min(other.min), self.max.max(other.max))
    }

    /// The overlap of two boxes, or an empty box if they are disjoint.
    pub fn intersection(self, other: Self) -> Self {
        Self::new(self.min.max(other.min), self.max.min(other.max))
    }

    pub fn intersects(&self, other: &Self) -> bool {
        !self.intersection(*other).is_empty()
    }

    pub fn contains_point(&self, p: Vec3<S>) -> bool {
        (0..3).all(|i| {
            p.c[i].value() >= self.min.c[i].value() && p.c[i].value() <= self.max.c[i].value()
        })
    }

    pub fn center(&self) -> Vec3<S> {
        (self.min + self.max) * S::half()
    }

    /// Side lengths.
    pub fn extents(&self) -> Vec3<S> {
        if self.is_empty() {
            Vec3::zero()
        } else {
            self.max - self.min
        }
    }

    /// Half the diagonal length — the radius of the enclosing sphere, and the
    /// natural scale to express a model's tolerances relative to.
    pub fn radius(&self) -> S {
        self.extents().length() * S::half()
    }

    /// Length of the space diagonal.
    pub fn diagonal(&self) -> S {
        self.extents().length()
    }

    pub fn volume(&self) -> S {
        let e = self.extents();
        e.x() * e.y() * e.z()
    }

    /// Total surface area — the cost metric a BVH builder minimises.
    pub fn surface_area(&self) -> S {
        let e = self.extents();
        (e.x() * e.y() + e.y() * e.z() + e.z() * e.x()) * S::two()
    }

    /// Expand by an absolute margin on every side.
    pub fn expanded(self, margin: S) -> Self {
        Self::new(
            self.min - Vec3::splat(margin),
            self.max + Vec3::splat(margin),
        )
    }

    /// The eight corners, in a fixed order.
    pub fn corners(&self) -> [Vec3<S>; 8] {
        let (lo, hi) = (self.min, self.max);
        [
            Vec3::new(lo.x(), lo.y(), lo.z()),
            Vec3::new(hi.x(), lo.y(), lo.z()),
            Vec3::new(lo.x(), hi.y(), lo.z()),
            Vec3::new(hi.x(), hi.y(), lo.z()),
            Vec3::new(lo.x(), lo.y(), hi.z()),
            Vec3::new(hi.x(), lo.y(), hi.z()),
            Vec3::new(lo.x(), hi.y(), hi.z()),
            Vec3::new(hi.x(), hi.y(), hi.z()),
        ]
    }

    /// The box enclosing this one after an affine transform.
    ///
    /// Transforming the corners and re-bounding, rather than transforming min
    /// and max, because a rotation maps the min corner to an arbitrary point —
    /// the "transformed" box would be wrong in a way that only shows up as
    /// culled geometry at certain camera angles.
    pub fn transformed(&self, m: &Mat4<S>) -> Self {
        if self.is_empty() {
            return *self;
        }
        Self::from_points(self.corners().into_iter().map(|c| m.transform_point(c)))
    }

    /// Nearest point of the box to `p`; `p` itself if it is inside.
    pub fn closest_point(&self, p: Vec3<S>) -> Vec3<S> {
        Vec3::new(
            p.x().clamp(self.min.x(), self.max.x()),
            p.y().clamp(self.min.y(), self.max.y()),
            p.z().clamp(self.min.z(), self.max.z()),
        )
    }

    /// Squared distance from `p` to the box; zero inside.
    pub fn distance_squared(&self, p: Vec3<S>) -> S {
        (self.closest_point(p) - p).length_squared()
    }

    /// Map a point into `[0,1]^3` box coordinates.
    ///
    /// The basis of position quantisation: a normalised coordinate is what gets
    /// rounded to 16 bits in a chunked store, and the box travels with the
    /// chunk so the mapping is invertible.
    pub fn normalize_point(&self, p: Vec3<S>) -> Vec3<S> {
        let e = self.extents();
        let d = p - self.min;
        Vec3::new(
            safe_div(d.x(), e.x()),
            safe_div(d.y(), e.y()),
            safe_div(d.z(), e.z()),
        )
    }

    /// Inverse of [`Aabb3::normalize_point`].
    pub fn denormalize_point(&self, u: Vec3<S>) -> Vec3<S> {
        self.min + u.mul_elementwise(self.extents())
    }

    pub fn to_f64(&self) -> Aabb3<f64> {
        Aabb3::new(self.min.to_f64(), self.max.to_f64())
    }
}

/// Division that yields zero rather than NaN for a flat axis.
///
/// A flat bounding box is completely ordinary — a plane, a planar sketch, a
/// single triangle — and it must normalise to a degenerate-but-finite
/// coordinate rather than poisoning the whole point.
fn safe_div<S: Scalar>(a: S, b: S) -> S {
    if b.value().abs() > 0.0 {
        a / b
    } else {
        S::ZERO
    }
}

impl<S: Scalar> Default for Aabb3<S> {
    fn default() -> Self {
        Self::empty()
    }
}

/// A bounding sphere. Cheaper than a box for broad-phase culling and invariant
/// under rotation, which is why LOD selection uses it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Sphere<S: Scalar = f64> {
    pub center: Vec3<S>,
    pub radius: S,
}

impl<S: Scalar> Sphere<S> {
    pub fn new(center: Vec3<S>, radius: S) -> Self {
        Self { center, radius }
    }

    /// The sphere circumscribing a box. Not the minimal enclosing sphere of the
    /// underlying points, but computable in constant time from bounds that have
    /// already been paid for.
    pub fn from_aabb(b: &Aabb3<S>) -> Self {
        Self::new(b.center(), b.radius())
    }

    pub fn contains(&self, p: Vec3<S>) -> bool {
        (p - self.center).length_squared().value() <= (self.radius * self.radius).value()
    }

    pub fn intersects(&self, other: &Self) -> bool {
        let r = self.radius + other.radius;
        (other.center - self.center).length_squared().value() <= (r * r).value()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_empty_box_does_not_contain_the_origin() {
        let e = Aabb3::<f64>::empty();
        assert!(e.is_empty());
        assert!(!e.contains_point(Vec3::zero()));
    }

    #[test]
    fn growing_an_empty_box_by_one_point_yields_that_point() {
        let p = Vec3::<f64>::new(5.0, -3.0, 2.0);
        let b = Aabb3::from_points([p]);
        assert_eq!(b.min, p);
        assert_eq!(b.max, p);
        assert!(!b.is_empty());
        assert_eq!(b.volume(), 0.0);
    }

    #[test]
    fn union_with_an_empty_box_is_a_no_op() {
        let b = Aabb3::from_points([Vec3::<f64>::zero(), Vec3::one()]);
        assert_eq!(b.union(Aabb3::empty()), b);
        assert_eq!(Aabb3::empty().union(b), b);
    }

    #[test]
    fn rotating_a_box_grows_it() {
        use crate::matrix::Mat3;
        use crate::quaternion::Quat;
        let unit = Aabb3::from_points([Vec3::<f64>::zero(), Vec3::one()]);
        let m = Mat4::from_linear_translation(
            Quat::from_axis_angle(Vec3::unit_z(), std::f64::consts::FRAC_PI_4).to_mat3(),
            Vec3::zero(),
        );
        let rotated = unit.transformed(&m);

        // A unit square turned 45 degrees spans sqrt(2) across.
        assert!((rotated.extents().x() - 2.0f64.sqrt()).abs() < 1e-12);
        assert!(rotated.volume() > unit.volume());
        let _ = Mat3::<f64>::identity();
    }

    #[test]
    fn disjoint_boxes_intersect_to_the_empty_box() {
        let a = Aabb3::from_points([Vec3::<f64>::zero(), Vec3::one()]);
        let b = Aabb3::from_points([Vec3::<f64>::splat(2.0), Vec3::splat(3.0)]);
        assert!(!a.intersects(&b));
        assert!(a.intersection(b).is_empty());
    }

    #[test]
    fn normalizing_a_flat_axis_stays_finite() {
        // A planar sketch: zero extent in z.
        let flat = Aabb3::from_points([Vec3::<f64>::zero(), Vec3::new(2.0, 4.0, 0.0)]);
        let u = flat.normalize_point(Vec3::new(1.0, 1.0, 0.0));
        assert!(u.is_finite());
        assert_eq!(u.z(), 0.0);
        assert_eq!(u.x(), 0.5);
    }

    #[test]
    fn normalize_and_denormalize_round_trip() {
        let b = Aabb3::from_points([Vec3::<f64>::new(-3.0, 1.0, 7.0), Vec3::new(5.0, 9.0, 11.0)]);
        let p = Vec3::new(0.0, 4.0, 8.0);
        let back = b.denormalize_point(b.normalize_point(p));
        assert!((back - p).length() < 1e-12);
    }

    #[test]
    fn distance_to_a_contained_point_is_zero() {
        let b = Aabb3::from_points([Vec3::<f64>::zero(), Vec3::splat(10.0)]);
        assert_eq!(b.distance_squared(Vec3::splat(5.0)), 0.0);
        assert_eq!(b.distance_squared(Vec3::new(-3.0, 5.0, 5.0)), 9.0);
    }
}
