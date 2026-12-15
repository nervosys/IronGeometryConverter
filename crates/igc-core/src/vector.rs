//! Small fixed-size vectors, generic over the scalar type.
//!
//! Written by hand rather than pulled from a linear-algebra crate for one
//! reason: every established Rust linear-algebra library is generic over
//! `RealField` or a similar trait that [`Var`] cannot implement, because those
//! traits demand `Ord`-like totality, `One`/`Zero` from `num-traits`, and often
//! `Copy + 'static + Send + Sync` together with lattice operations that have no
//! derivative. Owning three hundred lines of vector algebra is a much smaller
//! cost than losing differentiability everywhere above it.
//!
//! [`Var`]: igc_autodiff::Var

use igc_autodiff::Scalar;
use serde::{Deserialize, Serialize};
use std::ops::{
    Add, AddAssign, Div, DivAssign, Index, IndexMut, Mul, MulAssign, Neg, Sub, SubAssign,
};

/// A point or direction in 3-space.
///
/// Points and directions are the same type here. Distinguishing them in the
/// type system is defensible, but it forces a conversion at every boundary with
/// a file format or a foreign engine — all of which store three numbers — and
/// in practice the conversions become `as_point()` noise that carries no
/// information. Where the distinction matters, it is carried by the name of the
/// field, and by [`Transform`](crate::Transform), which applies translation to
/// points and not to directions through separate methods.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Vec3<S: Scalar = f64> {
    /// `[x, y, z]`, laid out so a slice of `Vec3` can be reinterpreted as a
    /// packed coordinate buffer for a GPU or a file writer without a copy.
    pub c: [S; 3],
}

impl<S: Scalar> Vec3<S> {
    pub const fn from_array(c: [S; 3]) -> Self {
        Self { c }
    }

    pub fn new(x: S, y: S, z: S) -> Self {
        Self { c: [x, y, z] }
    }

    pub fn splat(v: S) -> Self {
        Self { c: [v, v, v] }
    }

    pub fn zero() -> Self {
        Self::splat(S::ZERO)
    }

    pub fn one() -> Self {
        Self::splat(S::ONE)
    }

    pub fn unit_x() -> Self {
        Self::new(S::ONE, S::ZERO, S::ZERO)
    }

    pub fn unit_y() -> Self {
        Self::new(S::ZERO, S::ONE, S::ZERO)
    }

    pub fn unit_z() -> Self {
        Self::new(S::ZERO, S::ZERO, S::ONE)
    }

    #[inline]
    pub fn x(&self) -> S {
        self.c[0]
    }
    #[inline]
    pub fn y(&self) -> S {
        self.c[1]
    }
    #[inline]
    pub fn z(&self) -> S {
        self.c[2]
    }

    #[inline]
    pub fn dot(self, rhs: Self) -> S {
        self.c[0] * rhs.c[0] + self.c[1] * rhs.c[1] + self.c[2] * rhs.c[2]
    }

    #[inline]
    pub fn cross(self, rhs: Self) -> Self {
        Self::new(
            self.c[1] * rhs.c[2] - self.c[2] * rhs.c[1],
            self.c[2] * rhs.c[0] - self.c[0] * rhs.c[2],
            self.c[0] * rhs.c[1] - self.c[1] * rhs.c[0],
        )
    }

    /// Squared length.
    ///
    /// Preferred over [`Vec3::length`] wherever only a comparison is needed: it
    /// avoids a square root, and more importantly it is differentiable at the
    /// origin, where the length is not.
    #[inline]
    pub fn length_squared(self) -> S {
        self.dot(self)
    }

    #[inline]
    pub fn length(self) -> S {
        self.length_squared().sqrt()
    }

    pub fn distance(self, rhs: Self) -> S {
        (self - rhs).length()
    }

    pub fn distance_squared(self, rhs: Self) -> S {
        (self - rhs).length_squared()
    }

    /// Unit vector in the same direction, or `None` if the length is below
    /// `epsilon`.
    ///
    /// Returning an `Option` rather than silently producing NaN is the whole
    /// point. A zero-length normal arises constantly from degenerate triangles,
    /// and under differentiation a normalised zero vector does not merely
    /// produce a NaN value — it writes NaN adjoints into every vertex that fed
    /// it, destroying an entire optimisation step rather than one triangle.
    pub fn try_normalize(self, epsilon: S) -> Option<Self> {
        let len = self.length();
        if len > epsilon {
            Some(self / len)
        } else {
            None
        }
    }

    /// Unit vector in the same direction, falling back to `fallback` for a
    /// degenerate input.
    pub fn normalize_or(self, fallback: Self) -> Self {
        self.try_normalize(S::from_f64(1e-20)).unwrap_or(fallback)
    }

    /// Componentwise minimum.
    pub fn min(self, rhs: Self) -> Self {
        Self::new(
            self.c[0].min(rhs.c[0]),
            self.c[1].min(rhs.c[1]),
            self.c[2].min(rhs.c[2]),
        )
    }

    /// Componentwise maximum.
    pub fn max(self, rhs: Self) -> Self {
        Self::new(
            self.c[0].max(rhs.c[0]),
            self.c[1].max(rhs.c[1]),
            self.c[2].max(rhs.c[2]),
        )
    }

    pub fn abs(self) -> Self {
        Self::new(self.c[0].abs(), self.c[1].abs(), self.c[2].abs())
    }

    /// Componentwise product. Used for non-uniform scale.
    pub fn mul_elementwise(self, rhs: Self) -> Self {
        Self::new(
            self.c[0] * rhs.c[0],
            self.c[1] * rhs.c[1],
            self.c[2] * rhs.c[2],
        )
    }

    pub fn lerp(self, rhs: Self, t: S) -> Self {
        Self::new(
            self.c[0].lerp(rhs.c[0], t),
            self.c[1].lerp(rhs.c[1], t),
            self.c[2].lerp(rhs.c[2], t),
        )
    }

    /// The largest component.
    pub fn max_component(self) -> S {
        self.c[0].max(self.c[1]).max(self.c[2])
    }

    /// The smallest component.
    pub fn min_component(self) -> S {
        self.c[0].min(self.c[1]).min(self.c[2])
    }

    /// Index of the largest component — the dominant axis, used when choosing a
    /// split plane or a projection plane.
    pub fn max_axis(self) -> usize {
        let [x, y, z] = self.c;
        if x >= y && x >= z {
            0
        } else if y >= z {
            1
        } else {
            2
        }
    }

    pub fn is_finite(self) -> bool {
        self.c.iter().all(|v| v.is_finite())
    }

    /// Any unit vector perpendicular to `self`.
    ///
    /// Built by crossing with whichever axis is *least* aligned with `self`,
    /// because crossing with a nearly parallel axis loses catastrophic
    /// precision — the classic way a tangent frame ends up NaN on a mesh that
    /// happens to be axis-aligned.
    pub fn any_perpendicular(self) -> Self {
        let axis = match self.abs().max_axis() {
            0 => Self::unit_y(),
            _ => Self::unit_x(),
        };
        self.cross(axis).normalize_or(Self::unit_z())
    }

    /// Reinterpret as plain `f64`, discarding derivative information.
    pub fn to_f64(self) -> Vec3<f64> {
        Vec3::new(self.c[0].value(), self.c[1].value(), self.c[2].value())
    }

    /// Lift plain numbers into this scalar type as constants.
    pub fn from_f64(v: Vec3<f64>) -> Self {
        Self::new(
            S::from_f64(v.c[0]),
            S::from_f64(v.c[1]),
            S::from_f64(v.c[2]),
        )
    }

    /// Apply a function to each component.
    pub fn map<T: Scalar>(self, mut f: impl FnMut(S) -> T) -> Vec3<T> {
        Vec3::new(f(self.c[0]), f(self.c[1]), f(self.c[2]))
    }
}

impl<S: Scalar> Index<usize> for Vec3<S> {
    type Output = S;
    fn index(&self, i: usize) -> &S {
        &self.c[i]
    }
}

impl<S: Scalar> IndexMut<usize> for Vec3<S> {
    fn index_mut(&mut self, i: usize) -> &mut S {
        &mut self.c[i]
    }
}

impl<S: Scalar> From<[S; 3]> for Vec3<S> {
    fn from(c: [S; 3]) -> Self {
        Self { c }
    }
}

impl<S: Scalar> From<Vec3<S>> for [S; 3] {
    fn from(v: Vec3<S>) -> Self {
        v.c
    }
}

macro_rules! impl_vec_binop {
    ($trait:ident, $method:ident, $op:tt) => {
        impl<S: Scalar> $trait for Vec3<S> {
            type Output = Self;
            #[inline]
            fn $method(self, rhs: Self) -> Self {
                Self::new(
                    self.c[0] $op rhs.c[0],
                    self.c[1] $op rhs.c[1],
                    self.c[2] $op rhs.c[2],
                )
            }
        }
    };
}

impl_vec_binop!(Add, add, +);
impl_vec_binop!(Sub, sub, -);

impl<S: Scalar> Mul<S> for Vec3<S> {
    type Output = Self;
    #[inline]
    fn mul(self, s: S) -> Self {
        Self::new(self.c[0] * s, self.c[1] * s, self.c[2] * s)
    }
}

impl<S: Scalar> Div<S> for Vec3<S> {
    type Output = Self;
    #[inline]
    fn div(self, s: S) -> Self {
        Self::new(self.c[0] / s, self.c[1] / s, self.c[2] / s)
    }
}

impl<S: Scalar> Neg for Vec3<S> {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        Self::new(-self.c[0], -self.c[1], -self.c[2])
    }
}

impl<S: Scalar> AddAssign for Vec3<S> {
    fn add_assign(&mut self, rhs: Self) {
        *self = *self + rhs;
    }
}

impl<S: Scalar> SubAssign for Vec3<S> {
    fn sub_assign(&mut self, rhs: Self) {
        *self = *self - rhs;
    }
}

impl<S: Scalar> MulAssign<S> for Vec3<S> {
    fn mul_assign(&mut self, rhs: S) {
        *self = *self * rhs;
    }
}

impl<S: Scalar> DivAssign<S> for Vec3<S> {
    fn div_assign(&mut self, rhs: S) {
        *self = *self / rhs;
    }
}

impl<S: Scalar> std::iter::Sum for Vec3<S> {
    fn sum<I: Iterator<Item = Self>>(iter: I) -> Self {
        iter.fold(Self::zero(), |a, b| a + b)
    }
}

/// A 2-vector, for texture coordinates and parameter-space work.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Vec2<S: Scalar = f64> {
    pub c: [S; 2],
}

impl<S: Scalar> Vec2<S> {
    pub fn new(x: S, y: S) -> Self {
        Self { c: [x, y] }
    }
    pub fn zero() -> Self {
        Self::new(S::ZERO, S::ZERO)
    }
    pub fn x(&self) -> S {
        self.c[0]
    }
    pub fn y(&self) -> S {
        self.c[1]
    }
    pub fn dot(self, rhs: Self) -> S {
        self.c[0] * rhs.c[0] + self.c[1] * rhs.c[1]
    }
    /// The 2-D cross product, i.e. the signed area of the parallelogram.
    /// Its sign is the orientation test every polygon triangulator needs.
    pub fn perp_dot(self, rhs: Self) -> S {
        self.c[0] * rhs.c[1] - self.c[1] * rhs.c[0]
    }
    pub fn length(self) -> S {
        self.dot(self).sqrt()
    }
}

impl<S: Scalar> Add for Vec2<S> {
    type Output = Self;
    fn add(self, r: Self) -> Self {
        Self::new(self.c[0] + r.c[0], self.c[1] + r.c[1])
    }
}

impl<S: Scalar> Sub for Vec2<S> {
    type Output = Self;
    fn sub(self, r: Self) -> Self {
        Self::new(self.c[0] - r.c[0], self.c[1] - r.c[1])
    }
}

impl<S: Scalar> Mul<S> for Vec2<S> {
    type Output = Self;
    fn mul(self, s: S) -> Self {
        Self::new(self.c[0] * s, self.c[1] * s)
    }
}

/// A 4-vector, for homogeneous coordinates and RGBA colour.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Vec4<S: Scalar = f64> {
    pub c: [S; 4],
}

impl<S: Scalar> Vec4<S> {
    pub fn new(x: S, y: S, z: S, w: S) -> Self {
        Self { c: [x, y, z, w] }
    }

    pub fn from_vec3(v: Vec3<S>, w: S) -> Self {
        Self::new(v.c[0], v.c[1], v.c[2], w)
    }

    pub fn xyz(self) -> Vec3<S> {
        Vec3::new(self.c[0], self.c[1], self.c[2])
    }

    pub fn w(self) -> S {
        self.c[3]
    }

    pub fn dot(self, rhs: Self) -> S {
        (0..4).map(|i| self.c[i] * rhs.c[i]).sum()
    }

    /// Perspective divide, or `None` when `w` is zero — a point at infinity,
    /// which has no Cartesian image and must not be silently turned into one.
    pub fn to_cartesian(self) -> Option<Vec3<S>> {
        let w = self.c[3];
        if w.value().abs() > 1e-20 {
            Some(self.xyz() / w)
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_autodiff::{Tape, Var};

    #[test]
    fn cross_product_is_right_handed() {
        let x = Vec3::<f64>::unit_x();
        let y = Vec3::<f64>::unit_y();
        assert_eq!(x.cross(y), Vec3::unit_z());
        assert_eq!(y.cross(x), -Vec3::unit_z());
    }

    #[test]
    fn degenerate_normalization_reports_failure_instead_of_producing_nan() {
        let tiny = Vec3::<f64>::splat(1e-30);
        assert!(tiny.try_normalize(1e-20).is_none());
        assert!(tiny.normalize_or(Vec3::unit_z()).is_finite());
    }

    #[test]
    fn any_perpendicular_is_perpendicular_even_for_axis_aligned_input() {
        for v in [
            Vec3::<f64>::unit_x(),
            Vec3::unit_y(),
            Vec3::unit_z(),
            Vec3::new(1.0, 1.0, 1.0),
            Vec3::new(-3.0, 0.0, 0.0),
        ] {
            let p = v.any_perpendicular();
            assert!(p.is_finite(), "{v:?} produced {p:?}");
            assert!(v.dot(p).abs() < 1e-12, "{v:?} . {p:?} = {}", v.dot(p));
            assert!((p.length() - 1.0).abs() < 1e-12);
        }
    }

    #[test]
    fn length_is_differentiable_through_the_vector_type() {
        let _scope = Tape::scope();
        let x = Var::variable(3.0);
        let y = Var::variable(4.0);
        let v = Vec3::new(x, y, Var::constant(0.0));

        let g = v.length().backward();
        // d|v|/dx = x/|v| = 0.6
        assert!((g.wrt(x) - 0.6).abs() < 1e-12);
        assert!((g.wrt(y) - 0.8).abs() < 1e-12);
    }

    #[test]
    fn length_squared_has_a_gradient_at_the_origin_where_length_does_not() {
        let _scope = Tape::scope();
        let x = Var::variable(0.0);
        let v = Vec3::new(x, Var::constant(0.0), Var::constant(0.0));

        assert!(v.length_squared().backward().is_finite());
        assert!(v.length().backward().is_finite(), "regularised, not NaN");
    }

    #[test]
    fn homogeneous_point_at_infinity_has_no_cartesian_image() {
        let dir = Vec4::from_vec3(Vec3::<f64>::unit_x(), 0.0);
        assert_eq!(dir.to_cartesian(), None);
        let pt = Vec4::from_vec3(Vec3::<f64>::new(2.0, 4.0, 6.0), 2.0);
        assert_eq!(pt.to_cartesian(), Some(Vec3::new(1.0, 2.0, 3.0)));
    }
}
