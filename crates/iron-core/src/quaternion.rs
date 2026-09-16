//! Unit quaternions for rotation.
//!
//! Rotations are stored as quaternions rather than matrices or Euler angles
//! because this engine's job is to move data between programs that disagree
//! about everything else. Euler angles carry a convention — XYZ, ZYX, intrinsic,
//! extrinsic — that file formats frequently fail to record, so a round trip
//! through them is lossy in a way that cannot be detected after the fact.
//! Matrices carry scale and shear that a rotation slot is not supposed to hold.
//! A quaternion can represent exactly a rotation, and nothing else.

use crate::matrix::Mat3;
use crate::vector::Vec3;
use iron_autodiff::Scalar;
use serde::{Deserialize, Serialize};
use std::ops::Mul;

/// A rotation, as a quaternion in `(x, y, z, w)` order.
///
/// The component order matches glTF, USD and every GPU skinning buffer.
/// It is *not* the `(w, x, y, z)` order used in most mathematical writing and
/// in some CAD kernels, which is why the field order is stated here and the
/// constructors are explicit about it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Quat<S: Scalar = f64> {
    pub x: S,
    pub y: S,
    pub z: S,
    pub w: S,
}

impl<S: Scalar> Default for Quat<S> {
    fn default() -> Self {
        Self::identity()
    }
}

impl<S: Scalar> Quat<S> {
    pub fn new(x: S, y: S, z: S, w: S) -> Self {
        Self { x, y, z, w }
    }

    /// The `(x, y, z, w)` array layout used by glTF and USD.
    pub fn from_xyzw(c: [S; 4]) -> Self {
        Self::new(c[0], c[1], c[2], c[3])
    }

    pub fn to_xyzw(self) -> [S; 4] {
        [self.x, self.y, self.z, self.w]
    }

    pub fn identity() -> Self {
        Self::new(S::ZERO, S::ZERO, S::ZERO, S::ONE)
    }

    /// Rotation of `angle` radians about `axis`, which need not be normalised.
    pub fn from_axis_angle(axis: Vec3<S>, angle: S) -> Self {
        let Some(axis) = axis.try_normalize(S::from_f64(1e-20)) else {
            return Self::identity();
        };
        let half = angle * S::half();
        let s = half.sin();
        Self::new(axis.x() * s, axis.y() * s, axis.z() * s, half.cos())
    }

    /// The vector part, whose direction is the axis and whose length is
    /// `sin(angle/2)`.
    pub fn vector(self) -> Vec3<S> {
        Vec3::new(self.x, self.y, self.z)
    }

    pub fn conjugate(self) -> Self {
        Self::new(-self.x, -self.y, -self.z, self.w)
    }

    /// The inverse rotation. For a unit quaternion this is the conjugate.
    pub fn inverse(self) -> Self {
        self.conjugate()
    }

    pub fn norm_squared(self) -> S {
        self.x * self.x + self.y * self.y + self.z * self.z + self.w * self.w
    }

    /// Renormalise, falling back to identity for a degenerate quaternion.
    ///
    /// Worth calling after any long chain of compositions: the unit constraint
    /// drifts, and a quaternion of norm 1.0001 turns into a matrix that scales
    /// the model by that amount on every frame it is reapplied.
    pub fn normalize(self) -> Self {
        let n = self.norm_squared().sqrt();
        if n.value() > 1e-20 {
            let inv = n.recip();
            Self::new(self.x * inv, self.y * inv, self.z * inv, self.w * inv)
        } else {
            Self::identity()
        }
    }

    /// Rotate a vector, by the sandwich product written out in vector form.
    ///
    /// Cheaper than building a matrix for a single vector, and — because it is
    /// only cross and dot products — differentiable with no special cases.
    pub fn rotate(self, v: Vec3<S>) -> Vec3<S> {
        let u = self.vector();
        let two = S::two();
        // v' = v + 2w(u x v) + 2(u x (u x v))
        let t = u.cross(v) * two;
        v + t * self.w + u.cross(t)
    }

    /// The equivalent rotation matrix.
    pub fn to_mat3(self) -> Mat3<S> {
        let (x, y, z, w) = (self.x, self.y, self.z, self.w);
        let two = S::two();
        let (xx, yy, zz) = (x * x, y * y, z * z);
        let (xy, xz, yz) = (x * y, x * z, y * z);
        let (wx, wy, wz) = (w * x, w * y, w * z);
        Mat3::from_columns(
            Vec3::new(
                S::ONE - two * (yy + zz),
                two * (xy + wz),
                two * (xz - wy),
            ),
            Vec3::new(
                two * (xy - wz),
                S::ONE - two * (xx + zz),
                two * (yz + wx),
            ),
            Vec3::new(
                two * (xz + wy),
                two * (yz - wx),
                S::ONE - two * (xx + yy),
            ),
        )
    }

    /// Recover a rotation from a matrix assumed to be orthonormal.
    ///
    /// Uses Shepperd's method: pick the largest of the four possible
    /// denominators and divide by that. Computing `w` unconditionally, as the
    /// textbook formula does, divides by something near zero for any rotation
    /// approaching 180 degrees, and that is precisely the case a CAD assembly
    /// full of flipped mating parts produces.
    pub fn from_mat3(m: Mat3<S>) -> Self {
        let trace = m.trace();
        let two = S::two();
        let quarter = S::from_f64(0.25);

        if trace.value() > 0.0 {
            let s = (trace + S::ONE).sqrt() * two;
            Self::new(
                (m.at(2, 1) - m.at(1, 2)) / s,
                (m.at(0, 2) - m.at(2, 0)) / s,
                (m.at(1, 0) - m.at(0, 1)) / s,
                s * quarter,
            )
        } else if m.at(0, 0).value() > m.at(1, 1).value() && m.at(0, 0).value() > m.at(2, 2).value()
        {
            let s = (S::ONE + m.at(0, 0) - m.at(1, 1) - m.at(2, 2)).sqrt() * two;
            Self::new(
                s * quarter,
                (m.at(0, 1) + m.at(1, 0)) / s,
                (m.at(0, 2) + m.at(2, 0)) / s,
                (m.at(2, 1) - m.at(1, 2)) / s,
            )
        } else if m.at(1, 1).value() > m.at(2, 2).value() {
            let s = (S::ONE + m.at(1, 1) - m.at(0, 0) - m.at(2, 2)).sqrt() * two;
            Self::new(
                (m.at(0, 1) + m.at(1, 0)) / s,
                s * quarter,
                (m.at(1, 2) + m.at(2, 1)) / s,
                (m.at(0, 2) - m.at(2, 0)) / s,
            )
        } else {
            let s = (S::ONE + m.at(2, 2) - m.at(0, 0) - m.at(1, 1)).sqrt() * two;
            Self::new(
                (m.at(0, 2) + m.at(2, 0)) / s,
                (m.at(1, 2) + m.at(2, 1)) / s,
                s * quarter,
                (m.at(1, 0) - m.at(0, 1)) / s,
            )
        }
    }

    /// The shortest rotation taking `from` onto `to`.
    ///
    /// The antiparallel case has no shortest rotation — every half-turn about
    /// an axis perpendicular to `from` works — so one is chosen, deterministically,
    /// via [`Vec3::any_perpendicular`].
    pub fn between(from: Vec3<S>, to: Vec3<S>) -> Self {
        let eps = S::from_f64(1e-20);
        let (Some(a), Some(b)) = (from.try_normalize(eps), to.try_normalize(eps)) else {
            return Self::identity();
        };
        let d = a.dot(b);
        if d.value() > 1.0 - 1e-12 {
            return Self::identity();
        }
        if d.value() < -1.0 + 1e-12 {
            let axis = a.any_perpendicular();
            return Self::new(axis.x(), axis.y(), axis.z(), S::ZERO);
        }
        let axis = a.cross(b);
        Self::new(axis.x(), axis.y(), axis.z(), S::ONE + d).normalize()
    }

    /// Spherical interpolation along the shorter arc.
    pub fn slerp(self, other: Self, t: S) -> Self {
        let mut cos = self.x * other.x + self.y * other.y + self.z * other.z + self.w * other.w;
        // q and -q are the same rotation; flipping makes the interpolation take
        // the short way round instead of spinning almost all the way about.
        let other = if cos.value() < 0.0 {
            cos = -cos;
            Self::new(-other.x, -other.y, -other.z, -other.w)
        } else {
            other
        };

        if cos.value() > 1.0 - 1e-9 {
            // Nearly parallel: the sine denominator vanishes, so fall back to a
            // straight line plus renormalisation, which agrees to well past the
            // precision of the inputs.
            return Self::new(
                self.x.lerp(other.x, t),
                self.y.lerp(other.y, t),
                self.z.lerp(other.z, t),
                self.w.lerp(other.w, t),
            )
            .normalize();
        }

        let theta = cos.clamp(-S::ONE, S::ONE).acos();
        let sin = theta.sin();
        let a = ((S::ONE - t) * theta).sin() / sin;
        let b = (t * theta).sin() / sin;
        Self::new(
            self.x * a + other.x * b,
            self.y * a + other.y * b,
            self.z * a + other.z * b,
            self.w * a + other.w * b,
        )
    }

    /// Rotation angle in radians, in `[0, pi]`.
    pub fn angle(self) -> S {
        let v = self.vector().length();
        two_arg_angle(v, self.w.abs())
    }

    pub fn to_f64(self) -> Quat<f64> {
        Quat::new(
            self.x.value(),
            self.y.value(),
            self.z.value(),
            self.w.value(),
        )
    }
}

/// `2 * atan2(sin_half, cos_half)`, the numerically stable way to recover an
/// angle from a quaternion. The naive `2 * acos(w)` loses all precision for
/// small angles — exactly where a tolerance check needs it.
fn two_arg_angle<S: Scalar>(sin_half: S, cos_half: S) -> S {
    sin_half.atan2(cos_half) * S::two()
}

impl<S: Scalar> Mul for Quat<S> {
    type Output = Self;

    /// Composition: `a * b` applies `b` first, then `a`, matching matrix order.
    fn mul(self, r: Self) -> Self {
        Self::new(
            self.w * r.x + self.x * r.w + self.y * r.z - self.z * r.y,
            self.w * r.y - self.x * r.z + self.y * r.w + self.z * r.x,
            self.w * r.z + self.x * r.y - self.y * r.x + self.z * r.w,
            self.w * r.w - self.x * r.x - self.y * r.y - self.z * r.z,
        )
    }
}

impl<S: Scalar> Mul<Vec3<S>> for Quat<S> {
    type Output = Vec3<S>;
    fn mul(self, v: Vec3<S>) -> Vec3<S> {
        self.rotate(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn approx(a: Vec3<f64>, b: Vec3<f64>) {
        assert!((a - b).length() < 1e-9, "{a:?} != {b:?}");
    }

    #[test]
    fn a_quarter_turn_about_z_takes_x_to_y() {
        let q = Quat::from_axis_angle(Vec3::<f64>::unit_z(), FRAC_PI_2);
        approx(q.rotate(Vec3::unit_x()), Vec3::unit_y());
    }

    #[test]
    fn rotation_by_quaternion_and_by_matrix_agree() {
        let q = Quat::from_axis_angle(Vec3::<f64>::new(1.0, 2.0, 3.0), 0.9);
        let m = q.to_mat3();
        for v in [
            Vec3::unit_x(),
            Vec3::unit_y(),
            Vec3::new(-2.0, 0.5, 7.0),
        ] {
            approx(q.rotate(v), m.transform(v));
        }
    }

    #[test]
    fn matrix_round_trip_survives_a_half_turn() {
        // The case Shepperd's method exists for: at 180 degrees the trace is
        // -1, so the textbook `w` denominator vanishes.
        for axis in [
            Vec3::<f64>::unit_x(),
            Vec3::unit_y(),
            Vec3::unit_z(),
            Vec3::new(1.0, 1.0, 0.0),
        ] {
            let q = Quat::from_axis_angle(axis, PI);
            let back = Quat::from_mat3(q.to_mat3());
            // q and -q denote the same rotation, so compare their action.
            approx(back.rotate(Vec3::new(1.0, 2.0, 3.0)), q.rotate(Vec3::new(1.0, 2.0, 3.0)));
        }
    }

    #[test]
    fn between_handles_the_antiparallel_case() {
        let a = Vec3::<f64>::unit_x();
        let q = Quat::between(a, -a);
        approx(q.rotate(a), -a);
    }

    #[test]
    fn between_of_identical_directions_is_identity() {
        let a = Vec3::<f64>::new(1.0, 2.0, 3.0);
        assert_eq!(Quat::between(a, a * 5.0), Quat::identity());
    }

    #[test]
    fn slerp_takes_the_short_way_round() {
        let a = Quat::from_axis_angle(Vec3::<f64>::unit_z(), 0.1);
        // Same rotation as `a` rotated by a little, but expressed negated.
        let b = Quat::from_axis_angle(Vec3::<f64>::unit_z(), 0.3);
        let negated = Quat::new(-b.x, -b.y, -b.z, -b.w);

        let mid = a.slerp(negated, 0.5);
        let expected = Quat::from_axis_angle(Vec3::<f64>::unit_z(), 0.2);
        approx(mid.rotate(Vec3::unit_x()), expected.rotate(Vec3::unit_x()));
    }

    #[test]
    fn angle_is_accurate_for_tiny_rotations() {
        let tiny = 1e-7;
        let q = Quat::from_axis_angle(Vec3::<f64>::unit_y(), tiny);
        assert!((q.angle() - tiny).abs() < 1e-15, "got {}", q.angle());
    }

    #[test]
    fn composition_applies_the_right_operand_first() {
        let z90 = Quat::from_axis_angle(Vec3::<f64>::unit_z(), FRAC_PI_2);
        let x90 = Quat::from_axis_angle(Vec3::<f64>::unit_x(), FRAC_PI_2);
        let v = Vec3::unit_x();
        approx((x90 * z90).rotate(v), x90.rotate(z90.rotate(v)));
    }
}
