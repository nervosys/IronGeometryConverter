//! Rigid-plus-scale transforms, stored decomposed.

use crate::bounds::Aabb3;
use crate::matrix::{Mat3, Mat4};
use crate::quaternion::Quat;
use crate::vector::Vec3;
use igc_autodiff::Scalar;
use serde::{Deserialize, Serialize};

/// Translation, rotation and non-uniform scale, kept as three separate fields.
///
/// ## Why decomposed rather than a matrix
///
/// Because that is what a scene graph is actually edited in, and what every
/// interchange format stores. glTF nodes, USD xforms, Blender objects, Unreal
/// actors and URDF joints all carry a TRS triple; collapsing it to a matrix on
/// import and re-decomposing on export loses information that no algorithm can
/// recover — a 180-degree rotation about X is indistinguishable from a scale of
/// `(1, -1, -1)` once multiplied out, and re-decomposition will pick whichever
/// the algorithm prefers, not whichever the author wrote.
///
/// Keeping the triple also keeps animation meaningful: interpolating two
/// matrices shears through the intermediate frames, whereas interpolating a TRS
/// triple rotates.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Transform<S: Scalar = f64> {
    pub translation: Vec3<S>,
    pub rotation: Quat<S>,
    pub scale: Vec3<S>,
}

impl<S: Scalar> Default for Transform<S> {
    fn default() -> Self {
        Self::identity()
    }
}

impl<S: Scalar> Transform<S> {
    pub fn identity() -> Self {
        Self {
            translation: Vec3::zero(),
            rotation: Quat::identity(),
            scale: Vec3::one(),
        }
    }

    pub fn from_translation(t: Vec3<S>) -> Self {
        Self {
            translation: t,
            ..Self::identity()
        }
    }

    pub fn from_rotation(r: Quat<S>) -> Self {
        Self {
            rotation: r,
            ..Self::identity()
        }
    }

    pub fn from_scale(s: Vec3<S>) -> Self {
        Self {
            scale: s,
            ..Self::identity()
        }
    }

    /// The equivalent matrix, applying scale, then rotation, then translation.
    pub fn to_mat4(&self) -> Mat4<S> {
        let r = self.rotation.to_mat3();
        let linear = Mat3::from_columns(
            r.c[0] * self.scale.x(),
            r.c[1] * self.scale.y(),
            r.c[2] * self.scale.z(),
        );
        Mat4::from_linear_translation(linear, self.translation)
    }

    /// Recover a TRS triple from a matrix.
    ///
    /// Lossy, as described on the type. Used only where a format gives a bare
    /// matrix and nothing better is available — glTF's `node.matrix`, DXF's
    /// block insertion, STEP's `axis2_placement`.
    ///
    /// A negative determinant is folded entirely into the x scale. That choice
    /// is arbitrary among the three axes, but making it consistently at least
    /// keeps the reconstruction deterministic.
    pub fn from_mat4(m: &Mat4<S>) -> Self {
        let linear = m.linear();
        let mut sx = linear.c[0].length();
        let sy = linear.c[1].length();
        let sz = linear.c[2].length();

        let mut cols = linear.c;
        if linear.determinant().value() < 0.0 {
            sx = -sx;
            cols[0] = -cols[0];
        }

        let eps = S::from_f64(1e-20);
        let unit = |v: Vec3<S>, fallback: Vec3<S>| v.try_normalize(eps).unwrap_or(fallback);
        let rot = Mat3::from_columns(
            unit(cols[0], Vec3::unit_x()),
            unit(cols[1], Vec3::unit_y()),
            unit(cols[2], Vec3::unit_z()),
        );

        Self {
            translation: m.translation(),
            rotation: Quat::from_mat3(rot).normalize(),
            scale: Vec3::new(sx, sy, sz),
        }
    }

    /// `self` applied after `inner`, i.e. the composition `self ∘ inner`.
    ///
    /// Exact only when `self` has uniform scale; otherwise a rotated
    /// non-uniform scale introduces shear, which a TRS triple cannot represent.
    /// Composition therefore goes through matrices and re-decomposes, and the
    /// shear is dropped — which is the same thing every scene graph in this
    /// list of formats does, and the reason artists are told not to put
    /// non-uniform scale on a rotated parent.
    pub fn then(&self, outer: &Self) -> Self {
        Self::from_mat4(&(outer.to_mat4() * self.to_mat4()))
    }

    pub fn transform_point(&self, p: Vec3<S>) -> Vec3<S> {
        self.rotation.rotate(p.mul_elementwise(self.scale)) + self.translation
    }

    pub fn transform_vector(&self, v: Vec3<S>) -> Vec3<S> {
        self.rotation.rotate(v.mul_elementwise(self.scale))
    }

    /// The inverse transform, or `None` if any scale component is zero.
    pub fn try_inverse(&self) -> Option<Self> {
        let s = self.scale;
        if (0..3).any(|i| s.c[i].value().abs() < 1e-20) {
            return None;
        }
        let inv_scale = Vec3::new(s.x().recip(), s.y().recip(), s.z().recip());
        let inv_rot = self.rotation.inverse();
        Some(Self {
            translation: inv_rot.rotate(-self.translation).mul_elementwise(inv_scale),
            rotation: inv_rot,
            scale: inv_scale,
        })
    }

    /// Whether this transform mirrors — an odd number of negative scale axes.
    pub fn flips_orientation(&self) -> bool {
        let s = self.scale;
        (s.x() * s.y() * s.z()).value() < 0.0
    }

    /// Whether the transform is a pure rigid motion, to within `tolerance`.
    /// Physics and FEA exporters care: a scaled body needs its inertia tensor
    /// recomputed, a rigidly placed one does not.
    pub fn is_rigid(&self, tolerance: f64) -> bool {
        (0..3).all(|i| (self.scale.c[i].value() - 1.0).abs() <= tolerance)
    }

    pub fn transform_bounds(&self, b: &Aabb3<S>) -> Aabb3<S> {
        b.transformed(&self.to_mat4())
    }

    pub fn to_f64(&self) -> Transform<f64> {
        Transform {
            translation: self.translation.to_f64(),
            rotation: self.rotation.to_f64(),
            scale: self.scale.to_f64(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_3;

    fn approx(a: Vec3<f64>, b: Vec3<f64>) {
        assert!((a - b).length() < 1e-9, "{a:?} != {b:?}");
    }

    #[test]
    fn transform_and_matrix_agree() {
        let t = Transform {
            translation: Vec3::new(1.0, -2.0, 3.0),
            rotation: Quat::from_axis_angle(Vec3::new(1.0, 1.0, 0.0), FRAC_PI_3),
            scale: Vec3::new(2.0, 2.0, 2.0),
        };
        let m = t.to_mat4();
        for p in [Vec3::zero(), Vec3::unit_x(), Vec3::new(4.0, 5.0, 6.0)] {
            approx(t.transform_point(p), m.transform_point(p));
        }
    }

    #[test]
    fn inverse_undoes_the_transform() {
        let t = Transform {
            translation: Vec3::new(5.0, 0.0, -1.0),
            rotation: Quat::from_axis_angle(Vec3::<f64>::unit_z(), 0.7),
            scale: Vec3::splat(3.0),
        };
        let inv = t.try_inverse().expect("non-degenerate");
        let p = Vec3::new(1.0, 2.0, 3.0);
        approx(inv.transform_point(t.transform_point(p)), p);
    }

    #[test]
    fn a_zero_scale_transform_has_no_inverse() {
        let flat = Transform::from_scale(Vec3::<f64>::new(1.0, 0.0, 1.0));
        assert!(flat.try_inverse().is_none());
    }

    #[test]
    fn decomposition_round_trips_a_rigid_transform() {
        let t = Transform {
            translation: Vec3::new(-4.0, 8.0, 0.5),
            rotation: Quat::from_axis_angle(Vec3::new(0.0, 1.0, 1.0), 1.2),
            scale: Vec3::splat(1.0),
        };
        let back = Transform::from_mat4(&t.to_mat4());
        approx(back.translation, t.translation);
        approx(back.scale, t.scale);
        approx(
            back.rotation.rotate(Vec3::unit_x()),
            t.rotation.rotate(Vec3::unit_x()),
        );
    }

    #[test]
    fn a_mirror_survives_decomposition_as_a_negative_scale() {
        let m = Mat4::from_scale(Vec3::<f64>::new(1.0, 1.0, -1.0));
        let t = Transform::from_mat4(&m);
        assert!(t.flips_orientation());
        // Sign is folded into x by convention, but the action is the same.
        approx(
            t.transform_point(Vec3::new(1.0, 1.0, 1.0)),
            Vec3::new(1.0, 1.0, -1.0),
        );
    }

    #[test]
    fn composition_applies_the_inner_transform_first() {
        let inner = Transform::from_translation(Vec3::<f64>::new(1.0, 0.0, 0.0));
        let outer = Transform::from_rotation(Quat::from_axis_angle(
            Vec3::unit_z(),
            std::f64::consts::FRAC_PI_2,
        ));
        let composed = inner.then(&outer);
        // Move along x, then rotate: ends up on +y.
        approx(composed.transform_point(Vec3::zero()), Vec3::unit_y());
    }

    #[test]
    fn scale_is_recognised_as_non_rigid() {
        assert!(Transform::<f64>::identity().is_rigid(1e-9));
        assert!(!Transform::from_scale(Vec3::<f64>::new(1.0, 1.0, 1.01)).is_rigid(1e-9));
    }
}
