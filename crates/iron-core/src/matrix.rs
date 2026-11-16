//! 3x3 and 4x4 matrices in column-major order.
//!
//! ## Why column-major
//!
//! Because glTF, OpenGL, USD, Vulkan and every GPU buffer IronGeometryConverter will
//! ever hand a matrix to are column-major. Storing row-major internally would
//! mean a transpose at every one of those boundaries, and a transpose that is
//! *sometimes* applied is the single most common source of mirrored,
//! inside-out imports. The cost is that `m.c[col][row]` reads backwards to
//! anyone expecting mathematical notation, which is what [`Mat4::at`] is for.

use crate::vector::{Vec3, Vec4};
use iron_autodiff::Scalar;
use serde::{Deserialize, Serialize};
use std::ops::{Add, Mul, Sub};

/// A 3x3 matrix — rotation, scale and shear, without translation.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Mat3<S: Scalar = f64> {
    /// Columns, each a basis vector of the transformed frame.
    pub c: [Vec3<S>; 3],
}

impl<S: Scalar> Default for Mat3<S> {
    fn default() -> Self {
        Self::identity()
    }
}

impl<S: Scalar> Mat3<S> {
    pub fn from_columns(x: Vec3<S>, y: Vec3<S>, z: Vec3<S>) -> Self {
        Self { c: [x, y, z] }
    }

    pub fn identity() -> Self {
        Self::from_columns(Vec3::unit_x(), Vec3::unit_y(), Vec3::unit_z())
    }

    pub fn zero() -> Self {
        Self::from_columns(Vec3::zero(), Vec3::zero(), Vec3::zero())
    }

    pub fn from_diagonal(d: Vec3<S>) -> Self {
        Self::from_columns(
            Vec3::new(d.x(), S::ZERO, S::ZERO),
            Vec3::new(S::ZERO, d.y(), S::ZERO),
            Vec3::new(S::ZERO, S::ZERO, d.z()),
        )
    }

    /// Element at `(row, col)`, in the order mathematics writes it.
    #[inline]
    pub fn at(&self, row: usize, col: usize) -> S {
        self.c[col].c[row]
    }

    pub fn set(&mut self, row: usize, col: usize, v: S) {
        self.c[col].c[row] = v;
    }

    pub fn row(&self, row: usize) -> Vec3<S> {
        Vec3::new(self.at(row, 0), self.at(row, 1), self.at(row, 2))
    }

    pub fn transpose(&self) -> Self {
        Self::from_columns(self.row(0), self.row(1), self.row(2))
    }

    pub fn determinant(&self) -> S {
        self.c[0].dot(self.c[1].cross(self.c[2]))
    }

    /// The outer product `a b^T`, whose columns are `a` scaled by each component
    /// of `b`. The building block of quadric error matrices and inertia tensors.
    pub fn outer(a: Vec3<S>, b: Vec3<S>) -> Self {
        Self::from_columns(a * b.x(), a * b.y(), a * b.z())
    }

    /// Inverse, or `None` if the matrix is singular to within `epsilon`.
    ///
    /// By cofactors rather than elimination: there is no pivoting, so the
    /// arithmetic is a fixed sequence of multiplies and adds. That matters for
    /// differentiation — a pivoting strategy would make the *structure* of the
    /// computation depend on the values, so the recorded tape would differ
    /// between otherwise identical calls.
    pub fn try_inverse(&self, epsilon: S) -> Option<Self> {
        let cof0 = self.c[1].cross(self.c[2]);
        let cof1 = self.c[2].cross(self.c[0]);
        let cof2 = self.c[0].cross(self.c[1]);
        let det = self.c[0].dot(cof0);
        if det.abs() <= epsilon {
            return None;
        }
        let inv_det = det.recip();
        // Cofactors form the columns of the adjugate transpose, so the rows of
        // the inverse are the cofactors scaled — hence the transpose here.
        Some(Self::from_columns(cof0 * inv_det, cof1 * inv_det, cof2 * inv_det).transpose())
    }

    /// Trace, the sum of the diagonal.
    pub fn trace(&self) -> S {
        self.at(0, 0) + self.at(1, 1) + self.at(2, 2)
    }

    /// Multiply a column vector.
    #[inline]
    pub fn transform(&self, v: Vec3<S>) -> Vec3<S> {
        self.c[0] * v.x() + self.c[1] * v.y() + self.c[2] * v.z()
    }

    /// Scale every entry.
    pub fn scaled(&self, by: S) -> Self {
        Self::from_columns(self.c[0] * by, self.c[1] * by, self.c[2] * by)
    }

    pub fn to_f64(&self) -> Mat3<f64> {
        Mat3::from_columns(
            self.c[0].to_f64(),
            self.c[1].to_f64(),
            self.c[2].to_f64(),
        )
    }
}

impl<S: Scalar> Mul for Mat3<S> {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        Self::from_columns(
            self.transform(rhs.c[0]),
            self.transform(rhs.c[1]),
            self.transform(rhs.c[2]),
        )
    }
}

/// Componentwise addition.
///
/// Matrices add where they represent *quantities* rather than transforms —
/// inertia tensors, quadric error matrices, covariance. Composing transforms is
/// multiplication; adding two rotations is meaningless and the type deliberately
/// does not stop you, because the same type serves both roles and distinguishing
/// them would need a second one.
impl<S: Scalar> Add for Mat3<S> {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self::from_columns(
            self.c[0] + rhs.c[0],
            self.c[1] + rhs.c[1],
            self.c[2] + rhs.c[2],
        )
    }
}

impl<S: Scalar> Sub for Mat3<S> {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self::from_columns(
            self.c[0] - rhs.c[0],
            self.c[1] - rhs.c[1],
            self.c[2] - rhs.c[2],
        )
    }
}

impl<S: Scalar> Mul<Vec3<S>> for Mat3<S> {
    type Output = Vec3<S>;
    fn mul(self, v: Vec3<S>) -> Vec3<S> {
        self.transform(v)
    }
}

/// A 4x4 matrix — the general affine or projective transform.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Mat4<S: Scalar = f64> {
    pub c: [Vec4<S>; 4],
}

impl<S: Scalar> Default for Mat4<S> {
    fn default() -> Self {
        Self::identity()
    }
}

impl<S: Scalar> Mat4<S> {
    pub fn from_columns(x: Vec4<S>, y: Vec4<S>, z: Vec4<S>, w: Vec4<S>) -> Self {
        Self { c: [x, y, z, w] }
    }

    pub fn identity() -> Self {
        Self::from_columns(
            Vec4::new(S::ONE, S::ZERO, S::ZERO, S::ZERO),
            Vec4::new(S::ZERO, S::ONE, S::ZERO, S::ZERO),
            Vec4::new(S::ZERO, S::ZERO, S::ONE, S::ZERO),
            Vec4::new(S::ZERO, S::ZERO, S::ZERO, S::ONE),
        )
    }

    /// Build from a linear part and a translation.
    pub fn from_linear_translation(linear: Mat3<S>, t: Vec3<S>) -> Self {
        Self::from_columns(
            Vec4::from_vec3(linear.c[0], S::ZERO),
            Vec4::from_vec3(linear.c[1], S::ZERO),
            Vec4::from_vec3(linear.c[2], S::ZERO),
            Vec4::from_vec3(t, S::ONE),
        )
    }

    pub fn from_translation(t: Vec3<S>) -> Self {
        Self::from_linear_translation(Mat3::identity(), t)
    }

    pub fn from_scale(s: Vec3<S>) -> Self {
        Self::from_linear_translation(Mat3::from_diagonal(s), Vec3::zero())
    }

    /// Read a column-major array, the layout used by glTF's `node.matrix` and
    /// by OpenGL.
    pub fn from_column_major(m: [S; 16]) -> Self {
        Self::from_columns(
            Vec4::new(m[0], m[1], m[2], m[3]),
            Vec4::new(m[4], m[5], m[6], m[7]),
            Vec4::new(m[8], m[9], m[10], m[11]),
            Vec4::new(m[12], m[13], m[14], m[15]),
        )
    }

    pub fn to_column_major(&self) -> [S; 16] {
        let mut out = [S::ZERO; 16];
        for col in 0..4 {
            for row in 0..4 {
                out[col * 4 + row] = self.c[col].c[row];
            }
        }
        out
    }

    #[inline]
    pub fn at(&self, row: usize, col: usize) -> S {
        self.c[col].c[row]
    }

    /// The upper-left 3x3 block: rotation, scale and shear.
    pub fn linear(&self) -> Mat3<S> {
        Mat3::from_columns(self.c[0].xyz(), self.c[1].xyz(), self.c[2].xyz())
    }

    pub fn translation(&self) -> Vec3<S> {
        self.c[3].xyz()
    }

    pub fn transpose(&self) -> Self {
        let mut out = Self::identity();
        for col in 0..4 {
            for row in 0..4 {
                out.c[row].c[col] = self.c[col].c[row];
            }
        }
        out
    }

    /// Transform a *point*: the translation column applies.
    #[inline]
    pub fn transform_point(&self, p: Vec3<S>) -> Vec3<S> {
        self.linear().transform(p) + self.translation()
    }

    /// Transform a *direction*: the translation column does not apply.
    #[inline]
    pub fn transform_vector(&self, v: Vec3<S>) -> Vec3<S> {
        self.linear().transform(v)
    }

    /// Transform a *normal*, which follows the inverse transpose.
    ///
    /// Normals are covectors: under a non-uniform scale a surface normal tilts
    /// the opposite way to a tangent, and transforming it like a direction
    /// detaches it from the surface. The visible result is lighting that slides
    /// across a stretched model, and — worse for this engine's purposes —
    /// contact normals that point into a body rather than out of it, which
    /// physics engines resolve by flinging the body across the scene.
    ///
    /// `None` when the linear part is singular, since there is then no
    /// well-defined normal transform.
    pub fn transform_normal(&self, n: Vec3<S>) -> Option<Vec3<S>> {
        let inv = self.linear().try_inverse(S::from_f64(1e-20))?;
        Some(inv.transpose().transform(n))
    }

    pub fn transform_vec4(&self, v: Vec4<S>) -> Vec4<S> {
        let mut out = [S::ZERO; 4];
        for (row, slot) in out.iter_mut().enumerate() {
            *slot = (0..4).map(|col| self.at(row, col) * v.c[col]).sum();
        }
        Vec4 { c: out }
    }

    pub fn determinant(&self) -> S {
        // Laplace expansion along the last row, which is `[0,0,0,1]` for every
        // affine transform and so collapses to the 3x3 determinant in the case
        // that actually dominates.
        let m = |r: usize, c: usize| self.at(r, c);
        let mut det = S::ZERO;
        for col in 0..4 {
            let sign = if col % 2 == 0 { S::ONE } else { -S::ONE };
            let mut sub = Mat3::zero();
            let mut sc = 0;
            for c in 0..4 {
                if c == col {
                    continue;
                }
                for r in 1..4 {
                    sub.set(r - 1, sc, m(r, c));
                }
                sc += 1;
            }
            det += sign * m(0, col) * sub.determinant();
        }
        det
    }

    /// Inverse of an affine transform, or `None` if the linear part is singular.
    ///
    /// Restricted to affine on purpose. A general 4x4 inverse would be four
    /// times the arithmetic and, applied to the projective matrices it would
    /// then accept, would silently produce transforms that do not preserve
    /// parallel lines — which is never what a CAD or physics pipeline wants
    /// from a scene-graph node.
    pub fn try_inverse_affine(&self, epsilon: S) -> Option<Self> {
        let inv_linear = self.linear().try_inverse(epsilon)?;
        let inv_t = -inv_linear.transform(self.translation());
        Some(Self::from_linear_translation(inv_linear, inv_t))
    }

    /// Whether the transform flips handedness.
    ///
    /// A negative determinant means every triangle's winding is reversed by this
    /// matrix. Importers must know, because applying such a transform without
    /// also flipping the index order turns a solid inside out — the mirrored
    /// sub-assembly that renders black and reports negative volume.
    pub fn flips_orientation(&self) -> bool {
        self.linear().determinant().value() < 0.0
    }

    pub fn to_f64(&self) -> Mat4<f64> {
        let mut out = Mat4::<f64>::identity();
        for col in 0..4 {
            for row in 0..4 {
                out.c[col].c[row] = self.c[col].c[row].value();
            }
        }
        out
    }
}

impl<S: Scalar> Mul for Mat4<S> {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        Self::from_columns(
            self.transform_vec4(rhs.c[0]),
            self.transform_vec4(rhs.c[1]),
            self.transform_vec4(rhs.c[2]),
            self.transform_vec4(rhs.c[3]),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approx(a: Vec3<f64>, b: Vec3<f64>) {
        assert!((a - b).length() < 1e-12, "{a:?} != {b:?}");
    }

    #[test]
    fn inverse_undoes_the_transform() {
        let m = Mat4::from_linear_translation(
            Mat3::from_columns(
                Vec3::new(0.0, 2.0, 0.0),
                Vec3::new(-3.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 1.5),
            ),
            Vec3::new(7.0, -2.0, 4.0),
        );
        let inv = m.try_inverse_affine(1e-12).expect("non-singular");
        let p = Vec3::new(1.0, 2.0, 3.0);
        approx(inv.transform_point(m.transform_point(p)), p);
    }

    #[test]
    fn a_singular_matrix_reports_failure() {
        let flat = Mat3::from_diagonal(Vec3::<f64>::new(1.0, 1.0, 0.0));
        assert!(flat.try_inverse(1e-12).is_none());
        assert!(
            Mat4::from_linear_translation(flat, Vec3::zero())
                .try_inverse_affine(1e-12)
                .is_none()
        );
    }

    #[test]
    fn normals_stay_perpendicular_under_non_uniform_scale() {
        // A 45-degree surface in the xy-plane, stretched 4x along x. Treating
        // the normal as a direction would leave it visibly off the surface.
        let m = Mat4::from_scale(Vec3::<f64>::new(4.0, 1.0, 1.0));
        let tangent = Vec3::new(1.0, -1.0, 0.0);
        let normal = Vec3::new(1.0, 1.0, 0.0);

        let t2 = m.transform_vector(tangent);
        let naive = m.transform_vector(normal);
        let correct = m.transform_normal(normal).expect("invertible");

        assert!(t2.dot(naive).abs() > 1.0, "the naive rule detaches it");
        assert!(t2.dot(correct).abs() < 1e-12);
    }

    #[test]
    fn mirroring_is_detected() {
        assert!(Mat4::from_scale(Vec3::<f64>::new(1.0, -1.0, 1.0)).flips_orientation());
        assert!(!Mat4::from_scale(Vec3::<f64>::new(2.0, 2.0, 2.0)).flips_orientation());
        assert!(!Mat4::<f64>::identity().flips_orientation());
    }

    #[test]
    fn determinant_agrees_between_the_three_and_four_dimensional_forms() {
        let linear = Mat3::from_columns(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(0.0, 1.0, 4.0),
            Vec3::new(5.0, 6.0, 0.0),
        );
        let affine = Mat4::from_linear_translation(linear, Vec3::new(9.0, 9.0, 9.0));
        assert!((affine.determinant() - linear.determinant()).abs() < 1e-12);
    }

    #[test]
    fn column_major_round_trips_through_the_gltf_layout() {
        let m = Mat4::from_translation(Vec3::<f64>::new(1.0, 2.0, 3.0));
        let flat = m.to_column_major();
        // glTF stores the translation in elements 12..15.
        assert_eq!(&flat[12..16], &[1.0, 2.0, 3.0, 1.0]);
        assert_eq!(Mat4::from_column_major(flat), m);
    }
}
