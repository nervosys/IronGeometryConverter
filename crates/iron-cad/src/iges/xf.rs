//! Small vector algebra on plain arrays, and IGES transformation matrices
//! (entity 124).
//!
//! Follows cadmpeg-codec-iges 0.6.12 `entities/geometry.rs` (the 124 matrix
//! and its chain through the Directory's transformation pointer).
//!
//! Changes from cadmpeg: a matrix is judged orthonormal against a tolerance
//! derived from the digits each of its entries was written with (see
//! [`crate::iges::lex::Real::res`]), not from the Global section's declared
//! significance, so `0.707106781` written by a nine-digit writer is accepted
//! whatever the Global section says.

use iron_core::Vec3;

pub type P3 = [f64; 3];

pub fn add(a: P3, b: P3) -> P3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub fn sub(a: P3, b: P3) -> P3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn scl(a: P3, s: f64) -> P3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
pub fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: P3, b: P3) -> P3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub fn len(a: P3) -> f64 {
    dot(a, a).sqrt()
}
pub fn dist(a: P3, b: P3) -> f64 {
    len(sub(a, b))
}
pub fn lerp(a: P3, b: P3, t: f64) -> P3 {
    add(scl(a, 1.0 - t), scl(b, t))
}
/// The unit vector along `a`, or `None` when it is (nearly) zero or not finite.
pub fn unit(a: P3) -> Option<P3> {
    let l = len(a);
    if l.is_finite() && l > 1e-300 {
        Some(scl(a, 1.0 / l))
    } else {
        None
    }
}
pub fn finite(a: P3) -> bool {
    a.iter().all(|v| v.is_finite())
}
/// Any unit vector perpendicular to the unit vector `n`.
pub fn perp(n: P3) -> P3 {
    let axis = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    unit(cross(n, axis)).unwrap_or([0.0, 0.0, 1.0])
}
pub fn vec3(a: P3) -> Vec3<f64> {
    Vec3::new(a[0], a[1], a[2])
}
pub fn p3(v: Vec3<f64>) -> P3 {
    [v.c[0], v.c[1], v.c[2]]
}

/// An affine map: `x -> r x + t`, `r` stored by rows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Xf {
    pub r: [P3; 3],
    pub t: P3,
}

impl Xf {
    pub const IDENTITY: Xf = Xf {
        r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: [0.0; 3],
    };

    pub fn is_identity(&self) -> bool {
        *self == Xf::IDENTITY
    }

    pub fn point(&self, p: P3) -> P3 {
        add(self.vector(p), self.t)
    }

    /// Apply the linear part only: a direction.
    pub fn vector(&self, v: P3) -> P3 {
        [dot(self.r[0], v), dot(self.r[1], v), dot(self.r[2], v)]
    }

    /// `self` applied after `inner`.
    pub fn after(&self, inner: &Xf) -> Xf {
        let col = |j: usize| [inner.r[0][j], inner.r[1][j], inner.r[2][j]];
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell = dot(self.r[i], col(j));
            }
        }
        Xf {
            r,
            t: self.point(inner.t),
        }
    }

    pub fn determinant(&self) -> f64 {
        dot(self.r[0], cross(self.r[1], self.r[2]))
    }

    /// A uniform scale, then nothing else.
    pub fn scaling(s: f64) -> Xf {
        Xf {
            r: [[s, 0.0, 0.0], [0.0, s, 0.0], [0.0, 0.0, s]],
            t: [0.0; 3],
        }
    }

    pub fn translation(t: P3) -> Xf {
        Xf { t, ..Xf::IDENTITY }
    }

    /// Whether the linear part flips handedness.
    pub fn flips(&self) -> bool {
        self.determinant() < 0.0
    }

    /// The mean scale of the linear part.
    pub fn scale(&self) -> f64 {
        self.determinant().abs().cbrt()
    }
}

/// Why a 124 matrix was refused.
#[derive(Debug, Clone, PartialEq)]
pub enum MatrixError {
    Short,
    NotFinite,
    NotOrthonormal { deviation: f64, tolerance: f64 },
}

/// The tolerance a rotation written to the given resolutions can be held to:
/// each entry may be off by its own half-unit, and a product of two entries
/// (a row against a row) by roughly the sum of those, so a few times the
/// coarsest resolution, never less than rounding noise.
pub fn rotation_tolerance(max_res: f64) -> f64 {
    (8.0 * max_res).max(1e-9)
}

/// Build the matrix of a 124 from its twelve numbers
/// `R11 R12 R13 T1 R21 R22 R23 T2 R31 R32 R33 T3` and the resolution of each.
///
/// The rotation part must be orthonormal to within [`rotation_tolerance`] of
/// the coarsest digit written among its nine entries, and have a determinant
/// of +-1 to the same tolerance.
pub fn matrix_from(values: &[f64], res: &[f64]) -> Result<Xf, MatrixError> {
    if values.len() < 12 {
        return Err(MatrixError::Short);
    }
    if values[..12].iter().any(|v| !v.is_finite()) {
        return Err(MatrixError::NotFinite);
    }
    let r = [
        [values[0], values[1], values[2]],
        [values[4], values[5], values[6]],
        [values[8], values[9], values[10]],
    ];
    let t = [values[3], values[7], values[11]];
    let rot_res = [0, 1, 2, 4, 5, 6, 8, 9, 10]
        .iter()
        .map(|i| res.get(*i).copied().unwrap_or(0.0))
        .fold(0.0f64, f64::max);
    let tol = rotation_tolerance(rot_res);
    let mut deviation = 0.0f64;
    for i in 0..3 {
        for j in 0..3 {
            let want = if i == j { 1.0 } else { 0.0 };
            deviation = deviation.max((dot(r[i], r[j]) - want).abs());
        }
    }
    let m = Xf { r, t };
    deviation = deviation.max((m.determinant().abs() - 1.0).abs());
    if deviation > tol {
        return Err(MatrixError::NotOrthonormal {
            deviation,
            tolerance: tol,
        });
    }
    Ok(m)
}
