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

pub use crate::common::xf::*;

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
