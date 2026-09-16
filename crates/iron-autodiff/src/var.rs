//! [`Var`]: a real number that remembers how it was computed.

use crate::grad::Gradients;
use crate::scalar::Scalar;
use crate::tape::{NO_NODE, Tape};
use std::fmt;
use std::iter::Sum;
use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

/// A scalar whose operations are recorded for reverse-mode differentiation.
///
/// Sixteen bytes and [`Copy`]: a value, plus the index of the tape node that
/// produced it. Keeping the value inline rather than looking it up on the tape
/// is what makes [`Scalar::value`] free, which matters because geometry code
/// reads values constantly — for comparisons, for spatial hashing, for deciding
/// whether a triangle is degenerate — and only rarely needs the derivative.
///
/// Constants carry no node. See [`crate::tape`] for why that makes the generic
/// instantiation cheap.
#[derive(Clone, Copy)]
pub struct Var {
    value: f64,
    node: u32,
}

impl Var {
    /// Declare an independent variable — something a gradient can be taken with
    /// respect to.
    pub fn variable(value: f64) -> Self {
        Self {
            value,
            node: Tape::push_leaf(),
        }
    }

    /// Declare a whole parameter vector at once.
    ///
    /// The usual entry point for shape optimisation, where the parameters are
    /// the mesh's own coordinates.
    pub fn variables(values: &[f64]) -> Vec<Self> {
        values.iter().map(|v| Self::variable(*v)).collect()
    }

    /// A constant: participates in arithmetic, contributes no derivative, and
    /// touches no tape.
    pub const fn constant(value: f64) -> Self {
        Self {
            value,
            node: NO_NODE,
        }
    }

    /// Whether this value descends from any declared variable.
    pub fn is_tracked(self) -> bool {
        self.node != NO_NODE
    }

    pub(crate) fn node(self) -> u32 {
        self.node
    }

    /// Run the reverse pass, treating `self` as the output.
    pub fn backward(self) -> Gradients {
        Tape::backward(self.node)
    }

    /// Record an operation with one parent.
    #[inline]
    fn unary(self, value: f64, partial: f64) -> Self {
        Self {
            value,
            node: Tape::push_unary(self.node, partial),
        }
    }

    /// Record an operation with two parents.
    #[inline]
    fn binary(self, rhs: Self, value: f64, d_self: f64, d_rhs: f64) -> Self {
        Self {
            value,
            node: Tape::push_binary(self.node, d_self, rhs.node, d_rhs),
        }
    }
}

impl Default for Var {
    fn default() -> Self {
        Self::constant(0.0)
    }
}

impl fmt::Debug for Var {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.is_tracked() {
            write!(f, "{}~{}", self.value, self.node)
        } else {
            write!(f, "{}", self.value)
        }
    }
}

impl fmt::Display for Var {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(&self.value, f)
    }
}

/// Equality and ordering compare values, not provenance.
///
/// Two vars that happen to hold the same number are equal even if one is a
/// constant and the other the end of a long computation. Geometry needs that:
/// a vertex-welding pass that distinguished coordinates by how they were
/// derived would weld nothing.
impl PartialEq for Var {
    fn eq(&self, other: &Self) -> bool {
        self.value == other.value
    }
}

impl PartialOrd for Var {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        self.value.partial_cmp(&other.value)
    }
}

impl Add for Var {
    type Output = Self;
    #[inline]
    fn add(self, rhs: Self) -> Self {
        self.binary(rhs, self.value + rhs.value, 1.0, 1.0)
    }
}

impl Sub for Var {
    type Output = Self;
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        self.binary(rhs, self.value - rhs.value, 1.0, -1.0)
    }
}

impl Mul for Var {
    type Output = Self;
    #[inline]
    fn mul(self, rhs: Self) -> Self {
        self.binary(rhs, self.value * rhs.value, rhs.value, self.value)
    }
}

impl Div for Var {
    type Output = Self;
    #[inline]
    fn div(self, rhs: Self) -> Self {
        let inv = 1.0 / rhs.value;
        self.binary(
            rhs,
            self.value * inv,
            inv,
            -self.value * inv * inv,
        )
    }
}

impl Neg for Var {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        self.unary(-self.value, -1.0)
    }
}

macro_rules! impl_assign {
    ($trait:ident, $method:ident, $op:tt) => {
        impl $trait for Var {
            #[inline]
            fn $method(&mut self, rhs: Self) {
                *self = *self $op rhs;
            }
        }
    };
}

impl_assign!(AddAssign, add_assign, +);
impl_assign!(SubAssign, sub_assign, -);
impl_assign!(MulAssign, mul_assign, *);
impl_assign!(DivAssign, div_assign, /);

impl Sum for Var {
    fn sum<I: Iterator<Item = Self>>(iter: I) -> Self {
        iter.fold(Self::constant(0.0), |a, b| a + b)
    }
}

impl Scalar for Var {
    const ZERO: Self = Var::constant(0.0);
    const ONE: Self = Var::constant(1.0);

    #[inline]
    fn from_f64(x: f64) -> Self {
        Self::constant(x)
    }

    #[inline]
    fn value(self) -> f64 {
        self.value
    }

    fn abs(self) -> Self {
        // Subgradient 0 at the kink. Choosing 0 rather than ±1 keeps a vertex
        // sitting exactly on a symmetry plane from being pushed off it by an
        // arbitrary tie-break.
        let d = if self.value > 0.0 {
            1.0
        } else if self.value < 0.0 {
            -1.0
        } else {
            0.0
        };
        self.unary(self.value.abs(), d)
    }

    fn sqrt(self) -> Self {
        let r = self.value.sqrt();
        // The true derivative diverges at zero. Geometry reaches it routinely —
        // a zero-length edge, a degenerate triangle normal — and an infinite
        // adjoint there would poison every parameter the vertex touches. Zero is
        // the standard regularisation and keeps the optimiser moving.
        let d = if r > 0.0 { 0.5 / r } else { 0.0 };
        self.unary(r, d)
    }

    fn recip(self) -> Self {
        let inv = 1.0 / self.value;
        self.unary(inv, -inv * inv)
    }

    fn exp(self) -> Self {
        let e = self.value.exp();
        self.unary(e, e)
    }

    fn ln(self) -> Self {
        self.unary(self.value.ln(), 1.0 / self.value)
    }

    fn sin(self) -> Self {
        self.unary(self.value.sin(), self.value.cos())
    }

    fn cos(self) -> Self {
        self.unary(self.value.cos(), -self.value.sin())
    }

    fn tan(self) -> Self {
        let t = self.value.tan();
        self.unary(t, 1.0 + t * t)
    }

    fn asin(self) -> Self {
        let d = 1.0 - self.value * self.value;
        let d = if d > 0.0 { 1.0 / d.sqrt() } else { 0.0 };
        self.unary(self.value.asin(), d)
    }

    fn acos(self) -> Self {
        let d = 1.0 - self.value * self.value;
        let d = if d > 0.0 { -1.0 / d.sqrt() } else { 0.0 };
        self.unary(self.value.acos(), d)
    }

    fn atan2(self, x: Self) -> Self {
        let denom = self.value * self.value + x.value * x.value;
        let (dy, dx) = if denom > 0.0 {
            (x.value / denom, -self.value / denom)
        } else {
            (0.0, 0.0)
        };
        self.binary(x, self.value.atan2(x.value), dy, dx)
    }

    fn powf(self, e: Self) -> Self {
        let v = self.value.powf(e.value);
        let d_base = e.value * self.value.powf(e.value - 1.0);
        // d/de of a^e is a^e ln(a), which is undefined for a <= 0. When the
        // exponent is a constant — the overwhelmingly common case — that slot is
        // dropped by the tape anyway, so the NaN never materialises.
        let d_exp = if self.value > 0.0 {
            v * self.value.ln()
        } else {
            0.0
        };
        self.binary(e, v, d_base, d_exp)
    }

    #[inline]
    fn is_finite(self) -> bool {
        self.value.is_finite()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Compare an analytic gradient against a central finite difference.
    ///
    /// The tolerance is loose because central differences on an f64 lose roughly
    /// half their significant digits; anything tighter would test the difference
    /// scheme rather than the tape.
    fn check_gradient(f: impl Fn(Var) -> Var, at: f64) {
        let _scope = Tape::scope();
        let x = Var::variable(at);
        let analytic = f(x).backward().wrt(x);

        let h = 1e-6 * at.abs().max(1.0);
        let numeric = (f(Var::constant(at + h)).value() - f(Var::constant(at - h)).value()) / (2.0 * h);

        assert!(
            (analytic - numeric).abs() <= 1e-5 * numeric.abs().max(1.0),
            "at {at}: analytic {analytic}, numeric {numeric}"
        );
    }

    #[test]
    fn elementary_derivatives_match_finite_differences() {
        check_gradient(|x| x * x * x, 1.7);
        check_gradient(|x| x.sqrt(), 2.5);
        check_gradient(|x| x.recip(), 3.0);
        check_gradient(|x| x.exp(), 0.7);
        check_gradient(|x| x.ln(), 2.0);
        check_gradient(|x| x.sin(), 0.4);
        check_gradient(|x| x.cos(), 0.4);
        check_gradient(|x| x.tan(), 0.4);
        check_gradient(|x| x.asin(), 0.3);
        check_gradient(|x| x.acos(), 0.3);
        check_gradient(|x| x.powf(Var::constant(2.5)), 1.4);
        check_gradient(|x| x.atan2(Var::constant(2.0)), 1.1);
        check_gradient(|x| (x * x + Var::constant(1.0)).sqrt().ln(), 1.3);
    }

    #[test]
    fn a_reused_variable_accumulates_both_paths() {
        let _scope = Tape::scope();
        let x = Var::variable(2.0);
        // y = x*x + 3x, dy/dx = 2x + 3 = 7
        let y = x * x + Var::constant(3.0) * x;
        assert!((y.backward().wrt(x) - 7.0).abs() < 1e-12);
    }

    #[test]
    fn partials_of_a_multivariate_function_are_independent() {
        let _scope = Tape::scope();
        let x = Var::variable(3.0);
        let y = Var::variable(4.0);
        let f = x * y + y.sin();

        let g = f.backward();
        assert!((g.wrt(x) - 4.0).abs() < 1e-12);
        assert!((g.wrt(y) - (3.0 + 4.0f64.cos())).abs() < 1e-12);
    }

    #[test]
    fn sqrt_at_zero_yields_a_finite_gradient() {
        let _scope = Tape::scope();
        let x = Var::variable(0.0);
        let g = x.sqrt().backward();
        assert_eq!(g.wrt(x), 0.0);
        assert!(g.is_finite());
    }

    #[test]
    fn summing_many_terms_gives_each_its_own_gradient() {
        let _scope = Tape::scope();
        let vars = Var::variables(&[1.0, 2.0, 3.0, 4.0]);
        // sum of squares: d/dxi = 2 xi
        let total: Var = vars.iter().map(|v| *v * *v).sum();

        let g = total.backward();
        assert_eq!(g.wrt_all(&vars), vec![2.0, 4.0, 6.0, 8.0]);
    }

    #[test]
    fn equality_ignores_how_a_value_was_produced() {
        let _scope = Tape::scope();
        let derived = Var::variable(1.0) + Var::constant(1.0);
        assert_eq!(derived, Var::constant(2.0));
    }
}
