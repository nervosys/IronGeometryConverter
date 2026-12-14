//! Forward-mode differentiation by dual numbers.
//!
//! A [`Dual`] carries a value and one directional derivative, and propagates
//! both through every operation. Unlike the tape it allocates nothing and can
//! cross threads, but it answers a different question: the tape gives the
//! derivative of *one output* with respect to everything, a dual gives the
//! derivative of *everything* with respect to one input direction.
//!
//! ## What it is for here
//!
//! Parametric CAD. A fillet radius, a wall thickness, a draft angle — a handful
//! of inputs producing an entire surface. Seeding one parameter with a unit
//! derivative and evaluating the model once yields the sensitivity of every
//! output point to that parameter, which is exactly what a tolerance study or a
//! constraint solver's Jacobian column needs.
//!
//! ## Nesting
//!
//! [`Dual`] is generic over its component scalar and itself implements
//! [`Scalar`], so the type composes with itself and with [`Var`]:
//!
//! - `Dual<f64>` — first-order sensitivity
//! - `Dual<Dual<f64>>` — second derivatives along a direction
//! - `Dual<Var>` — forward-over-reverse, i.e. Hessian-vector products, which is
//!   what a Newton-type shape optimiser consumes
//!
//! [`Var`]: crate::Var

use crate::scalar::Scalar;
use std::fmt;
use std::iter::Sum;
use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

/// A value paired with its derivative along one direction.
#[derive(Clone, Copy, Default)]
pub struct Dual<S: Scalar = f64> {
    /// The value itself.
    pub re: S,
    /// The derivative of the value along the seeded direction.
    pub du: S,
}

impl<S: Scalar> Dual<S> {
    /// A value with a derivative of zero — a constant of the model.
    pub fn constant(re: S) -> Self {
        Self { re, du: S::ZERO }
    }

    /// The input being differentiated with respect to: derivative one.
    pub fn seed(re: S) -> Self {
        Self { re, du: S::ONE }
    }

    /// A value with an explicitly chosen derivative, for seeding a direction
    /// across several inputs at once.
    pub fn new(re: S, du: S) -> Self {
        Self { re, du }
    }

    /// Apply a function given its value and its derivative at `self.re`.
    #[inline]
    fn chain(self, value: S, derivative: S) -> Self {
        Self {
            re: value,
            du: derivative * self.du,
        }
    }
}

impl<S: Scalar> fmt::Debug for Dual<S> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?}+{:?}ε", self.re, self.du)
    }
}

impl<S: Scalar> PartialEq for Dual<S> {
    fn eq(&self, other: &Self) -> bool {
        self.re == other.re
    }
}

impl<S: Scalar> PartialOrd for Dual<S> {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        self.re.partial_cmp(&other.re)
    }
}

impl<S: Scalar> Add for Dual<S> {
    type Output = Self;
    #[inline]
    fn add(self, rhs: Self) -> Self {
        Self::new(self.re + rhs.re, self.du + rhs.du)
    }
}

impl<S: Scalar> Sub for Dual<S> {
    type Output = Self;
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.re - rhs.re, self.du - rhs.du)
    }
}

impl<S: Scalar> Mul for Dual<S> {
    type Output = Self;
    #[inline]
    fn mul(self, rhs: Self) -> Self {
        Self::new(self.re * rhs.re, self.du * rhs.re + self.re * rhs.du)
    }
}

impl<S: Scalar> Div for Dual<S> {
    type Output = Self;
    #[inline]
    fn div(self, rhs: Self) -> Self {
        let inv = rhs.re.recip();
        Self::new(
            self.re * inv,
            (self.du * rhs.re - self.re * rhs.du) * inv * inv,
        )
    }
}

impl<S: Scalar> Neg for Dual<S> {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        Self::new(-self.re, -self.du)
    }
}

macro_rules! impl_assign {
    ($trait:ident, $method:ident, $op:tt) => {
        impl<S: Scalar> $trait for Dual<S> {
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

impl<S: Scalar> Sum for Dual<S> {
    fn sum<I: Iterator<Item = Self>>(iter: I) -> Self {
        iter.fold(Self::constant(S::ZERO), |a, b| a + b)
    }
}

impl<S: Scalar> Scalar for Dual<S> {
    const ZERO: Self = Dual {
        re: S::ZERO,
        du: S::ZERO,
    };
    const ONE: Self = Dual {
        re: S::ONE,
        du: S::ZERO,
    };

    #[inline]
    fn from_f64(x: f64) -> Self {
        Self::constant(S::from_f64(x))
    }

    #[inline]
    fn value(self) -> f64 {
        self.re.value()
    }

    fn abs(self) -> Self {
        self.chain(self.re.abs(), self.re.signum())
    }

    fn sqrt(self) -> Self {
        let r = self.re.sqrt();
        // Regularised at zero for the same reason as the reverse-mode rule: a
        // degenerate edge must not produce an infinite sensitivity.
        let d = if r.value() > 0.0 {
            S::half() / r
        } else {
            S::ZERO
        };
        self.chain(r, d)
    }

    fn recip(self) -> Self {
        let inv = self.re.recip();
        self.chain(inv, -inv * inv)
    }

    fn exp(self) -> Self {
        let e = self.re.exp();
        self.chain(e, e)
    }

    fn ln(self) -> Self {
        self.chain(self.re.ln(), self.re.recip())
    }

    fn sin(self) -> Self {
        self.chain(self.re.sin(), self.re.cos())
    }

    fn cos(self) -> Self {
        self.chain(self.re.cos(), -self.re.sin())
    }

    fn tan(self) -> Self {
        let t = self.re.tan();
        self.chain(t, S::ONE + t * t)
    }

    fn asin(self) -> Self {
        let d = S::ONE - self.re * self.re;
        let d = if d.value() > 0.0 {
            d.sqrt().recip()
        } else {
            S::ZERO
        };
        self.chain(self.re.asin(), d)
    }

    fn acos(self) -> Self {
        let d = S::ONE - self.re * self.re;
        let d = if d.value() > 0.0 {
            -d.sqrt().recip()
        } else {
            S::ZERO
        };
        self.chain(self.re.acos(), d)
    }

    fn atan2(self, x: Self) -> Self {
        let denom = self.re * self.re + x.re * x.re;
        let du = if denom.value() > 0.0 {
            (x.re * self.du - self.re * x.du) / denom
        } else {
            S::ZERO
        };
        Self::new(self.re.atan2(x.re), du)
    }

    fn powf(self, e: Self) -> Self {
        let v = self.re.powf(e.re);
        // d/dt a(t)^b(t) = a^b * ( b' ln a + b a'/a ). The first term is dropped
        // for a non-positive base, where ln is undefined; with a constant
        // exponent b' is zero and the term would vanish regardless.
        let from_base = e.re * self.du / self.re;
        let from_exp = if self.re.value() > 0.0 {
            e.du * self.re.ln()
        } else {
            S::ZERO
        };
        Self::new(v, v * (from_base + from_exp))
    }

    #[inline]
    fn is_finite(self) -> bool {
        self.re.is_finite() && self.du.is_finite()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Tape, Var};

    #[test]
    fn a_seeded_input_propagates_its_derivative() {
        // f(x) = x^3 + sin x, f'(2) = 3*4 + cos 2
        let x = Dual::seed(2.0f64);
        let f = x * x * x + x.sin();
        assert!((f.du - (12.0 + 2.0f64.cos())).abs() < 1e-12);
    }

    #[test]
    fn unseeded_inputs_contribute_nothing() {
        // Partial with respect to x only: y is a constant of this evaluation.
        let x = Dual::seed(3.0f64);
        let y = Dual::constant(4.0f64);
        assert_eq!((x * y).du, 4.0);
        assert_eq!((y * y).du, 0.0);
    }

    #[test]
    fn nesting_gives_second_derivatives() {
        // f(x) = x^4. f'(x) = 4x^3, f''(x) = 12x^2. At x = 2: 32 and 48.
        let x: Dual<Dual<f64>> = Dual::new(Dual::seed(2.0), Dual::constant(1.0));
        let f = x * x * x * x;
        assert!((f.re.du - 32.0).abs() < 1e-10);
        assert!((f.du.du - 48.0).abs() < 1e-10);
    }

    #[test]
    fn forward_over_reverse_yields_a_hessian_vector_product() {
        // f(x, y) = x^2 y. Hessian is [[2y, 2x], [2x, 0]].
        // Along the direction (1, 0) that is (2y, 2x) = (6, 4) at (2, 3).
        let _scope = Tape::scope();
        let xv = Var::variable(2.0);
        let yv = Var::variable(3.0);

        let x = Dual::new(xv, Var::constant(1.0)); // seeded direction
        let y = Dual::new(yv, Var::constant(0.0));
        let f = x * x * y;

        // Differentiating the *derivative component* reverse-mode gives the
        // Hessian row for the seeded direction.
        let g = f.du.backward();
        assert!((g.wrt(xv) - 6.0).abs() < 1e-10, "got {}", g.wrt(xv));
        assert!((g.wrt(yv) - 4.0).abs() < 1e-10, "got {}", g.wrt(yv));
    }

    #[test]
    fn division_matches_the_quotient_rule() {
        // f(x) = (x^2 + 1) / x, f'(x) = 1 - 1/x^2. At x = 2: 0.75
        let x = Dual::seed(2.0f64);
        let f = (x * x + Dual::constant(1.0)) / x;
        assert!((f.du - 0.75).abs() < 1e-12);
    }
}
