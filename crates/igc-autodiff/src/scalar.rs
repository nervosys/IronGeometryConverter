//! The numeric interface every geometry algorithm in IronGeometryConverter is written
//! against.
//!
//! The method set is deliberately the *intersection* of what geometry needs and
//! what can be differentiated: arithmetic, roots, trigonometry, exponentials
//! and comparison. Anything outside it — bit manipulation, integer division,
//! formatting tricks — is excluded on purpose, because an algorithm that needs
//! those cannot be differentiated and should not silently compile at [`Var`].
//!
//! [`Var`]: crate::Var

use std::fmt::Debug;
use std::iter::Sum;
use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

/// A real number that geometry can be built out of.
///
/// ## Why comparison is `PartialOrd` and not `Ord`
///
/// Geometry code branches on sign and magnitude constantly — which side of a
/// plane, whether an edge is degenerate, which of two candidates is nearer. All
/// of those must work identically at `f64` and at a tracked scalar, so
/// comparison is part of the trait. It stays *partial* because NaN exists and
/// pretending otherwise would hide exactly the failures
/// [`Scalar::is_finite`] is here to catch.
///
/// ## Why branching is safe here
///
/// Comparing tracked scalars compares their *values*, so a branch picks a
/// branch — it does not record anything. The derivative is therefore the
/// derivative of the branch that was taken, which is correct everywhere except
/// on the measure-zero set where the branch flips. That is the same compromise
/// every AD framework makes for `min`, `max` and `abs`, and it is the reason
/// [`Scalar::min`] is a method rather than a free function: each backend gets
/// to choose its own subgradient at the kink.
pub trait Scalar:
    Copy
    + Clone
    + Debug
    + PartialEq
    + PartialOrd
    + Default
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
    + AddAssign
    + SubAssign
    + MulAssign
    + DivAssign
    + Sum<Self>
    + Send
    + 'static
{
    /// The additive identity.
    const ZERO: Self;
    /// The multiplicative identity.
    const ONE: Self;

    /// Lift a literal into this scalar type.
    ///
    /// Constants lifted this way carry no derivative — a `2.0` written in a
    /// formula is a constant of the model, not a parameter of it. Parameters
    /// are created explicitly, with `Var::variable`.
    fn from_f64(x: f64) -> Self;

    /// The underlying real value, with any derivative information discarded.
    fn value(self) -> f64;

    fn abs(self) -> Self;
    fn sqrt(self) -> Self;
    fn recip(self) -> Self;
    fn exp(self) -> Self;
    fn ln(self) -> Self;
    fn sin(self) -> Self;
    fn cos(self) -> Self;
    fn tan(self) -> Self;
    fn asin(self) -> Self;
    fn acos(self) -> Self;
    fn atan2(self, x: Self) -> Self;
    fn powf(self, e: Self) -> Self;

    /// Whether the value is neither NaN nor infinite.
    ///
    /// Used at every boundary where numbers enter the engine. A NaN coordinate
    /// that reaches a spatial index turns into a corrupted tree rather than an
    /// error, so it is rejected where it arrives instead.
    fn is_finite(self) -> bool;

    /// Integer power, by binary exponentiation.
    ///
    /// Provided rather than deferred to [`Scalar::powf`] because `powf` goes
    /// through `ln`, which is undefined for a negative base — and squaring a
    /// negative coordinate is completely ordinary.
    fn powi(self, mut n: i32) -> Self {
        let invert = n < 0;
        if invert {
            n = -n;
        }
        let mut result = Self::ONE;
        let mut base = self;
        while n > 0 {
            if n & 1 == 1 {
                result *= base;
            }
            base *= base;
            n >>= 1;
        }
        if invert { result.recip() } else { result }
    }

    /// The smaller of two values, by [`Scalar::value`].
    fn min(self, other: Self) -> Self {
        if other < self { other } else { self }
    }

    /// The larger of two values, by [`Scalar::value`].
    fn max(self, other: Self) -> Self {
        if other > self { other } else { self }
    }

    fn clamp(self, lo: Self, hi: Self) -> Self {
        self.max(lo).min(hi)
    }

    /// `-1`, `0` or `+1`. Constant, so it contributes no derivative.
    fn signum(self) -> Self {
        let v = self.value();
        if v > 0.0 {
            Self::ONE
        } else if v < 0.0 {
            -Self::ONE
        } else {
            Self::ZERO
        }
    }

    /// Linear interpolation, `self` at `t == 0` and `other` at `t == 1`.
    ///
    /// Written as `a + (b - a) * t` rather than `a*(1-t) + b*t` so that `t == 0`
    /// reproduces `a` bit-for-bit, which subdivision and skinning rely on to
    /// keep untouched vertices exactly where they were.
    fn lerp(self, other: Self, t: Self) -> Self {
        self + (other - self) * t
    }

    fn two() -> Self {
        Self::from_f64(2.0)
    }

    fn half() -> Self {
        Self::from_f64(0.5)
    }
}

macro_rules! impl_scalar_for_float {
    ($t:ty) => {
        impl Scalar for $t {
            const ZERO: Self = 0.0;
            const ONE: Self = 1.0;

            #[inline]
            fn from_f64(x: f64) -> Self {
                x as $t
            }
            #[inline]
            fn value(self) -> f64 {
                self as f64
            }
            #[inline]
            fn abs(self) -> Self {
                <$t>::abs(self)
            }
            #[inline]
            fn sqrt(self) -> Self {
                <$t>::sqrt(self)
            }
            #[inline]
            fn recip(self) -> Self {
                <$t>::recip(self)
            }
            #[inline]
            fn exp(self) -> Self {
                <$t>::exp(self)
            }
            #[inline]
            fn ln(self) -> Self {
                <$t>::ln(self)
            }
            #[inline]
            fn sin(self) -> Self {
                <$t>::sin(self)
            }
            #[inline]
            fn cos(self) -> Self {
                <$t>::cos(self)
            }
            #[inline]
            fn tan(self) -> Self {
                <$t>::tan(self)
            }
            #[inline]
            fn asin(self) -> Self {
                <$t>::asin(self)
            }
            #[inline]
            fn acos(self) -> Self {
                <$t>::acos(self)
            }
            #[inline]
            fn atan2(self, x: Self) -> Self {
                <$t>::atan2(self, x)
            }
            #[inline]
            fn powf(self, e: Self) -> Self {
                <$t>::powf(self, e)
            }
            #[inline]
            fn powi(self, n: i32) -> Self {
                <$t>::powi(self, n)
            }
            #[inline]
            fn is_finite(self) -> bool {
                <$t>::is_finite(self)
            }
            #[inline]
            fn min(self, other: Self) -> Self {
                <$t>::min(self, other)
            }
            #[inline]
            fn max(self, other: Self) -> Self {
                <$t>::max(self, other)
            }
        }
    };
}

impl_scalar_for_float!(f32);
impl_scalar_for_float!(f64);

/// Sum a sequence in a numerically stable way.
///
/// Geometry sums are long and badly conditioned — a million triangle areas, of
/// which most are tiny and a few are large. Naive accumulation loses the tail
/// entirely; Neumaier compensation recovers it for the cost of two extra flops
/// per element, and is worth it because mesh volume and centroid feed directly
/// into physics.
///
/// The compensation is itself differentiable: it is only additions and
/// subtractions, so running this at [`Var`] records the same corrections and
/// propagates gradients through them unchanged.
///
/// [`Var`]: crate::Var
pub fn stable_sum<S: Scalar>(values: impl IntoIterator<Item = S>) -> S {
    let mut sum = S::ZERO;
    let mut compensation = S::ZERO;
    for x in values {
        let t = sum + x;
        // The lost low-order bits land in whichever operand was smaller.
        if sum.abs() >= x.abs() {
            compensation += (sum - t) + x;
        } else {
            compensation += (x - t) + sum;
        }
        sum = t;
    }
    sum + compensation
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn powi_is_exact_where_powf_is_merely_close() {
        // IEEE `pow` special-cases integral exponents, so it agrees in value —
        // but it reaches the answer through `exp(y ln x)` and rounds, whereas
        // repeated multiplication of a representable base is exact.
        assert_eq!(Scalar::powi(-2.0f64, 3), -8.0);
        assert_eq!(Scalar::powi(1.1f64, 2), 1.1 * 1.1);

        // A non-integral exponent on a negative base has no real value at all,
        // which is the case `powi` exists to keep out of geometry code.
        assert!(Scalar::powf(-2.0f64, 2.5).is_nan());
    }

    #[test]
    fn powi_of_zero_is_one_for_every_base() {
        for base in [-3.0f64, 0.0, 0.5, 1e9] {
            assert_eq!(Scalar::powi(base, 0), 1.0);
        }
    }

    #[test]
    fn negative_exponents_invert() {
        assert!((Scalar::powi(2.0f64, -3) - 0.125).abs() < 1e-15);
    }

    #[test]
    fn stable_sum_recovers_a_tail_naive_addition_discards() {
        // One large value followed by many tiny ones: each tiny addend is below
        // the large value's ulp, so naive accumulation returns the large value
        // unchanged and loses all of them.
        let mut values = vec![1e16f64];
        values.extend(std::iter::repeat_n(1.0, 1000));

        let naive: f64 = values.iter().copied().sum();
        let stable = stable_sum(values.iter().copied());

        assert_eq!(naive, 1e16, "naive sum is expected to lose the tail");
        assert_eq!(stable, 1e16 + 1000.0);
    }

    #[test]
    fn lerp_reproduces_endpoints_exactly() {
        let a = 0.1f64;
        let b = 0.7f64;
        assert_eq!(a.lerp(b, 0.0), a);
        assert_eq!(a.lerp(b, 1.0), b);
    }
}
