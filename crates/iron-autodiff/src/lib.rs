// Every unsafe block in IronGeometryConverter lives in `iron-ffi`, where the C ABI
// requires it. This makes that confinement a compiler guarantee rather than an
// observation that holds until someone adds a block here.
#![forbid(unsafe_code)]

//! # iron-autodiff
//!
//! The numeric substrate the rest of IronGeometryConverter is written against.
//!
//! ## Why differentiability lives at the bottom
//!
//! Most geometry libraries pick `f32` or `f64` and bake it into every buffer,
//! every algorithm and every file reader. Adding gradients afterwards then
//! means rewriting the algorithms — which is why differentiable geometry
//! usually lives in a separate, much smaller library that can only do the
//! handful of operations someone bothered to port.
//!
//! IronGeometryConverter inverts that. Nothing in the engine mentions `f64` directly;
//! every position, normal, weight and knot is a [`Scalar`]. Instantiating a
//! mesh at [`f64`] gives an ordinary fast mesh, instantiating the *same code*
//! at [`Var`] gives one whose every operation is recorded on a tape, and
//! instantiating it at [`Dual`] gives forward-mode directional derivatives.
//! A subdivision routine written once is differentiable for free, and cannot
//! drift out of sync with its non-differentiable twin, because there isn't one.
//!
//! ## The two modes, and when each is right
//!
//! | | [`Var`] (reverse) | [`Dual`] (forward) |
//! |---|---|---|
//! | cost | one pass per *output* | one pass per *input direction* |
//! | use for | a scalar loss over a whole mesh | sensitivity of a mesh to one design parameter |
//! | memory | a tape proportional to the op count | none |
//!
//! Generative 3D modelling wants reverse mode: one loss, a million vertex
//! coordinates. CAD parameter studies want forward mode: three parameters, a
//! whole surface of outputs. Nesting them — `Dual<Var>` — gives
//! Hessian-vector products, which is what a second-order shape optimiser needs.
//!
//! ## Example
//!
//! ```
//! use iron_autodiff::{Scalar, Tape, Var};
//!
//! let _t = Tape::scope();
//! let x = Var::variable(3.0);
//! let y = Var::variable(4.0);
//! let r = (x * x + y * y).sqrt();
//!
//! assert!((r.value() - 5.0).abs() < 1e-12);
//! let g = r.backward();
//! // d/dx sqrt(x^2+y^2) = x/r = 0.6
//! assert!((g.wrt(x) - 0.6).abs() < 1e-12);
//! assert!((g.wrt(y) - 0.8).abs() < 1e-12);
//! ```
//!
//! ## Layout
//!
//! - [`scalar`] — the [`Scalar`] trait every numeric type in the engine satisfies
//! - [`tape`] — the reverse-mode tape, its thread-local storage and scoping
//! - [`var`] — the recorded scalar, [`Var`]
//! - [`dual`] — forward-mode [`Dual`] numbers, nestable for higher orders
//! - [`grad`] — the gradient vector produced by a reverse pass

pub mod dual;
pub mod grad;
pub mod scalar;
pub mod tape;
pub mod var;

pub use dual::Dual;
pub use grad::Gradients;
pub use scalar::Scalar;
pub use tape::{Tape, TapeScope, TapeStats};
pub use var::Var;

/// Convenience alias for the common "differentiate a scalar loss" setup.
pub type Real = f64;
