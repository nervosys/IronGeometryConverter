// Every unsafe block in IronGeometryConverter lives in `iron-ffi`, where the C ABI
// requires it. This makes that confinement a compiler guarantee rather than an
// observation that holds until someone adds a block here.
#![forbid(unsafe_code)]

//! # iron-core
//!
//! Identity, units, tolerances and linear algebra for IronGeometryConverter.
//!
//! Everything here is generic over [`Scalar`], so the same vector, matrix and
//! transform code serves an ordinary `f64` pipeline, a tape-recorded
//! differentiable one, and a forward-mode sensitivity analysis without being
//! written three times.
//!
//! ## What lives here and why
//!
//! - [`vector`], [`matrix`], [`quaternion`], [`transform`], [`bounds`] —
//!   linear algebra written by hand, because no existing Rust linear-algebra
//!   crate is generic over a scalar that can carry a derivative.
//! - [`units`] — the coordinate-frame machinery. Most of what goes wrong in 3D
//!   interchange goes wrong here, so it gets a real type rather than a comment.
//! - [`tolerance`] — comparison thresholds derived from model size, because a
//!   fixed epsilon is wrong for both a bridge and a MEMS die.
//! - [`id`] — document-local, reproducible entity handles.
//! - [`error`] — one error type for the workspace, shaped around what an agent
//!   needs to be told.
//!
//! ## Example
//!
//! ```
//! use iron_core::{CoordinateFrame, Vec3};
//!
//! // A metre of Blender "up" is a hundred centimetres of Unreal "up" — and the
//! // conversion also reports that winding must be reversed, because the two
//! // engines disagree about handedness.
//! let m = CoordinateFrame::BLENDER.conversion_to::<f64>(&CoordinateFrame::UNREAL);
//! assert_eq!(m.transform_vector(Vec3::unit_z()), Vec3::new(0.0, 0.0, 100.0));
//! assert!(m.flips_orientation());
//! ```

pub mod bounds;
pub mod error;
pub mod id;
pub mod matrix;
pub mod quaternion;
pub mod tolerance;
pub mod transform;
pub mod units;
pub mod vector;

pub use bounds::{Aabb3, Sphere};
pub use error::{IronError, Location, Result};
pub use id::{EntityId, IdAllocator};
pub use matrix::{Mat3, Mat4};
pub use quaternion::Quat;
pub use tolerance::Tolerance;
pub use transform::Transform;
pub use units::{AngleUnit, Axis, CoordinateFrame, Handedness, LengthUnit};
pub use vector::{Vec2, Vec3, Vec4};

// Re-exported so downstream crates can be generic over the scalar type without
// each of them depending on iron-autodiff directly.
pub use iron_autodiff::{Dual, Gradients, Scalar, Tape, TapeScope, Var};
