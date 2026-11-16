// Every unsafe block in IronGeometryConverter lives in `iron-ffi`, where the C ABI
// requires it. This makes that confinement a compiler guarantee rather than an
// observation that holds until someone adds a block here.
#![forbid(unsafe_code)]

//! # iron-encode
//!
//! Geometry as a machine-learning model consumes it — and, more importantly,
//! as a model can push back on.
//!
//! ## Why this crate exists
//!
//! Every other crate in IronGeometryConverter serves a program that computes with
//! geometry: a renderer, a solver, a slicer. A neural network is also such a
//! program, but it cannot read a mesh. It reads fixed-shape arrays of numbers,
//! and the step from one to the other — sampling, normalisation, the choice of
//! field — is where most of the information is won or lost. Left to each
//! consumer, that step gets reimplemented once per project, subtly differently
//! each time, and the resulting datasets are silently incomparable.
//!
//! Putting it here is not just deduplication. It is what makes the traffic go
//! both ways. Because the engine's geometry is generic over
//! [`Scalar`](iron_autodiff::Scalar), an encoding computed here is
//! *differentiable*: a loss measured on the encoding differentiates back to the
//! vertices that produced it. A model can therefore do more than consume
//! geometry — it can say where the geometry should have been, and the engine
//! knows which vertices to move. That is the difference between a model that
//! looks at a part and a model that can edit one.
//!
//! ## The encodings
//!
//! | Encoding | Shape | Differentiable |
//! |---|---|---|
//! | [`sample_surface`] — area-weighted surface points and normals | `n × 3` | yes |
//! | [`sdf_grid`] — signed distance on a regular grid | `r × r × r` | yes |
//! | [`occupancy_grid`] — inside/outside on a regular grid | `r × r × r` | no, by construction |
//!
//! Each is framed by a [`Normalization`], which is recorded rather than applied
//! and forgotten, so a prediction can be returned to the units the part is
//! actually made in.
//!
//! ## The three rules everything here follows
//!
//! 1. **Reproducible.** Every draw is a pure function of `(seed, index)`, in
//!    integer arithmetic. The same request gives the same bytes on every
//!    machine, in every run, in any order.
//! 2. **Fixed shape.** A caller asking for `n` samples gets exactly `n`.
//!    Batched training cannot use a ragged array, and "about `n`" is how a
//!    silent truncation gets in.
//! 3. **The choice is constant; the geometry is differentiable.** Which
//!    triangle a sample came from, which cell a value belongs to, which side of
//!    the surface a point is on — all discrete, all held in `f64`, none of them
//!    on the tape. What the geometry *is* at that choice is evaluated in `S`.
//!    This is the split that makes an encoding a training signal.
//!
//! ## Example
//!
//! ```
//! use iron_encode::{Canonical, Dtype, Normalization, encode_samples, sample_surface};
//! use iron_core::Vec3;
//! use iron_geom::primitives;
//!
//! let part = primitives::box_mesh::<f64>(Vec3::new(40.0, 20.0, 10.0));
//!
//! let frame = Normalization::fit(&part, Canonical::UnitCube)?;
//! let samples = sample_surface(&part, 4096, 0)?;
//! let encoding = encode_samples(&samples, &frame, Dtype::F32)?;
//!
//! // Small, structured, and enough to interpret the arrays with.
//! assert_eq!(encoding.manifest.arrays[0].shape, vec![4096, 3]);
//! assert_eq!(encoding.manifest.seed, Some(0));
//! # Ok::<(), iron_core::IronError>(())
//! ```

pub mod grid;
pub mod loss;
pub mod normalize;
pub mod rng;
pub mod sample;
pub mod sdf;
pub mod tensor;

pub use grid::{Field, Grid, GridSpec, MAX_GRID_CELLS, occupancy_grid, sdf_grid};
pub use loss::{mean_surface_distance, sampled_chamfer};
pub use normalize::{Canonical, Normalization};
pub use sample::{MAX_SAMPLES, SurfaceSamples, sample_surface};
pub use sdf::{SignedDistance, signed_distances, unsigned_distances};
pub use tensor::{
    ArrayEntry, Dtype, Encoding, Manifest, Tensor, encode_grid, encode_samples,
};
