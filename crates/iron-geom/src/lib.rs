// Every unsafe block in IronGeometryConverter lives in `iron-ffi`, where the C ABI
// requires it. This makes that confinement a compiler guarantee rather than an
// observation that holds until someone adds a block here.
#![forbid(unsafe_code)]

//! # iron-geom
//!
//! What a 3D model *is*, in IronGeometryConverter.
//!
//! Every representation here is generic over [`Scalar`], so the same mesh,
//! surface and scene code serves an ordinary `f64` pipeline and a
//! tape-recorded differentiable one. There is no separate "differentiable
//! mesh" that could drift out of step with the real one, because there is only
//! one mesh.
//!
//! ## The representations, and why each earns its place
//!
//! - [`mesh`] — triangles and n-gons in one type, with open-ended
//!   [`attribute`] buffers so solver fields and manufacturing tags survive a
//!   round trip.
//! - [`cloud`] — point clouds as a first-class citizen, because scanned and
//!   simulated input increasingly arrives that way.
//! - [`nurbs`] — exact curves and surfaces, kept rather than tessellated on
//!   import, because CAM and inspection cannot work from triangles.
//! - [`brep`] — the solid-model topology STEP and Parasolid encode, carried
//!   faithfully without pretending to be a kernel.
//! - [`scene`] — instanced placement, so a thousand bolts are one mesh.
//! - [`document`] — the root, which knows its own units and keeps a record of
//!   what has been done to it.
//! - [`topology`] — connectivity derived on demand, never stored stale.
//! - [`primitives`] — parametric solids, exact enough to test against and
//!   differentiable with respect to their own dimensions.
//!
//! ## Example
//!
//! ```
//! use iron_geom::{primitives, Adjacency};
//! use iron_core::Vec3;
//!
//! let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
//! assert_eq!(cube.volume().unwrap(), 8.0);
//!
//! // Topology is a question asked of the mesh, not a field stored in it.
//! let report = Adjacency::build(&cube).report(&cube);
//! assert_eq!(report.genus, Some(0));
//! ```
//!
//! [`Scalar`]: iron_autodiff::Scalar

pub mod attribute;
pub mod brep;
pub mod cloud;
pub mod document;
pub mod mesh;
pub mod nurbs;
pub mod primitives;
pub mod scene;
pub mod tessellate;
pub mod topology;

pub use attribute::{Attribute, AttributeData, AttributeSet, Domain};
pub use brep::{Brep, BrepStatistics};
pub use cloud::{PointCloud, PointGrid};
pub use document::{Document, DocumentStatistics, ProvenanceEntry};
pub use mesh::Mesh;
pub use nurbs::{KnotVector, NurbsCurve, NurbsSurface};
pub use scene::{GeometryRef, Material, Node, Scene};
pub use tessellate::{TessellationOptions, TessellationReport};
pub use topology::{Adjacency, Edge, TopologyReport};
