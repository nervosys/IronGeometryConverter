// Every unsafe block in IronGeometryConverter lives in `igc-ffi`, where the C ABI
// requires it. This makes that confinement a compiler guarantee rather than an
// observation that holds until someone adds a block here.
#![forbid(unsafe_code)]

pub mod schema;
pub mod server;
pub mod world;

pub use igc_ontology::{Action, Observation, Ontology, Outcome, Value, World, discovery, tools};
pub use schema::{ontology, sandboxed_ontology};
pub use server::{handle, serve};
pub use world::GeometryWorld;
