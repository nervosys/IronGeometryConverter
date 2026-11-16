// Every unsafe block in IronGeometryConverter lives in `iron-ffi`, where the C ABI
// requires it. This makes that confinement a compiler guarantee rather than an
// observation that holds until someone adds a block here.
#![forbid(unsafe_code)]

//! # iron-ontology
//!
//! A machine-readable description of what the system contains and what can be
//! done to it.
//!
//! ## Why the ontology comes first
//!
//! A conventional application exposes its behaviour through a GUI, and an agent
//! interface is bolted on afterwards — usually as a thin subset, usually
//! drifting out of date. Inverting that is what "agentic-first" means here: the
//! [`Action`] surface is primary, and every other client — the CLI, the C ABI,
//! the plugins — constructs the same actions an agent does. There is no gesture
//! a person can make that an agent cannot, and no capability reachable only
//! through a menu.
//!
//! ## Why it makes testing nearly automatic
//!
//! Because operations declare their parameter types, preconditions and effects,
//! a generator can produce action sequences that are *guaranteed legal* while
//! knowing nothing about geometry — and the same declarations then serve as the
//! oracle. See [`generate`] for the table of what that buys.
//!
//! ## Layout
//!
//! - [`value`] — the dynamic value type and the type language over it
//! - [`schema`] — concepts, operations, predicates, effects, invariants
//! - [`action`] — an invocation, and its validation
//! - [`world`] — the trait a subsystem implements to become drivable
//! - [`generate`] — deterministic generation of legal actions
//! - [`harness`] — campaigns, effect and reversibility checking, shrinking
//! - [`tools`] — the projection onto JSON Schema that agent runtimes consume
//!
//! ## Example
//!
//! ```
//! use iron_ontology::{Action, Value};
//!
//! // An agent's whole interface: name an operation, name its arguments. This
//! // is the same value a toolbar button would build.
//! let action = Action::new("add_primitive")
//!     .with("shape", Value::Text("sphere".into()))
//!     .with("radius", Value::Float(12.5));
//!
//! assert_eq!(action.to_string(), "add_primitive(radius=12.5, shape=\"sphere\")");
//! ```

pub mod action;
pub mod generate;
pub mod harness;
pub mod schema;
pub mod tools;
pub mod value;
pub mod world;

pub use action::{Action, ActionError};
pub use generate::{Generator, Rng};
pub use harness::{
    Campaign, Failure, FailureKind, Report, assert_conformant, assert_refuses, replay, run, shrink,
};
pub use schema::{
    Cmp, Concept, Effect, FactDef, InvariantDef, Ontology, OperationDef, ParamDef, Predicate,
    PropertyDef, Term, list_len,
};
pub use tools::{discovery, tools};
pub use value::{Range, Value, ValueType};
pub use world::{History, Instance, InvariantViolation, Observation, Outcome, World};
