//! The engine's error type.
//!
//! One enum for the whole workspace rather than one per crate. The deciding
//! consideration is the agent interface: every failure eventually has to be
//! rendered as a sentence an agent reads and acts on, and a tower of `From`
//! conversions between eight crate-local error types loses the useful part of
//! the message at each hop. A flat enum with a documented variant per *kind of
//! thing that can be wrong* keeps the message intact and makes the variants
//! themselves a checklist of what the engine promises to detect.

use std::fmt;
use std::path::PathBuf;
use thiserror::Error;

/// Anything that can go wrong inside IronGeometryConverter.
#[derive(Debug, Error)]
pub enum IronError {
    /// The caller asked for something the engine will not do, with a reason.
    ///
    /// Distinct from [`IronError::Internal`] in exactly the way a refusal is
    /// distinct from a crash: this one means the request was understood and
    /// declined, so an agent should change the request rather than retry it.
    #[error("{0}")]
    Refused(String),

    /// A parameter was outside its declared domain.
    #[error("invalid parameter `{name}`: {detail}")]
    InvalidParameter { name: String, detail: String },

    /// A referenced entity does not exist.
    #[error("no such {kind}: {id}")]
    NotFound { kind: &'static str, id: String },

    /// The file could not be parsed as the format it claimed to be.
    #[error("{format} parse error at {location}: {detail}")]
    Parse {
        format: &'static str,
        location: Location,
        detail: String,
    },

    /// The format was recognised but the engine has no reader or writer for it.
    #[error("{format} is recognised but {direction} is not implemented")]
    Unsupported {
        format: String,
        direction: &'static str,
    },

    /// The file's extension and contents disagree, or neither is recognised.
    #[error("cannot determine format of {path}: {detail}")]
    UnknownFormat { path: PathBuf, detail: String },

    /// Geometry that is structurally invalid — an index past the end of the
    /// vertex array, a face with two identical corners, a shell that is not
    /// closed where the operation requires it.
    #[error("invalid geometry: {0}")]
    InvalidGeometry(String),

    /// An operation was attempted on geometry that does not meet its
    /// preconditions.
    #[error("{operation} requires {requirement}, but {actual}")]
    Precondition {
        operation: String,
        requirement: String,
        actual: String,
    },

    /// A numerical failure: a singular matrix, a non-convergent solve, a NaN
    /// that reached a boundary check.
    #[error("numerical failure in {operation}: {detail}")]
    Numerical { operation: String, detail: String },

    /// A chunk's contents do not match the hash that names it.
    #[error("chunk {id} is corrupt: {detail}")]
    CorruptChunk { id: String, detail: String },

    /// Underlying I/O failure, with the path that caused it.
    ///
    /// The path is carried separately because `std::io::Error` does not include
    /// it, and "the system cannot find the file specified" without a filename is
    /// the least useful message in computing.
    #[error("{operation} {path}: {source}")]
    Io {
        operation: &'static str,
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },

    /// JSON encoding or decoding failed.
    #[error("json: {0}")]
    Json(String),

    /// A bug in the engine.
    #[error("internal error: {0}")]
    Internal(String),
}

impl IronError {
    pub fn refused(msg: impl Into<String>) -> Self {
        Self::Refused(msg.into())
    }

    pub fn invalid_parameter(name: impl Into<String>, detail: impl Into<String>) -> Self {
        Self::InvalidParameter {
            name: name.into(),
            detail: detail.into(),
        }
    }

    pub fn not_found(kind: &'static str, id: impl fmt::Display) -> Self {
        Self::NotFound {
            kind,
            id: id.to_string(),
        }
    }

    pub fn parse(format: &'static str, location: Location, detail: impl Into<String>) -> Self {
        Self::Parse {
            format,
            location,
            detail: detail.into(),
        }
    }

    pub fn invalid_geometry(detail: impl Into<String>) -> Self {
        Self::InvalidGeometry(detail.into())
    }

    pub fn precondition(
        operation: impl Into<String>,
        requirement: impl Into<String>,
        actual: impl Into<String>,
    ) -> Self {
        Self::Precondition {
            operation: operation.into(),
            requirement: requirement.into(),
            actual: actual.into(),
        }
    }

    pub fn numerical(operation: impl Into<String>, detail: impl Into<String>) -> Self {
        Self::Numerical {
            operation: operation.into(),
            detail: detail.into(),
        }
    }

    pub fn io(operation: &'static str, path: impl Into<PathBuf>, source: std::io::Error) -> Self {
        Self::Io {
            operation,
            path: path.into(),
            source,
        }
    }

    pub fn internal(detail: impl Into<String>) -> Self {
        Self::Internal(detail.into())
    }

    /// Whether retrying with different arguments could succeed.
    ///
    /// The agent interface uses this to decide between reporting a refusal —
    /// which an agent can work around — and reporting a failure, which it
    /// cannot. Getting this distinction right is what stops an agent from
    /// looping on an operation that will never work.
    pub fn is_caller_correctable(&self) -> bool {
        matches!(
            self,
            Self::Refused(_)
                | Self::InvalidParameter { .. }
                | Self::NotFound { .. }
                | Self::Precondition { .. }
                | Self::Unsupported { .. }
                | Self::UnknownFormat { .. }
        )
    }

    /// A short, stable machine-readable tag, for agents that branch on the kind
    /// of failure rather than on its text.
    pub fn kind(&self) -> &'static str {
        match self {
            Self::Refused(_) => "refused",
            Self::InvalidParameter { .. } => "invalid_parameter",
            Self::NotFound { .. } => "not_found",
            Self::Parse { .. } => "parse",
            Self::Unsupported { .. } => "unsupported",
            Self::UnknownFormat { .. } => "unknown_format",
            Self::InvalidGeometry(_) => "invalid_geometry",
            Self::Precondition { .. } => "precondition",
            Self::Numerical { .. } => "numerical",
            Self::CorruptChunk { .. } => "corrupt_chunk",
            Self::Io { .. } => "io",
            Self::Json(_) => "json",
            Self::Internal(_) => "internal",
        }
    }
}

/// Where in a file a parse failed.
///
/// Text formats report a line, binary formats a byte offset, and both are
/// worth carrying: "unexpected token" with no position is a message that sends
/// someone to open a 400 MB file in a text editor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Location {
    Line(usize),
    Byte(usize),
    /// The failure is not attributable to a position — a missing required
    /// section, say.
    Unknown,
}

impl fmt::Display for Location {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Line(n) => write!(f, "line {n}"),
            Self::Byte(n) => write!(f, "byte {n}"),
            Self::Unknown => write!(f, "unknown position"),
        }
    }
}

/// The workspace result type.
pub type Result<T> = std::result::Result<T, IronError>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_errors_name_a_position() {
        let e = IronError::parse("obj", Location::Line(17), "expected 3 floats, found 2");
        assert!(e.to_string().contains("line 17"), "{e}");
        assert!(e.to_string().contains("obj"), "{e}");
    }

    #[test]
    fn io_errors_name_the_path() {
        let e = IronError::io(
            "reading",
            "models/bracket.step",
            std::io::Error::new(std::io::ErrorKind::NotFound, "not found"),
        );
        assert!(e.to_string().contains("bracket.step"), "{e}");
    }

    #[test]
    fn refusals_are_correctable_and_internal_errors_are_not() {
        assert!(IronError::refused("mesh is not closed").is_caller_correctable());
        assert!(
            IronError::precondition("volume", "a closed mesh", "17 boundary edges")
                .is_caller_correctable()
        );
        assert!(!IronError::internal("unreachable").is_caller_correctable());
        assert!(!IronError::numerical("inverse", "singular").is_caller_correctable());
    }

    #[test]
    fn precondition_messages_read_as_a_sentence() {
        let e = IronError::precondition("volume", "a closed mesh", "17 boundary edges");
        assert_eq!(
            e.to_string(),
            "volume requires a closed mesh, but 17 boundary edges"
        );
    }

    #[test]
    fn kinds_are_distinct_per_variant() {
        let kinds = [
            IronError::refused("x").kind(),
            IronError::internal("x").kind(),
            IronError::invalid_geometry("x").kind(),
        ];
        let unique: std::collections::HashSet<_> = kinds.iter().collect();
        assert_eq!(unique.len(), kinds.len());
    }
}
