//! An invocation, and its validation against the schema.

use crate::schema::{Ontology, OperationDef};
use crate::value::Value;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt;

/// A request to perform one operation.
///
/// The whole of an agent's interface to any subsystem: name an operation, name
/// its arguments. This is also the value a GUI button would construct, which is
/// what "agentic-first" means concretely — there is no gesture a person can make
/// that an agent cannot.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Action {
    pub operation: String,
    /// Arguments by name.
    ///
    /// A `BTreeMap`, so that the same action always serialises to the same
    /// bytes — which is what makes an action log comparable and a failing
    /// sequence replayable.
    #[serde(default)]
    pub args: BTreeMap<String, Value>,
}

impl Action {
    pub fn new(operation: impl Into<String>) -> Self {
        Self {
            operation: operation.into(),
            args: BTreeMap::new(),
        }
    }

    pub fn with(mut self, name: impl Into<String>, value: Value) -> Self {
        self.args.insert(name.into(), value);
        self
    }

    pub fn get(&self, name: &str) -> Option<&Value> {
        self.args.get(name)
    }

    /// An argument, or the operation's declared default for it.
    ///
    /// Resolving defaults here rather than in each operation's implementation
    /// means the default is the one the *ontology* advertises. Otherwise an
    /// agent reads one default from the schema and gets another from the code.
    pub fn resolve<'a>(&'a self, def: &'a OperationDef, name: &str) -> Option<&'a Value> {
        self.args
            .get(name)
            .or_else(|| def.param_named(name)?.default.as_ref())
    }

    pub fn float(&self, def: &OperationDef, name: &str) -> Option<f64> {
        self.resolve(def, name)?.as_f64()
    }

    pub fn int(&self, def: &OperationDef, name: &str) -> Option<i64> {
        self.resolve(def, name)?.as_int()
    }

    pub fn text<'a>(&'a self, def: &'a OperationDef, name: &str) -> Option<&'a str> {
        self.resolve(def, name)?.as_text()
    }

    pub fn bool(&self, def: &OperationDef, name: &str) -> Option<bool> {
        self.resolve(def, name)?.as_bool()
    }

    pub fn vec3(&self, def: &OperationDef, name: &str) -> Option<[f64; 3]> {
        self.resolve(def, name)?.as_vec3()
    }

    /// Check the action against an ontology.
    ///
    /// Arity, names, types and ranges — everything that can be decided without
    /// looking at the world. Preconditions that depend on what currently exists
    /// are checked separately, against an [`crate::world::Observation`], because
    /// they can only be answered there.
    pub fn validate(&self, ontology: &Ontology) -> Result<(), ActionError> {
        let Some(def) = ontology.operation_named(&self.operation) else {
            // Naming the closest match matters: an agent that mistypes an
            // operation should be corrected, not left to guess.
            let suggestion = closest(&self.operation, ontology);
            return Err(ActionError::UnknownOperation {
                name: self.operation.clone(),
                suggestion,
            });
        };

        for (name, value) in &self.args {
            let Some(param) = def.param_named(name) else {
                return Err(ActionError::UnknownParameter {
                    operation: self.operation.clone(),
                    name: name.clone(),
                    expected: def.params.iter().map(|p| p.name.clone()).collect(),
                });
            };
            if let Err(detail) = param.ty.check(value) {
                return Err(ActionError::BadArgument {
                    operation: self.operation.clone(),
                    name: name.clone(),
                    detail,
                });
            }
        }

        for param in &def.params {
            if param.is_required() && !self.args.contains_key(&param.name) {
                return Err(ActionError::MissingArgument {
                    operation: self.operation.clone(),
                    name: param.name.clone(),
                    ty: param.ty.name(),
                    description: param.description.clone(),
                });
            }
        }
        Ok(())
    }
}

/// The operation name most similar to `name`, if one is close enough to be
/// worth suggesting.
fn closest(name: &str, ontology: &Ontology) -> Option<String> {
    let mut best: Option<(usize, &str)> = None;
    for operation in &ontology.operations {
        let distance = edit_distance(name, &operation.id);
        if best.is_none_or(|(d, _)| distance < d) {
            best = Some((distance, &operation.id));
        }
    }
    // A third of the name's length is a reasonable line between "a typo" and "a
    // different word"; suggesting something wildly different is worse than
    // suggesting nothing.
    best.filter(|(d, _)| *d * 3 <= name.len().max(3))
        .map(|(_, id)| id.to_string())
}

/// Levenshtein distance, iteratively with one row of state.
fn edit_distance(a: &str, b: &str) -> usize {
    let b: Vec<char> = b.chars().collect();
    let mut previous: Vec<usize> = (0..=b.len()).collect();
    let mut current = vec![0usize; b.len() + 1];

    for (i, ca) in a.chars().enumerate() {
        current[0] = i + 1;
        for (j, cb) in b.iter().enumerate() {
            let cost = usize::from(ca != *cb);
            current[j + 1] = (previous[j] + cost)
                .min(previous[j + 1] + 1)
                .min(current[j] + 1);
        }
        std::mem::swap(&mut previous, &mut current);
    }
    previous[b.len()]
}

/// Why an action could not be accepted.
///
/// Every variant carries what an agent needs to fix it, rather than only what
/// went wrong. That is the difference between an error an agent can recover
/// from and one it can only retry.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "error", rename_all = "snake_case")]
pub enum ActionError {
    UnknownOperation {
        name: String,
        suggestion: Option<String>,
    },
    UnknownParameter {
        operation: String,
        name: String,
        expected: Vec<String>,
    },
    MissingArgument {
        operation: String,
        name: String,
        ty: String,
        description: String,
    },
    BadArgument {
        operation: String,
        name: String,
        detail: String,
    },
}

impl fmt::Display for ActionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnknownOperation { name, suggestion } => match suggestion {
                Some(s) => write!(f, "there is no operation `{name}`; did you mean `{s}`?"),
                None => write!(f, "there is no operation `{name}`"),
            },
            Self::UnknownParameter {
                operation,
                name,
                expected,
            } => write!(
                f,
                "`{operation}` has no parameter `{name}`; it takes [{}]",
                expected.join(", ")
            ),
            Self::MissingArgument {
                operation,
                name,
                ty,
                description,
            } => write!(
                f,
                "`{operation}` requires `{name}` ({ty}): {description}"
            ),
            Self::BadArgument {
                operation,
                name,
                detail,
            } => write!(f, "`{operation}` argument `{name}`: {detail}"),
        }
    }
}

impl std::error::Error for ActionError {}

impl fmt::Display for Action {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}(", self.operation)?;
        for (i, (name, value)) in self.args.iter().enumerate() {
            if i > 0 {
                write!(f, ", ")?;
            }
            write!(f, "{name}={value}")?;
        }
        write!(f, ")")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::{Concept, OperationDef, ParamDef};
    use crate::value::{Range, ValueType};

    fn ontology() -> Ontology {
        Ontology::new("test", "1.0", "a test ontology")
            .concept(Concept::new("mesh", "a surface"))
            .operation(
                OperationDef::new("simplify", "reduce the face count")
                    .param(ParamDef::new("mesh", ValueType::id("mesh"), "which mesh"))
                    .param(ParamDef::new(
                        "ratio",
                        ValueType::Float(Range::closed(0.0, 1.0)),
                        "fraction of faces to keep",
                    ))
                    .param(
                        ParamDef::new(
                            "preserve_boundary",
                            ValueType::Bool,
                            "hold the open edges fixed",
                        )
                        .optional(Value::Bool(true)),
                    )
                    .param(
                        ParamDef::new("seed", ValueType::Text, "a label for the run")
                            .optional_absent(),
                    )
                    .mutating(true),
            )
    }

    #[test]
    fn a_well_formed_action_validates() {
        Action::new("simplify")
            .with("mesh", Value::id(1))
            .with("ratio", Value::Float(0.5))
            .validate(&ontology())
            .unwrap();
    }

    #[test]
    fn a_missing_required_argument_says_what_it_is_for() {
        let err = Action::new("simplify")
            .with("mesh", Value::id(1))
            .validate(&ontology())
            .unwrap_err();

        let message = err.to_string();
        assert!(message.contains("ratio"), "{message}");
        assert!(message.contains("float"), "{message}");
        assert!(message.contains("fraction of faces"), "{message}");
    }

    #[test]
    fn an_optional_argument_may_be_omitted_and_resolves_to_its_declared_default() {
        let ontology = ontology();
        let action = Action::new("simplify")
            .with("mesh", Value::id(1))
            .with("ratio", Value::Float(0.5));
        action.validate(&ontology).unwrap();

        let def = ontology.operation_named("simplify").unwrap();
        assert_eq!(action.bool(def, "preserve_boundary"), Some(true));
        // And an explicit argument wins over the default.
        let explicit = action.clone().with("preserve_boundary", Value::Bool(false));
        assert_eq!(explicit.bool(def, "preserve_boundary"), Some(false));
    }

    #[test]
    fn an_out_of_range_argument_names_the_range() {
        let err = Action::new("simplify")
            .with("mesh", Value::id(1))
            .with("ratio", Value::Float(1.5))
            .validate(&ontology())
            .unwrap_err();
        assert!(err.to_string().contains("[0, 1]"), "{err}");
    }

    #[test]
    fn a_mistyped_operation_gets_a_suggestion() {
        let err = Action::new("simplfy").validate(&ontology()).unwrap_err();
        assert!(err.to_string().contains("did you mean `simplify`"), "{err}");
    }

    #[test]
    fn a_wildly_different_name_gets_no_misleading_suggestion() {
        let err = Action::new("launch_rocket").validate(&ontology()).unwrap_err();
        assert!(!err.to_string().contains("did you mean"), "{err}");
    }

    #[test]
    fn an_unknown_parameter_lists_the_ones_that_exist() {
        let err = Action::new("simplify")
            .with("mesh", Value::id(1))
            .with("ratio", Value::Float(0.5))
            .with("quality", Value::Int(3))
            .validate(&ontology())
            .unwrap_err();

        let message = err.to_string();
        assert!(message.contains("quality"), "{message}");
        assert!(message.contains("preserve_boundary"), "{message}");
    }

    #[test]
    fn a_nan_argument_is_refused_at_the_boundary() {
        let err = Action::new("simplify")
            .with("mesh", Value::id(1))
            .with("ratio", Value::Float(f64::NAN))
            .validate(&ontology())
            .unwrap_err();
        assert!(err.to_string().contains("finite"), "{err}");
    }

    #[test]
    fn actions_serialise_stably() {
        // The property replay depends on: the same action, the same bytes.
        let a = Action::new("simplify")
            .with("ratio", Value::Float(0.5))
            .with("mesh", Value::id(1));
        let b = Action::new("simplify")
            .with("mesh", Value::id(1))
            .with("ratio", Value::Float(0.5));

        assert_eq!(
            serde_json::to_string(&a).unwrap(),
            serde_json::to_string(&b).unwrap()
        );
        assert_eq!(a.to_string(), "simplify(mesh=1, ratio=0.5)");
    }

    #[test]
    fn edit_distance_behaves() {
        assert_eq!(edit_distance("", ""), 0);
        assert_eq!(edit_distance("abc", "abc"), 0);
        assert_eq!(edit_distance("abc", "abd"), 1);
        assert_eq!(edit_distance("simplfy", "simplify"), 1);
        assert_eq!(edit_distance("", "abc"), 3);
    }
}
