//! What an agent acts upon.
//!
//! A [`World`] is any subsystem that has declared an [`Ontology`] and can
//! execute the operations in it. The geometry engine is a world; so is a plugin
//! bridge, and so could be a remote service. Nothing in this module knows
//! anything about geometry, which is what lets the conformance harness test all
//! of them with the same code.

use crate::action::Action;
use crate::schema::{Ontology, Predicate, Term};
use crate::value::Value;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// One observed thing.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Instance {
    pub id: u64,
    /// A human-facing name, for logs and for an agent's own reasoning.
    pub label: String,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub properties: BTreeMap<String, Value>,
}

impl Instance {
    pub fn new(id: u64, label: impl Into<String>) -> Self {
        Self {
            id,
            label: label.into(),
            properties: BTreeMap::new(),
        }
    }

    pub fn with(mut self, name: impl Into<String>, value: Value) -> Self {
        self.properties.insert(name.into(), value);
        self
    }
}

/// Undo and redo availability.
///
/// Kept out of [`Observation::facts`] because it is excluded from state
/// comparison: performing an operation and undoing it restores the objects but
/// necessarily leaves the history deeper than it started, and counting that as a
/// difference would make every reversibility check fail.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct History {
    pub can_undo: bool,
    pub can_redo: bool,
}

/// Everything an agent can currently see.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Observation {
    /// Instances by concept id.
    pub instances: BTreeMap<String, Vec<Instance>>,
    pub facts: BTreeMap<String, Value>,
    #[serde(default)]
    pub history: History,
}

impl Observation {
    pub fn add(&mut self, concept: impl Into<String>, instance: Instance) {
        self.instances
            .entry(concept.into())
            .or_default()
            .push(instance);
    }

    pub fn set_fact(&mut self, name: impl Into<String>, value: Value) {
        self.facts.insert(name.into(), value);
    }

    pub fn count(&self, concept: &str) -> usize {
        self.instances.get(concept).map_or(0, Vec::len)
    }

    pub fn ids(&self, concept: &str) -> Vec<u64> {
        self.instances
            .get(concept)
            .map(|v| v.iter().map(|i| i.id).collect())
            .unwrap_or_default()
    }

    /// Resolve a fact by name.
    ///
    /// The reserved `history.` prefix reaches [`History`], so a precondition can
    /// depend on undo availability without that state taking part in state
    /// comparison.
    pub fn fact(&self, name: &str) -> Option<Value> {
        match name {
            "history.can_undo" => Some(Value::Bool(self.history.can_undo)),
            "history.can_redo" => Some(Value::Bool(self.history.can_redo)),
            other => self.facts.get(other).cloned(),
        }
    }

    /// Evaluate a term against this observation.
    fn evaluate(&self, term: &Term) -> Option<f64> {
        match term {
            Term::Count { concept } => Some(self.count(concept) as f64),
            Term::Const { value } => Some(*value),
            Term::Fact { name } => match self.fact(name)? {
                Value::Bool(b) => Some(if b { 1.0 } else { 0.0 }),
                other => other.as_f64(),
            },
        }
    }

    /// Whether a precondition holds right now.
    ///
    /// An unresolvable term yields `false` rather than an error: a precondition
    /// that cannot be evaluated has not been shown to hold, and refusing is the
    /// safe reading.
    pub fn satisfies(&self, predicate: &Predicate) -> bool {
        match (
            self.evaluate(&predicate.left),
            self.evaluate(&predicate.right),
        ) {
            (Some(a), Some(b)) => predicate.cmp.holds(a, b),
            _ => false,
        }
    }

    /// The preconditions of `operation` that do not currently hold.
    pub fn unmet(&self, ontology: &Ontology, operation: &str) -> Vec<String> {
        ontology
            .operation_named(operation)
            .map(|def| {
                def.requires
                    .iter()
                    .filter(|p| !self.satisfies(p))
                    .map(|p| {
                        format!(
                            "{} (currently {})",
                            p.describe(),
                            self.evaluate(&p.left)
                                .map(|v| v.to_string())
                                .unwrap_or_else(|| "unknown".into())
                        )
                    })
                    .collect()
            })
            .unwrap_or_default()
    }

    /// Whether two observations describe the same state.
    ///
    /// Excludes history depth, for the reason given on [`History`].
    pub fn same_state(&self, other: &Self) -> bool {
        self.instances == other.instances && self.facts == other.facts
    }

    /// The first difference between two states, for failure messages.
    pub fn diff(&self, other: &Self) -> Option<String> {
        for (concept, mine) in &self.instances {
            let Some(theirs) = other.instances.get(concept) else {
                return Some(format!("concept `{concept}` disappeared"));
            };
            if theirs == mine {
                continue;
            }
            if theirs.len() != mine.len() {
                return Some(format!(
                    "`{concept}`: {} instance(s) before, {} after",
                    mine.len(),
                    theirs.len()
                ));
            }
            // Same population, different content. Reporting only the count
            // would hide the two cases that actually happen: the instances came
            // back reordered, or one came back changed.
            for (i, (a, b)) in mine.iter().zip(theirs).enumerate() {
                if a == b {
                    continue;
                }
                if a.id != b.id {
                    return Some(format!(
                        "`{concept}` position {i}: {} before, {} after (reordered)",
                        a.id, b.id
                    ));
                }
                for (name, value) in &a.properties {
                    if b.properties.get(name) != Some(value) {
                        let after = b
                            .properties
                            .get(name)
                            .map_or_else(|| "absent".to_string(), Value::to_string);
                        return Some(format!(
                            "`{concept}` {} property `{name}`: {value} -> {after}",
                            a.id
                        ));
                    }
                }
                return Some(format!("`{concept}` {} changed", a.id));
            }
        }
        for concept in other.instances.keys() {
            if !self.instances.contains_key(concept) {
                return Some(format!("concept `{concept}` appeared"));
            }
        }
        for (name, mine) in &self.facts {
            match other.facts.get(name) {
                Some(theirs) if theirs == mine => {}
                Some(theirs) => return Some(format!("fact `{name}`: {mine} -> {theirs}")),
                None => return Some(format!("fact `{name}` disappeared")),
            }
        }
        for name in other.facts.keys() {
            if !self.facts.contains_key(name) {
                return Some(format!("fact `{name}` appeared"));
            }
        }
        None
    }
}

/// The result of attempting an action.
///
/// ## Why refusal and failure are different variants
///
/// This distinction carries the whole test signal. A refusal is the world
/// correctly declining something its preconditions forbid; a failure is the
/// world breaking. The harness treats a refusal of an action whose declared
/// preconditions *held* as a defect — either the specification is wrong or the
/// guard is, and both matter.
///
/// It is also what an agent needs: a refusal means change the request, a failure
/// means stop.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "outcome", rename_all = "snake_case")]
pub enum Outcome {
    Ok {
        message: String,
        /// Ids of anything created, so an agent can act on its own results
        /// without re-observing.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        produced: Vec<u64>,
        /// Structured results, for operations that answer a question.
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        data: BTreeMap<String, Value>,
    },
    /// Declined for a stated, legitimate reason.
    Refused { reason: String },
    /// The operation broke.
    Failed { error: String },
}

impl Outcome {
    pub fn ok(message: impl Into<String>) -> Self {
        Self::Ok {
            message: message.into(),
            produced: Vec::new(),
            data: BTreeMap::new(),
        }
    }

    pub fn produced(message: impl Into<String>, ids: Vec<u64>) -> Self {
        Self::Ok {
            message: message.into(),
            produced: ids,
            data: BTreeMap::new(),
        }
    }

    /// Attach a result value. Only meaningful on a successful outcome.
    pub fn with_data(mut self, name: impl Into<String>, value: Value) -> Self {
        if let Self::Ok { data, .. } = &mut self {
            data.insert(name.into(), value);
        }
        self
    }

    pub fn refused(reason: impl Into<String>) -> Self {
        Self::Refused {
            reason: reason.into(),
        }
    }

    pub fn failed(error: impl Into<String>) -> Self {
        Self::Failed {
            error: error.into(),
        }
    }

    pub fn is_ok(&self) -> bool {
        matches!(self, Self::Ok { .. })
    }

    pub fn message(&self) -> &str {
        match self {
            Self::Ok { message, .. } => message,
            Self::Refused { reason } => reason,
            Self::Failed { error } => error,
        }
    }

    pub fn data(&self, name: &str) -> Option<&Value> {
        match self {
            Self::Ok { data, .. } => data.get(name),
            _ => None,
        }
    }
}

/// A subsystem an agent can drive.
///
/// Object-safe on purpose, so one code path can drive any world in the
/// workspace through a `Box<dyn World>`.
pub trait World {
    /// The operations, concepts and invariants this world offers.
    ///
    /// Must not vary over the world's lifetime: an agent that has read the
    /// ontology once should not find it has changed underneath.
    fn ontology(&self) -> &Ontology;

    /// The current state.
    fn observe(&self) -> Observation;

    /// Execute an action.
    ///
    /// Implementations may assume the action has been validated against the
    /// ontology — [`Action::validate`] does that — but must still handle
    /// references to things that no longer exist, since an agent may be acting
    /// on a stale observation.
    fn perform(&mut self, action: &Action) -> Outcome;

    /// Evaluate one declared invariant.
    ///
    /// An unknown id must be an `Err`, so that declaring an invariant and
    /// forgetting to implement it fails a test rather than silently passing.
    fn check_invariant(&self, id: &str) -> Result<(), String>;

    /// Reverse the last mutating operation, if this world has a history.
    fn undo(&mut self) -> bool {
        false
    }

    /// Re-apply the last undone operation.
    fn redo(&mut self) -> bool {
        false
    }

    /// Validate and then perform, resolving preconditions first.
    ///
    /// The entry point a client should use: it produces the same refusals an
    /// agent would otherwise have to discover by trial.
    fn execute(&mut self, action: &Action) -> Outcome {
        if let Err(e) = action.validate(self.ontology()) {
            return Outcome::refused(e.to_string());
        }
        let unmet = self.observe().unmet(self.ontology(), &action.operation);
        if !unmet.is_empty() {
            return Outcome::refused(format!(
                "`{}` requires {}",
                action.operation,
                unmet.join(" and ")
            ));
        }
        self.perform(action)
    }

    /// Check every declared invariant, collecting all violations.
    fn check_all_invariants(&self) -> Vec<InvariantViolation> {
        self.ontology()
            .invariants
            .iter()
            .filter_map(|def| {
                self.check_invariant(&def.id)
                    .err()
                    .map(|detail| InvariantViolation {
                        id: def.id.clone(),
                        detail,
                    })
            })
            .collect()
    }
}

/// A broken invariant, with the world's own account of how.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct InvariantViolation {
    pub id: String,
    pub detail: String,
}

impl std::fmt::Display for InvariantViolation {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "invariant `{}` violated: {}", self.id, self.detail)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::{Cmp, Concept, OperationDef};

    fn ontology() -> Ontology {
        Ontology::new("test", "1.0", "a test ontology")
            .concept(Concept::new("body", "a solid"))
            .fact("watertight", crate::value::ValueType::Bool, "all closed")
            .operation(
                OperationDef::new("union", "merge two bodies")
                    .requires(Predicate::at_least("body", 2.0))
                    .mutating(true),
            )
    }

    #[test]
    fn history_does_not_affect_state_equality() {
        let mut a = Observation::default();
        a.add("body", Instance::new(1, "Box"));
        let mut b = a.clone();
        b.history.can_undo = true;

        assert!(a.same_state(&b));
        assert_ne!(a, b, "history is observable, just not part of state");
    }

    #[test]
    fn preconditions_are_evaluated_against_the_observation() {
        let ontology = ontology();
        let mut world = Observation::default();
        assert_eq!(world.unmet(&ontology, "union").len(), 1);

        world.add("body", Instance::new(1, "a"));
        assert_eq!(world.unmet(&ontology, "union").len(), 1);

        world.add("body", Instance::new(2, "b"));
        assert!(world.unmet(&ontology, "union").is_empty());
    }

    #[test]
    fn an_unmet_precondition_reports_the_current_value() {
        let mut world = Observation::default();
        world.add("body", Instance::new(1, "a"));
        let unmet = world.unmet(&ontology(), "union");
        assert!(unmet[0].contains("currently 1"), "{unmet:?}");
    }

    #[test]
    fn a_predicate_on_a_missing_fact_does_not_hold() {
        // Refusing is the safe reading: a condition that cannot be evaluated has
        // not been shown to hold.
        let world = Observation::default();
        assert!(!world.satisfies(&Predicate::new(
            Term::fact("watertight"),
            Cmp::Eq,
            Term::constant(1.0)
        )));
    }

    #[test]
    fn boolean_facts_compare_numerically() {
        let mut world = Observation::default();
        world.set_fact("watertight", Value::Bool(true));
        assert!(world.satisfies(&Predicate::new(
            Term::fact("watertight"),
            Cmp::Eq,
            Term::constant(1.0)
        )));
    }

    #[test]
    fn diff_names_the_concept_whose_count_changed() {
        let mut before = Observation::default();
        before.add("body", Instance::new(1, "Box"));
        let after = Observation::default();

        let diff = before.diff(&after).expect("states differ");
        assert!(diff.contains("body"), "{diff}");
    }

    #[test]
    fn diff_reports_a_reordering_rather_than_calling_it_equal() {
        let mut before = Observation::default();
        before.add("body", Instance::new(1, "a"));
        before.add("body", Instance::new(2, "b"));

        let mut after = Observation::default();
        after.add("body", Instance::new(2, "b"));
        after.add("body", Instance::new(1, "a"));

        assert!(before.diff(&after).unwrap().contains("reordered"));
    }

    #[test]
    fn diff_of_identical_states_is_none() {
        let mut a = Observation::default();
        a.add(
            "body",
            Instance::new(1, "Box").with("faces", Value::Int(12)),
        );
        a.set_fact("watertight", Value::Bool(true));
        assert_eq!(a.diff(&a.clone()), None);
    }

    #[test]
    fn reserved_history_facts_resolve_without_being_stored() {
        let mut o = Observation::default();
        o.history.can_undo = true;
        assert_eq!(o.fact("history.can_undo"), Some(Value::Bool(true)));
        assert_eq!(o.fact("history.can_redo"), Some(Value::Bool(false)));
        assert!(o.facts.is_empty());
    }

    #[test]
    fn outcomes_carry_structured_results() {
        let outcome = Outcome::ok("measured").with_data("volume", Value::Float(8.0));
        assert_eq!(outcome.data("volume"), Some(&Value::Float(8.0)));
        assert!(outcome.is_ok());
        // Data on a refusal is silently ignored rather than mis-stored.
        assert_eq!(
            Outcome::refused("no")
                .with_data("volume", Value::Float(1.0))
                .data("volume"),
            None
        );
    }
}
