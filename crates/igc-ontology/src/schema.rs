//! What exists, what can be done to it, and what must always be true.

use crate::value::{Range, Value, ValueType};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// A kind of thing the system contains.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Concept {
    pub id: String,
    /// What it is, in one sentence an agent can act on.
    pub description: String,
    pub properties: Vec<PropertyDef>,
}

impl Concept {
    pub fn new(id: impl Into<String>, description: impl Into<String>) -> Self {
        Self {
            id: id.into(),
            description: description.into(),
            properties: Vec::new(),
        }
    }

    pub fn with(
        mut self,
        name: impl Into<String>,
        ty: ValueType,
        description: impl Into<String>,
    ) -> Self {
        self.properties.push(PropertyDef {
            name: name.into(),
            ty,
            description: description.into(),
        });
        self
    }
}

/// An observable property of a concept.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PropertyDef {
    pub name: String,
    #[serde(rename = "type")]
    pub ty: ValueType,
    pub description: String,
}

/// One argument of an operation.
///
/// ## Why "optional" and "has a default" are separate
///
/// They are usually the same thing, and for a while this type treated them as
/// one. But some parameters are genuinely optional *with no default*, and
/// conflating the two forces a fake value to be invented — which then has to
/// satisfy the parameter's own type, and lies to every agent that reads the
/// schema.
///
/// The case that forced the distinction: `assume_frame` on an import. Omitting
/// it means "let the file declare its own units". Any default would be a
/// convention silently imposed on files that already state one.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParamDef {
    pub name: String,
    #[serde(rename = "type")]
    pub ty: ValueType,
    pub description: String,
    /// Whether the caller must supply it.
    #[serde(default = "yes")]
    pub required: bool,
    /// The value an omitted argument takes, if there is one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub default: Option<Value>,
    /// A narrower range for a *generator* to draw from.
    ///
    /// ## Why legal and cheap are different facts
    ///
    /// [`ParamDef::ty`] says what a caller may pass, and it is the only thing
    /// projected into a tool schema — an agent must be told the real bound.
    /// But the conformance generator draws from that same range, and for some
    /// operations the legal maximum is enormous on purpose: a distance field
    /// may be sampled at 256 cells per axis, which is 16.7 million values and
    /// minutes of work. A generator that routinely picks it turns a conformance
    /// campaign into something nobody runs, and an operation nobody covers is
    /// an operation with no coverage at all.
    ///
    /// Recording the two facts separately is better than either compromise.
    /// Shrinking the declared bound would lie to agents about what is allowed;
    /// teaching the generator about cost per operation would put geometry
    /// knowledge in a crate whose whole value is not having any.
    ///
    /// [`Ontology::validate`] checks that the hint lies inside the declared
    /// range, so a hint can narrow what is generated and can never widen it
    /// into producing an illegal action.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sampled_within: Option<Range>,
}

fn yes() -> bool {
    true
}

/// Whether `inner` permits nothing that `outer` forbids.
///
/// An absent bound is unbounded, so an inner range missing a bound that the
/// outer range declares is *wider*, not narrower.
fn range_within(inner: &Range, outer: &Range) -> bool {
    let low = match (inner.min, outer.min) {
        (Some(i), Some(o)) => i >= o,
        (None, Some(_)) => false,
        _ => true,
    };
    let high = match (inner.max, outer.max) {
        (Some(i), Some(o)) => i <= o,
        (None, Some(_)) => false,
        _ => true,
    };
    low && high
}

impl ParamDef {
    pub fn new(name: impl Into<String>, ty: ValueType, description: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ty,
            description: description.into(),
            required: true,
            default: None,
            sampled_within: None,
        }
    }

    /// Narrow the range a conformance generator draws this parameter from.
    ///
    /// Does not change what callers may pass, and does not appear in the tool
    /// schema. See [`ParamDef::sampled_within`] for why the two are separate.
    pub fn sampling_range(mut self, range: Range) -> Self {
        self.sampled_within = Some(range);
        self
    }

    /// The type a generator should draw from: the declared one, narrowed by the
    /// sampling hint when there is one.
    pub fn sampling_type(&self) -> ValueType {
        match (&self.ty, self.sampled_within) {
            (ValueType::Int(_), Some(hint)) => ValueType::Int(hint),
            (ValueType::Float(_), Some(hint)) => ValueType::Float(hint),
            // A hint on any other type is meaningless rather than wrong;
            // `validate` reports it.
            _ => self.ty.clone(),
        }
    }

    /// Optional, taking `default` when omitted.
    pub fn optional(mut self, default: Value) -> Self {
        self.required = false;
        self.default = Some(default);
        self
    }

    /// Optional, with no value when omitted.
    ///
    /// The operation must handle its absence as a distinct case; see the type
    /// documentation for when that is the right shape.
    pub fn optional_absent(mut self) -> Self {
        self.required = false;
        self.default = None;
        self
    }

    pub fn is_required(&self) -> bool {
        self.required
    }
}

/// A comparison an operation's precondition can make.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Cmp {
    Eq,
    Ne,
    Lt,
    Le,
    Gt,
    Ge,
}

impl Cmp {
    pub fn holds(self, a: f64, b: f64) -> bool {
        match self {
            Self::Eq => a == b,
            Self::Ne => a != b,
            Self::Lt => a < b,
            Self::Le => a <= b,
            Self::Gt => a > b,
            Self::Ge => a >= b,
        }
    }

    pub fn symbol(self) -> &'static str {
        match self {
            Self::Eq => "==",
            Self::Ne => "!=",
            Self::Lt => "<",
            Self::Le => "<=",
            Self::Gt => ">",
            Self::Ge => ">=",
        }
    }
}

/// A term a predicate compares.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "term", rename_all = "snake_case")]
pub enum Term {
    /// How many instances of a concept currently exist.
    Count { concept: String },
    /// A named fact the world reports.
    Fact { name: String },
    /// A literal.
    Const { value: f64 },
}

impl Term {
    pub fn count(concept: impl Into<String>) -> Self {
        Self::Count {
            concept: concept.into(),
        }
    }

    pub fn fact(name: impl Into<String>) -> Self {
        Self::Fact { name: name.into() }
    }

    pub fn constant(value: f64) -> Self {
        Self::Const { value }
    }

    pub fn describe(&self) -> String {
        match self {
            Self::Count { concept } => format!("count({concept})"),
            Self::Fact { name } => name.clone(),
            Self::Const { value } => value.to_string(),
        }
    }
}

/// A condition that must hold before an operation may run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Predicate {
    pub left: Term,
    pub cmp: Cmp,
    pub right: Term,
}

impl Predicate {
    pub fn new(left: Term, cmp: Cmp, right: Term) -> Self {
        Self { left, cmp, right }
    }

    /// "at least `n` instances of `concept` exist".
    pub fn at_least(concept: impl Into<String>, n: f64) -> Self {
        Self::new(Term::count(concept), Cmp::Ge, Term::constant(n))
    }

    pub fn describe(&self) -> String {
        format!(
            "{} {} {}",
            self.left.describe(),
            self.cmp.symbol(),
            self.right.describe()
        )
    }
}

/// How an operation changes the population of a concept.
///
/// ## Why effects are declared rather than just documented
///
/// Because a declared effect is checkable. The harness can observe before and
/// after and confirm that an operation that says it destroys two bodies and
/// creates one really did — which catches the whole class of bug where an
/// operation succeeds, reports success, and silently leaves the inputs behind.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Effect {
    pub concept: String,
    /// Net change in the number of instances. Negative destroys.
    pub delta: i64,
}

impl Effect {
    pub fn creates(concept: impl Into<String>, n: i64) -> Self {
        Self {
            concept: concept.into(),
            delta: n,
        }
    }

    pub fn destroys(concept: impl Into<String>, n: i64) -> Self {
        Self {
            concept: concept.into(),
            delta: -n,
        }
    }
}

/// Something an agent can do.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OperationDef {
    pub id: String,
    /// What it does, in one sentence.
    pub description: String,
    pub params: Vec<ParamDef>,
    /// What must be true beforehand.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub requires: Vec<Predicate>,
    /// How the population changes.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub effects: Vec<Effect>,
    /// Whether the operation changes state at all.
    ///
    /// A read-only operation is safe for an agent to try freely; a mutating one
    /// is not. Declaring it is what lets a client decide without a hard-coded
    /// list of operation names.
    #[serde(default)]
    pub mutates: bool,
    /// Whether undo restores the previous state exactly.
    #[serde(default)]
    pub reversible: bool,
    /// What the operation returns, described for the caller.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub returns: Option<String>,
}

impl OperationDef {
    pub fn new(id: impl Into<String>, description: impl Into<String>) -> Self {
        Self {
            id: id.into(),
            description: description.into(),
            params: Vec::new(),
            requires: Vec::new(),
            effects: Vec::new(),
            mutates: false,
            reversible: false,
            returns: None,
        }
    }

    pub fn param(mut self, param: ParamDef) -> Self {
        self.params.push(param);
        self
    }

    pub fn requires(mut self, predicate: Predicate) -> Self {
        self.requires.push(predicate);
        self
    }

    pub fn effect(mut self, effect: Effect) -> Self {
        self.effects.push(effect);
        self
    }

    /// Mark the operation as changing state, and whether that change can be
    /// undone.
    pub fn mutating(mut self, reversible: bool) -> Self {
        self.mutates = true;
        self.reversible = reversible;
        self
    }

    pub fn returns(mut self, description: impl Into<String>) -> Self {
        self.returns = Some(description.into());
        self
    }

    pub fn param_named(&self, name: &str) -> Option<&ParamDef> {
        self.params.iter().find(|p| p.name == name)
    }

    /// A one-line signature, for listings.
    pub fn signature(&self) -> String {
        let args: Vec<String> = self
            .params
            .iter()
            .map(|p| {
                if p.is_required() {
                    format!("{}: {}", p.name, p.ty.name())
                } else {
                    format!("[{}: {}]", p.name, p.ty.name())
                }
            })
            .collect();
        format!("{}({})", self.id, args.join(", "))
    }
}

/// Something that must be true of the system at all times.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InvariantDef {
    pub id: String,
    pub description: String,
}

impl InvariantDef {
    pub fn new(id: impl Into<String>, description: impl Into<String>) -> Self {
        Self {
            id: id.into(),
            description: description.into(),
        }
    }
}

/// A named quantity the world reports about itself.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FactDef {
    pub name: String,
    #[serde(rename = "type")]
    pub ty: ValueType,
    pub description: String,
}

/// The whole machine-readable description of a subsystem.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Ontology {
    pub name: String,
    pub version: String,
    /// What this subsystem is for, for an agent deciding whether to use it.
    pub summary: String,
    pub concepts: Vec<Concept>,
    pub facts: Vec<FactDef>,
    pub operations: Vec<OperationDef>,
    pub invariants: Vec<InvariantDef>,
    /// Free-form notes an agent should read before acting — conventions,
    /// gotchas, units.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub notes: BTreeMap<String, String>,
}

impl Ontology {
    pub fn new(
        name: impl Into<String>,
        version: impl Into<String>,
        summary: impl Into<String>,
    ) -> Self {
        Self {
            name: name.into(),
            version: version.into(),
            summary: summary.into(),
            ..Default::default()
        }
    }

    pub fn concept(mut self, concept: Concept) -> Self {
        self.concepts.push(concept);
        self
    }

    pub fn operation(mut self, operation: OperationDef) -> Self {
        self.operations.push(operation);
        self
    }

    pub fn invariant(mut self, invariant: InvariantDef) -> Self {
        self.invariants.push(invariant);
        self
    }

    pub fn fact(
        mut self,
        name: impl Into<String>,
        ty: ValueType,
        description: impl Into<String>,
    ) -> Self {
        self.facts.push(FactDef {
            name: name.into(),
            ty,
            description: description.into(),
        });
        self
    }

    pub fn note(mut self, key: impl Into<String>, value: impl Into<String>) -> Self {
        self.notes.insert(key.into(), value.into());
        self
    }

    pub fn operation_named(&self, id: &str) -> Option<&OperationDef> {
        self.operations.iter().find(|o| o.id == id)
    }

    pub fn concept_named(&self, id: &str) -> Option<&Concept> {
        self.concepts.iter().find(|c| c.id == id)
    }

    /// Operations that do not change state.
    pub fn read_only(&self) -> impl Iterator<Item = &OperationDef> {
        self.operations.iter().filter(|o| !o.mutates)
    }

    /// Check the ontology against itself.
    ///
    /// ## Why a schema needs its own validation
    ///
    /// Because the ontology is what everything else trusts. A typo in a concept
    /// name inside an `Id` parameter produces a generator that can never
    /// satisfy that parameter, so the operation is silently never exercised and
    /// the test suite quietly stops covering it. That failure is invisible
    /// unless something checks the schema's internal references.
    pub fn validate(&self) -> Result<(), Vec<String>> {
        let mut problems = Vec::new();
        let concepts: Vec<&str> = self.concepts.iter().map(|c| c.id.as_str()).collect();
        let facts: Vec<&str> = self.facts.iter().map(|f| f.name.as_str()).collect();

        let check_type = |ty: &ValueType, context: &str, problems: &mut Vec<String>| {
            let mut cursor = ty;
            loop {
                match cursor {
                    ValueType::Id { concept } => {
                        if !concepts.contains(&concept.as_str()) {
                            problems.push(format!(
                                "{context} refers to concept `{concept}`, which is not declared"
                            ));
                        }
                        break;
                    }
                    ValueType::List { item, .. } => cursor = item,
                    _ => break,
                }
            }
        };

        for (i, concept) in self.concepts.iter().enumerate() {
            if concepts.iter().filter(|c| **c == concept.id).count() > 1 {
                problems.push(format!(
                    "concept `{}` is declared more than once",
                    concept.id
                ));
            }
            for property in &concept.properties {
                check_type(
                    &property.ty,
                    &format!("property `{}.{}`", concept.id, property.name),
                    &mut problems,
                );
            }
            let _ = i;
        }

        for operation in &self.operations {
            if self
                .operations
                .iter()
                .filter(|o| o.id == operation.id)
                .count()
                > 1
            {
                problems.push(format!(
                    "operation `{}` is declared more than once",
                    operation.id
                ));
            }
            if operation.description.is_empty() {
                problems.push(format!("operation `{}` has no description", operation.id));
            }
            for param in &operation.params {
                check_type(
                    &param.ty,
                    &format!("parameter `{}.{}`", operation.id, param.name),
                    &mut problems,
                );
                if let Some(default) = &param.default
                    && let Err(e) = param.ty.check(default)
                {
                    problems.push(format!(
                        "default for `{}.{}` is not of its own type: {e}",
                        operation.id, param.name
                    ));
                }
                if let Some(hint) = param.sampled_within {
                    let declared = match &param.ty {
                        ValueType::Int(range) | ValueType::Float(range) => Some(*range),
                        _ => None,
                    };
                    match declared {
                        None => problems.push(format!(
                            "`{}.{}` carries a sampling range but is not numeric",
                            operation.id, param.name
                        )),
                        // The check that makes the hint safe: narrowing is
                        // allowed, widening would let the generator produce an
                        // action the schema forbids and then report the
                        // resulting refusal as a defect.
                        Some(declared) if !range_within(&hint, &declared) => {
                            problems.push(format!(
                                "sampling range for `{}.{}` ({}) is not inside its declared range ({})",
                                operation.id,
                                param.name,
                                hint.describe(),
                                declared.describe()
                            ))
                        }
                        Some(_) => {}
                    }
                }
            }
            for effect in &operation.effects {
                if !concepts.contains(&effect.concept.as_str()) {
                    problems.push(format!(
                        "operation `{}` claims an effect on `{}`, which is not a declared concept",
                        operation.id, effect.concept
                    ));
                }
                if !operation.mutates && effect.delta != 0 {
                    problems.push(format!(
                        "operation `{}` is marked read-only but declares an effect on `{}`",
                        operation.id, effect.concept
                    ));
                }
            }
            for predicate in &operation.requires {
                for term in [&predicate.left, &predicate.right] {
                    match term {
                        Term::Count { concept } if !concepts.contains(&concept.as_str()) => {
                            problems.push(format!(
                                "operation `{}` requires a count of `{concept}`, which is not declared",
                                operation.id
                            ));
                        }
                        Term::Fact { name }
                            if !facts.contains(&name.as_str()) && !name.starts_with("history.") =>
                        {
                            problems.push(format!(
                                "operation `{}` requires fact `{name}`, which is not declared",
                                operation.id
                            ));
                        }
                        _ => {}
                    }
                }
            }
            if operation.reversible && !operation.mutates {
                problems.push(format!(
                    "operation `{}` is marked reversible but does not mutate",
                    operation.id
                ));
            }
        }

        if problems.is_empty() {
            Ok(())
        } else {
            Err(problems)
        }
    }

    /// A compact human-readable listing.
    pub fn listing(&self) -> String {
        let mut out = format!("{} {}\n{}\n\n", self.name, self.version, self.summary);
        out.push_str("CONCEPTS\n");
        for concept in &self.concepts {
            out.push_str(&format!("  {} — {}\n", concept.id, concept.description));
        }
        out.push_str("\nOPERATIONS\n");
        for operation in &self.operations {
            let mark = if operation.mutates { "*" } else { " " };
            out.push_str(&format!(
                "  {mark}{}\n      {}\n",
                operation.signature(),
                operation.description
            ));
        }
        if !self.invariants.is_empty() {
            out.push_str("\nINVARIANTS\n");
            for invariant in &self.invariants {
                out.push_str(&format!("  {} — {}\n", invariant.id, invariant.description));
            }
        }
        out.push_str("\n(* marks operations that change state)\n");
        out
    }
}

/// The length of a list, as a range — the common case for a list parameter.
pub fn list_len(min: usize, max: usize) -> Range {
    Range::closed(min as f64, max as f64)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Ontology {
        Ontology::new("test", "1.0", "a test ontology")
            .concept(Concept::new("mesh", "a polygonal surface").with(
                "faces",
                ValueType::Int(Range::NON_NEGATIVE),
                "how many faces it has",
            ))
            .fact(
                "document.unit",
                ValueType::Text,
                "the document's length unit",
            )
            .operation(
                OperationDef::new("weld", "merge coincident vertices")
                    .param(ParamDef::new(
                        "mesh",
                        ValueType::id("mesh"),
                        "which mesh to weld",
                    ))
                    .param(
                        ParamDef::new(
                            "tolerance",
                            ValueType::Float(Range::POSITIVE),
                            "how close counts as coincident",
                        )
                        .optional(Value::Float(1e-6)),
                    )
                    .requires(Predicate::at_least("mesh", 1.0))
                    .mutating(true)
                    .returns("how many vertices were merged"),
            )
            .invariant(InvariantDef::new(
                "indices_in_range",
                "every face index refers to an existing vertex",
            ))
    }

    #[test]
    fn a_well_formed_ontology_validates() {
        sample().validate().unwrap();
    }

    #[test]
    fn a_parameter_naming_an_undeclared_concept_is_caught() {
        // The failure this check exists for: the generator can never satisfy
        // such a parameter, so the operation is silently never tested.
        let mut ontology = sample();
        ontology.operations[0].params[0].ty = ValueType::id("mesch");

        let problems = ontology.validate().unwrap_err();
        assert!(problems.iter().any(|p| p.contains("mesch")), "{problems:?}");
    }

    #[test]
    fn an_effect_on_an_undeclared_concept_is_caught() {
        let mut ontology = sample();
        ontology.operations[0]
            .effects
            .push(Effect::creates("widget", 1));
        assert!(
            ontology
                .validate()
                .unwrap_err()
                .iter()
                .any(|p| p.contains("widget"))
        );
    }

    #[test]
    fn a_read_only_operation_that_claims_an_effect_is_caught() {
        let mut ontology = sample();
        ontology.operations[0].mutates = false;
        ontology.operations[0]
            .effects
            .push(Effect::creates("mesh", 1));

        let problems = ontology.validate().unwrap_err();
        assert!(
            problems.iter().any(|p| p.contains("read-only")),
            "{problems:?}"
        );
    }

    #[test]
    fn a_default_that_does_not_match_its_own_type_is_caught() {
        let mut ontology = sample();
        ontology.operations[0].params[1].default = Some(Value::Float(-1.0));

        let problems = ontology.validate().unwrap_err();
        assert!(
            problems.iter().any(|p| p.contains("not of its own type")),
            "{problems:?}"
        );
    }

    #[test]
    fn a_precondition_on_an_undeclared_fact_is_caught() {
        let mut ontology = sample();
        ontology.operations[0].requires.push(Predicate::new(
            Term::fact("document.colour"),
            Cmp::Eq,
            Term::constant(1.0),
        ));
        assert!(
            ontology
                .validate()
                .unwrap_err()
                .iter()
                .any(|p| p.contains("document.colour"))
        );
    }

    #[test]
    fn the_reserved_history_facts_need_no_declaration() {
        let mut ontology = sample();
        ontology.operations[0].requires.push(Predicate::new(
            Term::fact("history.can_undo"),
            Cmp::Eq,
            Term::constant(1.0),
        ));
        ontology.validate().unwrap();
    }

    #[test]
    fn duplicate_declarations_are_caught() {
        let mut ontology = sample();
        let duplicate = ontology.operations[0].clone();
        ontology.operations.push(duplicate);
        assert!(
            ontology
                .validate()
                .unwrap_err()
                .iter()
                .any(|p| p.contains("more than once"))
        );
    }

    #[test]
    fn signatures_distinguish_required_from_optional_arguments() {
        let signature = sample().operations[0].signature();
        assert_eq!(signature, "weld(mesh: id<mesh>, [tolerance: float])");
    }

    #[test]
    fn the_listing_marks_mutating_operations() {
        let listing = sample().listing();
        assert!(listing.contains("*weld"), "{listing}");
        assert!(listing.contains("indices_in_range"), "{listing}");
    }

    #[test]
    fn an_ontology_round_trips_through_json() {
        let ontology = sample();
        let json = serde_json::to_string(&ontology).unwrap();
        let back: Ontology = serde_json::from_str(&json).unwrap();
        assert_eq!(ontology, back);
    }
}
