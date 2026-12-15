//! The conformance harness: a battery of checks derived from the schema.
//!
//! Nothing here knows anything about geometry. Everything it checks is something
//! the ontology declared, which is what makes it applicable unchanged to the
//! geometry engine, a plugin bridge or a remote service.

use crate::action::Action;
use crate::generate::Generator;
use crate::world::{InvariantViolation, Observation, Outcome, World};
use serde::{Deserialize, Serialize};

/// What to check, and how hard.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Campaign {
    pub seed: u64,
    /// How many actions to attempt.
    pub actions: usize,
    /// Re-check every declared invariant after each action.
    pub check_invariants: bool,
    /// Confirm that declared effects on instance counts really happen.
    pub check_effects: bool,
    /// For operations declared reversible, confirm that undo restores the prior
    /// state exactly and redo restores the next.
    pub check_reversibility: bool,
    /// Treat a refusal of an action whose preconditions held as a defect.
    pub check_permitted_actions_are_accepted: bool,
    /// Operations to leave out of the campaign entirely.
    ///
    /// Empty by default, and it should stay that way wherever possible: an
    /// excluded operation is an untested one. It exists for the operations
    /// whose real precondition the type language cannot express, where the
    /// alternative is a campaign that reports a legitimate refusal as a defect
    /// on every run.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub excluding: Vec<String>,
}

impl Default for Campaign {
    fn default() -> Self {
        Self {
            seed: 0,
            actions: 200,
            check_invariants: true,
            check_effects: true,
            check_reversibility: true,
            check_permitted_actions_are_accepted: true,
            excluding: Vec::new(),
        }
    }
}

impl Campaign {
    pub fn with_seed(mut self, seed: u64) -> Self {
        self.seed = seed;
        self
    }

    pub fn with_actions(mut self, actions: usize) -> Self {
        self.actions = actions;
        self
    }

    /// Leave these operations out. See [`Campaign::excluding`].
    pub fn excluding<I, S>(mut self, operations: I) -> Self
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        self.excluding
            .extend(operations.into_iter().map(Into::into));
        self
    }
}

/// What kind of defect was found.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum FailureKind {
    /// The world reported a hard failure.
    Failed { error: String },
    /// The world refused an action whose declared preconditions held.
    ///
    /// A genuine defect either way: the specification is wrong, or the guard is.
    RefusedPermitted { reason: String },
    /// A declared invariant stopped holding.
    InvariantViolated(InvariantViolation),
    /// The instance counts did not change as the operation declared.
    EffectMismatch {
        concept: String,
        declared: i64,
        observed: i64,
    },
    /// Undo did not restore the previous state.
    UndoDidNotRestore { difference: String },
    /// An operation declared reversible offered no undo.
    UndoUnavailable,
    /// Redo did not restore the state undo had reversed.
    RedoDidNotRestore { difference: String },
}

impl FailureKind {
    pub fn describe(&self) -> String {
        match self {
            Self::Failed { error } => format!("the operation failed: {error}"),
            Self::RefusedPermitted { reason } => format!(
                "the operation was refused although its declared preconditions held: {reason}"
            ),
            Self::InvariantViolated(v) => v.to_string(),
            Self::EffectMismatch {
                concept,
                declared,
                observed,
            } => format!(
                "the operation declares a change of {declared:+} to `{concept}` but {observed:+} was observed"
            ),
            Self::UndoDidNotRestore { difference } => {
                format!("undo did not restore the previous state: {difference}")
            }
            Self::UndoUnavailable => {
                "the operation is declared reversible but no undo was available".into()
            }
            Self::RedoDidNotRestore { difference } => {
                format!("redo did not restore the undone state: {difference}")
            }
        }
    }
}

/// One defect, with everything needed to reproduce it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Failure {
    pub kind: FailureKind,
    /// The action that exposed it.
    pub action: Action,
    /// Its position in the run.
    pub step: usize,
    /// The whole sequence up to and including it, so the state can be rebuilt.
    pub history: Vec<Action>,
}

impl Failure {
    pub fn describe(&self) -> String {
        format!(
            "at step {}, `{}`: {}",
            self.step,
            self.action,
            self.kind.describe()
        )
    }
}

/// What a campaign found.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Report {
    pub attempted: usize,
    pub performed: usize,
    /// Actions legitimately declined — not defects, but worth counting: a run
    /// that refuses almost everything is exercising very little.
    pub refused: usize,
    pub failures: Vec<Failure>,
}

impl Report {
    pub fn passed(&self) -> bool {
        self.failures.is_empty()
    }

    /// The fraction of attempted actions that actually ran.
    ///
    /// Worth looking at even on a passing run: a campaign with a low rate is
    /// mostly testing the refusal path, which usually means the preconditions
    /// or the seed state need work rather than the engine.
    pub fn coverage(&self) -> f64 {
        if self.attempted == 0 {
            0.0
        } else {
            self.performed as f64 / self.attempted as f64
        }
    }

    pub fn summary(&self) -> String {
        if self.passed() {
            format!(
                "{} of {} actions ran ({:.0}% coverage); no defects",
                self.performed,
                self.attempted,
                self.coverage() * 100.0
            )
        } else {
            let mut out = format!(
                "{} defect(s) in {} actions:\n",
                self.failures.len(),
                self.attempted
            );
            for failure in &self.failures {
                out.push_str(&format!("  {}\n", failure.describe()));
            }
            out
        }
    }
}

/// Run a campaign against a world.
///
/// The world is driven from whatever state it is already in, so a caller can
/// seed it first — which is usually necessary, since an empty world offers only
/// the operations that create something.
pub fn run(world: &mut dyn World, campaign: Campaign) -> Report {
    let ontology = world.ontology().clone();
    let mut generator =
        Generator::new(&ontology, campaign.seed).without(campaign.excluding.clone());
    let mut report = Report::default();
    let mut history: Vec<Action> = Vec::new();

    for step in 0..campaign.actions {
        let before = world.observe();
        let Some(action) = generator.action(&before) else {
            // Nothing is currently possible. Not a defect — a world can reach a
            // state where every operation's preconditions fail — but there is
            // nothing further to learn from this seed.
            break;
        };

        report.attempted += 1;
        history.push(action.clone());

        let fail = |kind: FailureKind, report: &mut Report| {
            report.failures.push(Failure {
                kind,
                action: action.clone(),
                step,
                history: history.clone(),
            });
        };

        let outcome = world.perform(&action);
        match &outcome {
            Outcome::Failed { error } => {
                fail(
                    FailureKind::Failed {
                        error: error.clone(),
                    },
                    &mut report,
                );
                continue;
            }
            Outcome::Refused { reason } => {
                report.refused += 1;
                if campaign.check_permitted_actions_are_accepted {
                    fail(
                        FailureKind::RefusedPermitted {
                            reason: reason.clone(),
                        },
                        &mut report,
                    );
                }
                continue;
            }
            Outcome::Ok { .. } => report.performed += 1,
        }

        let after = world.observe();

        if campaign.check_invariants {
            for violation in world.check_all_invariants() {
                fail(FailureKind::InvariantViolated(violation), &mut report);
            }
        }

        if campaign.check_effects {
            let def = ontology.operation_named(&action.operation);
            for effect in def.map(|d| d.effects.as_slice()).unwrap_or(&[]) {
                let observed =
                    after.count(&effect.concept) as i64 - before.count(&effect.concept) as i64;
                if observed != effect.delta {
                    fail(
                        FailureKind::EffectMismatch {
                            concept: effect.concept.clone(),
                            declared: effect.delta,
                            observed,
                        },
                        &mut report,
                    );
                }
            }
        }

        if campaign.check_reversibility
            && ontology
                .operation_named(&action.operation)
                .is_some_and(|d| d.reversible)
        {
            check_reversibility(world, &before, &after, &mut |kind| fail(kind, &mut report));
        }
    }

    report
}

/// Undo, compare, redo, compare.
fn check_reversibility(
    world: &mut dyn World,
    before: &Observation,
    after: &Observation,
    fail: &mut impl FnMut(FailureKind),
) {
    if !world.undo() {
        fail(FailureKind::UndoUnavailable);
        return;
    }

    let undone = world.observe();
    if let Some(difference) = before.diff(&undone) {
        fail(FailureKind::UndoDidNotRestore { difference });
        // Do not attempt redo from a state that is already wrong; the second
        // failure would be a consequence of the first and would only obscure it.
        return;
    }

    if world.redo() {
        let redone = world.observe();
        if let Some(difference) = after.diff(&redone) {
            fail(FailureKind::RedoDidNotRestore { difference });
        }
    }
}

/// Replay a sequence of actions against a world.
///
/// Used to reproduce a reported failure, and by [`shrink`] to test a candidate.
pub fn replay(world: &mut dyn World, actions: &[Action]) -> Vec<Outcome> {
    actions.iter().map(|a| world.perform(a)).collect()
}

/// Find a shorter sequence that still fails.
///
/// ## Why this matters more than it sounds
///
/// A campaign failure arrives as a 200-action history, and the defect usually
/// depends on two of them. Reading the other 198 is the expensive part of
/// debugging. Delta-debugging that sequence down to its essential core is
/// routinely the difference between a report someone acts on and one they file.
///
/// `rebuild` must produce a world in the same starting state each time, which is
/// what makes the comparison meaningful.
pub fn shrink<F, W>(
    history: &[Action],
    mut rebuild: F,
    still_fails: &dyn Fn(&[Outcome]) -> bool,
) -> Vec<Action>
where
    F: FnMut() -> W,
    W: World,
{
    let mut best = history.to_vec();
    let mut changed = true;

    while changed && best.len() > 1 {
        changed = false;
        // Try removing one action at a time, from the front, keeping any removal
        // that preserves the failure.
        for index in 0..best.len() {
            let mut candidate = best.clone();
            candidate.remove(index);
            if candidate.is_empty() {
                continue;
            }
            let mut world = rebuild();
            let outcomes = replay(&mut world, &candidate);
            if still_fails(&outcomes) {
                best = candidate;
                changed = true;
                break;
            }
        }
    }
    best
}

/// Assert that a world conforms to its own ontology.
///
/// The one call a test needs. Panics with a readable report on any defect.
pub fn assert_conformant(world: &mut dyn World, campaign: Campaign) {
    // A schema that does not describe itself consistently makes every
    // conclusion below meaningless, so it is checked first.
    if let Err(problems) = world.ontology().validate() {
        panic!(
            "the ontology is not internally consistent:\n  {}",
            problems.join("\n  ")
        );
    }

    let report = run(world, campaign);
    assert!(report.passed(), "{}", report.summary());
}

/// Assert that a world refuses an action, and says why.
///
/// A refusal must be a [`Outcome::Refused`] with a non-empty reason, not a
/// failure and not a silent success. Testing this explicitly is how the refusal
/// path stays as well specified as the success path.
pub fn assert_refuses(world: &mut dyn World, action: &Action) -> String {
    match world.execute(action) {
        Outcome::Refused { reason } => {
            assert!(
                !reason.trim().is_empty(),
                "`{action}` was refused without a reason, which an agent cannot act on"
            );
            reason
        }
        Outcome::Ok { message, .. } => {
            panic!("expected `{action}` to be refused, but it succeeded: {message}")
        }
        Outcome::Failed { error } => {
            panic!("expected `{action}` to be refused, but it failed outright: {error}")
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::{Concept, Effect, Ontology, OperationDef, ParamDef, Predicate};
    use crate::value::{Range, Value, ValueType};
    use crate::world::Instance;

    /// A minimal world: a bag of numbered boxes, with undo.
    struct Boxes {
        ontology: Ontology,
        items: Vec<u64>,
        next: u64,
        undo_stack: Vec<Vec<u64>>,
        redo_stack: Vec<Vec<u64>>,
        /// Test switches for injecting each kind of defect.
        break_effect: bool,
        break_invariant: bool,
        break_undo: bool,
        refuse_everything: bool,
    }

    impl Boxes {
        fn new() -> Self {
            let ontology = Ontology::new("boxes", "1.0", "a bag of boxes")
                .concept(Concept::new("box", "a numbered box"))
                .operation(
                    OperationDef::new("add", "add a box")
                        .param(ParamDef::new(
                            "size",
                            ValueType::Float(Range::POSITIVE),
                            "how big",
                        ))
                        .effect(Effect::creates("box", 1))
                        .mutating(true),
                )
                .operation(
                    OperationDef::new("remove", "remove a box")
                        .param(ParamDef::new("box", ValueType::id("box"), "which one"))
                        .requires(Predicate::at_least("box", 1.0))
                        .effect(Effect::destroys("box", 1))
                        .mutating(true),
                )
                .operation(OperationDef::new("count", "how many boxes there are"))
                .invariant(crate::schema::InvariantDef::new(
                    "ids_unique",
                    "no two boxes share an id",
                ));

            Self {
                ontology,
                items: Vec::new(),
                next: 1,
                undo_stack: Vec::new(),
                redo_stack: Vec::new(),
                break_effect: false,
                break_invariant: false,
                break_undo: false,
                refuse_everything: false,
            }
        }

        fn checkpoint(&mut self) {
            self.undo_stack.push(self.items.clone());
            self.redo_stack.clear();
        }
    }

    impl World for Boxes {
        fn ontology(&self) -> &Ontology {
            &self.ontology
        }

        fn observe(&self) -> Observation {
            let mut o = Observation::default();
            for id in &self.items {
                o.add("box", Instance::new(*id, format!("box{id}")));
            }
            o.history.can_undo = !self.undo_stack.is_empty();
            o.history.can_redo = !self.redo_stack.is_empty();
            o
        }

        fn perform(&mut self, action: &Action) -> Outcome {
            if self.refuse_everything {
                return Outcome::refused("this world is refusing everything, for the test");
            }
            match action.operation.as_str() {
                "add" => {
                    self.checkpoint();
                    let id = self.next;
                    self.next += 1;
                    self.items.push(id);
                    if self.break_effect {
                        // Declared to create one; creates two.
                        self.items.push(self.next);
                        self.next += 1;
                    }
                    if self.break_invariant {
                        self.items.push(id);
                    }
                    Outcome::produced("added", vec![id])
                }
                "remove" => {
                    let Some(Value::Int(id)) = action.get("box") else {
                        return Outcome::refused("no box given");
                    };
                    let id = *id as u64;
                    if !self.items.contains(&id) {
                        return Outcome::refused(format!("there is no box {id}"));
                    }
                    self.checkpoint();
                    self.items.retain(|b| *b != id);
                    Outcome::ok("removed")
                }
                "count" => Outcome::ok(format!("{} box(es)", self.items.len()))
                    .with_data("count", Value::Int(self.items.len() as i64)),
                other => Outcome::failed(format!("unimplemented operation `{other}`")),
            }
        }

        fn check_invariant(&self, id: &str) -> Result<(), String> {
            match id {
                "ids_unique" => {
                    let mut seen = self.items.clone();
                    seen.sort_unstable();
                    let before = seen.len();
                    seen.dedup();
                    if seen.len() == before {
                        Ok(())
                    } else {
                        Err(format!("{} duplicate id(s)", before - seen.len()))
                    }
                }
                other => Err(format!("no such invariant `{other}`")),
            }
        }

        fn undo(&mut self) -> bool {
            if self.break_undo {
                return false;
            }
            match self.undo_stack.pop() {
                Some(previous) => {
                    self.redo_stack
                        .push(std::mem::replace(&mut self.items, previous));
                    true
                }
                None => false,
            }
        }

        fn redo(&mut self) -> bool {
            match self.redo_stack.pop() {
                Some(next) => {
                    self.undo_stack
                        .push(std::mem::replace(&mut self.items, next));
                    true
                }
                None => false,
            }
        }
    }

    #[test]
    fn a_correct_world_conforms() {
        let mut world = Boxes::new();
        assert_conformant(&mut world, Campaign::default().with_actions(120));
    }

    #[test]
    fn a_campaign_reports_useful_coverage() {
        let mut world = Boxes::new();
        let report = run(&mut world, Campaign::default().with_actions(100));
        assert!(report.passed(), "{}", report.summary());
        assert!(report.performed > 50, "{}", report.summary());
        assert!(report.coverage() > 0.9, "{}", report.summary());
    }

    #[test]
    fn a_wrong_effect_declaration_is_caught() {
        let mut world = Boxes::new();
        world.break_effect = true;

        let report = run(&mut world, Campaign::default().with_actions(10));
        assert!(!report.passed());
        assert!(
            report
                .failures
                .iter()
                .any(|f| matches!(f.kind, FailureKind::EffectMismatch { .. })),
            "{}",
            report.summary()
        );
        assert!(report.summary().contains("declares a change of +1"));
    }

    #[test]
    fn a_broken_invariant_is_caught_after_the_action_that_broke_it() {
        let mut world = Boxes::new();
        world.break_invariant = true;

        let report = run(&mut world, Campaign::default().with_actions(5));
        let failure = report
            .failures
            .iter()
            .find(|f| matches!(f.kind, FailureKind::InvariantViolated(_)))
            .expect("the duplicate id must be caught");
        assert!(
            failure.describe().contains("ids_unique"),
            "{}",
            failure.describe()
        );
    }

    #[test]
    fn a_missing_undo_on_a_reversible_operation_is_caught() {
        let mut world = Boxes::new();
        world.break_undo = true;

        let report = run(&mut world, Campaign::default().with_actions(5));
        assert!(
            report
                .failures
                .iter()
                .any(|f| f.kind == FailureKind::UndoUnavailable),
            "{}",
            report.summary()
        );
    }

    #[test]
    fn refusing_a_permitted_action_is_treated_as_a_defect() {
        // The check that keeps the specification and the guards honest with each
        // other.
        let mut world = Boxes::new();
        world.refuse_everything = true;

        let report = run(&mut world, Campaign::default().with_actions(3));
        assert!(
            report
                .failures
                .iter()
                .any(|f| matches!(f.kind, FailureKind::RefusedPermitted { .. })),
            "{}",
            report.summary()
        );

        // And is switchable off, for a world with preconditions it cannot fully
        // express.
        let mut lenient = Boxes::new();
        lenient.refuse_everything = true;
        let tolerant = run(
            &mut lenient,
            Campaign {
                check_permitted_actions_are_accepted: false,
                actions: 3,
                ..Default::default()
            },
        );
        assert!(tolerant.passed());
        assert_eq!(tolerant.refused, 3);
    }

    #[test]
    fn a_failing_sequence_shrinks_to_its_essential_core() {
        // Build a long history and shrink it against a condition that only one
        // action can satisfy.
        let mut world = Boxes::new();
        let mut history = Vec::new();
        for _ in 0..12 {
            history.push(Action::new("add").with("size", Value::Float(1.0)));
        }
        history.push(Action::new("count"));
        let _ = replay(&mut world, &history);

        // "Fails" when any outcome carries a count of at least one.
        let condition = |outcomes: &[Outcome]| {
            outcomes.iter().any(|o| {
                o.data("count")
                    .and_then(Value::as_int)
                    .is_some_and(|c| c >= 1)
            })
        };

        let shrunk = shrink(&history, Boxes::new, &condition);
        assert!(
            shrunk.len() < history.len(),
            "{} actions remain",
            shrunk.len()
        );
        // One `add` and the `count` are all that is needed.
        assert_eq!(shrunk.len(), 2, "{shrunk:?}");
    }

    #[test]
    fn refusals_must_carry_a_reason() {
        let mut world = Boxes::new();
        let reason = assert_refuses(
            &mut world,
            &Action::new("remove").with("box", Value::id(99)),
        );
        assert!(reason.contains("box"), "{reason}");
    }

    #[test]
    fn execute_reports_unmet_preconditions_before_reaching_the_world() {
        let mut world = Boxes::new();
        // `remove` requires at least one box; none exists.
        let reason = assert_refuses(&mut world, &Action::new("remove").with("box", Value::id(1)));
        assert!(reason.contains("count(box) >= 1"), "{reason}");
    }

    #[test]
    fn an_invalid_action_is_refused_by_execute_with_a_correctable_message() {
        let mut world = Boxes::new();
        let reason = assert_refuses(&mut world, &Action::new("add"));
        assert!(reason.contains("size"), "{reason}");
        assert!(reason.contains("how big"), "{reason}");
    }

    #[test]
    fn conformance_fails_loudly_when_the_ontology_itself_is_inconsistent() {
        let mut world = Boxes::new();
        world.ontology.operations[0].effects[0].concept = "crate".into();

        let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            assert_conformant(&mut world, Campaign::default().with_actions(1));
        }));
        assert!(outcome.is_err(), "an inconsistent schema must not pass");
    }
}
