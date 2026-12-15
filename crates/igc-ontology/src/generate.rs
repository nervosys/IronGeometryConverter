//! Deterministic generation of *legal* actions.
//!
//! ## Why this is the interesting part
//!
//! Property testing a geometry engine is normally hard because writing the
//! oracle is hard. The ontology moves the difficulty: because operations declare
//! their parameter types, ranges and preconditions, a generator can produce
//! action sequences that are guaranteed well-typed and currently permitted —
//! without knowing anything about geometry at all.
//!
//! That turns the usual hard question, "is this output correct?", into several
//! easy ones the schema already answers:
//!
//! | The ontology says | So the harness can check |
//! |---|---|
//! | a parameter is `float > 0` | a generated radius is never zero or NaN |
//! | an operation needs two bodies | it is only attempted when two exist |
//! | it destroys two and creates one | the body count really fell by one |
//! | it is reversible | undo restores the prior state exactly |
//! | an invariant holds | it is re-checked after every single action |
//!
//! And a refusal of an action the ontology *permits* is itself a reportable
//! defect — either the specification is wrong or the guard is.

use crate::action::Action;
use crate::schema::{Ontology, OperationDef};
use crate::value::{Range, Value, ValueType};
use crate::world::Observation;

/// A small deterministic generator.
///
/// Deliberately not a cryptographic or statistically excellent generator: what
/// matters here is that a seed reproduces a run exactly, on every platform and
/// every build, so a failing sequence can be replayed and shrunk. A xorshift
/// gives that in a dozen lines with no dependency.
#[derive(Debug, Clone)]
pub struct Rng {
    state: u64,
}

impl Rng {
    pub fn new(seed: u64) -> Self {
        // A zero state is a fixed point of xorshift, so it is displaced.
        Self {
            state: seed ^ 0x9E37_79B9_7F4A_7C15,
        }
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    /// A value in `[0, 1)`.
    pub fn next_f64(&mut self) -> f64 {
        // 53 bits, the width of an f64 mantissa.
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// A value in `[lo, hi]`.
    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + self.next_f64() * (hi - lo)
    }

    pub fn below(&mut self, n: usize) -> usize {
        if n == 0 {
            0
        } else {
            (self.next_u64() % n as u64) as usize
        }
    }

    pub fn choose<'a, T>(&mut self, items: &'a [T]) -> Option<&'a T> {
        if items.is_empty() {
            None
        } else {
            items.get(self.below(items.len()))
        }
    }

    pub fn chance(&mut self, probability: f64) -> bool {
        self.next_f64() < probability
    }
}

/// Produces legal actions for a given ontology and world state.
pub struct Generator<'a> {
    ontology: &'a Ontology,
    rng: Rng,
    /// Magnitude to use when a numeric range is unbounded.
    pub scale: f64,
    /// Operations this generator will never produce.
    excluded: Vec<String>,
}

impl<'a> Generator<'a> {
    pub fn new(ontology: &'a Ontology, seed: u64) -> Self {
        Self {
            ontology,
            rng: Rng::new(seed),
            scale: 10.0,
            excluded: Vec::new(),
        }
    }

    /// Never generate these operations.
    ///
    /// For the operations whose preconditions the ontology cannot express. The
    /// clearest case is a path parameter: `export` needs one whose extension
    /// names a writable format, which the type language has no way to say, so a
    /// generated name is refused — and a refusal of a *permitted* action is
    /// exactly what the harness reports as a defect. Excluding such an
    /// operation is honest about the gap; declaring the constraint would be
    /// better, and is not always possible.
    pub fn without<I, S>(mut self, operations: I) -> Self
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        self.excluded.extend(operations.into_iter().map(Into::into));
        self
    }

    pub fn rng(&mut self) -> &mut Rng {
        &mut self.rng
    }

    /// Operations whose declared preconditions currently hold and whose
    /// reference parameters can all be satisfied.
    ///
    /// The second condition matters as much as the first: an operation taking an
    /// `id<mesh>` cannot be attempted when no mesh exists, however satisfied its
    /// explicit preconditions are, and generating it anyway produces a stream of
    /// dangling-reference refusals that drown the real signal.
    pub fn available(&self, observation: &Observation) -> Vec<&'a OperationDef> {
        self.ontology
            .operations
            .iter()
            .filter(|op| !self.excluded.iter().any(|e| e == &op.id))
            .filter(|op| op.requires.iter().all(|p| observation.satisfies(p)))
            .filter(|op| {
                op.params.iter().all(|param| match &param.ty {
                    ValueType::Id { concept } => observation.count(concept) > 0,
                    _ => true,
                })
            })
            .collect()
    }

    /// One legal action, or `None` if nothing is currently possible.
    pub fn action(&mut self, observation: &Observation) -> Option<Action> {
        let available = self.available(observation);
        let chosen = *self.rng.choose(&available)?;
        Some(self.action_for(chosen, observation))
    }

    /// A legal action for one named operation.
    pub fn action_for(&mut self, def: &OperationDef, observation: &Observation) -> Action {
        let mut action = Action::new(&def.id);
        for param in &def.params {
            // Optional parameters are supplied only sometimes, so that both the
            // given and the defaulted paths get exercised.
            if !param.is_required() && self.rng.chance(0.5) {
                continue;
            }
            // The sampling hint, where there is one: the declared range says
            // what is legal, which is not always what is cheap.
            if let Some(value) = self.value(&param.sampling_type(), observation) {
                action.args.insert(param.name.clone(), value);
            }
        }
        action
    }

    /// A value satisfying a type, drawn from the current world where the type
    /// refers to it.
    pub fn value(&mut self, ty: &ValueType, observation: &Observation) -> Option<Value> {
        Some(match ty {
            ValueType::Bool => Value::Bool(self.rng.chance(0.5)),

            ValueType::Int(range) => {
                let (lo, hi) = range.sampling_interval(self.scale);
                // Rounded toward the interior so the bounds are never
                // overshot by the cast.
                let lo = lo.ceil();
                let hi = hi.floor();
                let v = if lo > hi {
                    lo
                } else {
                    self.rng.range(lo, hi).round()
                };
                Value::Int(v as i64)
            }

            ValueType::Float(range) => {
                let (lo, hi) = range.sampling_interval(self.scale);
                Value::Float(self.rng.range(lo, hi))
            }

            ValueType::Text => {
                // Names, not random bytes: a generated name that is a valid
                // identifier exercises the same code and produces a readable
                // failing sequence.
                const WORDS: &[&str] = &["alpha", "bravo", "charlie", "delta", "echo"];
                Value::Text(format!(
                    "{}{}",
                    self.rng.choose(WORDS).copied().unwrap_or("item"),
                    self.rng.below(100)
                ))
            }

            ValueType::Id { concept } => {
                // Drawn from what currently exists, which is what keeps
                // generated sequences meaningful.
                let ids = observation.ids(concept);
                Value::id(*self.rng.choose(&ids)?)
            }

            ValueType::Vec3 { component } => {
                let (lo, hi) = component.sampling_interval(self.scale);
                Value::Vec3([
                    self.rng.range(lo, hi),
                    self.rng.range(lo, hi),
                    self.rng.range(lo, hi),
                ])
            }

            ValueType::Enum { values } => Value::Text(self.rng.choose(values)?.clone()),

            ValueType::List { item, len } => {
                let (lo, hi) = len.sampling_interval(4.0);
                let count = self.rng.range(lo.max(0.0), hi.max(0.0)).round() as usize;
                let mut items = Vec::with_capacity(count);
                for _ in 0..count {
                    items.push(self.value(item, observation)?);
                }
                Value::List(items)
            }
        })
    }

    /// A value that is deliberately *outside* a type's domain.
    ///
    /// Used to check that the engine refuses what the ontology forbids. This is
    /// the other half of conformance: an engine that accepts a negative radius
    /// is as wrong as one that rejects a valid one, and only a schema knows
    /// which values are supposed to be rejected.
    pub fn invalid_value(&mut self, ty: &ValueType) -> Option<Value> {
        Some(match ty {
            ValueType::Float(range) => match (range.min, range.max) {
                (Some(min), _) => Value::Float(min - 1.0 - self.rng.next_f64()),
                (_, Some(max)) => Value::Float(max + 1.0 + self.rng.next_f64()),
                // An unbounded float still forbids NaN.
                (None, None) => Value::Float(f64::NAN),
            },
            ValueType::Int(range) => match (range.min, range.max) {
                (Some(min), _) => Value::Int(min as i64 - 1),
                (_, Some(max)) => Value::Int(max as i64 + 1),
                (None, None) => return None,
            },
            ValueType::Enum { values } => Value::Text(format!(
                "not_{}",
                values.first().cloned().unwrap_or_default()
            )),
            ValueType::Vec3 { .. } => Value::Vec3([f64::NAN, 0.0, 0.0]),
            ValueType::Bool => Value::Int(1),
            ValueType::Text => Value::Int(0),
            ValueType::Id { .. } => Value::Text("not an id".into()),
            ValueType::List { len, .. } => {
                // A list shorter or longer than allowed.
                let count = len.max.map(|m| m as usize + 1).unwrap_or(0);
                Value::List(vec![Value::Int(0); count])
            }
        })
    }

    /// Ranges whose bounds are worth testing explicitly.
    ///
    /// Random sampling almost never lands on a boundary, and boundaries are
    /// where the bugs are: a radius of exactly zero, a ratio of exactly one, a
    /// list of exactly the maximum length.
    pub fn boundary_values(range: &Range) -> Vec<f64> {
        let mut out = Vec::new();
        if let Some(min) = range.min {
            out.push(min);
            out.push(min + f64::EPSILON * min.abs().max(1.0));
        }
        if let Some(max) = range.max {
            out.push(max);
            out.push(max - f64::EPSILON * max.abs().max(1.0));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::{Concept, OperationDef, ParamDef, Predicate};

    fn ontology() -> Ontology {
        Ontology::new("test", "1.0", "a test ontology")
            .concept(Concept::new("body", "a solid"))
            .operation(
                OperationDef::new("create", "make a body")
                    .param(ParamDef::new(
                        "radius",
                        ValueType::Float(Range::POSITIVE),
                        "the radius",
                    ))
                    .param(
                        ParamDef::new("name", ValueType::Text, "what to call it")
                            .optional(Value::Text("body".into())),
                    )
                    .mutating(true),
            )
            .operation(
                OperationDef::new("scale", "resize a body")
                    .param(ParamDef::new("body", ValueType::id("body"), "which body"))
                    .param(ParamDef::new(
                        "factor",
                        ValueType::Float(Range::closed(0.1, 10.0)),
                        "the factor",
                    ))
                    .mutating(true),
            )
            .operation(
                OperationDef::new("merge", "combine two bodies")
                    .requires(Predicate::at_least("body", 2.0))
                    .mutating(true),
            )
    }

    fn world_with(bodies: usize) -> Observation {
        let mut o = Observation::default();
        for i in 0..bodies {
            o.add("body", crate::world::Instance::new(i as u64 + 1, "b"));
        }
        o
    }

    #[test]
    fn the_same_seed_produces_the_same_sequence() {
        // The property replay and shrinking depend on.
        let ontology = ontology();
        let world = world_with(3);

        let run = |seed| {
            let mut generator = Generator::new(&ontology, seed);
            (0..20)
                .filter_map(|_| generator.action(&world))
                .map(|a| a.to_string())
                .collect::<Vec<_>>()
        };

        assert_eq!(run(42), run(42));
        assert_ne!(run(42), run(43));
    }

    #[test]
    fn generated_actions_always_validate() {
        let ontology = ontology();
        let world = world_with(2);
        let mut generator = Generator::new(&ontology, 7);

        for _ in 0..500 {
            let action = generator.action(&world).expect("something is possible");
            action
                .validate(&ontology)
                .unwrap_or_else(|e| panic!("generated an invalid action {action}: {e}"));
        }
    }

    #[test]
    fn operations_whose_preconditions_fail_are_not_offered() {
        let ontology = ontology();
        let generator = Generator::new(&ontology, 1);

        let names = |o: &Observation| -> Vec<String> {
            generator
                .available(o)
                .iter()
                .map(|d| d.id.clone())
                .collect()
        };

        assert!(!names(&world_with(1)).contains(&"merge".to_string()));
        assert!(names(&world_with(2)).contains(&"merge".to_string()));
    }

    #[test]
    fn operations_needing_a_reference_are_not_offered_when_nothing_exists() {
        // Otherwise the run fills with dangling-reference refusals that drown
        // the real signal.
        let ontology = ontology();
        let generator = Generator::new(&ontology, 1);
        let empty = Observation::default();

        let names: Vec<String> = generator
            .available(&empty)
            .iter()
            .map(|d| d.id.clone())
            .collect();
        assert_eq!(names, vec!["create"]);
    }

    #[test]
    fn references_are_drawn_from_what_actually_exists() {
        let ontology = ontology();
        let world = world_with(3);
        let mut generator = Generator::new(&ontology, 99);
        let ids = world.ids("body");

        for _ in 0..200 {
            let action = generator.action(&world).unwrap();
            if let Some(Value::Int(id)) = action.get("body") {
                assert!(ids.contains(&(*id as u64)), "invented id {id}");
            }
        }
    }

    #[test]
    fn optional_parameters_are_sometimes_given_and_sometimes_not() {
        // Both paths must be exercised, or the default is never tested.
        let ontology = ontology();
        let world = Observation::default();
        let def = ontology.operation_named("create").unwrap();
        let mut generator = Generator::new(&ontology, 5);

        let mut given = 0;
        let mut omitted = 0;
        for _ in 0..100 {
            if generator.action_for(def, &world).get("name").is_some() {
                given += 1;
            } else {
                omitted += 1;
            }
        }
        assert!(
            given > 10 && omitted > 10,
            "{given} given, {omitted} omitted"
        );
    }

    #[test]
    fn generated_floats_respect_exclusive_bounds() {
        let ontology = ontology();
        let world = Observation::default();
        let def = ontology.operation_named("create").unwrap();
        let mut generator = Generator::new(&ontology, 3);

        for _ in 0..1000 {
            let radius = generator
                .action_for(def, &world)
                .float(def, "radius")
                .unwrap();
            assert!(radius > 0.0, "generated a non-positive radius {radius}");
            assert!(radius.is_finite());
        }
    }

    #[test]
    fn invalid_values_really_are_invalid() {
        let ontology = ontology();
        let mut generator = Generator::new(&ontology, 11);

        for ty in [
            ValueType::Float(Range::POSITIVE),
            ValueType::Float(Range::closed(0.0, 1.0)),
            ValueType::Float(Range::ANY),
            ValueType::Int(Range::at_least(1.0)),
            ValueType::enumeration(["a", "b"]),
            ValueType::vec3(),
            ValueType::Bool,
            ValueType::Text,
        ] {
            let bad = generator
                .invalid_value(&ty)
                .expect("a counterexample exists");
            assert!(
                ty.check(&bad).is_err(),
                "{:?} accepted its own counterexample {bad}",
                ty.name()
            );
        }
    }

    #[test]
    fn boundary_values_include_both_ends() {
        let boundaries = Generator::boundary_values(&Range::closed(0.0, 1.0));
        assert!(boundaries.contains(&0.0));
        assert!(boundaries.contains(&1.0));
        assert!(Generator::boundary_values(&Range::ANY).is_empty());
    }

    #[test]
    fn the_generator_returns_nothing_when_nothing_is_possible() {
        let ontology = Ontology::new("empty", "1.0", "nothing at all");
        let mut generator = Generator::new(&ontology, 1);
        assert!(generator.action(&Observation::default()).is_none());
    }
}
