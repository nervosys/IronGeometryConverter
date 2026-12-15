//! The value type that crosses the agent boundary, and the type language over
//! it.
//!
//! Agents emit actions as data, not as Rust calls, so arguments arrive untyped.
//! [`ValueType`] is what lets the engine reject a malformed action *before* it
//! reaches geometry code — and, just as importantly, what lets the conformance
//! generator produce only well-typed actions without knowing anything about
//! geometry.

use serde::{Deserialize, Serialize};
use std::fmt;

/// A parameter or property value.
///
/// Deliberately small, and every variant has an unambiguous JSON encoding,
/// because the whole purpose of the ontology is to be read by something that is
/// not this program.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Value {
    Bool(bool),
    Int(i64),
    Float(f64),
    Text(String),
    /// A point, direction or size triple.
    Vec3([f64; 3]),
    List(Vec<Value>),
}

impl Value {
    /// A reference to an entity, encoded as its integer id.
    pub fn id(raw: u64) -> Self {
        Value::Int(raw as i64)
    }

    pub fn type_name(&self) -> &'static str {
        match self {
            Value::Bool(_) => "bool",
            Value::Int(_) => "int",
            Value::Float(_) => "float",
            Value::Text(_) => "text",
            Value::Vec3(_) => "vec3",
            Value::List(_) => "list",
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Value::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub fn as_int(&self) -> Option<i64> {
        match self {
            Value::Int(i) => Some(*i),
            _ => None,
        }
    }

    /// Numeric view of an int or a float.
    ///
    /// Ints widen because an agent writing `2` where `2.0` was wanted has made
    /// no semantic error, and JSON does not reliably distinguish them.
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Value::Float(f) => Some(*f),
            Value::Int(i) => Some(*i as f64),
            _ => None,
        }
    }

    pub fn as_text(&self) -> Option<&str> {
        match self {
            Value::Text(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_vec3(&self) -> Option<[f64; 3]> {
        match self {
            Value::Vec3(v) => Some(*v),
            // A three-element list is accepted, because that is what a JSON
            // encoder that does not know about Vec3 will produce.
            Value::List(items) if items.len() == 3 => {
                let mut out = [0.0; 3];
                for (i, item) in items.iter().enumerate() {
                    out[i] = item.as_f64()?;
                }
                Some(out)
            }
            _ => None,
        }
    }

    pub fn as_list(&self) -> Option<&[Value]> {
        match self {
            Value::List(v) => Some(v),
            _ => None,
        }
    }
}

impl fmt::Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Value::Bool(b) => write!(f, "{b}"),
            Value::Int(i) => write!(f, "{i}"),
            Value::Float(x) => write!(f, "{x}"),
            Value::Text(s) => write!(f, "{s:?}"),
            Value::Vec3([x, y, z]) => write!(f, "({x}, {y}, {z})"),
            Value::List(items) => {
                write!(f, "[")?;
                for (i, v) in items.iter().enumerate() {
                    if i > 0 {
                        write!(f, ", ")?;
                    }
                    write!(f, "{v}")?;
                }
                write!(f, "]")
            }
        }
    }
}

/// A numeric interval, with each end independently open or closed.
///
/// The exclusivity flags exist because the difference between `radius >= 0` and
/// `radius > 0` is the difference between a valid parameter and a degenerate
/// solid, and a generator that cannot express it produces failing actions that
/// are not bugs.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Range {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub min_exclusive: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub max_exclusive: bool,
}

impl Range {
    /// Unbounded.
    pub const ANY: Self = Self {
        min: None,
        max: None,
        min_exclusive: false,
        max_exclusive: false,
    };

    /// `x > 0` — the common case for a dimension.
    pub const POSITIVE: Self = Self {
        min: Some(0.0),
        max: None,
        min_exclusive: true,
        max_exclusive: false,
    };

    /// `x >= 0`.
    pub const NON_NEGATIVE: Self = Self {
        min: Some(0.0),
        max: None,
        min_exclusive: false,
        max_exclusive: false,
    };

    pub const fn closed(min: f64, max: f64) -> Self {
        Self {
            min: Some(min),
            max: Some(max),
            min_exclusive: false,
            max_exclusive: false,
        }
    }

    pub const fn at_least(min: f64) -> Self {
        Self {
            min: Some(min),
            max: None,
            min_exclusive: false,
            max_exclusive: false,
        }
    }

    /// Whether `x` lies in the interval.
    ///
    /// Non-finite values are always outside, whatever the bounds. A NaN
    /// dimension is how a bad parameter turns into a degenerate solid several
    /// operations later, so it is rejected at the boundary.
    pub fn contains(&self, x: f64) -> bool {
        if !x.is_finite() {
            return false;
        }
        let lower = match self.min {
            Some(m) if self.min_exclusive => x > m,
            Some(m) => x >= m,
            None => true,
        };
        let upper = match self.max {
            Some(m) if self.max_exclusive => x < m,
            Some(m) => x <= m,
            None => true,
        };
        lower && upper
    }

    /// A finite interval to sample from, given a fallback span for open ends.
    ///
    /// Sampling needs concrete bounds; an unbounded range would otherwise force
    /// a generator to invent a magnitude with no basis. Exclusive ends are
    /// nudged inward so a sample can never land exactly on a forbidden
    /// boundary.
    pub fn sampling_interval(&self, fallback: f64) -> (f64, f64) {
        let lo = self.min.unwrap_or(-fallback);
        let hi = self.max.unwrap_or(fallback.max(lo + fallback));
        let span = (hi - lo).abs().max(f64::MIN_POSITIVE);
        let nudge = span * 1e-3;
        let lo = if self.min_exclusive { lo + nudge } else { lo };
        let hi = if self.max_exclusive { hi - nudge } else { hi };
        if lo <= hi { (lo, hi) } else { (lo, lo) }
    }

    /// How the interval reads in a message.
    pub fn describe(&self) -> String {
        match (self.min, self.max) {
            (None, None) => "any finite value".into(),
            (Some(lo), None) => format!("{} {lo}", if self.min_exclusive { ">" } else { ">=" }),
            (None, Some(hi)) => format!("{} {hi}", if self.max_exclusive { "<" } else { "<=" }),
            (Some(lo), Some(hi)) => format!(
                "{}{lo}, {hi}{}",
                if self.min_exclusive { "(" } else { "[" },
                if self.max_exclusive { ")" } else { "]" }
            ),
        }
    }
}

/// The type of a parameter or property.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ValueType {
    Bool,
    Int(Range),
    Float(Range),
    Text,
    /// A reference to an instance of `concept`.
    ///
    /// The generator resolves these against the world's *current* instances,
    /// which is what keeps generated action sequences meaningful instead of a
    /// stream of dangling-reference errors.
    Id {
        concept: String,
    },
    Vec3 {
        component: Range,
    },
    Enum {
        values: Vec<String>,
    },
    List {
        item: Box<ValueType>,
        len: Range,
    },
}

impl ValueType {
    pub fn vec3() -> Self {
        Self::Vec3 {
            component: Range::closed(-1e6, 1e6),
        }
    }

    pub fn id(concept: impl Into<String>) -> Self {
        Self::Id {
            concept: concept.into(),
        }
    }

    pub fn enumeration<I, S>(values: I) -> Self
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        Self::Enum {
            values: values.into_iter().map(Into::into).collect(),
        }
    }

    pub fn list(item: ValueType, len: Range) -> Self {
        Self::List {
            item: Box::new(item),
            len,
        }
    }

    /// Check a value against this type.
    ///
    /// Returns a description of the mismatch rather than a bool, because these
    /// messages are read by agents deciding how to correct a malformed action.
    pub fn check(&self, value: &Value) -> Result<(), String> {
        match (self, value) {
            (Self::Bool, Value::Bool(_)) => Ok(()),

            (Self::Int(range), Value::Int(i)) => {
                if range.contains(*i as f64) {
                    Ok(())
                } else {
                    Err(format!("{i} is outside {}", range.describe()))
                }
            }

            (Self::Float(range), v) => {
                let Some(x) = v.as_f64() else {
                    return Err(format!("expected float, got {}", v.type_name()));
                };
                if !x.is_finite() {
                    // NaN compares false against every bound, so without this it
                    // would be reported as out of range — a misleading thing to
                    // tell an agent trying to fix it.
                    return Err(format!("{x} is not a finite number"));
                }
                if range.contains(x) {
                    Ok(())
                } else {
                    Err(format!("{x} is outside {}", range.describe()))
                }
            }

            (Self::Text, Value::Text(_)) => Ok(()),
            (Self::Id { .. }, Value::Int(i)) if *i >= 0 => Ok(()),
            (Self::Id { concept }, Value::Int(i)) => {
                Err(format!("{i} is not a valid {concept} reference"))
            }

            (Self::Vec3 { component }, v) => {
                let Some(values) = v.as_vec3() else {
                    return Err(format!("expected vec3, got {}", v.type_name()));
                };
                for (axis, x) in ["x", "y", "z"].iter().zip(values) {
                    if !x.is_finite() {
                        return Err(format!("{axis} is not a finite number"));
                    }
                    if !component.contains(x) {
                        return Err(format!("{axis} = {x} is outside {}", component.describe()));
                    }
                }
                Ok(())
            }

            (Self::Enum { values }, Value::Text(s)) => {
                if values.iter().any(|v| v == s) {
                    Ok(())
                } else {
                    Err(format!("{s:?} is not one of [{}]", values.join(", ")))
                }
            }

            (Self::List { item, len }, Value::List(items)) => {
                if !len.contains(items.len() as f64) {
                    return Err(format!(
                        "a list of {} items is outside {}",
                        items.len(),
                        len.describe()
                    ));
                }
                for (i, v) in items.iter().enumerate() {
                    item.check(v).map_err(|e| format!("item {i}: {e}"))?;
                }
                Ok(())
            }

            (expected, got) => Err(format!(
                "expected {}, got {}",
                expected.name(),
                got.type_name()
            )),
        }
    }

    pub fn name(&self) -> String {
        match self {
            Self::Bool => "bool".into(),
            Self::Int(_) => "int".into(),
            Self::Float(_) => "float".into(),
            Self::Text => "text".into(),
            Self::Id { concept } => format!("id<{concept}>"),
            Self::Vec3 { .. } => "vec3".into(),
            Self::Enum { values } => format!("enum<{}>", values.join("|")),
            Self::List { item, .. } => format!("list<{}>", item.name()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn positive_range_rejects_zero_but_accepts_epsilon() {
        assert!(!Range::POSITIVE.contains(0.0));
        assert!(Range::POSITIVE.contains(f64::MIN_POSITIVE));
        assert!(Range::NON_NEGATIVE.contains(0.0));
    }

    #[test]
    fn no_range_accepts_nan_or_infinity() {
        // A NaN dimension is the classic way a bad parameter becomes a
        // degenerate solid several operations later.
        for range in [Range::ANY, Range::POSITIVE, Range::closed(-1.0, 1.0)] {
            assert!(!range.contains(f64::NAN));
            assert!(!range.contains(f64::INFINITY));
            assert!(!range.contains(f64::NEG_INFINITY));
        }
    }

    #[test]
    fn nan_is_reported_as_non_finite_not_out_of_range() {
        let ty = ValueType::Float(Range::POSITIVE);
        let err = ty.check(&Value::Float(f64::NAN)).unwrap_err();
        assert!(err.contains("finite"), "{err}");
    }

    #[test]
    fn ints_widen_to_floats_but_floats_do_not_narrow_to_ints() {
        assert!(ValueType::Float(Range::ANY).check(&Value::Int(3)).is_ok());
        assert!(
            ValueType::Int(Range::ANY)
                .check(&Value::Float(3.0))
                .is_err()
        );
    }

    #[test]
    fn a_three_element_list_is_accepted_as_a_vector() {
        // Because that is what a JSON encoder with no Vec3 concept produces.
        let ty = ValueType::vec3();
        let as_list = Value::List(vec![Value::Float(1.0), Value::Int(2), Value::Float(3.0)]);
        assert!(ty.check(&as_list).is_ok());
        assert_eq!(as_list.as_vec3(), Some([1.0, 2.0, 3.0]));
    }

    #[test]
    fn sampling_never_lands_on_an_exclusive_bound() {
        let (lo, hi) = Range::POSITIVE.sampling_interval(100.0);
        assert!(lo > 0.0, "lo = {lo}");
        assert!(hi >= lo);
        assert!(Range::POSITIVE.contains(lo));
        assert!(Range::POSITIVE.contains(hi));
    }

    #[test]
    fn sampling_a_degenerate_range_gives_a_point() {
        let (lo, hi) = Range::closed(5.0, 5.0).sampling_interval(10.0);
        assert_eq!((lo, hi), (5.0, 5.0));
    }

    #[test]
    fn enum_errors_name_the_alternatives() {
        let ty = ValueType::enumeration(["stl", "glb", "step"]);
        let err = ty.check(&Value::Text("dwg".into())).unwrap_err();
        assert!(err.contains("stl"), "{err}");
        assert!(err.contains("step"), "{err}");
    }

    #[test]
    fn list_errors_name_the_offending_item() {
        let ty = ValueType::list(ValueType::Float(Range::POSITIVE), Range::closed(1.0, 4.0));
        let err = ty
            .check(&Value::List(vec![Value::Float(1.0), Value::Float(-2.0)]))
            .unwrap_err();
        assert!(err.contains("item 1"), "{err}");
    }

    #[test]
    fn values_round_trip_through_json() {
        for v in [
            Value::Bool(true),
            Value::Int(-4),
            Value::Float(1.5),
            Value::Text("box".into()),
            Value::Vec3([1.0, 2.0, 3.0]),
            Value::List(vec![Value::Int(1), Value::Int(2)]),
        ] {
            let json = serde_json::to_string(&v).unwrap();
            let back: Value = serde_json::from_str(&json).unwrap();
            // Vec3 and a 3-list share a JSON encoding, so compare numerically.
            match (&v, &back) {
                (Value::Vec3(a), other) => assert_eq!(Some(*a), other.as_vec3(), "{json}"),
                _ => assert_eq!(v, back, "{json}"),
            }
        }
    }
}
