//! Record layouts: the fields of each entity kind, by save format, read from a
//! record's [`Prim`]s into [`Val`]s at fixed positions.
//!
//! Follows cadmpeg-asm 0.6.12 `sat.rs` (the `Slot` vocabulary, the per-head
//! shape tables `head_shapes`, `take_slot`, `Cur`, and the field words
//! `forward`/`reversed`, `single`/`double`, `forward_v`/`reverse_v`, `I`/`F`)
//! and `sat/legacy.rs` (the layouts of save formats below 700, whose records
//! have no entity id or history reference, and of 1100 and up, which carry one
//! more base integer). The positions in a typed record are cadmpeg's chunk
//! numbers, so `face` still has its first loop at 4 and its surface at 7.
//!
//! Changes from cadmpeg:
//!
//! - cadmpeg re-types the text fields into binary tokens (a bound that is
//!   present is two tokens there); here a bound is one [`Val::Opt`] whether
//!   present or not, so the positions after one do not move.
//! - A length is multiplied by the stream's millimetres-per-unit as it is
//!   read, not converted to centimetres and back.
//! - A subtype scope is not typed here: it is kept as a range of the record's
//!   own fields for [`super::spline`] to read.
//! - Only the heads the reader uses have layouts; any other head is not typed.

use super::lex::{Prim, Record};
use std::ops::Range;

/// One typed field.
#[derive(Debug, Clone, PartialEq)]
pub enum Val {
    Ref(i64),
    Int(i64),
    Real(f64),
    Str(String),
    /// A position, already in millimetres.
    Pos([f64; 3]),
    /// A vector (a direction, or a length-bearing vector in millimetres).
    Vec([f64; 3]),
    Bool(bool),
    /// A range bound: absent, or present with its value.
    Opt(Option<f64>),
    /// A subtype scope: the range of the record's fields inside the braces.
    Sub(Range<usize>),
}

/// The fields of a typed record.
#[derive(Debug, Clone)]
pub struct Vals(pub Vec<Val>);

impl Vals {
    /// A reference that points at an entity (not `-1`).
    pub fn reference(&self, i: usize) -> Option<i64> {
        match self.0.get(i)? {
            Val::Ref(v) if *v >= 0 => Some(*v),
            _ => None,
        }
    }
    pub fn int(&self, i: usize) -> Option<i64> {
        match self.0.get(i)? {
            Val::Int(v) => Some(*v),
            _ => None,
        }
    }
    pub fn real(&self, i: usize) -> Option<f64> {
        match self.0.get(i)? {
            Val::Real(v) => Some(*v),
            _ => None,
        }
    }
    pub fn pos(&self, i: usize) -> Option<[f64; 3]> {
        match self.0.get(i)? {
            Val::Pos(v) | Val::Vec(v) => Some(*v),
            _ => None,
        }
    }
    pub fn boolean(&self, i: usize) -> Option<bool> {
        match self.0.get(i)? {
            Val::Bool(v) => Some(*v),
            _ => None,
        }
    }
    pub fn sub(&self, i: usize) -> Option<Range<usize>> {
        match self.0.get(i)? {
            Val::Sub(r) => Some(r.clone()),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Slot {
    /// An entity reference.
    R,
    /// An integer.
    L,
    /// A dimensionless real.
    D,
    /// A real that is a length.
    DLen,
    /// A length whose `-1` is an unset marker.
    DLenSentinel,
    /// A string.
    S,
    /// A position.
    P,
    /// A vector that carries a length.
    VLen,
    /// A direction, or a dimensionless vector.
    VUnit,
    /// `forward` or `reversed`.
    Sense,
    /// `single` or `double`.
    Sides,
    /// `forward_v` or `reverse_v`.
    UvSense,
    /// A logical.
    B,
    /// A range bound: `I`, or `F` and a value.
    OptB,
    /// A balanced subtype scope.
    Sub,
}
use Slot::{B, D, DLen, DLenSentinel, L, OptB, P, R, S, Sense, Sides, Sub, UvSense, VLen, VUnit};

struct Cur<'a> {
    prims: &'a [Prim],
    pos: usize,
    /// Millimetres per length unit.
    scale: f64,
    save: u32,
}

impl Cur<'_> {
    fn peek(&self) -> Option<&Prim> {
        self.prims.get(self.pos)
    }

    fn bump(&mut self) -> Option<&Prim> {
        let p = self.prims.get(self.pos)?;
        self.pos += 1;
        Some(p)
    }

    fn done(&self) -> bool {
        self.pos == self.prims.len()
    }

    fn num(&mut self) -> Option<f64> {
        let v = match self.peek()? {
            Prim::Real(v) => *v,
            Prim::Int(v) => *v as f64,
            _ => return None,
        };
        self.pos += 1;
        v.is_finite().then_some(v)
    }

    fn length(&mut self) -> Option<f64> {
        let v = self.num()? * self.scale;
        v.is_finite().then_some(v)
    }

    fn triple(&mut self, scaled: bool) -> Option<[f64; 3]> {
        let mark = self.pos;
        let k = if scaled { self.scale } else { 1.0 };
        let out = (|| {
            if let Some(Prim::Triple(t)) = self.peek() {
                let t = *t;
                self.pos += 1;
                return Some([t[0] * k, t[1] * k, t[2] * k]);
            }
            let (a, b, c) = (self.num()?, self.num()?, self.num()?);
            Some([a * k, b * k, c * k])
        })();
        match out {
            Some(t) if t.iter().all(|v| v.is_finite()) => Some(t),
            _ => {
                self.pos = mark;
                None
            }
        }
    }

    fn word_is(&mut self, words: &[&str]) -> Option<usize> {
        match self.peek()? {
            Prim::Word(w) => {
                let i = words.iter().position(|x| x == w)?;
                self.pos += 1;
                Some(i)
            }
            _ => None,
        }
    }

    /// A two-valued word, or a binary logical, or (before save format 200) a
    /// 0 or 1.
    fn two(&mut self, words: [&str; 2]) -> Option<bool> {
        match self.peek()? {
            Prim::Bool(b) => {
                let b = *b;
                self.pos += 1;
                Some(b)
            }
            Prim::Int(i @ (0 | 1)) => {
                let b = *i == 1;
                self.pos += 1;
                Some(b)
            }
            _ => self.word_is(&words).map(|i| i == 1),
        }
    }

    fn logical(&mut self) -> Option<bool> {
        match self.peek()? {
            Prim::Bool(b) => {
                let b = *b;
                self.pos += 1;
                Some(b)
            }
            Prim::Int(i @ (0 | 1)) => {
                let b = *i == 1;
                self.pos += 1;
                Some(b)
            }
            Prim::Word(w) => {
                let b = match w.as_str() {
                    "T" | "in" | "rotate" | "reflect" | "shear" => true,
                    "F" | "out" | "no_rotate" | "no_reflect" | "no_shear" => false,
                    _ => return None,
                };
                self.pos += 1;
                Some(b)
            }
            _ => None,
        }
    }

    fn opt_bound(&mut self) -> Option<Option<f64>> {
        let present = match self.peek()? {
            Prim::Bool(b) => {
                let b = *b;
                self.pos += 1;
                b
            }
            Prim::Word(w) if w == "I" => {
                self.pos += 1;
                false
            }
            Prim::Word(w) if w == "F" => {
                self.pos += 1;
                true
            }
            _ => return None,
        };
        if present {
            Some(Some(self.num()?))
        } else {
            Some(None)
        }
    }

    fn subtype(&mut self) -> Option<Range<usize>> {
        if !matches!(self.peek()?, Prim::Open) {
            return None;
        }
        let start = self.pos + 1;
        let mut depth = 0usize;
        let mut i = self.pos;
        while let Some(p) = self.prims.get(i) {
            match p {
                Prim::Open => depth += 1,
                Prim::Close => {
                    depth -= 1;
                    if depth == 0 {
                        self.pos = i + 1;
                        return Some(start..i);
                    }
                }
                _ => {}
            }
            i += 1;
        }
        None
    }

    fn take(&mut self, slot: Slot, out: &mut Vec<Val>) -> Option<()> {
        let save = self.save;
        let scale = self.scale;
        let v = match slot {
            R => match self.bump()? {
                Prim::Ref(n) => Val::Ref(*n),
                Prim::Int(n) if save < 103 => Val::Ref(*n),
                _ => return None,
            },
            L => match self.bump()? {
                Prim::Int(n) => Val::Int(*n),
                _ => return None,
            },
            D => Val::Real(self.num()?),
            DLen => Val::Real(self.length()?),
            DLenSentinel => {
                let v = self.num()?;
                Val::Real(if v == -1.0 { v } else { v * scale })
            }
            S => match self.bump()? {
                Prim::Str(s) => Val::Str(s.clone()),
                Prim::Word(w) => Val::Str(w.clone()),
                // Before save format 700 a string may be written as its length
                // and the word itself.
                Prim::Int(0) if save < 700 => Val::Str(String::new()),
                Prim::Int(n) if save < 700 => {
                    let n = usize::try_from(*n).ok()?;
                    match self.bump()? {
                        Prim::Word(w) if w.len() == n => Val::Str(w.clone()),
                        _ => return None,
                    }
                }
                _ => return None,
            },
            P => Val::Pos(self.triple(true)?),
            VLen => Val::Vec(self.triple(true)?),
            VUnit => Val::Vec(self.triple(false)?),
            Sense => Val::Bool(self.two(["forward", "reversed"])?),
            Sides => Val::Bool(self.two(["single", "double"])?),
            UvSense => Val::Bool(self.two(["forward_v", "reverse_v"])?),
            B => Val::Bool(self.logical()?),
            OptB => Val::Opt(self.opt_bound()?),
            Sub => Val::Sub(self.subtype()?),
        };
        out.push(v);
        Some(())
    }
}

macro_rules! shape {
    ($($slot:expr),* $(,)?) => {
        &[R, L, R, $($slot),*]
    };
}

/// The layouts of a head in a save format of 700 and up, most specific first.
fn modern(head: &str) -> &'static [&'static [Slot]] {
    match head {
        "body" | "lump" | "loop" => &[shape![R, R, R]],
        "shell" | "subshell" => &[shape![R, R, R, R, R]],
        "wire" => &[shape![R, R, R, R, B]],
        "face" => &[
            shape![R, R, R, R, R, Sense, Sides],
            shape![R, R, R, R, R, Sense, Sides, B],
        ],
        "coedge" => &[
            shape![R, R, R, R, Sense, R, L, R],
            shape![R, R, R, R, Sense, R, R],
        ],
        "tcoedge" => &[
            shape![R, R, R, R, Sense, R, L, R, D, D, R, L, L],
            shape![R, R, R, R, Sense, R, L, R, D, D, R],
            shape![R, R, R, R, Sense, R, L, R, D, D],
            shape![R, R, R, R, Sense, R, R, D, D],
        ],
        "edge" => &[shape![R, D, R, D, R, R, Sense, S]],
        "tedge" => &[
            shape![R, D, R, D, R, R, Sense, S, DLen, L, L],
            shape![R, D, R, D, R, R, Sense, S, DLen, L],
            shape![R, D, R, D, R, R, Sense, S, DLen],
        ],
        "vertex" => &[shape![R, L, R], shape![R, R]],
        "tvertex" => &[
            shape![R, L, R, DLenSentinel, DLenSentinel, DLenSentinel, L],
            shape![R, L, R, DLenSentinel, DLenSentinel, DLenSentinel],
            shape![R, R, DLenSentinel],
        ],
        "point" => &[shape![P]],
        "transform" => &[&[R, L, VUnit, VUnit, VUnit, VLen, D, B, B, B]],
        "straight" => &[shape![P, VLen, OptB, OptB]],
        "ellipse" => &[shape![P, VUnit, VLen, D, OptB, OptB]],
        "degenerate_curve" => &[shape![P, OptB, OptB]],
        "intcurve" => &[shape![Sense, Sub, OptB, OptB]],
        "plane" => &[shape![P, VUnit, VUnit, UvSense, OptB, OptB, OptB, OptB]],
        "cone" => &[shape![
            P, VUnit, VLen, D, OptB, OptB, D, D, DLen, Sense, OptB, OptB, OptB, OptB
        ]],
        "sphere" => &[shape![
            P, DLen, VUnit, VUnit, UvSense, OptB, OptB, OptB, OptB
        ]],
        "torus" => &[shape![
            P, VUnit, DLen, DLen, VUnit, UvSense, OptB, OptB, OptB, OptB
        ]],
        "spline" => &[shape![Sense, Sub, OptB, OptB, OptB, OptB]],
        _ => &[],
    }
}

fn attempt(prims: &[Prim], save: u32, scale: f64, slots: &[Slot], exact: bool) -> Option<Vec<Val>> {
    let mut cur = Cur {
        prims,
        pos: 0,
        scale,
        save,
    };
    let mut out = Vec::with_capacity(slots.len() + 2);
    for s in slots {
        cur.take(*s, &mut out)?;
    }
    (!exact || cur.done()).then_some(out)
}

/// The layouts of save formats below 700.
fn legacy(head: &str, save: u32) -> Option<&'static [&'static [Slot]]> {
    Some(match head {
        "body" | "lump" | "loop" => &[&[R, R, R]],
        "wire" => &[&[R, R, R, R, B]],
        "shell" if save < 107 => &[&[R, R, R, R]],
        "shell" | "subshell" => &[&[R, R, R, R, R]],
        "face" if save < 105 => &[&[R, R, R, R, R, Sense]],
        "face" => &[
            &[R, R, R, R, R, Sense, Sides],
            &[R, R, R, R, R, Sense, Sides, B],
        ],
        "coedge" => &[&[R, R, R, R, Sense, R, R]],
        "tcoedge" => &[&[R, R, R, R, Sense, R, R, D, D]],
        "edge" if save < 500 => &[&[R, R, R, R, Sense]],
        "edge" if save < 600 => &[&[R, D, R, D, R, R, Sense], &[R, D, R, D, R, R, Sense, S]],
        "edge" => &[&[R, D, R, D, R, R, Sense, S]],
        "tedge" if save < 500 => &[&[R, R, R, R, Sense, DLen]],
        "tedge" if save < 600 => &[
            &[R, D, R, D, R, R, Sense, DLen],
            &[R, D, R, D, R, R, Sense, S, DLen],
        ],
        "tedge" => &[
            &[R, D, R, D, R, R, Sense, S, DLen],
            &[R, D, R, D, R, R, Sense, S, DLen, L],
            &[R, D, R, D, R, R, Sense, S, DLen, L, L],
        ],
        "vertex" => &[&[R, R]],
        "tvertex" => &[&[R, R, DLenSentinel]],
        "point" => &[&[P]],
        "transform" => &[&[VUnit, VUnit, VUnit, VLen, D, B, B, B]],
        "plane" if save < 103 => &[&[P, VUnit]],
        "plane" => &[&[P, VUnit, VUnit, UvSense]],
        "straight" => &[&[P, VLen]],
        "ellipse" => &[&[P, VUnit, VLen, D]],
        "sphere" if save < 103 => &[&[P, DLen]],
        "sphere" => &[&[P, DLen, VUnit, VUnit, UvSense]],
        "torus" => &[&[P, VUnit, DLen, DLen, VUnit, UvSense]],
        "cone" => &[&[P, VUnit, VLen, D, OptB, OptB, D, D, DLen, Sense]],
        "spline" => &[&[Sense, Sub]],
        "intcurve" => &[&[Sense, Sub]],
        _ => return None,
    })
}

fn legacy_record(head: &str, prims: &[Prim], save: u32, scale: f64) -> Option<Vec<Val>> {
    for slots in legacy(head, save)? {
        let mut cur = Cur {
            prims,
            pos: 0,
            scale,
            save,
        };
        let mut out: Vec<Val> = Vec::new();
        let matched = (|| {
            cur.take(R, &mut out)?;
            // No entity id or history reference exists in these layouts; null
            // markers keep the positions of the later fields uniform.
            out.push(Val::Int(-1));
            if head != "transform" {
                out.push(Val::Ref(-1));
            }
            for (index, slot) in slots.iter().enumerate() {
                if head == "cone" && index == 4 && save < 106 {
                    out.push(Val::Opt(None));
                    out.push(Val::Opt(None));
                    continue;
                }
                if head == "cone" && index == 5 && save < 106 {
                    continue;
                }
                if head == "cone" && save < 103 && index == slots.len() - 1 {
                    out.push(Val::Bool(false));
                    continue;
                }
                if head == "cone" && save < 400 && *slot == DLen {
                    // These saves store no U scale: it is the length of the
                    // major-axis vector, the last vector typed so far.
                    let major = out.iter().rev().find_map(|v| match v {
                        Val::Vec(v) => Some(*v),
                        _ => None,
                    })?;
                    out.push(Val::Real(major[0].hypot(major[1]).hypot(major[2])));
                    continue;
                }
                cur.take(*slot, &mut out)?;
                if matches!(head, "edge" | "tedge") && save < 500 && index < 2 {
                    // No endpoint parameters in these saves.
                    out.push(Val::Bool(false));
                }
                if head == "shell" && save < 107 && index == 2 {
                    out.push(Val::Ref(-1));
                }
            }
            if head == "face" && save < 105 {
                out.push(Val::Bool(false));
            }
            if head == "plane" && save < 103 {
                // No chart axis: any perpendicular of the normal.
                let Some(Val::Vec(n)) = out.last() else {
                    return None;
                };
                let [x, y, z] = *n;
                let reference = if x.abs() <= y.abs() && x.abs() <= z.abs() {
                    [0.0, z, -y]
                } else if y.abs() <= z.abs() {
                    [-z, 0.0, x]
                } else {
                    [y, -x, 0.0]
                };
                out.push(Val::Vec(reference));
                out.push(Val::Bool(false));
            }
            if head == "sphere" && save < 103 {
                out.push(Val::Vec([1.0, 0.0, 0.0]));
                out.push(Val::Vec([0.0, 0.0, 1.0]));
                out.push(Val::Bool(false));
            }
            let bounds = match head {
                "straight" | "ellipse" | "intcurve" => 2,
                "plane" | "sphere" | "torus" | "cone" | "spline" => 4,
                _ => 0,
            };
            for _ in 0..bounds {
                if save < 106 {
                    out.push(Val::Opt(None));
                } else {
                    let b = cur.opt_bound()?;
                    out.push(Val::Opt(b));
                }
            }
            cur.done().then_some(())
        })()
        .is_some();
        if matched {
            return Some(out);
        }
    }
    None
}

/// Saves of 1100 and up carry one more base integer: attribute, id, extra
/// integer, history reference. It is read and dropped, and fields the layout
/// does not name after the known ones are ignored.
fn extended_record(head: &str, prims: &[Prim], save: u32, scale: f64) -> Option<Vec<Val>> {
    if !matches!(prims.get(2), Some(Prim::Int(_))) || !matches!(prims.get(3), Some(Prim::Ref(_))) {
        return None;
    }
    for slots in modern(head) {
        let mut cur = Cur {
            prims,
            pos: 0,
            scale,
            save,
        };
        let mut out = Vec::new();
        let ok = (|| {
            cur.take(R, &mut out)?;
            cur.take(L, &mut out)?;
            match cur.bump()? {
                Prim::Int(_) => {}
                _ => return None,
            }
            cur.take(R, &mut out)?;
            for s in slots.get(3..)? {
                cur.take(*s, &mut out)?;
            }
            Some(())
        })()
        .is_some();
        if ok {
            return Some(out);
        }
    }
    None
}

/// Type a record by its layout in the stream's save format.
pub fn type_record(rec: &Record, save: u32, scale: f64) -> Option<Vals> {
    let head = rec.head();
    if save < 700
        && let Some(v) = legacy_record(head, &rec.prims, save, scale)
    {
        return Some(Vals(v));
    }
    if (1100..10_000).contains(&save)
        && let Some(v) = extended_record(head, &rec.prims, save, scale)
    {
        return Some(Vals(v));
    }
    for slots in modern(head) {
        if let Some(v) = attempt(&rec.prims, save, scale, slots, true) {
            return Some(Vals(v));
        }
    }
    if head == "transform" {
        // A writer that gives a transform the history reference the other
        // entities have: it is read and dropped.
        let slots = [R, L, R, VUnit, VUnit, VUnit, VLen, D, B, B, B];
        if let Some(mut v) = attempt(&rec.prims, save, scale, &slots, true) {
            v.remove(2);
            return Some(Vals(v));
        }
    }
    None
}
