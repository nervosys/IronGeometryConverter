//! The stored B-spline of a spline surface or an intersection curve.
//!
//! An ACIS `spline` surface and `intcurve` are constructions (blends,
//! offsets, intersections, sweeps...) that each keep the B-spline they were
//! last solved to, the `nubs` or `nurbs` block inside the record's subtype
//! scope. The block is what this reader reads, whatever construction owns it:
//! it is the geometry the file carries, and what other CAD systems take when
//! they will not rebuild the construction.
//!
//! Follows cadmpeg-asm 0.6.12 `nurbs/core.rs` (`surface_block`, `curve_block`,
//! `surface_cache`, `curve_cache` and the subtype-table reference search),
//! `nurbs/toks.rs` (`take_knot_table`, `owned_marker_positions`, `cache_scope`,
//! `SubtypeTable`), `nurbs/reader.rs` (`checked_knot_layout` and its limits)
//! and `sat.rs` (the text spelling of the blocks: `bs_curve_block`,
//! `bs_surface_block`).
//!
//! Changes from cadmpeg:
//!
//! - The blocks are read straight from the record's fields, text or binary,
//!   rather than from typed tokens, so a singularity word that cadmpeg's text
//!   grammar does not list (`low`, `high`, `both`) is accepted and skipped.
//! - Lengths are scaled by the stream's unit as they are read; poles go into
//!   `iron_geom`'s u-major net (cadmpeg's stream order is v-major).
//! - cadmpeg's constructions (procedural curves and surfaces, pcurve charts,
//!   blends with their supports) are not read; where a construction owns no
//!   solved block the surface or curve is not read, and the caller says so.

use super::lex::{Prim, Record};
use iron_core::Vec3;
use iron_geom::nurbs::{KnotVector, NurbsCurve, NurbsSurface};
use std::collections::HashMap;

/// Limits on a spline block, as cadmpeg's reader.
const MAX_POLES: usize = 100_000;
const MAX_SURFACE_POLES: usize = 200_000;
const MAX_DEGREE: i64 = 20;
/// How many subtype-table references one search may follow.
const MAX_REFS: usize = 64;

/// The subtype definitions of a stream, in stream order: `{ name ... }` scopes
/// whose first field is not `ref`, at any depth. A `{ ref N }` is the N-th.
pub struct SubtypeTable {
    defs: Vec<(usize, usize)>,
}

impl SubtypeTable {
    pub fn build(records: &[Record]) -> Self {
        let mut defs = Vec::new();
        for (ri, rec) in records.iter().enumerate() {
            for (p, w) in rec.prims.windows(2).enumerate() {
                if matches!(w[0], Prim::Open)
                    && let Prim::Word(name) = &w[1]
                    && name != "ref"
                {
                    defs.push((ri, p));
                }
            }
        }
        SubtypeTable { defs }
    }

    /// The fields inside definition `n`'s braces.
    fn span<'a>(&self, records: &'a [Record], n: usize) -> Option<&'a [Prim]> {
        let (ri, p) = *self.defs.get(n)?;
        let prims = &records.get(ri)?.prims;
        let end = scope_end(prims, p)?;
        prims.get(p + 1..end)
    }
}

/// The index of the `}` that closes the `{` at `open`.
fn scope_end(prims: &[Prim], open: usize) -> Option<usize> {
    let mut depth = 0usize;
    for (i, p) in prims.iter().enumerate().skip(open) {
        match p {
            Prim::Open => depth += 1,
            Prim::Close => {
                depth = depth.checked_sub(1)?;
                if depth == 0 {
                    return Some(i);
                }
            }
            _ => {}
        }
    }
    None
}

/// Positions of the `nubs` and `nurbs` markers a scope owns itself: those
/// outside every scope nested in it.
fn owned_markers(prims: &[Prim]) -> Vec<usize> {
    let mut out = Vec::new();
    let mut depth = 0usize;
    for (i, p) in prims.iter().enumerate() {
        match p {
            Prim::Open => depth += 1,
            Prim::Close => depth = depth.saturating_sub(1),
            Prim::Word(w) if depth == 0 && (w == "nubs" || w == "nurbs") => out.push(i),
            _ => {}
        }
    }
    out
}

/// Subtype-table indices a scope names: `{ ref N }` and `{ N }`.
fn references(prims: &[Prim]) -> Vec<usize> {
    let mut out = Vec::new();
    for (i, p) in prims.iter().enumerate() {
        if !matches!(p, Prim::Open) {
            continue;
        }
        let n = match (prims.get(i + 1), prims.get(i + 2), prims.get(i + 3)) {
            (Some(Prim::Word(w)), Some(Prim::Int(n)), _) if w == "ref" => *n,
            (Some(Prim::Int(n)), Some(Prim::Close), _) => *n,
            _ => continue,
        };
        if let Ok(n) = usize::try_from(n) {
            out.push(n);
        }
    }
    out
}

struct Rd<'a> {
    p: &'a [Prim],
    i: usize,
}

impl Rd<'_> {
    fn num(&mut self) -> Option<f64> {
        let v = match self.p.get(self.i)? {
            Prim::Real(v) => *v,
            Prim::Int(v) => *v as f64,
            _ => return None,
        };
        self.i += 1;
        v.is_finite().then_some(v)
    }

    fn int(&mut self) -> Option<i64> {
        match self.p.get(self.i)? {
            Prim::Int(v) => {
                self.i += 1;
                Some(*v)
            }
            _ => None,
        }
    }

    /// A closure or singularity: a word, or the integer of an older save.
    fn tag(&mut self) -> Option<String> {
        match self.p.get(self.i)? {
            Prim::Word(w) => {
                self.i += 1;
                Some(w.clone())
            }
            Prim::Int(v) => {
                self.i += 1;
                Some(v.to_string())
            }
            _ => None,
        }
    }

    /// `n` knot-and-multiplicity pairs: the expanded knot vector (the first
    /// and last knots once more, as ACIS stores one fewer at the ends) and
    /// the pole count `sum(mult) - (degree - 1)`.
    fn knots(&mut self, n: i64, degree: i64) -> Option<(Vec<f64>, usize)> {
        let n = usize::try_from(n).ok().filter(|n| *n >= 1)?;
        if n > (self.p.len() - self.i.min(self.p.len())) / 2 {
            return None;
        }
        let mut values = Vec::with_capacity(n);
        let mut mults = Vec::with_capacity(n);
        let mut sum = 0usize;
        for _ in 0..n {
            values.push(self.num()?);
            let m = usize::try_from(self.int()?).ok().filter(|m| *m >= 1)?;
            sum = sum.checked_add(m)?;
            if sum > MAX_POLES + MAX_DEGREE as usize + 2 {
                return None;
            }
            mults.push(m);
        }
        let poles = sum.checked_sub(usize::try_from(degree - 1).ok()?)?;
        if !(2..=MAX_POLES).contains(&poles) {
            return None;
        }
        let mut out = Vec::with_capacity(sum + 2);
        for (k, (v, m)) in values.iter().zip(&mults).enumerate() {
            let extra = usize::from(k == 0 || k + 1 == n);
            out.extend(std::iter::repeat_n(*v, m + extra));
        }
        Some((out, poles))
    }

    /// `count` poles of `3 (+ 1)` numbers: positions scaled to millimetres.
    fn poles(
        &mut self,
        count: usize,
        rational: bool,
        scale: f64,
    ) -> Option<(Vec<Vec3<f64>>, Vec<f64>)> {
        let per = 3 + usize::from(rational);
        if count > (self.p.len().saturating_sub(self.i)) / per {
            return None;
        }
        let mut pts = Vec::with_capacity(count);
        let mut w = Vec::with_capacity(count);
        for _ in 0..count {
            let (x, y, z) = (self.num()?, self.num()?, self.num()?);
            pts.push(Vec3::new(x * scale, y * scale, z * scale));
            if rational {
                let weight = self.num()?;
                if weight <= 0.0 {
                    return None;
                }
                w.push(weight);
            } else {
                w.push(1.0);
            }
        }
        if pts
            .iter()
            .any(|p| !(p.c[0].is_finite() && p.c[1].is_finite() && p.c[2].is_finite()))
        {
            return None;
        }
        Some((pts, w))
    }
}

fn marker(prims: &[Prim], pos: usize) -> Option<bool> {
    match prims.get(pos)? {
        Prim::Word(w) if w == "nubs" => Some(false),
        Prim::Word(w) if w == "nurbs" => Some(true),
        _ => None,
    }
}

/// A curve block at `pos`, with the index after it.
pub fn curve_block(prims: &[Prim], pos: usize, scale: f64) -> Option<(NurbsCurve<f64>, usize)> {
    let rational = marker(prims, pos)?;
    let mut rd = Rd {
        p: prims,
        i: pos + 1,
    };
    let degree = rd.int().filter(|d| (1..=MAX_DEGREE).contains(d))?;
    rd.tag()?;
    let n = rd.int()?;
    let (knots, poles) = rd.knots(n, degree)?;
    let (pts, w) = rd.poles(poles, rational, scale)?;
    let curve = NurbsCurve::new(degree as usize, pts, w, KnotVector::new(knots).ok()?).ok()?;
    Some((curve, rd.i))
}

/// A surface block at `pos`, with the index after it.
pub fn surface_block(prims: &[Prim], pos: usize, scale: f64) -> Option<(NurbsSurface<f64>, usize)> {
    let rational = marker(prims, pos)?;
    let mut rd = Rd {
        p: prims,
        i: pos + 1,
    };
    let du = rd.int().filter(|d| (1..=MAX_DEGREE).contains(d))?;
    let dv = rd.int().filter(|d| (1..=MAX_DEGREE).contains(d))?;
    // An optional scope word before the closures.
    if matches!(prims.get(rd.i), Some(Prim::Word(w)) if matches!(w.as_str(), "u" | "v" | "both")) {
        rd.i += 1;
    }
    for _ in 0..4 {
        rd.tag()?;
    }
    let (nu, nv) = (rd.int()?, rd.int()?);
    let (ku, pu) = rd.knots(nu, du)?;
    let (kv, pv) = rd.knots(nv, dv)?;
    let total = pu.checked_mul(pv).filter(|t| *t <= MAX_SURFACE_POLES)?;
    let (flat, wf) = rd.poles(total, rational, scale)?;
    // The stream runs v outermost with u fastest; the net is u-major.
    let mut pts = Vec::with_capacity(total);
    let mut weights = Vec::with_capacity(total);
    for u in 0..pu {
        for v in 0..pv {
            pts.push(flat[v * pu + u]);
            weights.push(wf[v * pu + u]);
        }
    }
    let surface = NurbsSurface {
        degree_u: du as usize,
        degree_v: dv as usize,
        control_points: pts,
        weights,
        count_u: pu,
        count_v: pv,
        knots_u: KnotVector::new(ku).ok()?,
        knots_v: KnotVector::new(kv).ok()?,
    };
    surface.validate().ok()?;
    Some((surface, rd.i))
}

/// The solved surface of a spline record's scope: its last own block (its
/// first, for a compound), else the one a subtype reference leads to.
pub fn surface_cache(
    scope: &[Prim],
    scale: f64,
    table: &SubtypeTable,
    records: &[Record],
) -> Option<NurbsSurface<f64>> {
    let mut seen = Vec::new();
    let mut pending: Vec<(&[Prim], usize)> = vec![(scope, 0)];
    let mut budget = MAX_REFS;
    while let Some((prims, _)) = pending.pop() {
        let compound = prims
            .iter()
            .any(|p| matches!(p, Prim::Word(w) if w == "comp_spl_sur"));
        let marks = owned_markers(prims);
        let found = if compound {
            marks
                .iter()
                .find_map(|m| surface_block(prims, *m, scale).map(|s| s.0))
        } else {
            marks
                .iter()
                .rev()
                .find_map(|m| surface_block(prims, *m, scale).map(|s| s.0))
        };
        if found.is_some() {
            return found;
        }
        for n in references(prims).into_iter().rev() {
            if budget == 0 {
                return None;
            }
            if seen.contains(&n) {
                continue;
            }
            seen.push(n);
            budget -= 1;
            if let Some(span) = table.span(records, n) {
                pending.push((span, n));
            }
        }
    }
    None
}

/// The solved curve of an intcurve record's scope: its first own block, else
/// the one a subtype reference leads to.
pub fn curve_cache(
    scope: &[Prim],
    scale: f64,
    table: &SubtypeTable,
    records: &[Record],
) -> Option<NurbsCurve<f64>> {
    let mut seen = Vec::new();
    let mut pending: Vec<&[Prim]> = vec![scope];
    let mut budget = MAX_REFS;
    while let Some(prims) = pending.pop() {
        if let Some(c) = owned_markers(prims)
            .iter()
            .find_map(|m| curve_block(prims, *m, scale).map(|c| c.0))
        {
            return Some(c);
        }
        for n in references(prims).into_iter().rev() {
            if budget == 0 {
                return None;
            }
            if seen.contains(&n) {
                continue;
            }
            seen.push(n);
            budget -= 1;
            if let Some(span) = table.span(records, n) {
                pending.push(span);
            }
        }
    }
    None
}

/// Whether a scope names a construction by a word other than its cache.
pub fn construction_name(scope: &[Prim]) -> Option<&str> {
    match scope.first()? {
        Prim::Word(w) => Some(w),
        _ => None,
    }
}

/// The most poles the cache hands out over one stream, counting each copy: a
/// spline that many edges or faces name is read once but copied into each.
pub const MAX_HANDED_POLES: usize = 16_000_000;

/// Splines read once per record, and how many poles have been handed out.
pub struct Cache {
    table: SubtypeTable,
    scale: f64,
    curves: HashMap<i64, Option<NurbsCurve<f64>>>,
    surfaces: HashMap<i64, Option<NurbsSurface<f64>>>,
    handed: usize,
}

impl Cache {
    pub fn new(records: &[Record], scale: f64) -> Self {
        Cache {
            table: SubtypeTable::build(records),
            scale,
            curves: HashMap::new(),
            surfaces: HashMap::new(),
            handed: 0,
        }
    }

    fn pay(&mut self, poles: usize) -> bool {
        self.handed = self.handed.saturating_add(poles);
        self.handed <= MAX_HANDED_POLES
    }

    /// The B-spline stored in record `key`'s scope, in millimetres.
    pub fn curve(
        &mut self,
        key: i64,
        scope: &[Prim],
        records: &[Record],
    ) -> Option<NurbsCurve<f64>> {
        let (scale, table) = (self.scale, &self.table);
        let found = self
            .curves
            .entry(key)
            .or_insert_with(|| curve_cache(scope, scale, table, records))
            .clone()?;
        self.pay(found.control_points.len()).then_some(found)
    }

    pub fn surface(
        &mut self,
        key: i64,
        scope: &[Prim],
        records: &[Record],
    ) -> Option<NurbsSurface<f64>> {
        let (scale, table) = (self.scale, &self.table);
        let found = self
            .surfaces
            .entry(key)
            .or_insert_with(|| surface_cache(scope, scale, table, records))
            .clone()?;
        self.pay(found.control_points.len()).then_some(found)
    }
}
