//! Curves: line, arc, polyline, polycurve and NURBS curve, read into one
//! parametrised piecewise curve ([`Cv`]) that an edge, a revolution profile
//! or an extrusion profile can be cut from.
//!
//! Follows cadmpeg-codec-rhino 0.6.12 `curves.rs` (`read_line`,
//! `read_arc`, `read_circle`, `read_polyline`, `read_polycurve`,
//! `decode_inner`) and `surfaces.rs` (`read_nurbs_curve`, `read_knots`,
//! `read_poles`, `reconstruct_knots`: the stored knot vector lacks its first
//! and last knot, and the poles are stored homogeneous).
//!
//! Changes from cadmpeg: a curve is not one NURBS but the pieces the file
//! gave (a segment of a polycurve stays a line or an arc), so an arc edge
//! stays an arc; a polycurve is flattened into parts whose parameters are
//! the polycurve's; the nesting depth of a polycurve is [`MAX_DEPTH`]; and a
//! curve with a pole weight of zero, a knot vector out of order or a count
//! the remaining bytes cannot hold is refused instead of being repaired.

use super::wire::*;
use crate::common::seg::{MAX_DEGREE, Seg, chain_nurbs};
use crate::common::xf::*;
use iron_geom::nurbs::{KnotVector, NurbsCurve};

pub const LINE: Uuid = uuid(
    0x4ed7_d4db,
    0xe947,
    0x11d3,
    [0xbf, 0xe5, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const ARC: Uuid = uuid(
    0xcf33_be2a,
    0x09b4,
    0x11d4,
    [0xbf, 0xfb, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const POLYLINE: Uuid = uuid(
    0x4ed7_d4e6,
    0xe947,
    0x11d3,
    [0xbf, 0xe5, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const POLYCURVE: Uuid = uuid(
    0x4ed7_d4e0,
    0xe947,
    0x11d3,
    [0xbf, 0xe5, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const NURBS_CURVE: Uuid = uuid(
    0x4ed7_d4dd,
    0xe947,
    0x11d3,
    [0xbf, 0xe5, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);

/// How deep polycurves may nest.
pub const MAX_DEPTH: usize = 8;
/// The most points, segments or poles one curve may have.
pub const MAX_ITEMS: usize = 1 << 22;

/// One piece of a curve, in its own parameter: a fraction `0..=1` along it.
#[derive(Debug, Clone)]
pub enum Prim {
    Line {
        a: P3,
        b: P3,
    },
    /// `c + ex cos t + ey sin t` for `t` from `a0` to `a1`.
    Arc {
        c: P3,
        ex: P3,
        ey: P3,
        a0: f64,
        a1: f64,
    },
    Nurbs(NurbsCurve<f64>),
}

/// A piece over the parameters `t0..t1` of the whole curve.
#[derive(Debug, Clone)]
pub struct Part {
    pub t0: f64,
    pub t1: f64,
    pub prim: Prim,
}

/// A curve in space: consecutive parts with increasing parameters.
#[derive(Debug, Clone)]
pub struct Cv {
    pub parts: Vec<Part>,
}

impl Prim {
    /// The piece between the fractions `f0` and `f1` (either way round).
    fn seg(&self, f0: f64, f1: f64) -> Option<Seg> {
        match self {
            Prim::Line { a, b } => Some(Seg::Line {
                a: lerp(*a, *b, f0),
                b: lerp(*a, *b, f1),
            }),
            Prim::Arc { c, ex, ey, a0, a1 } => Some(Seg::Arc {
                c: *c,
                ex: *ex,
                ey: *ey,
                t0: a0 + (a1 - a0) * f0,
                t1: a0 + (a1 - a0) * f1,
            }),
            Prim::Nurbs(n) => {
                let (d0, d1) = n.domain();
                if f0 <= 1e-12 && f1 >= 1.0 - 1e-12 {
                    return Some(Seg::Nurbs(n.clone()));
                }
                let (lo, hi) = (f0.min(f1), f0.max(f1));
                let part =
                    crate::brep::geom::trim_nurbs(n, d0 + (d1 - d0) * lo, d0 + (d1 - d0) * hi)?;
                let part = if f1 < f0 {
                    Seg::Nurbs(part).reversed()
                } else {
                    Seg::Nurbs(part)
                };
                Some(part)
            }
        }
    }

    fn at(&self, f: f64) -> P3 {
        match self {
            Prim::Line { a, b } => lerp(*a, *b, f),
            Prim::Arc { c, ex, ey, a0, a1 } => {
                let t = a0 + (a1 - a0) * f;
                add(*c, add(scl(*ex, t.cos()), scl(*ey, t.sin())))
            }
            Prim::Nurbs(n) => {
                let (d0, d1) = n.domain();
                p3(n.evaluate(d0 + (d1 - d0) * f))
            }
        }
    }
}

impl Cv {
    /// The parameter interval.
    pub fn domain(&self) -> [f64; 2] {
        match (self.parts.first(), self.parts.last()) {
            (Some(a), Some(b)) => [a.t0, b.t1],
            _ => [0.0, 0.0],
        }
    }

    /// A point at a parameter, clamped to the domain.
    pub fn eval(&self, t: f64) -> Option<P3> {
        let i = self
            .parts
            .partition_point(|p| p.t1 < t)
            .min(self.parts.len().checked_sub(1)?);
        let p = self.parts.get(i)?;
        let w = p.t1 - p.t0;
        let f = if w > 0.0 {
            ((t - p.t0) / w).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let q = p.prim.at(f);
        finite(q).then_some(q)
    }

    /// The pieces of the curve between two parameters, in order.
    pub fn segs(&self, t0: f64, t1: f64) -> Option<Vec<Seg>> {
        let [d0, d1] = self.domain();
        let (lo, hi) = (t0.clamp(d0, d1), t1.clamp(d0, d1));
        if !(hi > lo) {
            return None;
        }
        let mut out = Vec::new();
        for p in &self.parts {
            if p.t1 <= lo || p.t0 >= hi {
                continue;
            }
            let w = p.t1 - p.t0;
            if !(w > 0.0) {
                continue;
            }
            let f0 = ((lo.max(p.t0) - p.t0) / w).clamp(0.0, 1.0);
            let f1 = ((hi.min(p.t1) - p.t0) / w).clamp(0.0, 1.0);
            if f1 - f0 > 1e-12 {
                out.push(p.prim.seg(f0, f1)?);
            }
        }
        (!out.is_empty()).then_some(out)
    }

    /// The whole curve as segments.
    pub fn all_segs(&self) -> Option<Vec<Seg>> {
        let [d0, d1] = self.domain();
        self.segs(d0, d1)
    }

    /// The curve between two parameters as one B-rep segment (a polyline
    /// approximation when it has several pieces).
    pub fn trimmed(&self, t0: f64, t1: f64) -> Option<Seg> {
        let segs = self.segs(t0, t1)?;
        match segs.as_slice() {
            [one] => Some(one.clone()),
            _ => chain_nurbs(&segs).map(Seg::Nurbs),
        }
    }
}

fn one(prim: Prim, domain: [f64; 2]) -> Cv {
    Cv {
        parts: vec![Part {
            t0: domain[0],
            t1: domain[1],
            prim,
        }],
    }
}

fn major1(rd: &mut Rd<'_>, what: &str) -> R<u8> {
    let (major, minor) = packed(rd)?;
    if major != 1 {
        return Err(format!("unsupported {what} version {major}.{minor}"));
    }
    Ok(minor)
}

fn scaled(p: P3, s: f64) -> P3 {
    scl(p, s)
}

/// A curve, from the class wrapper at `start`. Returns the curve and where
/// the wrapper ends.
pub fn read_wrapped(env: &Env<'_>, start: usize, end: usize, depth: usize) -> R<(Cv, usize)> {
    let (class, next) = class_at(env.data, start, end, env.ar)?;
    Ok((decode(env, &class, depth)?, next))
}

/// A curve from its class.
pub fn decode(env: &Env<'_>, class: &Class, depth: usize) -> R<Cv> {
    if depth > MAX_DEPTH {
        return Err("curves nest too deeply".into());
    }
    let mut rd = Rd::new(env.data, class.data.clone())?;
    let s = env.scale;
    if class.id == LINE {
        major1(&mut rd, "line")?;
        let a = scaled(rd.point()?, s);
        let b = scaled(rd.point()?, s);
        let dom = rd.interval()?;
        let dim = rd.i32()?;
        if !(dim == 2 || dim == 3) || dist(a, b) <= 0.0 || dom[0] >= dom[1] {
            return Err("an invalid line".into());
        }
        Ok(one(Prim::Line { a, b }, dom))
    } else if class.id == ARC {
        major1(&mut rd, "arc")?;
        let origin = rd.point()?;
        let x = rd.point()?;
        let y = rd.point()?;
        let z = rd.point()?;
        rd.skip(32)?;
        let radius = rd.f64()?;
        rd.skip(72)?;
        let angle = rd.interval()?;
        let dom = rd.interval()?;
        let _dim = rd.i32()?;
        let delta = angle[1] - angle[0];
        if !(radius > 0.0)
            || dom[0] >= dom[1]
            || !(delta > 0.0)
            || delta > std::f64::consts::TAU + 1e-9
        {
            return Err("an invalid arc".into());
        }
        let (x, y) = (
            unit(x).ok_or("an arc with no x axis")?,
            unit(y).ok_or("an arc with no y axis")?,
        );
        // The plane's own handedness: a plane whose axes oppose its normal
        // is a mirror, which the arc cannot be.
        if dot(cross(x, y), z) < 0.0 {
            return Err("an arc whose plane axes are left-handed".into());
        }
        let r = radius * s;
        Ok(one(
            Prim::Arc {
                c: scaled(origin, s),
                ex: scl(x, r),
                ey: scl(y, r),
                a0: angle[0],
                a1: angle[1],
            },
            dom,
        ))
    } else if class.id == POLYLINE {
        major1(&mut rd, "polyline")?;
        let n = rd.count(24, MAX_ITEMS)?;
        if n < 2 {
            return Err("a polyline needs two points".into());
        }
        let mut pts = Vec::with_capacity(n);
        for _ in 0..n {
            pts.push(scaled(rd.point()?, s));
        }
        let m = rd.count(8, MAX_ITEMS)?;
        if m != n {
            return Err("a polyline's parameters do not match its points".into());
        }
        let mut ts = Vec::with_capacity(n);
        for _ in 0..n {
            let t = rd.f64()?;
            if ts.last().is_some_and(|l| t <= *l) {
                return Err("polyline parameters do not increase".into());
            }
            ts.push(t);
        }
        let dim = rd.i32()?;
        if dim != 2 && dim != 3 {
            return Err("a polyline of bad dimension".into());
        }
        let mut parts = Vec::with_capacity(n - 1);
        for i in 0..n - 1 {
            parts.push(Part {
                t0: ts[i],
                t1: ts[i + 1],
                prim: Prim::Line {
                    a: pts[i],
                    b: pts[i + 1],
                },
            });
        }
        Ok(Cv { parts })
    } else if class.id == POLYCURVE {
        let (params, kids) = polycurve(env, &mut rd, depth)?;
        let mut parts = Vec::new();
        for (i, child) in kids.into_iter().enumerate() {
            let [c0, c1] = child.domain();
            let w = c1 - c0;
            let (p0, p1) = (params[i], params[i + 1]);
            for part in child.parts {
                parts.push(Part {
                    t0: p0 + (part.t0 - c0) / w * (p1 - p0),
                    t1: p0 + (part.t1 - c0) / w * (p1 - p0),
                    prim: part.prim,
                });
                if parts.len() > MAX_ITEMS {
                    return Err("a polycurve with too many parts".into());
                }
            }
        }
        Ok(Cv { parts })
    } else if class.id == NURBS_CURVE {
        let n = read_nurbs(&mut rd, s)?;
        let (d0, d1) = n.domain();
        Ok(one(Prim::Nurbs(n), [d0, d1]))
    } else {
        Err("an unsupported curve class".into())
    }
}

/// The parameters and the children of a polycurve's payload, each child a
/// curve of its own.
fn polycurve(env: &Env<'_>, rd: &mut Rd<'_>, depth: usize) -> R<(Vec<f64>, Vec<Cv>)> {
    major1(rd, "polycurve")?;
    let n = rd.count(8, MAX_ITEMS)?;
    if n == 0 {
        return Err("a polycurve with no segments".into());
    }
    rd.skip(8 + 48)?;
    let m = rd.count(8, MAX_ITEMS)?;
    if m != n + 1 {
        return Err("a polycurve's parameters do not match its segments".into());
    }
    let mut ts = Vec::with_capacity(m);
    for _ in 0..m {
        let t = rd.f64()?;
        if ts.last().is_some_and(|l| t <= *l) {
            return Err("polycurve parameters do not increase".into());
        }
        ts.push(t);
    }
    let mut kids = Vec::with_capacity(n);
    for _ in 0..n {
        let (child, next) = read_wrapped(env, rd.pos(), rd.end(), depth + 1)?;
        rd.skip(next - rd.pos())?;
        let [c0, c1] = child.domain();
        if !(c1 > c0) {
            return Err("a polycurve segment with no extent".into());
        }
        kids.push(child);
    }
    Ok((ts, kids))
}

/// The closed or open boundaries of a polycurve, each a curve of its own
/// (an extrusion's profiles).
pub fn polycurve_children(env: &Env<'_>, class: &Class) -> R<Vec<Cv>> {
    if class.id != POLYCURVE {
        return Err("the profiles are not a polycurve".into());
    }
    let mut rd = Rd::new(env.data, class.data.clone())?;
    polycurve(env, &mut rd, 0).map(|(_, kids)| kids)
}

/// The stored knots without their first and last, as the archive keeps them.
pub fn read_knots(rd: &mut Rd<'_>, n: usize) -> R<Vec<f64>> {
    let mut v = Vec::with_capacity(n);
    for _ in 0..n {
        let k = rd.f64()?;
        if v.last().is_some_and(|l| k < *l) {
            return Err("knots decrease".into());
        }
        v.push(k);
    }
    Ok(v)
}

/// The full knot vector from the stored one: the first and last knot the
/// archive leaves out, put back (cadmpeg `reconstruct_knots`).
pub fn full_knots(stored: &[f64], order: usize, cv: usize) -> R<Vec<f64>> {
    let m = stored.len();
    if m != order + cv - 2 || order < 2 || cv < order {
        return Err("knot reconstruction input is invalid".into());
    }
    if !(stored[order - 2] < stored[cv - 1]) {
        return Err("a knot vector whose domain is empty".into());
    }
    let k = |i: usize| stored.get(i).copied().unwrap_or(0.0);
    let mut start = k(0);
    if order > 2 && cv >= 2 * order - 2 && cv >= 6 && k(0) < k(order - 2) {
        start = k(0) - (k(cv - order + 1) - k(cv - order));
    }
    let mut end = k(m - 1);
    if order > 2 && cv >= 2 * order - 2 && cv >= 6 && k(cv - 1) < k(m - 1) {
        end = k(m - 1) + (k(order + 1) - k(order));
    }
    if !(start.is_finite() && end.is_finite()) || start > k(0) || end < k(m - 1) {
        return Err("reconstructed knots are invalid".into());
    }
    let mut out = Vec::with_capacity(m + 2);
    out.push(start);
    out.extend_from_slice(stored);
    out.push(end);
    Ok(out)
}

/// A NURBS curve of the archive, with its coordinates scaled.
pub fn read_nurbs(rd: &mut Rd<'_>, scale: f64) -> R<NurbsCurve<f64>> {
    major1(rd, "NURBS curve")?;
    let dim = rd.i32()?;
    let rational = rd.i32()?;
    let order = rd.i32()?;
    let cv = rd.i32()?;
    rd.skip(8 + 48)?;
    if !(2..=3).contains(&dim) || !(rational == 0 || rational == 1) {
        return Err("an invalid NURBS curve header".into());
    }
    let (order, cv) = match (usize::try_from(order), usize::try_from(cv)) {
        (Ok(o), Ok(c)) if (2..=MAX_DEGREE + 1).contains(&o) && (o..=MAX_ITEMS).contains(&c) => {
            (o, c)
        }
        _ => return Err("an invalid NURBS curve order or pole count".into()),
    };
    let nk = rd.count(8, MAX_ITEMS)?;
    if nk != order + cv - 2 {
        return Err("a NURBS curve's knot count does not match".into());
    }
    let stored = read_knots(rd, nk)?;
    let full = full_knots(&stored, order, cv)?;
    let ncv = rd.count(((dim + rational) * 8) as usize, MAX_ITEMS)?;
    if ncv != cv {
        return Err("a NURBS curve's pole count does not match".into());
    }
    let mut pts = Vec::with_capacity(cv);
    let mut weights = Vec::with_capacity(cv);
    for _ in 0..cv {
        let x = rd.f64()?;
        let y = rd.f64()?;
        let z = if dim == 3 { rd.f64()? } else { 0.0 };
        let w = if rational == 1 { rd.f64()? } else { 1.0 };
        if w == 0.0 {
            return Err("a NURBS pole of zero weight".into());
        }
        let p = scl([x, y, z], scale / w);
        if !finite(p) {
            return Err("a NURBS pole that is not finite".into());
        }
        pts.push(vec3(p));
        weights.push(w);
    }
    NurbsCurve::new(
        order - 1,
        pts,
        weights,
        KnotVector::new(full).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())
}
