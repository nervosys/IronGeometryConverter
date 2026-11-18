//! Curve segments: the one curve vocabulary the IGES reader works in.
//!
//! Every IGES curve entity (line, arc, conic, copious data, spline, B-spline,
//! composite) is read into a [`Chain`] of [`Seg`]s in model space, joined end
//! to end. A chain is what trimming loops, ruled surfaces and the B-rep's
//! edges are made from.
//!
//! Follows cadmpeg-codec-iges 0.6.12 `entities/curve_conversion` (curves as
//! rational B-splines) and `entities/conics.rs` (arcs as rational quadratics).
//! Changes: arcs and ellipses stay arcs (the B-rep has circles) and become
//! NURBS only where an exact ellipse or a rational form is needed; no
//! tolerance bookkeeping.

use super::xf::*;
use iron_core::Vec3;
use iron_geom::brep::Curve;
use iron_geom::nurbs::{KnotVector, NurbsCurve};
use std::f64::consts::{FRAC_PI_2, TAU};

/// The highest spline degree read; CAD systems stay far below it and the cap
/// keeps a declared degree from sizing a knot vector before validation can
/// reject it.
pub const MAX_DEGREE: usize = 32;

/// A connected run of segments.
pub type Chain = Vec<Seg>;

#[derive(Debug, Clone, PartialEq)]
pub enum Seg {
    Line {
        a: P3,
        b: P3,
    },
    /// `c + ex cos t + ey sin t` for `t` from `t0` to `t1` (either way round).
    Arc {
        c: P3,
        ex: P3,
        ey: P3,
        t0: f64,
        t1: f64,
    },
    Nurbs(NurbsCurve<f64>),
}

impl Seg {
    pub fn start(&self) -> P3 {
        self.at(0.0)
    }

    pub fn end(&self) -> P3 {
        self.at(1.0)
    }

    /// The point a fraction `f` of the way along the parameter range.
    pub fn at(&self, f: f64) -> P3 {
        match self {
            Seg::Line { a, b } => lerp(*a, *b, f),
            Seg::Arc { c, ex, ey, t0, t1 } => {
                let t = t0 + (t1 - t0) * f;
                add(*c, add(scl(*ex, t.cos()), scl(*ey, t.sin())))
            }
            Seg::Nurbs(n) => {
                let (lo, hi) = n.domain();
                p3(n.evaluate(lo + (hi - lo) * f))
            }
        }
    }

    pub fn reversed(&self) -> Seg {
        match self {
            Seg::Line { a, b } => Seg::Line { a: *b, b: *a },
            Seg::Arc { c, ex, ey, t0, t1 } => Seg::Arc {
                c: *c,
                ex: *ex,
                ey: *ey,
                t0: *t1,
                t1: *t0,
            },
            Seg::Nurbs(n) => {
                let mut r = n.clone();
                reverse_nurbs(&mut r);
                Seg::Nurbs(r)
            }
        }
    }

    /// The segment under `m`. Exact for the rigid motions and uniform scales
    /// IGES allows; a general affine map is applied to the defining points.
    pub fn transformed(&self, m: &Xf) -> Seg {
        if m.is_identity() {
            return self.clone();
        }
        match self {
            Seg::Line { a, b } => Seg::Line {
                a: m.point(*a),
                b: m.point(*b),
            },
            Seg::Arc { c, ex, ey, t0, t1 } => Seg::Arc {
                c: m.point(*c),
                ex: m.vector(*ex),
                ey: m.vector(*ey),
                t0: *t0,
                t1: *t1,
            },
            Seg::Nurbs(n) => {
                let mut t = n.clone();
                for p in &mut t.control_points {
                    *p = vec3(m.point(p3(*p)));
                }
                Seg::Nurbs(t)
            }
        }
    }

    /// Points along the segment, `n + 1` of them (more for a spline).
    pub fn sample(&self, n: usize) -> Vec<P3> {
        let n = n.clamp(1, 4096);
        match self {
            Seg::Line { a, b } => vec![*a, *b],
            Seg::Arc { t0, t1, .. } => {
                let k = (((t1 - t0).abs() / (FRAC_PI_2 / 8.0)).ceil() as usize).clamp(2, n.max(2));
                (0..=k).map(|i| self.at(i as f64 / k as f64)).collect()
            }
            Seg::Nurbs(c) => {
                let k = (c.control_points.len() * 4).clamp(8, n.max(8));
                (0..=k).map(|i| self.at(i as f64 / k as f64)).collect()
            }
        }
    }

    pub fn is_degenerate(&self, eps: f64) -> bool {
        match self {
            Seg::Line { a, b } => dist(*a, *b) <= eps,
            Seg::Arc { ex, ey, t0, t1, .. } => {
                (t1 - t0).abs() <= 1e-12 || (len(*ex) <= eps && len(*ey) <= eps)
            }
            Seg::Nurbs(c) => {
                let first = c.control_points.first().copied();
                c.control_points
                    .iter()
                    .all(|p| first.is_some_and(|f| (*p - f).length() <= eps))
            }
        }
    }

    /// The B-rep curve for this segment run from `start` to `end`.
    pub fn to_curve(&self) -> Curve<f64> {
        match self {
            Seg::Line { a, b } => Curve::Line {
                start: vec3(*a),
                end: vec3(*b),
            },
            Seg::Arc { c, ex, ey, t0, t1 } => {
                let (lx, ly) = (len(*ex), len(*ey));
                let circular = lx > 0.0
                    && (lx - ly).abs() <= 1e-6 * lx
                    && dot(*ex, *ey).abs() <= 1e-6 * lx * ly;
                let sweep = t1 - t0;
                if circular && sweep.is_finite() {
                    // Counter-clockwise about the stored axis, as the tessellator
                    // takes an arc to run: a clockwise arc has the axis reversed.
                    let mut axis = unit(cross(*ex, *ey)).unwrap_or([0.0, 0.0, 1.0]);
                    if sweep < 0.0 {
                        axis = scl(axis, -1.0);
                    }
                    let n = vec3(axis);
                    let u = n.any_perpendicular();
                    let v = n.cross(u);
                    let start = vec3(self.start());
                    let end = vec3(self.end());
                    let centre = vec3(*c);
                    let angle = |p: Vec3<f64>| {
                        let d = p - centre;
                        d.dot(v).atan2(d.dot(u))
                    };
                    let a0 = angle(start);
                    let full = sweep.abs() >= TAU - 1e-9;
                    let span = if full {
                        TAU
                    } else {
                        (angle(end) - a0).rem_euclid(TAU)
                    };
                    return Curve::Circle {
                        centre,
                        axis: n,
                        radius: lx,
                        range: (a0, a0 + span),
                    };
                }
                match self.nurbs() {
                    Some(n) => Curve::Nurbs(n),
                    None => Curve::Line {
                        start: vec3(self.start()),
                        end: vec3(self.end()),
                    },
                }
            }
            Seg::Nurbs(n) => Curve::Nurbs(n.clone()),
        }
    }

    /// This segment as one NURBS curve.
    pub fn nurbs(&self) -> Option<NurbsCurve<f64>> {
        match self {
            Seg::Line { a, b } => polyline_nurbs(&[*a, *b]),
            Seg::Arc { c, ex, ey, t0, t1 } => arc_nurbs(*c, *ex, *ey, *t0, t1 - t0),
            Seg::Nurbs(n) => Some(n.clone()),
        }
    }
}

/// Order a chain so each segment starts where the last ended, reversing
/// segments written the other way round.
pub fn orient_chain(chain: &mut Chain) {
    if chain.len() < 2 {
        return;
    }
    // The first segment: reverse it when its start, not its end, touches the
    // second.
    let ends = |s: &Seg| [s.start(), s.end()];
    let (f, s) = (ends(&chain[0]), ends(&chain[1]));
    let gap = |p: P3| s.iter().map(|q| dist(p, *q)).fold(f64::MAX, f64::min);
    if gap(f[0]) < gap(f[1]) {
        chain[0] = chain[0].reversed();
    }
    for i in 1..chain.len() {
        let prev_end = chain[i - 1].end();
        if dist(prev_end, chain[i].end()) < dist(prev_end, chain[i].start()) {
            chain[i] = chain[i].reversed();
        }
    }
}

/// The chain run backwards.
pub fn reverse_chain(chain: &Chain) -> Chain {
    chain.iter().rev().map(Seg::reversed).collect()
}

/// A degree-1 NURBS through `pts`, parametrised by point index.
pub fn polyline_nurbs(pts: &[P3]) -> Option<NurbsCurve<f64>> {
    if pts.len() < 2 || pts.iter().any(|p| !finite(*p)) {
        return None;
    }
    let n = pts.len();
    let mut knots = vec![0.0];
    knots.extend((0..n).map(|i| i as f64));
    knots.push((n - 1) as f64);
    NurbsCurve::new(
        1,
        pts.iter().map(|p| vec3(*p)).collect(),
        vec![1.0; n],
        KnotVector::new(knots).ok()?,
    )
    .ok()
}

/// An elliptical arc as a rational quadratic NURBS: exact.
pub fn arc_nurbs(c: P3, ex: P3, ey: P3, t0: f64, sweep: f64) -> Option<NurbsCurve<f64>> {
    if !sweep.is_finite() || !t0.is_finite() || !finite(c) || !finite(ex) || !finite(ey) {
        return None;
    }
    let sweep = sweep.clamp(-TAU, TAU);
    if sweep.abs() < 1e-12 {
        return None;
    }
    let arcs = ((sweep.abs() / FRAC_PI_2).ceil() as usize).clamp(1, 4);
    let step = sweep / arcs as f64;
    let w = (step / 2.0).cos();
    let point = |t: f64, k: f64| add(c, scl(add(scl(ex, t.cos()), scl(ey, t.sin())), k));
    let mut pts = vec![vec3(point(t0, 1.0))];
    let mut weights = vec![1.0];
    for i in 0..arcs {
        let t = t0 + step * i as f64;
        pts.push(vec3(point(t + step / 2.0, 1.0 / w)));
        weights.push(w);
        pts.push(vec3(point(t + step, 1.0)));
        weights.push(1.0);
    }
    let mut knots = vec![0.0; 3];
    for i in 1..arcs {
        knots.extend([i as f64, i as f64]);
    }
    knots.extend(vec![arcs as f64; 3]);
    NurbsCurve::new(2, pts, weights, KnotVector::new(knots).ok()?).ok()
}

pub fn reverse_nurbs(c: &mut NurbsCurve<f64>) {
    c.control_points.reverse();
    c.weights.reverse();
    let lo = c.knots.values.first().copied().unwrap_or(0.0);
    let hi = c.knots.values.last().copied().unwrap_or(0.0);
    c.knots.values = c.knots.values.iter().rev().map(|k| lo + hi - k).collect();
}

/// The whole chain as one NURBS: exact for one segment, otherwise a dense
/// polyline (degree 1), which is as good as any sampling and joins without
/// degree elevation.
pub fn chain_nurbs(chain: &Chain) -> Option<NurbsCurve<f64>> {
    match chain.as_slice() {
        [] => None,
        [one] => one.nurbs(),
        _ => polyline_nurbs(&chain_points(chain, 64)),
    }
}

/// A dense polyline of a chain, without repeated joint points.
pub fn chain_points(chain: &Chain, per_seg: usize) -> Vec<P3> {
    let mut out: Vec<P3> = Vec::new();
    for s in chain {
        for p in s.sample(per_seg) {
            if out.last().is_none_or(|l| dist(*l, p) > 0.0) {
                out.push(p);
            }
        }
    }
    out
}

/// A Bezier segment of the given control points.
pub fn bezier_nurbs(pts: &[P3]) -> Option<NurbsCurve<f64>> {
    let degree = pts.len().checked_sub(1)?;
    if degree == 0 || degree > MAX_DEGREE || pts.iter().any(|p| !finite(*p)) {
        return None;
    }
    let mut knots = vec![0.0; degree + 1];
    knots.extend(vec![1.0; degree + 1]);
    NurbsCurve::new(
        degree,
        pts.iter().map(|p| vec3(*p)).collect(),
        vec![1.0; pts.len()],
        KnotVector::new(knots).ok()?,
    )
    .ok()
}

/// Bernstein control values of the polynomial `c[0] + c[1] u + .. + c[d] u^d`
/// on `u` in `[0, 1]` (coefficients already scaled by the interval's width).
pub fn power_to_bezier(c: &[f64]) -> Vec<f64> {
    let d = c.len().saturating_sub(1);
    let binom = |n: usize, k: usize| -> f64 {
        let mut r = 1.0;
        for i in 0..k {
            r = r * (n - i) as f64 / (i + 1) as f64;
        }
        r
    };
    (0..=d)
        .map(|k| {
            (0..=k)
                .map(|i| binom(k, i) / binom(d, i) * c[i])
                .sum::<f64>()
        })
        .collect()
}
