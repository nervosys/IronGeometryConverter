//! Reading IGES geometry entities: transformations, curves and surfaces.
//!
//! Follows cadmpeg-codec-iges 0.6.12:
//!
//! - `entities/geometry.rs`: 100 arc, 110 line, 116 point, 123 direction and
//!   124 transformation (chained through the Directory's matrix pointer);
//! - `entities/conics.rs`: 104 conic arcs;
//! - `entities/copious.rs`: 106 copious data;
//! - `entities/composite.rs`: 102 composite curve;
//! - `entities/splines.rs`: 112 parametric spline curve, 114 parametric
//!   spline surface;
//! - `entities/nurbs_controls.rs`: 126 and 128 rational B-splines;
//! - `entities/surfaces.rs`, `entities/analytic_surfaces.rs`: 108, 118, 120,
//!   122, 190-198 and 140 offset surface.
//!
//! Changes from cadmpeg:
//!
//! - Results are the engine's own types ([`Seg`] chains, [`SurfDef`]), in
//!   millimetres-ready model space with the transformation already applied.
//! - A pointer cycle or an over-deep chain is cut by a depth limit and a
//!   per-file work budget, and counted in the notes; it is never an error
//!   for the file.
//! - Declared counts never size an allocation: each is checked against the
//!   record's own length first. Spline degrees are capped at
//!   [`MAX_DEGREE`], the same guard the STEP reader uses.
//! - The 124 orthonormality check uses the resolution of the digits written
//!   (see [`super::xf::matrix_from`]).
//! - 104 hyperbolas and parabolas, 130 offset curves and the 410 views are not
//!   read; they are counted in the notes.

use super::lex::{DirEntry, IgesFile, Record};
use super::seg::*;
use super::surf::*;
use super::xf::*;
use iron_geom::brep::Surface;
use iron_geom::nurbs::{KnotVector, NurbsCurve, NurbsSurface};
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::TAU;
use std::rc::Rc;

/// The deepest chain of entity references followed.
const MAX_DEPTH: u32 = 24;
/// How many entity visits one file may cost.
const WORK_BUDGET: u64 = 4_000_000;
/// The most knots, poles or points one entity may declare.
const MAX_ITEMS: usize = 4_000_000;

pub struct Reader<'a> {
    pub file: &'a IgesFile,
    recs: HashMap<usize, Option<Rc<Record>>>,
    xfs: HashMap<usize, Option<Xf>>,
    /// What was skipped or approximated, with how often.
    pub notes: BTreeMap<String, usize>,
    work: u64,
}

impl<'a> Reader<'a> {
    pub fn new(file: &'a IgesFile) -> Self {
        Reader {
            file,
            recs: HashMap::new(),
            xfs: HashMap::new(),
            notes: BTreeMap::new(),
            work: WORK_BUDGET,
        }
    }

    pub fn note(&mut self, text: impl Into<String>) {
        *self.notes.entry(text.into()).or_default() += 1;
    }

    pub fn record(&mut self, idx: usize) -> Option<Rc<Record>> {
        if let Some(r) = self.recs.get(&idx) {
            return r.clone();
        }
        let r = self.file.record(idx).map(Rc::new);
        self.recs.insert(idx, r.clone());
        r
    }

    /// The entry, its record and the work check for a DE pointer.
    pub fn entity(&mut self, de: i64) -> Option<(usize, DirEntry, Rc<Record>)> {
        if self.work == 0 {
            self.note("work budget exhausted: the rest of the file was not followed");
            return None;
        }
        self.work -= 1;
        let (idx, e) = self.file.entry(de)?;
        let e = e.clone();
        let rec = self.record(idx)?;
        if rec.bad {
            self.note(format!("entity type {} has an unreadable field", e.kind));
        }
        Some((idx, e, rec))
    }

    // ---- transformations -------------------------------------------------

    /// The matrix of the 124 at `de`, with its own chain applied.
    pub fn matrix_at(&mut self, de: i64, depth: u32) -> Option<Xf> {
        if depth > MAX_DEPTH {
            self.note("a transformation chain is too deep or cyclic");
            return None;
        }
        let (idx, e) = self.file.entry(de).map(|(i, e)| (i, e.clone()))?;
        if let Some(m) = self.xfs.get(&idx) {
            return *m;
        }
        let result = (|| {
            if e.kind != 124 {
                self.note(format!(
                    "a transformation pointer names entity type {}, not 124",
                    e.kind
                ));
                return None;
            }
            if !matches!(e.form, -1..=1) {
                self.note(format!(
                    "transformation form {} (a coordinate-system matrix) is not read",
                    e.form
                ));
                return None;
            }
            let rec = self.record(idx)?;
            let values: Vec<f64> = (0..12).map_while(|i| rec.real(i)).collect();
            let res: Vec<f64> = (0..12).map(|i| rec.res(i)).collect();
            let local = match matrix_from(&values, &res) {
                Ok(m) => m,
                Err(MatrixError::NotOrthonormal { .. }) => {
                    self.note("a 124 transformation is not orthonormal to the precision it was written with");
                    return None;
                }
                Err(_) => {
                    self.note("a 124 transformation is incomplete");
                    return None;
                }
            };
            if e.transform != 0 {
                let outer = self.matrix_at(e.transform, depth + 1)?;
                Some(outer.after(&local))
            } else {
                Some(local)
            }
        })();
        if depth == 0 || result.is_some() {
            self.xfs.insert(idx, result);
        }
        result
    }

    /// The matrix in the entry's own transformation field.
    pub fn own_xf(&mut self, e: &DirEntry) -> Option<Xf> {
        if e.transform > 0 {
            self.matrix_at(e.transform, 0)
        } else {
            Some(Xf::IDENTITY)
        }
    }

    /// A 116 point, in model space under `parent`.
    pub fn point_at(&mut self, de: i64, parent: &Xf) -> Option<P3> {
        let (_, e, rec) = self.entity(de)?;
        if e.kind != 116 {
            return None;
        }
        let xf = parent.after(&self.own_xf(&e)?);
        Some(xf.point(rec.point(0)?))
    }

    /// A 123 direction, rotated by `parent`.
    pub fn direction_at(&mut self, de: i64, parent: &Xf) -> Option<P3> {
        let (_, e, rec) = self.entity(de)?;
        if e.kind != 123 {
            return None;
        }
        let xf = parent.after(&self.own_xf(&e)?);
        unit(xf.vector(rec.point(0)?))
    }

    // ---- curves ------------------------------------------------------------

    /// The curve at `de` as a chain in model space.
    pub fn curve(&mut self, de: i64, parent: &Xf, depth: u32) -> Option<Chain> {
        if depth > MAX_DEPTH {
            self.note("a curve reference chain is too deep or cyclic");
            return None;
        }
        let (_, e, rec) = self.entity(de)?;
        let own = self.own_xf(&e);
        let Some(own) = own else {
            self.note(format!(
                "a type {} curve was skipped because its transformation was refused",
                e.kind
            ));
            return None;
        };
        let xf = parent.after(&own);
        let local: Option<Chain> = match e.kind {
            100 => arc_100(&rec),
            102 => return self.composite(&rec, &xf, depth),
            104 => conic_104(&rec, &e),
            106 => copious_106(&rec, &e),
            110 => line_110(&rec),
            112 => spline_112(&rec),
            126 => nurbs_126(&rec).map(|n| vec![Seg::Nurbs(n)]),
            130 => {
                self.note("130 offset curves are not read");
                None
            }
            kind => {
                self.note(format!(
                    "entity type {kind} is not a curve this reader follows"
                ));
                None
            }
        };
        let chain = local?;
        // Charge the work for what was built, so a file that names one big
        // curve a million times is cut off.
        let cost = chain
            .iter()
            .map(|s| match s {
                Seg::Nurbs(n) => 1 + n.control_points.len() as u64 / 8,
                _ => 1,
            })
            .sum::<u64>();
        self.work = self.work.saturating_sub(cost);
        let mut out: Chain = chain.iter().map(|s| s.transformed(&xf)).collect();
        out.retain(|s| match s {
            Seg::Line { a, b } => finite(*a) && finite(*b),
            _ => true,
        });
        if out.is_empty() { None } else { Some(out) }
    }

    fn composite(&mut self, rec: &Record, xf: &Xf, depth: u32) -> Option<Chain> {
        let n = rec.int(0)?;
        if n < 1 {
            return None;
        }
        let n = (n as usize).min(rec.len().saturating_sub(1));
        let mut chain: Chain = Vec::new();
        for i in 0..n {
            let de = rec.int(1 + i)?;
            // A member that cannot be read leaves a hole: the loop would not
            // close, so the whole composite is refused.
            let sub = self.curve(de, xf, depth + 1)?;
            chain.extend(sub);
            if chain.len() > MAX_ITEMS {
                return None;
            }
        }
        orient_chain(&mut chain);
        Some(chain)
    }

    /// A curve written in a surface's parameter space, carried into model
    /// space through the surface.
    pub fn parametric_curve(&mut self, de: i64, surf: &SurfDef, depth: u32) -> Option<Chain> {
        let local = self.curve(de, &Xf::IDENTITY, depth)?;
        surf.domain().or(Some((0.0, 1.0, 0.0, 1.0)))?;
        let mut out: Chain = Vec::new();
        for s in &local {
            let mut pts: Vec<P3> = Vec::new();
            let n = match s {
                Seg::Line { .. } => 24,
                _ => 48,
            };
            for i in 0..=n {
                let p = s.at(i as f64 / n as f64);
                let q = surf.eval(p[0], p[1])?;
                if pts.last().is_none_or(|l| dist(*l, q) > 0.0) {
                    pts.push(q);
                }
            }
            if let Some(c) = polyline_nurbs(&pts) {
                out.push(Seg::Nurbs(c));
            }
        }
        if out.is_empty() { None } else { Some(out) }
    }

    // ---- surfaces ----------------------------------------------------------

    /// The surface at `de` in model space under `parent`.
    pub fn surface(&mut self, de: i64, parent: &Xf, depth: u32) -> Option<SurfDef> {
        if depth > MAX_DEPTH {
            self.note("a surface reference chain is too deep or cyclic");
            return None;
        }
        let (_, e, rec) = self.entity(de)?;
        let Some(own) = self.own_xf(&e) else {
            self.note(format!(
                "a type {} surface was skipped because its transformation was refused",
                e.kind
            ));
            return None;
        };
        let xf = parent.after(&own);
        let s = xf.scale();
        match e.kind {
            108 => {
                let n = [rec.real(0)?, rec.real(1)?, rec.real(2)?];
                let d = rec.real(3)?;
                let nn = len(n);
                if !(nn > 0.0) || !nn.is_finite() {
                    return None;
                }
                let o = scl(n, d / (nn * nn));
                plane_def(xf.point(o), xf.vector(n))
            }
            118 => {
                let (a, b) = (rec.int(0)?, rec.int(1)?);
                let flip = rec.int_or(2, 0) == 1;
                let c1 = self.curve(a, &xf, depth + 1)?;
                let mut c2 = self.curve(b, &xf, depth + 1)?;
                if flip {
                    c2 = reverse_chain(&c2);
                }
                ruled_def(&c1, &c2)
            }
            120 => {
                let axis = self.curve(rec.int(0)?, &xf, depth + 1)?;
                let [Seg::Line { a, b }] = axis.as_slice() else {
                    return None;
                };
                let profile = self.curve(rec.int(1)?, &xf, depth + 1)?;
                let a0 = rec.real_or(2, 0.0);
                let a1 = rec.real_or(3, TAU);
                revolution_def(*a, sub(*b, *a), &profile, a0, a1)
            }
            122 => {
                let local = self.curve(rec.int(0)?, &Xf::IDENTITY, depth + 1)?;
                let l = [rec.real(1)?, rec.real(2)?, rec.real(3)?];
                let d = sub(l, local.first()?.start());
                let chain: Chain = local.iter().map(|c| c.transformed(&xf)).collect();
                swept_def(&chain, xf.vector(d))
            }
            114 => spline_114(&rec, &xf),
            128 => nurbs_128(&rec, &xf),
            140 => self.offset_140(&rec, &xf, depth),
            190 => {
                let o = self.point_at(rec.int(0)?, &xf)?;
                let n = self.direction_at(rec.int(1)?, &xf)?;
                plane_def(o, n)
            }
            192 => {
                let f = self.analytic_frame(&rec, 0, 1, Some(3), &xf)?;
                cylinder_def(f, rec.real(2)? * s)
            }
            194 => {
                let f = self.analytic_frame(&rec, 0, 1, Some(4), &xf)?;
                cone_def(f, rec.real(2)? * s, rec.real(3)?.to_radians())
            }
            196 => {
                let f = self.analytic_frame(&rec, 0, 2, Some(3), &xf).or_else(|| {
                    let o = self.point_at(rec.int(0)?, &xf)?;
                    Frame::from_axis(o, [0.0, 0.0, 1.0], None)
                })?;
                sphere_def(f, rec.real(1)? * s)
            }
            198 => {
                let f = self.analytic_frame(&rec, 0, 1, Some(4), &xf)?;
                torus_def(f, rec.real(2)? * s, rec.real(3)? * s)
            }
            kind => {
                self.note(format!(
                    "entity type {kind} is not a surface this reader follows"
                ));
                None
            }
        }
    }

    /// The frame of an analytic surface: location, axis and optional reference
    /// direction pointers at the given record indices.
    fn analytic_frame(
        &mut self,
        rec: &Record,
        loc: usize,
        axis: usize,
        reference: Option<usize>,
        xf: &Xf,
    ) -> Option<Frame> {
        let o = self.point_at(rec.int(loc)?, xf)?;
        let z = self.direction_at(rec.int(axis)?, xf)?;
        let x = reference
            .and_then(|r| rec.int(r))
            .filter(|d| *d > 0)
            .and_then(|d| self.direction_at(d, xf));
        Frame::from_axis(o, z, x)
    }

    /// 140 offset surface of an analytic surface; a spline's offset is not
    /// a spline and is not read.
    fn offset_140(&mut self, rec: &Record, xf: &Xf, depth: u32) -> Option<SurfDef> {
        let n = [rec.real(0)?, rec.real(1)?, rec.real(2)?];
        let d = rec.real(3)? * xf.scale();
        let base = self.surface(rec.int(4)?, xf, depth + 1)?;
        // The offset indicator says which side; take it as the base's own
        // normal direction when it agrees, the opposite when it does not.
        let sign_for = |normal: P3| {
            if dot(normal, xf.vector(n)) < 0.0 {
                -1.0
            } else {
                1.0
            }
        };
        match (&base.surface, &base.param) {
            (Surface::Plane { origin, normal }, Param::Plane(_)) => {
                let nn = p3(*normal);
                let o = add(p3(*origin), scl(nn, d * sign_for(nn)));
                plane_def(o, nn)
            }
            (Surface::Cylinder { radius, .. }, Param::Cylinder(f, _)) => {
                // Outward offset grows the radius.
                cylinder_def(*f, radius + d.abs() * if d >= 0.0 { 1.0 } else { -1.0 })
            }
            (Surface::Sphere { radius, .. }, Param::Sphere(f, _)) => sphere_def(*f, radius + d),
            (Surface::Torus { minor_radius, .. }, Param::Torus(f, big, _)) => {
                torus_def(*f, *big, minor_radius + d)
            }
            _ => {
                self.note("a 140 offset of a surface that is not a plane, cylinder, sphere or torus is not read");
                None
            }
        }
    }
}

// ---- curve entities -----------------------------------------------------

fn arc_100(rec: &Record) -> Option<Chain> {
    let zt = rec.real(0)?;
    let (cx, cy) = (rec.real(1)?, rec.real(2)?);
    let (sx, sy) = (rec.real(3)?, rec.real(4)?);
    let (tx, ty) = (rec.real(5)?, rec.real(6)?);
    let r = ((sx - cx).powi(2) + (sy - cy).powi(2)).sqrt();
    if !(r > 0.0) || !r.is_finite() {
        return None;
    }
    let a0 = (sy - cy).atan2(sx - cx);
    let a1 = (ty - cy).atan2(tx - cx);
    let full = ((tx - sx).abs() + (ty - sy).abs()) <= 1e-9 * r;
    let sweep = if full { TAU } else { (a1 - a0).rem_euclid(TAU) };
    Some(vec![Seg::Arc {
        c: [cx, cy, zt],
        ex: [r, 0.0, 0.0],
        ey: [0.0, r, 0.0],
        t0: a0,
        t1: a0 + sweep,
    }])
}

fn line_110(rec: &Record) -> Option<Chain> {
    let a = rec.point(0)?;
    let b = rec.point(3)?;
    Some(vec![Seg::Line { a, b }])
}

/// A conic arc. Ellipses (and circles written as conics) are read; a
/// hyperbola or parabola is not.
fn conic_104(rec: &Record, e: &DirEntry) -> Option<Chain> {
    let mut q = [
        rec.real(0)?,
        rec.real(1)?,
        rec.real(2)?,
        rec.real(3)?,
        rec.real(4)?,
        rec.real(5)?,
    ];
    // The same ellipse is written with all its coefficients negated by some
    // exporters; take the positive-definite form.
    if q[0] + q[2] < 0.0 {
        q = q.map(|v| -v);
    }
    let [a, b, c, d, ee, f] = q;
    let zt = rec.real(6)?;
    let (x1, y1, x2, y2) = (rec.real(7)?, rec.real(8)?, rec.real(9)?, rec.real(10)?);
    if e.form == 2 || e.form == 3 {
        return None;
    }
    // Quadratic form [[a, b/2], [b/2, c]], linear part (d, ee).
    let (m00, m01, m11) = (a, b / 2.0, c);
    let det = m00 * m11 - m01 * m01;
    if !(det > 0.0) {
        return None;
    }
    // Centre: M c0 = -(d, ee)/2.
    let c0 = [
        (-(d / 2.0) * m11 + (ee / 2.0) * m01) / det,
        (-(ee / 2.0) * m00 + (d / 2.0) * m01) / det,
    ];
    let k = -(f + 0.5 * (d * c0[0] + ee * c0[1]));
    // Eigen-decomposition of the 2x2 symmetric matrix.
    let tr = m00 + m11;
    let disc = (((m00 - m11) / 2.0).powi(2) + m01 * m01).sqrt();
    let (l1, l2) = (tr / 2.0 + disc, tr / 2.0 - disc);
    if !(l1 > 0.0 && l2 > 0.0) || !(k * l1.signum() > 0.0) {
        return None;
    }
    // The eigenvector of l1.
    let v1 = if m01.abs() > 1e-300 {
        unit([l1 - m11, m01, 0.0])?
    } else if m00 >= m11 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let v2 = [-v1[1], v1[0], 0.0];
    let (a1, a2) = ((k / l1).sqrt(), (k / l2).sqrt());
    let centre = [c0[0], c0[1], zt];
    let ang = |x: f64, y: f64| {
        let p = [x - c0[0], y - c0[1], 0.0];
        (dot(p, v2) / a2).atan2(dot(p, v1) / a1)
    };
    let t0 = ang(x1, y1);
    let t1 = ang(x2, y2);
    let full = ((x2 - x1).abs() + (y2 - y1).abs()) <= 1e-9 * a1.max(a2);
    let sweep = if full { TAU } else { (t1 - t0).rem_euclid(TAU) };
    Some(vec![Seg::Arc {
        c: centre,
        ex: scl(v1, a1),
        ey: scl(v2, a2),
        t0,
        t1: t0 + sweep,
    }])
}

/// 106 copious data as a polyline.
fn copious_106(rec: &Record, e: &DirEntry) -> Option<Chain> {
    let ip = rec.int(0)?;
    let n = rec.int(1)?;
    if n < 1 {
        return None;
    }
    let (first, stride) = match ip {
        1 => (3, 2),
        2 => (2, 3),
        3 => (2, 6),
        _ => return None,
    };
    let avail = rec.len().saturating_sub(first) / stride;
    let n = (n as usize).min(avail);
    if n < 2 {
        return None;
    }
    let zt = if ip == 1 { rec.real(2)? } else { 0.0 };
    let mut pts: Vec<P3> = Vec::with_capacity(n);
    for i in 0..n {
        let at = first + i * stride;
        let p = if ip == 1 {
            [rec.real(at)?, rec.real(at + 1)?, zt]
        } else {
            [rec.real(at)?, rec.real(at + 1)?, rec.real(at + 2)?]
        };
        if !finite(p) {
            return None;
        }
        pts.push(p);
    }
    if e.form == 63 && pts.first() != pts.last() {
        pts.push(pts[0]);
    }
    let chain: Chain = pts
        .windows(2)
        .filter(|w| w[0] != w[1])
        .map(|w| Seg::Line { a: w[0], b: w[1] })
        .collect();
    if chain.is_empty() { None } else { Some(chain) }
}

/// 112 parametric spline curve as cubic Bezier segments.
fn spline_112(rec: &Record) -> Option<Chain> {
    let n = rec.int(3)?;
    if n < 1 {
        return None;
    }
    let n = n as usize;
    // N + 1 breakpoints, then 12 coefficients a segment.
    if n.checked_mul(12)?.checked_add(n + 1 + 4)? > rec.len() || n > MAX_ITEMS {
        return None;
    }
    let t: Vec<f64> = (0..=n).map(|i| rec.real(4 + i)).collect::<Option<_>>()?;
    let base = 4 + n + 1;
    let mut chain = Vec::with_capacity(n);
    for i in 0..n {
        let h = t[i + 1] - t[i];
        if !(h > 0.0) {
            return None;
        }
        let at = base + 12 * i;
        let mut axes: [Vec<f64>; 3] = Default::default();
        for (k, axis) in axes.iter_mut().enumerate() {
            let c: Vec<f64> = (0..4)
                .map(|p| rec.real(at + 4 * k + p).map(|v| v * h.powi(p as i32)))
                .collect::<Option<_>>()?;
            *axis = power_to_bezier(&c);
        }
        let pts: Vec<P3> = (0..4)
            .map(|j| [axes[0][j], axes[1][j], axes[2][j]])
            .collect();
        chain.push(Seg::Nurbs(bezier_nurbs(&pts)?));
    }
    Some(chain)
}

/// 126 rational B-spline curve.
pub fn nurbs_126(rec: &Record) -> Option<NurbsCurve<f64>> {
    let k = rec.int(0)?;
    let m = rec.int(1)?;
    if !(0..=MAX_ITEMS as i64).contains(&k) || !(1..=MAX_DEGREE as i64).contains(&m) {
        return None;
    }
    let (k, m) = (k as usize, m as usize);
    let count = k + 1;
    if m >= count {
        return None;
    }
    let polynomial = rec.int_or(4, 0) == 1;
    let nk = k + m + 2;
    let need = 6 + nk + count + 3 * count;
    if rec.len() < need {
        return None;
    }
    let knots: Vec<f64> = (0..nk).map(|i| rec.real(6 + i)).collect::<Option<_>>()?;
    let wbase = 6 + nk;
    let weights: Vec<f64> = (0..count)
        .map(|i| {
            if polynomial {
                Some(1.0)
            } else {
                rec.real(wbase + i)
            }
        })
        .collect::<Option<_>>()?;
    let pbase = wbase + count;
    let pts = (0..count)
        .map(|i| {
            rec.point(pbase + 3 * i)
                .map(|p| iron_core::Vec3::new(p[0], p[1], p[2]))
        })
        .collect::<Option<Vec<_>>>()?;
    if pts.iter().any(|p| !p.c.iter().all(|v| v.is_finite())) {
        return None;
    }
    NurbsCurve::new(m, pts, weights, KnotVector::new(knots).ok()?).ok()
}

/// 128 rational B-spline surface, transformed by `xf`.
fn nurbs_128(rec: &Record, xf: &Xf) -> Option<SurfDef> {
    let (k1, k2) = (rec.int(0)?, rec.int(1)?);
    let (m1, m2) = (rec.int(2)?, rec.int(3)?);
    let limit = MAX_ITEMS as i64;
    if !(0..=limit).contains(&k1)
        || !(0..=limit).contains(&k2)
        || !(1..=MAX_DEGREE as i64).contains(&m1)
        || !(1..=MAX_DEGREE as i64).contains(&m2)
    {
        return None;
    }
    let (k1, k2, m1, m2) = (k1 as usize, k2 as usize, m1 as usize, m2 as usize);
    let (cu, cv) = (k1 + 1, k2 + 1);
    if m1 >= cu || m2 >= cv {
        return None;
    }
    let total = cu.checked_mul(cv)?;
    if total > MAX_ITEMS {
        return None;
    }
    let polynomial = rec.int_or(6, 0) == 1;
    let (nku, nkv) = (cu + m1 + 1, cv + m2 + 1);
    let need = 9usize
        .checked_add(nku)?
        .checked_add(nkv)?
        .checked_add(total.checked_mul(4)?)?;
    if rec.len() < need {
        return None;
    }
    let knots_u: Vec<f64> = (0..nku).map(|i| rec.real(9 + i)).collect::<Option<_>>()?;
    let knots_v: Vec<f64> = (0..nkv)
        .map(|i| rec.real(9 + nku + i))
        .collect::<Option<_>>()?;
    let wbase = 9 + nku + nkv;
    let pbase = wbase + total;
    let mut points = vec![iron_core::Vec3::new(0.0, 0.0, 0.0); total];
    let mut weights = vec![1.0; total];
    for j in 0..cv {
        for i in 0..cu {
            // IGES runs u fastest; the engine's net runs v fastest.
            let src = j * cu + i;
            let dst = i * cv + j;
            if !polynomial {
                weights[dst] = rec.real(wbase + src)?;
            }
            let p = rec.point(pbase + 3 * src)?;
            if !finite(p) {
                return None;
            }
            points[dst] = vec3(xf.point(p));
        }
    }
    let s = NurbsSurface {
        degree_u: m1,
        degree_v: m2,
        control_points: points,
        weights,
        count_u: cu,
        count_v: cv,
        knots_u: KnotVector::new(knots_u).ok()?,
        knots_v: KnotVector::new(knots_v).ok()?,
    };
    if s.weights.iter().any(|w| !(*w > 0.0)) {
        return None;
    }
    s.validate().ok()?;
    Some(SurfDef::nurbs(s))
}

/// 114 parametric spline surface as bicubic Bezier patches on one C0 net.
fn spline_114(rec: &Record, xf: &Xf) -> Option<SurfDef> {
    let (m, n) = (rec.int(2)?, rec.int(3)?);
    if m < 1 || n < 1 || m > 4096 || n > 4096 {
        return None;
    }
    let (m, n) = (m as usize, n as usize);
    let (cu, cv) = (3 * m + 1, 3 * n + 1);
    if cu.checked_mul(cv)? > MAX_ITEMS {
        return None;
    }
    let tu: Vec<f64> = (0..=m).map(|i| rec.real(4 + i)).collect::<Option<_>>()?;
    let tv: Vec<f64> = (0..=n)
        .map(|i| rec.real(5 + m + i))
        .collect::<Option<_>>()?;
    if tu.windows(2).any(|w| !(w[0] < w[1])) || tv.windows(2).any(|w| !(w[0] < w[1])) {
        return None;
    }
    let base = 6 + m + n;
    let stride = n + 1;
    let last = base.checked_add(((m - 1) * stride + (n - 1) + 1).checked_mul(48)?)?;
    if rec.len() < last {
        return None;
    }
    let mut net = vec![[0.0f64; 3]; cu * cv];
    for i in 0..m {
        for j in 0..n {
            let at = base + (i * stride + j) * 48;
            let (hu, hv) = (tu[i + 1] - tu[i], tv[j + 1] - tv[j]);
            #[allow(clippy::needless_range_loop)]
            for axis in 0..3 {
                // c[vpow][upow], scaled by the patch width to [0, 1].
                let mut cvu = [[0.0; 4]; 4];
                for (vp, row) in cvu.iter_mut().enumerate() {
                    let coeffs: Vec<f64> = (0..4)
                        .map(|up| {
                            rec.real(at + axis * 16 + vp * 4 + up)
                                .map(|v| v * hu.powi(up as i32) * hv.powi(vp as i32))
                        })
                        .collect::<Option<_>>()?;
                    row.copy_from_slice(&coeffs);
                }
                // Bezier in u for each v power, then in v.
                let mut ub = [[0.0; 4]; 4];
                for vp in 0..4 {
                    let b = power_to_bezier(&cvu[vp]);
                    for (uc, v) in b.iter().enumerate() {
                        ub[uc][vp] = *v;
                    }
                }
                for (uc, row) in ub.iter().enumerate() {
                    let b = power_to_bezier(row);
                    for (vc, v) in b.iter().enumerate() {
                        net[(3 * i + uc) * cv + 3 * j + vc][axis] = *v;
                    }
                }
            }
        }
    }
    if net.iter().any(|p| !finite(*p)) {
        return None;
    }
    let knots = |t: &[f64]| {
        let mut k = vec![t[0]; 4];
        for b in &t[1..t.len() - 1] {
            k.extend([*b; 3]);
        }
        k.extend([t[t.len() - 1]; 4]);
        k
    };
    let s = NurbsSurface {
        degree_u: 3,
        degree_v: 3,
        control_points: net.iter().map(|p| vec3(xf.point(*p))).collect(),
        weights: vec![1.0; cu * cv],
        count_u: cu,
        count_v: cv,
        knots_u: KnotVector::new(knots(&tu)).ok()?,
        knots_v: KnotVector::new(knots(&tv)).ok()?,
    };
    s.validate().ok()?;
    Some(SurfDef::nurbs(s))
}
