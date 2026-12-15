//! From the entity graph to `igc_geom::Brep`s: bodies, lumps, shells, faces,
//! loops, coedges, edges, vertices, with colours from attributes.
//!
//! Follows cadmpeg-asm 0.6.12 `brep/topology.rs` and `brep/topology/*` (the
//! body-lump-shell-face-loop-coedge-edge-vertex-point walk and which field of
//! each record names the next), `brep/attributes.rs` (the attribute chain, its
//! three base layouts, `rgb_color-st-attrib`, `truecolor-adesk-attrib` and
//! `entatt_color-bt-attrib`) and `brep/geometry.rs` (which carrier an edge or
//! face points at, and the senses of each).
//!
//! Changes from cadmpeg:
//!
//! - The output is the engine's own B-rep, one per ACIS body, in millimetres
//!   with the body's transform applied. cadmpeg emits its IR's topology arenas
//!   and keeps the transform on the body.
//! - An edge's geometry is made from its end vertices and sense, not from its
//!   stored parameter range (a conic runs counter-clockwise from the start
//!   vertex for a forward edge and clockwise for a reversed one; a spline is
//!   turned to run from the start vertex to the end vertex), so an edge whose
//!   parameters are absent or wrong in the file still lies where its vertices
//!   are. A zero-length edge is dropped from its loops.
//! - Face and coedge senses are honoured as written. Loop direction is left
//!   for the tessellator to infer, except for the loops this reader makes
//!   itself.
//! - A sphere or torus face with no loop (ACIS writes a whole primitive that
//!   way) is cut so it has some: a sphere into two hemispheres along its
//!   equator, a torus into four patches, each bounded by two half circles of
//!   the equators and two of the tube. cadmpeg keeps the loopless face.
//! - A closed shell is checked for positive volume (as the IGES reader does);
//!   a shell that comes out negative and is its lump's only one, or all of
//!   whose siblings are, is turned inside out, and the rest become voids.
//! - A body whose transform shears or scales unevenly is not read; the
//!   transform is otherwise a rotation, a reflection, a uniform scale and a
//!   translation.
//! - Wires, subshell structure beyond the faces under it, pcurves, tolerant
//!   edge and vertex tolerances, and every attribute but colour are not read.

use super::geom::{self, CurveCarrier, SurfaceKind};
use super::lex::{Prim, Record, Stream};
use super::shape::{Val, Vals, type_record};
use super::spline::Cache;
use crate::common::seg::*;
use crate::common::xf::*;
use igc_geom::TessellationOptions;
use igc_geom::brep::{Brep, BrepEdge, EdgeUse, Face, Loop, Shell, Solid, Surface};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::{PI, TAU};

/// How far any one chain of references is followed.
const MAX_CHAIN: usize = 4_000_000;
/// Shells above which the volume check is not made for a body.
const MAX_VOLUME_CHECKS: usize = 64;
/// Attribute records followed along one chain.
const MAX_ATTRIBS: usize = 64;

/// One decoded ACIS body.
pub struct Body {
    pub brep: Brep<f64>,
    /// The sRGB colour of each face of the B-rep, in face order.
    pub face_colours: Vec<Option<[f32; 3]>>,
}

/// What decoding a stream gave.
pub struct Model {
    pub bodies: Vec<Body>,
    /// Records not read, by record name.
    pub skipped: BTreeMap<String, usize>,
    /// Things that were met and could not be done, with counts.
    pub notes: BTreeMap<String, usize>,
}

/// Record heads the reader follows, or that only structure the stream.
const KNOWN_HEADS: &[&str] = &[
    "body",
    "lump",
    "shell",
    "subshell",
    "face",
    "loop",
    "coedge",
    "tcoedge",
    "edge",
    "tedge",
    "vertex",
    "tvertex",
    "point",
    "transform",
    "plane",
    "cone",
    "sphere",
    "torus",
    "spline",
    "straight",
    "ellipse",
    "intcurve",
    "degenerate_curve",
    "asmheader",
    "acisheader",
];
const KNOWN_ATTRIBS: &[&str] = &[
    "rgb_color-st-attrib",
    "truecolor-adesk-attrib",
    "entatt_color-bt-attrib",
];

struct Walk<'a> {
    s: &'a Stream,
    vals: Vec<Option<Vals>>,
    cache: Cache,
    notes: BTreeMap<String, usize>,
    faces_seen: HashSet<i64>,
    /// Records already walked as part of a chain or a ring, so that none is
    /// walked twice however many others point at it.
    walked: HashSet<i64>,
    subs_done: HashSet<i64>,
}

/// What building one body keeps.
struct Ctx {
    brep: Brep<f64>,
    xf: Xf,
    colours: Vec<Option<[f32; 3]>>,
    body_colour: Option<[f32; 3]>,
    verts: HashMap<i64, u32>,
    edges: HashMap<i64, Option<(u32, bool)>>,
    surfs: HashMap<i64, (u32, bool)>,
}

impl Ctx {
    fn vertex(&mut self, p: P3) -> u32 {
        self.brep.vertices.push(vec3(p));
        (self.brep.vertices.len() - 1) as u32
    }

    fn edge(&mut self, a: u32, b: u32, seg: &Seg) -> u32 {
        self.brep.curves.push(seg.to_curve());
        let curve = (self.brep.curves.len() - 1) as u32;
        self.brep.edges.push(BrepEdge {
            start: a,
            end: b,
            curve: Some(curve),
            material: None,
        });
        (self.brep.edges.len() - 1) as u32
    }

    fn face(
        &mut self,
        surface: u32,
        loops: Vec<u32>,
        reversed: bool,
        oriented: bool,
        colour: Option<[f32; 3]>,
    ) -> u32 {
        self.brep.faces.push(Face {
            surface,
            loops,
            reversed,
            material: None,
            loops_oriented: oriented,
        });
        self.colours.push(colour);
        (self.brep.faces.len() - 1) as u32
    }

    fn loop_of(&mut self, uses: Vec<EdgeUse>) -> u32 {
        self.brep.loops.push(Loop { edges: uses });
        (self.brep.loops.len() - 1) as u32
    }
}

/// Decode every body of a stream.
pub fn build(s: &Stream) -> Model {
    let scale = s.header.mm_per_unit;
    let save = s.header.version;
    let vals: Vec<Option<Vals>> = s
        .records
        .iter()
        .map(|r| type_record(r, save, scale))
        .collect();
    let mut w = Walk {
        s,
        vals,
        cache: Cache::new(&s.records, scale),
        notes: BTreeMap::new(),
        faces_seen: HashSet::new(),
        walked: HashSet::new(),
        subs_done: HashSet::new(),
    };
    let mut skipped: BTreeMap<String, usize> = BTreeMap::new();
    for r in &s.records {
        if !KNOWN_HEADS.contains(&r.head()) && !KNOWN_ATTRIBS.contains(&r.name.as_str()) {
            *skipped.entry(r.name.clone()).or_default() += 1;
        }
    }
    let mut bodies = Vec::new();
    for (i, r) in s.records.iter().enumerate() {
        if r.name == "body"
            && let Some(b) = w.body(i as i64)
        {
            bodies.push(b);
        }
    }
    Model {
        bodies,
        skipped,
        notes: w.notes,
    }
}

impl Walk<'_> {
    fn rec(&self, r: i64) -> Option<(&Record, &Vals)> {
        let i = usize::try_from(r).ok()?;
        let rec = self.s.records.get(i)?;
        Some((rec, self.vals.get(i)?.as_ref()?))
    }

    fn head_of(&self, r: i64) -> Option<&str> {
        let i = usize::try_from(r).ok()?;
        Some(self.s.records.get(i)?.head())
    }

    fn note(&mut self, text: impl Into<String>) {
        *self.notes.entry(text.into()).or_default() += 1;
    }

    /// The records of a `next` chain starting at `first`, of the given heads,
    /// stopping at one that was walked before.
    fn chain(&mut self, first: Option<i64>, next: usize, heads: &[&str]) -> Vec<i64> {
        let mut out = Vec::new();
        let mut cur = first;
        while let Some(r) = cur {
            if out.len() >= MAX_CHAIN {
                break;
            }
            let step = match self.rec(r) {
                Some((rec, v)) if heads.contains(&rec.head()) => v.reference(next),
                _ => break,
            };
            if !self.walked.insert(r) {
                break;
            }
            out.push(r);
            cur = step;
        }
        out
    }

    // ---- attributes -------------------------------------------------------

    /// The first colour on an attribute chain, as sRGB.
    fn colour(&self, first: Option<i64>) -> Option<[f32; 3]> {
        let mut cur = first;
        let mut seen = HashSet::new();
        for _ in 0..MAX_ATTRIBS {
            let r = cur?;
            if !seen.insert(r) {
                return None;
            }
            let rec = self.s.records.get(usize::try_from(r).ok()?)?;
            let p = &rec.prims;
            let is_ref = |i: usize| matches!(p.get(i), Some(Prim::Ref(_)));
            let (next, payload) = if is_ref(0)
                && matches!(p.get(1), Some(Prim::Int(_)))
                && is_ref(2)
                && is_ref(3)
                && is_ref(4)
            {
                (2, 5)
            } else if is_ref(0) && is_ref(1) && is_ref(2) && is_ref(3) {
                (1, 4)
            } else if is_ref(0) {
                (0, 1)
            } else {
                return None;
            };
            let body = p.get(payload..).unwrap_or(&[]);
            if let Some(c) = direct_colour(&rec.name, body) {
                return Some(c);
            }
            cur = match p.get(next) {
                Some(Prim::Ref(n)) if *n >= 0 => Some(*n),
                _ => None,
            };
        }
        None
    }

    // ---- the body ---------------------------------------------------------

    fn body_xf(&mut self, v: &Vals) -> Result<Xf, String> {
        let Some(t) = v.reference(5) else {
            return Ok(Xf::IDENTITY);
        };
        let Some((rec, tv)) = self.rec(t) else {
            return Err("its transform record is not readable".into());
        };
        if rec.head() != "transform" {
            return Err("its transform reference does not point at a transform".into());
        }
        let (Some(c0), Some(c1), Some(c2), Some(tr), Some(s)) =
            (tv.pos(2), tv.pos(3), tv.pos(4), tv.pos(5), tv.real(6))
        else {
            return Err("its transform record is malformed".into());
        };
        if !(s > 0.0 && s.is_finite()) || ![c0, c1, c2, tr].iter().all(|v| finite(*v)) {
            return Err("its transform has a non-positive or non-finite scale".into());
        }
        let (l0, l1, l2) = (len(c0), len(c1), len(c2));
        let similar = l0 > 0.0
            && (l1 - l0).abs() <= 1e-6 * l0
            && (l2 - l0).abs() <= 1e-6 * l0
            && dot(c0, c1).abs() <= 1e-6 * l0 * l0
            && dot(c0, c2).abs() <= 1e-6 * l0 * l0
            && dot(c1, c2).abs() <= 1e-6 * l0 * l0;
        if !similar {
            return Err("its transform shears or scales unevenly".into());
        }
        let k = s / l0;
        let r = [
            [c0[0] * k, c1[0] * k, c2[0] * k],
            [c0[1] * k, c1[1] * k, c2[1] * k],
            [c0[2] * k, c1[2] * k, c2[2] * k],
        ];
        Ok(Xf { r, t: tr })
    }

    fn body(&mut self, bi: i64) -> Option<Body> {
        let (_, bv) = self.rec(bi)?;
        let bv = bv.clone();
        let xf = match self.body_xf(&bv) {
            Ok(x) => x,
            Err(why) => {
                self.note(format!("a body was not read: {why}"));
                return None;
            }
        };
        let body_colour = self.colour(bv.reference(0));
        let mut c = Ctx {
            brep: Brep::new().with_name(format!("body{bi}")),
            xf,
            colours: Vec::new(),
            body_colour,
            verts: HashMap::new(),
            edges: HashMap::new(),
            surfs: HashMap::new(),
        };
        let mut checks = 0usize;
        for lump in self.chain(bv.reference(3), 3, &["lump"]) {
            let Some((_, lv)) = self.rec(lump) else {
                continue;
            };
            let lv = lv.clone();
            let mut closed_shells: Vec<u32> = Vec::new();
            let mut volumes: Vec<f64> = Vec::new();
            for shell in self.chain(lv.reference(4), 3, &["shell"]) {
                let faces = self.shell_faces(&mut c, shell);
                if faces.is_empty() {
                    continue;
                }
                let closed = shell_is_closed(&c.brep, &faces);
                c.brep.shells.push(Shell {
                    faces: faces.clone(),
                    closed,
                });
                if closed {
                    let idx = (c.brep.shells.len() - 1) as u32;
                    checks += 1;
                    let v = if checks <= MAX_VOLUME_CHECKS {
                        volume_of(&mut c.brep, &faces)
                    } else {
                        f64::NAN
                    };
                    closed_shells.push(idx);
                    volumes.push(v);
                }
            }
            if checks > MAX_VOLUME_CHECKS {
                self.note("a body has more closed shells than are checked for orientation");
            }
            self.solids(&mut c, &closed_shells, &volumes);
        }
        if c.brep.faces.is_empty() {
            return None;
        }
        Some(Body {
            brep: c.brep,
            face_colours: c.colours,
        })
    }

    /// Solids from a lump's closed shells, turning a lump that is inside out
    /// the right way round.
    fn solids(&mut self, c: &mut Ctx, shells: &[u32], volumes: &[f64]) {
        if shells.is_empty() {
            return;
        }
        let positive = |v: f64| v.is_nan() || v >= 0.0;
        let any_positive = volumes.iter().any(|v| positive(*v));
        let mut outer: Vec<u32> = Vec::new();
        let mut voids: Vec<u32> = Vec::new();
        for (s, v) in shells.iter().zip(volumes) {
            if positive(*v) || !any_positive {
                if !any_positive {
                    // Every shell is inside out: turn each over.
                    let faces = c.brep.shells[*s as usize].faces.clone();
                    for f in faces {
                        let Some(face) = c.brep.faces.get_mut(f as usize) else {
                            continue;
                        };
                        face.reversed = !face.reversed;
                        // Oriented loops keep the face on their left seen from
                        // outside, so turning the face over turns them too
                        // (the synthetic sphere and torus patches are oriented).
                        if !face.loops_oriented {
                            continue;
                        }
                        for l in face.loops.clone() {
                            if let Some(l) = c.brep.loops.get_mut(l as usize) {
                                l.edges.reverse();
                                for u in &mut l.edges {
                                    u.reversed = !u.reversed;
                                }
                            }
                        }
                    }
                    self.note("a closed shell had negative volume and was turned inside out");
                }
                outer.push(*s);
            } else {
                voids.push(*s);
            }
        }
        for (i, s) in outer.iter().enumerate() {
            c.brep.solids.push(Solid {
                outer_shell: *s,
                voids: if i == 0 { voids.clone() } else { Vec::new() },
            });
        }
    }

    // ---- shells and faces --------------------------------------------------

    /// The faces of a shell, including those under its subshells.
    fn shell_faces(&mut self, c: &mut Ctx, shell: i64) -> Vec<u32> {
        let Some((_, sv)) = self.rec(shell) else {
            return Vec::new();
        };
        let (face, sub) = (sv.reference(5), sv.reference(4));
        let mut face_recs: Vec<i64> = Vec::new();
        face_recs.extend(self.chain(face, 3, &["face"]));
        let mut subs: Vec<i64> = self.chain(sub, 3, &["subshell"]);
        while let Some(sub) = subs.pop() {
            if !self.subs_done.insert(sub) || self.subs_done.len() > MAX_CHAIN {
                continue;
            }
            let Some((_, v)) = self.rec(sub) else {
                continue;
            };
            let refs: Vec<i64> =
                v.0.iter()
                    .skip(3)
                    .filter_map(|x| match x {
                        Val::Ref(n) if *n >= 0 => Some(*n),
                        _ => None,
                    })
                    .collect();
            for r in refs {
                match self.head_of(r) {
                    Some("face") => face_recs.extend(self.chain(Some(r), 3, &["face"])),
                    Some("subshell") => subs.push(r),
                    _ => {}
                }
            }
        }
        let mut out = Vec::new();
        for f in face_recs {
            if !self.faces_seen.insert(f) {
                continue;
            }
            out.extend(self.face(c, f));
        }
        out
    }

    fn vertex(&mut self, c: &mut Ctx, vr: i64) -> Option<(u32, P3)> {
        if let Some(&i) = c.verts.get(&vr) {
            return Some((i, p3(c.brep.vertices[i as usize])));
        }
        let (rec, v) = self.rec(vr)?;
        if !matches!(rec.head(), "vertex" | "tvertex") {
            return None;
        }
        let point = match v.0.get(4) {
            Some(Val::Int(_)) => v.reference(5),
            _ => v.reference(4),
        }?;
        let (prec, pv) = self.rec(point)?;
        if prec.head() != "point" {
            return None;
        }
        let p = c.xf.point(pv.pos(3)?);
        let i = c.vertex(p);
        c.verts.insert(vr, i);
        Some((i, p))
    }

    /// The B-rep edge for an ACIS edge, and whether it has no length.
    fn edge(&mut self, c: &mut Ctx, er: i64) -> Option<(u32, bool)> {
        if let Some(e) = c.edges.get(&er) {
            return *e;
        }
        let made = self.make_edge(c, er);
        c.edges.insert(er, made);
        made
    }

    fn make_edge(&mut self, c: &mut Ctx, er: i64) -> Option<(u32, bool)> {
        let (rec, v) = self.rec(er)?;
        if !matches!(rec.head(), "edge" | "tedge") {
            return None;
        }
        let (sv, ev, cr, rev) = (
            v.reference(3)?,
            v.reference(5)?,
            v.reference(8),
            v.boolean(9).unwrap_or(false),
        );
        let (si, sp) = self.vertex(c, sv)?;
        let (ei, ep) = self.vertex(c, ev)?;
        let seg = self.edge_seg(c, cr, sp, ep, rev);
        let degenerate = seg.is_degenerate(1e-9);
        Some((c.edge(si, ei, &seg), degenerate))
    }

    /// The segment of an edge from `a` to `b`.
    fn edge_seg(&mut self, c: &Ctx, cref: Option<i64>, a: P3, b: P3, rev: bool) -> Seg {
        let line = Seg::Line { a, b };
        let Some(cr) = cref else { return line };
        let stream = self.s;
        let Some(i) = usize::try_from(cr).ok() else {
            return line;
        };
        let (Some(rec), Some(Some(cv))) = (stream.records.get(i), self.vals.get(i)) else {
            return line;
        };
        let turned = cv.boolean(3).unwrap_or(false);
        let carrier = geom::curve(rec, cr, cv, &c.xf, &mut self.cache, &stream.records);
        match carrier {
            Ok(CurveCarrier::Line | CurveCarrier::Degenerate) => line,
            Ok(CurveCarrier::Ellipse { c: o, ex, ey }) => {
                let a0 = geom::conic_angle(o, ex, ey, a);
                let a1 = geom::conic_angle(o, ex, ey, b);
                let mut d = if rev { a0 - a1 } else { a1 - a0 }.rem_euclid(TAU);
                if d < 1e-9 {
                    d = TAU;
                }
                Seg::Arc {
                    c: o,
                    ex,
                    ey,
                    t0: a0,
                    t1: if rev { a0 - d } else { a0 + d },
                }
            }
            Ok(CurveCarrier::Spline(mut n)) => {
                let (lo, hi) = n.domain();
                const N: usize = 128;
                let pts: Vec<P3> = (0..=N)
                    .map(|i| p3(n.evaluate(lo + (hi - lo) * i as f64 / N as f64)))
                    .collect();
                let nearest = |p: P3| {
                    pts.iter()
                        .enumerate()
                        .min_by(|x, y| dist(*x.1, p).total_cmp(&dist(*y.1, p)))
                        .map_or(0, |x| x.0)
                };
                let (ia, ib) = (nearest(a), nearest(b));
                let turn = if ia == ib { rev ^ turned } else { ia > ib };
                if turn {
                    reverse_nurbs(&mut n);
                }
                Seg::Nurbs(n)
            }
            Err(why) => {
                self.note(why);
                line
            }
        }
    }

    fn loop_of(&mut self, c: &mut Ctx, lr: i64) -> Option<u32> {
        let (rec, lv) = self.rec(lr)?;
        if rec.head() != "loop" {
            return None;
        }
        let first = lv.reference(4)?;
        let mut uses: Vec<EdgeUse> = Vec::new();
        let mut cur = first;
        loop {
            if !self.walked.insert(cur) {
                self.note("a loop's coedge ring does not close");
                break;
            }
            let Some((rec, cv)) = self.rec(cur) else {
                self.note("a loop names a coedge that is not readable");
                break;
            };
            if !matches!(rec.head(), "coedge" | "tcoedge") {
                self.note("a loop names a record that is not a coedge");
                break;
            }
            let (er, reversed, next) = (cv.reference(6), cv.boolean(7), cv.reference(3));
            match er.and_then(|e| self.edge(c, e)) {
                Some((edge, degenerate)) => {
                    if !degenerate {
                        uses.push(EdgeUse {
                            edge,
                            reversed: reversed.unwrap_or(false),
                        });
                    }
                }
                None => self.note("a coedge's edge is not readable"),
            }
            match next {
                Some(n) if n == first => break,
                Some(n) => cur = n,
                None => {
                    self.note("a loop's coedge ring does not close");
                    break;
                }
            }
        }
        if uses.is_empty() {
            return None;
        }
        Some(c.loop_of(uses))
    }

    /// The B-rep surface of an ACIS surface, once per record.
    fn surface(&mut self, c: &mut Ctx, sr: i64) -> Result<SurfaceKind, String> {
        let stream = self.s;
        let i = usize::try_from(sr).ok();
        let (Some(rec), Some(Some(sv))) = (
            i.and_then(|i| stream.records.get(i)),
            i.and_then(|i| self.vals.get(i)),
        ) else {
            return Err("a face names a surface that is not readable".into());
        };
        geom::surface(rec, sr, sv, &c.xf, &mut self.cache, &stream.records)
    }

    fn face(&mut self, c: &mut Ctx, fr: i64) -> Vec<u32> {
        let Some((rec, fv)) = self.rec(fr) else {
            return Vec::new();
        };
        if rec.head() != "face" {
            return Vec::new();
        }
        let fv = fv.clone();
        let Some(sr) = fv.reference(7) else {
            self.note("a face has no surface");
            return Vec::new();
        };
        let sense_rev = fv.boolean(8).unwrap_or(false);
        let colour = self.colour(fv.reference(0)).or(c.body_colour);

        let loop_recs = self.chain(fv.reference(4), 3, &["loop"]);
        let mut loops: Vec<u32> = Vec::new();
        for l in loop_recs {
            if let Some(i) = self.loop_of(c, l) {
                loops.push(i);
            }
        }

        let kind = if let Some(&(i, flip)) = c.surfs.get(&sr) {
            Ok(Ok((i, flip)))
        } else {
            self.surface(c, sr).map(|k| match k {
                SurfaceKind::Ready(carrier) => {
                    c.brep.surfaces.push(carrier.surface);
                    let i = (c.brep.surfaces.len() - 1) as u32;
                    c.surfs.insert(sr, (i, carrier.flip));
                    Ok((i, carrier.flip))
                }
                SurfaceKind::Elliptic(e) => Err(e),
            })
        };
        let kind = match kind {
            Ok(k) => k,
            Err(why) => {
                self.note(why);
                return Vec::new();
            }
        };
        let (surface, flip) = match kind {
            Ok(x) => x,
            Err(e) => {
                // An elliptic cylinder or cone: the patch over the axis range
                // its boundary spans.
                let mut lo = f64::MAX;
                let mut hi = f64::MIN;
                for l in &loops {
                    for u in &c.brep.loops[*l as usize].edges {
                        let edge = &c.brep.edges[u.edge as usize];
                        for v in [edge.start, edge.end] {
                            let p = p3(c.brep.vertices[v as usize]);
                            let t = dot(sub(p, e.origin), e.axis);
                            lo = lo.min(t);
                            hi = hi.max(t);
                        }
                    }
                }
                let Some(patch) = geom::elliptic_patch(&e, lo, hi) else {
                    self.note("an elliptic cone or cylinder face has no axis range to read");
                    return Vec::new();
                };
                // Does the patch's own normal point away from the axis?
                let (u0, u1) = patch.domain_u();
                let (v0, v1) = patch.domain_v();
                let (um, vm) = ((u0 + u1) / 2.0, (v0 + v1) / 2.0);
                let p = p3(patch.evaluate(um, vm));
                let radial = sub(p, add(e.origin, scl(e.axis, dot(sub(p, e.origin), e.axis))));
                let own_outward = patch
                    .normal(um, vm)
                    .is_some_and(|n| dot(p3(n), radial) > 0.0);
                c.brep.surfaces.push(Surface::Nurbs(patch));
                let i = (c.brep.surfaces.len() - 1) as u32;
                (i, (!e.flip) ^ own_outward)
            }
        };
        let reversed = sense_rev ^ flip;

        if loops.is_empty() {
            return self.loopless(c, sr, surface, reversed, colour);
        }
        vec![c.face(surface, loops, reversed, false, colour)]
    }

    // ---- faces with no boundary ---------------------------------------------

    /// A whole sphere or torus, cut so that it has loops.
    fn loopless(
        &mut self,
        c: &mut Ctx,
        sr: i64,
        surface: u32,
        reversed: bool,
        colour: Option<[f32; 3]>,
    ) -> Vec<u32> {
        let Some((_, sv)) = self.rec(sr) else {
            return Vec::new();
        };
        let sv = sv.clone();
        let xf = c.xf;
        let s = c.brep.surfaces[surface as usize].clone();
        match s {
            Surface::Sphere { centre, radius } => {
                let (Some(pole), Some(rf)) = (sv.pos(5), sv.pos(6)) else {
                    self.note("a sphere face with no loop has no pole to cut it along");
                    return Vec::new();
                };
                let Some((a, e)) = frame(xf.vector(pole), xf.vector(rf)) else {
                    self.note("a sphere face with no loop has a degenerate pole");
                    return Vec::new();
                };
                let o = p3(centre);
                let (ex, ey) = (scl(e, radius), scl(cross(a, e), radius));
                let v = c.vertex(add(o, ex));
                let edge = c.edge(
                    v,
                    v,
                    &Seg::Arc {
                        c: o,
                        ex,
                        ey,
                        t0: 0.0,
                        t1: TAU,
                    },
                );
                let mut out = Vec::new();
                for upper in [true, false] {
                    let l = c.loop_of(vec![EdgeUse {
                        edge,
                        reversed: upper == reversed,
                    }]);
                    out.push(c.face(surface, vec![l], reversed, true, colour));
                }
                out
            }
            Surface::Torus {
                centre,
                axis: _,
                major_radius: big,
                minor_radius: small,
            } => {
                let (Some(axis), Some(rf)) = (sv.pos(4), sv.pos(7)) else {
                    self.note("a torus face with no loop has no reference direction");
                    return Vec::new();
                };
                let Some((a, e1)) = frame(xf.vector(axis), xf.vector(rf)) else {
                    self.note("a torus face with no loop has a degenerate axis");
                    return Vec::new();
                };
                if big.partial_cmp(&small) != Some(std::cmp::Ordering::Greater) {
                    self.note("a self-intersecting torus face with no loop was not read");
                    return Vec::new();
                }
                let o = p3(centre);
                let e2 = cross(a, e1);
                let radial = |u: f64| add(scl(e1, u.cos()), scl(e2, u.sin()));
                let point = |u: f64, v: f64| {
                    add(
                        add(o, scl(radial(u), big + small * v.cos())),
                        scl(a, small * v.sin()),
                    )
                };
                // Vertices at u, v in {0, pi}.
                let mut vert = [[0u32; 2]; 2];
                for (ui, row) in vert.iter_mut().enumerate() {
                    for (vi, cell) in row.iter_mut().enumerate() {
                        *cell = c.vertex(point(ui as f64 * PI, vi as f64 * PI));
                    }
                }
                // Half circles of the two equators, and of the tube at u = 0, pi.
                let mut h = [[0u32; 2]; 2];
                for (vi, row) in h.iter_mut().enumerate() {
                    let rho = if vi == 0 { big + small } else { big - small };
                    for (k, cell) in row.iter_mut().enumerate() {
                        let seg = Seg::Arc {
                            c: o,
                            ex: scl(e1, rho),
                            ey: scl(e2, rho),
                            t0: k as f64 * PI,
                            t1: (k + 1) as f64 * PI,
                        };
                        *cell = c.edge(vert[k][vi], vert[1 - k][vi], &seg);
                    }
                }
                let mut m = [[0u32; 2]; 2];
                for (ui, row) in m.iter_mut().enumerate() {
                    let rad = radial(ui as f64 * PI);
                    for (j, cell) in row.iter_mut().enumerate() {
                        let seg = Seg::Arc {
                            c: add(o, scl(rad, big)),
                            ex: scl(rad, small),
                            ey: scl(a, small),
                            t0: j as f64 * PI,
                            t1: (j + 1) as f64 * PI,
                        };
                        *cell = c.edge(vert[ui][j], vert[ui][1 - j], &seg);
                    }
                }
                let mut out = Vec::new();
                for k in 0..2 {
                    for j in 0..2 {
                        let mut uses = vec![
                            EdgeUse {
                                edge: h[j][k],
                                reversed: false,
                            },
                            EdgeUse {
                                edge: m[1 - k][j],
                                reversed: false,
                            },
                            EdgeUse {
                                edge: h[1 - j][k],
                                reversed: true,
                            },
                            EdgeUse {
                                edge: m[k][j],
                                reversed: true,
                            },
                        ];
                        if reversed {
                            uses.reverse();
                            for u in &mut uses {
                                u.reversed = !u.reversed;
                            }
                        }
                        let l = c.loop_of(uses);
                        out.push(c.face(surface, vec![l], reversed, true, colour));
                    }
                }
                out
            }
            _ => {
                self.note("a face with no loop on a surface that is not a whole sphere or torus");
                Vec::new()
            }
        }
    }
}

/// A unit axis and a unit reference perpendicular to it.
fn frame(axis: P3, reference: P3) -> Option<(P3, P3)> {
    let a = unit(axis)?;
    let r = sub(reference, scl(a, dot(reference, a)));
    let e = unit(r).or_else(|| unit(perp(a)))?;
    Some((a, e))
}

/// Whether every edge of the faces is used an even number of times.
fn shell_is_closed(b: &Brep<f64>, faces: &[u32]) -> bool {
    let mut count: HashMap<u32, u32> = HashMap::new();
    for f in faces {
        let Some(face) = b.faces.get(*f as usize) else {
            return false;
        };
        for l in &face.loops {
            for u in &b.loops[*l as usize].edges {
                *count.entry(u.edge).or_default() += 1;
            }
        }
    }
    !count.is_empty() && count.values().all(|n| *n >= 2 && n % 2 == 0)
}

/// The signed volume of a set of faces.
fn volume_of(b: &mut Brep<f64>, faces: &[u32]) -> f64 {
    let all = std::mem::take(&mut b.faces);
    b.faces = faces.iter().map(|f| all[*f as usize].clone()).collect();
    let v = b
        .tessellate(&TessellationOptions::default())
        .signed_volume();
    b.faces = all;
    if v.is_finite() { v } else { f64::NAN }
}

/// The colour a direct-colour attribute holds, as sRGB.
fn direct_colour(name: &str, body: &[Prim]) -> Option<[f32; 3]> {
    match name {
        "rgb_color-st-attrib" => {
            let nums: Vec<f64> = body
                .iter()
                .filter_map(|p| match p {
                    Prim::Real(v) => Some(*v),
                    Prim::Int(v) => Some(*v as f64),
                    _ => None,
                })
                .collect();
            let rgb = match nums.as_slice() {
                [r, g, b] => [*r, *g, *b],
                [r, g, b, a] if *a == 1.0 => [*r, *g, *b],
                _ => return None,
            };
            rgb.iter()
                .all(|v| (0.0..=1.0).contains(v))
                .then(|| rgb.map(|v| v as f32))
        }
        "truecolor-adesk-attrib" => {
            let packed = body.iter().rev().find_map(|p| match p {
                Prim::Int(v) => Some(*v),
                _ => None,
            })?;
            let packed = u32::try_from(packed)
                .ok()
                .or_else(|| i32::try_from(packed).ok().map(i32::cast_unsigned))?;
            (packed >> 24 == 0xc2).then(|| unpack(packed))
        }
        "entatt_color-bt-attrib" => {
            let text = body.iter().rev().find_map(|p| match p {
                Prim::Str(s) => Some(s.as_str()),
                _ => None,
            })?;
            if text.is_empty() || !text.bytes().all(|b| b.is_ascii_digit()) {
                return None;
            }
            let packed = text.parse::<u32>().ok().filter(|v| *v <= 0xff_ffff)?;
            Some(unpack(packed))
        }
        _ => None,
    }
}

fn unpack(packed: u32) -> [f32; 3] {
    let ch = |shift: u32| ((packed >> shift) & 0xff) as f32 / 255.0;
    [ch(16), ch(8), ch(0)]
}
