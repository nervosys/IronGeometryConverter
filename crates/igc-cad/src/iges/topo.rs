//! Faces and topology: trimmed surfaces (144, 142, 143, 141), the B-rep
//! entities of IGES (186 manifold solid, 514 shell, 510 face, 508 loop, 504
//! edge list, 502 vertex list) and the builder that turns them into an
//! `igc_geom::Brep`.
//!
//! Follows cadmpeg-codec-iges 0.6.12 `entities/trimming.rs` (142, 143, 144
//! and the 141 boundary), `entities/brep.rs` (the 186-514 hierarchy) and
//! `entities/composite.rs` (loops from composite curves).
//!
//! Changes from cadmpeg:
//!
//! - Loops become edges of the engine's own B-rep, each edge's curve a line,
//!   circle or NURBS, with end vertices welded by a tolerance of one part in
//!   a million of the model's size; the tessellator trims in the surface's
//!   own parameter space from those 3-D edges, so a trimming curve that the
//!   file wrote only in parameter space is first carried into model space
//!   through the surface.
//! - A 144 with no outer boundary, and every untrimmed NURBS surface, is
//!   bounded by the surface's own parameter-domain edges.
//! - cadmpeg records a trimmed surface's loops' orientation from the
//!   surface's parameter space; here the orientation is left for the
//!   tessellator to infer from geometry, which it does for every surface
//!   kind, and a loop that does not close is closed through its end points
//!   and noted.
//! - The 186-514 hierarchy shares edges between faces as the file does.

use super::entity::Reader;
use super::seg::*;
use super::surf::*;
use super::xf::*;
use igc_geom::brep::{Brep, BrepEdge, EdgeUse, Face, Loop, Shell, Solid, Surface};
use igc_geom::nurbs::NurbsCurve;
use std::collections::HashMap;

/// One face as the file describes it, before topology is built.
#[derive(Debug, Clone)]
pub struct FaceSpec {
    pub surf: SurfDef,
    /// Outer loop first.
    pub loops: Vec<Chain>,
    pub reversed: bool,
    /// The DE colour field of the face's entity (or its surface's).
    pub colour: i64,
}

impl Reader<'_> {
    /// A 142 curve on a surface as a chain in model space.
    pub fn curve_on_surface(
        &mut self,
        de: i64,
        surf: &SurfDef,
        parent: &Xf,
        depth: u32,
    ) -> Option<Chain> {
        let (_, e, rec) = self.entity(de)?;
        if e.kind != 142 {
            // A bare curve is accepted as the 3-D curve.
            return self.curve(de, parent, depth + 1);
        }
        let own = self.own_xf(&e)?;
        let xf = parent.after(&own);
        let (bptr, cptr) = (rec.int_or(2, 0), rec.int_or(3, 0));
        let mut chain = if cptr > 0 {
            self.curve(cptr, &xf, depth + 1)
        } else {
            None
        };
        if chain.is_none() && bptr > 0 {
            chain = self.parametric_curve(bptr, surf, depth + 1);
        }
        let mut chain = chain?;
        orient_chain(&mut chain);
        Some(chain)
    }

    /// A 141 boundary: its curves joined into one loop.
    fn boundary_141(&mut self, de: i64, surf: &SurfDef, parent: &Xf, depth: u32) -> Option<Chain> {
        let (_, e, rec) = self.entity(de)?;
        if e.kind != 141 {
            return self.curve_on_surface(de, surf, parent, depth + 1);
        }
        let own = self.own_xf(&e)?;
        let xf = parent.after(&own);
        let kind = rec.int_or(0, 0);
        let n = (rec.int(3)?.max(0) as usize).min(rec.len() / 3);
        let mut chain: Chain = Vec::new();
        let mut at = 4;
        for _ in 0..n {
            let curve = rec.int(at)?;
            let sense = rec.int_or(at + 1, 1);
            let k = rec.int_or(at + 2, 0).max(0) as usize;
            at += 3 + k;
            let mut part = if kind == 1 {
                self.parametric_curve(curve, surf, depth + 1)
            } else {
                self.curve(curve, &xf, depth + 1)
            }?;
            if sense == 2 {
                part = reverse_chain(&part);
            }
            chain.extend(part);
        }
        if chain.is_empty() {
            return None;
        }
        orient_chain(&mut chain);
        Some(chain)
    }

    /// A 144 trimmed surface.
    pub fn trimmed_144(&mut self, de: i64, parent: &Xf) -> Option<FaceSpec> {
        let (_, e, rec) = self.entity(de)?;
        let xf = parent.after(&self.own_xf(&e)?);
        let surf_de = rec.int(0)?;
        let surf = self.surface(surf_de, &xf, 0)?;
        let n1 = rec.int_or(1, 0);
        let n2 = (rec.int_or(2, 0).max(0) as usize).min(rec.len().saturating_sub(3));
        let outer_de = rec.int_or(3, 0);
        let mut loops: Vec<Chain> = Vec::new();
        if n1 != 0 && outer_de > 0 {
            match self.curve_on_surface(outer_de, &surf, &xf, 0) {
                Some(c) => loops.push(c),
                None => {
                    self.note(
                        "a trimmed surface was dropped: its outer boundary could not be read",
                    );
                    return None;
                }
            }
        } else {
            match natural_boundary(&surf) {
                Some(c) => loops.push(c),
                None => {
                    self.note("a trimmed surface was dropped: it has no outer boundary and its surface has no parameter bounds");
                    return None;
                }
            }
        }
        for i in 0..n2 {
            let Some(inner) = rec.int(4 + i) else { break };
            match self.curve_on_surface(inner, &surf, &xf, 0) {
                Some(c) => loops.push(c),
                None => self.note(
                    "an inner boundary of a trimmed surface could not be read and was left out",
                ),
            }
        }
        Some(FaceSpec {
            colour: self.face_colour(&e, surf_de),
            surf,
            loops,
            reversed: false,
        })
    }

    /// A 143 bounded surface.
    pub fn bounded_143(&mut self, de: i64, parent: &Xf) -> Option<FaceSpec> {
        let (_, e, rec) = self.entity(de)?;
        let xf = parent.after(&self.own_xf(&e)?);
        let surf_de = rec.int(1)?;
        let surf = self.surface(surf_de, &xf, 0)?;
        let n = (rec.int(2)?.max(0) as usize).min(rec.len().saturating_sub(3));
        let mut loops = Vec::new();
        for i in 0..n {
            let b = rec.int(3 + i)?;
            match self.boundary_141(b, &surf, &xf, 0) {
                Some(c) => loops.push(c),
                None if loops.is_empty() => {
                    self.note(
                        "a bounded surface was dropped: its outer boundary could not be read",
                    );
                    return None;
                }
                None => self.note(
                    "an inner boundary of a bounded surface could not be read and was left out",
                ),
            }
        }
        if loops.is_empty() {
            loops.push(natural_boundary(&surf)?);
        }
        Some(FaceSpec {
            colour: self.face_colour(&e, surf_de),
            surf,
            loops,
            reversed: false,
        })
    }

    /// A surface standing alone: a face when it has bounds of its own.
    pub fn untrimmed(&mut self, de: i64, parent: &Xf) -> Option<FaceSpec> {
        let (_, e, rec) = self.entity(de)?;
        let xf = parent.after(&self.own_xf(&e)?);
        let surf = self.surface(de, parent, 0)?;
        let outer = if e.kind == 108 {
            // A bounded plane (form 1) carries its boundary curve.
            let ptr = rec.int_or(4, 0);
            if ptr > 0 {
                self.curve_on_surface(ptr, &surf, &xf, 0)?
            } else {
                return None;
            }
        } else {
            natural_boundary(&surf)?
        };
        Some(FaceSpec {
            colour: e.colour,
            surf,
            loops: vec![outer],
            reversed: false,
        })
    }

    /// The colour field of a face entity, else its surface's.
    fn face_colour(&mut self, e: &super::lex::DirEntry, surf_de: i64) -> i64 {
        if e.colour != 0 {
            return e.colour;
        }
        self.file.entry(surf_de).map(|(_, s)| s.colour).unwrap_or(0)
    }
}

/// The boundary of a surface's parameter rectangle, as a closed chain of
/// model-space curves.
pub fn natural_boundary(surf: &SurfDef) -> Option<Chain> {
    let (u0, u1, v0, v1) = surf.domain()?;
    if !(u1 > u0 && v1 > v0) {
        return None;
    }
    // An exact boundary from a clamped net.
    if let Surface::Nurbs(n) = &surf.surface
        && let Some(c) = exact_boundary(n)
    {
        return Some(c);
    }
    if let Some(c) = analytic_boundary(&surf.param) {
        return Some(c);
    }
    let side = |a: (f64, f64), b: (f64, f64)| -> Option<Seg> {
        let pts: Vec<P3> = (0..=48)
            .map(|i| {
                let t = i as f64 / 48.0;
                surf.eval(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
            })
            .collect::<Option<_>>()?;
        polyline_nurbs(&pts).map(Seg::Nurbs)
    };
    let sides = [
        side((u0, v0), (u1, v0))?,
        side((u1, v0), (u1, v1))?,
        side((u1, v1), (u0, v1))?,
        side((u0, v1), (u0, v0))?,
    ];
    Some(
        sides
            .into_iter()
            .filter(|s| !s.is_degenerate(1e-12))
            .collect(),
    )
}

/// `seg` turned by `angle` about the line through `o` along `d`.
fn rotate_seg(seg: &Seg, o: P3, d: P3, angle: f64) -> Seg {
    let rot = |p: P3| rotate_about(p, o, d, angle);
    match seg {
        Seg::Line { a, b } => Seg::Line {
            a: rot(*a),
            b: rot(*b),
        },
        Seg::Arc { c, ex, ey, t0, t1 } => {
            let c2 = rot(*c);
            Seg::Arc {
                c: c2,
                ex: sub(rot(add(*c, *ex)), c2),
                ey: sub(rot(add(*c, *ey)), c2),
                t0: *t0,
                t1: *t1,
            }
        }
        Seg::Nurbs(n) => {
            let mut r = n.clone();
            for p in &mut r.control_points {
                *p = vec3(rot(p3(*p)));
            }
            Seg::Nurbs(r)
        }
    }
}

/// `seg` moved by `d`.
fn shift_seg(seg: &Seg, d: P3) -> Seg {
    match seg {
        Seg::Line { a, b } => Seg::Line {
            a: add(*a, d),
            b: add(*b, d),
        },
        Seg::Arc { c, ex, ey, t0, t1 } => Seg::Arc {
            c: add(*c, d),
            ex: *ex,
            ey: *ey,
            t0: *t0,
            t1: *t1,
        },
        Seg::Nurbs(n) => {
            let mut r = n.clone();
            for p in &mut r.control_points {
                *p = vec3(add(p3(*p), d));
            }
            Seg::Nurbs(r)
        }
    }
}

/// The exact boundary of a swept, ruled or revolved surface's parameter
/// rectangle: its generating curves, the rulings and the circles the
/// profile's ends turn through. cadmpeg samples the sides instead.
fn analytic_boundary(param: &Param) -> Option<Chain> {
    let mut out: Chain = Vec::new();
    match param {
        Param::Swept { c, d } => {
            let (a, b) = (c.first()?.start(), c.last()?.end());
            out.extend(c.iter().cloned());
            out.push(Seg::Line {
                a: b,
                b: add(b, *d),
            });
            out.extend(reverse_chain(&c.iter().map(|s| shift_seg(s, *d)).collect()));
            out.push(Seg::Line {
                a: add(a, *d),
                b: a,
            });
        }
        Param::Ruled { c1, c2 } => {
            out.extend(c1.iter().cloned());
            out.push(Seg::Line {
                a: c1.last()?.end(),
                b: c2.last()?.end(),
            });
            out.extend(reverse_chain(c2));
            out.push(Seg::Line {
                a: c2.first()?.start(),
                b: c1.first()?.start(),
            });
        }
        Param::Revolution {
            axis_o,
            axis_d,
            profile,
            a0,
            a1,
        } => {
            let k = unit(*axis_d)?;
            let arc = |p: P3, from: f64, to: f64| -> Seg {
                let centre = add(*axis_o, scl(k, dot(k, sub(p, *axis_o))));
                let ex = sub(p, centre);
                Seg::Arc {
                    c: centre,
                    ex,
                    ey: cross(k, ex),
                    t0: from,
                    t1: to,
                }
            };
            let at = |angle: f64| -> Chain {
                profile
                    .iter()
                    .map(|s| rotate_seg(s, *axis_o, k, angle))
                    .collect()
            };
            out.extend(at(*a0));
            out.push(arc(profile.last()?.end(), *a0, *a1));
            out.extend(reverse_chain(&at(*a1)));
            out.push(arc(profile.first()?.start(), *a1, *a0));
        }
        _ => return None,
    }
    // Drop the sides that collapse (a profile end on the axis); the rest of
    // the loop stays closed.
    out.retain(|s| !s.is_degenerate(1e-12));
    (out.len() >= 2).then_some(out)
}

fn clamped(knots: &[f64], degree: usize) -> bool {
    let n = knots.len();
    n > 2 * degree + 1
        && knots[..=degree].iter().all(|k| *k == knots[0])
        && knots[n - degree - 1..].iter().all(|k| *k == knots[n - 1])
}

/// The four edges of a clamped NURBS patch: its outer rows of poles.
fn exact_boundary(n: &igc_geom::nurbs::NurbsSurface<f64>) -> Option<Chain> {
    if !clamped(&n.knots_u.values, n.degree_u) || !clamped(&n.knots_v.values, n.degree_v) {
        return None;
    }
    let (cu, cv) = (n.count_u, n.count_v);
    let row = |i: usize| -> Option<NurbsCurve<f64>> {
        // u fixed at pole row i: a curve in v.
        NurbsCurve::new(
            n.degree_v,
            (0..cv).map(|j| n.control_points[i * cv + j]).collect(),
            (0..cv).map(|j| n.weights[i * cv + j]).collect(),
            n.knots_v.clone(),
        )
        .ok()
    };
    let col = |j: usize| -> Option<NurbsCurve<f64>> {
        NurbsCurve::new(
            n.degree_u,
            (0..cu).map(|i| n.control_points[i * cv + j]).collect(),
            (0..cu).map(|i| n.weights[i * cv + j]).collect(),
            n.knots_u.clone(),
        )
        .ok()
    };
    let sides = [
        Seg::Nurbs(col(0)?),
        Seg::Nurbs(row(cu - 1)?),
        Seg::Nurbs(col(cv - 1)?).reversed(),
        Seg::Nurbs(row(0)?).reversed(),
    ];
    // The u = u0 side runs along u at v = v0; counter-clockwise in (u, v):
    // along v0, up u1, back along v1, down u0.
    Some(
        sides
            .into_iter()
            .filter(|s| !s.is_degenerate(1e-12))
            .collect(),
    )
}

// ---- the B-rep builder ---------------------------------------------------

/// Welds points that lie within a tolerance, so edges of different faces
/// that meet share vertices.
pub struct Weld {
    tol: f64,
    cells: HashMap<[i64; 3], Vec<u32>>,
}

impl Weld {
    pub fn new(tol: f64) -> Self {
        Weld {
            tol: tol.max(1e-12),
            cells: HashMap::new(),
        }
    }

    fn cell(&self, p: P3) -> [i64; 3] {
        let c = |v: f64| (v / self.tol).floor().clamp(-1e15, 1e15) as i64;
        [c(p[0]), c(p[1]), c(p[2])]
    }

    /// The index of an existing vertex within tolerance, or a new one.
    pub fn vertex(&mut self, vertices: &mut Vec<igc_core::Vec3<f64>>, p: P3) -> u32 {
        let c = self.cell(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let key = [c[0] + dx, c[1] + dy, c[2] + dz];
                    if let Some(list) = self.cells.get(&key) {
                        for &i in list {
                            if dist(p3v(vertices[i as usize]), p) <= self.tol {
                                return i;
                            }
                        }
                    }
                }
            }
        }
        vertices.push(vec3(p));
        let i = (vertices.len() - 1) as u32;
        self.cells.entry(c).or_default().push(i);
        i
    }
}

/// Whether `p` lies within `eps` of the segment, by dense sampling.
fn near_seg(p: P3, seg: &Seg, eps: f64) -> bool {
    let pts = match seg {
        Seg::Line { a, b } => vec![*a, *b],
        _ => (0..=64).map(|i| seg.at(i as f64 / 64.0)).collect(),
    };
    pts.windows(2).any(|w| {
        let d = sub(w[1], w[0]);
        let l2 = dot(d, d);
        let t = if l2 > 0.0 {
            (dot(sub(p, w[0]), d) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        dist(p, add(w[0], scl(d, t))) <= eps
    })
}

fn p3v(v: igc_core::Vec3<f64>) -> P3 {
    [v.c[0], v.c[1], v.c[2]]
}

/// An edge made from a chain segment: the segment, the edge, and the vertex
/// the stored edge starts at.
type SharedEdge = (Seg, u32, u32);

pub struct Builder {
    pub brep: Brep<f64>,
    weld: Weld,
    pub tol: f64,
    /// Loops whose end points did not meet within tolerance.
    pub open_loops: usize,
    pub dropped_faces: usize,
    /// Shared edges of the 186-514 hierarchy, by (list DE, index).
    edge_of: HashMap<(i64, usize), u32>,
    /// Edges made from chains, by end vertices: the segment, the edge, and the
    /// vertex the stored edge starts at.
    shared: HashMap<(u32, u32), Vec<SharedEdge>>,
    /// Colour field of each face, in `brep.faces` order.
    pub face_colours: Vec<i64>,
}

impl Builder {
    pub fn new(name: &str, tol: f64) -> Self {
        Builder {
            brep: Brep::new().with_name(name),
            weld: Weld::new(tol),
            tol,
            open_loops: 0,
            dropped_faces: 0,
            edge_of: HashMap::new(),
            shared: HashMap::new(),
            face_colours: Vec::new(),
        }
    }

    pub fn vertex(&mut self, p: P3) -> u32 {
        self.weld.vertex(&mut self.brep.vertices, p)
    }

    /// The edge for `seg` between two vertices, shared with an earlier face's
    /// copy of the same boundary, and whether this use runs against it.
    ///
    /// IGES trimmed surfaces each carry their own copy of a boundary shared
    /// with a neighbour; welding the copies into one edge is what lets the
    /// tessellator see the neighbour (it settles which side of a sphere a face
    /// is on from the face across a shared edge).
    fn edge_for(&mut self, seg: &Seg, a: u32, b: u32) -> EdgeUse {
        let key = (a.min(b), a.max(b));
        let mid = seg.at(0.5);
        let q25 = seg.at(0.25);
        let near = 100.0 * self.tol.max(1e-9);
        if let Some(list) = self.shared.get(&key) {
            for (stored, edge, sa) in list {
                if !near_seg(mid, stored, near) {
                    continue;
                }
                let reversed = if a != b {
                    *sa != a
                } else {
                    // A closed edge: compare which way round it runs.
                    dist(q25, stored.at(0.25)) > dist(q25, stored.at(0.75))
                };
                return EdgeUse {
                    edge: *edge,
                    reversed,
                };
            }
        }
        let curve = seg.to_curve();
        self.brep.curves.push(curve);
        let ci = (self.brep.curves.len() - 1) as u32;
        self.brep.edges.push(BrepEdge {
            start: a,
            end: b,
            curve: Some(ci),
            material: None,
        });
        let edge = (self.brep.edges.len() - 1) as u32;
        self.shared
            .entry(key)
            .or_default()
            .push((seg.clone(), edge, a));
        EdgeUse {
            edge,
            reversed: false,
        }
    }

    /// A loop of edges along `chain`, closed through its end points.
    fn chain_loop(&mut self, chain: &Chain) -> Option<u32> {
        let segs: Vec<&Seg> = chain
            .iter()
            .filter(|s| !s.is_degenerate(self.tol))
            .collect();
        if segs.is_empty() {
            return None;
        }
        let n = segs.len();
        let first = self.vertex(segs[0].start());
        let gap = dist(segs[n - 1].end(), segs[0].start());
        if gap > 10.0 * self.tol.max(1e-9) {
            self.open_loops += 1;
        }
        let mut starts = Vec::with_capacity(n);
        starts.push(first);
        for s in &segs[1..] {
            starts.push(self.vertex(s.start()));
        }
        let mut uses = Vec::with_capacity(n);
        for (k, s) in segs.iter().enumerate() {
            let end = if k + 1 < n { starts[k + 1] } else { first };
            uses.push(self.edge_for(s, starts[k], end));
        }
        self.brep.loops.push(Loop { edges: uses });
        Some((self.brep.loops.len() - 1) as u32)
    }

    pub fn add_surface(&mut self, s: &SurfDef) -> u32 {
        self.brep.surfaces.push(s.surface.clone());
        (self.brep.surfaces.len() - 1) as u32
    }

    /// Add a face from a spec; its index.
    pub fn add_face(&mut self, spec: &FaceSpec, material: Option<u32>) -> Option<u32> {
        let mut loops = Vec::new();
        for (i, chain) in spec.loops.iter().enumerate() {
            match self.chain_loop(chain) {
                Some(l) => loops.push(l),
                None if i == 0 => {
                    self.dropped_faces += 1;
                    return None;
                }
                None => {}
            }
        }
        let surface = self.add_surface(&spec.surf);
        self.brep.faces.push(Face {
            surface,
            loops,
            reversed: spec.reversed ^ spec.surf.flip,
            material,
            loops_oriented: false,
        });
        self.face_colours.push(spec.colour);
        Some((self.brep.faces.len() - 1) as u32)
    }

    /// Group faces into a shell, calling it closed when every edge of the
    /// faces is met by another face (counted by end vertices, so it holds
    /// for faces that each carry their own copy of a shared edge).
    pub fn add_shell(&mut self, faces: Vec<u32>) {
        if faces.is_empty() {
            return;
        }
        let closed = self.is_closed(&faces);
        self.brep.shells.push(Shell { faces, closed });
        if closed {
            self.brep.solids.push(Solid {
                outer_shell: (self.brep.shells.len() - 1) as u32,
                voids: Vec::new(),
            });
        }
    }

    fn is_closed(&self, faces: &[u32]) -> bool {
        let mut count: HashMap<(u32, u32), i32> = HashMap::new();
        for f in faces {
            let Some(face) = self.brep.faces.get(*f as usize) else {
                return false;
            };
            for l in &face.loops {
                for u in &self.brep.loops[*l as usize].edges {
                    let e = &self.brep.edges[u.edge as usize];
                    let key = (e.start.min(e.end), e.start.max(e.end));
                    *count.entry(key).or_default() += 1;
                }
            }
        }
        !count.is_empty() && count.values().all(|c| *c >= 2 && c % 2 == 0)
    }

    // ---- 186-514 ---------------------------------------------------------

    /// An edge of the 186-514 hierarchy, shared between the loops that use it.
    fn shared_edge(
        &mut self,
        r: &mut Reader<'_>,
        list: i64,
        index: usize,
        parent: &Xf,
    ) -> Option<u32> {
        if let Some(e) = self.edge_of.get(&(list, index)) {
            return Some(*e);
        }
        let (_, e, rec) = r.entity(list)?;
        if e.kind != 504 {
            return None;
        }
        let xf = parent.after(&r.own_xf(&e)?);
        let n = rec.int(0)?.max(0) as usize;
        if index == 0 || index > n.min(rec.len() / 5) {
            return None;
        }
        let at = 1 + (index - 1) * 5;
        let curve_de = rec.int(at)?;
        let (svp, sv, tvp, tv) = (
            rec.int(at + 1)?,
            rec.int(at + 2)?,
            rec.int(at + 3)?,
            rec.int(at + 4)?,
        );
        let a = self.list_vertex(r, svp, sv as usize, parent)?;
        let b = self.list_vertex(r, tvp, tv as usize, parent)?;
        let mut chain = r.curve(curve_de, &xf, 0)?;
        orient_chain(&mut chain);
        if dist(chain[0].start(), a) > dist(chain[0].start(), b)
            && dist(chain[chain.len() - 1].end(), b) > dist(chain[chain.len() - 1].end(), a)
        {
            chain = reverse_chain(&chain);
        }
        let va = self.vertex(a);
        let vb = self.vertex(b);
        let curve = match chain.as_slice() {
            [one] => one.to_curve(),
            _ => igc_geom::brep::Curve::Nurbs(chain_nurbs(&chain)?),
        };
        self.brep.curves.push(curve);
        let ci = (self.brep.curves.len() - 1) as u32;
        self.brep.edges.push(BrepEdge {
            start: va,
            end: vb,
            curve: Some(ci),
            material: None,
        });
        let idx = (self.brep.edges.len() - 1) as u32;
        self.edge_of.insert((list, index), idx);
        Some(idx)
    }

    /// The point of a 502 vertex list entry (1-based index).
    fn list_vertex(
        &mut self,
        r: &mut Reader<'_>,
        list: i64,
        index: usize,
        parent: &Xf,
    ) -> Option<P3> {
        let (_, e, rec) = r.entity(list)?;
        if e.kind != 502 {
            return None;
        }
        let xf = parent.after(&r.own_xf(&e)?);
        let n = rec.int(0)?.max(0) as usize;
        if index == 0 || index > n.min(rec.len() / 3) {
            return None;
        }
        Some(xf.point(rec.point(1 + (index - 1) * 3)?))
    }

    /// A 508 loop of the 186-514 hierarchy.
    fn msbo_loop(&mut self, r: &mut Reader<'_>, de: i64, parent: &Xf) -> Option<u32> {
        let (_, e, rec) = r.entity(de)?;
        if e.kind != 508 {
            return None;
        }
        let xf = parent.after(&r.own_xf(&e)?);
        let n = rec.int(0)?.max(0) as usize;
        let mut at = 1;
        let mut uses = Vec::new();
        for _ in 0..n.min(rec.len()) {
            let kind = rec.int(at)?;
            let list = rec.int(at + 1)?;
            let index = rec.int(at + 2)?;
            let agrees = rec.int_or(at + 3, 1) != 0;
            let k = rec.int_or(at + 4, 0).max(0) as usize;
            at += 5 + 2 * k;
            if kind != 0 {
                // A vertex entry marks a point where the loop pinches; there
                // is no edge to carry.
                continue;
            }
            let edge = self.shared_edge(r, list, index.max(0) as usize, &xf)?;
            uses.push(EdgeUse {
                edge,
                reversed: !agrees,
            });
        }
        if uses.is_empty() {
            return None;
        }
        self.brep.loops.push(Loop { edges: uses });
        Some((self.brep.loops.len() - 1) as u32)
    }

    /// A 510 face of the 186-514 hierarchy.
    fn msbo_face(
        &mut self,
        r: &mut Reader<'_>,
        de: i64,
        agrees: bool,
        flip: bool,
        parent: &Xf,
    ) -> Option<u32> {
        let (_, e, rec) = r.entity(de)?;
        if e.kind != 510 {
            return None;
        }
        let xf = parent.after(&r.own_xf(&e)?);
        let surf_de = rec.int(0)?;
        let surf = r.surface(surf_de, &xf, 0)?;
        let n = rec.int(1)?.max(0) as usize;
        let mut loops = Vec::new();
        for i in 0..n.min(rec.len().saturating_sub(3)) {
            if let Some(l) = self.msbo_loop(r, rec.int(3 + i)?, &xf) {
                loops.push(l);
            }
        }
        if loops.is_empty() {
            return None;
        }
        let surface = self.add_surface(&surf);
        let colour = if e.colour != 0 {
            e.colour
        } else {
            r.file.entry(surf_de).map(|(_, s)| s.colour).unwrap_or(0)
        };
        self.brep.faces.push(Face {
            surface,
            loops,
            reversed: !agrees ^ flip,
            material: None,
            loops_oriented: false,
        });
        self.face_colours.push(colour);
        Some((self.brep.faces.len() - 1) as u32)
    }

    /// A 514 shell; its index when any face was read.
    fn msbo_shell(
        &mut self,
        r: &mut Reader<'_>,
        de: i64,
        flip: bool,
        parent: &Xf,
    ) -> Option<usize> {
        let (_, e, rec) = r.entity(de)?;
        if e.kind != 514 {
            return None;
        }
        let xf = parent.after(&r.own_xf(&e)?);
        let n = rec.int(0)?.max(0) as usize;
        let mut faces = Vec::new();
        for i in 0..n.min(rec.len() / 2) {
            let face = rec.int(1 + 2 * i)?;
            let agrees = rec.int_or(2 + 2 * i, 1) != 0;
            match self.msbo_face(r, face, agrees, flip, &xf) {
                Some(f) => faces.push(f),
                None => r.note("a face of a B-rep shell could not be read"),
            }
        }
        if faces.is_empty() {
            return None;
        }
        let closed = e.form == 1;
        self.brep.shells.push(Shell { faces, closed });
        Some(self.brep.shells.len() - 1)
    }

    /// A 186 manifold solid B-rep object (or a bare 514 shell).
    pub fn msbo(&mut self, r: &mut Reader<'_>, de: i64, parent: &Xf) -> bool {
        let Some((_, e, rec)) = r.entity(de) else {
            return false;
        };
        let Some(own) = r.own_xf(&e) else {
            return false;
        };
        let xf = parent.after(&own);
        if e.kind == 514 {
            return self.msbo_shell(r, de, false, parent).is_some();
        }
        let Some(shell_de) = rec.int(0) else {
            return false;
        };
        let outward = rec.int_or(1, 1) != 0;
        let Some(outer) = self.msbo_shell(r, shell_de, !outward, &xf) else {
            return false;
        };
        let nv = rec.int_or(2, 0).max(0) as usize;
        let mut voids = Vec::new();
        for i in 0..nv.min(rec.len() / 2) {
            let (Some(v), flag) = (rec.int(3 + 2 * i), rec.int_or(4 + 2 * i, 1)) else {
                break;
            };
            if let Some(s) = self.msbo_shell(r, v, flag == 0, &xf) {
                voids.push(s as u32);
            }
        }
        // A solid wants a closed outer shell; the object says it is one.
        self.brep.shells[outer].closed = true;
        for v in &voids {
            self.brep.shells[*v as usize].closed = true;
        }
        self.brep.solids.push(Solid {
            outer_shell: outer as u32,
            voids,
        });
        true
    }
}
