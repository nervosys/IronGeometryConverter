//! From the TShape graph to `igc_geom` B-reps: compounds, solids, shells,
//! faces, wires, edges and vertices, placed by their locations and turned by
//! their orientations.
//!
//! Follows cadmpeg-codec-freecad 0.6.12 `topology_transfer.rs` (`append_body`,
//! `append_shape_regions`, `append_shell_shape`, `append_face`, `ensure_edge`,
//! `ensure_vertex`, `edge_endpoint_uses`, `select_exact_curve_representation`
//! and the occurrence keying of shapes by TShape and location),
//! `topology_transfer/ring_order.rs` (the order of a wire's edges) and
//! `brep.rs` (`TopExp`'s face numbering, in `body_kind` and the face census,
//! which FreeCAD's per-face colours index).
//!
//! Changes from cadmpeg:
//!
//! - The output is `igc_geom::Brep`: one per solid, plus one for the faces
//!   and shells that belong to no solid, with every vertex, curve and surface
//!   placed in the shape's own frame (the root's location applied). cadmpeg
//!   emits its IR's arenas with the body's transform on the body.
//! - A face's loops are stored with the face on their left seen from
//!   outside: a wire is traversed reversed when its face is, as OCCT's
//!   orientations compose, so `loops_oriented` is set and the tessellator
//!   need not infer which side of a loop the face is on. cadmpeg keeps the
//!   edges as written and the senses beside them.
//! - Degenerate edges (the poles of a sphere, the apex of a cone) are left
//!   out of the loops; a loop's edges are put in traversal order when the
//!   file's order is not (cadmpeg's `ring_order`, ported).
//! - An edge is the curve trimmed to the edge's range; a parameter curve is
//!   not used. An edge with no 3-D curve is drawn straight and counted.
//! - A closed shell that comes out with negative volume and is its lump's
//!   only shell, or whose siblings all are, is turned inside out, and the
//!   other negative ones become voids (as the ACIS reader does).
//! - Each B-rep face remembers the number OCCT's `TopExp::MapShapes` gives
//!   its face, which is the index FreeCAD's per-face colour list uses.
//! - The walk is iterative and spends a bounded number of steps, so no
//!   graph, however shared, can run away.

use super::geom;
use super::shape::*;
use crate::common::seg::Seg;
use crate::common::xf::*;
use igc_geom::TessellationOptions;
use igc_geom::brep::{Brep, BrepEdge, EdgeUse, Face, Loop, Shell, Solid, Surface};
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{PI, TAU};

/// The most shape occurrences one walk visits.
const MAX_OCCURRENCES: usize = 4_000_000;
/// Closed shells per B-rep whose volume is checked for orientation.
const MAX_VOLUME_CHECKS: usize = 64;
/// Steps the search for a wire's traversal order may take.
const MAX_WIRE_STEPS: usize = 1 << 16;

/// One B-rep read from a shape file.
#[derive(Clone)]
pub struct Part {
    pub brep: Brep<f64>,
    /// The `TopExp::MapShapes` number (one-based) of each face of the B-rep.
    pub face_index: Vec<u32>,
}

/// Everything built from a shape file.
pub struct Model {
    pub parts: Vec<Part>,
    /// Things that were met and could not be done, with counts.
    pub notes: BTreeMap<String, usize>,
    /// How many distinct faces the shape has (the length of a per-face list).
    pub faces: usize,
    pub solids: usize,
}

/// A shape placed: which TShape, where, and whether its sense is turned.
#[derive(Clone, Copy)]
struct Occ {
    shape: usize,
    xf: Xf,
    rev: bool,
}

struct FaceOcc {
    occ: Occ,
    index: u32,
}

/// What building one B-rep keeps.
struct Ctx {
    brep: Brep<f64>,
    face_index: Vec<u32>,
    verts: HashMap<(usize, u32), (u32, P3)>,
    edges: HashMap<(usize, u32), Option<(u32, bool)>>,
    surfs: HashMap<(usize, u32), (u32, bool)>,
}

impl Ctx {
    fn new() -> Self {
        Ctx {
            brep: Brep::new(),
            face_index: Vec::new(),
            verts: HashMap::new(),
            edges: HashMap::new(),
            surfs: HashMap::new(),
        }
    }
}

struct Build<'a> {
    t: &'a Tables,
    notes: BTreeMap<String, usize>,
    /// Interned locations, by their rounded matrix; `0` is the identity.
    loc_ids: HashMap<[i64; 12], u32>,
    face_map: HashMap<(usize, u32), u32>,
}

/// Build every B-rep of a parsed shape.
pub fn build(t: &Tables) -> Model {
    let mut b = Build {
        t,
        notes: BTreeMap::new(),
        loc_ids: HashMap::new(),
        face_map: HashMap::new(),
    };
    let mut parts = Vec::new();
    let mut solids = 0usize;
    let mut loose: Vec<Vec<FaceOcc>> = Vec::new();
    let mut visits = 0usize;
    let mut stack: Vec<Occ> = Vec::new();
    for root in t.roots.iter().rev() {
        let xf = b.loc(root.loc);
        stack.push(Occ {
            shape: root.shape,
            xf,
            rev: root.orient == Orient::Reversed,
        });
    }
    while let Some(o) = stack.pop() {
        visits += 1;
        if visits > MAX_OCCURRENCES {
            b.note("the shape has more occurrences than are walked");
            break;
        }
        let Some(shape) = t.tshapes.get(o.shape) else {
            continue;
        };
        match shape.kind {
            Kind::Compound | Kind::CompSolid => {
                for u in shape.children.iter().rev() {
                    stack.push(b.child(&o, u));
                }
            }
            Kind::Solid => {
                solids += 1;
                let mut shells: Vec<Vec<FaceOcc>> = Vec::new();
                for u in &shape.children {
                    let so = b.child(&o, u);
                    match t.tshapes.get(so.shape).map(|s| s.kind) {
                        Some(Kind::Shell) => {
                            let faces = b.shell_faces(&so, &mut visits);
                            shells.push(faces);
                        }
                        Some(Kind::Face) => {
                            let f = b.face_occ(&so);
                            shells.push(vec![f]);
                        }
                        _ => b.note("a solid holds something other than shells"),
                    }
                }
                if let Some(p) = b.build_part(shells, true) {
                    parts.push(p);
                }
            }
            Kind::Shell => {
                let faces = b.shell_faces(&o, &mut visits);
                loose.push(faces);
            }
            Kind::Face => {
                let f = b.face_occ(&o);
                loose.push(vec![f]);
            }
            Kind::Wire | Kind::Edge | Kind::Vertex => {
                b.note("a wire, edge or vertex that bounds no face was not read");
            }
        }
    }
    if loose.iter().any(|s| !s.is_empty())
        && let Some(p) = b.build_part(loose, false)
    {
        parts.push(p);
    }
    Model {
        parts,
        notes: b.notes,
        faces: b.face_map.len(),
        solids,
    }
}

impl Build<'_> {
    fn note(&mut self, text: &str) {
        *self.notes.entry(text.to_string()).or_default() += 1;
    }

    /// The transform of location `i` (one-based; `0` is none).
    fn loc(&self, i: usize) -> Xf {
        i.checked_sub(1)
            .and_then(|i| self.t.locations.get(i))
            .copied()
            .unwrap_or(Xf::IDENTITY)
    }

    fn child(&self, parent: &Occ, u: &Use) -> Occ {
        Occ {
            shape: u.shape,
            xf: parent.xf.after(&self.loc(u.loc)),
            rev: parent.rev ^ (u.orient == Orient::Reversed),
        }
    }

    /// An identity for a transform, equal for equal ones.
    fn loc_id(&mut self, x: &Xf) -> u32 {
        if x.is_identity() {
            return 0;
        }
        let q = |v: f64| (v * 1e9).round() as i64;
        let key = [
            q(x.r[0][0]),
            q(x.r[0][1]),
            q(x.r[0][2]),
            q(x.r[1][0]),
            q(x.r[1][1]),
            q(x.r[1][2]),
            q(x.r[2][0]),
            q(x.r[2][1]),
            q(x.r[2][2]),
            q(x.t[0]),
            q(x.t[1]),
            q(x.t[2]),
        ];
        let next = self.loc_ids.len() as u32 + 1;
        *self.loc_ids.entry(key).or_insert(next)
    }

    fn face_occ(&mut self, o: &Occ) -> FaceOcc {
        let id = self.loc_id(&o.xf);
        let next = self.face_map.len() as u32 + 1;
        let index = *self.face_map.entry((o.shape, id)).or_insert(next);
        FaceOcc { occ: *o, index }
    }

    /// The faces of a shell, in the order `TopExp` meets them.
    fn shell_faces(&mut self, shell: &Occ, visits: &mut usize) -> Vec<FaceOcc> {
        let Some(s) = self.t.tshapes.get(shell.shape) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for u in &s.children {
            *visits += 1;
            let fo = self.child(shell, u);
            match self.t.tshapes.get(fo.shape).map(|s| s.kind) {
                Some(Kind::Face) => out.push(self.face_occ(&fo)),
                _ => self.note("a shell holds something other than faces"),
            }
        }
        out
    }

    // ---- one B-rep -----------------------------------------------------------

    fn build_part(&mut self, shells: Vec<Vec<FaceOcc>>, solid: bool) -> Option<Part> {
        let mut c = Ctx::new();
        let mut closed_shells: Vec<u32> = Vec::new();
        let mut volumes: Vec<f64> = Vec::new();
        let mut checks = 0usize;
        for faces in &shells {
            let mut made: Vec<u32> = Vec::new();
            for f in faces {
                made.extend(self.face(&mut c, f));
            }
            if made.is_empty() {
                continue;
            }
            let closed = shell_is_closed(&c.brep, &made);
            c.brep.shells.push(Shell {
                faces: made.clone(),
                closed,
            });
            if solid && closed {
                let idx = (c.brep.shells.len() - 1) as u32;
                checks += 1;
                let v = if checks <= MAX_VOLUME_CHECKS {
                    volume_of(&mut c.brep, &made)
                } else {
                    f64::NAN
                };
                closed_shells.push(idx);
                volumes.push(v);
            }
        }
        if checks > MAX_VOLUME_CHECKS {
            self.note("a solid has more closed shells than are checked for orientation");
        }
        if solid {
            self.solids(&mut c, &closed_shells, &volumes);
        }
        if c.brep.faces.is_empty() {
            return None;
        }
        Some(Part {
            brep: c.brep,
            face_index: c.face_index,
        })
    }

    /// Solids from closed shells, turning one that is inside out the right
    /// way round.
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
                    let faces = c.brep.shells[*s as usize].faces.clone();
                    for f in faces {
                        flip_face(&mut c.brep, f);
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

    // ---- vertices and edges --------------------------------------------------

    fn vertex(&mut self, c: &mut Ctx, shape: usize, xf: &Xf) -> Option<(u32, P3)> {
        let id = self.loc_id(xf);
        if let Some(v) = c.verts.get(&(shape, id)) {
            return Some(*v);
        }
        let Some(Geom::Vertex { p }) = self.t.tshapes.get(shape).map(|s| &s.geom) else {
            return None;
        };
        let pos = xf.point(*p);
        if !finite(pos) {
            return None;
        }
        c.brep.vertices.push(vec3(pos));
        let v = ((c.brep.vertices.len() - 1) as u32, pos);
        c.verts.insert((shape, id), v);
        Some(v)
    }

    /// The B-rep edge of an edge shape placed by `xf`, and whether it has no
    /// length.
    fn edge(&mut self, c: &mut Ctx, shape: usize, xf: &Xf) -> Option<(u32, bool)> {
        let id = self.loc_id(xf);
        if let Some(e) = c.edges.get(&(shape, id)) {
            return *e;
        }
        let made = self.make_edge(c, shape, xf);
        c.edges.insert((shape, id), made);
        made
    }

    fn make_edge(&mut self, c: &mut Ctx, shape: usize, xf: &Xf) -> Option<(u32, bool)> {
        let t = self.t;
        let s = t.tshapes.get(shape)?;
        let Geom::Edge {
            degenerated,
            curves,
            pcurves,
            polygons,
        } = &s.geom
        else {
            return None;
        };
        let (mut start, mut end) = (None, None);
        for u in &s.children {
            if t.tshapes.get(u.shape).map(|s| s.kind) != Some(Kind::Vertex) {
                continue;
            }
            match u.orient {
                Orient::Forward if start.is_none() => start = Some(u),
                Orient::Reversed if end.is_none() => end = Some(u),
                _ => {}
            }
        }
        let (Some(su), Some(eu)) = (start, end) else {
            self.note("an edge does not have both a start and an end vertex");
            return None;
        };
        let (sv, sp) = self.vertex(c, su.shape, &xf.after(&self.loc(su.loc)))?;
        let (ev, ep) = self.vertex(c, eu.shape, &xf.after(&self.loc(eu.loc)))?;
        if *degenerated {
            // A pole or an apex: a point, not a curve.
            let seg = Seg::Line { a: sp, b: ep };
            return Some((make_edge(c, sv, ev, &seg), true));
        }
        let mut seg = None;
        if let Some(rep) = curves.first() {
            let curve = rep
                .curve
                .checked_sub(1)
                .and_then(|i| t.curves.get(i))
                .filter(|_| rep.range[0].is_finite() && rep.range[1].is_finite());
            if let Some(curve) = curve {
                let cx = xf.after(&self.loc(rep.loc));
                match geom::placed_segment(curve, rep.range[0], rep.range[1], &cx) {
                    Ok(s) => seg = Some(s),
                    Err(e) => self.note(&format!("an edge's curve was not read: {e}")),
                }
            }
        }
        let seg = match seg {
            Some(s) => s,
            None => {
                if curves.is_empty() {
                    if *pcurves > 0 || *polygons > 0 {
                        self.note("an edge has no 3-D curve (only parameter curves or polygons) and is drawn straight");
                    } else {
                        self.note("an edge has no curve and is drawn straight");
                    }
                }
                Seg::Line { a: sp, b: ep }
            }
        };
        let degenerate = seg.is_degenerate(1e-9);
        Some((make_edge(c, sv, ev, &seg), degenerate))
    }

    // ---- faces ------------------------------------------------------------------

    fn face(&mut self, c: &mut Ctx, f: &FaceOcc) -> Vec<u32> {
        let t = self.t;
        let Some(shape) = t.tshapes.get(f.occ.shape) else {
            return Vec::new();
        };
        let Geom::Face { surface, loc, .. } = &shape.geom else {
            return Vec::new();
        };
        if *surface == 0 {
            self.note("a face with only a triangulation and no surface was not read");
            return Vec::new();
        }
        // The loops first: the vertices they touch bound a surface that has
        // no bounds of its own.
        let mut loops: Vec<u32> = Vec::new();
        let mut hint: Vec<P3> = Vec::new();
        for wu in &shape.children {
            if t.tshapes.get(wu.shape).map(|s| s.kind) != Some(Kind::Wire) {
                continue;
            }
            let wire_occ = Occ {
                shape: wu.shape,
                xf: f.occ.xf.after(&self.loc(wu.loc)),
                rev: f.occ.rev ^ (wu.orient == Orient::Reversed),
            };
            if let Some(l) = self.wire_loop(c, &wire_occ, &mut hint) {
                loops.push(l);
            }
        }
        if loops.is_empty() {
            self.note("a face with no readable boundary was not read");
            return Vec::new();
        }
        let sxf = f.occ.xf.after(&self.loc(*loc));
        let sid = self.loc_id(&sxf);
        let Some(surf) = surface.checked_sub(1).and_then(|i| t.surfaces.get(i)) else {
            return Vec::new();
        };
        let procedural = needs_hint(surf);
        let cached = if procedural {
            None
        } else {
            c.surfs.get(&(*surface, sid)).copied()
        };
        let (si, flip) = match cached {
            Some(x) => x,
            None => match geom::surface(surf, &sxf, &hint) {
                Ok(m) => {
                    c.brep.surfaces.push(m.surface);
                    let x = ((c.brep.surfaces.len() - 1) as u32, m.flip);
                    if !procedural {
                        c.surfs.insert((*surface, sid), x);
                    }
                    x
                }
                Err(e) => {
                    self.note(&format!("a face's surface was not read: {e}"));
                    return Vec::new();
                }
            },
        };
        let reversed = f.occ.rev ^ flip;
        if only_seams(&c.brep, &loops)
            && let Some(cut) = self.cut_whole(c, si, reversed, f.index)
        {
            return cut;
        }
        c.brep.faces.push(Face {
            surface: si,
            loops,
            reversed,
            material: None,
            loops_oriented: true,
        });
        c.face_index.push(f.index);
        vec![(c.brep.faces.len() - 1) as u32]
    }

    /// A whole sphere or torus (a face whose loops are only its seams), cut so
    /// that its boundary does not touch itself: a sphere into two hemispheres
    /// along an equator, a torus into four patches, each bounded by two half
    /// circles of the equators and two of the tube. Ported from the ACIS
    /// reader's `loopless`.
    fn cut_whole(
        &mut self,
        c: &mut Ctx,
        surface: u32,
        reversed: bool,
        index: u32,
    ) -> Option<Vec<u32>> {
        let s = c.brep.surfaces.get(surface as usize)?.clone();
        let mut out = Vec::new();
        let mut face = |c: &mut Ctx, edges: Vec<EdgeUse>| {
            c.brep.loops.push(Loop { edges });
            let l = (c.brep.loops.len() - 1) as u32;
            c.brep.faces.push(Face {
                surface,
                loops: vec![l],
                reversed,
                material: None,
                loops_oriented: true,
            });
            c.face_index.push(index);
            out.push((c.brep.faces.len() - 1) as u32);
        };
        let vertex = |c: &mut Ctx, p: P3| {
            c.brep.vertices.push(vec3(p));
            (c.brep.vertices.len() - 1) as u32
        };
        match s {
            Surface::Sphere { centre, radius } => {
                let o = p3(centre);
                let (ex, ey) = ([radius, 0.0, 0.0], [0.0, radius, 0.0]);
                let v = vertex(c, add(o, ex));
                let edge = make_edge(
                    c,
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
                for upper in [true, false] {
                    face(
                        c,
                        vec![EdgeUse {
                            edge,
                            reversed: upper == reversed,
                        }],
                    );
                }
            }
            Surface::Torus {
                centre,
                axis,
                major_radius: big,
                minor_radius: small,
            } => {
                if big.partial_cmp(&small) != Some(std::cmp::Ordering::Greater) {
                    self.note("a self-intersecting torus face with only seams was not read");
                    return None;
                }
                let o = p3(centre);
                let a = unit(p3(axis))?;
                let e1 = unit(perp(a))?;
                let e2 = cross(a, e1);
                let radial = |u: f64| add(scl(e1, u.cos()), scl(e2, u.sin()));
                let point = |u: f64, v: f64| {
                    add(
                        add(o, scl(radial(u), big + small * v.cos())),
                        scl(a, small * v.sin()),
                    )
                };
                let mut vert = [[0u32; 2]; 2];
                for (ui, row) in vert.iter_mut().enumerate() {
                    for (vi, cell) in row.iter_mut().enumerate() {
                        *cell = vertex(c, point(ui as f64 * PI, vi as f64 * PI));
                    }
                }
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
                        *cell = make_edge(c, vert[k][vi], vert[1 - k][vi], &seg);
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
                        *cell = make_edge(c, vert[ui][j], vert[ui][1 - j], &seg);
                    }
                }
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
                        face(c, uses);
                    }
                }
            }
            _ => return None,
        }
        Some(out)
    }

    /// A wire as a loop with the face on its left seen from outside.
    fn wire_loop(&mut self, c: &mut Ctx, wire: &Occ, hint: &mut Vec<P3>) -> Option<u32> {
        let t = self.t;
        let w = t.tshapes.get(wire.shape)?;
        // (edge, as the wire stores it reversed, start vertex, end vertex)
        let mut uses: Vec<(u32, bool, u32, u32)> = Vec::new();
        for eu in &w.children {
            if t.tshapes.get(eu.shape).map(|s| s.kind) != Some(Kind::Edge) {
                continue;
            }
            if matches!(eu.orient, Orient::Internal | Orient::External) {
                self.note("an internal or external edge of a wire was left out");
                continue;
            }
            let exf = wire.xf.after(&self.loc(eu.loc));
            let Some((edge, degenerate)) = self.edge(c, eu.shape, &exf) else {
                continue;
            };
            if degenerate {
                continue;
            }
            let reversed = eu.orient == Orient::Reversed;
            let e = c.brep.edges.get(edge as usize)?;
            let (a, b) = if reversed {
                (e.end, e.start)
            } else {
                (e.start, e.end)
            };
            uses.push((edge, reversed, a, b));
        }
        if uses.is_empty() {
            return None;
        }
        let ends: Vec<(u32, u32)> = uses.iter().map(|u| (u.2, u.3)).collect();
        let order = traversal_order(&ends);
        let turn = wire.rev;
        let mut out: Vec<EdgeUse> = order
            .into_iter()
            .filter_map(|i| uses.get(i))
            .map(|u| EdgeUse {
                edge: u.0,
                reversed: u.1 ^ turn,
            })
            .collect();
        if turn {
            out.reverse();
        }
        for u in &out {
            if let Some(e) = c.brep.edges.get(u.edge as usize) {
                for v in [e.start, e.end] {
                    if let Some(p) = c.brep.vertices.get(v as usize) {
                        hint.push(p3(*p));
                    }
                }
            }
        }
        c.brep.loops.push(Loop { edges: out });
        Some((c.brep.loops.len() - 1) as u32)
    }
}

fn make_edge(c: &mut Ctx, a: u32, b: u32, seg: &Seg) -> u32 {
    c.brep.curves.push(seg.to_curve());
    let curve = (c.brep.curves.len() - 1) as u32;
    c.brep.edges.push(BrepEdge {
        start: a,
        end: b,
        curve: Some(curve),
        material: None,
    });
    (c.brep.edges.len() - 1) as u32
}

/// Whether the surface needs the extent of the face to be made.
fn needs_hint(s: &Surf) -> bool {
    match s {
        Surf::Extrusion { .. } | Surf::Revolution { .. } => true,
        Surf::Trimmed { basis } | Surf::Offset { basis, .. } => needs_hint(basis),
        _ => false,
    }
}

/// Whether every edge of the faces is used an even number of times.
fn shell_is_closed(b: &Brep<f64>, faces: &[u32]) -> bool {
    let mut count: HashMap<u32, u32> = HashMap::new();
    for f in faces {
        let Some(face) = b.faces.get(*f as usize) else {
            return false;
        };
        for l in &face.loops {
            let Some(l) = b.loops.get(*l as usize) else {
                return false;
            };
            for u in &l.edges {
                *count.entry(u.edge).or_default() += 1;
            }
        }
    }
    !count.is_empty() && count.values().all(|n| *n >= 2 && n % 2 == 0)
}

/// The signed volume of a set of faces.
fn volume_of(b: &mut Brep<f64>, faces: &[u32]) -> f64 {
    let all = std::mem::take(&mut b.faces);
    b.faces = faces
        .iter()
        .filter_map(|f| all.get(*f as usize).cloned())
        .collect();
    let v = b
        .tessellate(&TessellationOptions::default())
        .signed_volume();
    b.faces = all;
    if v.is_finite() { v } else { f64::NAN }
}

// ---- the order of a wire's edges -------------------------------------------------------

/// Positions of the edge uses in traversal order, where use `i` runs from
/// `ends[i].0` to `ends[i].1`. A continuous stored order is the traversal;
/// otherwise it is the unique closed chain that uses each once, and with no
/// such chain, several, or too long a search, the stored order stays.
fn traversal_order(ends: &[(u32, u32)]) -> Vec<usize> {
    let stored = || (0..ends.len()).collect();
    let continuous = ends
        .iter()
        .zip(ends.iter().cycle().skip(1))
        .all(|(a, b)| a.1 == b.0);
    if continuous {
        return stored();
    }
    unique_closed_chain(ends).unwrap_or_else(stored)
}

fn unique_closed_chain(ends: &[(u32, u32)]) -> Option<Vec<usize>> {
    let count = ends.len();
    let mut from: HashMap<u32, Vec<usize>> = HashMap::new();
    for (i, (a, _)) in ends.iter().enumerate() {
        from.entry(*a).or_default().push(i);
    }
    let candidates = |tip: usize| {
        from.get(&ends[tip].1)
            .map_or(&[][..], |v: &Vec<usize>| v.as_slice())
    };
    let mut used = vec![false; count];
    *used.first_mut()? = true;
    let mut path = vec![0usize];
    let mut cursors = vec![0usize];
    let mut found: Option<Vec<usize>> = None;
    let mut steps = 0usize;
    while let (Some(&tip), Some(cursor)) = (path.last(), cursors.last_mut()) {
        let next = if path.len() == count {
            if ends[tip].1 == ends[0].0 {
                if found.is_some() {
                    return None;
                }
                found = Some(path.clone());
            }
            None
        } else {
            let mut next = None;
            for &cand in candidates(tip).get(*cursor..).unwrap_or(&[]) {
                steps += 1;
                if steps > MAX_WIRE_STEPS {
                    return None;
                }
                *cursor += 1;
                if !used[cand] {
                    next = Some(cand);
                    break;
                }
            }
            next
        };
        match next {
            Some(cand) => {
                used[cand] = true;
                path.push(cand);
                cursors.push(0);
            }
            None => {
                if let Some(last) = path.pop() {
                    used[last] = false;
                }
                cursors.pop();
            }
        }
    }
    found
}

/// Turn a face over: its outward normal and, to keep the face on the left of
/// each loop, the direction of every loop.
fn flip_face(b: &mut Brep<f64>, face: u32) {
    let Some(f) = b.faces.get_mut(face as usize) else {
        return;
    };
    f.reversed = !f.reversed;
    let loops = f.loops.clone();
    for l in loops {
        if let Some(l) = b.loops.get_mut(l as usize) {
            l.edges.reverse();
            for u in &mut l.edges {
                u.reversed = !u.reversed;
            }
        }
    }
}

/// Whether every loop of a face only goes along its edges and back: the face
/// is a whole closed surface, joined to itself along its seams.
fn only_seams(b: &Brep<f64>, loops: &[u32]) -> bool {
    if loops.is_empty() {
        return false;
    }
    loops.iter().all(|l| {
        let Some(l) = b.loops.get(*l as usize) else {
            return false;
        };
        let mut balance: HashMap<u32, i32> = HashMap::new();
        for u in &l.edges {
            *balance.entry(u.edge).or_default() += if u.reversed { -1 } else { 1 };
        }
        !balance.is_empty() && balance.values().all(|n| *n == 0)
    })
}
