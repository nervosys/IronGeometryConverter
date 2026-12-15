//! `ON_Brep`: reading the class payload (arrays of curves, surfaces,
//! vertices, edges, trims, loops and faces) and building the engine's B-rep.
//!
//! Follows cadmpeg-codec-rhino 0.6.12 `brep.rs` (`parse`, `read_children`,
//! `read_vertices`, `read_edges`, `read_trims`, `read_loops`, `read_faces`,
//! `read_mesh_sides`: the array layouts, the writer-version test for the
//! domain fields of an edge and a trim, and the bounds on every count).
//!
//! Changes from cadmpeg:
//!
//! - The target is `igc_geom`'s B-rep, which has no parameter curves: the
//!   trims' 2-D curves are skipped (a face is cut by its 3-D edges), a
//!   singular trim (a pole) is left out of its loop, and a seam stays in the
//!   loop twice, as the other readers do.
//! - An edge is its 3-D curve cut to the edge's proxy domain (by knot
//!   insertion for a spline), turned round when the proxy is reversed, and
//!   turned once more if that leaves it running from the far vertex to the
//!   near one.
//! - A face's orientation is worked out: the file's loops run counter-clockwise
//!   about the surface's own normal, which is reversed when the face is
//!   (`bRev`) or when the surface became an analytic one whose canonical
//!   normal opposes it; the loops are then turned round so that each keeps the
//!   face on its left seen from outside.
//! - A whole sphere or torus (a face whose loops are only its seams) is cut
//!   into two hemispheres or four patches, as the ACIS and OpenCASCADE readers
//!   do, so that it can be meshed.
//! - Shells are found by walking shared edges. A closed shell whose volume
//!   comes out negative is turned inside out when it is the only one or all
//!   are; a negative one beside a positive one is a void of it.
//! - The B-rep of the major-2 (pre-2002) layout, the region topology and the
//!   analysis meshes are not read. A face that cannot be built is reported
//!   with the reason, and the render mesh the file kept for it, if any, is
//!   handed back so it can be drawn instead.

use super::curve::{self, Cv};
use super::surface::{self, Made};
use super::wire::*;
use crate::common::seg::Seg;
use crate::common::xf::*;
use igc_geom::TessellationOptions;
use igc_geom::brep::{Brep, BrepEdge, EdgeUse, Face, Loop, Shell, Solid, Surface};
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

pub const BREP: Uuid = uuid(
    0x60b5_dbc5,
    0xe660,
    0x11d3,
    [0xbf, 0xe4, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);

/// The most records of one kind a B-rep may hold.
const MAX_ITEMS: usize = 1 << 20;
/// Faces beyond which shells are not checked for orientation.
const MAX_ORIENT_FACES: usize = 20_000;
/// Closed shells whose volume is measured.
const MAX_VOLUME_CHECKS: usize = 64;

struct REdge {
    curve: i32,
    reversed: bool,
    domain: [f64; 2],
    v: [i32; 2],
}

struct RTrim {
    edge: Option<i32>,
    reversed: bool,
    kind: i32,
}

struct RLoop {
    trims: Vec<i32>,
    kind: i32,
}

struct RFace {
    loops: Vec<i32>,
    surface: i32,
    reversed: bool,
}

/// The records of an `ON_Brep` as the archive keeps them.
pub struct Raw {
    c3: Vec<Option<Class>>,
    surfaces: Vec<Option<Class>>,
    vertices: Vec<P3>,
    edges: Vec<REdge>,
    trims: Vec<RTrim>,
    loops: Vec<RLoop>,
    faces: Vec<RFace>,
    colours: Vec<Option<[u8; 4]>>,
    meshes: Vec<Option<Class>>,
}

/// What building a B-rep gave.
pub struct Built {
    pub brep: Brep<f64>,
    /// The file's colour of each face of the B-rep, where it gave one.
    pub colours: Vec<Option<[u8; 4]>>,
    /// Faces that could not be built, with the reason and the render mesh
    /// the file kept for each (if it did).
    pub failed: Vec<(usize, String, Option<Class>)>,
    /// What was left out without harm.
    pub notes: Vec<String>,
}

fn array<'a>(env: &Env<'a>, rd: &mut Rd<'a>) -> R<Rd<'a>> {
    let c = chunk_at(env.data, rd.pos(), rd.end(), env.ar)?;
    if c.typecode != ANONYMOUS || c.short {
        return Err(format!("no array chunk at offset {}", rd.pos()));
    }
    rd.skip(c.next - rd.pos())?;
    Rd::new(env.data, c.body)
}

fn children<'a>(env: &Env<'a>, rd: &mut Rd<'a>) -> R<Vec<Option<Class>>> {
    let mut a = array(env, rd)?;
    let (major, _) = packed(&mut a)?;
    if major != 1 {
        return Err("an unsupported B-rep array version".into());
    }
    let n = a.count(4, MAX_ITEMS)?;
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        match a.i32()? {
            0 => out.push(None),
            1 => {
                let (class, next) = class_at(env.data, a.pos(), a.end(), env.ar)?;
                a.skip(next - a.pos())?;
                out.push(Some(class));
            }
            _ => return Err("an invalid B-rep slot flag".into()),
        }
    }
    Ok(out)
}

fn indexes(rd: &mut Rd<'_>) -> R<Vec<i32>> {
    let n = rd.count(4, MAX_ITEMS)?;
    (0..n).map(|_| rd.i32()).collect()
}

fn flag(rd: &mut Rd<'_>) -> R<bool> {
    match rd.i32()? {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err("a flag that is neither 0 nor 1".into()),
    }
}

/// Read an `ON_Brep` payload.
pub fn parse(env: &Env<'_>, class: &Class) -> R<Raw> {
    let mut rd = Rd::new(env.data, class.data.clone())?;
    let (major, minor) = packed(&mut rd)?;
    if major == 2 {
        return Err("the pre-2002 (major 2) B-rep layout is not read".into());
    }
    if major != 3 {
        return Err(format!("an unsupported B-rep version {major}.{minor}"));
    }
    let _c2 = array(env, &mut rd)?;
    let c3 = children(env, &mut rd)?;
    let surfaces = children(env, &mut rd)?;
    let current = env.ar.version >= 3 && env.writer.is_some_and(|v| v >= 200_206_180);

    let mut a = array(env, &mut rd)?;
    let (m, _) = packed(&mut a)?;
    if m != 1 {
        return Err("an unsupported vertex array version".into());
    }
    let n = a.count(40, MAX_ITEMS)?;
    let mut vertices = Vec::with_capacity(n);
    for _ in 0..n {
        a.i32()?;
        vertices.push(scl(a.point()?, env.scale));
        let ne = a.count(4, MAX_ITEMS)?;
        a.skip(ne * 4)?;
        a.f64()?;
    }

    let mut a = array(env, &mut rd)?;
    let (m, _) = packed(&mut a)?;
    if m != 1 {
        return Err("an unsupported edge array version".into());
    }
    let n = a.count(44, MAX_ITEMS)?;
    let mut edges = Vec::with_capacity(n);
    for _ in 0..n {
        a.i32()?;
        let curve = a.i32()?;
        let reversed = flag(&mut a)?;
        let proxy = a.interval()?;
        let v = [a.i32()?, a.i32()?];
        let nt = a.count(4, MAX_ITEMS)?;
        a.skip(nt * 4)?;
        a.f64()?;
        if current {
            a.interval()?;
        }
        edges.push(REdge {
            curve,
            reversed,
            domain: proxy,
            v,
        });
    }

    let mut a = array(env, &mut rd)?;
    let (m, _) = packed(&mut a)?;
    if m != 1 {
        return Err("an unsupported trim array version".into());
    }
    let n = a.count(132, MAX_ITEMS)?;
    let mut trims = Vec::with_capacity(n);
    for _ in 0..n {
        a.i32()?;
        a.i32()?;
        a.interval()?;
        let edge = a.i32()?;
        a.skip(8)?;
        let reversed = flag(&mut a)?;
        let kind = a.i32()?;
        a.skip(8 + 16)?;
        if current {
            a.interval()?;
            a.u8()?;
            a.skip(31)?;
        } else {
            a.skip(48)?;
        }
        a.skip(16)?;
        trims.push(RTrim {
            edge: (edge != -1).then_some(edge),
            reversed,
            kind,
        });
    }

    let mut a = array(env, &mut rd)?;
    let (m, _) = packed(&mut a)?;
    if m != 1 {
        return Err("an unsupported loop array version".into());
    }
    let n = a.count(20, MAX_ITEMS)?;
    let mut loops = Vec::with_capacity(n);
    for _ in 0..n {
        a.i32()?;
        let t = indexes(&mut a)?;
        let kind = a.i32()?;
        a.i32()?;
        loops.push(RLoop { trims: t, kind });
    }

    let mut a = array(env, &mut rd)?;
    let (m, fminor) = packed(&mut a)?;
    if m != 1 || fminor > 2 {
        return Err("an unsupported face array version".into());
    }
    let n = a.count(20, MAX_ITEMS)?;
    let mut faces = Vec::with_capacity(n);
    for _ in 0..n {
        a.i32()?;
        let l = indexes(&mut a)?;
        let surface = a.i32()?;
        let reversed = flag(&mut a)?;
        a.i32()?;
        faces.push(RFace {
            loops: l,
            surface,
            reversed,
        });
    }
    if fminor >= 1 {
        a.skip(n.checked_mul(16).ok_or("face count")?)?;
    }
    let mut colours = vec![None; n];
    if fminor >= 2 && a.u8()? != 0 {
        for c in &mut colours {
            let v: [u8; 4] = a.array()?;
            *c = (v != [0; 4] && v != [255; 4]).then_some(v);
        }
    }
    rd.bbox()?;

    // The render meshes the file kept for each face, to draw a face that
    // cannot be built.
    let mut meshes: Vec<Option<Class>> = vec![None; n];
    if minor >= 1 {
        let render = (|| -> R<Vec<Option<Class>>> {
            let mut a = array(env, &mut rd)?;
            let mut out = Vec::with_capacity(n);
            for _ in 0..n {
                if a.bool()? {
                    let (class, next) = class_at(env.data, a.pos(), a.end(), env.ar)?;
                    a.skip(next - a.pos())?;
                    out.push(Some(class));
                } else {
                    out.push(None);
                }
            }
            Ok(out)
        })();
        if let Ok(m) = render {
            meshes = m;
        }
    }
    Ok(Raw {
        c3,
        surfaces,
        vertices,
        edges,
        trims,
        loops,
        faces,
        colours,
        meshes,
    })
}

struct Ctx<'a> {
    env: &'a Env<'a>,
    raw: &'a Raw,
    brep: Brep<f64>,
    curves: HashMap<i32, Option<Cv>>,
    surfaces: HashMap<i32, Result<(u32, bool), String>>,
    edge_built: Vec<Option<u32>>,
    face_src: Vec<usize>,
    notes: Vec<String>,
}

impl Ctx<'_> {
    fn c3(&mut self, i: i32) -> R<&Cv> {
        if !self.curves.contains_key(&i) {
            let slot = usize::try_from(i)
                .ok()
                .and_then(|i| self.raw.c3.get(i))
                .and_then(|c| c.as_ref());
            let cv = slot.and_then(|c| curve::decode(self.env, c, 0).ok());
            self.curves.insert(i, cv);
        }
        self.curves
            .get(&i)
            .and_then(|c| c.as_ref())
            .ok_or_else(|| format!("3-D curve {i} is missing or not readable"))
    }

    /// The B-rep edge for a file edge, built once.
    fn edge(&mut self, i: usize) -> R<u32> {
        if let Some(Some(e)) = self.edge_built.get(i) {
            return Ok(*e);
        }
        let raw = self.raw;
        let e = raw.edges.get(i).ok_or("an edge that does not exist")?;
        let vert = |v: i32| {
            usize::try_from(v)
                .ok()
                .filter(|v| *v < raw.vertices.len())
                .ok_or_else(|| format!("edge {i} has a vertex that does not exist"))
        };
        let (v0, v1) = (vert(e.v[0])?, vert(e.v[1])?);
        let (p0, p1) = (raw.vertices[v0], raw.vertices[v1]);
        let (reversed, domain) = (e.reversed, e.domain);
        let cv = self.c3(e.curve)?.clone();
        let mut seg = cv
            .trimmed(domain[0], domain[1])
            .ok_or_else(|| format!("edge {i} has no extent on its curve"))?;
        if reversed {
            seg = seg.reversed();
        }
        // The vertices say which way the edge runs: the proxy flag should
        // agree, and when it plainly does not the vertices win.
        let tol = 1e-6 * size(&[p0, p1, seg.start(), seg.end()]);
        let fwd = dist(seg.start(), p0) + dist(seg.end(), p1);
        let bwd = dist(seg.start(), p1) + dist(seg.end(), p0);
        if v0 != v1 && bwd + tol < fwd {
            seg = seg.reversed();
            self.notes.push(
                "an edge's proxy flag disagreed with its vertices; the vertices were taken".into(),
            );
        }
        self.brep.curves.push(seg.to_curve());
        let curve = (self.brep.curves.len() - 1) as u32;
        self.brep.edges.push(BrepEdge {
            start: v0 as u32,
            end: v1 as u32,
            curve: Some(curve),
            material: None,
        });
        let id = (self.brep.edges.len() - 1) as u32;
        if let Some(slot) = self.edge_built.get_mut(i) {
            *slot = Some(id);
        }
        Ok(id)
    }

    /// The B-rep surface for a file surface, built once, and whether the
    /// file's own normal opposes its.
    fn surface(&mut self, i: i32) -> R<(u32, bool)> {
        if let Some(r) = self.surfaces.get(&i) {
            return r.clone();
        }
        let r = (|| -> R<(u32, bool)> {
            let class = usize::try_from(i)
                .ok()
                .and_then(|i| self.raw.surfaces.get(i))
                .and_then(|c| c.as_ref())
                .ok_or_else(|| format!("surface {i} does not exist"))?;
            let s = surface::decode(self.env, class, 0)?;
            let Made { surface, flip } = surface::convert(&s)?;
            self.brep.surfaces.push(surface);
            Ok(((self.brep.surfaces.len() - 1) as u32, flip))
        })();
        self.surfaces.insert(i, r.clone());
        r
    }

    /// One face of the file as faces of the B-rep.
    fn face(&mut self, f: usize) -> R<Vec<u32>> {
        let raw = self.raw;
        let rf = raw.faces.get(f).ok_or("a face that does not exist")?;
        let (si, flip) = self.surface(rf.surface)?;
        // Loops, the outer ones first.
        let mut order: Vec<&RLoop> = Vec::new();
        for l in &rf.loops {
            let l = usize::try_from(*l)
                .ok()
                .and_then(|l| raw.loops.get(l))
                .ok_or("a loop that does not exist")?;
            order.push(l);
        }
        order.sort_by_key(|l| i32::from(l.kind != 1));
        let reversed = rf.reversed ^ flip;
        let mut loops = Vec::new();
        for l in order {
            let mut uses = Vec::new();
            for t in &l.trims {
                let t = usize::try_from(*t)
                    .ok()
                    .and_then(|t| raw.trims.get(t))
                    .ok_or("a trim that does not exist")?;
                // A singular trim (a pole) or a curve on the surface has no
                // edge, and so no place in a loop of edges.
                let Some(e) = t.edge else {
                    continue;
                };
                if t.kind == 4 {
                    continue;
                }
                let e = usize::try_from(e).map_err(|_| "an edge that does not exist")?;
                let id = self.edge(e)?;
                uses.push(EdgeUse {
                    edge: id,
                    reversed: t.reversed,
                });
            }
            if uses.is_empty() {
                continue;
            }
            // The file's loops are counter-clockwise about the surface's own
            // normal; the face looks the other way when it is reversed.
            if rf.reversed {
                uses.reverse();
                for u in &mut uses {
                    u.reversed = !u.reversed;
                }
            }
            self.brep.loops.push(Loop { edges: uses });
            loops.push((self.brep.loops.len() - 1) as u32);
        }
        if loops.is_empty() {
            return Err("a face with no loop of edges".into());
        }
        if only_seams(&self.brep, &loops)
            && let Some(cut) = self.cut_whole(si, reversed)
        {
            return Ok(cut);
        }
        self.brep.faces.push(Face {
            surface: si,
            loops,
            reversed,
            material: None,
            loops_oriented: true,
        });
        Ok(vec![(self.brep.faces.len() - 1) as u32])
    }

    fn edge_of(&mut self, a: u32, b: u32, seg: &Seg) -> u32 {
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

    fn vertex_at(&mut self, p: P3) -> u32 {
        self.brep.vertices.push(vec3(p));
        (self.brep.vertices.len() - 1) as u32
    }

    /// A whole sphere or torus (a face whose loops are only its seams), cut
    /// so that its boundary does not touch itself: a sphere into two
    /// hemispheres along an equator, a torus into four patches. Ported from
    /// the OpenCASCADE reader's `cut_whole`, which is the ACIS reader's
    /// `loopless`.
    fn cut_whole(&mut self, surface: u32, reversed: bool) -> Option<Vec<u32>> {
        let s = self.brep.surfaces.get(surface as usize)?.clone();
        let mut out = Vec::new();
        let mut face = |c: &mut Self, edges: Vec<EdgeUse>| {
            c.brep.loops.push(Loop { edges });
            let l = (c.brep.loops.len() - 1) as u32;
            c.brep.faces.push(Face {
                surface,
                loops: vec![l],
                reversed,
                material: None,
                loops_oriented: true,
            });
            out.push((c.brep.faces.len() - 1) as u32);
        };
        match s {
            Surface::Sphere { centre, radius } => {
                let o = p3(centre);
                let (ex, ey) = ([radius, 0.0, 0.0], [0.0, radius, 0.0]);
                let v = self.vertex_at(add(o, ex));
                let edge = self.edge_of(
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
                        self,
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
                        *cell = self.vertex_at(point(ui as f64 * PI, vi as f64 * PI));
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
                        *cell = self.edge_of(vert[k][vi], vert[1 - k][vi], &seg);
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
                        *cell = self.edge_of(vert[ui][j], vert[ui][1 - j], &seg);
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
                        face(self, uses);
                    }
                }
            }
            _ => return None,
        }
        Some(out)
    }
}

fn size(points: &[P3]) -> f64 {
    points
        .iter()
        .flat_map(|p| p.iter())
        .fold(1.0_f64, |m, v| m.max(v.abs()))
}

/// Whether every loop of a face only goes along its edges and back: the face
/// is a whole closed surface, joined to itself along its seams.
fn only_seams(b: &Brep<f64>, loops: &[u32]) -> bool {
    !loops.is_empty()
        && loops.iter().all(|l| {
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

/// The faces grouped into shells: sets joined by shared edges.
fn shells_of(b: &Brep<f64>) -> Vec<Vec<u32>> {
    let n = b.faces.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    let mut owner: HashMap<u32, usize> = HashMap::new();
    for (fi, f) in b.faces.iter().enumerate() {
        for l in &f.loops {
            let Some(l) = b.loops.get(*l as usize) else {
                continue;
            };
            for u in &l.edges {
                match owner.get(&u.edge) {
                    Some(o) => {
                        let (a, c) = (find(&mut parent, *o), find(&mut parent, fi));
                        if a != c {
                            parent[a] = c;
                        }
                    }
                    None => {
                        owner.insert(u.edge, fi);
                    }
                }
            }
        }
    }
    let mut groups: Vec<Vec<u32>> = Vec::new();
    let mut index: HashMap<usize, usize> = HashMap::new();
    for fi in 0..n {
        let r = find(&mut parent, fi);
        let g = *index.entry(r).or_insert_with(|| {
            groups.push(Vec::new());
            groups.len() - 1
        });
        groups[g].push(fi as u32);
    }
    groups
}

fn bounds_of(b: &Brep<f64>, faces: &[u32]) -> ([f64; 3], [f64; 3]) {
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for f in faces {
        let Some(face) = b.faces.get(*f as usize) else {
            continue;
        };
        for l in &face.loops {
            for u in b
                .loops
                .get(*l as usize)
                .map(|l| &l.edges[..])
                .unwrap_or(&[])
            {
                let Some(e) = b.edges.get(u.edge as usize) else {
                    continue;
                };
                for v in [e.start, e.end] {
                    if let Some(p) = b.vertices.get(v as usize) {
                        for (k, c) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
                            lo[k] = lo[k].min(c);
                            hi[k] = hi[k].max(c);
                        }
                    }
                }
            }
        }
    }
    (lo, hi)
}

/// Shells and solids of the faces built.
pub fn assemble(b: &mut Brep<f64>) {
    let groups = shells_of(b);
    let closed: Vec<bool> = groups.iter().map(|g| shell_is_closed(b, g)).collect();
    let check = b.faces.len() <= MAX_ORIENT_FACES;
    let mut volumes: Vec<Option<f64>> = vec![None; groups.len()];
    if check {
        let mut done = 0;
        for (i, g) in groups.iter().enumerate() {
            if closed[i] && done < MAX_VOLUME_CHECKS {
                let v = volume_of(b, g);
                if v.is_finite() {
                    volumes[i] = Some(v);
                }
                done += 1;
            }
        }
        let any_positive = volumes.iter().flatten().any(|v| *v > 0.0);
        if !any_positive {
            // Every closed shell looks inside out: the file's faces face in.
            for (i, g) in groups.iter().enumerate() {
                if let Some(v) = volumes[i]
                    && v < 0.0
                {
                    for f in g {
                        flip_face(b, *f);
                    }
                    volumes[i] = Some(-v);
                }
            }
        }
    }
    for (i, g) in groups.iter().enumerate() {
        b.shells.push(Shell {
            faces: g.clone(),
            closed: closed[i],
        });
    }
    // Solids: each positive closed shell, with the negative ones inside it as
    // voids. A closed shell of unknown volume is a solid of its own.
    let boxes: Vec<([f64; 3], [f64; 3])> = groups.iter().map(|g| bounds_of(b, g)).collect();
    let inside = |inner: usize, outer: usize| {
        (0..3).all(|k| {
            boxes[inner].0[k] >= boxes[outer].0[k] && boxes[inner].1[k] <= boxes[outer].1[k]
        })
    };
    let mut solids: Vec<Solid> = Vec::new();
    let mut taken = vec![false; groups.len()];
    for i in 0..groups.len() {
        if closed[i] && volumes[i].is_none_or(|v| v >= 0.0) {
            solids.push(Solid {
                outer_shell: i as u32,
                voids: Vec::new(),
            });
            taken[i] = true;
        }
    }
    for i in 0..groups.len() {
        if closed[i] && !taken[i] {
            // A negative shell: a void of the smallest positive one around it.
            let host = solids
                .iter()
                .enumerate()
                .filter(|(_, s)| inside(i, s.outer_shell as usize))
                .min_by(|(_, a), (_, c)| {
                    let vol = |s: &Solid| {
                        let (lo, hi) = boxes[s.outer_shell as usize];
                        (0..3).map(|k| hi[k] - lo[k]).product::<f64>()
                    };
                    vol(a)
                        .partial_cmp(&vol(c))
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .map(|(k, _)| k);
            match host {
                Some(k) => solids[k].voids.push(i as u32),
                None => solids.push(Solid {
                    outer_shell: i as u32,
                    voids: Vec::new(),
                }),
            }
        }
    }
    b.solids = solids;
}

/// Build the engine's B-rep from the records.
pub fn build(env: &Env<'_>, raw: &Raw) -> Built {
    let mut ctx = Ctx {
        env,
        raw,
        brep: Brep::new(),
        curves: HashMap::new(),
        surfaces: HashMap::new(),
        edge_built: vec![None; raw.edges.len()],
        face_src: Vec::new(),
        notes: Vec::new(),
    };
    ctx.brep.vertices = raw.vertices.iter().map(|p| vec3(*p)).collect();
    let mut failed = Vec::new();
    for f in 0..raw.faces.len() {
        let (nl, nf) = (ctx.brep.loops.len(), ctx.brep.faces.len());
        match ctx.face(f) {
            Ok(ids) => {
                for _ in &ids {
                    ctx.face_src.push(f);
                }
            }
            Err(e) => {
                // Drop what the failed face half-built.
                ctx.brep.loops.truncate(nl);
                ctx.brep.faces.truncate(nf);
                failed.push((f, e, raw.meshes.get(f).cloned().flatten()));
            }
        }
    }
    let mut brep = std::mem::take(&mut ctx.brep);
    let notes = std::mem::take(&mut ctx.notes);
    let src = std::mem::take(&mut ctx.face_src);
    let colours = src
        .iter()
        .map(|f| raw.colours.get(*f).copied().flatten())
        .collect();
    assemble(&mut brep);
    Built {
        brep,
        colours,
        failed,
        notes,
    }
}
