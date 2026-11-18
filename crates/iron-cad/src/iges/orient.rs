//! Which way each trimmed-surface face looks.
//!
//! An IGES trimmed surface says which side of its boundary the face is on
//! (the boundary runs with the face on its left, seen along some normal) but
//! not which way the *solid* faces: each surface keeps its own parametrisation,
//! so the normals of the faces of one closed shell need not agree. The B-rep
//! wants one coherent orientation (outward normals make a mesh a closed
//! surface that has a volume), and a sphere, cone or torus bounded by a single
//! loop needs it to say which of the loop's two sides is the face.
//!
//! cadmpeg does not do this: its tessellator draws each trimmed surface with
//! the surface's own normal. This module is new in the port.
//!
//! What it does, on the faces read from trimmed surfaces:
//!
//! 1. Each face's normal is taken from its own boundary: the normal about
//!    which its outer loop runs counter-clockwise (for a plane, by the loop's
//!    area vector; for a curved surface, by the direction from the loop
//!    towards the rest of the face's boundary).
//! 2. Faces that share an edge must run along it in opposite directions; the
//!    faces are walked across their shared edges and any whose loops agree
//!    where they should oppose are flipped.
//! 3. A connected, closed set of faces whose volume comes out negative is
//!    turned inside out.
//! 4. A sphere, cone or torus face, whose region cannot be told from its loop
//!    alone, takes the normal that puts its interior on the material side of
//!    a neighbouring face already oriented.
//!
//! Every step works on the shared edges the builder made, so a face with no
//! neighbours keeps the orientation of its own boundary.

use super::xf::*;
use iron_geom::TessellationOptions;
use iron_geom::brep::{Brep, Curve, Surface};
use std::collections::{BTreeSet, HashMap, VecDeque};

/// A point on the surface's side of `p`: the surface normal there.
pub fn canonical_normal(surface: &Surface<f64>, p: P3) -> Option<P3> {
    let radial = |o: P3, a: P3| {
        let d = sub(p, o);
        unit(sub(d, scl(a, dot(d, a))))
    };
    match surface {
        Surface::Plane { normal, .. } => unit(p3(*normal)),
        Surface::Cylinder { origin, axis, .. } => radial(p3(*origin), unit(p3(*axis))?),
        Surface::Cone {
            apex,
            axis,
            half_angle,
        } => {
            let a = unit(p3(*axis))?;
            let r = radial(p3(*apex), a)?;
            // Tilt by the half-angle so the normal is the surface's own.
            unit(sub(scl(r, half_angle.cos()), scl(a, half_angle.sin())))
        }
        Surface::Sphere { centre, .. } => unit(sub(p, p3(*centre))),
        Surface::Torus {
            centre,
            axis,
            major_radius,
            ..
        } => {
            let (o, a) = (p3(*centre), unit(p3(*axis))?);
            let r = radial(o, a)?;
            unit(sub(p, add(o, scl(r, *major_radius))))
        }
        Surface::Nurbs(n) => {
            let (u0, u1) = n.domain_u();
            let (v0, v1) = n.domain_v();
            // Nearest point on a grid, then a shrinking search around it.
            let at = |u: f64, v: f64| p3(n.evaluate(u, v));
            let (mut bu, mut bv, mut bd) = ((u0 + u1) / 2.0, (v0 + v1) / 2.0, f64::MAX);
            const G: usize = 16;
            for i in 0..=G {
                for j in 0..=G {
                    let (u, v) = (
                        u0 + (u1 - u0) * i as f64 / G as f64,
                        v0 + (v1 - v0) * j as f64 / G as f64,
                    );
                    let d = dist(at(u, v), p);
                    if d < bd {
                        (bu, bv, bd) = (u, v, d);
                    }
                }
            }
            let (mut su, mut sv) = ((u1 - u0) / G as f64, (v1 - v0) / G as f64);
            for _ in 0..12 {
                let (cu, cv) = (bu, bv);
                for i in -2i32..=2 {
                    for j in -2i32..=2 {
                        let u = (cu + su * i as f64 / 2.0).clamp(u0, u1);
                        let v = (cv + sv * j as f64 / 2.0).clamp(v0, v1);
                        let d = dist(at(u, v), p);
                        if d < bd {
                            (bu, bv, bd) = (u, v, d);
                        }
                    }
                }
                su *= 0.5;
                sv *= 0.5;
            }
            n.normal(bu, bv).map(p3)
        }
    }
}

fn ambiguous(s: &Surface<f64>) -> bool {
    matches!(
        s,
        Surface::Sphere { .. } | Surface::Cone { .. } | Surface::Torus { .. }
    )
}

/// An edge's points in the direction the loop runs along it.
fn use_points(b: &Brep<f64>, edge: u32, reversed: bool, n: usize) -> Vec<P3> {
    let e = &b.edges[edge as usize];
    let mut pts: Vec<P3> = match e.curve.and_then(|c| b.curves.get(c as usize)) {
        Some(Curve::Nurbs(c)) if c.control_points.len() > 64 => {
            c.tessellate(n.max(9)).iter().map(|v| p3(*v)).collect()
        }
        Some(c) => c.tessellate(n.max(3)).iter().map(|v| p3(*v)).collect(),
        None => vec![],
    };
    if pts.len() < 2 {
        pts = vec![
            p3(b.vertices[e.start as usize]),
            p3(b.vertices[e.end as usize]),
        ];
    }
    if reversed {
        pts.reverse();
    }
    pts
}

/// The points of a loop in the order it runs.
fn loop_points(b: &Brep<f64>, l: u32, per_edge: usize) -> Vec<P3> {
    let mut out: Vec<P3> = Vec::new();
    for u in &b.loops[l as usize].edges {
        for p in use_points(b, u.edge, u.reversed, per_edge) {
            if out.last().is_none_or(|q| dist(*q, p) > 0.0) {
                out.push(p);
            }
        }
    }
    out
}

/// The tangent of the stored edge at its middle, in the stored direction.
fn edge_mid(b: &Brep<f64>, edge: u32) -> Option<(P3, P3)> {
    let pts = use_points(b, edge, false, 9);
    if pts.len() < 3 {
        return None;
    }
    let m = pts.len() / 2;
    let t = unit(sub(pts[(m + 1).min(pts.len() - 1)], pts[m - 1]))?;
    Some((pts[m], t))
}

/// Orient `faces` (indices into `b.faces`) coherently; see the module docs.
pub fn orient(b: &mut Brep<f64>, faces: std::ops::Range<usize>) {
    let n = faces.len();
    if n == 0 {
        return;
    }
    let first = faces.start;
    let amb: Vec<bool> = faces
        .clone()
        .map(|f| ambiguous(&b.surfaces[b.faces[f].surface as usize]))
        .collect();

    // 1. Each face's own boundary's normal, as against the surface's.
    let mut sigma0 = vec![false; n]; // true: the boundary's normal opposes the surface's
    for (k, f) in faces.clone().enumerate() {
        let face = &b.faces[f];
        let surface = &b.surfaces[face.surface as usize];
        let Some(&outer) = face.loops.first() else {
            continue;
        };
        let pts = loop_points(b, outer, 5);
        if pts.len() < 3 {
            continue;
        }
        let planar = matches!(surface, Surface::Plane { .. });
        let all: Vec<P3> = if planar {
            Vec::new()
        } else {
            face.loops
                .iter()
                .flat_map(|l| loop_points(b, *l, 5))
                .collect()
        };
        let left = if planar || pts.len() < 4 {
            let mut a = [0.0; 3];
            let o = pts[0];
            for w in pts.windows(2) {
                a = add(a, scl(cross(sub(w[0], o), sub(w[1], o)), 0.5));
            }
            unit(a)
        } else {
            // From the loop towards the middle of the face's boundary points.
            let c = scl(
                all.iter().fold([0.0; 3], |s, p| add(s, *p)),
                1.0 / all.len() as f64,
            );
            let m = pts.len() / 2;
            let (p, t) = (
                pts[m],
                unit(sub(pts[(m + 1).min(pts.len() - 1)], pts[m - 1])).unwrap_or([1.0, 0.0, 0.0]),
            );
            let nc = canonical_normal(surface, p);
            nc.and_then(|nc| {
                let i = sub(c, p);
                let i = sub(i, scl(nc, dot(i, nc)));
                let i = sub(i, scl(t, dot(i, t)));
                unit(cross(t, i))
            })
        };
        let probe = pts[pts.len() / 2];
        if let (Some(left), Some(nc)) = (left, canonical_normal(surface, probe)) {
            sigma0[k] = dot(left, nc) < 0.0;
        }
    }

    // 2. Coherence across shared edges.
    let mut uses: HashMap<u32, Vec<(usize, bool)>> = HashMap::new();
    for (k, f) in faces.clone().enumerate() {
        for l in &b.faces[f].loops {
            for u in &b.loops[*l as usize].edges {
                uses.entry(u.edge).or_default().push((k, u.reversed));
            }
        }
    }
    let mut neighbours: Vec<Vec<(usize, bool)>> = vec![Vec::new(); n];
    for list in uses.values() {
        if let [(f, uf), (g, ug)] = list.as_slice()
            && f != g
        {
            // s_f ^ s_g = 1 when both run the same way along the edge.
            let same = uf == ug;
            neighbours[*f].push((*g, same));
            neighbours[*g].push((*f, same));
        }
    }
    let mut s = vec![false; n];
    let mut comp = vec![usize::MAX; n];
    let mut comps = 0usize;
    for root in 0..n {
        if amb[root] || comp[root] != usize::MAX {
            continue;
        }
        comp[root] = comps;
        let mut q = VecDeque::from([root]);
        while let Some(f) = q.pop_front() {
            for &(g, same) in &neighbours[f] {
                if amb[g] || comp[g] != usize::MAX {
                    continue;
                }
                comp[g] = comps;
                s[g] = s[f] ^ same;
                q.push_back(g);
            }
        }
        comps += 1;
    }
    let apply = |b: &mut Brep<f64>, s: &[bool]| {
        for k in 0..n {
            if !amb[k] {
                b.faces[first + k].reversed = sigma0[k] ^ s[k];
            }
        }
    };
    apply(b, &s);

    // 3. A closed component that comes out inside out is turned over.
    for c in 0..comps.min(16) {
        let members: Vec<usize> = (0..n).filter(|k| comp[*k] == c).collect();
        let set: BTreeSet<usize> = members.iter().copied().collect();
        let closed = members.iter().all(|k| {
            b.faces[first + k].loops.iter().all(|l| {
                b.loops[*l as usize]
                    .edges
                    .iter()
                    .all(|u| uses.get(&u.edge).is_some_and(|v| v.len() == 2))
            })
        });
        if !closed || members.len() < 4 {
            continue;
        }
        let mut sub = b.clone();
        sub.faces = faces
            .clone()
            .enumerate()
            .filter(|(k, _)| set.contains(k) || amb[*k])
            .map(|(_, f)| b.faces[f].clone())
            .collect();
        let volume = sub
            .tessellate(&TessellationOptions::default())
            .signed_volume();
        if volume < 0.0 {
            for k in &members {
                s[*k] = !s[*k];
            }
        }
    }
    apply(b, &s);

    // 4. Sphere, cone and torus faces from a decided neighbour.
    for k in 0..n {
        if !amb[k] {
            continue;
        }
        let f = first + k;
        let surface = b.surfaces[b.faces[f].surface as usize].clone();
        let loops = b.faces[f].loops.clone();
        'edges: for l in loops {
            for u in b.loops[l as usize].edges.clone() {
                let Some(list) = uses.get(&u.edge) else {
                    continue;
                };
                for &(g, ug) in list {
                    if g == k || amb[g] {
                        continue;
                    }
                    let Some((p, t)) = edge_mid(b, u.edge) else {
                        continue;
                    };
                    // The neighbour's final traversal and normal at p.
                    let face_g = &b.faces[first + g];
                    let sg = b.surfaces[face_g.surface as usize].clone();
                    let Some(ncg) = canonical_normal(&sg, p) else {
                        continue;
                    };
                    let ng = if face_g.reversed { scl(ncg, -1.0) } else { ncg };
                    // The neighbour's final traversal at p; this face runs the
                    // other way.
                    let tg = if ug ^ s[g] { scl(t, -1.0) } else { t };
                    let ts = scl(tg, -1.0);
                    let Some(ncs) = canonical_normal(&surface, p) else {
                        continue;
                    };
                    // The interior direction with the surface's own normal.
                    let i = cross(ncs, ts);
                    let d = dot(i, ng);
                    if d.abs() < 1e-6 {
                        continue;
                    }
                    // The interior must lie on the material side of the neighbour.
                    b.faces[f].reversed = d > 0.0;
                    break 'edges;
                }
            }
        }
    }
}
