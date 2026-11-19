//! Hand-written ACIS streams for the tests: a document of records that can be
//! written as SAT text or as SAB binary, and builders for a cube, a cylinder,
//! a sphere, a torus, a torus patch and a B-spline patch.
//!
//! The file has no `crate::` paths, so `iron-formats`' comparison test with
//! cadmpeg includes it by path and feeds the same bytes to both readers.

#![allow(dead_code, clippy::too_many_arguments)]

use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

/// One field of a fixture record.
#[derive(Clone, Debug)]
pub enum T {
    R(i64),
    I(i64),
    D(f64),
    S(String),
    /// A position.
    P([f64; 3]),
    /// A vector.
    V([f64; 3]),
    Fwd,
    Rev,
    Single,
    FwdV,
    /// An absent bound.
    Inf,
    W(&'static str),
    Open,
    Close,
}
use T::*;

fn num(v: f64) -> String {
    format!("{v:?}")
}

/// A stream of records, written either way.
#[derive(Clone, Debug)]
pub struct Doc {
    pub recs: Vec<(String, Vec<T>)>,
    /// Millimetres per unit.
    pub scale: f64,
    pub version: u32,
}

impl Default for Doc {
    fn default() -> Self {
        Self::new()
    }
}

impl Doc {
    pub fn new() -> Doc {
        Doc {
            recs: Vec::new(),
            scale: 1.0,
            version: 20800,
        }
    }

    /// Reserve the next index, to be filled in once its fields are known.
    pub fn slot(&mut self) -> i64 {
        self.recs.push((String::new(), Vec::new()));
        (self.recs.len() - 1) as i64
    }

    pub fn fill(&mut self, at: i64, name: &str, toks: Vec<T>) {
        self.recs[at as usize] = (name.to_string(), toks);
    }

    pub fn add(&mut self, name: &str, toks: Vec<T>) -> i64 {
        let i = self.slot();
        self.fill(i, name, toks);
        i
    }

    /// This stream in the layout of save format 600, which has no id or
    /// history field on any record and no parameter integer on a coedge or
    /// vertex.
    pub fn legacy(&self) -> Doc {
        let mut d = self.clone();
        d.version = 600;
        for (name, toks) in &mut d.recs {
            let head = name.split('-').next().unwrap_or("").to_string();
            if matches!(head.as_str(), "rgb_color") {
                continue;
            }
            if matches!(head.as_str(), "coedge" | "vertex") {
                toks.remove(4 + usize::from(head == "coedge") * 5);
            }
            toks.remove(2);
            toks.remove(1);
        }
        d
    }

    /// This stream followed by `other`, whose references are moved on.
    pub fn append(&mut self, other: &Doc) {
        let base = self.recs.len() as i64;
        for (name, toks) in &other.recs {
            let toks = toks
                .iter()
                .map(|t| match t {
                    R(n) if *n >= 0 => R(n + base),
                    t => t.clone(),
                })
                .collect();
            self.recs.push((name.clone(), toks));
        }
    }

    pub fn text(&self) -> String {
        let mut s = String::new();
        s.push_str(&format!("{} 0 {} 0 \n", self.version, self.recs.len()));
        let strings = ["Synthetic", "ACIS 208.0.0 Win", "Mon Jan 01 00:00:00 2024"];
        for x in strings {
            s.push_str(&format!("{} {} ", x.len(), x));
        }
        s.push('\n');
        s.push_str(&format!("{} 1e-06 1e-10 \n", num(self.scale)));
        for (name, toks) in &self.recs {
            s.push_str(name);
            for t in toks {
                s.push(' ');
                match t {
                    R(n) => s.push_str(&format!("${n}")),
                    I(n) => s.push_str(&n.to_string()),
                    D(v) => s.push_str(&num(*v)),
                    S(x) => s.push_str(&format!("@{} {}", x.len(), x)),
                    P(p) | V(p) => {
                        s.push_str(&format!("{} {} {}", num(p[0]), num(p[1]), num(p[2])))
                    }
                    Fwd => s.push_str("forward"),
                    Rev => s.push_str("reversed"),
                    Single => s.push_str("single"),
                    FwdV => s.push_str("forward_v"),
                    Inf => s.push('I'),
                    W(w) => s.push_str(w),
                    Open => s.push('{'),
                    Close => s.push('}'),
                }
            }
            s.push_str(" #\n");
        }
        s.push_str("End-of-ACIS-data \n");
        s
    }

    pub fn sab(&self) -> Vec<u8> {
        let mut b = b"ACIS BinaryFile".to_vec();
        for v in [self.version, 0, self.recs.len() as u32, 0] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        for x in ["Synthetic", "ACIS 208.0.0 Win", "Mon Jan 01 00:00:00 2024"] {
            b.push(0x07);
            b.push(x.len() as u8);
            b.extend_from_slice(x.as_bytes());
        }
        for v in [self.scale, 1e-6, 1e-10] {
            b.push(0x06);
            b.extend_from_slice(&v.to_le_bytes());
        }
        let name = |b: &mut Vec<u8>, n: &str| {
            let parts: Vec<&str> = n.split('-').collect();
            for (i, p) in parts.iter().enumerate() {
                b.push(if i + 1 == parts.len() { 0x0d } else { 0x0e });
                b.push(p.len() as u8);
                b.extend_from_slice(p.as_bytes());
            }
        };
        for (n, toks) in &self.recs {
            name(&mut b, n);
            for t in toks {
                match t {
                    R(v) => {
                        b.push(0x0c);
                        b.extend_from_slice(&(*v as i32).to_le_bytes());
                    }
                    I(v) => {
                        b.push(0x04);
                        b.extend_from_slice(&(*v as i32).to_le_bytes());
                    }
                    D(v) => {
                        b.push(0x06);
                        b.extend_from_slice(&v.to_le_bytes());
                    }
                    S(x) => {
                        b.push(0x07);
                        b.push(x.len() as u8);
                        b.extend_from_slice(x.as_bytes());
                    }
                    P(p) | V(p) => {
                        b.push(if matches!(t, P(_)) { 0x13 } else { 0x14 });
                        for c in p {
                            b.extend_from_slice(&c.to_le_bytes());
                        }
                    }
                    Rev => b.push(0x0a),
                    Fwd | Single | FwdV | Inf => b.push(0x0b),
                    W(w) => {
                        b.push(0x0d);
                        b.push(w.len() as u8);
                        b.extend_from_slice(w.as_bytes());
                    }
                    Open => b.push(0x0f),
                    Close => b.push(0x10),
                }
            }
            b.push(0x11);
        }
        name(&mut b, "End-of-ACIS-data");
        b.push(0x11);
        b
    }
}

fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scl3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn norm3(a: [f64; 3]) -> [f64; 3] {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    scl3(a, 1.0 / l)
}

/// The lump, shell and body around faces already made.
fn solid(d: &mut Doc, body: i64, lump: i64, shell: i64, faces: &[i64], transform: i64, attr: i64) {
    d.fill(
        body,
        "body",
        vec![R(attr), I(-1), R(-1), R(lump), R(-1), R(transform)],
    );
    d.fill(
        lump,
        "lump",
        vec![R(-1), I(-1), R(-1), R(-1), R(shell), R(body)],
    );
    d.fill(
        shell,
        "shell",
        vec![
            R(-1),
            I(-1),
            R(-1),
            R(-1),
            R(-1),
            R(faces[0]),
            R(-1),
            R(lump),
        ],
    );
}

fn colour_attr(d: &mut Doc, owner: i64, rgb: [f64; 3]) -> i64 {
    d.add(
        "rgb_color-st-attrib",
        vec![
            R(-1),
            I(-1),
            R(-1),
            R(-1),
            R(owner),
            D(rgb[0]),
            D(rgb[1]),
            D(rgb[2]),
        ],
    )
}

fn point_vertex(d: &mut Doc, vertex: i64, point: i64, edge: i64, p: [f64; 3]) {
    d.fill(
        vertex,
        "vertex",
        vec![R(-1), I(-1), R(-1), R(edge), I(0), R(point)],
    );
    d.fill(point, "point", vec![R(-1), I(-1), R(-1), P(p)]);
}

fn plane(d: &mut Doc, at: i64, o: [f64; 3], n: [f64; 3], u: [f64; 3]) {
    d.fill(
        at,
        "plane-surface",
        vec![
            R(-1),
            I(-1),
            R(-1),
            P(o),
            V(n),
            V(u),
            FwdV,
            Inf,
            Inf,
            Inf,
            Inf,
        ],
    );
}

fn edge(d: &mut Doc, at: i64, a: i64, b: i64, p1: f64, coedge: i64, curve: i64, rev: bool) {
    d.fill(
        at,
        "edge",
        vec![
            R(-1),
            I(-1),
            R(-1),
            R(a),
            D(0.0),
            R(b),
            D(p1),
            R(coedge),
            R(curve),
            if rev { Rev } else { Fwd },
            S("unknown".into()),
        ],
    );
}

fn coedge(d: &mut Doc, at: i64, next: i64, prev: i64, partner: i64, e: i64, rev: bool, owner: i64) {
    d.fill(
        at,
        "coedge",
        vec![
            R(-1),
            I(-1),
            R(-1),
            R(next),
            R(prev),
            R(partner),
            R(e),
            if rev { Rev } else { Fwd },
            R(owner),
            I(0),
            R(-1),
        ],
    );
}

fn lp(d: &mut Doc, at: i64, next: i64, coedge: i64, face: i64) {
    d.fill(
        at,
        "loop",
        vec![R(-1), I(-1), R(-1), R(next), R(coedge), R(face)],
    );
}

fn face(d: &mut Doc, at: i64, attr: i64, next: i64, lp: i64, shell: i64, surf: i64, rev: bool) {
    d.fill(
        at,
        "face",
        vec![
            R(attr),
            I(-1),
            R(-1),
            R(next),
            R(lp),
            R(shell),
            R(-1),
            R(surf),
            if rev { Rev } else { Fwd },
            Single,
        ],
    );
}

fn ellipse(d: &mut Doc, at: i64, c: [f64; 3], n: [f64; 3], major: [f64; 3]) {
    d.fill(
        at,
        "ellipse-curve",
        vec![R(-1), I(-1), R(-1), P(c), V(n), V(major), D(1.0), Inf, Inf],
    );
}

/// What a cube is made with.
#[derive(Clone, Debug)]
pub struct CubeOpts {
    pub size: f64,
    /// Columns, scale and translation of a transform record.
    pub transform: Option<([[f64; 3]; 3], f64, [f64; 3])>,
    /// A colour on the first face.
    pub face_colour: Option<[f64; 3]>,
    /// A colour on the body.
    pub body_colour: Option<[f64; 3]>,
    /// The first edge's curve is an intersection curve holding a B-spline.
    pub intcurve_edge: bool,
}

impl Default for CubeOpts {
    fn default() -> Self {
        CubeOpts {
            size: 10.0,
            transform: None,
            face_colour: None,
            body_colour: None,
            intcurve_edge: false,
        }
    }
}

/// A cube of planes and straight edges, with outward normals.
pub fn cube(o: &CubeOpts) -> Doc {
    let mut d = Doc::new();
    let s = o.size;
    let body = d.slot();
    let lump = d.slot();
    let shell = d.slot();
    let faces: Vec<i64> = (0..6).map(|_| d.slot()).collect();
    let loops: Vec<i64> = (0..6).map(|_| d.slot()).collect();
    let coedges: Vec<Vec<i64>> = (0..6).map(|_| (0..4).map(|_| d.slot()).collect()).collect();
    let edges: Vec<i64> = (0..12).map(|_| d.slot()).collect();
    let verts: Vec<i64> = (0..8).map(|_| d.slot()).collect();
    let points: Vec<i64> = (0..8).map(|_| d.slot()).collect();
    let planes: Vec<i64> = (0..6).map(|_| d.slot()).collect();
    let curves: Vec<i64> = (0..12).map(|_| d.slot()).collect();
    let corner = |v: usize| {
        [
            (v & 1) as f64 * s,
            ((v >> 1) & 1) as f64 * s,
            ((v >> 2) & 1) as f64 * s,
        ]
    };

    // Faces: each a cycle of four corners, counter-clockwise seen from outside.
    let mut cycles: Vec<[usize; 4]> = Vec::new();
    let mut normals: Vec<[f64; 3]> = Vec::new();
    for axis in 0..3usize {
        for side in 0..2usize {
            let (p, q) = ((axis + 1) % 3, (axis + 2) % 3);
            let mut cyc = [(0, 0), (1, 0), (1, 1), (0, 1)]
                .map(|(pb, qb)| (side << axis) | (pb << p) | (qb << q));
            if side == 0 {
                cyc.reverse();
            }
            cycles.push(cyc);
            let mut n = [0.0; 3];
            n[axis] = if side == 1 { 1.0 } else { -1.0 };
            normals.push(n);
        }
    }
    // Edges by their corner pair.
    let mut edge_of: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut uses: BTreeMap<usize, Vec<i64>> = BTreeMap::new();
    for (fi, cyc) in cycles.iter().enumerate() {
        for k in 0..4 {
            let (a, b) = (cyc[k], cyc[(k + 1) % 4]);
            let key = (a.min(b), a.max(b));
            let next_edge = edge_of.len();
            let e = *edge_of.entry(key).or_insert(next_edge);
            uses.entry(e).or_default().push(coedges[fi][k]);
        }
    }
    let mut vertex_edge = [0usize; 8];
    for ((a, b), e) in &edge_of {
        vertex_edge[*a] = *e;
        vertex_edge[*b] = *e;
    }
    for (fi, cyc) in cycles.iter().enumerate() {
        for k in 0..4 {
            let (a, b) = (cyc[k], cyc[(k + 1) % 4]);
            let e = edge_of[&(a.min(b), a.max(b))];
            let partner = *uses[&e].iter().find(|c| **c != coedges[fi][k]).unwrap();
            coedge(
                &mut d,
                coedges[fi][k],
                coedges[fi][(k + 1) % 4],
                coedges[fi][(k + 3) % 4],
                partner,
                edges[e],
                a > b,
                loops[fi],
            );
        }
        lp(&mut d, loops[fi], -1, coedges[fi][0], faces[fi]);
        let attr = match o.face_colour {
            Some(c) if fi == 0 => colour_attr(&mut d, faces[fi], c),
            _ => -1,
        };
        face(
            &mut d,
            faces[fi],
            attr,
            if fi + 1 < 6 { faces[fi + 1] } else { -1 },
            loops[fi],
            shell,
            planes[fi],
            false,
        );
        let u = sub3(corner(cyc[1]), corner(cyc[0]));
        plane(&mut d, planes[fi], corner(cyc[0]), normals[fi], norm3(u));
    }
    for ((a, b), e) in &edge_of {
        edge(
            &mut d, edges[*e], verts[*a], verts[*b], s, uses[e][0], curves[*e], false,
        );
        if o.intcurve_edge && *e == 0 {
            d.fill(
                curves[*e],
                "intcurve-curve",
                vec![
                    R(-1),
                    I(-1),
                    R(-1),
                    Fwd,
                    Open,
                    W("exactcur"),
                    W("nubs"),
                    I(1),
                    W("open"),
                    I(2),
                    I(0),
                    I(1),
                    I(1),
                    I(1),
                    D(corner(*a)[0]),
                    D(corner(*a)[1]),
                    D(corner(*a)[2]),
                    D(corner(*b)[0]),
                    D(corner(*b)[1]),
                    D(corner(*b)[2]),
                    W("null_surface"),
                    W("null_surface"),
                    W("nullbs"),
                    W("nullbs"),
                    Close,
                    Inf,
                    Inf,
                ],
            );
        } else {
            d.fill(
                curves[*e],
                "straight-curve",
                vec![
                    R(-1),
                    I(-1),
                    R(-1),
                    P(corner(*a)),
                    V(norm3(sub3(corner(*b), corner(*a)))),
                    Inf,
                    Inf,
                ],
            );
        }
    }
    for v in 0..8 {
        point_vertex(
            &mut d,
            verts[v],
            points[v],
            edges[vertex_edge[v]],
            corner(v),
        );
    }
    let transform = match o.transform {
        Some((cols, k, t)) => d.add(
            "transform",
            vec![
                R(-1),
                I(-1),
                V(cols[0]),
                V(cols[1]),
                V(cols[2]),
                V(t),
                D(k),
                W("rotate"),
                W("no_reflect"),
                W("no_shear"),
            ],
        ),
        None => -1,
    };
    let battr = match o.body_colour {
        Some(c) => colour_attr(&mut d, body, c),
        None => -1,
    };
    solid(&mut d, body, lump, shell, &faces, transform, battr);
    d
}

/// A right circular cylinder on the z axis from 0 to `h`: a cone surface of
/// zero half-angle, two planes and two circles, the side face with a loop at
/// each end.
pub fn cylinder(r: f64, h: f64) -> Doc {
    let mut d = Doc::new();
    let [body, lump, shell] = [d.slot(), d.slot(), d.slot()];
    let [side, top, bot] = [d.slot(), d.slot(), d.slot()];
    let [l_side_top, l_side_bot, l_top, l_bot] = [d.slot(), d.slot(), d.slot(), d.slot()];
    let [c_side_top, c_side_bot, c_top, c_bot] = [d.slot(), d.slot(), d.slot(), d.slot()];
    let [e_top, e_bot] = [d.slot(), d.slot()];
    let [v_top, v_bot, p_top, p_bot] = [d.slot(), d.slot(), d.slot(), d.slot()];
    let [s_side, s_top, s_bot, k_top, k_bot] = [d.slot(), d.slot(), d.slot(), d.slot(), d.slot()];

    d.fill(
        s_side,
        "cone-surface",
        vec![
            R(-1),
            I(-1),
            R(-1),
            P([0.0; 3]),
            V([0.0, 0.0, 1.0]),
            V([r, 0.0, 0.0]),
            D(1.0),
            Inf,
            Inf,
            D(0.0),
            D(1.0),
            D(r),
            Fwd,
            Inf,
            Inf,
            Inf,
            Inf,
        ],
    );
    plane(
        &mut d,
        s_top,
        [0.0, 0.0, h],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
    );
    plane(&mut d, s_bot, [0.0; 3], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]);
    ellipse(&mut d, k_top, [0.0, 0.0, h], [0.0, 0.0, 1.0], [r, 0.0, 0.0]);
    ellipse(&mut d, k_bot, [0.0; 3], [0.0, 0.0, 1.0], [r, 0.0, 0.0]);
    point_vertex(&mut d, v_top, p_top, e_top, [r, 0.0, h]);
    point_vertex(&mut d, v_bot, p_bot, e_bot, [r, 0.0, 0.0]);
    edge(&mut d, e_top, v_top, v_top, TAU, c_top, k_top, false);
    edge(&mut d, e_bot, v_bot, v_bot, TAU, c_bot, k_bot, false);
    coedge(&mut d, c_top, c_top, c_top, c_side_top, e_top, false, l_top);
    coedge(&mut d, c_bot, c_bot, c_bot, c_side_bot, e_bot, false, l_bot);
    coedge(
        &mut d, c_side_top, c_side_top, c_side_top, c_top, e_top, true, l_side_top,
    );
    coedge(
        &mut d, c_side_bot, c_side_bot, c_side_bot, c_bot, e_bot, false, l_side_bot,
    );
    lp(&mut d, l_top, -1, c_top, top);
    lp(&mut d, l_bot, -1, c_bot, bot);
    lp(&mut d, l_side_top, l_side_bot, c_side_top, side);
    lp(&mut d, l_side_bot, -1, c_side_bot, side);
    face(&mut d, side, -1, top, l_side_top, shell, s_side, false);
    face(&mut d, top, -1, bot, l_top, shell, s_top, false);
    face(&mut d, bot, -1, -1, l_bot, shell, s_bot, false);
    solid(&mut d, body, lump, shell, &[side, top, bot], -1, -1);
    d
}

/// A whole sphere: a single face with no loop.
pub fn sphere(c: [f64; 3], r: f64) -> Doc {
    let mut d = Doc::new();
    let [body, lump, shell, f, s] = [d.slot(), d.slot(), d.slot(), d.slot(), d.slot()];
    d.fill(
        s,
        "sphere-surface",
        vec![
            R(-1),
            I(-1),
            R(-1),
            P(c),
            D(r),
            V([0.0, 0.0, 1.0]),
            V([1.0, 0.0, 0.0]),
            FwdV,
            Inf,
            Inf,
            Inf,
            Inf,
        ],
    );
    face(&mut d, f, -1, -1, -1, shell, s, false);
    solid(&mut d, body, lump, shell, &[f], -1, -1);
    d
}

/// A whole torus about the z axis: a single face with no loop.
pub fn torus(big: f64, small: f64) -> Doc {
    let mut d = Doc::new();
    let [body, lump, shell, f, s] = [d.slot(), d.slot(), d.slot(), d.slot(), d.slot()];
    d.fill(
        s,
        "torus-surface",
        vec![
            R(-1),
            I(-1),
            R(-1),
            P([0.0; 3]),
            V([0.0, 0.0, 1.0]),
            D(big),
            D(small),
            V([1.0, 0.0, 0.0]),
            FwdV,
            Inf,
            Inf,
            Inf,
            Inf,
        ],
    );
    face(&mut d, f, -1, -1, -1, shell, s, false);
    solid(&mut d, body, lump, shell, &[f], -1, -1);
    d
}

/// The part of a torus about the z axis with `0 <= u <= pi/2` round the axis
/// and `0 <= v <= pi` round the tube (the upper half): one face bounded by
/// four circular arcs. Its area is `pi^2 * big * small / 2`.
pub fn torus_patch(big: f64, small: f64) -> Doc {
    let mut d = Doc::new();
    let [body, lump, shell, f, s, l] = [d.slot(), d.slot(), d.slot(), d.slot(), d.slot(), d.slot()];
    let ce: Vec<i64> = (0..4).map(|_| d.slot()).collect();
    let ed: Vec<i64> = (0..4).map(|_| d.slot()).collect();
    let ve: Vec<i64> = (0..4).map(|_| d.slot()).collect();
    let po: Vec<i64> = (0..4).map(|_| d.slot()).collect();
    let cu: Vec<i64> = (0..4).map(|_| d.slot()).collect();
    d.fill(
        s,
        "torus-surface",
        vec![
            R(-1),
            I(-1),
            R(-1),
            P([0.0; 3]),
            V([0.0, 0.0, 1.0]),
            D(big),
            D(small),
            V([1.0, 0.0, 0.0]),
            FwdV,
            Inf,
            Inf,
            Inf,
            Inf,
        ],
    );
    let at = |u: f64, v: f64| {
        [
            (big + small * v.cos()) * u.cos(),
            (big + small * v.cos()) * u.sin(),
            small * v.sin(),
        ]
    };
    // A = (0,0), B = (pi/2,0), C = (pi/2,pi), D = (0,pi).
    let pts = [
        at(0.0, 0.0),
        at(PI / 2.0, 0.0),
        at(PI / 2.0, PI),
        at(0.0, PI),
    ];
    for k in 0..4 {
        point_vertex(&mut d, ve[k], po[k], ed[k], pts[k]);
    }
    // AB: the outer circle; BC: half the tube at u = pi/2; DC: the inner
    // circle from D to C; AD: half the tube at u = 0.
    ellipse(
        &mut d,
        cu[0],
        [0.0; 3],
        [0.0, 0.0, 1.0],
        [big + small, 0.0, 0.0],
    );
    ellipse(
        &mut d,
        cu[1],
        [0.0, big, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, small, 0.0],
    );
    ellipse(
        &mut d,
        cu[2],
        [0.0; 3],
        [0.0, 0.0, 1.0],
        [big - small, 0.0, 0.0],
    );
    ellipse(
        &mut d,
        cu[3],
        [big, 0.0, 0.0],
        [0.0, -1.0, 0.0],
        [small, 0.0, 0.0],
    );
    // edges: 0 = AB, 1 = BC, 2 = DC, 3 = AD
    edge(&mut d, ed[0], ve[0], ve[1], PI / 2.0, ce[0], cu[0], false);
    edge(&mut d, ed[1], ve[1], ve[2], PI, ce[1], cu[1], false);
    edge(&mut d, ed[2], ve[3], ve[2], PI / 2.0, ce[2], cu[2], false);
    edge(&mut d, ed[3], ve[0], ve[3], PI, ce[3], cu[3], false);
    // loop A -> B -> C -> D -> A
    let senses = [false, false, true, true];
    for k in 0..4 {
        coedge(
            &mut d,
            ce[k],
            ce[(k + 1) % 4],
            ce[(k + 3) % 4],
            -1,
            ed[k],
            senses[k],
            l,
        );
    }
    lp(&mut d, l, -1, ce[0], f);
    face(&mut d, f, -1, -1, l, shell, s, false);
    solid(&mut d, body, lump, shell, &[f], -1, -1);
    d
}

/// A planar B-spline patch, degree 1 by 1 with three poles along u and two
/// along v, x from 0 to 10 and y from 0 to 20 with z = y / 2, bounded by four
/// straight edges. Its area is `10 * sqrt(500)`. `rational` writes it as a
/// NURBS (a weight with each pole), else as a NUBS.
pub fn spline_patch(rational: bool) -> Doc {
    let mut d = Doc::new();
    let [body, lump, shell, f, s, l] = [d.slot(), d.slot(), d.slot(), d.slot(), d.slot(), d.slot()];
    let ce: Vec<i64> = (0..4).map(|_| d.slot()).collect();
    let ed: Vec<i64> = (0..4).map(|_| d.slot()).collect();
    let ve: Vec<i64> = (0..4).map(|_| d.slot()).collect();
    let po: Vec<i64> = (0..4).map(|_| d.slot()).collect();
    let cu: Vec<i64> = (0..4).map(|_| d.slot()).collect();
    let mut toks = vec![
        R(-1),
        I(-1),
        R(-1),
        Fwd,
        Open,
        W("exactsur"),
        W("full"),
        W(if rational { "nurbs" } else { "nubs" }),
        I(1),
        I(1),
        W("both"),
        W("open"),
        W("open"),
        W("none"),
        W("none"),
        I(3),
        I(2),
        I(0),
        I(1),
        D(0.5),
        I(1),
        I(1),
        I(1),
        I(0),
        I(1),
        I(1),
        I(1),
    ];
    for (y, z) in [(0.0, 0.0), (20.0, 10.0)] {
        for x in [0.0, 5.0, 10.0] {
            toks.extend([D(x), D(y), D(z)]);
            if rational {
                toks.push(D(1.0));
            }
        }
    }
    toks.extend([Close, Inf, Inf, Inf, Inf]);
    d.fill(s, "spline-surface", toks);
    let pts = [
        [0.0, 0.0, 0.0],
        [10.0, 0.0, 0.0],
        [10.0, 20.0, 10.0],
        [0.0, 20.0, 10.0],
    ];
    for k in 0..4 {
        point_vertex(&mut d, ve[k], po[k], ed[k], pts[k]);
        let (a, b) = (pts[k], pts[(k + 1) % 4]);
        d.fill(
            cu[k],
            "straight-curve",
            vec![R(-1), I(-1), R(-1), P(a), V(norm3(sub3(b, a))), Inf, Inf],
        );
        edge(
            &mut d,
            ed[k],
            ve[k],
            ve[(k + 1) % 4],
            1.0,
            ce[k],
            cu[k],
            false,
        );
        coedge(
            &mut d,
            ce[k],
            ce[(k + 1) % 4],
            ce[(k + 3) % 4],
            -1,
            ed[k],
            false,
            l,
        );
    }
    lp(&mut d, l, -1, ce[0], f);
    face(&mut d, f, -1, -1, l, shell, s, false);
    solid(&mut d, body, lump, shell, &[f], -1, -1);
    let _ = (add3([0.0; 3], [0.0; 3]), scl3([0.0; 3], 1.0));
    d
}

/// A right circular cone on the z axis: base circle of radius `r` at z = 0,
/// apex at z = `h`. The side face has one loop, the circle.
pub fn cone(r: f64, h: f64) -> Doc {
    let mut d = Doc::new();
    let [body, lump, shell] = [d.slot(), d.slot(), d.slot()];
    let [side, bot] = [d.slot(), d.slot()];
    let [l_side, l_bot, c_side, c_bot] = [d.slot(), d.slot(), d.slot(), d.slot()];
    let [e, v, p, k, s_side, s_bot] = [d.slot(), d.slot(), d.slot(), d.slot(), d.slot(), d.slot()];
    let slant = (r * r + h * h).sqrt();
    d.fill(
        s_side,
        "cone-surface",
        vec![
            R(-1),
            I(-1),
            R(-1),
            P([0.0; 3]),
            V([0.0, 0.0, 1.0]),
            V([r, 0.0, 0.0]),
            D(1.0),
            Inf,
            Inf,
            D(-r / slant),
            D(h / slant),
            D(r),
            Fwd,
            Inf,
            Inf,
            Inf,
            Inf,
        ],
    );
    plane(&mut d, s_bot, [0.0; 3], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]);
    ellipse(&mut d, k, [0.0; 3], [0.0, 0.0, 1.0], [r, 0.0, 0.0]);
    point_vertex(&mut d, v, p, e, [r, 0.0, 0.0]);
    edge(&mut d, e, v, v, TAU, c_bot, k, false);
    coedge(&mut d, c_bot, c_bot, c_bot, c_side, e, false, l_bot);
    coedge(&mut d, c_side, c_side, c_side, c_bot, e, true, l_side);
    lp(&mut d, l_bot, -1, c_bot, bot);
    lp(&mut d, l_side, -1, c_side, side);
    face(&mut d, side, -1, bot, l_side, shell, s_side, false);
    face(&mut d, bot, -1, -1, l_bot, shell, s_bot, false);
    solid(&mut d, body, lump, shell, &[side, bot], -1, -1);
    d
}

/// A cylinder on the z axis whose section is an ellipse with semi-axes `a`
/// (along x) and `a * ratio`: a cone surface with a ratio other than one.
pub fn elliptic_cylinder(a: f64, ratio: f64, h: f64) -> Doc {
    let mut d = cylinder(a, h);
    for (name, toks) in &mut d.recs {
        match name.as_str() {
            "cone-surface" => toks[6] = D(ratio),
            "ellipse-curve" => toks[6] = D(ratio),
            _ => {}
        }
    }
    // The vertices sit at (a, 0, z), which are on the ellipse.
    d
}

/// The cylinder as ACIS writes it: the side face has one loop that runs the
/// bottom circle, up the seam, the top circle backwards and down the seam.
pub fn cylinder_seam(r: f64, h: f64) -> Doc {
    let mut d = cylinder(r, h);
    // Records of `cylinder`, by index: 3 side, 6 l_side_top, 10 c_side_top,
    // 11 c_side_bot, 12 c_top, 13 c_bot, 14 e_top, 15 e_bot, 16 v_top,
    // 17 v_bot.
    let [seam_up, seam_down, e_seam, k_seam] = [d.slot(), d.slot(), d.slot(), d.slot()];
    d.fill(
        k_seam,
        "straight-curve",
        vec![
            R(-1),
            I(-1),
            R(-1),
            P([r, 0.0, 0.0]),
            V([0.0, 0.0, 1.0]),
            Inf,
            Inf,
        ],
    );
    edge(&mut d, e_seam, 17, 16, h, seam_up, k_seam, false);
    coedge(&mut d, 11, seam_up, seam_down, 13, 15, false, 6);
    coedge(&mut d, seam_up, 10, 11, seam_down, e_seam, false, 6);
    coedge(&mut d, 10, seam_down, seam_up, 12, 14, true, 6);
    coedge(&mut d, seam_down, 11, 10, seam_up, e_seam, true, 6);
    // The face has the one loop.
    lp(&mut d, 6, -1, 11, 3);
    d
}

/// A cone frustum on the z axis: radius `r0` at z = 0 and `r1` at z = `h`,
/// the side face with a loop at each end.
pub fn frustum(r0: f64, r1: f64, h: f64) -> Doc {
    let mut d = cylinder(r0, h);
    let slant = ((r1 - r0).powi(2) + h * h).sqrt();
    for (i, (name, toks)) in d.recs.iter_mut().enumerate() {
        match (i, name.as_str()) {
            (_, "cone-surface") => {
                toks[9] = D((r1 - r0) / slant);
                toks[10] = D(h / slant);
            }
            (23, _) => toks[5] = V([r1, 0.0, 0.0]),
            (18, _) => toks[3] = P([r1, 0.0, h]),
            _ => {}
        }
    }
    d
}
