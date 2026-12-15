//! `ON_Extrusion`: a planar profile swept along a line, turned into a B-rep.
//!
//! Follows cadmpeg-codec-rhino 0.6.12 `extrusion.rs` (`decode`: the layout of
//! the payload, the frame of the profile plane, the profile boundaries and
//! their orientation, the mitering of an end, the caps; `transform_local`,
//! `mitered_local`, `cap_frame`) and `surfaces.rs` (`extrusion_nurbs`, the
//! exact ruled surface between the curve at each end).
//!
//! Changes from cadmpeg: cadmpeg keeps the extrusion as a construction and
//! hands the lateral surfaces on as NURBS; here each profile segment becomes
//! a face of a B-rep, on the plane or cylinder it is where the segment is a
//! line or a circular arc and the ends are not mitered, and on the ruled NURBS
//! otherwise, with a planar face at each end that is capped. The profile
//! boundaries are turned so that the outer one runs counter-clockwise and a
//! hole clockwise, the faces face outward, and a whole shell that comes out
//! inside out is turned over. The mesh cache of the payload is not read; a
//! profile that is not a polycurve of closed boundaries when there are
//! several is refused.

use super::brep::assemble;
use super::curve::{self, Cv};
use super::wire::*;
use crate::common::seg::{Seg, chain_points, reverse_chain};
use crate::common::xf::*;
use igc_geom::brep::{Brep, BrepEdge, EdgeUse, Face, Loop, Surface};
use igc_geom::nurbs::{KnotVector, NurbsCurve, NurbsSurface};

pub const ON_EXTRUSION: Uuid = uuid(
    0x36f5_3175,
    0x72b8,
    0x4d47,
    [0xbf, 0x1f, 0xb4, 0xe6, 0xfc, 0x24, 0xf4, 0xb9],
);

/// The most segments a profile may have.
const MAX_SEGMENTS: usize = 1 << 16;

/// The placement of the profile plane at one end.
#[derive(Clone, Copy)]
struct Frame {
    origin: P3,
    x: P3,
    y: P3,
    z: P3,
    miter: Option<P3>,
}

fn rodrigues(v: P3, axis: P3, angle: f64) -> P3 {
    let (c, s) = (angle.cos(), angle.sin());
    add(
        add(scl(v, c), scl(cross(axis, v), s)),
        scl(axis, dot(axis, v) * (1.0 - c)),
    )
}

impl Frame {
    /// The profile plane's own point or vector, slid along the miter plane.
    fn mitered(&self, p: P3) -> P3 {
        let Some(n) = self.miter else { return p };
        if n[0] == 0.0 && n[1] == 0.0 {
            return p;
        }
        let Some(axis) = unit([-n[1], n[0], 0.0]) else {
            return p;
        };
        let c = 1.0 - 1.0 / n[2];
        let scaled = [
            (1.0 - c * axis[1] * axis[1]) * p[0] + c * axis[0] * axis[1] * p[1],
            c * axis[0] * axis[1] * p[0] + (1.0 - c * axis[0] * axis[0]) * p[1],
            p[2],
        ];
        rodrigues(scaled, axis, n[0].hypot(n[1]).atan2(n[2]))
    }

    fn vector(&self, v: P3) -> P3 {
        let l = self.mitered(v);
        add(add(scl(self.x, l[0]), scl(self.y, l[1])), scl(self.z, l[2]))
    }

    fn point(&self, p: P3) -> P3 {
        add(self.origin, self.vector(p))
    }

    /// The normal of the plane the profile lies in at this end.
    fn normal(&self) -> Option<P3> {
        unit(cross(
            self.vector([1.0, 0.0, 0.0]),
            self.vector([0.0, 1.0, 0.0]),
        ))
    }

    fn seg(&self, s: &Seg, exact_arc: bool) -> Option<Seg> {
        Some(match s {
            Seg::Line { a, b } => Seg::Line {
                a: self.point(*a),
                b: self.point(*b),
            },
            Seg::Arc { c, ex, ey, t0, t1 } if exact_arc => Seg::Arc {
                c: self.point(*c),
                ex: self.vector(*ex),
                ey: self.vector(*ey),
                t0: *t0,
                t1: *t1,
            },
            other => {
                let mut n = other.nurbs()?;
                for p in &mut n.control_points {
                    *p = vec3(self.point(p3(*p)));
                }
                Seg::Nurbs(n)
            }
        })
    }
}

fn unit_vector(v: P3) -> Option<P3> {
    let u = unit(v)?;
    ((len(v) - 1.0).abs() < 1e-6).then_some(u)
}

/// A B-rep from an `ON_Extrusion` class payload.
pub fn decode(env: &Env<'_>, class: &Class) -> R<Brep<f64>> {
    let outer = chunk_at(env.data, class.data.start, class.data.end, env.ar)?;
    if outer.typecode != ANONYMOUS || outer.short {
        return Err("an extrusion without its anonymous chunk".into());
    }
    let mut rd = Rd::new(env.data, outer.body.clone())?;
    let (major, minor) = (rd.i32()?, rd.i32()?);
    if major != 1 || minor < 0 {
        return Err("an unsupported extrusion version".into());
    }
    let (profile_class, next) = class_at(env.data, rd.pos(), rd.end(), env.ar)?;
    rd.skip(next - rd.pos())?;
    let s = env.scale;
    let from = scl(rd.point()?, s);
    let to = scl(rd.point()?, s);
    let trim = rd.interval()?;
    if trim[0] >= trim[1] || trim[0] < 0.0 || trim[1] > 1.0 {
        return Err("an extrusion trim outside its path".into());
    }
    let up = rd.point()?;
    let present = [rd.bool()?, rd.bool()?];
    let normals = [rd.point()?, rd.point()?];
    rd.interval()?;
    rd.u8()?;
    let count = if minor >= 1 { rd.i32()? } else { 1 };
    let count = usize::try_from(count)
        .ok()
        .filter(|c| (1..=MAX_SEGMENTS).contains(c))
        .ok_or("an extrusion with no profile")?;
    let raw_caps = if minor >= 2 {
        [rd.bool()?, rd.bool()?]
    } else {
        [false, false]
    };

    let delta = sub(to, from);
    let tangent = unit(delta).ok_or("an extrusion path of no length")?;
    let up = unit_vector(up).ok_or("an extrusion up vector that is not a unit vector")?;
    if dot(up, tangent).abs() > 1e-6 {
        return Err("an extrusion up vector that is not square to its path".into());
    }
    let x = unit(cross(up, tangent)).ok_or("an extrusion with no profile x axis")?;
    let miter = |on: bool, n: P3| {
        if !on {
            return None;
        }
        unit(n).filter(|n| n[2] > 1e-9)
    };
    let origins = [
        add(from, scl(delta, trim[0])),
        add(from, scl(delta, trim[1])),
    ];
    let frames = [0, 1].map(|i| Frame {
        origin: origins[i],
        x,
        y: up,
        z: tangent,
        miter: miter(present[i], normals[i]),
    });

    // The profiles: one curve, or the children of a polycurve.
    let profiles: Vec<Cv> = if count == 1 {
        vec![curve::decode(env, &profile_class, 1)?]
    } else {
        let kids = curve::polycurve_children(env, &profile_class)?;
        if kids.len() != count {
            return Err("an extrusion's profile count does not match".into());
        }
        kids
    };
    let mut chains: Vec<Vec<Seg>> = Vec::with_capacity(profiles.len());
    for p in &profiles {
        let segs = p.all_segs().ok_or("an extrusion profile with no extent")?;
        if segs.len() > MAX_SEGMENTS {
            return Err("an extrusion profile with too many segments".into());
        }
        if segs.iter().any(|g| !seg_flat(g)) {
            return Err("an extrusion profile off its plane".into());
        }
        chains.push(segs);
    }
    let closed: Vec<bool> = chains
        .iter()
        .map(|c| match (c.first(), c.last()) {
            (Some(a), Some(b)) => dist(a.start(), b.end()) <= 1e-9 * size(&[a.start(), b.end()]),
            _ => false,
        })
        .collect();
    // Outer boundary counter-clockwise, holes clockwise.
    for (i, chain) in chains.iter_mut().enumerate() {
        if closed[i] {
            let area = signed_area(chain);
            let want_ccw = i == 0;
            if (area > 0.0) != want_ccw && area != 0.0 {
                *chain = reverse_chain(chain);
            }
        }
    }
    let all_closed = closed.iter().all(|c| *c);
    let caps = if minor >= 2 {
        raw_caps
    } else {
        [all_closed, all_closed]
    };
    if (caps[0] || caps[1]) && !all_closed {
        return Err("a capped extrusion needs closed profiles".into());
    }

    let mut b = Brep::new();
    let d = sub(origins[1], origins[0]);
    // Per profile: the vertices at each end and the edges.
    struct Ring {
        edges: [Vec<u32>; 2],
        verticals: Vec<u32>,
        n: usize,
    }
    let mut rings: Vec<Ring> = Vec::new();
    for (ci, chain) in chains.iter().enumerate() {
        let n = chain.len();
        let nv = if closed[ci] { n } else { n + 1 };
        let mut vertex = [Vec::new(), Vec::new()];
        for (end, frame) in frames.iter().enumerate() {
            for j in 0..nv {
                let p = if j < n {
                    chain[j].start()
                } else {
                    chain[n - 1].end()
                };
                b.vertices.push(vec3(frame.point(p)));
                vertex[end].push((b.vertices.len() - 1) as u32);
            }
        }
        let mut ring = Ring {
            edges: [Vec::new(), Vec::new()],
            verticals: Vec::new(),
            n,
        };
        for (end, frame) in frames.iter().enumerate() {
            for (j, g) in chain.iter().enumerate() {
                let seg = frame
                    .seg(g, frames[0].miter.is_none() && frames[1].miter.is_none())
                    .ok_or("a profile segment that cannot be placed")?;
                b.curves.push(seg.to_curve());
                b.edges.push(BrepEdge {
                    start: vertex[end][j],
                    end: vertex[end][(j + 1) % nv],
                    curve: Some((b.curves.len() - 1) as u32),
                    material: None,
                });
                ring.edges[end].push((b.edges.len() - 1) as u32);
            }
        }
        #[allow(clippy::needless_range_loop)]
        for j in 0..nv {
            let seg = Seg::Line {
                a: p3(b.vertices[vertex[0][j] as usize]),
                b: p3(b.vertices[vertex[1][j] as usize]),
            };
            b.curves.push(seg.to_curve());
            b.edges.push(BrepEdge {
                start: vertex[0][j],
                end: vertex[1][j],
                curve: Some((b.curves.len() - 1) as u32),
                material: None,
            });
            ring.verticals.push((b.edges.len() - 1) as u32);
        }
        rings.push(ring);
    }

    // Lateral faces.
    for (ci, chain) in chains.iter().enumerate() {
        let ring = &rings[ci];
        let n = ring.n;
        for (j, g) in chain.iter().enumerate() {
            let bottom = frames[0]
                .seg(g, frames[0].miter.is_none() && frames[1].miter.is_none())
                .ok_or("a profile segment that cannot be placed")?;
            let top = frames[1]
                .seg(g, frames[0].miter.is_none() && frames[1].miter.is_none())
                .ok_or("a profile segment that cannot be placed")?;
            let (surface, reversed) = lateral(&bottom, &top, d, tangent)?;
            b.surfaces.push(surface);
            let si = (b.surfaces.len() - 1) as u32;
            let j1 = if ring.verticals.len() == n {
                (j + 1) % n
            } else {
                j + 1
            };
            let uses = vec![
                EdgeUse {
                    edge: ring.edges[0][j],
                    reversed: false,
                },
                EdgeUse {
                    edge: ring.verticals[j1],
                    reversed: false,
                },
                EdgeUse {
                    edge: ring.edges[1][j],
                    reversed: true,
                },
                EdgeUse {
                    edge: ring.verticals[j],
                    reversed: true,
                },
            ];
            push_face(&mut b, si, uses_for(uses, reversed), reversed);
        }
    }

    // Caps.
    for (end, frame) in frames.iter().enumerate() {
        if !caps[end] {
            continue;
        }
        let n = frame.normal().ok_or("a cap with no plane")?;
        // The cap faces away from the other one.
        let away = if end == 1 { d } else { scl(d, -1.0) };
        let reversed = dot(n, away) < 0.0;
        b.surfaces.push(Surface::Plane {
            origin: vec3(frame.origin),
            normal: vec3(n),
        });
        let si = (b.surfaces.len() - 1) as u32;
        let mut loops = Vec::new();
        for ring in &rings {
            let mut uses: Vec<EdgeUse> = ring.edges[end]
                .iter()
                .map(|e| EdgeUse {
                    edge: *e,
                    reversed: false,
                })
                .collect();
            if reversed {
                uses.reverse();
                for u in &mut uses {
                    u.reversed = !u.reversed;
                }
            }
            b.loops.push(Loop { edges: uses });
            loops.push((b.loops.len() - 1) as u32);
        }
        b.faces.push(Face {
            surface: si,
            loops,
            reversed,
            material: None,
            loops_oriented: true,
        });
    }
    assemble(&mut b);
    Ok(b)
}

/// The loop of a lateral face, turned round when the face is reversed.
fn uses_for(mut uses: Vec<EdgeUse>, reversed: bool) -> Vec<EdgeUse> {
    if reversed {
        uses.reverse();
        for u in &mut uses {
            u.reversed = !u.reversed;
        }
    }
    uses
}

fn push_face(b: &mut Brep<f64>, surface: u32, uses: Vec<EdgeUse>, reversed: bool) {
    b.loops.push(Loop { edges: uses });
    b.faces.push(Face {
        surface,
        loops: vec![(b.loops.len() - 1) as u32],
        reversed,
        material: None,
        loops_oriented: true,
    });
}

fn size(points: &[P3]) -> f64 {
    points
        .iter()
        .flat_map(|p| p.iter())
        .fold(1.0_f64, |m, v| m.max(v.abs()))
}

/// Whether a profile segment lies in the plane `z = 0`.
fn seg_flat(s: &Seg) -> bool {
    let flat = |p: P3| p[2] == 0.0;
    match s {
        Seg::Line { a, b } => flat(*a) && flat(*b),
        Seg::Arc { c, ex, ey, .. } => flat(*c) && flat(*ex) && flat(*ey),
        Seg::Nurbs(n) => n.control_points.iter().all(|p| p.c[2] == 0.0),
    }
}

/// Twice the signed area of a closed chain in the profile plane.
fn signed_area(chain: &[Seg]) -> f64 {
    let pts = chain_points(&chain.to_vec(), 32);
    let mut a = 0.0;
    for (i, p) in pts.iter().enumerate() {
        let q = pts[(i + 1) % pts.len()];
        a += p[0] * q[1] - q[0] * p[1];
    }
    a
}

/// The lateral surface between the curve at each end of one profile segment,
/// and whether the face on it is reversed (its outward normal, to the right
/// of the profile's direction, opposes the surface's).
fn lateral(bottom: &Seg, top: &Seg, d: P3, tangent: P3) -> R<(Surface<f64>, bool)> {
    let mid = |s: &Seg| s.at(0.5);
    let m0 = mid(bottom);
    let dir = sub(bottom.end(), bottom.start());
    // The direction the profile runs at the middle of the segment.
    let probe = sub(bottom.at(0.51), bottom.at(0.49));
    let outward = unit(cross(if len(probe) > 0.0 { probe } else { dir }, d));
    match (bottom, top) {
        (Seg::Line { a, b }, Seg::Line { .. }) => {
            let n = unit(cross(sub(*b, *a), sub(top.start(), *a)))
                .or(outward)
                .ok_or("a lateral face with no plane")?;
            let own = outward.unwrap_or(n);
            Ok((
                Surface::Plane {
                    origin: vec3(*a),
                    normal: vec3(n),
                },
                dot(n, own) < 0.0,
            ))
        }
        (Seg::Arc { c, ex, .. }, Seg::Arc { .. }) => {
            let r = len(*ex);
            let surface = Surface::Cylinder {
                origin: vec3(*c),
                axis: vec3(tangent),
                radius: r,
            };
            let reversed = match (outward, crate::iges::orient::canonical_normal(&surface, m0)) {
                (Some(o), Some(cn)) => dot(o, cn) < 0.0,
                _ => false,
            };
            Ok((surface, reversed))
        }
        _ => {
            let (c0, c1) = (
                bottom.nurbs().ok_or("a profile segment that is no curve")?,
                top.nurbs().ok_or("a profile segment that is no curve")?,
            );
            Ok((Surface::Nurbs(ruled(&c0, &c1)?), false))
        }
    }
}

/// The exact degree-one ruled surface between two curves with the same
/// structure (cadmpeg `extrusion_nurbs`).
fn ruled(a: &NurbsCurve<f64>, b: &NurbsCurve<f64>) -> R<NurbsSurface<f64>> {
    if a.degree != b.degree || a.control_points.len() != b.control_points.len() {
        return Err("the ends of an extrusion do not match".into());
    }
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for ((pa, wa), pb) in a
        .control_points
        .iter()
        .zip(&a.weights)
        .zip(&b.control_points)
    {
        points.push(*pa);
        points.push(*pb);
        weights.push(*wa);
        weights.push(*wa);
    }
    let s = NurbsSurface {
        degree_u: a.degree,
        degree_v: 1,
        control_points: points,
        weights,
        count_u: a.control_points.len(),
        count_v: 2,
        knots_u: a.knots.clone(),
        knots_v: KnotVector::new(vec![0.0, 0.0, 1.0, 1.0]).map_err(|e| e.to_string())?,
    };
    s.validate().map_err(|e| e.to_string())?;
    Ok(s)
}
