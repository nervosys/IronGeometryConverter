//! Surfaces: plane, NURBS surface, surface of revolution and sum surface, and
//! their turning into the B-rep's planes, cylinders, cones, spheres and tori
//! where they are those, and into NURBS where they are not.
//!
//! Follows cadmpeg-codec-rhino 0.6.12 `surfaces.rs` (`read_nurbs_surface`,
//! `read_plane_surface_with_parameterization`, `read_revolution`,
//! `read_sum`, `revolution_nurbs`, `sum_nurbs`).
//!
//! Changes from cadmpeg: a revolution whose profile is a line or an arc is the
//! cylinder, cone, plane, sphere or torus it is (cadmpeg keeps the
//! construction and its NURBS; this B-rep's tessellator draws a closed NURBS
//! face whole, and evaluates a rational surface with row weights only, so the
//! analytic form is the one that meshes), and so is a sum of a line with a
//! line or with an arc square to it; a NURBS surface whose poles are coplanar
//! is a plane; the surface's own normal is worked out from the construction,
//! so a face's orientation is the file's whatever form it ends up in; a
//! polycurve profile of several pieces is not read.

use super::curve::*;
use super::wire::*;
use crate::common::seg::{MAX_DEGREE, arc_nurbs, polyline_nurbs};
use crate::common::xf::*;
use iron_geom::brep::Surface;
use iron_geom::nurbs::{KnotVector, NurbsCurve, NurbsSurface};

pub const NURBS_SURFACE: Uuid = uuid(
    0x4ed7_d4de,
    0xe947,
    0x11d3,
    [0xbf, 0xe5, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const PLANE_SURFACE: Uuid = uuid(
    0x4ed7_d4df,
    0xe947,
    0x11d3,
    [0xbf, 0xe5, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const REV_SURFACE: Uuid = uuid(
    0xa162_20d3,
    0x163b,
    0x11d4,
    [0x80, 0x00, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const SUM_SURFACE: Uuid = uuid(
    0xc4cd_5359,
    0x446d,
    0x4690,
    [0x9f, 0xf5, 0x29, 0x05, 0x97, 0x32, 0x47, 0x2b],
);

/// A surface as the file states it.
#[derive(Debug, Clone)]
pub enum Srf {
    /// A plane: a point and its normal.
    Plane {
        origin: P3,
        z: P3,
    },
    Nurbs(NurbsSurface<f64>),
    /// A profile turned about an axis: the first parameter is the angle,
    /// the second the profile's (swapped when `transposed`).
    Rev {
        profile: Cv,
        origin: P3,
        axis: P3,
        angle: [f64; 2],
        param: [f64; 2],
        transposed: bool,
    },
    /// `a(u) + b(v) + base`.
    Sum {
        a: Cv,
        b: Cv,
        base: P3,
    },
}

/// A surface of the B-rep, and whether the file's own normal opposes its.
pub struct Made {
    pub surface: Surface<f64>,
    pub flip: bool,
}

/// The surface of a class wrapper's data.
pub fn decode(env: &Env<'_>, class: &Class, depth: usize) -> R<Srf> {
    if depth > MAX_DEPTH {
        return Err("surfaces nest too deeply".into());
    }
    let mut rd = Rd::new(env.data, class.data.clone())?;
    let s = env.scale;
    if class.id == PLANE_SURFACE {
        let (major, _minor) = packed(&mut rd)?;
        if major != 1 {
            return Err("an unsupported plane surface version".into());
        }
        let origin = scl(rd.point()?, s);
        let x = rd.point()?;
        let y = rd.point()?;
        let z = rd.point()?;
        let x = unit(x).ok_or("a plane with no x axis")?;
        let y = unit(y).ok_or("a plane with no y axis")?;
        let mut z = unit(z).ok_or("a plane with no normal")?;
        // The frame is right-handed; a normal that opposes x cross y is the
        // file's own error, and the axes win.
        if let Some(c) = unit(cross(x, y)) {
            z = c;
        }
        Ok(Srf::Plane { origin, z })
    } else if class.id == NURBS_SURFACE {
        read_nurbs_surface(&mut rd, s).map(Srf::Nurbs)
    } else if class.id == REV_SURFACE {
        let (major, _) = packed(&mut rd)?;
        if !(major == 1 || major == 2) {
            return Err("an unsupported revolution surface version".into());
        }
        let from = scl(rd.point()?, s);
        let to = scl(rd.point()?, s);
        let angle = rd.interval()?;
        if !(angle[0] < angle[1]) || angle[1] - angle[0] > std::f64::consts::TAU + 1e-9 {
            return Err("a revolution angle out of range".into());
        }
        let param = if major >= 2 { rd.interval()? } else { angle };
        if !(param[0] < param[1]) {
            return Err("a revolution parameter interval out of range".into());
        }
        rd.bbox()?;
        let transposed = match rd.i32()? {
            0 => false,
            1 => true,
            _ => return Err("a revolution transpose flag out of range".into()),
        };
        if rd.u8()? != 1 {
            return Err("a revolution without its profile".into());
        }
        let axis = unit(sub(to, from)).ok_or("a revolution axis of no length")?;
        let (profile, _) = read_wrapped(env, rd.pos(), rd.end(), depth + 1)?;
        Ok(Srf::Rev {
            profile,
            origin: from,
            axis,
            angle,
            param,
            transposed,
        })
    } else if class.id == SUM_SURFACE {
        let (major, _) = packed(&mut rd)?;
        if major != 1 {
            return Err("an unsupported sum surface version".into());
        }
        let base = scl(rd.point()?, s);
        rd.bbox()?;
        let (a, next) = read_wrapped(env, rd.pos(), rd.end(), depth + 1)?;
        rd.skip(next - rd.pos())?;
        let (b, _) = read_wrapped(env, rd.pos(), rd.end(), depth + 1)?;
        Ok(Srf::Sum { a, b, base })
    } else {
        Err("an unsupported surface class".into())
    }
}

/// A NURBS surface of the archive, with its coordinates scaled.
pub fn read_nurbs_surface(rd: &mut Rd<'_>, scale: f64) -> R<NurbsSurface<f64>> {
    let (major, _) = packed(rd)?;
    if major != 1 {
        return Err("an unsupported NURBS surface version".into());
    }
    let dim = rd.i32()?;
    let rational = rd.i32()?;
    let uo = rd.i32()?;
    let vo = rd.i32()?;
    let uc = rd.i32()?;
    let vc = rd.i32()?;
    rd.skip(8 + 48)?;
    if !(2..=3).contains(&dim) || !(rational == 0 || rational == 1) {
        return Err("an invalid NURBS surface header".into());
    }
    let ok = |o: i32, c: i32| match (usize::try_from(o), usize::try_from(c)) {
        (Ok(o), Ok(c)) if (2..=MAX_DEGREE + 1).contains(&o) && (o..=MAX_ITEMS).contains(&c) => {
            Some((o, c))
        }
        _ => None,
    };
    let ((uo, uc), (vo, vc)) = match (ok(uo, uc), ok(vo, vc)) {
        (Some(u), Some(v)) => (u, v),
        _ => return Err("an invalid NURBS surface order or pole count".into()),
    };
    let nku = rd.count(8, MAX_ITEMS)?;
    if nku != uo + uc - 2 {
        return Err("a NURBS surface's u knot count does not match".into());
    }
    let ku = read_knots(rd, nku)?;
    let nkv = rd.count(8, MAX_ITEMS)?;
    if nkv != vo + vc - 2 {
        return Err("a NURBS surface's v knot count does not match".into());
    }
    let kv = read_knots(rd, nkv)?;
    let fu = full_knots(&ku, uo, uc)?;
    let fv = full_knots(&kv, vo, vc)?;
    let total = uc
        .checked_mul(vc)
        .filter(|n| *n <= MAX_ITEMS)
        .ok_or("a NURBS surface with too many poles")?;
    let n = rd.count(((dim + rational) * 8) as usize, MAX_ITEMS)?;
    if n != total {
        return Err("a NURBS surface's pole count does not match".into());
    }
    let mut pts = Vec::with_capacity(total);
    let mut weights = Vec::with_capacity(total);
    for _ in 0..total {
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
    let surface = NurbsSurface {
        degree_u: uo - 1,
        degree_v: vo - 1,
        control_points: pts,
        weights,
        count_u: uc,
        count_v: vc,
        knots_u: KnotVector::new(fu).map_err(|e| e.to_string())?,
        knots_v: KnotVector::new(fv).map_err(|e| e.to_string())?,
    };
    surface.validate().map_err(|e| e.to_string())?;
    Ok(surface)
}

/// A piece of a curve as a NURBS: exact for a line, arc or spline.
fn prim_nurbs(p: &Prim) -> Option<NurbsCurve<f64>> {
    match p {
        Prim::Line { a, b } => polyline_nurbs(&[*a, *b]),
        Prim::Arc { c, ex, ey, a0, a1 } => arc_nurbs(*c, *ex, *ey, *a0, a1 - a0),
        Prim::Nurbs(n) => Some(n.clone()),
    }
}

fn single(c: &Cv) -> R<&Prim> {
    match c.parts.as_slice() {
        [one] => Ok(&one.prim),
        _ => Err("a profile of several pieces is not read".into()),
    }
}

/// A surface turned the other way round: first and second parameter swapped.
fn transpose(s: &NurbsSurface<f64>) -> NurbsSurface<f64> {
    let mut points = Vec::with_capacity(s.control_points.len());
    let mut weights = Vec::with_capacity(s.weights.len());
    for j in 0..s.count_v {
        for i in 0..s.count_u {
            points.push(s.control_points[i * s.count_v + j]);
            weights.push(s.weights[i * s.count_v + j]);
        }
    }
    NurbsSurface {
        degree_u: s.degree_v,
        degree_v: s.degree_u,
        control_points: points,
        weights,
        count_u: s.count_v,
        count_v: s.count_u,
        knots_u: s.knots_v.clone(),
        knots_v: s.knots_u.clone(),
    }
}

/// The exact rational NURBS of a revolution (cadmpeg `revolution_nurbs`).
fn revolution_nurbs(
    profile: &NurbsCurve<f64>,
    o: P3,
    axis: P3,
    angle: [f64; 2],
    param: [f64; 2],
    transposed: bool,
) -> R<NurbsSurface<f64>> {
    let spans = (((angle[1] - angle[0]) / std::f64::consts::FRAC_PI_2)
        .ceil()
        .max(1.0) as usize)
        .min(4);
    let step = (angle[1] - angle[0]) / spans as f64;
    let pstep = (param[1] - param[0]) / spans as f64;
    let mut ang: Vec<(f64, f64)> = Vec::new();
    let mut knots: Vec<f64> = Vec::new();
    for span in 0..spans {
        let (a0, a1) = (
            angle[0] + step * span as f64,
            angle[0] + step * (span + 1) as f64,
        );
        if span == 0 {
            ang.push((a0, 1.0));
        }
        ang.push(((a0 + a1) * 0.5, ((a1 - a0) * 0.5).cos()));
        ang.push((a1, 1.0));
        let (t0, t1) = (
            param[0] + pstep * span as f64,
            param[0] + pstep * (span + 1) as f64,
        );
        if span == 0 {
            knots.extend([t0, t0, t0]);
        } else {
            knots.extend([t0, t0]);
        }
        if span + 1 == spans {
            knots.extend([t1, t1, t1]);
        }
    }
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for (theta, aw) in &ang {
        for (p, pw) in profile.control_points.iter().zip(&profile.weights) {
            let rel = sub(p3(*p), o);
            let axial = scl(axis, dot(rel, axis));
            let radial = sub(rel, axial);
            let q = if dot(radial, radial) <= 1e-24 {
                add(o, axial)
            } else {
                add(
                    o,
                    add(axial, scl(rodrigues(radial, axis, *theta), 1.0 / aw)),
                )
            };
            points.push(vec3(q));
            weights.push(pw * aw);
        }
    }
    let s = NurbsSurface {
        degree_u: 2,
        degree_v: profile.degree,
        control_points: points,
        weights,
        count_u: ang.len(),
        count_v: profile.control_points.len(),
        knots_u: KnotVector::new(knots).map_err(|e| e.to_string())?,
        knots_v: profile.knots.clone(),
    };
    s.validate().map_err(|e| e.to_string())?;
    Ok(if transposed { transpose(&s) } else { s })
}

fn rodrigues(v: P3, axis: P3, angle: f64) -> P3 {
    let (c, s) = (angle.cos(), angle.sin());
    add(
        add(scl(v, c), scl(cross(axis, v), s)),
        scl(axis, dot(axis, v) * (1.0 - c)),
    )
}

/// `a(u) + b(v) + base` as a NURBS (cadmpeg `sum_nurbs`).
fn sum_nurbs(a: &NurbsCurve<f64>, b: &NurbsCurve<f64>, base: P3) -> R<NurbsSurface<f64>> {
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for (pa, wa) in a.control_points.iter().zip(&a.weights) {
        for (pb, wb) in b.control_points.iter().zip(&b.weights) {
            points.push(vec3(add(add(p3(*pa), p3(*pb)), base)));
            weights.push(wa * wb);
        }
    }
    let s = NurbsSurface {
        degree_u: a.degree,
        degree_v: b.degree,
        control_points: points,
        weights,
        count_u: a.control_points.len(),
        count_v: b.control_points.len(),
        knots_u: a.knots.clone(),
        knots_v: b.knots.clone(),
    };
    s.validate().map_err(|e| e.to_string())?;
    Ok(s)
}

/// A length to judge closeness by: the surface's own size, with a floor.
fn size_of(points: &[P3]) -> f64 {
    points
        .iter()
        .flat_map(|p| p.iter())
        .fold(1.0_f64, |m, v| m.max(v.abs()))
}

/// A point of the surface and its own normal there (`du x dv`).
fn own_normal(s: &Srf) -> Option<(P3, P3)> {
    match s {
        Srf::Plane { origin, z } => Some((*origin, *z)),
        Srf::Nurbs(n) => {
            let (u0, u1) = n.domain_u();
            let (v0, v1) = n.domain_v();
            let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
            Some((p3(n.evaluate(u, v)), p3(n.normal(u, v)?)))
        }
        Srf::Rev {
            profile,
            origin,
            axis,
            angle,
            transposed,
            ..
        } => {
            let [t0, t1] = profile.domain();
            let t = 0.5 * (t0 + t1);
            let h = 1e-6 * (t1 - t0);
            let theta = 0.5 * (angle[0] + angle[1]);
            let turn = |p: P3| {
                let rel = sub(p, *origin);
                let axial = scl(*axis, dot(rel, *axis));
                add(
                    *origin,
                    add(axial, rodrigues(sub(rel, axial), *axis, theta)),
                )
            };
            let p = turn(profile.eval(t)?);
            let dt = sub(turn(profile.eval(t + h)?), turn(profile.eval(t - h)?));
            let dtheta = cross(*axis, sub(p, *origin));
            let n = cross(dtheta, dt);
            Some((p, if *transposed { scl(n, -1.0) } else { n }))
        }
        Srf::Sum { a, b, base } => {
            let ([a0, a1], [b0, b1]) = (a.domain(), b.domain());
            let (u, v) = (0.5 * (a0 + a1), 0.5 * (b0 + b1));
            let (hu, hv) = (1e-6 * (a1 - a0), 1e-6 * (b1 - b0));
            let du = sub(a.eval(u + hu)?, a.eval(u - hu)?);
            let dv = sub(b.eval(v + hv)?, b.eval(v - hv)?);
            Some((add(add(a.eval(u)?, b.eval(v)?), *base), cross(du, dv)))
        }
    }
}

/// Whether the surface's own normal opposes the canonical one of `surface`.
fn opposes(surface: &Surface<f64>, at: P3, own: P3) -> Option<bool> {
    let n = crate::iges::orient::canonical_normal(surface, at)?;
    let d = dot(n, unit(own)?);
    (d.abs() > 1e-6).then_some(d < 0.0)
}

fn made(surface: Surface<f64>, s: &Srf) -> R<Made> {
    let flip = match own_normal(s) {
        Some((p, n)) => opposes(&surface, p, n).unwrap_or(false),
        None => false,
    };
    Ok(Made { surface, flip })
}

/// The B-rep surface for a surface of the file.
pub fn convert(s: &Srf) -> R<Made> {
    match s {
        Srf::Plane { origin, z } => Ok(Made {
            surface: Surface::Plane {
                origin: vec3(*origin),
                normal: vec3(*z),
            },
            flip: false,
        }),
        Srf::Nurbs(n) => {
            let pts: Vec<P3> = n.control_points.iter().map(|p| p3(*p)).collect();
            let tol = 1e-9 * size_of(&pts);
            if let Some((p, nrm)) = own_normal(s)
                && let Some(nu) = unit(nrm)
                && pts.iter().all(|q| dot(sub(*q, p), nu).abs() <= tol)
            {
                return Ok(Made {
                    surface: Surface::Plane {
                        origin: vec3(p),
                        normal: vec3(nu),
                    },
                    flip: false,
                });
            }
            Ok(Made {
                surface: Surface::Nurbs(n.clone()),
                flip: false,
            })
        }
        Srf::Rev {
            profile,
            origin,
            axis,
            angle,
            param,
            transposed,
        } => {
            let prim = single(profile)?;
            if let Some(surface) = revolved(prim, *origin, *axis) {
                return made(surface, s);
            }
            let curve = prim_nurbs(prim).ok_or("a revolution profile that is not a curve")?;
            let n = revolution_nurbs(&curve, *origin, *axis, *angle, *param, *transposed)?;
            Ok(Made {
                surface: Surface::Nurbs(n),
                flip: false,
            })
        }
        Srf::Sum { a, b, base } => {
            let (pa, pb) = (single(a)?, single(b)?);
            if let Some(surface) = summed(pa, pb, *base) {
                return made(surface, s);
            }
            let (ca, cb) = (
                prim_nurbs(pa).ok_or("a sum surface curve that is not a curve")?,
                prim_nurbs(pb).ok_or("a sum surface curve that is not a curve")?,
            );
            Ok(Made {
                surface: Surface::Nurbs(sum_nurbs(&ca, &cb, *base)?),
                flip: false,
            })
        }
    }
}

/// The axial and radial parts of a point about an axis.
fn about(p: P3, o: P3, a: P3) -> (f64, P3) {
    let rel = sub(p, o);
    let h = dot(rel, a);
    (h, sub(rel, scl(a, h)))
}

/// The analytic surface a line or an arc makes turned about an axis.
fn revolved(prim: &Prim, o: P3, a: P3) -> Option<Surface<f64>> {
    match prim {
        Prim::Line { a: p, b: q } => {
            let tol = 1e-9 * size_of(&[*p, *q, o]);
            let d = sub(*q, *p);
            let (hp, rp) = about(*p, o, a);
            let (_, rq) = about(*q, o, a);
            let rpl = len(rp);
            if len(cross(d, a)) <= 1e-9 * len(d) {
                // Parallel to the axis: a cylinder, if off it.
                return (rpl > tol).then(|| Surface::Cylinder {
                    origin: vec3(add(o, scl(a, hp))),
                    axis: vec3(a),
                    radius: rpl,
                });
            }
            if dot(d, a).abs() <= 1e-9 * len(d) {
                // Square to the axis: a plane.
                return Some(Surface::Plane {
                    origin: vec3(*p),
                    normal: vec3(a),
                });
            }
            // Meets the axis (is coplanar with it): a cone.
            let coplanar =
                dot(d, cross(sub(*p, o), a)).abs() <= 1e-9 * len(d) * size_of(&[*p, *q, o]);
            if !coplanar {
                return None;
            }
            let e = unit(if rpl > tol { rp } else { rq })?;
            let (sp, sq) = (dot(rp, e), dot(rq, e));
            if (sp - sq).abs() <= tol {
                return None;
            }
            let t = sp / (sp - sq);
            let apex = add(*p, scl(d, t));
            let m = add(*p, scl(d, 0.5));
            let (hm, rm) = about(m, o, a);
            let (ha, _) = about(apex, o, a);
            let s = hm - ha;
            let dir = if s >= 0.0 { a } else { scl(a, -1.0) };
            let half = len(rm).atan2(s.abs());
            (half > 1e-9 && half < std::f64::consts::FRAC_PI_2 - 1e-9).then(|| Surface::Cone {
                apex: vec3(apex),
                axis: vec3(dir),
                half_angle: half,
            })
        }
        Prim::Arc { c, ex, ey, .. } => {
            let nrm = unit(cross(*ex, *ey))?;
            let r = len(*ex);
            let tol = 1e-9 * size_of(&[*c, o]).max(r);
            // The arc's plane must hold the axis.
            if dot(nrm, a).abs() > 1e-9 || dot(sub(o, *c), nrm).abs() > tol {
                return None;
            }
            let (h, rad) = about(*c, o, a);
            if len(rad) <= tol {
                Some(Surface::Sphere {
                    centre: vec3(*c),
                    radius: r,
                })
            } else {
                Some(Surface::Torus {
                    centre: vec3(add(o, scl(a, h))),
                    axis: vec3(a),
                    major_radius: len(rad),
                    minor_radius: r,
                })
            }
        }
        Prim::Nurbs(_) => None,
    }
}

/// The analytic surface a line and a line, or a line and an arc square to it,
/// make when summed.
fn summed(a: &Prim, b: &Prim, base: P3) -> Option<Surface<f64>> {
    match (a, b) {
        (Prim::Line { a: p, b: q }, Prim::Line { a: r, b: s }) => {
            let n = unit(cross(sub(*q, *p), sub(*s, *r)))?;
            Some(Surface::Plane {
                origin: vec3(add(add(*p, *r), base)),
                normal: vec3(n),
            })
        }
        (Prim::Line { a: p, b: q }, Prim::Arc { c, ex, ey, .. })
        | (Prim::Arc { c, ex, ey, .. }, Prim::Line { a: p, b: q }) => {
            let d = unit(sub(*q, *p))?;
            let nrm = unit(cross(*ex, *ey))?;
            if len(cross(d, nrm)) > 1e-9 {
                return None;
            }
            Some(Surface::Cylinder {
                origin: vec3(add(add(*c, *p), base)),
                axis: vec3(d),
                radius: len(*ex),
            })
        }
        _ => None,
    }
}
