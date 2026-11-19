//! From a shape file's curves and surfaces to the B-rep's: placing them,
//! trimming splines to an edge's range, and turning extrusions, revolutions
//! and offsets into the analytic surface they are where they are one.
//!
//! Follows cadmpeg-codec-freecad 0.6.12 `brep.rs` (`append_text_curve`,
//! `append_text_surface`, which say what each curve and surface family is
//! in closed form), `topology_transfer.rs` (`located_curve`,
//! `located_surface`, `transform_curve`, `transform_surface`,
//! `normalize_occt_curve_range`, `occt_subset_local_range`) and
//! `topology_transfer/locations.rs` (the placing of geometry by a location).
//!
//! Changes from cadmpeg:
//!
//! - The target is `iron_geom`'s B-rep, which has no ellipse, parabola,
//!   hyperbola, extrusion, revolution or offset: an ellipse becomes a
//!   rational quadratic NURBS (exact), a parabola a quadratic Bezier (exact),
//!   a hyperbola a polyline, and an offset curve a polyline. cadmpeg keeps
//!   each as the curve it is.
//! - A surface of extrusion or revolution is the plane, cylinder, cone,
//!   sphere or torus it is where its basis curve makes one; otherwise a
//!   NURBS (exact: an extruded or revolved spline, circle or ellipse is a
//!   rational spline), over the extent the face's own boundary reaches where
//!   the basis is unbounded. cadmpeg keeps the construction.
//! - An offset of a plane, cylinder, cone, sphere or torus is the same kind
//!   of surface moved; an offset of anything else is refused.
//! - An edge's curve is trimmed to the edge's range, by knot insertion for a
//!   spline, so the B-rep's edge runs from its start to its end exactly.
//! - Whether a face's own normal opposes the B-rep surface's is returned with
//!   each surface (a left-handed frame; the extrusion or revolution's own
//!   parametrisation), so the face's orientation is the file's.

use super::shape::{Curve, Surf};
use crate::common::seg::{Seg, arc_nurbs, bezier_nurbs, polyline_nurbs, power_to_bezier};
use crate::common::xf::*;
use iron_core::Vec3;
use iron_geom::brep::Surface;
use iron_geom::nurbs::{KnotVector, NurbsCurve, NurbsSurface};
use std::f64::consts::{FRAC_PI_2, TAU};

type R<T> = Result<T, String>;

/// A surface of the B-rep, and whether the file's own normal opposes it.
pub struct Made {
    pub surface: Surface<f64>,
    pub flip: bool,
}

fn unit_of(v: P3, what: &str) -> R<P3> {
    unit(v).ok_or_else(|| format!("{what} has no direction"))
}

/// The orthonormal frame of a conic: unit axis, unit x, and y = z x x.
fn frame(z: P3, x: P3) -> R<(P3, P3, P3)> {
    let z = unit_of(z, "an axis")?;
    let x = sub(x, scl(z, dot(x, z)));
    let x = match unit(x) {
        Some(x) => x,
        None => perp(z),
    };
    Ok((z, x, cross(z, x)))
}

// ---- placing ---------------------------------------------------------------------

fn put_curve(c: &Curve, m: &Xf) -> Curve {
    let s = m.scale();
    let pt = |p: P3| m.point(p);
    let vc = |v: P3| m.vector(v);
    match c {
        Curve::Line { o, d } => Curve::Line {
            o: pt(*o),
            d: vc(*d),
        },
        Curve::Circle { c, z, x, r } => Curve::Circle {
            c: pt(*c),
            z: vc(*z),
            x: vc(*x),
            r: r * s,
        },
        Curve::Ellipse { c, z, x, a, b } => Curve::Ellipse {
            c: pt(*c),
            z: vc(*z),
            x: vc(*x),
            a: a * s,
            b: b * s,
        },
        Curve::Parabola { v, z, x, f } => Curve::Parabola {
            v: pt(*v),
            z: vc(*z),
            x: vc(*x),
            f: f * s,
        },
        Curve::Hyperbola { c, z, x, a, b } => Curve::Hyperbola {
            c: pt(*c),
            z: vc(*z),
            x: vc(*x),
            a: a * s,
            b: b * s,
        },
        Curve::Nurbs { curve, periodic } => {
            let mut n = curve.clone();
            for p in &mut n.control_points {
                *p = vec3(pt(p3(*p)));
            }
            Curve::Nurbs {
                curve: n,
                periodic: *periodic,
            }
        }
        Curve::Trimmed { range, basis } => Curve::Trimmed {
            range: *range,
            basis: Box::new(put_curve(basis, m)),
        },
        Curve::Offset { dist, dir, basis } => Curve::Offset {
            dist: dist * s,
            dir: vc(*dir),
            basis: Box::new(put_curve(basis, m)),
        },
    }
}

fn put_surf(sf: &Surf, m: &Xf) -> Surf {
    let s = m.scale();
    let pt = |p: P3| m.point(p);
    let vc = |v: P3| m.vector(v);
    match sf {
        Surf::Plane { o, z, x, left } => Surf::Plane {
            o: pt(*o),
            z: vc(*z),
            x: vc(*x),
            left: *left,
        },
        Surf::Cylinder { o, z, x, r, left } => Surf::Cylinder {
            o: pt(*o),
            z: vc(*z),
            x: vc(*x),
            r: r * s,
            left: *left,
        },
        Surf::Cone {
            o,
            z,
            x,
            r,
            angle,
            left,
        } => Surf::Cone {
            o: pt(*o),
            z: vc(*z),
            x: vc(*x),
            r: r * s,
            angle: *angle,
            left: *left,
        },
        Surf::Sphere { c, z, x, r, left } => Surf::Sphere {
            c: pt(*c),
            z: vc(*z),
            x: vc(*x),
            r: r * s,
            left: *left,
        },
        Surf::Torus {
            c,
            z,
            x,
            big,
            small,
            left,
        } => Surf::Torus {
            c: pt(*c),
            z: vc(*z),
            x: vc(*x),
            big: big * s,
            small: small * s,
            left: *left,
        },
        Surf::Extrusion { dir, basis } => Surf::Extrusion {
            dir: vc(*dir),
            basis: put_curve(basis, m),
        },
        Surf::Revolution { o, axis, basis } => Surf::Revolution {
            o: pt(*o),
            axis: vc(*axis),
            basis: put_curve(basis, m),
        },
        Surf::Nurbs { surface } => {
            let mut n = surface.clone();
            for p in &mut n.control_points {
                *p = vec3(pt(p3(*p)));
            }
            Surf::Nurbs { surface: n }
        }
        Surf::Trimmed { basis } => Surf::Trimmed {
            basis: Box::new(put_surf(basis, m)),
        },
        Surf::Offset { dist, basis } => Surf::Offset {
            dist: dist * s,
            basis: Box::new(put_surf(basis, m)),
        },
    }
}

// ---- evaluating --------------------------------------------------------------------

/// The domain of a spline curve.
fn domain(n: &NurbsCurve<f64>) -> (f64, f64) {
    n.domain()
}

/// A point of a curve at a parameter.
pub fn eval(c: &Curve, t: f64) -> Option<P3> {
    let p = match c {
        Curve::Line { o, d } => add(*o, scl(*d, t)),
        Curve::Circle { c, z, x, r } => {
            let (_, x, y) = frame(*z, *x).ok()?;
            add(*c, scl(add(scl(x, t.cos()), scl(y, t.sin())), *r))
        }
        Curve::Ellipse { c, z, x, a, b } => {
            let (_, x, y) = frame(*z, *x).ok()?;
            add(*c, add(scl(x, a * t.cos()), scl(y, b * t.sin())))
        }
        Curve::Parabola { v, z, x, f } => {
            let (_, x, y) = frame(*z, *x).ok()?;
            add(*v, add(scl(x, t * t / (4.0 * f)), scl(y, t)))
        }
        Curve::Hyperbola { c, z, x, a, b } => {
            let (_, x, y) = frame(*z, *x).ok()?;
            add(*c, add(scl(x, a * t.cosh()), scl(y, b * t.sinh())))
        }
        Curve::Nurbs { curve, periodic } => {
            let (d0, d1) = domain(curve);
            let t = if *periodic && d1 > d0 {
                d0 + (t - d0).rem_euclid(d1 - d0)
            } else {
                t.clamp(d0, d1)
            };
            p3(curve.evaluate(t))
        }
        Curve::Trimmed { basis, .. } => eval(basis, t)?,
        Curve::Offset { dist, dir, basis } => {
            let p = eval(basis, t)?;
            let h = 1e-6;
            let tangent = sub(eval(basis, t + h)?, eval(basis, t - h)?);
            let n = unit(cross(*dir, tangent))?;
            add(p, scl(n, *dist))
        }
    };
    finite(p).then_some(p)
}

/// A parameter at which the curve is defined and regular.
fn sample_param(c: &Curve) -> f64 {
    match c {
        Curve::Nurbs { curve, .. } => {
            let (a, b) = domain(curve);
            0.5 * (a + b)
        }
        Curve::Trimmed { range, basis } => match **basis {
            Curve::Line { .. } | Curve::Parabola { .. } => 0.5 * (range.0 + range.1),
            _ => 0.5 * (range.0 + range.1),
        },
        Curve::Circle { .. } | Curve::Ellipse { .. } | Curve::Hyperbola { .. } => 0.5,
        Curve::Parabola { .. } => 1.0,
        Curve::Line { .. } => 0.0,
        Curve::Offset { basis, .. } => sample_param(basis),
    }
}

/// A polyline of the curve over `f..l`.
fn polyline(c: &Curve, f: f64, l: f64, n: usize) -> Option<Seg> {
    let n = n.clamp(8, 1024);
    let pts: Option<Vec<P3>> = (0..=n)
        .map(|i| eval(c, f + (l - f) * i as f64 / n as f64))
        .collect();
    polyline_nurbs(&pts?).map(Seg::Nurbs)
}

// ---- trimming splines --------------------------------------------------------------

/// Insert `u` into a homogeneous spline once.
fn insert_knot(deg: usize, knots: &mut Vec<f64>, pw: &mut Vec<[f64; 4]>, u: f64) -> bool {
    let n = pw.len();
    if knots.len() != n + deg + 1 || n <= deg {
        return false;
    }
    // The span: the largest k in deg..n with knots[k] <= u.
    let mut k = deg;
    while k + 1 < n && knots[k + 1] <= u {
        k += 1;
    }
    let mut out: Vec<[f64; 4]> = Vec::with_capacity(n + 1);
    for i in 0..=n {
        if i + deg <= k {
            out.push(pw[i]);
        } else if i > k {
            out.push(pw[i - 1]);
        } else {
            let denom = knots[i + deg] - knots[i];
            let a = if denom > 0.0 {
                (u - knots[i]) / denom
            } else {
                0.0
            };
            let (p, q) = (pw[i], pw[i - 1]);
            out.push([
                a * p[0] + (1.0 - a) * q[0],
                a * p[1] + (1.0 - a) * q[1],
                a * p[2] + (1.0 - a) * q[2],
                a * p[3] + (1.0 - a) * q[3],
            ]);
        }
    }
    knots.insert(k + 1, u);
    *pw = out;
    true
}

fn multiplicity(knots: &[f64], u: f64) -> usize {
    knots.iter().filter(|k| **k == u).count()
}

/// The part of a spline over `f..l`, as a clamped spline.
pub(crate) fn trim_nurbs(c: &NurbsCurve<f64>, f: f64, l: f64) -> Option<NurbsCurve<f64>> {
    let deg = c.degree;
    let (d0, d1) = domain(c);
    let width = d1 - d0;
    if width.is_nan() || width <= 0.0 {
        return None;
    }
    let snap = |u: f64| -> f64 {
        let u = u.clamp(d0, d1);
        c.knots
            .values
            .iter()
            .copied()
            .find(|k| (k - u).abs() <= 1e-12 * width)
            .unwrap_or(u)
    };
    let (f, l) = (snap(f), snap(l));
    if (l - f).is_nan() || l - f <= 1e-12 * width {
        return None;
    }
    let mut knots = c.knots.values.clone();
    let mut pw: Vec<[f64; 4]> = c
        .control_points
        .iter()
        .zip(&c.weights)
        .map(|(p, w)| [p.c[0] * w, p.c[1] * w, p.c[2] * w, *w])
        .collect();
    for u in [f, l] {
        while multiplicity(&knots, u) < deg + 1 {
            if !insert_knot(deg, &mut knots, &mut pw, u) {
                return None;
            }
        }
    }
    let a = knots.iter().position(|k| *k == f)?;
    let b = knots.iter().position(|k| *k == l)?;
    if b <= a {
        return None;
    }
    let sub_knots: Vec<f64> = knots.get(a..=b + deg)?.to_vec();
    let sub: &[[f64; 4]] = pw.get(a..b)?;
    let pts: Vec<Vec3<f64>> = sub
        .iter()
        .map(|p| Vec3::new(p[0] / p[3], p[1] / p[3], p[2] / p[3]))
        .collect();
    let weights: Vec<f64> = sub.iter().map(|p| p[3]).collect();
    NurbsCurve::new(deg, pts, weights, KnotVector::new(sub_knots).ok()?).ok()
}

// ---- curves of edges ---------------------------------------------------------------

/// The curve from parameter `f` to `l`, as a segment, in the curve's own
/// coordinates.
pub fn segment(c: &Curve, f: f64, l: f64) -> R<Seg> {
    let bad = || "a curve could not be turned into a segment".to_string();
    match c {
        Curve::Line { o, d } => Ok(Seg::Line {
            a: add(*o, scl(*d, f)),
            b: add(*o, scl(*d, l)),
        }),
        Curve::Circle { c, z, x, r } => {
            let (_, x, y) = frame(*z, *x)?;
            Ok(Seg::Arc {
                c: *c,
                ex: scl(x, *r),
                ey: scl(y, *r),
                t0: f,
                t1: l,
            })
        }
        Curve::Ellipse { c, z, x, a, b } => {
            let (_, x, y) = frame(*z, *x)?;
            Ok(Seg::Arc {
                c: *c,
                ex: scl(x, *a),
                ey: scl(y, *b),
                t0: f,
                t1: l,
            })
        }
        Curve::Parabola { v, z, x, f: focal } => {
            if focal.is_nan() || focal.abs() <= 0.0 {
                return Err("a parabola has no focal distance".into());
            }
            let (_, x, y) = frame(*z, *x)?;
            let w = l - f;
            // P(f + w s) = v + (f + w s)^2 / 4F x + (f + w s) y, in s.
            let k = 1.0 / (4.0 * focal);
            let coef = |axis: usize| {
                [
                    v[axis] + f * f * k * x[axis] + f * y[axis],
                    2.0 * f * w * k * x[axis] + w * y[axis],
                    w * w * k * x[axis],
                ]
            };
            let cx: Vec<Vec<f64>> = (0..3).map(|a| power_to_bezier(&coef(a))).collect();
            let pts: Vec<P3> = (0..3).map(|i| [cx[0][i], cx[1][i], cx[2][i]]).collect();
            bezier_nurbs(&pts).map(Seg::Nurbs).ok_or_else(bad)
        }
        Curve::Hyperbola { .. } => polyline(c, f, l, 64).ok_or_else(bad),
        Curve::Nurbs { curve, periodic } => {
            let (d0, d1) = domain(curve);
            let (mut f, mut l) = (f, l);
            if *periodic && d1 > d0 {
                let period = d1 - d0;
                let shift = ((f - d0) / period).floor() * period;
                f -= shift;
                l -= shift;
                if l > d1 + 1e-9 * period {
                    let n = (curve.control_points.len() * 8).clamp(32, 1024);
                    return polyline(c, f, l, n).ok_or_else(bad);
                }
            }
            match trim_nurbs(curve, f, l) {
                Some(t) => Ok(Seg::Nurbs(t)),
                None => {
                    let n = (curve.control_points.len() * 8).clamp(32, 1024);
                    polyline(c, f, l, n).ok_or_else(bad)
                }
            }
        }
        Curve::Trimmed { basis, .. } => segment(basis, f, l),
        Curve::Offset { .. } => polyline(c, f, l, 128).ok_or_else(bad),
    }
}

/// The curve `c` placed by `m`, from `f` to `l`.
pub fn placed_segment(c: &Curve, f: f64, l: f64, m: &Xf) -> R<Seg> {
    let seg = segment(c, f, l)?;
    // A mirror turns the arc about its axis the other way; a segment does not
    // care, `Seg::Arc` carries both axes.
    Ok(if m.is_identity() {
        seg
    } else {
        seg.transformed(m)
    })
}

// ---- surfaces ----------------------------------------------------------------------

/// The B-rep surface for `s`, placed by `m`. `hint` are points the face's
/// boundary reaches, which bound an extrusion or revolution that has no
/// bound of its own.
pub fn surface(s: &Surf, m: &Xf, hint: &[P3]) -> R<Made> {
    let placed = put_surf(s, m);
    convert(&placed, hint, 0)
}

fn convert(s: &Surf, hint: &[P3], depth: usize) -> R<Made> {
    if depth > 70 {
        return Err("surfaces nest too deep".into());
    }
    match s {
        Surf::Plane { o, z, left, .. } => Ok(Made {
            surface: Surface::Plane {
                origin: vec3(*o),
                normal: vec3(unit_of(*z, "a plane")?),
            },
            flip: *left,
        }),
        Surf::Cylinder { o, z, r, left, .. } => {
            if r.is_nan() || *r <= 0.0 {
                return Err("a cylinder has no radius".into());
            }
            Ok(Made {
                surface: Surface::Cylinder {
                    origin: vec3(*o),
                    axis: vec3(unit_of(*z, "a cylinder")?),
                    radius: *r,
                },
                flip: *left,
            })
        }
        Surf::Cone {
            o,
            z,
            r,
            angle,
            left,
            ..
        } => {
            let z = unit_of(*z, "a cone")?;
            let (sa, ta) = (angle.sin(), angle.tan());
            if !(sa.abs() > 1e-9 && ta.is_finite() && ta.abs() > 1e-9 && ta.abs() < 1e9) {
                return Err("a cone has a half angle that is not usable".into());
            }
            // The radius is r at the origin and changes by sin(angle) per unit
            // of slant: the apex is where it is zero.
            let apex = sub(*o, scl(z, r / ta));
            // It opens along the axis for a positive angle and against it for a
            // negative one; the own normal agrees with the B-rep cone's either
            // way.
            let axis = if *angle > 0.0 { z } else { scl(z, -1.0) };
            Ok(Made {
                surface: Surface::Cone {
                    apex: vec3(apex),
                    axis: vec3(axis),
                    half_angle: angle.abs(),
                },
                flip: *left,
            })
        }
        Surf::Sphere { c, r, left, .. } => {
            if r.is_nan() || *r <= 0.0 {
                return Err("a sphere has no radius".into());
            }
            Ok(Made {
                surface: Surface::Sphere {
                    centre: vec3(*c),
                    radius: *r,
                },
                flip: *left,
            })
        }
        Surf::Torus {
            c,
            z,
            big,
            small,
            left,
            ..
        } => {
            if !(*big > 0.0 && *small > 0.0) {
                return Err("a torus has no radius".into());
            }
            Ok(Made {
                surface: Surface::Torus {
                    centre: vec3(*c),
                    axis: vec3(unit_of(*z, "a torus")?),
                    major_radius: *big,
                    minor_radius: *small,
                },
                flip: *left,
            })
        }
        Surf::Nurbs { surface } => Ok(Made {
            surface: Surface::Nurbs(surface.clone()),
            flip: false,
        }),
        Surf::Trimmed { basis } => convert(basis, hint, depth + 1),
        Surf::Offset { dist, basis } => {
            let moved = offset(basis, *dist, 0).ok_or("an offset of this surface is not read")?;
            convert(&moved, hint, depth + 1)
        }
        Surf::Extrusion { dir, basis } => extrusion(*dir, basis, hint),
        Surf::Revolution { o, axis, basis } => revolution(*o, *axis, basis, hint),
    }
}

/// An analytic surface moved `d` along its own normal.
fn offset(s: &Surf, d: f64, depth: usize) -> Option<Surf> {
    if depth > 70 {
        return None;
    }
    Some(match s {
        Surf::Plane { o, z, x, left } => {
            let z1 = unit(*z)?;
            let own = if *left { scl(z1, -1.0) } else { z1 };
            Surf::Plane {
                o: add(*o, scl(own, d)),
                z: *z,
                x: *x,
                left: *left,
            }
        }
        Surf::Cylinder { o, z, x, r, left } => {
            let r = r + if *left { -d } else { d };
            (r > 0.0).then_some(Surf::Cylinder {
                o: *o,
                z: *z,
                x: *x,
                r,
                left: *left,
            })?
        }
        Surf::Sphere { c, z, x, r, left } => {
            let r = r + if *left { -d } else { d };
            (r > 0.0).then_some(Surf::Sphere {
                c: *c,
                z: *z,
                x: *x,
                r,
                left: *left,
            })?
        }
        Surf::Torus {
            c,
            z,
            x,
            big,
            small,
            left,
        } => {
            let small = small + if *left { -d } else { d };
            (small > 0.0).then_some(Surf::Torus {
                c: *c,
                z: *z,
                x: *x,
                big: *big,
                small,
                left: *left,
            })?
        }
        Surf::Cone {
            o,
            z,
            x,
            r,
            angle,
            left,
        } => {
            let z1 = unit(*z)?;
            let (sa, ta) = (angle.sin(), angle.tan());
            if !(sa.abs() > 1e-9 && ta.abs() > 1e-9 && ta.is_finite()) {
                return None;
            }
            let d = if *left { -d } else { d };
            let apex = sub(*o, scl(z1, r / ta));
            let apex = sub(apex, scl(z1, d / sa));
            Surf::Cone {
                o: apex,
                z: *z,
                x: *x,
                r: 0.0,
                angle: *angle,
                left: *left,
            }
        }
        Surf::Trimmed { basis } => offset(basis, d, depth + 1)?,
        Surf::Offset { dist, basis } => offset(basis, d + dist, depth + 1)?,
        _ => return None,
    })
}

fn strip(c: &Curve) -> &Curve {
    match c {
        Curve::Trimmed { basis, .. } => strip(basis),
        other => other,
    }
}

/// The canonical normal of a surface at a point, as the tessellator takes it.
fn canonical(surface: &Surface<f64>, p: P3) -> Option<P3> {
    crate::iges::orient::canonical_normal(surface, p)
}

/// Whether the file's own normal, from `own`, opposes the surface's at the
/// point `at`.
fn opposes(surface: &Surface<f64>, at: P3, own: P3) -> Option<bool> {
    let n = canonical(surface, at)?;
    let d = dot(n, unit(own)?);
    (d.abs() > 1e-6).then_some(d < 0.0)
}

fn extrusion(dir: P3, basis: &Curve, hint: &[P3]) -> R<Made> {
    let dir_u = unit_of(dir, "an extrusion")?;
    let t0 = sample_param(basis);
    let at = |t: f64, v: f64| eval(basis, t).map(|p| add(p, scl(dir, v)));
    let own_at = |t: f64| -> Option<(P3, P3)> {
        let h = 1e-6 * (1.0 + t.abs());
        let tan = sub(at(t + h, 0.0)?, at(t - h, 0.0)?);
        Some((at(t, 0.0)?, cross(tan, dir)))
    };
    match strip(basis) {
        Curve::Line { o, d } => {
            let n = unit_of(cross(*d, dir), "a line along its extrusion")?;
            let surface = Surface::Plane {
                origin: vec3(*o),
                normal: vec3(n),
            };
            let (p, own) = own_at(t0).ok_or("an extrusion could not be evaluated")?;
            let flip = opposes(&surface, p, own).unwrap_or(false);
            return Ok(Made { surface, flip });
        }
        Curve::Circle { c, z, r, .. } => {
            let z = unit_of(*z, "a circle")?;
            if cross(z, dir_u).iter().all(|v| v.abs() < 1e-9) && *r > 0.0 {
                let surface = Surface::Cylinder {
                    origin: vec3(*c),
                    axis: vec3(z),
                    radius: *r,
                };
                let (p, own) = own_at(t0).ok_or("an extrusion could not be evaluated")?;
                let flip = opposes(&surface, p, own).unwrap_or(false);
                return Ok(Made { surface, flip });
            }
        }
        _ => {}
    }
    // A spline, an ellipse or a slanted circle: the exact spline surface.
    let seg = full_segment(basis).ok_or("an extruded curve with no extent is not read")?;
    let curve = seg
        .nurbs()
        .ok_or("an extruded curve could not be a spline")?;
    // The extent along the direction: what the face's boundary reaches, less
    // what the curve itself spans along it.
    let along = |p: P3| dot(p, dir_u);
    let (cmin, cmax) = curve
        .control_points
        .iter()
        .map(|p| along(p3(*p)))
        .fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(v), b.max(v)));
    let (hmin, hmax) = hint
        .iter()
        .map(|p| along(*p))
        .fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(v), b.max(v)));
    let (v0, v1) = if hint.is_empty() {
        (0.0, 1.0)
    } else {
        let pad = 0.01 * (hmax - hmin).max(1e-9);
        (
            (hmin - cmax - pad) / len(dir),
            (hmax - cmin + pad) / len(dir),
        )
    };
    let n = curve.control_points.len();
    let mut pts = Vec::with_capacity(2 * n);
    let mut weights = Vec::with_capacity(2 * n);
    for (p, w) in curve.control_points.iter().zip(&curve.weights) {
        for v in [v0, v1] {
            pts.push(vec3(add(p3(*p), scl(dir, v))));
            weights.push(*w);
        }
    }
    let surface = NurbsSurface {
        degree_u: curve.degree,
        degree_v: 1,
        control_points: pts,
        weights,
        count_u: n,
        count_v: 2,
        knots_u: curve.knots.clone(),
        knots_v: KnotVector::new(vec![0.0, 0.0, 1.0, 1.0]).map_err(|e| e.to_string())?,
    };
    surface.validate().map_err(|e| e.to_string())?;
    Ok(Made {
        surface: Surface::Nurbs(surface),
        flip: false,
    })
}

/// A whole bounded curve: a trimmed curve over its range, a circle or an
/// ellipse over a turn, a spline over its domain.
fn full_segment(c: &Curve) -> Option<Seg> {
    match c {
        Curve::Trimmed { range, basis } => segment(basis, range.0, range.1).ok(),
        Curve::Circle { .. } | Curve::Ellipse { .. } => segment(c, 0.0, TAU).ok(),
        Curve::Nurbs { curve, .. } => Some(Seg::Nurbs(curve.clone())),
        _ => None,
    }
}

fn revolution(o: P3, axis: P3, basis: &Curve, hint: &[P3]) -> R<Made> {
    let a = unit_of(axis, "a revolution")?;
    let eval_s = |u: f64, v: f64| -> Option<P3> {
        let p = eval(basis, v)?;
        let r = sub(p, o);
        let (c, s) = (u.cos(), u.sin());
        // Rodrigues' rotation about `a`.
        let rot = add(
            add(scl(r, c), scl(cross(a, r), s)),
            scl(a, dot(a, r) * (1.0 - c)),
        );
        Some(add(o, rot))
    };
    // The own normal at a regular point, by differences.
    let own_normal = |surface: &Surface<f64>| -> Option<bool> {
        let t0 = sample_param(basis);
        for dv in [0.0, 0.37, -0.37, 1.0, -1.0, 2.5] {
            let v = t0 + dv;
            let (hu, hv) = (1e-5, 1e-5 * (1.0 + v.abs()));
            let (Some(su1), Some(su0), Some(sv1), Some(sv0), Some(p)) = (
                eval_s(hu, v),
                eval_s(-hu, v),
                eval_s(0.0, v + hv),
                eval_s(0.0, v - hv),
                eval_s(0.0, v),
            ) else {
                continue;
            };
            let own = cross(sub(su1, su0), sub(sv1, sv0));
            if let Some(f) = opposes(surface, p, own) {
                return Some(f);
            }
        }
        None
    };
    let from_axis = |p: P3| {
        let r = sub(p, o);
        let h = dot(r, a);
        (h, len(sub(r, scl(a, h))))
    };
    match strip(basis) {
        Curve::Line { o: p, d } => {
            let d = unit_of(*d, "a line")?;
            let (_, rad) = from_axis(*p);
            let along = dot(d, a);
            let surface = if cross(d, a).iter().all(|v| v.abs() < 1e-9) {
                if rad <= 1e-12 {
                    return Err("a line on the axis revolves to nothing".into());
                }
                Some(Surface::Cylinder {
                    origin: vec3(o),
                    axis: vec3(a),
                    radius: rad,
                })
            } else if along.abs() < 1e-9 {
                let (h, _) = from_axis(*p);
                Some(Surface::Plane {
                    origin: vec3(add(o, scl(a, h))),
                    normal: vec3(a),
                })
            } else {
                // Coplanar with the axis: the line meets it, and it is a cone.
                let r0 = sub(*p, o);
                let coplanar = dot(r0, cross(d, a));
                if coplanar.abs() < 1e-7 * (1.0 + len(r0)) {
                    let denom = 1.0 - along * along;
                    let t = -(dot(r0, d) - dot(r0, a) * along) / denom;
                    let apex = add(*p, scl(d, t));
                    let side: f64 = hint.iter().map(|q| dot(sub(*q, apex), a)).sum();
                    let ax = if side < 0.0 { scl(a, -1.0) } else { a };
                    Some(Surface::Cone {
                        apex: vec3(apex),
                        axis: vec3(ax),
                        half_angle: along.abs().acos(),
                    })
                } else {
                    None
                }
            };
            if let Some(surface) = surface {
                let flip = own_normal(&surface).unwrap_or(false);
                return Ok(Made { surface, flip });
            }
            Err("a revolved skew line is not read".into())
        }
        Curve::Circle { c, z, r, .. } => {
            let z = unit_of(*z, "a circle")?;
            let (h, rad) = from_axis(*c);
            let in_plane = dot(z, a).abs() < 1e-9;
            let surface = if in_plane && rad < 1e-9 * (1.0 + *r) && *r > 0.0 {
                Some(Surface::Sphere {
                    centre: vec3(*c),
                    radius: *r,
                })
            } else if in_plane && rad > 1e-12 && *r > 0.0 {
                Some(Surface::Torus {
                    centre: vec3(add(o, scl(a, h))),
                    axis: vec3(a),
                    major_radius: rad,
                    minor_radius: *r,
                })
            } else {
                None
            };
            if let Some(surface) = surface {
                let flip = own_normal(&surface).unwrap_or(false);
                return Ok(Made { surface, flip });
            }
            revolved_spline(o, a, basis)
        }
        _ => revolved_spline(o, a, basis),
    }
}

/// A bounded curve revolved a full turn, as a rational spline surface: the
/// angle runs along `u` and the curve along `v`, as the file's does.
fn revolved_spline(o: P3, a: P3, basis: &Curve) -> R<Made> {
    let seg = full_segment(basis).ok_or("a revolved curve with no extent is not read")?;
    let curve = seg
        .nurbs()
        .ok_or("a revolved curve could not be a spline")?;
    let nv = curve.control_points.len();
    let root = std::f64::consts::FRAC_1_SQRT_2;
    // Nine points of the square round a circle, and their weights.
    let corner: [(f64, f64, f64); 9] = [
        (1.0, 0.0, 1.0),
        (1.0, 1.0, root),
        (0.0, 1.0, 1.0),
        (-1.0, 1.0, root),
        (-1.0, 0.0, 1.0),
        (-1.0, -1.0, root),
        (0.0, -1.0, 1.0),
        (1.0, -1.0, root),
        (1.0, 0.0, 1.0),
    ];
    let mut pts = Vec::with_capacity(9 * nv);
    let mut weights = Vec::with_capacity(9 * nv);
    for (p, w) in curve.control_points.iter().zip(&curve.weights) {
        let r = sub(p3(*p), o);
        let h = dot(r, a);
        let radial = sub(r, scl(a, h));
        let foot = add(o, scl(a, h));
        let rho = len(radial);
        let (e1, e2) = match unit(radial) {
            Some(e1) => (e1, cross(a, e1)),
            None => (perp(a), cross(a, perp(a))),
        };
        for (x, y, cw) in corner {
            pts.push(vec3(add(foot, scl(add(scl(e1, x), scl(e2, y)), rho))));
            weights.push(w * cw);
        }
    }
    let knots_u = vec![0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0, 4.0, 4.0, 4.0];
    let surface = NurbsSurface {
        degree_u: 2,
        degree_v: curve.degree,
        control_points: pts,
        weights,
        count_u: 9,
        count_v: nv,
        knots_u: KnotVector::new(knots_u).map_err(|e| e.to_string())?,
        knots_v: curve.knots.clone(),
    };
    surface.validate().map_err(|e| e.to_string())?;
    Ok(Made {
        surface: Surface::Nurbs(surface),
        flip: false,
    })
}

/// A quarter of a turn, which several tests and tolerances measure in.
pub const QUARTER: f64 = FRAC_PI_2;

/// A full circle as a NURBS, for tests and fallbacks.
pub fn circle_nurbs(c: P3, ex: P3, ey: P3) -> Option<NurbsCurve<f64>> {
    arc_nurbs(c, ex, ey, 0.0, TAU)
}
