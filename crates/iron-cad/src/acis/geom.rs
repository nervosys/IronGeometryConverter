//! Surface and curve carriers: what a face lies on and what an edge follows.
//!
//! Follows cadmpeg-asm 0.6.12 `brep/geometry.rs` (`decode_surface`,
//! `decode_curve`: the plane, cone, sphere and torus, the straight, ellipse
//! and degenerate curves, the sine and cosine of the cone, which way a normal
//! points, and the line and conic parameters) and `nurbs/support_chart.rs`
//! (`cone_is_circular_cylinder`, `cone_axis_reversed`).
//!
//! Changes from cadmpeg:
//!
//! - Carriers land on `iron_geom::Brep`'s own surfaces: a cone of zero
//!   half-angle is a [`Surface::Cylinder`], a cone is placed by its apex, and
//!   a sphere or torus keeps the magnitude of a negative radius with the
//!   reversal folded into the face (`flip`), as cadmpeg folds it into the
//!   face sense.
//! - A body's transform is applied when the carrier is read, so the B-rep is
//!   in world coordinates. cadmpeg keeps the transform on the body and takes
//!   only a unit-scale one.
//! - An elliptical cone or cylinder (a minor-to-major ratio other than 1) is
//!   read as the exact rational patch that carries it: [`elliptic_patch`].
//! - A conic is kept as the pair of vectors `ex`, `ey` (so the angle `t` of
//!   the file is the angle of the segment) rather than a frame and radii.

use super::lex::Record;
use super::shape::Vals;
use super::spline::{self, Cache};
use crate::common::seg::arc_nurbs;
use crate::common::xf::*;
use iron_core::Vec3;
use iron_geom::brep::Surface;
use iron_geom::nurbs::{KnotVector, NurbsCurve, NurbsSurface};

/// A surface, and whether the file's normal opposes the one `iron_geom` takes
/// for it (so the face must be reversed to say the same thing).
pub struct SurfaceCarrier {
    pub surface: Surface<f64>,
    pub flip: bool,
}

/// What an elliptic cone or cylinder needs to be a patch: the axis range the
/// face's boundary spans. It is made once the face's edges are known.
pub struct EllipticCone {
    /// Apex-side reference: a point on the axis.
    pub origin: P3,
    pub axis: P3,
    /// The major and minor axis vectors at `origin` (before any slope).
    pub major: P3,
    pub minor: P3,
    /// Radius change per unit of axis distance.
    pub slope: f64,
    pub flip: bool,
}

pub enum SurfaceKind {
    Ready(SurfaceCarrier),
    Elliptic(EllipticCone),
}

/// Whether `x` is a number above `floor`.
fn above(x: f64, floor: f64) -> bool {
    x > floor
}

fn unit_or(v: P3) -> Option<P3> {
    unit(v)
}

/// The carrier of a surface record under `xf`.
pub fn surface(
    rec: &Record,
    index: i64,
    vals: &Vals,
    xf: &Xf,
    cache: &mut Cache,
    records: &[Record],
) -> Result<SurfaceKind, String> {
    let s = xf.scale();
    let ok = |surface: Surface<f64>, flip: bool| {
        Ok(SurfaceKind::Ready(SurfaceCarrier { surface, flip }))
    };
    let bad = || format!("a `{}` record is malformed", rec.name);
    match rec.head() {
        "plane" => {
            let o = vals.pos(3).ok_or_else(bad)?;
            let n = unit_or(xf.vector(vals.pos(4).ok_or_else(bad)?)).ok_or_else(bad)?;
            ok(
                Surface::Plane {
                    origin: vec3(xf.point(o)),
                    normal: vec3(n),
                },
                false,
            )
        }
        "sphere" => {
            let c = vals.pos(3).ok_or_else(bad)?;
            let r = vals.real(4).ok_or_else(bad)?;
            if r == 0.0 {
                return Err(bad());
            }
            ok(
                Surface::Sphere {
                    centre: vec3(xf.point(c)),
                    radius: r.abs() * s,
                },
                r < 0.0,
            )
        }
        "torus" => {
            let c = vals.pos(3).ok_or_else(bad)?;
            let axis = unit_or(xf.vector(vals.pos(4).ok_or_else(bad)?)).ok_or_else(bad)?;
            let major = vals.real(5).ok_or_else(bad)?;
            let minor = vals.real(6).ok_or_else(bad)?;
            if major == 0.0 || minor == 0.0 {
                return Err(bad());
            }
            ok(
                Surface::Torus {
                    centre: vec3(xf.point(c)),
                    axis: vec3(axis),
                    major_radius: major.abs() * s,
                    minor_radius: minor.abs() * s,
                },
                minor < 0.0,
            )
        }
        "cone" => {
            let c = vals.pos(3).ok_or_else(bad)?;
            let axis_l = unit_or(vals.pos(4).ok_or_else(bad)?).ok_or_else(bad)?;
            let major_l = vals.pos(5).ok_or_else(bad)?;
            let ratio = vals.real(6).ok_or_else(bad)?;
            let sine = vals.real(9).ok_or_else(bad)?;
            let cosine = vals.real(10).ok_or_else(bad)?;
            let radius = len(major_l);
            if !above(radius, f64::EPSILON) || !(ratio.is_finite() && ratio != 0.0) {
                return Err(bad());
            }
            let flip = cosine < 0.0;
            let circular = (ratio.abs() - 1.0).abs() <= 1e-9;
            let cylinder = sine.abs() <= 1e-9;
            if circular && cylinder {
                return ok(
                    Surface::Cylinder {
                        origin: vec3(xf.point(c)),
                        axis: vec3(unit_or(xf.vector(axis_l)).ok_or_else(bad)?),
                        radius: radius * s,
                    },
                    flip,
                );
            }
            // Radius change per unit of axis distance: signed.
            let slope = if cosine == 0.0 {
                return Err(bad());
            } else {
                sine / cosine
            };
            if circular {
                let tan = slope.abs();
                // The cone opens along the direction its radius grows.
                let open = if slope < 0.0 {
                    scl(axis_l, -1.0)
                } else {
                    axis_l
                };
                let apex_l = sub(c, scl(open, radius / tan));
                return ok(
                    Surface::Cone {
                        apex: vec3(xf.point(apex_l)),
                        axis: vec3(unit_or(xf.vector(open)).ok_or_else(bad)?),
                        half_angle: sine.abs().atan2(cosine.abs()),
                    },
                    flip,
                );
            }
            // Elliptic: the minor axis is the axis crossed with the major, scaled.
            let minor_l = scl(cross(axis_l, major_l), ratio.abs());
            Ok(SurfaceKind::Elliptic(EllipticCone {
                origin: xf.point(c),
                axis: unit_or(xf.vector(axis_l)).ok_or_else(bad)?,
                major: xf.vector(major_l),
                minor: xf.vector(minor_l),
                slope,
                flip,
            }))
        }
        "spline" => {
            let scope = vals.sub(4).ok_or_else(bad)?;
            let prims = rec.prims.get(scope).ok_or_else(bad)?;
            let n = cache.surface(index, prims, records).ok_or_else(|| {
                format!(
                    "a spline surface ({}) has no B-spline this build can read",
                    spline::construction_name(prims).unwrap_or("unnamed")
                )
            })?;
            let mut n = n;
            for p in &mut n.control_points {
                *p = vec3(xf.point(p3(*p)));
            }
            let reversed = vals.boolean(3).unwrap_or(false);
            ok(Surface::Nurbs(n), reversed ^ xf.flips())
        }
        other => Err(format!("`{other}` is not a surface this reader knows")),
    }
}

/// The exact rational patch of an elliptic cone or cylinder over the axis
/// range `[t0, t1]` (distances along the axis from the cone's origin).
pub fn elliptic_patch(e: &EllipticCone, t0: f64, t1: f64) -> Option<NurbsSurface<f64>> {
    if !(t0.is_finite() && t1.is_finite()) || t1 <= t0 {
        return None;
    }
    // The ellipse at axis distance t has radii scaled by (1 + slope t / r0)
    // where r0 is the stored major radius: radius(t) = r0 + slope t.
    let r0 = len(e.major);
    if !above(r0, 0.0) {
        return None;
    }
    let factor = |t: f64| 1.0 + e.slope * t / r0;
    let at = |t: f64| -> Option<NurbsCurve<f64>> {
        let f = factor(t);
        let c = add(e.origin, scl(e.axis, t));
        arc_nurbs(
            c,
            scl(e.major, f),
            scl(e.minor, f),
            0.0,
            std::f64::consts::TAU,
        )
    };
    let (a, b) = (at(t0)?, at(t1)?);
    if a.control_points.len() != b.control_points.len() {
        return None;
    }
    let n = a.control_points.len();
    // u runs along the ruling (degree 1), v around the ellipse.
    let mut pts = Vec::with_capacity(2 * n);
    let mut w = Vec::with_capacity(2 * n);
    for curve in [&a, &b] {
        pts.extend(curve.control_points.iter().copied());
        w.extend(curve.weights.iter().copied());
    }
    let surface = NurbsSurface {
        degree_u: 1,
        degree_v: a.degree,
        control_points: pts,
        weights: w,
        count_u: 2,
        count_v: n,
        knots_u: KnotVector::new(vec![0.0, 0.0, 1.0, 1.0]).ok()?,
        knots_v: a.knots.clone(),
    };
    surface.validate().ok()?;
    Some(surface)
}

/// A curve carrier under the body's transform.
pub enum CurveCarrier {
    Line,
    /// `c + ex cos t + ey sin t`.
    Ellipse {
        c: P3,
        ex: P3,
        ey: P3,
    },
    Spline(NurbsCurve<f64>),
    Degenerate,
}

pub fn curve(
    rec: &Record,
    index: i64,
    vals: &Vals,
    xf: &Xf,
    cache: &mut Cache,
    records: &[Record],
) -> Result<CurveCarrier, String> {
    let bad = || format!("a `{}` record is malformed", rec.name);
    match rec.head() {
        "straight" => {
            vals.pos(3).ok_or_else(bad)?;
            Ok(CurveCarrier::Line)
        }
        "degenerate_curve" => Ok(CurveCarrier::Degenerate),
        "ellipse" => {
            let c = vals.pos(3).ok_or_else(bad)?;
            let n = unit_or(vals.pos(4).ok_or_else(bad)?).ok_or_else(bad)?;
            let major = vals.pos(5).ok_or_else(bad)?;
            let ratio = vals.real(6).ok_or_else(bad)?.abs();
            if !above(len(major), f64::EPSILON) || !above(ratio, 0.0) {
                return Err(bad());
            }
            let minor = scl(cross(n, major), ratio);
            Ok(CurveCarrier::Ellipse {
                c: xf.point(c),
                ex: xf.vector(major),
                ey: xf.vector(minor),
            })
        }
        "intcurve" => {
            let scope = vals.sub(4).ok_or_else(bad)?;
            let prims = rec.prims.get(scope).ok_or_else(bad)?;
            let mut c = cache.curve(index, prims, records).ok_or_else(|| {
                format!(
                    "an intersection curve ({}) has no B-spline this build can read",
                    spline::construction_name(prims).unwrap_or("unnamed")
                )
            })?;
            for p in &mut c.control_points {
                *p = vec3(xf.point(p3(*p)));
            }
            Ok(CurveCarrier::Spline(c))
        }
        other => Err(format!("`{other}` is not a curve this reader knows")),
    }
}

/// The point of a conic at angle `t`.
pub fn conic_at(c: P3, ex: P3, ey: P3, t: f64) -> P3 {
    add(c, add(scl(ex, t.cos()), scl(ey, t.sin())))
}

/// The angle of `p` on the conic: exact for a point on it.
pub fn conic_angle(c: P3, ex: P3, ey: P3, p: P3) -> f64 {
    let d = sub(p, c);
    let (lx, ly) = (dot(ex, ex), dot(ey, ey));
    let x = if lx > 0.0 { dot(d, ex) / lx } else { 0.0 };
    let y = if ly > 0.0 { dot(d, ey) / ly } else { 0.0 };
    y.atan2(x)
}

/// Make `Vec3` points into plain arrays.
pub fn points(c: &NurbsCurve<f64>) -> Vec<P3> {
    c.control_points
        .iter()
        .map(|p: &Vec3<f64>| p3(*p))
        .collect()
}
