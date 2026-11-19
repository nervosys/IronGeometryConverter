//! Surfaces and curves of the iron B-rep for the native records.
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `brep/frames.rs`, which maps the native
//! surfaces (spec 8.4 to 8.9) and edge curves (8.15) to cadmpeg's carriers
//! with an affine map `M` between parameter domains. The code was modified:
//!
//! - the targets are `iron_geom::brep::{Surface, Curve}` in millimetres, whose
//!   parameterisation is the tessellator's own, so no parameter map is made
//!   and no pcurve is transferred (the pcurves still decide the topology, in
//!   [`super::topology`]);
//! - the frame conditions (perpendicular, equal length) are cadmpeg's,
//!   with the same tolerance;
//! - a cone is its apex, opening axis and half-angle, as the ACIS reader
//!   writes one, from cadmpeg's base radius and slope;
//! - an edge curve is a `common::seg::Seg` run from the low to the high
//!   parameter, so its start and end are the edge's vertices.

use super::eval::{cross, dot, norm, scale, sub};
use super::model::{BsplineCurve, BsplineSurface, CurveGeometry, SurfaceGeometry, Torus, Vec3};
use crate::common::seg::{Seg, polyline_nurbs};
use crate::common::xf::vec3;
use iron_geom::brep::{Curve, Surface};
use iron_geom::nurbs::{KnotVector, NurbsCurve, NurbsSurface};

/// Millimetres per metre (spec 8.21).
pub(crate) const MILLIMETRES_PER_METRE: f64 = 1000.0;
/// Relative tolerance for the perpendicular and equal-length conditions of
/// an analytic frame.
const EPS_FRAME_RELATIVE: f64 = 1.0e-5;
/// A cone whose radius changes by less than this per unit of axis is a
/// cylinder.
const CYLINDER_SLOPE: f64 = 1.0e-9;

/// Why a native record has no iron carrier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Refusal {
    /// The record type has no iron form here.
    Untyped,
    /// The vectors violate the frame conditions of the record type.
    Frame(&'static str),
    /// The iron constructor refused the values.
    Admission(&'static str),
}

fn mm(value: Vec3) -> Vec3 {
    scale(value, MILLIMETRES_PER_METRE)
}

fn unit(value: Vec3) -> Result<Vec3, Refusal> {
    let length = norm(value);
    if length > 0.0 && length.is_finite() {
        Ok(scale(value, length.recip()))
    } else {
        Err(Refusal::Frame("a frame vector has zero length"))
    }
}

/// Whether `a` and `b` are perpendicular within the frame tolerance.
fn perpendicular(a: Vec3, b: Vec3) -> bool {
    dot(a, b).abs() <= EPS_FRAME_RELATIVE * norm(a) * norm(b)
}

/// Whether `a` and `b` have equal lengths within the frame tolerance.
fn equal_length(a: Vec3, b: Vec3) -> bool {
    (norm(a) - norm(b)).abs() <= EPS_FRAME_RELATIVE * norm(a).max(norm(b))
}

/// Whether `a` equals `b` within the frame tolerance relative to `size`.
fn coincident(a: Vec3, b: Vec3, size: f64) -> bool {
    norm(sub(a, b)) <= EPS_FRAME_RELATIVE * size
}

fn require(condition: bool, refusal: &'static str) -> Result<(), Refusal> {
    if condition {
        Ok(())
    } else {
        Err(Refusal::Frame(refusal))
    }
}

fn sign(value: f64) -> f64 {
    if value < 0.0 { -1.0 } else { 1.0 }
}

fn finite_all(values: &[Vec3]) -> Result<(), Refusal> {
    if values.iter().all(|v| v.iter().all(|c| c.is_finite())) {
        Ok(())
    } else {
        Err(Refusal::Frame("a frame vector is not finite"))
    }
}

/// The surface of an analytic record (8.4 to 8.8), in millimetres.
pub(crate) fn analytic(surface: &SurfaceGeometry) -> Result<Surface<f64>, Refusal> {
    match surface {
        SurfaceGeometry::Plane {
            origin,
            u_axis,
            v_axis,
            normal,
        } => {
            finite_all(&[*origin, *u_axis, *v_axis, *normal])?;
            require(
                perpendicular(*u_axis, *normal) && perpendicular(*v_axis, *normal),
                "plane U or V is not perpendicular to N",
            )?;
            Ok(Surface::Plane {
                origin: vec3(mm(*origin)),
                normal: vec3(unit(*normal)?),
            })
        }
        SurfaceGeometry::Cylinder { origin, x, y, axis } => {
            finite_all(&[*origin, *x, *y, *axis])?;
            require(
                perpendicular(*x, *y) && perpendicular(*x, *axis) && perpendicular(*y, *axis),
                "cylinder vectors are not perpendicular",
            )?;
            require(equal_length(*x, *y), "cylinder X and Y differ in length")?;
            radius(norm(*x))?;
            Ok(Surface::Cylinder {
                origin: vec3(mm(*origin)),
                axis: vec3(unit(*axis)?),
                radius: norm(*x) * MILLIMETRES_PER_METRE,
            })
        }
        SurfaceGeometry::Cone {
            origin,
            x,
            y,
            axis,
            a,
            b,
        } => cone(*origin, *x, *y, *axis, [*a, *b]),
        SurfaceGeometry::Sphere { center, x, y, z } => {
            finite_all(&[*center, *x, *y, *z])?;
            require(
                perpendicular(*x, *y) && perpendicular(*x, *z) && perpendicular(*y, *z),
                "sphere vectors are not perpendicular",
            )?;
            require(
                equal_length(*x, *y) && equal_length(*x, *z),
                "sphere vectors differ in length",
            )?;
            radius(norm(*x))?;
            Ok(Surface::Sphere {
                centre: vec3(mm(*center)),
                radius: norm(*x) * MILLIMETRES_PER_METRE,
            })
        }
        SurfaceGeometry::Torus(torus) => torus_surface(torus),
        SurfaceGeometry::Bspline(_) | SurfaceGeometry::Undefined { .. } => Err(Refusal::Untyped),
    }
}

fn radius(value: f64) -> Result<(), Refusal> {
    if value > 0.0 && value.is_finite() {
        Ok(())
    } else {
        Err(Refusal::Admission("a radius is not positive"))
    }
}

/// `O + v*A + (a + b*v)*(cos(u)*X + sin(u)*Y)`: the radius at the origin is
/// `|a*X|` and the radius changes by `sign(a)*b*|X| / |A|` per unit of axis.
/// A cone whose radius does not change is a cylinder.
fn cone(
    origin: Vec3,
    x: Vec3,
    y: Vec3,
    axis: Vec3,
    [a, b]: [f64; 2],
) -> Result<Surface<f64>, Refusal> {
    finite_all(&[origin, x, y, axis])?;
    if !(a.is_finite() && b.is_finite()) {
        return Err(Refusal::Frame("a cone scalar is not finite"));
    }
    require(
        perpendicular(x, y) && perpendicular(x, axis) && perpendicular(y, axis),
        "cone vectors are not perpendicular",
    )?;
    require(equal_length(x, y), "cone X and Y differ in length")?;
    let axis_length = norm(axis);
    let axis_unit = unit(axis)?;
    let slope = sign(a) * b * norm(x) / axis_length;
    let base = a.abs() * norm(x) * MILLIMETRES_PER_METRE;
    if slope.abs() <= CYLINDER_SLOPE {
        radius(base)?;
        return Ok(Surface::Cylinder {
            origin: vec3(mm(origin)),
            axis: vec3(axis_unit),
            radius: base,
        });
    }
    // The cone opens along the direction its radius grows.
    let open = if slope < 0.0 {
        scale(axis_unit, -1.0)
    } else {
        axis_unit
    };
    let apex = sub(mm(origin), scale(open, base / slope.abs()));
    finite_all(&[apex])?;
    Ok(Surface::Cone {
        apex: vec3(apex),
        axis: vec3(open),
        half_angle: slope.abs().atan(),
    })
}

/// The torus of 8.8 is an iron torus when its minor vectors are a tube
/// frame: `m_c = e*r*M_c`, `m_a = h*r*axis`, `m_s = -e*s*(axis x M_c)`.
fn torus_surface(torus: &Torus) -> Result<Surface<f64>, Refusal> {
    finite_all(&[
        torus.origin,
        torus.major_cos,
        torus.major_sin,
        torus.axis,
        torus.minor_cos,
        torus.minor_axial,
        torus.minor_sin,
    ])?;
    let major = norm(torus.major_cos);
    let minor = norm(torus.minor_cos);
    require(
        perpendicular(torus.major_cos, torus.major_sin)
            && perpendicular(torus.major_cos, torus.axis)
            && equal_length(torus.major_cos, torus.major_sin),
        "torus major vectors are not a circle frame",
    )?;
    let axis = unit(torus.axis)?;
    let reference = unit(sub(
        torus.major_cos,
        scale(axis, dot(torus.major_cos, axis)),
    ))?;
    let across = cross(axis, reference);
    let turn = sign(dot(torus.major_sin, across));
    let side = sign(dot(torus.minor_cos, reference));
    let lift = sign(dot(torus.minor_axial, axis));
    require(
        coincident(torus.minor_cos, scale(reference, side * minor), minor)
            && coincident(torus.minor_axial, scale(axis, lift * minor), minor)
            && coincident(torus.minor_sin, scale(across, -side * turn), 1.0),
        "torus minor vectors are not a tube frame",
    )?;
    radius(major)?;
    radius(minor)?;
    Ok(Surface::Torus {
        centre: vec3(mm(torus.origin)),
        axis: vec3(axis),
        major_radius: major * MILLIMETRES_PER_METRE,
        minor_radius: minor * MILLIMETRES_PER_METRE,
    })
}

/// A B-spline surface (8.9): its parameter domain is the native domain.
pub(crate) fn bspline_surface(surface: &BsplineSurface) -> Result<Surface<f64>, Refusal> {
    let mut points = Vec::with_capacity(surface.poles.len());
    let mut weights = Vec::with_capacity(surface.poles.len());
    for [wx, wy, wz, w] in &surface.poles {
        let w = *w;
        if !(w.is_finite() && w != 0.0) {
            return Err(Refusal::Admission("B-spline surface weights"));
        }
        if surface.rational {
            if w < 0.0 {
                return Err(Refusal::Admission("B-spline surface weights"));
            }
            points.push(vec3(mm([wx / w, wy / w, wz / w])));
            weights.push(w);
        } else {
            points.push(vec3(mm([wx / w, wy / w, wz / w])));
            weights.push(1.0);
        }
    }
    if points.iter().any(|p| !p.c.iter().all(|c| c.is_finite())) {
        return Err(Refusal::Admission("B-spline surface poles"));
    }
    let degree = |order: usize| {
        order
            .checked_sub(1)
            .filter(|degree| *degree > 0)
            .ok_or(Refusal::Admission("B-spline surface order"))
    };
    let nurbs = NurbsSurface {
        degree_u: degree(surface.u_order)?,
        degree_v: degree(surface.v_order)?,
        control_points: points,
        weights,
        count_u: surface.u_count,
        count_v: surface.v_count,
        knots_u: KnotVector::new(surface.u_knots.clone())
            .map_err(|_| Refusal::Admission("B-spline surface knots"))?,
        knots_v: KnotVector::new(surface.v_knots.clone())
            .map_err(|_| Refusal::Admission("B-spline surface knots"))?,
    };
    nurbs
        .validate()
        .map_err(|_| Refusal::Admission("B-spline surface structure"))?;
    Ok(Surface::Nurbs(nurbs))
}

/// An edge curve (8.15) as a segment run from its low parameter to its high
/// one, in millimetres. A collapsed curve (a point) has none.
pub(crate) fn edge_segment(curve: &CurveGeometry<3>) -> Result<Seg, Refusal> {
    match curve {
        CurveGeometry::Line { origin, direction } => {
            let end = [
                origin[0] + direction[0],
                origin[1] + direction[1],
                origin[2] + direction[2],
            ];
            finite_all(&[*origin, end])?;
            Ok(Seg::Line {
                a: mm(*origin),
                b: mm(end),
            })
        }
        CurveGeometry::Circle(conic) | CurveGeometry::Ellipse(conic) => {
            finite_all(&[conic.center, conic.x, conic.y])?;
            let circle = matches!(curve, CurveGeometry::Circle(_));
            if circle {
                require(
                    perpendicular(conic.x, conic.y) && equal_length(conic.x, conic.y),
                    "circle X and Y are not a circle frame",
                )?;
            } else {
                require(
                    perpendicular(conic.x, conic.y),
                    "ellipse X and Y are not perpendicular",
                )?;
            }
            let [t0, t1] = conic.range.unwrap_or([0.0, std::f64::consts::TAU]);
            if !(t0.is_finite() && t1.is_finite()) {
                return Err(Refusal::Admission("conic range"));
            }
            Ok(Seg::Arc {
                c: mm(conic.center),
                ex: mm(conic.x),
                ey: mm(conic.y),
                t0,
                t1,
            })
        }
        CurveGeometry::Bspline(spline) => nurbs_curve(spline).map(Seg::Nurbs),
        CurveGeometry::Polyline(points) => {
            let scaled: Vec<Vec3> = points.iter().map(|point| mm(*point)).collect();
            polyline_nurbs(&scaled)
                .map(Seg::Nurbs)
                .ok_or(Refusal::Admission("polyline points"))
        }
        CurveGeometry::Point(_) | CurveGeometry::Composite(_) | CurveGeometry::Undefined { .. } => {
            Err(Refusal::Untyped)
        }
    }
}

/// The curve of an edge.
pub(crate) fn edge_curve(curve: &CurveGeometry<3>) -> Result<Curve<f64>, Refusal> {
    edge_segment(curve).map(|segment| segment.to_curve())
}

fn nurbs_curve(spline: &BsplineCurve<3>) -> Result<NurbsCurve<f64>, Refusal> {
    let mut points = Vec::with_capacity(spline.weighted.len());
    let mut weights = Vec::with_capacity(spline.weighted.len());
    for (weighted, weight) in spline.weighted.iter().zip(&spline.weights) {
        let weight = *weight;
        if !(weight.is_finite() && weight != 0.0) || (spline.rational && weight < 0.0) {
            return Err(Refusal::Admission("B-spline curve weights"));
        }
        points.push(vec3(mm(scale(*weighted, weight.recip()))));
        weights.push(if spline.rational { weight } else { 1.0 });
    }
    if points.iter().any(|p| !p.c.iter().all(|c| c.is_finite())) {
        return Err(Refusal::Admission("B-spline curve poles"));
    }
    let degree = spline
        .order
        .checked_sub(1)
        .filter(|degree| *degree > 0)
        .ok_or(Refusal::Admission("B-spline curve order"))?;
    NurbsCurve::new(
        degree,
        points,
        weights,
        KnotVector::new(spline.knots.clone())
            .map_err(|_| Refusal::Admission("B-spline curve knots"))?,
    )
    .map_err(|_| Refusal::Admission("B-spline curve structure"))
}
