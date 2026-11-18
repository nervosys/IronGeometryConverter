//! Surfaces as the IGES reader holds them: an exact B-rep surface plus the
//! IGES parametrisation, so a trimming curve written in the surface's
//! `(u, v)` space can be carried into model space.
//!
//! Follows cadmpeg-codec-iges 0.6.12 `entities/surfaces.rs` (ruled 118,
//! revolution 120, tabulated cylinder 122, spline 114, NURBS 128) and
//! `entities/analytic_surfaces.rs` (190-198).
//!
//! Changes from cadmpeg:
//!
//! - Surfaces that are analytic stay analytic: a revolved line parallel to the
//!   axis is a cylinder, one that meets the axis a cone, a revolved arc about
//!   an axis through its centre a sphere, off the axis a torus; a tabulated
//!   cylinder over a circle is a cylinder. cadmpeg keeps these as generic
//!   surface types and its tessellator samples them.
//! - Everything else is converted to an exact NURBS once, at read time.
//! - The IGES parametrisation of a 120 is `(generatrix fraction, angle)`, of a
//!   118 `(curve fraction, ruling fraction)` and of a 122 the same; planes and
//!   the 19x analytic surfaces use the frame described on each variant.

use super::seg::*;
use super::xf::*;
use iron_geom::brep::Surface;
use iron_geom::nurbs::{KnotVector, NurbsSurface};
use std::f64::consts::{FRAC_PI_2, TAU};

/// An orthonormal frame `x, y, z` at `o`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    pub o: P3,
    pub x: P3,
    pub y: P3,
    pub z: P3,
}

impl Frame {
    /// A frame at `o` with `z` as its axis and `x_hint` (if usable) as x.
    pub fn from_axis(o: P3, axis: P3, x_hint: Option<P3>) -> Option<Frame> {
        let z = unit(axis)?;
        let x = x_hint
            .map(|h| sub(h, scl(z, dot(h, z))))
            .and_then(unit)
            .unwrap_or_else(|| perp(z));
        let y = cross(z, x);
        Some(Frame { o, x, y, z })
    }

    pub fn local(&self, p: P3) -> P3 {
        let d = sub(p, self.o);
        [dot(d, self.x), dot(d, self.y), dot(d, self.z)]
    }
}

/// How a surface evaluates for trimming curves in its parameter space.
#[derive(Debug, Clone, PartialEq)]
pub enum Param {
    Nurbs,
    /// `o + u x + v y`.
    Plane(Frame),
    /// `o + r (cos u x + sin u y) + v z`.
    Cylinder(Frame, f64),
    /// `o + (r + v tan a)(cos u x + sin u y) + v z`.
    Cone(Frame, f64, f64),
    /// Longitude `u`, latitude `v`.
    Sphere(Frame, f64),
    /// `u` about the axis, `v` about the tube.
    Torus(Frame, f64, f64),
    /// A curve revolved about an axis: curve fraction `u`, angle `v` in `[a0, a1]`.
    Revolution {
        axis_o: P3,
        axis_d: P3,
        profile: Chain,
        a0: f64,
        a1: f64,
    },
    /// Two curves joined by rulings: `(1 - v) c1(u) + v c2(u)`.
    Ruled {
        c1: Chain,
        c2: Chain,
    },
    /// A curve swept along `d`: `c(u) + v d`.
    Swept {
        c: Chain,
        d: P3,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub struct SurfDef {
    pub surface: Surface<f64>,
    pub param: Param,
    /// Whether the normal of the IGES parametrisation (`S_u x S_v`) opposes the
    /// B-rep surface's own. IGES gives a trimmed surface's loops with the
    /// face on their left seen along the parametrisation's normal, so a face
    /// takes that normal: it is `reversed` when this is set.
    pub flip: bool,
}

impl SurfDef {
    pub fn nurbs(s: NurbsSurface<f64>) -> SurfDef {
        SurfDef {
            surface: Surface::Nurbs(s),
            param: Param::Nurbs,
            flip: false,
        }
    }

    /// Whether the parametrisation's normal opposes the B-rep surface's own,
    /// measured numerically at the middle of the parameter rectangle. Only
    /// the surfaces whose parametrisation is not the B-rep surface's own
    /// (a revolved, ruled or swept surface that came out analytic) can differ.
    pub fn measure_flip(&self) -> bool {
        if !matches!(
            self.param,
            Param::Revolution { .. } | Param::Ruled { .. } | Param::Swept { .. }
        ) {
            return false;
        }
        let Some((u0, u1, v0, v1)) = self.domain() else {
            return false;
        };
        let (u, v) = ((u0 + u1) / 2.0, (v0 + v1) / 2.0);
        let (hu, hv) = ((u1 - u0) * 1e-3, (v1 - v0) * 1e-3);
        let (Some(p), Some(pu), Some(pv)) =
            (self.eval(u, v), self.eval(u + hu, v), self.eval(u, v + hv))
        else {
            return false;
        };
        let n = cross(sub(pu, p), sub(pv, p));
        let canonical = match &self.surface {
            Surface::Plane { normal, .. } => p3(*normal),
            Surface::Cylinder { origin, axis, .. } => {
                let (o, a) = (p3(*origin), p3(*axis));
                let d = sub(p, o);
                sub(d, scl(a, dot(d, a)))
            }
            Surface::Cone { apex, axis, .. } => {
                let (o, a) = (p3(*apex), p3(*axis));
                let d = sub(p, o);
                sub(d, scl(a, dot(d, a)))
            }
            Surface::Sphere { centre, .. } => sub(p, p3(*centre)),
            Surface::Torus {
                centre,
                axis,
                major_radius,
                ..
            } => {
                let (o, a) = (p3(*centre), p3(*axis));
                let d = sub(p, o);
                let radial = sub(d, scl(a, dot(d, a)));
                match unit(radial) {
                    Some(r) => sub(p, add(o, scl(r, *major_radius))),
                    None => return false,
                }
            }
            Surface::Nurbs(_) => return false,
        };
        dot(n, canonical) < 0.0
    }

    /// The parameter rectangle `(u0, u1, v0, v1)` of the surface, where it
    /// has one.
    pub fn domain(&self) -> Option<(f64, f64, f64, f64)> {
        match (&self.surface, &self.param) {
            (Surface::Nurbs(n), Param::Nurbs) => {
                let (u0, u1) = n.domain_u();
                let (v0, v1) = n.domain_v();
                Some((u0, u1, v0, v1))
            }
            (_, Param::Revolution { a0, a1, .. }) => Some((0.0, 1.0, *a0, *a1)),
            (_, Param::Ruled { .. } | Param::Swept { .. }) => Some((0.0, 1.0, 0.0, 1.0)),
            _ => None,
        }
    }

    /// The model-space point at `(u, v)`.
    pub fn eval(&self, u: f64, v: f64) -> Option<P3> {
        let p = match (&self.surface, &self.param) {
            (Surface::Nurbs(n), Param::Nurbs) => p3(n.evaluate(u, v)),
            (_, Param::Plane(f)) => add(f.o, add(scl(f.x, u), scl(f.y, v))),
            (_, Param::Cylinder(f, r)) => add(
                f.o,
                add(
                    scl(add(scl(f.x, u.cos()), scl(f.y, u.sin())), *r),
                    scl(f.z, v),
                ),
            ),
            (_, Param::Cone(f, r, a)) => add(
                f.o,
                add(
                    scl(add(scl(f.x, u.cos()), scl(f.y, u.sin())), r + v * a.tan()),
                    scl(f.z, v),
                ),
            ),
            (_, Param::Sphere(f, r)) => {
                let radial = add(scl(f.x, u.cos()), scl(f.y, u.sin()));
                add(f.o, scl(add(scl(radial, v.cos()), scl(f.z, v.sin())), *r))
            }
            (_, Param::Torus(f, big, small)) => {
                let radial = add(scl(f.x, u.cos()), scl(f.y, u.sin()));
                let ring = add(scl(radial, *big), f.o);
                add(
                    ring,
                    scl(add(scl(radial, v.cos()), scl(f.z, v.sin())), *small),
                )
            }
            (
                _,
                Param::Revolution {
                    axis_o,
                    axis_d,
                    profile,
                    ..
                },
            ) => {
                let q = chain_at(profile, u);
                rotate_about(q, *axis_o, *axis_d, v)
            }
            (_, Param::Ruled { c1, c2 }) => lerp(chain_at(c1, u), chain_at(c2, u), v),
            (_, Param::Swept { c, d }) => add(chain_at(c, u), scl(*d, v)),
            _ => return None,
        };
        finite(p).then_some(p)
    }
}

/// A point a fraction `f` of the way along a chain, by segment count.
pub fn chain_at(chain: &Chain, f: f64) -> P3 {
    let n = chain.len();
    if n == 0 {
        return [0.0; 3];
    }
    let g = f.clamp(0.0, 1.0) * n as f64;
    let i = (g.floor() as usize).min(n - 1);
    chain[i].at(g - i as f64)
}

/// `p` rotated by `angle` about the line through `o` along `d`.
pub fn rotate_about(p: P3, o: P3, d: P3, angle: f64) -> P3 {
    let k = unit(d).unwrap_or([0.0, 0.0, 1.0]);
    let v = sub(p, o);
    let (s, c) = angle.sin_cos();
    let r = add(
        add(scl(v, c), scl(cross(k, v), s)),
        scl(k, dot(k, v) * (1.0 - c)),
    );
    add(o, r)
}

/// A frame of the plane with the given normal through `o`.
pub fn plane_def(o: P3, normal: P3) -> Option<SurfDef> {
    let f = Frame::from_axis(o, normal, None)?;
    Some(SurfDef {
        surface: Surface::Plane {
            origin: vec3(f.o),
            normal: vec3(f.z),
        },
        param: Param::Plane(f),
        flip: false,
    })
}

pub fn cylinder_def(f: Frame, r: f64) -> Option<SurfDef> {
    (r.is_finite() && r > 0.0).then(|| SurfDef {
        surface: Surface::Cylinder {
            origin: vec3(f.o),
            axis: vec3(f.z),
            radius: r,
        },
        param: Param::Cylinder(f, r),
        flip: false,
    })
}

/// A cone with radius `r` at the frame's origin, growing along the axis at
/// half-angle `a`.
pub fn cone_def(f: Frame, r: f64, a: f64) -> Option<SurfDef> {
    if !(r.is_finite() && a.is_finite()) || a.abs() >= FRAC_PI_2 || a == 0.0 {
        return None;
    }
    // The apex sits where the radius reaches zero.
    let apex = sub(f.o, scl(f.z, r / a.tan()));
    Some(SurfDef {
        surface: Surface::Cone {
            apex: vec3(apex),
            axis: vec3(f.z),
            half_angle: a.abs(),
        },
        param: Param::Cone(f, r, a),
        flip: false,
    })
}

pub fn sphere_def(f: Frame, r: f64) -> Option<SurfDef> {
    (r.is_finite() && r > 0.0).then(|| SurfDef {
        surface: Surface::Sphere {
            centre: vec3(f.o),
            radius: r,
        },
        param: Param::Sphere(f, r),
        flip: false,
    })
}

pub fn torus_def(f: Frame, big: f64, small: f64) -> Option<SurfDef> {
    (big.is_finite() && small.is_finite() && big > 0.0 && small > 0.0).then(|| SurfDef {
        surface: Surface::Torus {
            centre: vec3(f.o),
            axis: vec3(f.z),
            major_radius: big,
            minor_radius: small,
        },
        param: Param::Torus(f, big, small),
        flip: false,
    })
}

/// A degree-(1,1) patch through four corners: `c00 c01 / c10 c11` where the
/// second index runs along `v`.
pub fn bilinear(c00: P3, c01: P3, c10: P3, c11: P3) -> Option<NurbsSurface<f64>> {
    NurbsSurface::b_spline(1, 1, 2, 2, vec![vec3(c00), vec3(c01), vec3(c10), vec3(c11)]).ok()
}

/// The surface swept by a curve along a vector.
pub fn swept_def(chain: &Chain, d: P3) -> Option<SurfDef> {
    if !finite(d) || len(d) <= 0.0 {
        return None;
    }
    // A circle swept along its own axis is a cylinder, a line swept off its
    // own direction a plane.
    if let [Seg::Arc { c, ex, ey, t0, t1 }] = chain.as_slice()
        && (len(*ex) - len(*ey)).abs() <= 1e-6 * len(*ex)
        && dot(*ex, *ey).abs() <= 1e-6 * len(*ex) * len(*ey)
        && (t1 - t0).abs() > 1e-9
    {
        let axis = unit(cross(*ex, *ey))?;
        if len(cross(axis, d)) <= 1e-9 * len(d) {
            let f = Frame::from_axis(*c, axis, Some(*ex))?;
            let mut def = cylinder_def(f, len(*ex))?;
            def.param = Param::Swept {
                c: chain.clone(),
                d,
            };
            def.flip = def.measure_flip();
            return Some(def);
        }
    }
    if let [Seg::Line { a, b }] = chain.as_slice() {
        let n = cross(sub(*b, *a), d);
        if let Some(n) = unit(n) {
            let mut def = plane_def(*a, n)?;
            def.param = Param::Swept {
                c: chain.clone(),
                d,
            };
            def.flip = def.measure_flip();
            return Some(def);
        }
        return None;
    }
    let curve = chain_nurbs(chain)?;
    let n = curve.control_points.len();
    let mut pts = Vec::with_capacity(2 * n);
    let mut weights = Vec::with_capacity(2 * n);
    for (p, w) in curve.control_points.iter().zip(&curve.weights) {
        pts.push(*p);
        pts.push(vec3(add(p3(*p), d)));
        weights.push(*w);
        weights.push(*w);
    }
    let s = NurbsSurface {
        degree_u: curve.degree,
        degree_v: 1,
        control_points: pts,
        weights,
        count_u: n,
        count_v: 2,
        knots_u: curve.knots.clone(),
        knots_v: KnotVector::new(vec![0.0, 0.0, 1.0, 1.0]).ok()?,
    };
    s.validate().ok()?;
    Some(SurfDef {
        surface: Surface::Nurbs(s),
        param: Param::Swept {
            c: chain.clone(),
            d,
        },
        flip: false,
    })
}

/// The ruled surface between two chains.
pub fn ruled_def(c1: &Chain, c2: &Chain) -> Option<SurfDef> {
    // Two lines span a plane when coplanar; otherwise a bilinear patch.
    if let ([Seg::Line { a: a0, b: a1 }], [Seg::Line { a: b0, b: b1 }]) =
        (c1.as_slice(), c2.as_slice())
    {
        let s = bilinear(*a0, *b0, *a1, *b1)?;
        let n = cross(sub(*a1, *a0), sub(*b0, *a0));
        let flat = unit(n)
            .is_some_and(|n| dot(n, sub(*b1, *a0)).abs() <= 1e-9 * (1.0 + len(sub(*b1, *a0))));
        let mut def = SurfDef::nurbs(s);
        def.param = Param::Ruled {
            c1: c1.clone(),
            c2: c2.clone(),
        };
        def.flip = def.measure_flip();
        if flat && let Some(n) = unit(n) {
            def.surface = Surface::Plane {
                origin: vec3(*a0),
                normal: vec3(n),
            };
        } else if !flat {
            // keep the NURBS surface
            if let Some(s) = bilinear(*a0, *b0, *a1, *b1) {
                def.surface = Surface::Nurbs(s);
            }
        }
        return Some(def);
    }
    let n1 = chain_nurbs(c1)?;
    let n2 = chain_nurbs(c2)?;
    let compatible = n1.degree == n2.degree
        && n1.control_points.len() == n2.control_points.len()
        && n1.knots.values.len() == n2.knots.values.len()
        && n1
            .knots
            .values
            .iter()
            .zip(&n2.knots.values)
            .all(|(a, b)| (a - b).abs() <= 1e-9);
    let (a, b) = if compatible {
        (n1, n2)
    } else {
        // Resample both on the same parameter fractions.
        let pts =
            |c: &Chain| -> Vec<P3> { (0..=64).map(|i| chain_at(c, i as f64 / 64.0)).collect() };
        (polyline_nurbs(&pts(c1))?, polyline_nurbs(&pts(c2))?)
    };
    let n = a.control_points.len();
    let mut pts = Vec::with_capacity(2 * n);
    let mut weights = Vec::with_capacity(2 * n);
    for i in 0..n {
        pts.push(a.control_points[i]);
        pts.push(b.control_points[i]);
        weights.push(a.weights[i]);
        weights.push(b.weights[i]);
    }
    let s = NurbsSurface {
        degree_u: a.degree,
        degree_v: 1,
        control_points: pts,
        weights,
        count_u: n,
        count_v: 2,
        knots_u: a.knots.clone(),
        knots_v: KnotVector::new(vec![0.0, 0.0, 1.0, 1.0]).ok()?,
    };
    s.validate().ok()?;
    Some(SurfDef {
        surface: Surface::Nurbs(s),
        param: Param::Ruled {
            c1: c1.clone(),
            c2: c2.clone(),
        },
        flip: false,
    })
}

/// A curve revolved about the line `(axis_o, axis_d)` from `a0` to `a1`.
pub fn revolution_def(
    axis_o: P3,
    axis_d: P3,
    profile: &Chain,
    a0: f64,
    a1: f64,
) -> Option<SurfDef> {
    let k = unit(axis_d)?;
    if !(a0.is_finite() && a1.is_finite()) {
        return None;
    }
    let sweep = (a1 - a0).clamp(-TAU, TAU);
    if sweep.abs() < 1e-9 {
        return None;
    }
    let param = Param::Revolution {
        axis_o,
        axis_d: k,
        profile: profile.clone(),
        a0,
        a1: a0 + sweep,
    };
    // Closed forms.
    match profile.as_slice() {
        [Seg::Line { a, b }] => {
            let d = sub(*b, *a);
            let along = dot(d, k);
            let across = |p: P3| {
                let v = sub(p, axis_o);
                len(sub(v, scl(k, dot(v, k))))
            };
            let (ra, rb) = (across(*a), across(*b));
            let frame = Frame::from_axis(axis_o, k, None)?;
            if len(sub(d, scl(k, along))) <= 1e-9 * len(d) {
                // Parallel to the axis: a cylinder.
                let mut def = cylinder_def(frame, ra)?;
                def.param = param;
                def.flip = def.measure_flip();
                return Some(def);
            }
            if along.abs() <= 1e-9 * len(d) {
                // Perpendicular to the axis: a flat ring.
                let mut def = plane_def(add(axis_o, scl(k, dot(sub(*a, axis_o), k))), k)?;
                def.param = param;
                def.flip = def.measure_flip();
                return Some(def);
            }
            // A cone when the line meets the axis: radius linear in height.
            let slope = (rb - ra) / along;
            let h0 = dot(sub(*a, axis_o), k);
            // Meets the axis when radius is zero somewhere along the line, and
            // the line lies in a plane with the axis: it always does when the
            // radii are proportional to the heights (collinear with the axis).
            let skew = {
                let n = cross(d, k);
                let w = sub(axis_o, *a);
                len(n) > 1e-12 && dot(w, n).abs() > 1e-9 * len(n) * (1.0 + len(w))
            };
            if !skew && slope.abs() > 1e-12 {
                let angle = slope.atan();
                let mut def = cone_def(
                    Frame::from_axis(add(axis_o, scl(k, h0)), k, None)?,
                    ra,
                    angle,
                )?;
                def.param = param;
                def.flip = def.measure_flip();
                return Some(def);
            }
        }
        [Seg::Arc { c, ex, ey, .. }] if (len(*ex) - len(*ey)).abs() <= 1e-6 * len(*ex) => {
            let n = unit(cross(*ex, *ey))?;
            // The arc's plane holds the axis, which it must for a sphere or torus.
            if dot(n, k).abs() <= 1e-9 {
                let v = sub(*c, axis_o);
                let off = len(sub(v, scl(k, dot(v, k))));
                let frame = Frame::from_axis(add(axis_o, scl(k, dot(v, k))), k, None)?;
                let r = len(*ex);
                let in_plane_axis = {
                    let w = sub(axis_o, *c);
                    dot(w, n).abs() <= 1e-9 * (1.0 + len(w))
                };
                if in_plane_axis {
                    if off <= 1e-9 * r {
                        let mut def = sphere_def(frame, r)?;
                        def.param = param;
                        def.flip = def.measure_flip();
                        return Some(def);
                    }
                    let mut def = torus_def(frame, off, r)?;
                    def.param = param;
                    def.flip = def.measure_flip();
                    return Some(def);
                }
            }
        }
        _ => {}
    }
    // General: the generatrix as one NURBS, revolved with rational arcs.
    let curve = chain_nurbs(profile)?;
    let arcs = ((sweep.abs() / FRAC_PI_2).ceil() as usize).clamp(1, 4);
    let step = sweep / arcs as f64;
    let w = (step / 2.0).cos();
    let count_u = curve.control_points.len();
    let count_v = 2 * arcs + 1;
    let mut pts = vec![vec3([0.0; 3]); count_u * count_v];
    let mut weights = vec![1.0; count_u * count_v];
    for (i, (p, cw)) in curve.control_points.iter().zip(&curve.weights).enumerate() {
        let p = p3(*p);
        for j in 0..count_v {
            let half = j % 2 == 1;
            let angle = a0 + step * (j as f64 / 2.0);
            let mut q = rotate_about(p, axis_o, k, angle);
            if half {
                // Push the middle control point out to the tangent intersection.
                let on_axis = add(axis_o, scl(k, dot(sub(p, axis_o), k)));
                q = add(on_axis, scl(sub(q, on_axis), 1.0 / w));
            }
            pts[i * count_v + j] = vec3(q);
            weights[i * count_v + j] = cw * if half { w } else { 1.0 };
        }
    }
    let mut knots_v = vec![0.0; 3];
    for i in 1..arcs {
        knots_v.extend([i as f64, i as f64]);
    }
    knots_v.extend(vec![arcs as f64; 3]);
    let s = NurbsSurface {
        degree_u: curve.degree,
        degree_v: 2,
        control_points: pts,
        weights,
        count_u,
        count_v,
        knots_u: curve.knots.clone(),
        knots_v: KnotVector::new(knots_v).ok()?,
    };
    s.validate().ok()?;
    Some(SurfDef {
        surface: Surface::Nurbs(s),
        param,
        flip: false,
    })
}
