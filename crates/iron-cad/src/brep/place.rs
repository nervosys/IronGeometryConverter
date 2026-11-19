//! Moving a built B-rep by a similarity: how FreeCAD places the shape of an
//! object inside the assemblies that hold it.
//!
//! Follows cadmpeg-codec-freecad 0.6.12 `topology_transfer.rs`
//! (`transform_curve`, `transform_surface`, `ensure_similarity`,
//! `uniform_scale`) and `product.rs` (`linked_prototype_transform`, how a
//! container's placement composes with its members').
//!
//! Changes from cadmpeg: cadmpeg keeps a transform beside each body and
//! occurrence; this applies it to the geometry, as every reader here does, so
//! the document carries no transform per B-rep. A mirror (a negative
//! determinant) turns a circle's axis the other way so that it still runs
//! counter-clockwise; faces keep their `reversed` flag, since the surfaces
//! carry their own normals through the mirror.

use crate::common::xf::*;
use iron_geom::brep::{Brep, Curve, Surface};

/// Whether `m` is a rotation or reflection, a uniform scale and a translation.
pub fn is_similarity(m: &Xf) -> bool {
    let col = |j: usize| [m.r[0][j], m.r[1][j], m.r[2][j]];
    let (a, b, c) = (col(0), col(1), col(2));
    let l = len(a);
    finite(m.t)
        && m.r.iter().all(|r| finite(*r))
        && l > 1e-12
        && (len(b) - l).abs() <= 1e-6 * l
        && (len(c) - l).abs() <= 1e-6 * l
        && dot(a, b).abs() <= 1e-6 * l * l
        && dot(a, c).abs() <= 1e-6 * l * l
        && dot(b, c).abs() <= 1e-6 * l * l
}

/// The unit axis and a reference direction the B-rep's circle measures its
/// angles from, as the tessellator and `Curve::tessellate` take it.
fn circle_frame(axis: P3) -> (P3, P3, P3) {
    let n = unit(axis).unwrap_or([0.0, 0.0, 1.0]);
    let n3 = vec3(n);
    let u = n3.any_perpendicular();
    let v = n3.cross(u);
    (n, p3(u), p3(v))
}

/// Move every vertex, curve and surface of a B-rep by `m`.
pub fn transform_brep(b: &mut Brep<f64>, m: &Xf) -> Result<(), String> {
    if !is_similarity(m) {
        return Err("a placement shears or scales unevenly".into());
    }
    let s = m.scale();
    let mirror = m.flips();
    for v in &mut b.vertices {
        *v = vec3(m.point(p3(*v)));
    }
    for c in &mut b.curves {
        match c {
            Curve::Line { start, end } => {
                *start = vec3(m.point(p3(*start)));
                *end = vec3(m.point(p3(*end)));
            }
            Curve::Circle {
                centre,
                axis,
                radius,
                range,
            } => {
                let (n, u, v) = circle_frame(p3(*axis));
                let c0 = p3(*centre);
                let at = |a: f64| add(c0, scl(add(scl(u, a.cos()), scl(v, a.sin())), *radius));
                let start = m.point(at(range.0));
                let sweep = range.1 - range.0;
                let c1 = m.point(c0);
                let mut n1 = unit(m.vector(n)).unwrap_or(n);
                if mirror {
                    n1 = scl(n1, -1.0);
                }
                let (_, u1, v1) = circle_frame(n1);
                let d = sub(start, c1);
                let a0 = dot(d, v1).atan2(dot(d, u1));
                *centre = vec3(c1);
                *axis = vec3(n1);
                *radius *= s;
                *range = (a0, a0 + sweep);
            }
            Curve::Nurbs(n) => {
                for p in &mut n.control_points {
                    *p = vec3(m.point(p3(*p)));
                }
            }
        }
    }
    for sf in &mut b.surfaces {
        match sf {
            Surface::Plane { origin, normal } => {
                *origin = vec3(m.point(p3(*origin)));
                *normal = vec3(unit(m.vector(p3(*normal))).unwrap_or(p3(*normal)));
            }
            Surface::Cylinder {
                origin,
                axis,
                radius,
            } => {
                *origin = vec3(m.point(p3(*origin)));
                *axis = vec3(unit(m.vector(p3(*axis))).unwrap_or(p3(*axis)));
                *radius *= s;
            }
            Surface::Cone { apex, axis, .. } => {
                *apex = vec3(m.point(p3(*apex)));
                *axis = vec3(unit(m.vector(p3(*axis))).unwrap_or(p3(*axis)));
            }
            Surface::Sphere { centre, radius } => {
                *centre = vec3(m.point(p3(*centre)));
                *radius *= s;
            }
            Surface::Torus {
                centre,
                axis,
                major_radius,
                minor_radius,
            } => {
                *centre = vec3(m.point(p3(*centre)));
                *axis = vec3(unit(m.vector(p3(*axis))).unwrap_or(p3(*axis)));
                *major_radius *= s;
                *minor_radius *= s;
            }
            Surface::Nurbs(n) => {
                for p in &mut n.control_points {
                    *p = vec3(m.point(p3(*p)));
                }
            }
        }
    }
    if mirror {
        // A reflection turns every loop the other way round seen from the
        // (reflected) outside, and a spline surface's own normal with it.
        for l in &mut b.loops {
            l.edges.reverse();
            for u in &mut l.edges {
                u.reversed = !u.reversed;
            }
        }
        let nurbs: Vec<bool> = b
            .surfaces
            .iter()
            .map(|s| matches!(s, Surface::Nurbs(_)))
            .collect();
        for f in &mut b.faces {
            if nurbs.get(f.surface as usize).copied().unwrap_or(false) {
                f.reversed = !f.reversed;
            }
        }
    }
    Ok(())
}
