//! Parametric primitives.
//!
//! These exist for three reasons beyond convenience. They give the test suite
//! geometry whose area, volume and genus are known exactly rather than
//! approximately. They give the agent interface something to create from
//! nothing, so a session can start without a file. And because they are generic
//! over the scalar type, a primitive built from [`Var`] dimensions is a
//! *parametric* solid whose measurements can be differentiated with respect to
//! those dimensions — which is the smallest useful example of what this engine
//! is for.
//!
//! [`Var`]: igc_autodiff::Var

use crate::mesh::Mesh;
use igc_autodiff::Scalar;
use igc_core::Vec3;

/// An axis-aligned box centred on the origin, with the given full extents.
///
/// Vertices are not shared between faces in the sense a renderer would want —
/// there are eight, so the surface is manifold and closed, and per-corner
/// normals are what give it hard edges. Duplicating corners here instead would
/// make the box non-manifold and break every topological test that uses it.
pub fn box_mesh<S: Scalar>(size: Vec3<S>) -> Mesh<S> {
    let h = size * S::half();
    let (x, y, z) = (h.x(), h.y(), h.z());
    let positions = vec![
        Vec3::new(-x, -y, -z),
        Vec3::new(x, -y, -z),
        Vec3::new(x, y, -z),
        Vec3::new(-x, y, -z),
        Vec3::new(-x, -y, z),
        Vec3::new(x, -y, z),
        Vec3::new(x, y, z),
        Vec3::new(-x, y, z),
    ];
    // Counter-clockwise seen from outside, so the signed volume is positive.
    let indices = vec![
        0, 3, 2, 0, 2, 1, // -z
        4, 5, 6, 4, 6, 7, // +z
        0, 1, 5, 0, 5, 4, // -y
        3, 7, 6, 3, 6, 2, // +y
        0, 4, 7, 0, 7, 3, // -x
        1, 2, 6, 1, 6, 5, // +x
    ];
    Mesh::from_triangles(positions, indices).with_name("box")
}

/// A quad-faced box, keeping the six faces as n-gons.
///
/// The form a subdivision cage or a CAD export wants, and the reason
/// [`Mesh`] carries optional face offsets at all.
pub fn box_quads<S: Scalar>(size: Vec3<S>) -> Mesh<S> {
    let tri = box_mesh(size);
    let indices = vec![
        0, 3, 2, 1, // -z
        4, 5, 6, 7, // +z
        0, 1, 5, 4, // -y
        3, 7, 6, 2, // +y
        0, 4, 7, 3, // -x
        1, 2, 6, 5, // +x
    ];
    Mesh::from_polygons(tri.positions, indices, &[4; 6]).with_name("box")
}

/// A flat rectangle in the xy-plane, subdivided into a grid.
///
/// The usual starting surface for a shape-optimisation demonstration: open,
/// regular, and with a boundary whose vertices can be pinned.
pub fn plane_mesh<S: Scalar>(width: S, depth: S, nx: usize, nz: usize) -> Mesh<S> {
    let nx = nx.max(1);
    let nz = nz.max(1);
    let mut positions = Vec::with_capacity((nx + 1) * (nz + 1));
    for j in 0..=nz {
        for i in 0..=nx {
            let u = S::from_f64(i as f64 / nx as f64);
            let v = S::from_f64(j as f64 / nz as f64);
            positions.push(Vec3::new(
                (u - S::half()) * width,
                S::ZERO,
                (v - S::half()) * depth,
            ));
        }
    }

    let mut indices = Vec::with_capacity(nx * nz * 6);
    let at = |i: usize, j: usize| (j * (nx + 1) + i) as u32;
    for j in 0..nz {
        for i in 0..nx {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            indices.extend_from_slice(&[a, b, c, a, c, d]);
        }
    }
    Mesh::from_triangles(positions, indices).with_name("plane")
}

/// A UV sphere: rings of quads between two pole fans.
///
/// The poles are single shared vertices, which keeps the surface manifold at
/// the cost of the familiar triangle crowding there. An icosphere avoids that
/// but cannot be parameterised by ring count, and the ring parameterisation is
/// what makes this useful as a tessellation-density knob.
pub fn sphere_mesh<S: Scalar>(radius: S, segments: usize, rings: usize) -> Mesh<S> {
    let segments = segments.max(3);
    let rings = rings.max(2);
    let pi = std::f64::consts::PI;

    let mut positions = vec![Vec3::new(S::ZERO, S::ZERO, radius)];
    for r in 1..rings {
        let phi = pi * r as f64 / rings as f64;
        let (sin_phi, cos_phi) = (phi.sin(), phi.cos());
        for s in 0..segments {
            let theta = 2.0 * pi * s as f64 / segments as f64;
            positions.push(
                Vec3::new(
                    S::from_f64(sin_phi * theta.cos()),
                    S::from_f64(sin_phi * theta.sin()),
                    S::from_f64(cos_phi),
                ) * radius,
            );
        }
    }
    positions.push(Vec3::new(S::ZERO, S::ZERO, -radius));

    let south = (positions.len() - 1) as u32;
    let ring_start = |r: usize| (1 + (r - 1) * segments) as u32;
    let mut indices = Vec::new();

    for s in 0..segments {
        let a = ring_start(1) + s as u32;
        let b = ring_start(1) + ((s + 1) % segments) as u32;
        indices.extend_from_slice(&[0, a, b]);
    }
    for r in 1..rings - 1 {
        for s in 0..segments {
            let s1 = ((s + 1) % segments) as u32;
            let a = ring_start(r) + s as u32;
            let b = ring_start(r) + s1;
            let c = ring_start(r + 1) + s1;
            let d = ring_start(r + 1) + s as u32;
            indices.extend_from_slice(&[a, d, c, a, c, b]);
        }
    }
    for s in 0..segments {
        let a = ring_start(rings - 1) + s as u32;
        let b = ring_start(rings - 1) + ((s + 1) % segments) as u32;
        indices.extend_from_slice(&[south, b, a]);
    }

    Mesh::from_triangles(positions, indices).with_name("sphere")
}

/// A torus about the z-axis.
///
/// The standard genus-1 test case: every vertex has valence six, there are no
/// poles and no boundary, so a topology bug shows up as a wrong genus rather
/// than being masked by a degenerate pole.
pub fn torus_mesh<S: Scalar>(
    major: S,
    minor: S,
    major_segments: usize,
    minor_segments: usize,
) -> Mesh<S> {
    let mu = major_segments.max(3);
    let mv = minor_segments.max(3);
    let tau = std::f64::consts::TAU;

    let mut positions = Vec::with_capacity(mu * mv);
    for i in 0..mu {
        let u = tau * i as f64 / mu as f64;
        for j in 0..mv {
            let v = tau * j as f64 / mv as f64;
            let ring = major + minor * S::from_f64(v.cos());
            positions.push(Vec3::new(
                ring * S::from_f64(u.cos()),
                ring * S::from_f64(u.sin()),
                minor * S::from_f64(v.sin()),
            ));
        }
    }

    let at = |i: usize, j: usize| ((i % mu) * mv + (j % mv)) as u32;
    let mut indices = Vec::with_capacity(mu * mv * 6);
    for i in 0..mu {
        for j in 0..mv {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            indices.extend_from_slice(&[a, b, c, a, c, d]);
        }
    }
    Mesh::from_triangles(positions, indices).with_name("torus")
}

/// A capped cylinder about the z-axis.
pub fn cylinder_mesh<S: Scalar>(radius: S, height: S, segments: usize) -> Mesh<S> {
    let n = segments.max(3);
    let half = height * S::half();
    let tau = std::f64::consts::TAU;

    let mut positions = Vec::with_capacity(2 * n + 2);
    for s in 0..n {
        let a = tau * s as f64 / n as f64;
        let (x, y) = (radius * S::from_f64(a.cos()), radius * S::from_f64(a.sin()));
        positions.push(Vec3::new(x, y, -half));
    }
    for s in 0..n {
        let a = tau * s as f64 / n as f64;
        let (x, y) = (radius * S::from_f64(a.cos()), radius * S::from_f64(a.sin()));
        positions.push(Vec3::new(x, y, half));
    }
    let bottom_centre = positions.len() as u32;
    positions.push(Vec3::new(S::ZERO, S::ZERO, -half));
    let top_centre = positions.len() as u32;
    positions.push(Vec3::new(S::ZERO, S::ZERO, half));

    let mut indices = Vec::new();
    for s in 0..n {
        let s1 = ((s + 1) % n) as u32;
        let (b0, b1) = (s as u32, s1);
        let (t0, t1) = (s as u32 + n as u32, s1 + n as u32);
        indices.extend_from_slice(&[b0, b1, t1, b0, t1, t0]);
        indices.extend_from_slice(&[bottom_centre, b1, b0]);
        indices.extend_from_slice(&[top_centre, t0, t1]);
    }
    Mesh::from_triangles(positions, indices).with_name("cylinder")
}

/// A cone about the z-axis, with its apex at `+height/2`.
pub fn cone_mesh<S: Scalar>(radius: S, height: S, segments: usize) -> Mesh<S> {
    let n = segments.max(3);
    let half = height * S::half();
    let tau = std::f64::consts::TAU;

    let mut positions: Vec<Vec3<S>> = (0..n)
        .map(|s| {
            let a = tau * s as f64 / n as f64;
            Vec3::new(
                radius * S::from_f64(a.cos()),
                radius * S::from_f64(a.sin()),
                -half,
            )
        })
        .collect();
    let base_centre = positions.len() as u32;
    positions.push(Vec3::new(S::ZERO, S::ZERO, -half));
    let apex = positions.len() as u32;
    positions.push(Vec3::new(S::ZERO, S::ZERO, half));

    let mut indices = Vec::new();
    for s in 0..n {
        let s0 = s as u32;
        let s1 = ((s + 1) % n) as u32;
        indices.extend_from_slice(&[s0, s1, apex]);
        indices.extend_from_slice(&[base_centre, s1, s0]);
    }
    Mesh::from_triangles(positions, indices).with_name("cone")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::topology::Adjacency;
    use igc_autodiff::{Tape, Var};
    use std::f64::consts::PI;

    fn watertight<S: Scalar>(m: &Mesh<S>) -> bool {
        Adjacency::build(m).is_watertight()
    }

    #[test]
    fn every_closed_primitive_is_watertight_and_positively_wound() {
        let solids: Vec<Mesh<f64>> = vec![
            box_mesh(Vec3::splat(2.0)),
            sphere_mesh(1.0, 16, 8),
            torus_mesh(2.0, 0.5, 12, 6),
            cylinder_mesh(1.0, 2.0, 12),
            cone_mesh(1.0, 2.0, 12),
        ];
        for m in &solids {
            m.validate().unwrap();
            assert!(watertight(m), "{} is not watertight", m.name);
            assert!(
                m.signed_volume() > 0.0,
                "{} is wound inside-out (volume {})",
                m.name,
                m.signed_volume()
            );
        }
    }

    #[test]
    fn a_plane_is_open_and_encloses_nothing() {
        let p = plane_mesh::<f64>(2.0, 2.0, 4, 4);
        p.validate().unwrap();
        assert!(!watertight(&p));
        assert!((p.surface_area() - 4.0).abs() < 1e-12);
    }

    #[test]
    fn tessellation_converges_on_the_analytic_sphere() {
        let exact_area = 4.0 * PI;
        let coarse = sphere_mesh::<f64>(1.0, 8, 4).surface_area();
        let fine = sphere_mesh::<f64>(1.0, 128, 64).surface_area();

        assert!(coarse < fine, "refinement must add area, not lose it");
        assert!(
            fine < exact_area,
            "an inscribed polyhedron is always smaller"
        );
        assert!((fine - exact_area).abs() / exact_area < 1e-3);
    }

    #[test]
    fn cylinder_volume_approaches_pi_r_squared_h() {
        let v = cylinder_mesh::<f64>(1.0, 2.0, 256).volume().unwrap();
        assert!((v - 2.0 * PI).abs() / (2.0 * PI) < 1e-3, "got {v}");
    }

    #[test]
    fn torus_volume_converges_quadratically_on_the_analytic_value() {
        // 2 pi^2 R r^2
        let (big, small) = (2.0f64, 0.5f64);
        let exact = 2.0 * PI * PI * big * small * small;

        let error = |mu: usize, mv: usize| {
            let v = torus_mesh::<f64>(big, small, mu, mv).volume().unwrap();
            assert!(v < exact, "an inscribed polyhedron cannot exceed the solid");
            exact - v
        };

        let coarse = error(32, 16);
        let fine = error(64, 32);
        let finer = error(128, 64);

        // A flat-facet approximation of a smooth surface is second order, so
        // each doubling should quarter the error. Asserting the rate rather
        // than an absolute tolerance is what actually distinguishes "converging
        // correctly" from "happens to be close at one resolution".
        assert!((coarse / fine - 4.0).abs() < 0.5, "{coarse} -> {fine}");
        assert!((fine / finer - 4.0).abs() < 0.5, "{fine} -> {finer}");
        assert!(finer / exact < 3e-3, "got within {}", finer / exact);
    }

    #[test]
    fn quad_and_triangle_boxes_describe_the_same_solid() {
        let tri = box_mesh::<f64>(Vec3::splat(3.0));
        let quads = box_quads::<f64>(Vec3::splat(3.0));
        assert_eq!(quads.num_faces(), 6);
        assert!((quads.surface_area() - tri.surface_area()).abs() < 1e-12);
        assert!((quads.signed_volume() - tri.signed_volume()).abs() < 1e-12);
        assert!(watertight(&quads));
    }

    #[test]
    fn a_primitive_built_from_variables_is_a_parametric_solid() {
        // The smallest demonstration of the whole premise: a box whose volume is
        // differentiated with respect to its own dimensions, with no separate
        // "differentiable box" implementation anywhere.
        let _scope = Tape::scope();
        let (w, d, h) = (Var::variable(2.0), Var::variable(3.0), Var::variable(4.0));
        let solid = box_mesh(Vec3::new(w, d, h));

        let volume = solid.signed_volume();
        assert!((volume.value() - 24.0).abs() < 1e-9);

        let g = volume.backward();
        // dV/dw = d*h = 12, and so on.
        assert!((g.wrt(w) - 12.0).abs() < 1e-9, "{}", g.wrt(w));
        assert!((g.wrt(d) - 8.0).abs() < 1e-9);
        assert!((g.wrt(h) - 6.0).abs() < 1e-9);
    }

    #[test]
    fn sphere_area_is_differentiable_with_respect_to_radius() {
        let _scope = Tape::scope();
        let r = Var::variable(2.0);
        let area = sphere_mesh(r, 64, 32).surface_area();

        // d(4 pi r^2)/dr = 8 pi r, up to the tessellation's own error.
        let g = area.backward().wrt(r);
        let exact = 8.0 * PI * 2.0;
        assert!(
            (g - exact).abs() / exact < 1e-2,
            "got {g}, want about {exact}"
        );
    }
}
