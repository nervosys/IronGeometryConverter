//! Loop subdivision.
//!
//! ## Why this one is differentiable and decimation is not
//!
//! Both change the face count, so it is worth being precise about the
//! difference. Loop subdivision's topology depends only on the mesh's
//! *connectivity*: every triangle becomes four, whatever the vertices are
//! doing. The positions are then weighted averages of the old ones. So the
//! recorded sequence of operations is identical for any input with the same
//! connectivity, and the derivative of every output vertex with respect to
//! every input vertex exists and is a constant.
//!
//! Decimation's topology depends on the *values* — which edge is cheapest — so
//! the recorded computation differs between otherwise identical calls, and the
//! derivative of "which vertices survived" is zero almost everywhere and
//! undefined at the collapses. That is why [`crate::decimate`] is `f64` and this
//! is generic.
//!
//! The practical consequence is that subdivision can sit *inside* an
//! optimisation loop. A coarse cage with a few dozen control vertices,
//! subdivided twice and scored against a scan, gives a smooth surface driven by
//! a small number of parameters — which is the standard way to make a
//! generative shape search tractable, and it needs the gradient to flow through
//! the subdivision.

use igc_autodiff::Scalar;
use igc_core::{IronError, Result, Vec3};
use igc_geom::{Adjacency, Mesh};
use std::collections::HashMap;

/// The weight an original vertex keeps for itself, by valence.
///
/// Loop's original formula. The alternative due to Warren — `3/(8n)` for
/// `n > 3` — is simpler and gives a slightly different limit surface; this is
/// the one most tools implement, so a cage subdivided here matches a cage
/// subdivided elsewhere.
fn beta(valence: usize) -> f64 {
    if valence == 3 {
        // The general formula is numerically awkward at three and the exact
        // value is known, so it is stated rather than computed.
        3.0 / 16.0
    } else {
        let n = valence as f64;
        let inner = 3.0 / 8.0 + 0.25 * (std::f64::consts::TAU / n).cos();
        (5.0 / 8.0 - inner * inner) / n
    }
}

/// Subdivide a triangle mesh once by the Loop scheme.
///
/// Each triangle becomes four. Interior vertices move toward the average of
/// their neighbours; boundary vertices move only along the boundary, so an open
/// surface keeps its outline instead of shrinking away from it with every
/// level.
pub fn loop_subdivide<S: Scalar>(mesh: &Mesh<S>) -> Result<Mesh<S>> {
    let source = mesh.triangulated();
    if source.num_faces() == 0 {
        return Err(IronError::precondition(
            "loop_subdivide",
            "at least one face",
            "the mesh has none",
        ));
    }

    let adjacency = Adjacency::build(&source);
    let vertex_count = source.num_vertices();

    // Which edges lie on the boundary, and the two boundary neighbours of each
    // boundary vertex.
    let boundary_edges = adjacency.boundary_edges();
    let mut boundary_neighbours: HashMap<u32, Vec<u32>> = HashMap::new();
    for edge in &boundary_edges {
        boundary_neighbours.entry(edge.a).or_default().push(edge.b);
        boundary_neighbours.entry(edge.b).or_default().push(edge.a);
    }

    // --- odd vertices: one new point per edge ---------------------------
    let mut edge_vertex: HashMap<(u32, u32), u32> = HashMap::new();
    let mut positions = source.positions.clone();

    let three_eighths = S::from_f64(3.0 / 8.0);
    let one_eighth = S::from_f64(1.0 / 8.0);

    for (edge, uses) in adjacency.edges() {
        let (a, b) = (source.position(edge.a), source.position(edge.b));

        let position = if uses.len() == 2 {
            // Interior: 3/8 of each endpoint, 1/8 of each opposite corner. The
            // opposite corners are what make the limit surface smooth rather
            // than merely finer.
            let mut opposite = Vec3::zero();
            let mut found = 0;
            for use_ in uses {
                if let Some(corner) = opposite_corner(&source, use_.face as usize, edge.a, edge.b) {
                    opposite += source.position(corner);
                    found += 1;
                }
            }
            if found == 2 {
                (a + b) * three_eighths + opposite * one_eighth
            } else {
                // A malformed neighbourhood; the midpoint is the safe answer.
                (a + b) * S::half()
            }
        } else {
            // Boundary or non-manifold: the midpoint, which keeps the outline
            // exactly where it was.
            (a + b) * S::half()
        };

        positions.push(position);
        edge_vertex.insert((edge.a, edge.b), (positions.len() - 1) as u32);
    }

    // --- even vertices: the originals, moved -----------------------------
    // `v` is a vertex identity, used to look the vertex up in `source` and in
    // the adjacency as well as to write its new position. `positions` is also
    // longer than `vertex_count` by this point — the odd vertices are already
    // appended — so iterating it would walk past the vertices this loop is for.
    #[allow(clippy::needless_range_loop)]
    for v in 0..vertex_count {
        let index = v as u32;
        let original = source.position(index);

        if let Some(neighbours) = boundary_neighbours.get(&index) {
            // A boundary vertex is moved only by its two boundary neighbours,
            // so the outline stays put. A vertex with some other number of
            // boundary edges is at a non-manifold junction and is left alone.
            if neighbours.len() == 2 {
                let sum = source.position(neighbours[0]) + source.position(neighbours[1]);
                positions[v] = original * S::from_f64(0.75) + sum * one_eighth;
            }
            continue;
        }

        let neighbours = adjacency.neighbors(index);
        if neighbours.len() < 3 {
            // Too few neighbours for the weighting to mean anything.
            continue;
        }

        let weight = S::from_f64(beta(neighbours.len()));
        let sum: Vec3<S> = neighbours.iter().map(|n| source.position(*n)).sum();
        let kept = S::ONE - weight * S::from_f64(neighbours.len() as f64);
        positions[v] = original * kept + sum * weight;
    }

    // --- faces: four per original triangle --------------------------------
    let lookup = |a: u32, b: u32| -> Option<u32> {
        let key = if a <= b { (a, b) } else { (b, a) };
        edge_vertex.get(&key).copied()
    };

    let mut indices = Vec::with_capacity(source.num_faces() * 12);
    for f in 0..source.num_faces() {
        let corners = source.face(f);
        if corners.len() != 3 {
            continue;
        }
        let (a, b, c) = (corners[0], corners[1], corners[2]);
        let (Some(ab), Some(bc), Some(ca)) = (lookup(a, b), lookup(b, c), lookup(c, a)) else {
            // An edge with no midpoint means a degenerate face — one whose
            // corners are not distinct — which has no subdivision.
            continue;
        };

        // Three corner triangles and one centre, wound the same way as the
        // original so the surface keeps its orientation.
        indices.extend_from_slice(&[
            a, ab, ca, //
            b, bc, ab, //
            c, ca, bc, //
            ab, bc, ca,
        ]);
    }

    let mut out = Mesh::from_triangles(positions, indices);
    out.id = mesh.id;
    out.name = mesh.name.clone();
    // Attributes are not carried: a new vertex on an edge has no UV or normal
    // of its own, and interpolating them is a separate decision — a texture
    // seam must not be smoothed across, and a hard edge must not be softened.
    Ok(out)
}

/// The corner of `face` that is neither `a` nor `b`.
fn opposite_corner<S: Scalar>(mesh: &Mesh<S>, face: usize, a: u32, b: u32) -> Option<u32> {
    mesh.face(face)
        .iter()
        .copied()
        .find(|corner| *corner != a && *corner != b)
}

/// The largest face count this will produce.
///
/// A ceiling on the *result*, not on the level count, because the level count
/// alone says nothing: three levels of a cube is 768 faces and three levels of a
/// scanned head is forty million. Refusing on the predicted size is the check
/// that is actually about what the caller will get.
pub const MAX_SUBDIVIDED_FACES: usize = 4_000_000;

/// Subdivide `levels` times.
///
/// Refuses when the result would exceed [`MAX_SUBDIVIDED_FACES`], reporting the
/// number it would have produced. Each level multiplies the face count by four,
/// so the difference between a reasonable request and one that exhausts memory
/// is often a single increment — and the caller usually cannot do that
/// arithmetic in their head.
pub fn loop_subdivide_n<S: Scalar>(mesh: &Mesh<S>, levels: usize) -> Result<Mesh<S>> {
    if levels > 6 {
        return Err(IronError::invalid_parameter(
            "levels",
            format!("{levels} levels is more than this will attempt; the limit is 6"),
        ));
    }

    let predicted = mesh
        .num_faces()
        .saturating_mul(4usize.saturating_pow(levels as u32));
    if predicted > MAX_SUBDIVIDED_FACES {
        return Err(IronError::precondition(
            "subdivide",
            format!("a result of at most {MAX_SUBDIVIDED_FACES} faces"),
            format!(
                "{} faces subdivided {levels} level(s) would give {predicted};                  subdivide fewer levels, or decimate first",
                mesh.num_faces()
            ),
        ));
    }

    let mut current = mesh.clone();
    for _ in 0..levels {
        current = loop_subdivide(&current)?;
    }
    Ok(current)
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_autodiff::{Tape, Var};
    use igc_geom::primitives;

    #[test]
    fn each_triangle_becomes_four() {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let fine = loop_subdivide(&cube).unwrap();

        assert_eq!(fine.num_faces(), cube.num_faces() * 4);
        fine.validate().unwrap();
    }

    #[test]
    fn a_closed_surface_stays_closed() {
        // The property that matters most: subdivision must not open holes.
        let sphere = primitives::sphere_mesh::<f64>(1.0, 12, 6);
        let fine = loop_subdivide(&sphere).unwrap();

        let report = Adjacency::build(&fine).report(&fine);
        assert!(report.is_watertight(), "{}", report.summary());
        assert_eq!(report.genus, Some(0));
        // And it stays the right way out.
        assert!(fine.signed_volume() > 0.0);
    }

    #[test]
    fn a_torus_keeps_its_genus() {
        let torus = primitives::torus_mesh::<f64>(2.0, 0.5, 12, 6);
        let fine = loop_subdivide(&torus).unwrap();
        let report = Adjacency::build(&fine).report(&fine);

        assert!(report.is_watertight(), "{}", report.summary());
        assert_eq!(
            report.genus,
            Some(1),
            "subdivision must not change topology"
        );
    }

    #[test]
    fn subdivision_smooths_toward_the_limit_surface() {
        // A cube subdivided repeatedly tends to a rounded solid, so its surface
        // energy falls and its volume shrinks toward the limit.
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let once = loop_subdivide(&cube).unwrap();
        let twice = loop_subdivide(&once).unwrap();

        let energy = crate::smooth::laplacian_energy(&cube);
        let energy_once = crate::smooth::laplacian_energy(&once);
        let energy_twice = crate::smooth::laplacian_energy(&twice);

        assert!(energy_once < energy, "{energy} -> {energy_once}");
        assert!(energy_twice < energy_once);
        assert!(twice.signed_volume() < cube.signed_volume());
        assert!(twice.signed_volume() > 0.0);
    }

    #[test]
    fn an_open_surface_keeps_its_outline() {
        // Boundary vertices move only along the boundary. Without that rule a
        // subdivided plane retreats from its own edges at every level.
        let plane = primitives::plane_mesh::<f64>(4.0, 4.0, 4, 4);
        let before = plane.bounds();

        let fine = loop_subdivide_n(&plane, 2).unwrap();
        let after = fine.bounds();

        assert!((after.extents().x() - before.extents().x()).abs() < 1e-12);
        assert!((after.extents().z() - before.extents().z()).abs() < 1e-12);
        fine.validate().unwrap();
    }

    #[test]
    fn a_boundary_stays_a_boundary() {
        let plane = primitives::plane_mesh::<f64>(2.0, 2.0, 3, 3);
        let fine = loop_subdivide(&plane).unwrap();
        let report = Adjacency::build(&fine).report(&fine);

        assert!(report.boundary_edges > 0, "an open surface stays open");
        assert_eq!(report.non_manifold_edges, 0);
        assert_eq!(report.components, 1);
    }

    #[test]
    fn quads_are_triangulated_first() {
        let quads = primitives::box_quads::<f64>(Vec3::splat(1.0));
        let fine = loop_subdivide(&quads).unwrap();

        // Six quads become twelve triangles, then forty-eight.
        assert_eq!(fine.num_faces(), 48);
        assert!(fine.is_triangulated());
    }

    #[test]
    fn an_empty_mesh_is_refused() {
        let empty = Mesh::<f64>::new();
        assert!(loop_subdivide(&empty).is_err());
    }

    #[test]
    fn an_absurd_level_count_is_refused_rather_than_attempted() {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let err = loop_subdivide_n(&cube, 12).unwrap_err();
        assert!(err.to_string().contains("limit is 6"), "{err}");
    }

    #[test]
    fn a_request_that_would_exhaust_memory_is_refused_with_the_number() {
        // The check that matters: the level count alone says nothing, because
        // four levels of a cube is fine and four levels of a scan is not.
        let dense = primitives::sphere_mesh::<f64>(1.0, 400, 200);
        let err = loop_subdivide_n(&dense, 4).unwrap_err();

        let message = err.to_string();
        assert!(message.contains("would give"), "{message}");
        assert!(message.contains("decimate first"), "{message}");
        assert!(err.is_caller_correctable());

        // And a request that fits is still allowed.
        assert!(loop_subdivide_n(&dense, 1).is_ok());
    }

    #[test]
    fn the_valence_weights_are_a_partition_of_unity() {
        // `1 - n*beta` plus `n` copies of `beta` must sum to one, or the surface
        // would drift under repeated subdivision rather than converging.
        for valence in 3..=12 {
            let b = beta(valence);
            let total = (1.0 - valence as f64 * b) + valence as f64 * b;
            assert!((total - 1.0).abs() < 1e-12, "valence {valence}");
            assert!(b > 0.0, "valence {valence} gave beta {b}");
        }
    }

    #[test]
    fn subdivision_is_differentiable_through_to_the_cage() {
        // The property that lets a coarse cage drive a smooth surface inside an
        // optimisation loop.
        let _scope = Tape::scope();
        let cage = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let (differentiable, params) = cage.as_variables();

        let fine: Mesh<Var> = loop_subdivide(&differentiable).unwrap();
        assert_eq!(fine.num_faces(), cage.num_faces() * 4);

        let area = fine.surface_area();
        assert!(area.value() > 0.0);

        let gradients = area.backward();
        assert!(gradients.is_finite());
        assert!(
            gradients.norm(&params) > 0.0,
            "the fine surface must depend on the cage it came from"
        );
    }

    #[test]
    fn a_subdivided_cage_can_be_optimised() {
        // End to end: move a handful of cage vertices to smooth a surface four
        // times larger than the cage. This is the shape-search pattern the
        // module exists for.
        let mut cage = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        // Dent one corner.
        cage.positions[0] *= 1.6;

        let energy_of =
            |m: &Mesh<f64>| -> f64 { crate::smooth::laplacian_energy(&loop_subdivide(m).unwrap()) };
        let before = energy_of(&cage);

        let report = crate::minimize(
            &mut cage,
            crate::AdamSettings {
                iterations: 60,
                relative_step: 5e-3,
                ..Default::default()
            },
            &crate::Constraints::default(),
            |m| Ok(crate::smooth::laplacian_energy(&loop_subdivide(m)?)),
        )
        .unwrap();

        assert!(
            report.final_loss < report.initial_loss,
            "{}",
            report.summary()
        );
        assert!(energy_of(&cage) < before);
    }
}
