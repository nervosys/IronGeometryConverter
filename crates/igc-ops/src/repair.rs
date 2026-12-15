//! Making imported geometry usable.
//!
//! ## Why this is a separate stage and not done on import
//!
//! Because "usable" depends entirely on what comes next. A renderer wants
//! triangles and does not care about duplicate vertices. A slicer needs
//! watertightness and will accept welding that a CAD comparison would call
//! destructive. An FEA mesher needs consistent orientation and no degenerate
//! elements. A file that is perfect for one is unusable for the next.
//!
//! So repairs are explicit, individually invocable, and each reports what it
//! actually changed. An importer that silently welded vertices would make two
//! models that differ only in tessellation compare equal, and there would be no
//! way to find out why.
//!
//! ## Every operation reports its effect
//!
//! Each returns a count rather than nothing. That is what lets the agent
//! interface say "welded 1,284 vertices" instead of "done", and what lets a
//! pipeline assert that a repair it expected to be a no-op really was one.

use igc_core::{IronError, Result, Tolerance, Vec3};
use igc_geom::attribute::Domain;
use igc_geom::{Adjacency, Mesh};
use std::collections::HashMap;

/// Merge vertices that coincide to within `tolerance`.
///
/// Returns how many vertices were removed.
///
/// ## The algorithm, and why not a simple grid
///
/// Points are bucketed on a grid of cells wider than the tolerance, then each
/// point is compared against its own cell and the 26 neighbours. Hashing alone
/// would miss pairs that straddle a cell boundary — two points a nanometre apart
/// either side of a cell wall land in different buckets — and that failure is
/// silent: the mesh looks welded except along invisible planes, where it is
/// still cracked. Checking neighbours costs 27 lookups and removes the failure
/// mode entirely.
///
/// ## What welding destroys
///
/// Per-corner attributes are preserved, per-vertex attributes are taken from the
/// first vertex of each merged group. That is a real choice: welding two
/// vertices with different normals keeps one of them. Meshes with hard edges
/// encoded as split vertices will lose those edges, which is why welding is
/// opt-in rather than part of every import.
pub fn weld_vertices<S: igc_autodiff::Scalar>(mesh: &mut Mesh<S>, tolerance: f64) -> Result<usize> {
    // Written as an explicit finite check rather than `!(tolerance >= 0.0)`,
    // which rejects NaN by accident of the negation and reads as a typo.
    if !tolerance.is_finite() || tolerance < 0.0 {
        return Err(IronError::invalid_parameter(
            "tolerance",
            format!("must be a non-negative distance, got {tolerance}"),
        ));
    }
    if mesh.num_vertices() == 0 {
        return Ok(0);
    }

    let cell = (tolerance * 2.0).max(f64::MIN_POSITIVE);
    let tolerance_squared = tolerance * tolerance;
    let key = |p: Vec3<S>| {
        [
            (p.x().value() / cell).floor() as i64,
            (p.y().value() / cell).floor() as i64,
            (p.z().value() / cell).floor() as i64,
        ]
    };

    let mut buckets: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    // Where each old vertex ends up.
    let mut representative = vec![u32::MAX; mesh.num_vertices()];
    // Which old vertices are kept, in order.
    let mut keep: Vec<usize> = Vec::new();

    for (i, p) in mesh.positions.iter().enumerate() {
        let base = key(*p);
        let mut found = None;

        'search: for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let neighbour = [base[0] + dx, base[1] + dy, base[2] + dz];
                    let Some(bucket) = buckets.get(&neighbour) else {
                        continue;
                    };
                    for candidate in bucket {
                        let d = (mesh.positions[*candidate as usize] - *p)
                            .length_squared()
                            .value();
                        if d <= tolerance_squared {
                            found = Some(representative[*candidate as usize]);
                            break 'search;
                        }
                    }
                }
            }
        }

        match found {
            Some(existing) => representative[i] = existing,
            None => {
                representative[i] = keep.len() as u32;
                buckets.entry(base).or_default().push(i as u32);
                keep.push(i);
            }
        }
    }

    let removed = mesh.num_vertices() - keep.len();
    if removed == 0 {
        return Ok(0);
    }

    mesh.positions = keep.iter().map(|i| mesh.positions[*i]).collect();
    for index in &mut mesh.indices {
        *index = representative[*index as usize];
    }
    mesh.attributes.permute_domain(Domain::Vertex, &keep);
    Ok(removed)
}

/// Drop faces with zero area or a repeated corner.
///
/// Returns how many faces were removed.
///
/// Degenerate faces are the most common cause of NaN in everything downstream:
/// their normal is undefined, so normalising it produces NaN, which then
/// propagates into vertex normals, tangent frames and — in a differentiable
/// pipeline — into the gradient of every vertex that touches them.
pub fn remove_degenerate_faces<S: igc_autodiff::Scalar>(
    mesh: &mut Mesh<S>,
    area_tolerance: f64,
) -> Result<usize> {
    let offsets = mesh.explicit_offsets();
    let mut indices = Vec::with_capacity(mesh.indices.len());
    let mut sizes = Vec::new();
    let mut corner_map = Vec::new();
    let mut face_map = Vec::new();

    // The face index is the subject here, not a way of reaching one container:
    // it addresses `offsets`, `mesh.face`, `mesh.face_area` and the `face_map`
    // that records which original face survived. Iterating one of those and
    // enumerating would hide that.
    #[allow(clippy::needless_range_loop)]
    for f in 0..mesh.num_faces() {
        let start = offsets[f] as usize;
        let corners = mesh.face(f);

        // A repeated corner makes the face degenerate regardless of area.
        let mut unique = corners.to_vec();
        unique.sort_unstable();
        unique.dedup();
        let repeated = unique.len() != corners.len();

        if repeated || mesh.face_area(f).value() <= area_tolerance {
            continue;
        }

        for (k, corner) in corners.iter().enumerate() {
            indices.push(*corner);
            corner_map.push(start + k);
        }
        sizes.push(corners.len() as u32);
        face_map.push(f);
    }

    let removed = mesh.num_faces() - sizes.len();
    if removed == 0 {
        return Ok(0);
    }

    let all_triangles = sizes.iter().all(|s| *s == 3);
    mesh.indices = indices;
    mesh.face_offsets = if all_triangles {
        None
    } else {
        let mut offsets = Vec::with_capacity(sizes.len() + 1);
        let mut running = 0u32;
        for s in &sizes {
            offsets.push(running);
            running += s;
        }
        offsets.push(running);
        Some(offsets)
    };
    mesh.attributes.permute_domain(Domain::Corner, &corner_map);
    mesh.attributes.permute_domain(Domain::Face, &face_map);
    Ok(removed)
}

/// Drop vertices no face refers to.
///
/// Returns how many were removed. Common after welding, after deleting faces,
/// and in files exported by tools that write their whole vertex pool regardless
/// of what is used.
pub fn remove_unused_vertices<S: igc_autodiff::Scalar>(mesh: &mut Mesh<S>) -> usize {
    let mut used = vec![false; mesh.num_vertices()];
    for i in &mesh.indices {
        if let Some(flag) = used.get_mut(*i as usize) {
            *flag = true;
        }
    }
    let keep: Vec<usize> = used
        .iter()
        .enumerate()
        .filter(|(_, u)| **u)
        .map(|(i, _)| i)
        .collect();

    let removed = mesh.num_vertices() - keep.len();
    if removed > 0 {
        mesh.remap_vertices(&keep);
    }
    removed
}

/// Make every face agree with its neighbours about which side is outside.
///
/// Returns how many faces were flipped.
///
/// Works by flood fill across shared edges: two faces sharing an edge are
/// consistent when they traverse it in *opposite* directions. Each connected
/// component is oriented independently, seeded from its first face — so this
/// makes a mesh consistent, not necessarily outward-facing. See
/// [`orient_outward`] for the second half.
///
/// A non-orientable surface — a Möbius strip, or a non-manifold junction —
/// cannot be made consistent, and the function says so rather than looping.
pub fn unify_winding<S: igc_autodiff::Scalar>(mesh: &mut Mesh<S>) -> Result<usize> {
    let adjacency = Adjacency::build(mesh);
    let face_count = mesh.num_faces();
    if face_count == 0 {
        return Ok(0);
    }

    // For each edge, which faces use it and in which direction.
    let mut neighbours: Vec<Vec<(u32, bool)>> = vec![Vec::new(); face_count];
    for (_, uses) in adjacency.edges() {
        if uses.len() != 2 {
            continue;
        }
        let (a, b) = (uses[0], uses[1]);
        // `same` means both traverse the edge the same way, so one must flip.
        let same = a.forward == b.forward;
        neighbours[a.face as usize].push((b.face, same));
        neighbours[b.face as usize].push((a.face, same));
    }

    let mut flip = vec![None; face_count];
    let mut conflicts = 0usize;

    for seed in 0..face_count {
        if flip[seed].is_some() {
            continue;
        }
        flip[seed] = Some(false);
        let mut component = vec![seed];
        let mut stack = vec![seed];
        while let Some(f) = stack.pop() {
            let current = flip[f].unwrap();
            for (other, must_differ) in neighbours[f].clone() {
                let wanted = current ^ must_differ;
                match flip[other as usize] {
                    None => {
                        flip[other as usize] = Some(wanted);
                        component.push(other as usize);
                        stack.push(other as usize);
                    }
                    Some(existing) if existing != wanted => conflicts += 1,
                    Some(_) => {}
                }
            }
        }

        // The flood fill propagates outward from an arbitrary seed, so if that
        // seed happened to be one of the inverted faces every *other* face gets
        // flagged instead. Both assignments are equally consistent — they differ
        // only in which side of the surface is called outside — so take the one
        // that changes fewer faces. Without this, repairing one flipped triangle
        // in a cube reports eleven flips, and a reader trying to tell whether an
        // import was clean learns nothing.
        let flagged = component.iter().filter(|f| flip[**f] == Some(true)).count();
        if flagged * 2 > component.len() {
            for f in &component {
                flip[*f] = Some(!flip[*f].unwrap());
            }
        }
    }

    if conflicts > 0 {
        return Err(IronError::refused(format!(
            "the surface cannot be consistently oriented: {conflicts} edge(s) demand contradictory windings, which means it is non-orientable or non-manifold"
        )));
    }

    let to_flip: Vec<usize> = flip
        .iter()
        .enumerate()
        .filter(|(_, f)| f.unwrap_or(false))
        .map(|(i, _)| i)
        .collect();

    for f in &to_flip {
        reverse_face(mesh, *f);
    }
    Ok(to_flip.len())
}

/// Reverse one face's winding in place.
fn reverse_face<S: igc_autodiff::Scalar>(mesh: &mut Mesh<S>, face: usize) {
    let start = mesh.face_corner_start(face);
    let n = mesh.face(face).len();
    // Corner 0 is held fixed and the rest reversed, matching
    // `Mesh::reverse_winding` so the two agree about what a face's first corner
    // is.
    mesh.indices[start + 1..start + n].reverse();
}

/// Flip a closed mesh so its faces point outward.
///
/// Returns whether anything was flipped. Decided by the sign of the enclosed
/// volume, which is negative exactly when the surface is inside-out — the
/// defect that makes an STL render black and a physics body behave as though it
/// were a hole in space.
///
/// Refuses on an open mesh, where the enclosed volume is not defined and the
/// sign would be an artefact of where the origin happens to be.
pub fn orient_outward<S: igc_autodiff::Scalar>(mesh: &mut Mesh<S>) -> Result<bool> {
    let boundary = Adjacency::build(mesh).boundary_edge_count();
    if boundary > 0 {
        return Err(IronError::precondition(
            "orient_outward",
            "a closed mesh, since an open one encloses no volume to take the sign of",
            format!("{boundary} boundary edge(s)"),
        ));
    }
    if mesh.signed_volume().value() < 0.0 {
        mesh.reverse_winding();
        return Ok(true);
    }
    Ok(false)
}

/// Split a mesh into one mesh per connected component.
///
/// The operation that turns a multi-body STL — which is one mesh as far as the
/// file is concerned — into the separate parts an assembly actually contains.
pub fn split_components<S: igc_autodiff::Scalar>(mesh: &Mesh<S>) -> Vec<Mesh<S>> {
    let components = Adjacency::build(mesh).face_components(mesh);
    let count = components
        .iter()
        .copied()
        .max()
        .map_or(0, |m| m as usize + 1);
    if count <= 1 {
        return vec![mesh.clone()];
    }

    (0..count)
        .map(|c| {
            let faces: Vec<usize> = components
                .iter()
                .enumerate()
                .filter(|(_, k)| **k == c as u32)
                .map(|(f, _)| f)
                .collect();

            let mut remap: HashMap<u32, u32> = HashMap::new();
            let mut positions = Vec::new();
            let mut indices = Vec::new();
            let mut sizes = Vec::new();

            for f in faces {
                let corners = mesh.face(f);
                sizes.push(corners.len() as u32);
                for i in corners {
                    let local = *remap.entry(*i).or_insert_with(|| {
                        positions.push(mesh.position(*i));
                        (positions.len() - 1) as u32
                    });
                    indices.push(local);
                }
            }

            let mut out = if sizes.iter().all(|s| *s == 3) {
                Mesh::from_triangles(positions, indices)
            } else {
                Mesh::from_polygons(positions, indices, &sizes)
            };
            out.name = format!("{}_part{}", mesh.name, c);
            out
        })
        .collect()
}

/// Everything a repair pass did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RepairReport {
    pub welded_vertices: usize,
    pub removed_faces: usize,
    pub removed_vertices: usize,
    pub flipped_faces: usize,
    pub reversed_whole_mesh: bool,
}

impl RepairReport {
    pub fn changed_anything(&self) -> bool {
        self.welded_vertices > 0
            || self.removed_faces > 0
            || self.removed_vertices > 0
            || self.flipped_faces > 0
            || self.reversed_whole_mesh
    }

    pub fn summary(&self) -> String {
        if !self.changed_anything() {
            return "nothing needed repair".to_string();
        }
        let mut parts = Vec::new();
        if self.welded_vertices > 0 {
            parts.push(format!("welded {} vertices", self.welded_vertices));
        }
        if self.removed_faces > 0 {
            parts.push(format!("dropped {} degenerate faces", self.removed_faces));
        }
        if self.removed_vertices > 0 {
            parts.push(format!("dropped {} unused vertices", self.removed_vertices));
        }
        if self.flipped_faces > 0 {
            parts.push(format!("flipped {} faces", self.flipped_faces));
        }
        if self.reversed_whole_mesh {
            parts.push("reversed the whole mesh to face outward".to_string());
        }
        parts.join(", ")
    }
}

/// The standard repair sequence, in the order that works.
///
/// Order is not arbitrary. Welding first, because degenerate-face detection
/// depends on vertices that should be the same actually being the same —
/// running it the other way round leaves cracks whose faces are not yet
/// degenerate. Orientation last, because it needs a closed mesh, which is what
/// welding and degenerate removal produce.
pub fn repair<S: igc_autodiff::Scalar>(
    mesh: &mut Mesh<S>,
    tolerance: Tolerance,
) -> Result<RepairReport> {
    let mut report = RepairReport {
        welded_vertices: weld_vertices(mesh, tolerance.linear)?,
        ..Default::default()
    };
    report.removed_faces = remove_degenerate_faces(mesh, tolerance.linear_squared())?;
    report.removed_vertices = remove_unused_vertices(mesh);

    // Orientation is best-effort: a non-orientable or open mesh is a legitimate
    // thing to hold, and refusing the whole repair because of it would leave the
    // caller with nothing.
    if let Ok(flipped) = unify_winding(mesh) {
        report.flipped_faces = flipped;
    }
    if let Ok(reversed) = orient_outward(mesh) {
        report.reversed_whole_mesh = reversed;
    }
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_geom::primitives;

    /// A cube whose six faces are built from 24 unshared vertices, as an STL
    /// would give it.
    fn unwelded_cube() -> Mesh<f64> {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let mut positions = Vec::new();
        let mut indices = Vec::new();
        for f in 0..cube.num_faces() {
            for i in cube.face(f) {
                positions.push(cube.position(*i));
                indices.push((positions.len() - 1) as u32);
            }
        }
        Mesh::from_triangles(positions, indices)
    }

    #[test]
    fn welding_reconstructs_shared_vertices() {
        let mut mesh = unwelded_cube();
        assert_eq!(mesh.num_vertices(), 36);
        assert!(
            !Adjacency::build(&mesh).is_closed(),
            "unwelded is not closed"
        );

        let removed = weld_vertices(&mut mesh, 1e-9).unwrap();

        assert_eq!(removed, 28);
        assert_eq!(mesh.num_vertices(), 8);
        mesh.validate().unwrap();
        assert!(Adjacency::build(&mesh).is_watertight());
        assert!((mesh.volume().unwrap() - 8.0).abs() < 1e-12);
    }

    #[test]
    fn welding_finds_pairs_that_straddle_a_grid_cell_boundary() {
        // The bug a plain spatial hash has: two points either side of a cell
        // wall, well within tolerance, landing in different buckets.
        let tolerance = 0.1;
        let cell = tolerance * 2.0;
        let mut mesh = Mesh::<f64>::from_triangles(
            vec![
                Vec3::new(cell - 1e-6, 0.0, 0.0),
                Vec3::new(cell + 1e-6, 0.0, 0.0),
                Vec3::new(0.0, 5.0, 0.0),
                Vec3::new(0.0, 0.0, 5.0),
            ],
            vec![0, 2, 3, 1, 2, 3],
        );

        assert_eq!(weld_vertices(&mut mesh, tolerance).unwrap(), 1);
        assert_eq!(mesh.num_vertices(), 3);
    }

    #[test]
    fn welding_leaves_a_clean_mesh_alone() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        assert_eq!(weld_vertices(&mut cube, 1e-9).unwrap(), 0);
        assert_eq!(cube.num_vertices(), 8);
    }

    #[test]
    fn a_negative_tolerance_is_refused() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        assert!(weld_vertices(&mut cube, -1.0).is_err());
    }

    #[test]
    fn degenerate_faces_are_removed_and_normals_stay_finite() {
        let mut mesh = Mesh::<f64>::from_triangles(
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(2.0, 0.0, 0.0),
            ],
            vec![
                0, 1, 2, // fine
                0, 1, 1, // repeated corner
                0, 1, 3, // collinear, zero area
            ],
        );

        assert_eq!(remove_degenerate_faces(&mut mesh, 1e-12).unwrap(), 2);
        assert_eq!(mesh.num_faces(), 1);

        mesh.compute_vertex_normals();
        let normals = mesh.attributes.vec3("normal").unwrap();
        assert!(normals.iter().all(|n| n.is_finite()));
    }

    #[test]
    fn unused_vertices_are_dropped() {
        let mut mesh = Mesh::<f64>::from_triangles(
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(9.0, 9.0, 9.0), // referenced by nothing
            ],
            vec![0, 1, 2],
        );
        assert_eq!(remove_unused_vertices(&mut mesh), 1);
        assert_eq!(mesh.num_vertices(), 3);
        mesh.validate().unwrap();
    }

    #[test]
    fn one_flipped_face_is_brought_back_into_line() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        cube.indices.swap(0, 1);
        assert!(
            !Adjacency::build(&cube)
                .inconsistently_wound_edges()
                .is_empty()
        );

        let flipped = unify_winding(&mut cube).unwrap();

        assert_eq!(flipped, 1);
        assert!(Adjacency::build(&cube).is_watertight());
        assert!((cube.volume().unwrap().abs() - 8.0).abs() < 1e-12);
    }

    #[test]
    fn a_consistently_wound_mesh_needs_no_flips() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        assert_eq!(unify_winding(&mut cube).unwrap(), 0);
    }

    #[test]
    fn an_inside_out_solid_is_turned_the_right_way_round() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        cube.reverse_winding();
        assert!(cube.signed_volume() < 0.0);

        assert!(orient_outward(&mut cube).unwrap());
        assert!(cube.signed_volume() > 0.0);
        // And is a no-op the second time.
        assert!(!orient_outward(&mut cube).unwrap());
    }

    #[test]
    fn orienting_an_open_mesh_is_refused_with_a_reason() {
        let mut plane = primitives::plane_mesh::<f64>(1.0, 1.0, 2, 2);
        let err = orient_outward(&mut plane).unwrap_err();
        assert!(err.to_string().contains("boundary edge"), "{err}");
        assert!(err.is_caller_correctable());
    }

    #[test]
    fn splitting_recovers_the_parts_of_a_multi_body_mesh() {
        let mut combined = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let mut second = primitives::sphere_mesh::<f64>(1.0, 12, 6);
        for p in &mut second.positions {
            *p += Vec3::new(20.0, 0.0, 0.0);
        }
        combined.append(&second);

        let parts = split_components(&combined);

        assert_eq!(parts.len(), 2);
        for part in &parts {
            part.validate().unwrap();
            assert!(Adjacency::build(part).is_watertight());
        }
        assert_eq!(
            parts.iter().map(Mesh::num_faces).sum::<usize>(),
            combined.num_faces()
        );
    }

    #[test]
    fn splitting_a_single_body_returns_it_unchanged() {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let parts = split_components(&cube);
        assert_eq!(parts.len(), 1);
        assert_eq!(parts[0].num_faces(), cube.num_faces());
    }

    #[test]
    fn the_standard_sequence_turns_an_stl_style_mesh_into_a_solid() {
        let mut mesh = unwelded_cube();
        mesh.reverse_winding();

        let report = repair(&mut mesh, Tolerance::for_size(2.0)).unwrap();

        assert!(report.changed_anything());
        assert!(report.welded_vertices > 0);
        assert!(report.summary().contains("welded"), "{}", report.summary());

        mesh.validate().unwrap();
        assert!(Adjacency::build(&mesh).is_watertight());
        assert!((mesh.volume().unwrap() - 8.0).abs() < 1e-9);
    }

    #[test]
    fn repairing_clean_geometry_reports_no_change() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let report = repair(&mut cube, Tolerance::for_size(2.0)).unwrap();
        assert!(!report.changed_anything());
        assert_eq!(report.summary(), "nothing needed repair");
    }
}
