//! Reducing face count: quadric-error decimation and vertex clustering.
//!
//! ## Two algorithms, for two different jobs
//!
//! **Quadric error decimation** collapses edges one at a time, cheapest first,
//! where "cheapest" means the collapse that moves the surface least. It gives
//! the best shape for a given budget and it preserves sharp features, because a
//! vertex where several planes meet has a quadric that resists being moved off
//! any of them. It is `O(n log n)` and it needs the whole mesh.
//!
//! **Vertex clustering** snaps every vertex to a grid and merges the ones that
//! land together. The result is visibly worse, and it is `O(n)`, single-pass,
//! and needs no connectivity at all — so it is what builds a level-of-detail
//! pyramid over a model too large to hold, one tile at a time.
//!
//! Both are here because the streaming story needs the second and the quality
//! story needs the first, and a library that offers only one leaves the other
//! job to be done badly elsewhere.
//!
//! ## Why these are `f64` rather than generic
//!
//! Every other operation in this crate is generic over the scalar type. These
//! two are not, and the reason is worth stating: they change the *topology*.
//! The number of faces in the output depends on the values of the input, so the
//! sequence of operations recorded on a tape would differ between otherwise
//! identical calls, and the derivative of "which vertices survived" is zero
//! almost everywhere and undefined at the collapses.
//!
//! Decimation is therefore something you do to a mesh *before* optimising it,
//! not inside the loop. [`crate::optimize`] then moves the surviving vertices,
//! and that part is differentiable.

use iron_core::{IronError, Mat3, Result, Vec3};
use iron_geom::{Adjacency, Mesh};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

/// The error quadric of a vertex: the summed squared distance to the planes of
/// the faces that meet there.
///
/// Stored as `Q(v) = vᵀAv + 2b·v + c` rather than as a 4x4 homogeneous matrix.
/// The two are equivalent; this form makes the minimiser fall out as
/// `A v = -b`, which is a 3x3 solve rather than a 4x4 one with a row that is
/// known in advance.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Quadric {
    a: Mat3<f64>,
    b: Vec3<f64>,
    c: f64,
}

impl Quadric {
    fn zero() -> Self {
        Self {
            a: Mat3::zero(),
            b: Vec3::zero(),
            c: 0.0,
        }
    }

    /// The quadric of the plane through `point` with unit normal `normal`.
    fn from_plane(normal: Vec3<f64>, point: Vec3<f64>) -> Self {
        let d = -normal.dot(point);
        Self {
            a: Mat3::outer(normal, normal),
            b: normal * d,
            c: d * d,
        }
    }

    fn add(self, other: Self) -> Self {
        Self {
            a: self.a + other.a,
            b: self.b + other.b,
            c: self.c + other.c,
        }
    }

    /// The squared distance from `v` to the planes this quadric summarises.
    fn error(&self, v: Vec3<f64>) -> f64 {
        // Clamped at zero: the value is a sum of squares and can only go
        // negative through rounding, and a negative "distance" would sort to
        // the front of the queue and be collapsed first.
        (v.dot(self.a.transform(v)) + 2.0 * self.b.dot(v) + self.c).max(0.0)
    }

    /// Where this quadric is smallest, if it has a unique minimum.
    fn minimiser(&self) -> Option<Vec3<f64>> {
        // Singular whenever the planes are parallel or collinear — a vertex in
        // the middle of a flat region, which is exactly the common case. The
        // caller falls back to a point on the edge, which is correct there.
        self.a
            .try_inverse(1e-12)
            .map(|inverse| -inverse.transform(self.b))
    }
}

/// One candidate edge collapse, ordered by cost.
#[derive(Debug, Clone, Copy)]
struct Candidate {
    /// What the queue orders by: surface error plus any boundary penalty.
    cost: f64,
    /// Surface error alone, with the boundary penalty excluded.
    ///
    /// Reported rather than `cost`, because the boundary penalty is an
    /// artificial constraint weight and not a distance. Mixing the two would
    /// make the reported "deviation" of a perfectly flat simplification
    /// enormous, which tells a reader nothing.
    surface_error: f64,
    a: u32,
    b: u32,
    target: Vec3<f64>,
    /// The version of each endpoint when this was queued.
    ///
    /// Collapsing an edge changes the cost of every edge around it. Rather than
    /// find and update those in the queue — which needs a heap that supports
    /// decrease-key — a new entry is pushed and the stale one is discarded when
    /// it surfaces. That is the standard trade: a slightly larger queue for a
    /// much simpler one.
    versions: (u32, u32),
}

impl PartialEq for Candidate {
    fn eq(&self, other: &Self) -> bool {
        self.cost == other.cost
    }
}
impl Eq for Candidate {}

impl Ord for Candidate {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reversed, because `BinaryHeap` is a max-heap and the cheapest
        // collapse is wanted first. NaN sorts last rather than panicking; a NaN
        // cost means a degenerate face, and those should be collapsed last if
        // at all.
        other.cost.partial_cmp(&self.cost).unwrap_or(Ordering::Less)
    }
}

impl PartialOrd for Candidate {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// What a decimation run did.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DecimationReport {
    pub faces_before: usize,
    pub faces_after: usize,
    /// The largest quadric error accepted, in squared model units.
    ///
    /// The honest measure of how far the surface was allowed to move. A run that
    /// hit its face target with a tiny maximum error simplified something that
    /// was over-tessellated; one with a large error changed the shape.
    pub worst_error: f64,
    /// Collapses that were rejected because they would have flipped a face.
    pub rejected_flips: usize,
}

impl DecimationReport {
    pub fn ratio(&self) -> f64 {
        if self.faces_before == 0 {
            return 1.0;
        }
        self.faces_after as f64 / self.faces_before as f64
    }

    pub fn summary(&self) -> String {
        format!(
            "{} -> {} faces ({:.1}%), worst deviation {:.3e}; {} collapse(s) rejected to avoid folding the surface",
            self.faces_before,
            self.faces_after,
            self.ratio() * 100.0,
            self.worst_error.sqrt(),
            self.rejected_flips
        )
    }
}

/// Reduce a mesh to approximately `target_faces` by collapsing edges.
///
/// Returns what it achieved, which may be short of the target: a collapse that
/// would fold the surface over itself is rejected, and a mesh can run out of
/// legal collapses before it runs out of faces.
pub fn quadric_decimate(mesh: &mut Mesh<f64>, target_faces: usize) -> Result<DecimationReport> {
    let mut work = mesh.triangulated();
    let faces_before = work.num_faces();
    if target_faces == 0 {
        return Err(IronError::invalid_parameter(
            "target_faces",
            "must be at least 1; a mesh with no faces is not a simplification of one",
        ));
    }
    if faces_before <= target_faces {
        return Ok(DecimationReport {
            faces_before,
            faces_after: faces_before,
            worst_error: 0.0,
            rejected_flips: 0,
        });
    }

    let adjacency = Adjacency::build(&work);

    // A closed surface needs at least four faces to still be one. Without this
    // floor, asking for fewer collapses the solid to nothing and returns an
    // empty mesh — technically the requested face count, and useless.
    let floor = if adjacency.is_closed() { 4 } else { 1 };
    let target_faces = target_faces.max(floor);
    if faces_before <= target_faces {
        return Ok(DecimationReport {
            faces_before,
            faces_after: faces_before,
            worst_error: 0.0,
            rejected_flips: 0,
        });
    }

    // One quadric per vertex, summed over the planes of its faces, weighted by
    // area. Area weighting means a large flat face resists being moved more
    // than a sliver does, which is what stops decimation from eating the
    // features and leaving the noise.
    let mut quadrics = vec![Quadric::zero(); work.num_vertices()];
    for f in 0..work.num_faces() {
        let Some([a, b, c]) = work.triangle(f) else {
            continue;
        };
        let cross = (b - a).cross(c - a);
        let area = cross.length() * 0.5;
        let Some(normal) = cross.try_normalize(1e-20) else {
            continue;
        };
        let plane = Quadric::from_plane(normal, a);
        let weighted = Quadric {
            a: plane.a.scaled(area),
            b: plane.b * area,
            c: plane.c * area,
        };
        for index in work.face(f) {
            quadrics[*index as usize] = quadrics[*index as usize].add(weighted);
        }
    }

    // A copy holding only the surface planes, so the error that gets reported
    // is a real deviation rather than a deviation plus a constraint penalty.
    let mut surface_quadrics = quadrics.clone();

    // Boundary edges get an extra plane perpendicular to the surface, so the
    // outline of an open mesh is held in place. Without it decimation eats the
    // silhouette first, because a boundary vertex has fewer planes constraining
    // it than an interior one.
    for edge in adjacency.boundary_edges() {
        let (a, b) = (work.position(edge.a), work.position(edge.b));
        let along = b - a;
        // Any face using this edge gives a surface normal to cross with.
        let face_normal = adjacency
            .faces_around_vertex(edge.a)
            .iter()
            .find_map(|f| work.face_normal(*f as usize));
        let Some(surface) = face_normal else {
            continue;
        };
        let Some(perpendicular) = along.cross(surface).try_normalize(1e-20) else {
            continue;
        };
        // Heavily weighted: the boundary is a hard constraint, not a preference.
        let plane = Quadric::from_plane(perpendicular, a);
        let weight = along.length() * 1000.0;
        let weighted = Quadric {
            a: plane.a.scaled(weight),
            b: plane.b * weight,
            c: plane.c * weight,
        };
        quadrics[edge.a as usize] = quadrics[edge.a as usize].add(weighted);
        quadrics[edge.b as usize] = quadrics[edge.b as usize].add(weighted);
    }

    let mut version = vec![0u32; work.num_vertices()];
    // Where each vertex has been collapsed to; itself until it is collapsed.
    let mut representative: Vec<u32> = (0..work.num_vertices() as u32).collect();
    let mut alive = vec![true; work.num_vertices()];

    let mut incidence = Incidence::build(&work);
    let mut queue = BinaryHeap::new();
    for (edge, _) in adjacency.edges() {
        if let Some(candidate) = evaluate(
            &work,
            &quadrics,
            &surface_quadrics,
            &version,
            edge.a,
            edge.b,
        ) {
            queue.push(candidate);
        }
    }

    let mut faces_remaining = faces_before;
    let mut worst_error = 0.0f64;
    let mut rejected_flips = 0usize;

    while faces_remaining > target_faces {
        let Some(candidate) = queue.pop() else {
            // No legal collapse remains. Stopping short is the correct outcome
            // and the report says so.
            break;
        };

        let (a, b) = (candidate.a as usize, candidate.b as usize);
        if !alive[a] || !alive[b] {
            continue;
        }
        // A stale entry, queued before one of its endpoints moved.
        if (version[a], version[b]) != candidate.versions {
            continue;
        }

        if would_fold(
            &work,
            &representative,
            &incidence,
            candidate.a,
            candidate.b,
            candidate.target,
        ) {
            rejected_flips += 1;
            continue;
        }

        // Counted *before* the collapse map is updated. Afterwards `b` resolves
        // to `a`, so no face appears to contain both and the count is always
        // zero — which lets the loop run until the queue empties and consumes
        // the entire mesh.
        let vanishing =
            faces_using_both(&work, &representative, &incidence, candidate.a, candidate.b);

        // Collapse b into a, at the target position.
        work.positions[a] = candidate.target;
        alive[b] = false;
        representative[b] = candidate.a;
        quadrics[a] = quadrics[a].add(quadrics[b]);
        surface_quadrics[a] = surface_quadrics[a].add(surface_quadrics[b]);
        incidence.merge(candidate.a, candidate.b);
        version[a] = version[a].wrapping_add(1);
        worst_error = worst_error.max(candidate.surface_error);

        faces_remaining -= vanishing.min(faces_remaining);

        // Re-queue the edges around the surviving vertex, whose costs have
        // changed now that its quadric has grown.
        for neighbour in neighbours_of(&work, &representative, &incidence, candidate.a) {
            if neighbour != candidate.a
                && alive[neighbour as usize]
                && let Some(next) = evaluate(
                    &work,
                    &quadrics,
                    &surface_quadrics,
                    &version,
                    candidate.a,
                    neighbour,
                )
            {
                queue.push(next);
            }
        }
    }

    // Rebuild, dropping collapsed vertices and the faces that degenerated.
    rebuild(&mut work, &representative, &alive);
    let faces_after = work.num_faces();
    *mesh = work;

    Ok(DecimationReport {
        faces_before,
        faces_after,
        worst_error,
        rejected_flips,
    })
}

/// Cost and target position for collapsing `b` into `a`.
fn evaluate(
    mesh: &Mesh<f64>,
    quadrics: &[Quadric],
    surface_quadrics: &[Quadric],
    version: &[u32],
    a: u32,
    b: u32,
) -> Option<Candidate> {
    let combined = quadrics.get(a as usize)?.add(*quadrics.get(b as usize)?);
    let (pa, pb) = (mesh.position(a), mesh.position(b));
    let midpoint = (pa + pb) * 0.5;

    // Candidate positions: the quadric's own minimum, and the three obvious
    // points on the edge.
    //
    // The minimum is *always* compared against the others rather than taken
    // when it exists. A quadric that is rank-deficient in exact arithmetic —
    // which is every vertex in a flat region — is merely very ill-conditioned
    // in floating point, so it inverts "successfully" and returns a point far
    // outside the mesh. Bounding it to the edge's own neighbourhood and then
    // picking whichever candidate actually scores best removes that failure
    // without discarding the genuine minima.
    let reach = (pb - pa).length().max(1e-12) * 4.0;
    let mut candidates = [pa, pb, midpoint, midpoint];
    if let Some(v) = combined.minimiser()
        && v.is_finite()
        && (v - midpoint).length() <= reach
    {
        candidates[3] = v;
    }

    let target = candidates
        .into_iter()
        .min_by(|x, y| {
            combined
                .error(*x)
                .partial_cmp(&combined.error(*y))
                .unwrap_or(Ordering::Equal)
        })
        .unwrap_or(midpoint);

    let surface = surface_quadrics
        .get(a as usize)?
        .add(*surface_quadrics.get(b as usize)?);

    Some(Candidate {
        cost: combined.error(target),
        surface_error: surface.error(target),
        a,
        b,
        target,
        versions: (version[a as usize], version[b as usize]),
    })
}

/// Which faces touch each vertex, maintained across collapses.
///
/// Without this the three neighbourhood queries below each scan every face,
/// once per collapse — `O(F²)` overall, which on a quarter-million-face mesh is
/// not slow but effectively a hang. Keeping incidence explicit makes each
/// collapse cost the size of its own neighbourhood, which is what the algorithm
/// is supposed to be.
struct Incidence {
    faces: Vec<Vec<u32>>,
}

impl Incidence {
    fn build(mesh: &Mesh<f64>) -> Self {
        let mut faces = vec![Vec::new(); mesh.num_vertices()];
        for f in 0..mesh.num_faces() {
            for corner in mesh.face(f) {
                faces[*corner as usize].push(f as u32);
            }
        }
        Self { faces }
    }

    fn around(&self, vertex: u32) -> &[u32] {
        self.faces
            .get(vertex as usize)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }

    /// Move `b`'s faces onto `a`, so the survivor owns the merged neighbourhood.
    fn merge(&mut self, a: u32, b: u32) {
        let moved = std::mem::take(&mut self.faces[b as usize]);
        let target = &mut self.faces[a as usize];
        for face in moved {
            if !target.contains(&face) {
                target.push(face);
            }
        }
    }
}

/// Follow the collapse chain to a vertex's current representative.
fn resolve(representative: &[u32], mut index: u32) -> u32 {
    // Bounded rather than recursive: a corrupted chain would otherwise loop.
    for _ in 0..representative.len() {
        let next = representative[index as usize];
        if next == index {
            return index;
        }
        index = next;
    }
    index
}

/// The distinct vertices currently joined to `vertex` by a face.
fn neighbours_of(
    mesh: &Mesh<f64>,
    representative: &[u32],
    incidence: &Incidence,
    vertex: u32,
) -> Vec<u32> {
    let mut out = Vec::new();
    for f in incidence.around(vertex) {
        for corner in mesh.face(*f as usize) {
            let resolved = resolve(representative, *corner);
            if resolved != vertex && !out.contains(&resolved) {
                out.push(resolved);
            }
        }
    }
    out
}

/// How many *live* faces use both endpoints, and so vanish when they merge.
///
/// Liveness matters: a face killed by an earlier collapse still appears in the
/// index buffer, and counting it again makes the running face total fall faster
/// than the mesh actually shrinks — so the loop stops well above its target.
fn faces_using_both(
    mesh: &Mesh<f64>,
    representative: &[u32],
    incidence: &Incidence,
    a: u32,
    b: u32,
) -> usize {
    // Only the faces around `a` can use both, so only those are examined.
    incidence
        .around(a)
        .iter()
        .filter(|f| {
            let corners: Vec<u32> = mesh
                .face(**f as usize)
                .iter()
                .map(|i| resolve(representative, *i))
                .collect();
            let mut distinct = corners.clone();
            distinct.sort_unstable();
            distinct.dedup();
            distinct.len() == corners.len() && corners.contains(&a) && corners.contains(&b)
        })
        .count()
}

/// Whether moving `a` to `target` and merging `b` into it would flip a face.
///
/// The check that keeps decimation from folding a surface over itself. A
/// collapse that reverses a neighbouring face's normal produces a
/// self-intersection that is invisible in a wireframe and fatal to anything
/// that needs an inside and an outside.
fn would_fold(
    mesh: &Mesh<f64>,
    representative: &[u32],
    incidence: &Incidence,
    a: u32,
    b: u32,
    target: Vec3<f64>,
) -> bool {
    // Only faces touching one of the two endpoints can change shape.
    let mut candidates = incidence.around(a).to_vec();
    candidates.extend_from_slice(incidence.around(b));
    candidates.sort_unstable();
    candidates.dedup();

    for f in candidates {
        let f = f as usize;
        let corners: Vec<u32> = mesh
            .face(f)
            .iter()
            .map(|i| resolve(representative, *i))
            .collect();
        if corners.len() != 3 {
            continue;
        }
        let touches_a = corners.contains(&a);
        let touches_b = corners.contains(&b);
        if !touches_a && !touches_b {
            continue;
        }
        // Faces that use both vanish in the collapse, so their orientation
        // afterwards is meaningless.
        if touches_a && touches_b {
            continue;
        }

        let before: Vec<Vec3<f64>> = corners.iter().map(|i| mesh.position(*i)).collect();
        let after: Vec<Vec3<f64>> = corners
            .iter()
            .map(|i| {
                if *i == a || *i == b {
                    target
                } else {
                    mesh.position(*i)
                }
            })
            .collect();

        let normal_before = (before[1] - before[0]).cross(before[2] - before[0]);
        let normal_after = (after[1] - after[0]).cross(after[2] - after[0]);

        // A face that was already degenerate cannot be judged, so it is left
        // alone rather than counted as a fold.
        if normal_before.length_squared() < 1e-24 {
            continue;
        }
        if normal_after.length_squared() < 1e-24 || normal_before.dot(normal_after) < 0.0 {
            return true;
        }
    }
    false
}

/// Rebuild the mesh from the surviving vertices.
fn rebuild(mesh: &mut Mesh<f64>, representative: &[u32], alive: &[bool]) {
    let mut remap = vec![u32::MAX; mesh.num_vertices()];
    let mut positions = Vec::new();
    for (index, keep) in alive.iter().enumerate() {
        if *keep {
            remap[index] = positions.len() as u32;
            positions.push(mesh.positions[index]);
        }
    }

    let mut indices = Vec::new();
    for f in 0..mesh.num_faces() {
        let corners: Vec<u32> = mesh
            .face(f)
            .iter()
            .map(|i| remap[resolve(representative, *i) as usize])
            .collect();
        // A face whose corners are no longer distinct has collapsed to a line.
        let mut unique = corners.clone();
        unique.sort_unstable();
        unique.dedup();
        if unique.len() == corners.len() && !corners.contains(&u32::MAX) {
            indices.extend_from_slice(&corners);
        }
    }

    mesh.positions = positions;
    mesh.indices = indices;
    mesh.face_offsets = None;
    // Attributes are dropped rather than remapped: a collapse merges two
    // vertices whose UVs and normals generally disagree, and inventing a value
    // for the survivor would produce a buffer that validates and lies.
    mesh.attributes = Default::default();
}

/// Reduce a mesh by snapping vertices to a grid.
///
/// `divisions` is the number of cells along the longest axis of the bounding
/// box. Each occupied cell becomes one vertex, at the average of the vertices
/// that landed in it.
///
/// Single-pass and connectivity-free, which is what makes it usable on a tile
/// of a model too large to hold. The cost is that it is indifferent to features:
/// a sharp edge running diagonally through a cell is rounded off, where quadric
/// decimation would have kept it.
pub fn cluster_decimate(mesh: &mut Mesh<f64>, divisions: usize) -> Result<DecimationReport> {
    if divisions == 0 {
        return Err(IronError::invalid_parameter(
            "divisions",
            "must be at least 1",
        ));
    }

    let faces_before = mesh.num_faces();
    let bounds = mesh.bounds();
    if bounds.is_empty() {
        return Ok(DecimationReport {
            faces_before,
            faces_after: faces_before,
            worst_error: 0.0,
            rejected_flips: 0,
        });
    }

    let cell = bounds.extents().max_component() / divisions as f64;
    if !cell.is_finite() || cell <= 0.0 {
        // A completely flat model in every axis: nothing to cluster.
        return Ok(DecimationReport {
            faces_before,
            faces_after: faces_before,
            worst_error: 0.0,
            rejected_flips: 0,
        });
    }

    let mut cells: HashMap<[i64; 3], u32> = HashMap::new();
    let mut accumulated: Vec<Vec3<f64>> = Vec::new();
    let mut counts: Vec<f64> = Vec::new();
    let mut remap = vec![0u32; mesh.num_vertices()];
    let mut worst_error = 0.0f64;

    for (index, position) in mesh.positions.iter().enumerate() {
        let key = [
            ((position.x() - bounds.min.x()) / cell).floor() as i64,
            ((position.y() - bounds.min.y()) / cell).floor() as i64,
            ((position.z() - bounds.min.z()) / cell).floor() as i64,
        ];
        let slot = *cells.entry(key).or_insert_with(|| {
            accumulated.push(Vec3::zero());
            counts.push(0.0);
            (accumulated.len() - 1) as u32
        });
        accumulated[slot as usize] += *position;
        counts[slot as usize] += 1.0;
        remap[index] = slot;
    }

    let positions: Vec<Vec3<f64>> = accumulated
        .iter()
        .zip(&counts)
        .map(|(sum, count)| *sum / *count)
        .collect();

    // How far the worst vertex moved, reported on the same squared scale as
    // quadric decimation so the two are comparable.
    for (index, position) in mesh.positions.iter().enumerate() {
        let moved = (positions[remap[index] as usize] - *position).length_squared();
        worst_error = worst_error.max(moved);
    }

    let mut indices = Vec::new();
    for f in 0..mesh.num_faces() {
        let corners: Vec<u32> = mesh.face(f).iter().map(|i| remap[*i as usize]).collect();
        let mut unique = corners.clone();
        unique.sort_unstable();
        unique.dedup();
        // Faces whose corners collapsed into the same cell have no area left.
        if unique.len() == corners.len() {
            indices.extend_from_slice(&corners);
        }
    }

    let triangles = mesh.is_triangulated();
    mesh.positions = positions;
    mesh.indices = indices;
    mesh.face_offsets = None;
    mesh.attributes = Default::default();
    if !triangles {
        *mesh = mesh.triangulated();
    }

    Ok(DecimationReport {
        faces_before,
        faces_after: mesh.num_faces(),
        worst_error,
        rejected_flips: 0,
    })
}

/// Build a level-of-detail pyramid by repeated clustering.
///
/// Level 0 is the input; each subsequent level halves the grid resolution, so
/// face count falls by roughly four each time. Returns the levels below the
/// original, coarsest last.
///
/// Clustering rather than quadric decimation, because a pyramid is built over
/// tiles of a model that does not fit in memory, and clustering needs neither
/// the whole mesh nor its connectivity.
pub fn lod_pyramid(
    mesh: &Mesh<f64>,
    levels: usize,
    base_divisions: usize,
) -> Result<Vec<Mesh<f64>>> {
    if base_divisions == 0 {
        return Err(IronError::invalid_parameter(
            "base_divisions",
            "must be at least 1",
        ));
    }

    let mut out = Vec::with_capacity(levels);
    let mut divisions = base_divisions;
    for _ in 0..levels {
        let mut level = mesh.clone();
        cluster_decimate(&mut level, divisions.max(1))?;
        out.push(level);
        divisions /= 2;
        if divisions == 0 {
            // Below one cell there is nothing left to coarsen.
            break;
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_geom::primitives;

    #[test]
    fn decimation_reaches_its_target_and_keeps_the_shape() {
        let mut sphere = primitives::sphere_mesh::<f64>(1.0, 32, 16);
        let before = sphere.surface_area();

        let report = quadric_decimate(&mut sphere, 200).unwrap();

        assert!(report.faces_after <= 220, "{}", report.summary());
        assert!(report.faces_after < report.faces_before);
        sphere.validate().unwrap();

        // The area should be close: a sphere simplified to 200 faces is still a
        // sphere, just a lumpier one.
        let after = sphere.surface_area();
        assert!(
            (after - before).abs() / before < 0.1,
            "area went {before} -> {after}"
        );
    }

    #[test]
    fn a_flat_region_decimates_almost_for_free() {
        // The property quadrics exist for: collapsing a vertex in the middle of
        // a plane moves the surface not at all, so the error stays at zero.
        let mut plane = primitives::plane_mesh::<f64>(10.0, 10.0, 12, 12);
        let report = quadric_decimate(&mut plane, 40).unwrap();

        assert!(report.faces_after < report.faces_before);
        assert!(
            report.worst_error < 1e-12,
            "flattening a plane should cost nothing, got {}",
            report.worst_error
        );
        plane.validate().unwrap();
    }

    #[test]
    fn a_target_above_the_current_count_is_a_no_op() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let report = quadric_decimate(&mut cube, 1000).unwrap();
        assert_eq!(report.faces_before, report.faces_after);
        assert_eq!(report.ratio(), 1.0);
    }

    #[test]
    fn a_zero_target_is_refused() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        assert!(quadric_decimate(&mut cube, 0).is_err());
    }

    #[test]
    fn decimation_does_not_fold_the_surface() {
        // Every surviving face must still face outward. A fold is invisible in
        // a wireframe and fatal to anything that needs an inside.
        let mut sphere = primitives::sphere_mesh::<f64>(1.0, 24, 12);
        let report = quadric_decimate(&mut sphere, 120).unwrap();

        sphere.validate().unwrap();
        for f in 0..sphere.num_faces() {
            let Some([a, b, c]) = sphere.triangle(f) else {
                continue;
            };
            let normal = (b - a).cross(c - a);
            let outward = (a + b + c) / 3.0;
            // On a sphere centred at the origin, an outward normal agrees with
            // the position.
            assert!(
                normal.dot(outward) > -1e-9,
                "face {f} folded: {}",
                report.summary()
            );
        }
    }

    #[test]
    fn the_report_states_how_far_the_surface_moved() {
        let mut sphere = primitives::sphere_mesh::<f64>(1.0, 24, 12);
        let report = quadric_decimate(&mut sphere, 100).unwrap();

        assert!(report.worst_error >= 0.0 && report.worst_error.is_finite());
        assert!(report.summary().contains("worst deviation"));
        assert!(report.ratio() < 1.0);
    }

    #[test]
    fn clustering_reduces_a_mesh_and_reports_how_far_vertices_moved() {
        let mut sphere = primitives::sphere_mesh::<f64>(1.0, 40, 20);
        let before = sphere.num_faces();

        let report = cluster_decimate(&mut sphere, 8).unwrap();

        assert!(report.faces_after < before, "{}", report.summary());
        assert!(report.faces_after > 0);
        assert!(report.worst_error > 0.0);
        sphere.validate().unwrap();
    }

    #[test]
    fn clustering_is_independent_of_vertex_order() {
        // The property that makes it usable per tile: the answer depends on
        // where the vertices are, not on the order they arrive in.
        let sphere = primitives::sphere_mesh::<f64>(1.0, 20, 10);

        let mut forwards = sphere.clone();
        cluster_decimate(&mut forwards, 6).unwrap();

        let mut shuffled = sphere.clone();
        let order: Vec<usize> = (0..shuffled.num_vertices()).rev().collect();
        shuffled.remap_vertices(&order);
        cluster_decimate(&mut shuffled, 6).unwrap();

        assert_eq!(forwards.num_faces(), shuffled.num_faces());
        assert_eq!(forwards.num_vertices(), shuffled.num_vertices());
    }

    #[test]
    fn a_zero_division_count_is_refused() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        assert!(cluster_decimate(&mut cube, 0).is_err());
        assert!(lod_pyramid(&cube, 3, 0).is_err());
    }

    #[test]
    fn a_pyramid_gets_coarser_at_every_level() {
        let sphere = primitives::sphere_mesh::<f64>(1.0, 48, 24);
        let levels = lod_pyramid(&sphere, 4, 16).unwrap();

        assert!(!levels.is_empty());
        let mut previous = sphere.num_faces();
        for (index, level) in levels.iter().enumerate() {
            level.validate().unwrap();
            assert!(
                level.num_faces() <= previous,
                "level {index} has {} faces, previous had {previous}",
                level.num_faces()
            );
            previous = level.num_faces();
        }
        // And the coarsest is dramatically smaller than the original.
        assert!(previous * 4 < sphere.num_faces());
    }

    #[test]
    fn quadric_decimation_beats_clustering_on_a_shape_with_a_sharp_edge() {
        // The reason both exist. A cube's edges are exactly what clustering
        // rounds off and quadrics preserve.
        let source = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        // Subdivide it into many small faces so there is something to remove.
        let mut dense = primitives::plane_mesh::<f64>(2.0, 2.0, 16, 16);
        for p in &mut dense.positions {
            // Fold the plane into an L, giving one sharp crease.
            if p.x() > 0.0 {
                *p = Vec3::new(0.0, p.y() + p.x(), p.z());
            }
        }
        let _ = source;

        let target = dense.num_faces() / 4;

        let mut by_quadric = dense.clone();
        quadric_decimate(&mut by_quadric, target).unwrap();

        let mut by_cluster = dense.clone();
        cluster_decimate(&mut by_cluster, 8).unwrap();

        // Both reduce; the quadric version stays closer to the original
        // surface, which is what its error metric is for.
        assert!(by_quadric.num_faces() < dense.num_faces());
        assert!(by_cluster.num_faces() < dense.num_faces());

        let deviation = |m: &Mesh<f64>| -> f64 {
            crate::hausdorff_one_sided(&m.positions, &dense).unwrap_or(f64::INFINITY)
        };
        assert!(
            deviation(&by_quadric) <= deviation(&by_cluster) + 1e-9,
            "quadric {} vs cluster {}",
            deviation(&by_quadric),
            deviation(&by_cluster)
        );
    }

    #[test]
    fn decimating_an_already_minimal_mesh_terminates() {
        // A tetrahedron cannot be simplified further without vanishing; the run
        // must stop rather than loop.
        let mut tetra = Mesh::<f64>::from_triangles(
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            ],
            vec![0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3],
        );
        let report = quadric_decimate(&mut tetra, 1).unwrap();
        assert!(report.faces_after >= 1);
        tetra.validate().unwrap();
    }
}
