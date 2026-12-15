//! Regular grids — the fixed-shape encoding a convolutional or voxel model wants.
//!
//! ## Why the grid lives in canonical space
//!
//! A grid in world coordinates is a grid whose meaning depends on the units of
//! the file it came from, which makes two encodings of the same part
//! incomparable. Every grid here is laid out in the canonical frame recorded by
//! a [`Normalization`], so cell `(i, j, k)` means the same thing for every
//! model in a dataset, and the transform needed to get back to millimetres
//! travels alongside it.
//!
//! ## Layout
//!
//! Values are stored in C order with **x varying fastest** — index
//! `(z · res + y) · res + x` — so the buffer drops into a `numpy` array of
//! shape `(res, res, res)` indexed `[z][y][x]` with no transposition. Getting
//! this wrong produces a model that trains happily on a transposed world, so it
//! is stated here, asserted in the tests, and repeated in the manifest.
//!
//! Samples are taken at **cell centres**, not at corners. A corner-sampled grid
//! of resolution `n` spans `n - 1` cells and quietly loses half a cell of
//! extent at each face; centres make the cell size exactly `2 · half_extent / n`
//! and the grid symmetric about the origin.
//!
//! ## Which of the two is differentiable
//!
//! [`sdf_grid`] is, and is the one to train against: each cell holds a distance,
//! and a gradient on that distance reaches the vertices that produced it.
//!
//! [`occupancy_grid`] is not, and its signature says so by returning `f64`
//! rather than `S`. Occupancy is a step function of the geometry — a vertex can
//! move a long way without changing any cell, and then flip one entirely — so
//! its derivative is zero almost everywhere and undefined on the rest. It is
//! offered because voxel consumers genuinely want it, and it is typed so that
//! nobody can put it in a loss by accident. This is the same line the engine
//! draws around decimation.

use igc_autodiff::Scalar;
use igc_core::{IronError, Result, Vec3};
use igc_geom::Mesh;

use crate::normalize::Normalization;
use crate::sdf::{SignedDistance, signed_distances};

/// The largest grid that will be built in one call.
///
/// 256³. Refused on the *requested* resolution rather than discovered as an
/// allocation failure, following the rule the subdivision limit establishes.
pub const MAX_GRID_CELLS: usize = 16_777_216;

/// What a grid's cells hold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Field {
    /// Signed distance in canonical units: negative inside, positive outside.
    SignedDistance,
    /// `1.0` inside, `0.0` outside.
    Occupancy,
}

impl Field {
    pub fn as_str(self) -> &'static str {
        match self {
            Field::SignedDistance => "signed_distance",
            Field::Occupancy => "occupancy",
        }
    }
}

/// How a grid is laid out in canonical space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GridSpec {
    /// Cells per axis. The grid holds `resolution³` values.
    pub resolution: usize,
    /// How far the grid reaches along each canonical axis from the origin.
    ///
    /// `1.0` makes the grid exactly enclose a cube-normalised model. A little
    /// more — `1.1`, say — keeps a band of outside-the-surface distance in the
    /// encoding, which a model learning a level set needs and a model learning
    /// occupancy does not.
    pub half_extent: f64,
    /// Compute exact distances only within this band of the surface, and
    /// saturate everything beyond it.
    ///
    /// In canonical units, like the rest of the grid. `None` computes an exact
    /// distance everywhere.
    ///
    /// ## Why this is a large win and not a small one
    ///
    /// The cells beyond the band are the expensive ones, by a factor nobody
    /// guesses correctly. Proving which triangle is nearest means ruling out
    /// every box closer than the best candidate so far. Deep inside a solid,
    /// on the *medial axis* where many parts of the surface are equidistant,
    /// there is no good candidate, so nothing is ruled out and the search walks
    /// the whole model. Measured on a sphere of 200k triangles:
    ///
    /// | query | unbounded | bounded |
    /// |---|---|---|
    /// | near the surface | 2.2 us | 2.4 us |
    /// | on the medial axis | 2,885 us | 0.29 us |
    /// | well outside | 22 us | 0.006 us |
    ///
    /// Bounding also removes the growth with mesh size: the medial-axis query
    /// went from 71x to 1.6x across a 50x mesh.
    ///
    /// And it costs nothing in fidelity for the usual consumer. A model
    /// learning a level set is trained on a truncated field anyway - the
    /// `fit_to_field` example clamps to a band before using the values - so an
    /// exact distance deep inside the solid is computed at great expense and
    /// then thrown away.
    pub truncate: Option<f64>,
}

impl GridSpec {
    pub fn new(resolution: usize) -> Self {
        Self {
            resolution,
            half_extent: 1.0,
            truncate: None,
        }
    }

    /// Compute exact distances only within `band` of the surface.
    ///
    /// The band must be at least one cell diagonal thick, and [`sdf_grid`]
    /// refuses a thinner one. The reason is the sign: beyond the band there is
    /// no distance to take a sign from, so the sides are worked out by finding
    /// the connected regions of saturated cells and testing one cell of each.
    /// A band thinner than a cell leaves gaps in the shell it forms, the inside
    /// and the outside join through one of them, and the whole thing is
    /// labelled with a single sign.
    pub fn truncated_at(mut self, band: f64) -> Self {
        self.truncate = Some(band);
        self
    }

    pub fn with_half_extent(mut self, half_extent: f64) -> Self {
        self.half_extent = half_extent;
        self
    }

    pub fn cell_count(&self) -> usize {
        self.resolution.saturating_pow(3)
    }

    /// The width of one cell, in canonical units.
    pub fn cell_size(&self) -> f64 {
        2.0 * self.half_extent / self.resolution as f64
    }

    fn validate(&self) -> Result<()> {
        if self.resolution == 0 {
            return Err(IronError::invalid_parameter(
                "resolution",
                "a grid needs at least one cell per axis",
            ));
        }
        if !self.half_extent.is_finite() || self.half_extent <= 0.0 {
            return Err(IronError::invalid_parameter(
                "half_extent",
                format!(
                    "must be a positive, finite number; got {}",
                    self.half_extent
                ),
            ));
        }
        if self.cell_count() > MAX_GRID_CELLS {
            return Err(IronError::invalid_parameter(
                "resolution",
                format!(
                    "{}³ is {} cells, past the limit of {MAX_GRID_CELLS}",
                    self.resolution,
                    self.cell_count()
                ),
            ));
        }
        Ok(())
    }

    /// The canonical-space centre of cell `(x, y, z)`.
    pub fn cell_center(&self, x: usize, y: usize, z: usize) -> Vec3<f64> {
        let step = self.cell_size();
        let origin = -self.half_extent + step * 0.5;
        Vec3::new(
            origin + step * x as f64,
            origin + step * y as f64,
            origin + step * z as f64,
        )
    }
}

/// A scalar field sampled on a regular grid in canonical space.
#[derive(Debug, Clone)]
pub struct Grid<S: Scalar = f64> {
    pub spec: GridSpec,
    pub field: Field,
    pub normalization: Normalization,
    /// `resolution³` values, x fastest.
    pub values: Vec<S>,
}

impl<S: Scalar> Grid<S> {
    /// `(res, res, res)`, in the order a consumer should declare the array.
    pub fn shape(&self) -> [usize; 3] {
        [self.spec.resolution; 3]
    }

    /// The buffer offset of cell `(x, y, z)`.
    pub fn index(&self, x: usize, y: usize, z: usize) -> usize {
        let n = self.spec.resolution;
        (z * n + y) * n + x
    }

    pub fn at(&self, x: usize, y: usize, z: usize) -> S {
        self.values[self.index(x, y, z)]
    }

    pub fn len(&self) -> usize {
        self.values.len()
    }

    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }
}

/// The canonical-space centre of every cell, in buffer order.
fn cell_centers(spec: &GridSpec) -> Vec<Vec3<f64>> {
    let n = spec.resolution;
    let mut points = Vec::with_capacity(spec.cell_count());
    for z in 0..n {
        for y in 0..n {
            for x in 0..n {
                points.push(spec.cell_center(x, y, z));
            }
        }
    }
    points
}

/// Sample the signed distance field of `mesh` on a regular grid.
///
/// Distances are in **canonical units** — divided by the normalisation's scale
/// — so that the values are on the same footing as the coordinates, which is
/// what a network needs. Multiply by [`Normalization::scale`] to read them in
/// the model's own units.
///
/// Differentiable: a loss on the returned values reaches the mesh's vertices.
pub fn sdf_grid<S: Scalar>(
    mesh: &Mesh<S>,
    spec: GridSpec,
    normalization: &Normalization,
    field: &SignedDistance,
) -> Result<Grid<S>> {
    spec.validate()?;

    // Queries are generated in canonical space and evaluated in world space,
    // because that is where the mesh is. Transforming the mesh instead would
    // mean rebuilding the acceleration structure for every grid.
    let centers = cell_centers(&spec);
    let queries: Vec<Vec3<S>> = centers
        .iter()
        .map(|u| normalization.invert(u.map(S::from_f64)))
        .collect();

    let values = match spec.truncate {
        None => signed_distances(&queries, mesh, field)
            .into_iter()
            .map(|d| normalization.distance_to_canonical(d))
            .collect(),
        Some(band) => truncated_values(&spec, &queries, mesh, field, normalization, band)?,
    };

    Ok(Grid {
        spec,
        field: Field::SignedDistance,
        normalization: *normalization,
        values,
    })
}

/// The truncated field: exact inside the band, saturated outside it.
///
/// Two passes. The first asks for a nearest triangle *within* the band and gets
/// an immediate refusal for most cells, which is where the time is saved. The
/// second works out what sign those refused cells should carry, by finding the
/// connected regions they form and testing one cell of each — a handful of
/// expensive queries in place of one per cell.
fn truncated_values<S: Scalar>(
    spec: &GridSpec,
    queries: &[Vec3<S>],
    mesh: &Mesh<S>,
    field: &SignedDistance,
    normalization: &Normalization,
    band: f64,
) -> Result<Vec<S>> {
    let cell = spec.cell_size();
    let minimum = cell * 3.0_f64.sqrt();
    if band < minimum {
        return Err(IronError::invalid_parameter(
            "truncate",
            format!(
                "a band of {band} is thinner than a cell diagonal ({minimum:.6}), so the \
                 saturated cells inside and outside the surface would join through the gaps \
                 and be given the same sign; widen the band or raise the resolution"
            ),
        ));
    }

    let world_band = band * normalization.scale();
    let saturated = S::from_f64(band);

    // Pass one: the cells that are near enough to have a real distance.
    let near = field.distances_within(queries, mesh, world_band);

    let mut values: Vec<S> = Vec::with_capacity(queries.len());
    let mut far: Vec<bool> = Vec::with_capacity(queries.len());
    for d in near {
        match d {
            Some(distance) => {
                values.push(normalization.distance_to_canonical(distance));
                far.push(false);
            }
            None => {
                values.push(saturated);
                far.push(true);
            }
        }
    }

    // Pass two: which side each saturated region is on.
    let region = connected_regions(spec, &far);
    let mut sign_of: Vec<Option<f64>> = vec![None; region.count];
    for (index, label) in region.label.iter().enumerate() {
        let Some(label) = *label else { continue };
        if sign_of[label].is_some() {
            continue;
        }
        // One full query per region rather than one per cell. A closed model in
        // a grid that encloses it has two: the air around it and the solid
        // inside. Nothing assumes that, because a model with a cavity has more.
        sign_of[label] = Some(field.sign_at(queries[index].to_f64()));
    }

    for (index, label) in region.label.iter().enumerate() {
        if let Some(label) = *label {
            let sign = sign_of[label].unwrap_or(1.0);
            values[index] = saturated * S::from_f64(sign);
        }
    }

    Ok(values)
}

/// Connected components of the saturated cells, by six-way adjacency.
struct Regions {
    label: Vec<Option<usize>>,
    count: usize,
}

fn connected_regions(spec: &GridSpec, far: &[bool]) -> Regions {
    let n = spec.resolution;
    let index = |x: usize, y: usize, z: usize| (z * n + y) * n + x;

    let mut label: Vec<Option<usize>> = vec![None; far.len()];
    let mut count = 0;
    let mut stack: Vec<(usize, usize, usize)> = Vec::new();

    for z in 0..n {
        for y in 0..n {
            for x in 0..n {
                let start = index(x, y, z);
                if !far[start] || label[start].is_some() {
                    continue;
                }
                let this = count;
                count += 1;
                label[start] = Some(this);
                stack.push((x, y, z));

                while let Some((cx, cy, cz)) = stack.pop() {
                    let mut visit = |nx: usize, ny: usize, nz: usize, stack: &mut Vec<_>| {
                        let i = index(nx, ny, nz);
                        if far[i] && label[i].is_none() {
                            label[i] = Some(this);
                            stack.push((nx, ny, nz));
                        }
                    };
                    if cx > 0 {
                        visit(cx - 1, cy, cz, &mut stack);
                    }
                    if cx + 1 < n {
                        visit(cx + 1, cy, cz, &mut stack);
                    }
                    if cy > 0 {
                        visit(cx, cy - 1, cz, &mut stack);
                    }
                    if cy + 1 < n {
                        visit(cx, cy + 1, cz, &mut stack);
                    }
                    if cz > 0 {
                        visit(cx, cy, cz - 1, &mut stack);
                    }
                    if cz + 1 < n {
                        visit(cx, cy, cz + 1, &mut stack);
                    }
                }
            }
        }
    }

    Regions { label, count }
}

/// Sample occupancy on a regular grid: `1.0` inside the surface, `0.0` outside.
///
/// `f64` deliberately, and not generic over `S`. See the module documentation:
/// occupancy has a zero derivative almost everywhere, so a type that could
/// carry a gradient would be advertising one that does not exist.
///
/// Takes no mesh, unlike [`sdf_grid`], and the asymmetry is worth leaving
/// visible. Every cell's value comes from which side of the surface it is on,
/// which `field` already knows; there is no magnitude to recompute and so
/// nothing for the mesh to contribute. An earlier version accepted one for
/// symmetry and ignored it, which meant a caller could pass a mesh and a field
/// built from *different* geometry and get an answer that silently reflected
/// only the field.
pub fn occupancy_grid(
    spec: GridSpec,
    normalization: &Normalization,
    field: &SignedDistance,
) -> Result<Grid<f64>> {
    spec.validate()?;

    let values = cell_centers(&spec)
        .into_iter()
        .map(|u| {
            let world = normalization.invert(u);
            if field.sign_at(world) < 0.0 { 1.0 } else { 0.0 }
        })
        .collect();

    Ok(Grid {
        spec,
        field: Field::Occupancy,
        normalization: *normalization,
        values,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::normalize::Canonical;
    use igc_autodiff::{Tape, Var};
    use igc_geom::primitives;

    fn cube() -> Mesh<f64> {
        primitives::box_mesh::<f64>(Vec3::splat(2.0))
    }

    fn setup(mesh: &Mesh<f64>) -> (Normalization, SignedDistance) {
        (
            Normalization::fit(mesh, Canonical::UnitCube).unwrap(),
            SignedDistance::build(mesh).unwrap(),
        )
    }

    #[test]
    fn the_grid_has_the_shape_it_promises() {
        let mesh = cube();
        let (n, f) = setup(&mesh);
        let g = sdf_grid(&mesh, GridSpec::new(8), &n, &f).unwrap();
        assert_eq!(g.shape(), [8, 8, 8]);
        assert_eq!(g.len(), 512);
    }

    #[test]
    fn x_varies_fastest() {
        // The layout claim, tested rather than asserted in a comment. A grid of
        // the x coordinate itself must increase along the buffer within a row
        // and be identical between rows.
        let spec = GridSpec::new(4);
        let centers = cell_centers(&spec);
        assert!(centers[1].x() > centers[0].x());
        assert_eq!(centers[1].y(), centers[0].y());
        assert_eq!(centers[1].z(), centers[0].z());
        // One full row later, y has advanced and x has reset.
        assert_eq!(centers[4].x(), centers[0].x());
        assert!(centers[4].y() > centers[0].y());
        // One full plane later, z has advanced.
        assert_eq!(centers[16].x(), centers[0].x());
        assert_eq!(centers[16].y(), centers[0].y());
        assert!(centers[16].z() > centers[0].z());
    }

    #[test]
    fn index_agrees_with_the_order_cells_were_generated_in() {
        let mesh = cube();
        let (n, f) = setup(&mesh);
        let g = sdf_grid(&mesh, GridSpec::new(5), &n, &f).unwrap();
        let centers = cell_centers(&g.spec);
        for z in 0..5 {
            for y in 0..5 {
                for x in 0..5 {
                    let i = g.index(x, y, z);
                    assert_eq!(centers[i], g.spec.cell_center(x, y, z));
                }
            }
        }
    }

    #[test]
    fn cells_are_centred_and_span_the_extent_exactly() {
        let spec = GridSpec::new(4);
        assert!((spec.cell_size() - 0.5).abs() < 1e-12);
        // First centre half a cell in from the boundary, last half a cell in
        // from the other side; the grid is symmetric about the origin.
        assert!((spec.cell_center(0, 0, 0).x() + 0.75).abs() < 1e-12);
        assert!((spec.cell_center(3, 0, 0).x() - 0.75).abs() < 1e-12);
    }

    #[test]
    fn the_sign_pattern_matches_the_solid() {
        let mesh = cube();
        let (n, f) = setup(&mesh);
        let g = sdf_grid(&mesh, GridSpec::new(16), &n, &f).unwrap();

        // A cube fitted to [-1,1]^3 fills its own grid, so every cell centre is
        // inside it and every distance is negative.
        assert!(
            g.values.iter().all(|v| *v < 0.0),
            "a cell outside its own bounding cube"
        );

        // Widening the grid past the model must put the outer shell outside.
        let wide = sdf_grid(&mesh, GridSpec::new(16).with_half_extent(2.0), &n, &f).unwrap();
        assert!(wide.at(0, 0, 0) > 0.0);
        assert!(wide.at(8, 8, 8) < 0.0);
    }

    #[test]
    fn distances_are_in_canonical_units() {
        // The same shape at two scales must produce the same grid, which is the
        // whole point of normalising the values as well as the coordinates.
        let small = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let large = primitives::box_mesh::<f64>(Vec3::splat(2000.0));

        let spec = GridSpec::new(8).with_half_extent(1.5);
        let (ns, fs) = setup(&small);
        let (nl, fl) = setup(&large);

        let a = sdf_grid(&small, spec, &ns, &fs).unwrap();
        let b = sdf_grid(&large, spec, &nl, &fl).unwrap();

        for (x, y) in a.values.iter().zip(&b.values) {
            assert!((x - y).abs() < 1e-9, "{x} vs {y}");
        }
    }

    #[test]
    fn the_centre_of_a_cube_is_at_the_distance_geometry_says_it_is() {
        let mesh = cube();
        let (n, f) = setup(&mesh);
        // An odd resolution puts a cell centre exactly at the origin.
        let g = sdf_grid(&mesh, GridSpec::new(9), &n, &f).unwrap();
        let mid = 4;
        // Canonical half-width is 1, so the centre is 1 canonical unit inside.
        assert!((g.at(mid, mid, mid) + 1.0).abs() < 1e-9);
    }

    #[test]
    fn occupancy_is_the_sign_of_the_distance() {
        let mesh = cube();
        let (n, f) = setup(&mesh);
        let spec = GridSpec::new(12).with_half_extent(1.6);

        let sdf = sdf_grid(&mesh, spec, &n, &f).unwrap();
        let occ = occupancy_grid(spec, &n, &f).unwrap();

        assert_eq!(sdf.len(), occ.len());
        for (d, o) in sdf.values.iter().zip(&occ.values) {
            let expected = if *d < 0.0 { 1.0 } else { 0.0 };
            assert_eq!(*o, expected, "distance {d} gave occupancy {o}");
        }
    }

    #[test]
    fn occupancy_counts_the_volume_it_should() {
        // A sphere of canonical radius 1 occupies 4/3 pi of the [-1,1]^3 cube's
        // volume of 8, so a little over half the cells.
        let mesh = primitives::sphere_mesh::<f64>(1.0, 48, 24);
        let n = Normalization::fit(&mesh, Canonical::UnitSphere).unwrap();
        let f = SignedDistance::build(&mesh).unwrap();

        let spec = GridSpec::new(32);
        let occ = occupancy_grid(spec, &n, &f).unwrap();
        let filled = occ.values.iter().sum::<f64>() / occ.len() as f64;

        let expected = (4.0 / 3.0 * std::f64::consts::PI) / 8.0;
        assert!((filled - expected).abs() < 0.02, "{filled} vs {expected}");
    }

    #[test]
    fn the_grid_differentiates_back_to_the_mesh() {
        let _tape = Tape::scope();
        let (mesh, vars) = cube().as_variables();
        let n = Normalization::fit(&mesh, Canonical::UnitCube).unwrap();
        let f = SignedDistance::build(&mesh).unwrap();

        let g = sdf_grid(&mesh, GridSpec::new(4), &n, &f).unwrap();
        let total: Var = g.values.iter().copied().sum();
        let grad = total.backward();

        assert!(
            vars.iter().any(|v| grad.wrt(*v).abs() > 1e-9),
            "no gradient reached the mesh"
        );
    }

    #[test]
    fn a_truncated_field_is_the_exact_field_clamped() {
        // The claim the whole optimisation rests on. If these disagree, the
        // fast path is not the same encoding and the speed is irrelevant.
        let mesh = cube();
        let (n, f) = setup(&mesh);

        // Resolution and band are related: the band must span a cell
        // diagonal, so a coarse grid cannot truncate narrowly. At 24 cells
        // over +/-1.6 the diagonal is 0.231, and 0.4 clears it.
        let band = 0.4;
        let spec = GridSpec::new(24).with_half_extent(1.6);

        let exact = sdf_grid(&mesh, spec, &n, &f).unwrap();
        let truncated = sdf_grid(&mesh, spec.truncated_at(band), &n, &f).unwrap();

        assert_eq!(exact.len(), truncated.len());
        let mut saturated = 0;
        for (i, (e, t)) in exact.values.iter().zip(&truncated.values).enumerate() {
            let want = e.clamp(-band, band);
            assert!(
                (t - want).abs() < 1e-9,
                "cell {i}: exact {e} clamps to {want}, truncated gave {t}"
            );
            if want.abs() >= band - 1e-12 {
                saturated += 1;
            }
        }
        // And the test is not vacuous: most of this grid is outside the band,
        // which is exactly why truncating pays.
        assert!(
            saturated > truncated.len() / 3,
            "only {saturated} of {} cells were saturated",
            truncated.len()
        );
    }

    #[test]
    fn a_truncated_field_gets_the_sign_right_on_both_sides() {
        // The part that is not just clamping: cells beyond the band have no
        // distance to take a sign from, and inside and outside must still come
        // out opposite.
        let mesh = cube();
        let (n, f) = setup(&mesh);
        let spec = GridSpec::new(21).with_half_extent(2.0).truncated_at(0.6);
        let g = sdf_grid(&mesh, spec, &n, &f).unwrap();

        // Dead centre is deep inside; the corner cell is well outside.
        assert!(
            g.at(10, 10, 10) < 0.0,
            "the centre came out {}",
            g.at(10, 10, 10)
        );
        assert!(g.at(0, 0, 0) > 0.0, "the corner came out {}", g.at(0, 0, 0));
    }

    #[test]
    fn a_concave_solid_truncates_correctly_too() {
        // A cube is convex, so its inside is one simple region. A shape with a
        // reentrant corner exercises the region labelling properly.
        let mesh = l_solid();
        let n = Normalization::fit(&mesh, Canonical::UnitCube).unwrap();
        let f = SignedDistance::build(&mesh).unwrap();

        let band = 0.35;
        let spec = GridSpec::new(24).with_half_extent(1.5);
        let exact = sdf_grid(&mesh, spec, &n, &f).unwrap();
        let truncated = sdf_grid(&mesh, spec.truncated_at(band), &n, &f).unwrap();

        for (i, (e, t)) in exact.values.iter().zip(&truncated.values).enumerate() {
            let want = e.clamp(-band, band);
            assert!((t - want).abs() < 1e-9, "cell {i}: {t} vs {want}");
        }
    }

    #[test]
    fn a_band_thinner_than_a_cell_is_refused() {
        // Not a nicety. A band that does not seal the surface lets the inside
        // and the outside meet through the gaps; they become one region and get
        // one sign, and half the grid is silently wrong.
        let mesh = cube();
        let (n, f) = setup(&mesh);
        let spec = GridSpec::new(8).with_half_extent(1.0).truncated_at(0.01);

        let err = sdf_grid(&mesh, spec, &n, &f).unwrap_err();
        assert!(err.is_caller_correctable());
        let text = format!("{err}");
        assert!(text.contains("thinner than a cell diagonal"), "{text}");
        assert!(text.contains("widen the band"), "{text}");
    }

    #[test]
    fn truncation_still_differentiates_inside_the_band() {
        // The gradient must survive where the values are real. Beyond the band
        // it is legitimately zero — that is what clamping means — but a fit
        // driven by a truncated field depends on the near cells carrying one.
        let _tape = Tape::scope();
        let (mesh, vars) = cube().as_variables();
        let n = Normalization::fit(&mesh, Canonical::UnitCube).unwrap();
        let f = SignedDistance::build(&mesh).unwrap();

        let spec = GridSpec::new(10).with_half_extent(1.4).truncated_at(0.5);
        let g = sdf_grid(&mesh, spec, &n, &f).unwrap();
        let total: Var = g.values.iter().copied().sum();
        let grad = total.backward();

        assert!(
            vars.iter().any(|v| grad.wrt(*v).abs() > 1e-9),
            "no gradient reached the mesh through the truncated field"
        );
    }

    /// An L-shaped solid: a 2x2x1 block with one quadrant removed, so it has a
    /// reentrant edge and its exterior is not a simple shell.
    fn l_solid() -> Mesh<f64> {
        let outline = [
            (0.0, 0.0),
            (2.0, 0.0),
            (2.0, 1.0),
            (1.0, 1.0),
            (1.0, 2.0),
            (0.0, 2.0),
        ];
        let mut positions = Vec::new();
        for (x, y) in outline {
            positions.push(Vec3::new(x, y, 0.0));
        }
        for (x, y) in outline {
            positions.push(Vec3::new(x, y, 1.0));
        }

        let n = outline.len() as u32;
        let mut indices = Vec::new();
        for i in 0..n {
            let j = (i + 1) % n;
            indices.extend_from_slice(&[i, j, j + n]);
            indices.extend_from_slice(&[i, j + n, i + n]);
        }
        for i in 1..n - 1 {
            indices.extend_from_slice(&[0, i + 1, i]);
            indices.extend_from_slice(&[n, n + i, n + i + 1]);
        }
        Mesh::from_triangles(positions, indices)
    }

    #[test]
    fn a_zero_resolution_is_refused() {
        let mesh = cube();
        let (n, f) = setup(&mesh);
        let err = sdf_grid(&mesh, GridSpec::new(0), &n, &f).unwrap_err();
        assert!(err.is_caller_correctable());
        assert!(format!("{err}").contains("at least one cell"));
    }

    #[test]
    fn an_absurd_resolution_is_refused_before_allocating() {
        let mesh = cube();
        let (n, f) = setup(&mesh);
        let err = sdf_grid(&mesh, GridSpec::new(1024), &n, &f).unwrap_err();
        assert!(format!("{err}").contains("past the limit"));
    }

    #[test]
    fn a_non_positive_extent_is_refused() {
        let mesh = cube();
        let (n, f) = setup(&mesh);
        let err = sdf_grid(&mesh, GridSpec::new(4).with_half_extent(0.0), &n, &f).unwrap_err();
        assert!(format!("{err}").contains("positive"));
    }

    #[test]
    fn the_cell_count_cannot_overflow_into_a_small_number() {
        // usize::pow would panic in debug and wrap in release; saturating_pow
        // keeps an absurd request on the refusal path rather than turning it
        // into a tiny allocation that succeeds.
        let spec = GridSpec::new(usize::MAX);
        assert_eq!(spec.cell_count(), usize::MAX);
        assert!(spec.validate().is_err());
    }
}
