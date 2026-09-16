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

use iron_autodiff::Scalar;
use iron_core::{IronError, Result, Vec3};
use iron_geom::Mesh;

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
}

impl GridSpec {
    pub fn new(resolution: usize) -> Self {
        Self { resolution, half_extent: 1.0 }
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
                format!("must be a positive, finite number; got {}", self.half_extent),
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
    let queries: Vec<Vec3<S>> = cell_centers(&spec)
        .into_iter()
        .map(|u| normalization.invert(u.map(S::from_f64)))
        .collect();

    let world = signed_distances(&queries, mesh, field);
    let values = world
        .into_iter()
        .map(|d| normalization.distance_to_canonical(d))
        .collect();

    Ok(Grid { spec, field: Field::SignedDistance, normalization: *normalization, values })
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

    Ok(Grid { spec, field: Field::Occupancy, normalization: *normalization, values })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::normalize::Canonical;
    use iron_autodiff::{Tape, Var};
    use iron_geom::primitives;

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
        assert!(g.values.iter().all(|v| *v < 0.0), "a cell outside its own bounding cube");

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
