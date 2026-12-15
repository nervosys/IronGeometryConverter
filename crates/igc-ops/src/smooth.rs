//! Smoothing, written once and differentiable.
//!
//! Every routine here is generic over the scalar type, so the same code smooths
//! an `f64` mesh and records a tape when applied to a `Var` one. That matters
//! more than it might seem: smoothing is the most common *regulariser* in
//! generative 3D modelling — the term that stops an optimiser from producing a
//! spiky mesh that satisfies the data and looks like noise — and a regulariser
//! that cannot be differentiated cannot be used as one.

use igc_autodiff::Scalar;
use igc_core::{IronError, Result, Vec3};
use igc_geom::{Adjacency, Mesh};

/// Which neighbour weighting a Laplacian uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Weighting {
    /// Every neighbour counts equally.
    ///
    /// Cheap, robust, and it moves vertices *along* the surface as well as
    /// across it — an irregularly tessellated mesh drifts toward uniform
    /// tessellation, which is sometimes the goal and sometimes vandalism.
    Uniform,
    /// Cotangent weights, which approximate the true Laplace-Beltrami operator.
    ///
    /// Motion is normal to the surface, so shape changes and parameterisation
    /// does not — the right choice when smoothing a scan without redistributing
    /// its samples. The weights are negative for obtuse triangles, which can
    /// make a badly shaped mesh unstable; they are clamped for that reason.
    Cotangent,
}

/// One step of Laplacian smoothing.
///
/// Each vertex moves a fraction `lambda` of the way toward the weighted average
/// of its neighbours. Boundary vertices are held fixed, because moving them
/// shrinks the boundary inward and a smoothed open surface otherwise retreats
/// from its own edges a little more with every iteration.
pub fn laplacian_step<S: Scalar>(
    mesh: &mut Mesh<S>,
    lambda: f64,
    weighting: Weighting,
) -> Result<()> {
    if !(-1.0..=1.0).contains(&lambda) {
        return Err(IronError::invalid_parameter(
            "lambda",
            format!("must be between -1 and 1 for the step to be stable, got {lambda}"),
        ));
    }

    let adjacency = Adjacency::build(mesh);
    let boundary: std::collections::HashSet<u32> = adjacency
        .boundary_edges()
        .iter()
        .flat_map(|e| [e.a, e.b])
        .collect();

    let lambda = S::from_f64(lambda);
    let moved: Vec<Vec3<S>> = (0..mesh.num_vertices())
        .map(|v| {
            let current = mesh.positions[v];
            if boundary.contains(&(v as u32)) {
                return current;
            }
            match laplacian_target(mesh, &adjacency, v as u32, weighting) {
                Some(target) => current.lerp(target, lambda),
                None => current,
            }
        })
        .collect();

    mesh.positions = moved;
    Ok(())
}

/// The weighted neighbour average a vertex is pulled toward.
fn laplacian_target<S: Scalar>(
    mesh: &Mesh<S>,
    adjacency: &Adjacency,
    vertex: u32,
    weighting: Weighting,
) -> Option<Vec3<S>> {
    let neighbours = adjacency.neighbors(vertex);
    if neighbours.is_empty() {
        return None;
    }

    match weighting {
        Weighting::Uniform => {
            let sum: Vec3<S> = neighbours.iter().map(|n| mesh.position(*n)).sum();
            Some(sum / S::from_f64(neighbours.len() as f64))
        }
        Weighting::Cotangent => {
            let p = mesh.position(vertex);
            let mut total = S::ZERO;
            let mut accumulated = Vec3::zero();

            for n in neighbours {
                let q = mesh.position(*n);
                let weight = cotangent_weight(mesh, adjacency, vertex, *n);
                accumulated += q * weight;
                total += weight;
            }

            if total.value().abs() < 1e-12 {
                // Degenerate fan: every cotangent cancelled. Fall back rather
                // than divide by zero and fling the vertex to infinity.
                let sum: Vec3<S> = neighbours.iter().map(|n| mesh.position(*n)).sum();
                return Some(sum / S::from_f64(neighbours.len() as f64));
            }
            let _ = p;
            Some(accumulated / total)
        }
    }
}

/// `(cot α + cot β) / 2` for the two triangles sharing edge `(a, b)`.
///
/// Clamped to a small positive floor. The unclamped weight goes negative for
/// obtuse triangles, and a negative weight pushes a vertex *away* from its
/// neighbour — which on a poorly shaped mesh compounds into vertices flying off
/// after a few iterations. Clamping costs a little accuracy on obtuse meshes and
/// buys unconditional stability.
fn cotangent_weight<S: Scalar>(mesh: &Mesh<S>, adjacency: &Adjacency, a: u32, b: u32) -> S {
    let mut total = S::ZERO;
    let pa = mesh.position(a);
    let pb = mesh.position(b);

    for face in adjacency.faces_around_vertex(a) {
        let corners = mesh.face(*face as usize);
        if !corners.contains(&b) {
            continue;
        }
        // The opposite corner in this face.
        for c in corners {
            if *c == a || *c == b {
                continue;
            }
            let pc = mesh.position(*c);
            let u = pa - pc;
            let v = pb - pc;
            let cross = u.cross(v).length();
            if cross.value() > 1e-20 {
                total += u.dot(v) / cross;
            }
        }
    }
    (total * S::half()).max(S::from_f64(1e-6))
}

/// Repeated Laplacian smoothing.
pub fn laplacian<S: Scalar>(
    mesh: &mut Mesh<S>,
    iterations: usize,
    lambda: f64,
    weighting: Weighting,
) -> Result<()> {
    for _ in 0..iterations {
        laplacian_step(mesh, lambda, weighting)?;
    }
    Ok(())
}

/// Taubin smoothing: a shrinking pass followed by an expanding one.
///
/// Plain Laplacian smoothing shrinks. A sphere smoothed enough times becomes a
/// point, which is fine for a denoising demo and useless for a part with
/// tolerances. Taubin alternates a positive step `lambda` with a slightly larger
/// negative step `mu`, chosen so that low frequencies pass through unchanged
/// while high ones are attenuated — the mesh is denoised and keeps its volume.
///
/// `mu` must be negative and larger in magnitude than `lambda`, which is the
/// condition that makes the pass-band work.
pub fn taubin<S: Scalar>(
    mesh: &mut Mesh<S>,
    iterations: usize,
    lambda: f64,
    mu: f64,
) -> Result<()> {
    if !(mu < 0.0 && mu.abs() > lambda && lambda > 0.0) {
        return Err(IronError::invalid_parameter(
            "mu",
            format!(
                "Taubin smoothing needs 0 < lambda < -mu, got lambda = {lambda}, mu = {mu}; \
                 otherwise the two passes do not cancel and the mesh shrinks anyway"
            ),
        ));
    }
    for _ in 0..iterations {
        laplacian_step(mesh, lambda, Weighting::Uniform)?;
        laplacian_step(mesh, mu, Weighting::Uniform)?;
    }
    Ok(())
}

/// The total squared Laplacian — a measure of how bumpy a mesh is.
///
/// This is the regulariser itself, as a single differentiable number. Adding it
/// to a fitting loss is what keeps a generated mesh smooth without anyone
/// having to run a smoothing pass inside the optimisation loop.
///
/// Builds connectivity each call. Inside an optimisation loop that is pure
/// waste — the topology does not change between iterations — so the optimiser
/// uses [`laplacian_energy_with`] and builds it once.
pub fn laplacian_energy<S: Scalar>(mesh: &Mesh<S>) -> S {
    laplacian_energy_with(mesh, &Adjacency::build(mesh))
}

/// [`laplacian_energy`], reusing connectivity the caller already has.
pub fn laplacian_energy_with<S: Scalar>(mesh: &Mesh<S>, adjacency: &Adjacency) -> S {
    igc_autodiff::scalar::stable_sum((0..mesh.num_vertices()).map(|v| {
        let neighbours = adjacency.neighbors(v as u32);
        if neighbours.is_empty() {
            return S::ZERO;
        }
        let sum: Vec3<S> = neighbours.iter().map(|n| mesh.position(*n)).sum();
        let average = sum / S::from_f64(neighbours.len() as f64);
        (mesh.positions[v] - average).length_squared()
    }))
}

/// The variance of edge lengths — a measure of how uneven the tessellation is.
///
/// The other standard regulariser for generative meshing. Minimising it pushes
/// toward uniformly sized triangles, which is what keeps a deformed template
/// from developing slivers that make every later operation numerically fragile.
pub fn edge_length_energy<S: Scalar>(mesh: &Mesh<S>) -> S {
    edge_length_energy_with(mesh, &Adjacency::build(mesh))
}

/// [`edge_length_energy`], reusing connectivity the caller already has.
pub fn edge_length_energy_with<S: Scalar>(mesh: &Mesh<S>, adjacency: &Adjacency) -> S {
    let lengths: Vec<S> = adjacency
        .edges()
        .map(|(e, _)| (mesh.position(e.a) - mesh.position(e.b)).length())
        .collect();
    if lengths.is_empty() {
        return S::ZERO;
    }

    let mean = igc_autodiff::scalar::stable_sum(lengths.iter().copied())
        / S::from_f64(lengths.len() as f64);
    igc_autodiff::scalar::stable_sum(lengths.iter().map(|l| (*l - mean) * (*l - mean)))
        / S::from_f64(lengths.len() as f64)
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_autodiff::{Tape, Var};
    use igc_geom::primitives;

    /// A sphere with its vertices pushed randomly in and out.
    fn noisy_sphere() -> Mesh<f64> {
        let mut mesh = primitives::sphere_mesh::<f64>(1.0, 32, 16);
        let mut state = 0x9E3779B97F4A7C15u64;
        for p in &mut mesh.positions {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            let jitter = ((state >> 33) as f64 / (1u64 << 31) as f64 - 1.0) * 0.05;
            *p *= 1.0 + jitter;
        }
        mesh
    }

    /// Spread of the radius about its own mean.
    ///
    /// Measured about the mean rather than about the nominal radius of 1 so
    /// that it isolates *noise*. Plain Laplacian smoothing also shrinks, and a
    /// metric anchored at 1 would count that shrinkage as roughness and report
    /// that smoothing had made the mesh worse.
    fn roughness(mesh: &Mesh<f64>) -> f64 {
        let radii: Vec<f64> = mesh.positions.iter().map(|p| p.length()).collect();
        let n = radii.len() as f64;
        let mean = radii.iter().sum::<f64>() / n;
        (radii.iter().map(|r| (r - mean).powi(2)).sum::<f64>() / n).sqrt()
    }

    #[test]
    fn smoothing_monotonically_reduces_the_energy_it_minimises() {
        // Laplacian energy is the quantity the iteration descends, so it is the
        // one that must fall monotonically. Deviation from a nominal radius is
        // not: uniform weights shrink each vertex by an amount that depends on
        // its valence, so on a UV sphere — dense at the poles, sparse at the
        // equator — that measure dips and then rises again as the shrinkage
        // becomes the dominant term.
        for weighting in [Weighting::Uniform, Weighting::Cotangent] {
            let source = noisy_sphere();
            let mut previous = laplacian_energy(&source);

            for iterations in [1, 2, 4, 8] {
                let mut mesh = source.clone();
                laplacian(&mut mesh, iterations, 0.5, weighting).unwrap();
                let now = laplacian_energy(&mesh);
                assert!(
                    now < previous,
                    "{weighting:?} at {iterations} iterations: {previous} -> {now}"
                );
                previous = now;
            }
        }
    }

    #[test]
    fn a_few_iterations_visibly_denoise() {
        let source = noisy_sphere();
        let mut mesh = source.clone();
        laplacian(&mut mesh, 4, 0.5, Weighting::Uniform).unwrap();
        assert!(
            roughness(&mesh) < roughness(&source) * 0.75,
            "{} -> {}",
            roughness(&source),
            roughness(&mesh)
        );
    }

    #[test]
    fn plain_laplacian_shrinks_and_taubin_does_not() {
        // The reason Taubin exists, as a test rather than a claim.
        let source = noisy_sphere();
        let original_volume = source.volume().unwrap();

        let mut shrunk = source.clone();
        laplacian(&mut shrunk, 20, 0.5, Weighting::Uniform).unwrap();

        let mut preserved = source.clone();
        taubin(&mut preserved, 10, 0.5, -0.53).unwrap();

        let shrink_error = (shrunk.volume().unwrap() - original_volume).abs() / original_volume;
        let taubin_error = (preserved.volume().unwrap() - original_volume).abs() / original_volume;

        assert!(shrink_error > 0.05, "plain smoothing should visibly shrink");
        assert!(
            taubin_error < shrink_error * 0.25,
            "taubin {taubin_error} vs plain {shrink_error}"
        );
        assert!(roughness(&preserved) < roughness(&source));
    }

    #[test]
    fn taubin_refuses_parameters_that_would_not_cancel() {
        let mut mesh = primitives::sphere_mesh::<f64>(1.0, 8, 4);
        assert!(
            taubin(&mut mesh, 1, 0.5, -0.4).is_err(),
            "|mu| must exceed lambda"
        );
        assert!(
            taubin(&mut mesh, 1, 0.5, 0.5).is_err(),
            "mu must be negative"
        );
    }

    #[test]
    fn an_unstable_step_size_is_refused() {
        let mut mesh = primitives::sphere_mesh::<f64>(1.0, 8, 4);
        assert!(laplacian_step(&mut mesh, 1.5, Weighting::Uniform).is_err());
    }

    #[test]
    fn boundary_vertices_are_held_fixed() {
        // Otherwise an open surface retreats from its own edges.
        let mut plane = primitives::plane_mesh::<f64>(2.0, 2.0, 6, 6);
        let bounds_before = plane.bounds();
        laplacian(&mut plane, 10, 0.5, Weighting::Uniform).unwrap();

        let after = plane.bounds();
        assert!((after.extents().x() - bounds_before.extents().x()).abs() < 1e-12);
        assert!((after.extents().z() - bounds_before.extents().z()).abs() < 1e-12);
    }

    #[test]
    fn cotangent_weighting_preserves_tessellation_better_than_uniform() {
        // A sphere tessellated unevenly: uniform weights redistribute the
        // samples, cotangent weights leave them where they are.
        let source = primitives::sphere_mesh::<f64>(1.0, 40, 10);
        let edge_spread = |m: &Mesh<f64>| edge_length_energy(m);
        let before = edge_spread(&source);

        let mut uniform = source.clone();
        laplacian(&mut uniform, 8, 0.5, Weighting::Uniform).unwrap();

        let mut cotangent = source.clone();
        laplacian(&mut cotangent, 8, 0.5, Weighting::Cotangent).unwrap();

        let uniform_change = (edge_spread(&uniform) - before).abs();
        let cotangent_change = (edge_spread(&cotangent) - before).abs();
        assert!(
            cotangent_change < uniform_change,
            "cotangent {cotangent_change} should disturb spacing less than uniform {uniform_change}"
        );
    }

    #[test]
    fn a_smooth_mesh_has_lower_laplacian_energy_than_a_noisy_one() {
        let noisy = noisy_sphere();
        let mut smooth = noisy.clone();
        laplacian(&mut smooth, 5, 0.5, Weighting::Uniform).unwrap();

        assert!(laplacian_energy(&smooth) < laplacian_energy(&noisy));
        assert!(laplacian_energy(&noisy) > 0.0);
    }

    #[test]
    fn the_regularisers_are_differentiable() {
        // The property that lets them be used as loss terms rather than as a
        // separate pass inside an optimisation loop.
        let _scope = Tape::scope();
        let source = noisy_sphere();
        let (mesh, params) = source.as_variables();

        let energy: Var = laplacian_energy(&mesh) + edge_length_energy(&mesh);
        assert!(energy.value() > 0.0);

        let g = energy.backward();
        assert!(g.is_finite());
        assert!(
            g.norm(&params) > 0.0,
            "a bumpy mesh must have a non-zero smoothing gradient"
        );
    }

    #[test]
    fn smoothing_a_mesh_with_isolated_vertices_leaves_them_alone() {
        let mut mesh = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        mesh.positions.push(Vec3::new(50.0, 50.0, 50.0));
        let stranded = *mesh.positions.last().unwrap();

        laplacian(&mut mesh, 3, 0.5, Weighting::Uniform).unwrap();
        assert_eq!(*mesh.positions.last().unwrap(), stranded);
    }
}
