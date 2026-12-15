//! Gradient-based shape optimisation.
//!
//! ## What this is for
//!
//! The stated purpose of the engine is to make generative 3D modelling faster.
//! Generative models produce geometry that is approximately right and needs to
//! be made *exactly* right — fitted to a scan, made watertight, made
//! manufacturable, made to satisfy a clearance. Doing that by regenerating and
//! re-sampling is slow and unreliable; doing it by descending a differentiable
//! objective is neither.
//!
//! What makes it practical here is that the objective can be assembled from the
//! engine's ordinary operations. A loss is any function of a `Mesh<Var>` that
//! returns a `Var`, so "fit this cloud, stay smooth, keep the triangles even,
//! and preserve the volume" is four existing functions added together, not four
//! hand-derived gradient routines.
//!
//! ## Why Adam and not plain descent
//!
//! Because the gradients of a geometric loss have wildly different magnitudes
//! per vertex: a vertex in a dense region has many small contributions, one in a
//! sparse region has few large ones. A single global step size is therefore
//! either too large for the first or too small for the second, and plain descent
//! spends its time oscillating in one region while barely moving in the other.
//! Adam normalises per parameter, which removes the problem at the cost of two
//! extra state vectors.

use igc_autodiff::{Scalar, Tape, Var};
use igc_core::{IronError, Result, Vec3};
use igc_geom::Mesh;

/// Adam's hyper-parameters.
#[derive(Debug, Clone, Copy)]
pub struct AdamSettings {
    /// Step size, as a fraction of the model's size.
    ///
    /// Relative rather than absolute, because the same absolute step is a
    /// rounding error on a bridge and a catastrophe on a MEMS die — the same
    /// reasoning as [`igc_core::Tolerance`].
    pub relative_step: f64,
    /// Decay for the gradient's running mean.
    pub beta1: f64,
    /// Decay for the squared gradient's running mean.
    pub beta2: f64,
    /// Guards the division when the squared-gradient estimate is near zero.
    pub epsilon: f64,
    pub iterations: usize,
    /// Stop early when the gradient norm falls below this fraction of its
    /// initial value.
    pub convergence: f64,
}

impl Default for AdamSettings {
    fn default() -> Self {
        Self {
            relative_step: 1e-3,
            beta1: 0.9,
            beta2: 0.999,
            epsilon: 1e-8,
            iterations: 100,
            convergence: 1e-4,
        }
    }
}

/// What an optimisation run did.
#[derive(Debug, Clone, PartialEq)]
pub struct OptimizeReport {
    pub initial_loss: f64,
    pub final_loss: f64,
    pub iterations_run: usize,
    pub converged: bool,
    /// Loss at each iteration, for diagnosing a run that went wrong.
    pub history: Vec<f64>,
    /// Why the run stopped, in one sentence.
    pub stopped_because: String,
}

impl OptimizeReport {
    pub fn improvement(&self) -> f64 {
        if self.initial_loss.abs() < f64::MIN_POSITIVE {
            return 0.0;
        }
        (self.initial_loss - self.final_loss) / self.initial_loss
    }

    /// Whether the run ended worse than it started.
    ///
    /// Worth asking separately, because a diverged run is not a weak success:
    /// it means the objective was too stiff for the step size, and reporting it
    /// as a percentage leaves the caller to notice a minus sign in front of a
    /// number with nine digits.
    pub fn diverged(&self) -> bool {
        self.final_loss > self.initial_loss
    }

    pub fn summary(&self) -> String {
        let change = if self.diverged() {
            // Say it plainly, and say what to do about it. The two causes are
            // a step size too large for the objective, and an objective whose
            // terms are wildly out of balance.
            format!(
                "loss {:.6} -> {:.6} (WORSE — the run diverged; reduce relative_step, \
                 or rebalance the objective's weights)",
                self.initial_loss, self.final_loss
            )
        } else {
            format!(
                "loss {:.6} -> {:.6} ({:.1}% better)",
                self.initial_loss,
                self.final_loss,
                self.improvement() * 100.0
            )
        };
        format!(
            "{} in {} iteration(s); {}",
            change, self.iterations_run, self.stopped_because
        )
    }
}

/// Which vertices the optimiser may move.
#[derive(Debug, Clone, Default)]
pub struct Constraints {
    /// Vertex indices held exactly where they are.
    ///
    /// The mechanism for "fit this surface but do not move the mating face" —
    /// which is most of what makes an optimisation result usable in an
    /// assembly.
    pub pinned: Vec<u32>,
    /// Largest distance any vertex may move from its starting position, as a
    /// fraction of the model's size. `None` for unlimited.
    ///
    /// A trust region. Without one, a single bad gradient — from a degenerate
    /// triangle, or a loss term that was not scaled — can throw a vertex across
    /// the model, and every subsequent iteration then works on a mesh that has
    /// already self-intersected.
    pub max_relative_displacement: Option<f64>,
}

impl Constraints {
    pub fn pinning(vertices: impl IntoIterator<Item = u32>) -> Self {
        Self {
            pinned: vertices.into_iter().collect(),
            ..Default::default()
        }
    }

    /// Pin every vertex on an open boundary.
    pub fn pinning_boundary<S: Scalar>(mesh: &Mesh<S>) -> Self {
        let boundary: Vec<u32> = igc_geom::Adjacency::build(mesh)
            .boundary_edges()
            .iter()
            .flat_map(|e| [e.a, e.b])
            .collect();
        let mut pinned = boundary;
        pinned.sort_unstable();
        pinned.dedup();
        Self::pinning(pinned)
    }
}

/// Minimise `loss` over the vertex positions of `mesh`.
///
/// `loss` receives a differentiable copy of the mesh and returns the scalar to
/// be minimised. It is called once per iteration, inside a tape scope that is
/// discarded afterwards, so tape memory stays proportional to one evaluation
/// rather than to the whole run.
pub fn minimize<F>(
    mesh: &mut Mesh<f64>,
    settings: AdamSettings,
    constraints: &Constraints,
    mut loss: F,
) -> Result<OptimizeReport>
where
    F: FnMut(&Mesh<Var>) -> Result<Var>,
{
    if settings.iterations == 0 {
        return Err(IronError::invalid_parameter(
            "iterations",
            "must be at least 1",
        ));
    }
    if mesh.num_vertices() == 0 {
        return Err(IronError::precondition(
            "minimize",
            "a mesh with vertices",
            "the mesh is empty",
        ));
    }

    let scale = {
        let bounds = mesh.bounds();
        if bounds.is_empty() {
            1.0
        } else {
            bounds.diagonal().max(1e-12)
        }
    };
    let step = settings.relative_step * scale;
    let trust = constraints.max_relative_displacement.map(|r| r * scale);

    let n = mesh.num_vertices() * 3;
    let mut first_moment = vec![0.0f64; n];
    let mut second_moment = vec![0.0f64; n];
    let start = mesh.positions.clone();

    let mut pinned = vec![false; mesh.num_vertices()];
    for v in &constraints.pinned {
        if let Some(flag) = pinned.get_mut(*v as usize) {
            *flag = true;
        }
    }

    let mut history = Vec::with_capacity(settings.iterations);
    let mut initial_loss = f64::NAN;
    let mut initial_norm = 0.0f64;
    let mut converged = false;
    let mut stopped_because = "reached the iteration limit".to_string();
    let mut run = 0usize;

    for iteration in 0..settings.iterations {
        // One scope per iteration: everything recorded is reclaimed at the end
        // of it, which is what keeps a thousand-iteration run bounded.
        let scope = Tape::scope();

        let (differentiable, params) = mesh.as_variables();
        let value = loss(&differentiable)?;
        let current = value.value();

        if !current.is_finite() {
            drop(scope);
            return Err(IronError::numerical(
                "minimize",
                format!(
                    "the loss became {current} at iteration {iteration}; \
                         a degenerate face or an unscaled loss term is the usual cause"
                ),
            ));
        }

        let gradients = value.backward();
        if !gradients.is_finite() {
            drop(scope);
            return Err(IronError::numerical(
                "minimize",
                format!("the gradient became non-finite at iteration {iteration}"),
            ));
        }
        let g = gradients.wrt_all(&params);
        drop(scope);

        // Only the parameters the optimiser is allowed to move count toward
        // convergence. A pinned vertex's gradient can be large and stay large
        // forever — it is being held against it — and including those would mean
        // an objective that has genuinely converged never reports it.
        let free_norm = |g: &[f64]| -> f64 {
            (0..mesh.num_vertices())
                .filter(|v| !pinned[*v])
                .flat_map(|v| (0..3).map(move |axis| v * 3 + axis))
                .map(|i| g[i] * g[i])
                .sum::<f64>()
                .sqrt()
        };

        history.push(current);
        run = iteration + 1;
        if iteration == 0 {
            initial_loss = current;
            initial_norm = free_norm(&g);
        }

        let norm = free_norm(&g);
        if initial_norm > 0.0 && norm <= initial_norm * settings.convergence {
            converged = true;
            stopped_because = format!(
                "the gradient fell to {:.2e} of its initial magnitude",
                norm / initial_norm
            );
            break;
        }

        // Adam, with the standard bias correction. Without the correction the
        // first several steps are heavily damped, which on a short run is most
        // of the run.
        let t = (iteration + 1) as f64;
        let bias1 = 1.0 - settings.beta1.powf(t);
        let bias2 = 1.0 - settings.beta2.powf(t);

        for v in 0..mesh.num_vertices() {
            if pinned[v] {
                continue;
            }
            let mut moved = mesh.positions[v];
            for (axis, coordinate) in moved.c.iter_mut().enumerate() {
                let i = v * 3 + axis;
                first_moment[i] = settings.beta1 * first_moment[i] + (1.0 - settings.beta1) * g[i];
                second_moment[i] =
                    settings.beta2 * second_moment[i] + (1.0 - settings.beta2) * g[i] * g[i];

                let m = first_moment[i] / bias1;
                let v_hat = second_moment[i] / bias2;
                *coordinate -= step * m / (v_hat.sqrt() + settings.epsilon);
            }

            // Trust region, applied per vertex against its starting position.
            if let Some(limit) = trust {
                let displacement = moved - start[v];
                let distance = displacement.length();
                if distance > limit {
                    moved = start[v] + displacement * (limit / distance);
                }
            }
            mesh.positions[v] = moved;
        }
    }

    let final_loss = *history.last().unwrap_or(&initial_loss);
    Ok(OptimizeReport {
        initial_loss,
        final_loss,
        iterations_run: run,
        converged,
        history,
        stopped_because,
    })
}

/// A weighted sum of loss terms.
///
/// Geometric objectives are always a compromise — fit the data, but stay smooth;
/// match the target, but keep the triangles usable — and the weights are where
/// the compromise lives. Making the combination an explicit type rather than a
/// closure means the weights can be reported, logged and tuned by an agent
/// without rewriting the objective.
pub struct Objective {
    #[allow(clippy::type_complexity)]
    terms: Vec<(
        String,
        f64,
        Box<dyn Fn(&Mesh<Var>, &igc_geom::Adjacency, &Norm) -> Result<Var>>,
    )>,
}

/// The model's own size, so every term can be made dimensionless.
///
/// ## Why the terms have to be normalised
///
/// Written directly, the terms of a geometric objective have different physical
/// dimensions: a Laplacian energy is a sum of squared lengths, and a volume
/// error is a squared *volume*. Their ratio therefore scales as the fourth power
/// of the model's size, so a weight tuned on a part in metres is wrong by
/// 10<sup>12</sup> on the same part in millimetres.
///
/// That is not hypothetical. A 40 mm CAD bracket with `hold_volume = 50` could
/// not be smoothed at all, because the volume term outweighed everything else;
/// the identical shape written in metres smoothed by 61%; and in micrometres the
/// objective became stiff enough that the optimiser diverged outright. Same
/// shape, same weights, three different answers — decided purely by the unit the
/// file happened to use.
///
/// So each built-in term divides by the appropriate power of the model's size,
/// captured here. Every term then measures a *fraction* — squared relative
/// displacement, squared relative volume error — and a weight means the same
/// thing at any scale. It is the same reasoning as [`igc_core::Tolerance`] and
/// [`AdamSettings::relative_step`], applied to the objective.
///
/// ## Why it is captured once and treated as a constant
///
/// The normaliser comes from the mesh as it was at the *start* of the run, and
/// never carries a gradient. Both matter. If it were recomputed each iteration
/// the loss would not be comparable between iterations and the convergence test
/// would be meaningless; if it were differentiable, the optimiser could reduce
/// the loss by shrinking the model to make its own errors look small, which is
/// the exact failure the volume term exists to prevent.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Norm {
    /// Bounding diagonal: the model's characteristic length.
    pub diagonal: f64,
    /// Vertex count, so a term summed per vertex does not grow with refinement.
    pub vertices: f64,
    /// Enclosed volume, for the volume term.
    pub volume: f64,
}

impl Norm {
    /// Capture a mesh's scale.
    pub fn for_mesh<S: igc_autodiff::Scalar>(mesh: &Mesh<S>) -> Self {
        let bounds = mesh.bounds();
        let diagonal = if bounds.is_empty() {
            1.0
        } else {
            bounds.diagonal().value()
        };
        Self {
            // A degenerate model must not produce a division by zero; a unit
            // scale simply leaves such a term unnormalised, which is correct
            // because there is no size to normalise against.
            diagonal: if diagonal > 1e-12 { diagonal } else { 1.0 },
            vertices: (mesh.num_vertices().max(1)) as f64,
            volume: {
                let v = mesh.signed_volume().value().abs();
                if v > 1e-12 { v } else { 1.0 }
            },
        }
    }

    /// Divisor for a term that sums a squared length over vertices.
    fn squared_length_per_vertex(&self) -> f64 {
        self.vertices * self.diagonal * self.diagonal
    }
}

impl Default for Objective {
    fn default() -> Self {
        Self::new()
    }
}

impl Objective {
    pub fn new() -> Self {
        Self { terms: Vec::new() }
    }

    /// Add a weighted term.
    ///
    /// The term receives connectivity that has already been built for this
    /// evaluation, so a term that needs neighbours does not rebuild it — which
    /// inside an optimisation loop is the difference between one pass and one
    /// per iteration.
    /// The term also receives the model's [`Norm`], so a custom term can make
    /// itself dimensionless the same way the built-in ones do. A term that
    /// ignores it is not wrong — it is simply one whose weight is tied to the
    /// units of the file it was tuned on.
    pub fn term(
        mut self,
        name: impl Into<String>,
        weight: f64,
        f: impl Fn(&Mesh<Var>, &igc_geom::Adjacency, &Norm) -> Result<Var> + 'static,
    ) -> Self {
        self.terms.push((name.into(), weight, Box::new(f)));
        self
    }

    /// Smoothness, via the Laplacian energy.
    pub fn smoothness(self, weight: f64) -> Self {
        self.term("smoothness", weight, |m, adjacency, norm| {
            Ok(crate::smooth::laplacian_energy_with(m, adjacency)
                / Var::constant(norm.squared_length_per_vertex()))
        })
    }

    /// Evenness of tessellation, via edge-length variance.
    pub fn even_edges(self, weight: f64) -> Self {
        self.term("even_edges", weight, |m, adjacency, norm| {
            Ok(crate::smooth::edge_length_energy_with(m, adjacency)
                / Var::constant(norm.squared_length_per_vertex()))
        })
    }

    /// Fit to a point cloud, via the symmetric Chamfer distance.
    pub fn fit_to_cloud(self, weight: f64, cloud: igc_geom::PointCloud<f64>) -> Self {
        let lifted = igc_geom::PointCloud::from_points(
            cloud
                .positions
                .iter()
                .map(|p| {
                    Vec3::new(
                        Var::constant(p.x()),
                        Var::constant(p.y()),
                        Var::constant(p.z()),
                    )
                })
                .collect(),
        );
        self.term("fit_to_cloud", weight, move |m, _, norm| {
            Ok(crate::distance::chamfer_distance(m, &lifted)?
                / Var::constant(norm.diagonal * norm.diagonal))
        })
    }

    /// Hold the enclosed volume at a target.
    ///
    /// The term that stops a fitting objective from quietly shrinking the model,
    /// which every distance-based loss will otherwise do.
    pub fn target_volume(self, weight: f64, target: f64) -> Self {
        self.term("target_volume", weight, move |m, _, _| {
            // Relative, not absolute: a squared volume scales as the sixth power
            // of the model's size, so an absolute form makes this term's weight
            // mean something different in every unit. Dividing by the target
            // makes it a squared *fractional* volume error — 0.01 means "one
            // percent out" whatever the part is measured in.
            //
            // The target is divided by rather than the captured norm, because
            // the target is what the caller actually asked to hold, and the two
            // differ whenever a caller asks for a volume the mesh does not
            // currently have.
            let scale = if target.abs() > 1e-12 {
                target.abs()
            } else {
                1.0
            };
            let difference = (m.signed_volume() - Var::constant(target)) / Var::constant(scale);
            Ok(difference * difference)
        })
    }

    /// Evaluate the whole objective.
    ///
    /// Connectivity is built once here and shared by every term, rather than
    /// each term deriving it for itself.
    pub fn evaluate(&self, mesh: &Mesh<Var>) -> Result<Var> {
        let adjacency = igc_geom::Adjacency::build(mesh);
        self.evaluate_with(mesh, &adjacency, &Norm::for_mesh(mesh))
    }

    /// Evaluate against connectivity the caller already has.
    pub fn evaluate_with(
        &self,
        mesh: &Mesh<Var>,
        adjacency: &igc_geom::Adjacency,
        norm: &Norm,
    ) -> Result<Var> {
        let mut total = Var::constant(0.0);
        for (_, weight, f) in &self.terms {
            total += f(mesh, adjacency, norm)? * Var::constant(*weight);
        }
        Ok(total)
    }

    /// Each term's value at the current state, for reporting which part of a
    /// compromise is dominating.
    pub fn breakdown(&self, mesh: &Mesh<Var>) -> Result<Vec<(String, f64)>> {
        let adjacency = igc_geom::Adjacency::build(mesh);
        let norm = Norm::for_mesh(mesh);
        self.terms
            .iter()
            .map(|(name, weight, f)| {
                Ok((name.clone(), f(mesh, &adjacency, &norm)?.value() * weight))
            })
            .collect()
    }

    pub fn term_names(&self) -> Vec<&str> {
        self.terms.iter().map(|(n, _, _)| n.as_str()).collect()
    }
}

/// Minimise an [`Objective`].
pub fn minimize_objective(
    mesh: &mut Mesh<f64>,
    objective: &Objective,
    settings: AdamSettings,
    constraints: &Constraints,
) -> Result<OptimizeReport> {
    // Optimisation moves vertices; it never changes which vertices are joined.
    // So connectivity is built once for the whole run rather than once per
    // iteration, which is the single largest cost in a long optimisation.
    let adjacency = igc_geom::Adjacency::build(mesh);
    // Captured from the mesh as it starts, so the loss stays comparable between
    // iterations and the optimiser cannot shrink the model to flatter its own
    // normaliser. See [`Norm`].
    let norm = Norm::for_mesh(mesh);
    minimize(mesh, settings, constraints, |m| {
        objective.evaluate_with(m, &adjacency, &norm)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_geom::{PointCloud, primitives};

    #[test]
    fn the_same_shape_optimises_the_same_way_in_any_unit() {
        // The defect this normalisation exists to fix. Before it, this exact
        // comparison gave: micrometres diverged, millimetres improved by 0.0%,
        // metres by 60.8% — one shape, one set of weights, three answers chosen
        // by nothing but the unit the file happened to use.
        let mut improvements = Vec::new();
        for scale in [1e-3, 1.0, 1e3] {
            let mut mesh = primitives::box_mesh::<f64>(Vec3::splat(scale));
            let volume = mesh.signed_volume();
            let report = minimize_objective(
                &mut mesh,
                &Objective::new()
                    .smoothness(1.0)
                    .even_edges(0.1)
                    .target_volume(50.0, volume),
                AdamSettings {
                    iterations: 120,
                    ..Default::default()
                },
                &Constraints::default(),
            )
            .unwrap();

            assert!(
                !report.diverged(),
                "diverged at scale {scale}: {}",
                report.summary()
            );
            improvements.push(report.improvement());
        }

        let spread = improvements
            .iter()
            .fold(f64::NEG_INFINITY, |a, b| a.max(*b))
            - improvements.iter().fold(f64::INFINITY, |a, b| a.min(*b));
        assert!(
            spread < 0.02,
            "a millionfold change of unit must not change the outcome: {improvements:?}"
        );
    }

    #[test]
    fn holding_the_volume_works_at_any_scale() {
        for scale in [1e-3, 1.0, 1e3] {
            let mut mesh = primitives::box_mesh::<f64>(Vec3::splat(scale));
            let before = mesh.signed_volume();

            minimize_objective(
                &mut mesh,
                &Objective::new().smoothness(1.0).target_volume(50.0, before),
                AdamSettings {
                    iterations: 120,
                    ..Default::default()
                },
                &Constraints::default(),
            )
            .unwrap();

            let kept = mesh.signed_volume() / before;
            assert!(
                (kept - 1.0).abs() < 0.02,
                "at scale {scale} the volume went to {:.1}% of its target",
                kept * 100.0
            );
        }
    }

    #[test]
    fn a_run_that_got_worse_says_so_rather_than_reporting_a_negative_percentage() {
        let report = OptimizeReport {
            initial_loss: 1.0,
            final_loss: 1e12,
            iterations_run: 150,
            converged: false,
            history: vec![1.0, 1e12],
            stopped_because: "reached the iteration limit".into(),
        };

        assert!(report.diverged());
        let summary = report.summary();
        assert!(summary.contains("WORSE"), "{summary}");
        assert!(summary.contains("diverged"), "{summary}");
        // "-99999999900.0% better" is not a description of what happened.
        assert!(!summary.contains("% better"), "{summary}");
        // It must also say what to do about it.
        assert!(summary.contains("relative_step"), "{summary}");

        let fine = OptimizeReport {
            final_loss: 0.5,
            ..report
        };
        assert!(!fine.diverged());
        assert!(
            fine.summary().contains("50.0% better"),
            "{}",
            fine.summary()
        );
    }

    #[test]
    fn a_noisy_mesh_is_smoothed_by_descending_the_smoothness_term() {
        let mut mesh = primitives::sphere_mesh::<f64>(1.0, 24, 12);
        let mut state = 0xDEADBEEFu64;
        for p in &mut mesh.positions {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            *p *= 1.0 + ((state >> 33) as f64 / (1u64 << 31) as f64 - 1.0) * 0.08;
        }

        let before = crate::smooth::laplacian_energy(&mesh);
        let objective = Objective::new().smoothness(1.0);
        let report = minimize_objective(
            &mut mesh,
            &objective,
            AdamSettings {
                iterations: 60,
                relative_step: 5e-3,
                ..Default::default()
            },
            &Constraints::default(),
        )
        .unwrap();

        assert!(
            report.final_loss < report.initial_loss,
            "{}",
            report.summary()
        );
        assert!(crate::smooth::laplacian_energy(&mesh) < before);
        mesh.validate().unwrap();
    }

    #[test]
    fn a_mesh_is_fitted_to_a_point_cloud() {
        // A sphere of radius 1.3 pulled onto a cloud sampled from radius 1.
        let target = primitives::sphere_mesh::<f64>(1.0, 32, 16);
        let cloud = PointCloud::from_points(target.positions.clone());

        let mut mesh = primitives::sphere_mesh::<f64>(1.3, 32, 16);
        let objective = Objective::new()
            .fit_to_cloud(1.0, cloud.clone())
            .smoothness(0.01);

        let report = minimize_objective(
            &mut mesh,
            &objective,
            AdamSettings {
                iterations: 120,
                relative_step: 4e-3,
                ..Default::default()
            },
            &Constraints::default(),
        )
        .unwrap();

        assert!(report.improvement() > 0.5, "{}", report.summary());

        // The mean radius should have moved most of the way from 1.3 to 1.
        let mean =
            mesh.positions.iter().map(|p| p.length()).sum::<f64>() / mesh.num_vertices() as f64;
        assert!(mean < 1.15, "mean radius is still {mean}");
        assert!(mean > 0.9, "overshot to {mean}");
    }

    #[test]
    fn pinned_vertices_do_not_move() {
        let mut mesh = primitives::plane_mesh::<f64>(2.0, 2.0, 6, 6);
        for (i, p) in mesh.positions.iter_mut().enumerate() {
            p.c[1] = if i % 3 == 0 { 0.2 } else { -0.1 };
        }

        let pinned: Vec<u32> = (0..8).collect();
        let before: Vec<_> = pinned.iter().map(|v| mesh.positions[*v as usize]).collect();

        minimize_objective(
            &mut mesh,
            &Objective::new().smoothness(1.0),
            AdamSettings {
                iterations: 30,
                relative_step: 1e-2,
                ..Default::default()
            },
            &Constraints::pinning(pinned.clone()),
        )
        .unwrap();

        for (v, original) in pinned.iter().zip(before) {
            assert_eq!(mesh.positions[*v as usize], original);
        }
    }

    #[test]
    fn a_trust_region_bounds_how_far_any_vertex_travels() {
        let mut mesh = primitives::sphere_mesh::<f64>(1.0, 16, 8);
        let start = mesh.positions.clone();
        let scale = mesh.bounds().diagonal();

        minimize_objective(
            &mut mesh,
            // A deliberately aggressive objective.
            &Objective::new().target_volume(1.0, 100.0),
            AdamSettings {
                iterations: 50,
                relative_step: 0.1,
                ..Default::default()
            },
            &Constraints {
                max_relative_displacement: Some(0.01),
                ..Default::default()
            },
        )
        .unwrap();

        let limit = 0.01 * scale;
        for (before, after) in start.iter().zip(&mesh.positions) {
            assert!(
                (*after - *before).length() <= limit * 1.000001,
                "a vertex moved {} with a limit of {limit}",
                (*after - *before).length()
            );
        }
    }

    #[test]
    fn the_volume_term_resists_the_shrinkage_a_fitting_term_causes() {
        let mesh = primitives::sphere_mesh::<f64>(1.0, 20, 10);
        let volume = mesh.signed_volume();

        let mut unconstrained = mesh.clone();
        minimize_objective(
            &mut unconstrained,
            &Objective::new().smoothness(1.0),
            AdamSettings {
                iterations: 80,
                relative_step: 1e-2,
                ..Default::default()
            },
            &Constraints::default(),
        )
        .unwrap();

        let mut constrained = mesh.clone();
        minimize_objective(
            &mut constrained,
            &Objective::new().smoothness(1.0).target_volume(50.0, volume),
            AdamSettings {
                iterations: 80,
                relative_step: 1e-2,
                ..Default::default()
            },
            &Constraints::default(),
        )
        .unwrap();

        let loose = (unconstrained.signed_volume() - volume).abs();
        let held = (constrained.signed_volume() - volume).abs();
        assert!(
            held < loose,
            "constrained drifted {held}, unconstrained {loose}"
        );
    }

    #[test]
    fn convergence_stops_the_run_early_and_says_so() {
        // Starting from an already-smooth mesh, the smoothness gradient collapses
        // almost immediately.
        let mut mesh = primitives::plane_mesh::<f64>(2.0, 2.0, 4, 4);
        let hold_the_edges = Constraints::pinning_boundary(&mesh);
        let report = minimize_objective(
            &mut mesh,
            &Objective::new().smoothness(1.0),
            AdamSettings {
                iterations: 500,
                convergence: 0.5,
                ..Default::default()
            },
            &hold_the_edges,
        )
        .unwrap();

        assert!(report.converged, "{}", report.summary());
        assert!(report.iterations_run < 500);
        assert!(
            report.stopped_because.contains("gradient"),
            "{}",
            report.summary()
        );
    }

    #[test]
    fn a_breakdown_shows_which_term_dominates() {
        let mesh = primitives::sphere_mesh::<f64>(1.0, 12, 6);
        let objective = Objective::new().smoothness(1.0).even_edges(1000.0);

        let _scope = Tape::scope();
        let (differentiable, _) = mesh.as_variables();
        let parts = objective.breakdown(&differentiable).unwrap();

        assert_eq!(objective.term_names(), vec!["smoothness", "even_edges"]);
        assert_eq!(parts.len(), 2);
        assert!(parts.iter().all(|(_, v)| v.is_finite()));
        assert!(
            parts[1].1 > parts[0].1,
            "the heavily weighted term should dominate"
        );
    }

    #[test]
    fn a_non_finite_loss_is_reported_rather_than_propagated() {
        let mut mesh = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let err = minimize(
            &mut mesh,
            AdamSettings::default(),
            &Constraints::default(),
            |_| Ok(Var::constant(f64::NAN)),
        )
        .unwrap_err();

        assert_eq!(err.kind(), "numerical");
        assert!(err.to_string().contains("degenerate"), "{err}");
    }

    #[test]
    fn an_empty_mesh_or_zero_iterations_is_refused() {
        let mut empty = Mesh::<f64>::new();
        assert!(
            minimize(
                &mut empty,
                AdamSettings::default(),
                &Constraints::default(),
                |_| Ok(Var::constant(0.0))
            )
            .is_err()
        );

        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        assert!(
            minimize(
                &mut cube,
                AdamSettings {
                    iterations: 0,
                    ..Default::default()
                },
                &Constraints::default(),
                |_| Ok(Var::constant(0.0))
            )
            .is_err()
        );
    }

    #[test]
    fn tape_memory_stays_bounded_across_many_iterations() {
        // The property that makes long runs possible: each iteration's tape is
        // reclaimed, so the hundredth costs no more than the first.
        let mut mesh = primitives::sphere_mesh::<f64>(1.0, 16, 8);
        let before = Tape::stats().nodes;

        minimize_objective(
            &mut mesh,
            &Objective::new().smoothness(1.0),
            AdamSettings {
                iterations: 50,
                ..Default::default()
            },
            &Constraints::default(),
        )
        .unwrap();

        assert_eq!(Tape::stats().nodes, before, "the tape must not accumulate");
    }
}
