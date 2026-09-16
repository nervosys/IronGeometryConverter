//! Fitting a mesh to a distance field, which is the direction a model works in.
//!
//! The existing `fit_cage_to_scan` example fits geometry to *measured points* —
//! the classical inspection problem. This one fits geometry to a **field**,
//! which is what a generative model actually emits. A network trained on signed
//! distance does not hand back a mesh or a point cloud; it hands back a value
//! per query, and turning that into something manufacturable is usually done by
//! marching cubes and then repaired by hand.
//!
//! Here the loss is computed entirely in the encoded domain. Nothing in it
//! mentions a vertex. The gradient finds them anyway, because the encoding is
//! made of ordinary geometric functions written once, generic over the scalar
//! type — so the mesh deforms until *its own encoding* matches the target's,
//! and what comes out is a mesh that was valid at every step.
//!
//! ## Why the loss is not just the field difference
//!
//! The obvious loss — mean squared difference over every cell — collapses the
//! mesh. Measured, not guessed: signed volume went 4.07, 3.38, 2.72, 0.17, and
//! at the thirty-first evaluation the surface had turned inside out and
//! `SignedDistance::build` refused it. Three things combine to produce that,
//! and each is worth knowing before writing any loss on a field.
//!
//! **A truncated field has no gradient beyond its own band.** Only distances
//! within `BAND` of the surface carry a derivative; past it the value
//! saturates. Where the candidate and the target are further apart than that,
//! both values sit pinned at opposite ends of the band — a constant difference
//! with a zero derivative — and nothing pushes the surface toward the answer.
//!
//! Widening the band does not rescue it: in an untruncated field every distant
//! cell measures the same few triangles, and together they pull hard enough to
//! drive the mesh through itself sooner.
//!
//! So a field fit is a **refinement, not a search**. The starting surface has
//! to lie within the band of the target almost everywhere, which is the regime
//! the technique is actually used in — tightening a generated mesh against a
//! model's output, not discovering a shape from scratch. The first version of
//! this example asked a unit sphere to become a 1.6 x 1.0 x 0.55 ellipsoid,
//! which is four times the band away along x. It could not converge and it was
//! not close: 32.8% off the loss and the worst deviation unchanged, 0.4500 to
//! 0.4421. That is the method's limit, not a tuning problem, and no step size
//! fixes it — raising the step only made the run diverge outright.
//!
//! **Adam does not care that the gradient is small.** Its per-parameter
//! normalisation means a near-vanishing gradient still produces a step of the
//! full `relative_step` times the model size, so a weak one-sided signal
//! marches at full speed instead of petering out.
//!
//! **A data term alone is under-constrained.** Nothing in "match these values"
//! says the shape should keep its bulk. So the fit holds volume as well, and it
//! takes the volume to hold from the *field*, by counting the cells the model
//! marked inside. That number is available to anything holding the model's
//! output; the target mesh is never consulted.
//!
//! The volume term compares a ratio, so its weight means the same thing at any
//! scale, and its reference is captured once and carries no derivative — both
//! for the reason `iron_ops::Norm` exists: a normaliser computed from the thing
//! being optimised is one the optimiser can cheat.
//!
//! Run with:
//!
//! ```text
//! cargo run --release -p iron-encode --example fit_to_field
//! ```

use iron_autodiff::{Scalar, Var};
use iron_core::{Result, Vec3};
use iron_encode::{Canonical, GridSpec, Normalization, SignedDistance, sdf_grid};
use iron_geom::{Mesh, primitives};
use iron_ops::optimize::Norm;
use iron_ops::{AdamSettings, Constraints, Objective, minimize};

/// How far either side of the surface the loss looks, in canonical units.
///
/// One canonical unit is the model's longest half-extent, so this is a band of
/// about a quarter of the part's own size — comfortably wider than the
/// deformation being asked for, which is what the gradient needs.
const BAND: f64 = 0.25;

/// Weight on keeping the volume the model asked for.
///
/// Every term here is dimensionless, so these are plain statements of how much
/// one matters against another rather than numbers to be retuned per model.
const HOLD_VOLUME: f64 = 1.0;

/// Weight on keeping the surface smooth.
///
/// Not optional. A field loss is *sparse per vertex*: each grid cell measures
/// its one nearest triangle, so a vertex receives a gradient only on the
/// iterations where it happens to own the nearest triangle for some cell. Adam
/// normalises per parameter, so those intermittent gradients produce full-size
/// steps in near-arbitrary directions; the surface roughens, roughening raises
/// the field term, and the run climbs away from the answer. Measured without
/// this term, the loss went from 0.0028 to 0.1218 over 300 iterations.
const SMOOTHNESS: f64 = 1.0;

/// The shape the "model" is asking for: a sphere stretched along x and
/// flattened in z.
///
/// Not reachable by any uniform scale, so the fit has to move vertices
/// differently in every direction — but within `BAND` of the starting sphere
/// everywhere, which is what makes it a refinement the gradient can actually
/// carry out. See the note on truncation above.
fn target_shape() -> Mesh<f64> {
    let mut mesh = primitives::sphere_mesh::<f64>(1.0, 64, 32);
    for p in &mut mesh.positions {
        *p = Vec3::new(p.x() * 1.25, p.y(), p.z() * 0.8);
    }
    mesh
}

fn main() -> Result<()> {
    // ---------------------------------------------------------- the target
    //
    // Standing in for a network's output: a signed distance value per grid
    // cell, and nothing else. The mesh it was sampled from is kept only to
    // check the answer at the end — the fit never sees it.
    let target_mesh = target_shape();
    let frame = Normalization::fit(&target_mesh, Canonical::UnitCube)?;
    // Truncated at the same band the loss clamps to, so the cells beyond it
    // are never computed rather than computed and thrown away. The cell
    // diagonal here is 0.180, comfortably inside the 0.25 band the
    // truncation requires.
    let spec = GridSpec::new(24)
        .with_half_extent(1.25)
        .truncated_at(BAND);

    let target: Vec<f64> = {
        let field = SignedDistance::build(&target_mesh)?;
        sdf_grid(&target_mesh, spec, &frame, &field)?
            .values
            .into_iter()
            .map(|d| d.clamp(-BAND, BAND))
            .collect()
    };

    // The volume the model is asking for, read out of its own output: every
    // cell it marked negative is a cell it considers solid. Truncation clamps
    // the magnitudes but not the signs, so this survives it.
    let target_volume = {
        let inside = target.iter().filter(|d| **d < 0.0).count() as f64;
        let cell = spec.cell_size().powi(3);
        inside * cell * frame.scale().powi(3)
    };

    // ------------------------------------------------------- the candidate
    let mut mesh = primitives::sphere_mesh::<f64>(1.0, 24, 12);

    println!(
        "target field   {}^3 cells over +/-{} canonical units, truncated at +/-{BAND}",
        spec.resolution, spec.half_extent
    );
    println!(
        "candidate      {} vertices ({} parameters), {} faces",
        mesh.num_vertices(),
        mesh.num_vertices() * 3,
        mesh.num_faces()
    );
    println!(
        "worst deviation {:.4} before fitting\n",
        worst_deviation(&mesh, &target_mesh)?
    );

    // The frame is the *target's*, captured once and shared. Refitting it to
    // the candidate each iteration would let the optimiser lower the loss by
    // rescaling rather than by changing shape, which is the failure
    // normalisation exists to prevent.
    let settings = AdamSettings {
        iterations: 300,
        relative_step: 5e-4,
        ..Default::default()
    };
    // Measured against the model's bounding diagonal, so 0.15 on a unit sphere
    // is about a quarter of its radius. The first attempt used 0.5, which
    // permits 1.7 units of travel on a body of radius 1 — far enough to pass
    // through the centre, which is not a trust region at all.
    let constraints = Constraints {
        max_relative_displacement: Some(0.25),
        ..Default::default()
    };

    // Both captured once, before the loop. The topology never changes, so the
    // connectivity is built once rather than per iteration; and a normaliser
    // recomputed from the moving mesh is one the optimiser can cheat, which is
    // the rule `iron_ops::Norm` exists to enforce.
    let adjacency = iron_geom::Adjacency::build(&mesh);
    let norm = Norm::for_mesh(&mesh);
    let regulariser = Objective::new().smoothness(SMOOTHNESS);

    let started = std::time::Instant::now();
    let report = minimize(&mut mesh, settings, &constraints, |candidate| {
        let field = SignedDistance::build(candidate)?;
        let grid = sdf_grid(candidate, spec, &frame, &field)?;

        // Mean squared difference between the two truncated fields. No vertex
        // appears anywhere in this expression.
        let band = Var::from_f64(BAND);
        let n = Var::from_f64(grid.len() as f64);
        let field_term: Var = grid
            .values
            .iter()
            .zip(&target)
            .map(|(got, want)| {
                let d = got.clamp(-band, band) - Var::from_f64(*want);
                d * d
            })
            .sum::<Var>()
            / n;

        // Hold the bulk the model asked for.
        let ratio = candidate.signed_volume() / Var::from_f64(target_volume);
        let volume_term = (ratio - Var::from_f64(1.0)).powi(2);

        // And keep the surface from tearing itself up under a sparse gradient.
        let smoothness = regulariser.evaluate_with(candidate, &adjacency, &norm)?;

        Ok(field_term + Var::from_f64(HOLD_VOLUME) * volume_term + smoothness)
    })?;

    println!("{}", report.summary());
    println!(
        "worst deviation {:.4} after fitting",
        worst_deviation(&mesh, &target_mesh)?
    );
    println!(
        "{} iterations in {:.2}s",
        report.iterations_run,
        started.elapsed().as_secs_f64()
    );

    // The result is still a mesh the rest of the engine will accept, which is
    // the whole argument for fitting in the geometric domain rather than
    // extracting a surface from a predicted field afterwards.
    SignedDistance::build(&mesh)?;
    println!("the fitted mesh is still closed and outward-wound");

    Ok(())
}

/// The largest distance from any vertex of `mesh` to the true target surface.
///
/// An independent check: it is measured against the target *mesh*, which the
/// loss never saw, so it cannot be satisfied by matching the field's
/// discretisation rather than the shape.
fn worst_deviation(mesh: &Mesh<f64>, target: &Mesh<f64>) -> Result<f64> {
    iron_ops::hausdorff_one_sided(&mesh.positions, target)
}
