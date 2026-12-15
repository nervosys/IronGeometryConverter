//! Fitting a coarse control cage to a scan, by gradient descent.
//!
//! This is the pattern the engine exists to make fast, end to end.
//!
//! ## The problem
//!
//! A generative model produces geometry that is approximately right. Making it
//! exactly right — matching a scan, a clearance, a mating face — is usually done
//! by regenerating and re-measuring, which is slow and converges badly because
//! the generator has no gradient.
//!
//! ## The approach here
//!
//! Optimise a *cage* rather than the surface. Eight cage vertices, subdivided
//! twice, drive a 192-face surface of 98 vertices. The loss is measured on the
//! fine surface and the gradient flows back through the subdivision to the cage,
//! so the search has 24 parameters instead of 294 — and every one of them moves
//! a large, smooth region rather than a single triangle.
//!
//! The ratio is what matters, and it grows with refinement: a third level would
//! make it 24 against 1,154.
//!
//! None of this needs a hand-derived gradient. Subdivision, Chamfer distance and
//! the smoothness term are ordinary geometric functions written once, generic
//! over the scalar type; the tape does the rest.
//!
//! Run with:
//!
//!     cargo run --release -p igc-ops --example fit_cage_to_scan

use igc_core::Vec3;
use igc_geom::{Mesh, PointCloud, primitives};
use igc_ops::{AdamSettings, Constraints, minimize};

/// How far the fitted surface is from the scan, as a plain number.
fn deviation(surface: &Mesh<f64>, scan: &PointCloud<f64>) -> f64 {
    igc_ops::hausdorff_one_sided(&scan.positions, surface).unwrap_or(f64::INFINITY)
}

fn main() {
    // --- the target -------------------------------------------------------
    //
    // A "scan": points sampled from a sphere of radius 1.2. Nothing tells the
    // optimiser what shape this is; it only ever sees the points.
    let target = primitives::sphere_mesh::<f64>(1.2, 48, 24);
    let scan = PointCloud::from_points(target.positions.clone());

    // --- the generative starting point ------------------------------------
    //
    // A cage of eight vertices. Subdivided twice it is already a rounded blob,
    // which is what a generative model typically hands over: the right idea at
    // the wrong size and shape.
    let mut cage = primitives::box_mesh::<f64>(Vec3::splat(1.0));

    let refine = |cage: &Mesh<f64>| igc_ops::loop_subdivide_n(cage, 2).expect("cage subdivides");

    let before_surface = refine(&cage);
    let before = deviation(&before_surface, &scan);

    println!(
        "cage            {} vertices ({} parameters)",
        cage.num_vertices(),
        cage.num_vertices() * 3
    );
    println!("driven surface  {} faces", before_surface.num_faces());
    println!("scan            {} points", scan.len());
    println!("worst deviation {before:.4} before fitting\n");

    // --- the objective ----------------------------------------------------
    //
    // Fit the scan, stay smooth. The smoothness term is what stops the cage
    // from developing spikes that satisfy the nearest few points and nothing
    // else; the weight is the whole compromise.
    let lifted = PointCloud::from_points(
        scan.positions
            .iter()
            .map(|p| {
                Vec3::new(
                    igc_autodiff::Var::constant(p.x()),
                    igc_autodiff::Var::constant(p.y()),
                    igc_autodiff::Var::constant(p.z()),
                )
            })
            .collect(),
    );

    let started = std::time::Instant::now();
    let report = minimize(
        &mut cage,
        AdamSettings {
            iterations: 120,
            relative_step: 8e-3,
            ..Default::default()
        },
        &Constraints::default(),
        |cage| {
            // The loss is evaluated on the *fine* surface, and the gradient
            // flows back through the subdivision to the eight cage vertices.
            let surface = igc_ops::loop_subdivide_n(cage, 2)?;
            let fit = igc_ops::chamfer_distance(&surface, &lifted)?;
            let smooth = igc_ops::smooth::laplacian_energy(&surface);
            Ok(fit + smooth * igc_autodiff::Var::constant(0.05))
        },
    )
    .expect("the objective is well posed");
    let elapsed = started.elapsed();

    // --- what it achieved -------------------------------------------------
    let after_surface = refine(&cage);
    let after = deviation(&after_surface, &scan);

    println!("{}", report.summary());
    println!(
        "worst deviation {before:.4} -> {after:.4}  ({:.0}% closer)",
        (1.0 - after / before) * 100.0
    );
    println!(
        "{} iterations in {:.2}s",
        report.iterations_run,
        elapsed.as_secs_f64()
    );

    // The cage has grown toward the sphere it never saw directly.
    let radius =
        cage.positions.iter().map(|p| p.length()).sum::<f64>() / cage.num_vertices() as f64;
    println!(
        "\nmean cage radius {radius:.4} (started at {:.4})",
        0.5 * 3f64.sqrt()
    );

    assert!(after < before, "the fit must improve");
}
