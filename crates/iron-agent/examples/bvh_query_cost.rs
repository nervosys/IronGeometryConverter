//! Why a distance field costs what it does, by asking where the queries are.
//!
//! The workflow benchmark found that an SDF grid's per-cell cost grows about
//! 7.6x when the mesh grows 50x. A bounding-volume hierarchy's nearest-triangle
//! search is meant to be logarithmic, which predicts about 1.5x. Something is
//! defeating the pruning.
//!
//! The suspicion is the medial axis — the set of points with more than one
//! nearest point on the surface. Branch-and-bound works by discarding a subtree
//! once the box is further away than the best candidate found so far. Near the
//! centre of a sphere every triangle is at very nearly the same distance, so
//! there is no best candidate to discard anything with, and the search
//! degenerates toward visiting everything.
//!
//! This measures the same query at three kinds of position to find out, rather
//! than reasoning about it:
//!
//! - **near the surface**, where one triangle is clearly closest
//! - **near the centre**, on the medial axis, where thousands tie
//! - **well outside**, where the whole model is far and one subtree wins early
//!
//! If the hypothesis holds, the centre queries scale with the triangle count
//! and the others do not.
//!
//! ```text
//! cargo run --release -p iron-agent --example bvh_query_cost
//! ```

use std::time::Instant;

use iron_core::Vec3;
use iron_geom::{Mesh, primitives};
use iron_ops::Bvh;

const QUERIES: usize = 4_000;

fn sphere_of(target: usize) -> Mesh<f64> {
    let rings = ((target as f64 / 4.0).sqrt().round() as usize).max(4);
    primitives::sphere_mesh::<f64>(1.0, rings * 2, rings)
}

/// Deterministic points in a shell between two radii, so each set is the same
/// geometry at every mesh size and only the mesh is changing.
fn shell(count: usize, inner: f64, outer: f64) -> Vec<Vec3<f64>> {
    (0..count)
        .map(|i| {
            let t = i as f64;
            // A cheap spiral: no clustering, no randomness, same every run.
            let z = -1.0 + 2.0 * (i as f64 + 0.5) / count as f64;
            let r = (1.0 - z * z).max(0.0).sqrt();
            let theta = t * 2.399_963_229_728_653; // golden angle
            let radius = inner + (outer - inner) * ((t * 0.7).sin() * 0.5 + 0.5);
            Vec3::new(
                r * theta.cos() * radius,
                r * theta.sin() * radius,
                z * radius,
            )
        })
        .collect()
}

fn best_of(runs: usize, mut f: impl FnMut()) -> f64 {
    std::hint::black_box(f());
    let mut best = f64::INFINITY;
    for _ in 0..runs {
        let started = Instant::now();
        std::hint::black_box(f());
        best = best.min(started.elapsed().as_secs_f64());
    }
    best
}

fn main() {
    println!("BVH nearest-query cost by where the query sits");
    println!("fastest of 5 runs of {QUERIES} queries; ns is per query\n");

    let cases: [(&str, f64, f64); 3] = [
        ("near the surface", 0.97, 1.03),
        ("on the medial axis", 0.0, 0.08),
        ("well outside", 2.5, 4.0),
    ];

    println!(
        "   {:<22} {:>12} {:>12} {:>12}   growth",
        "position", "4k tri", "40k tri", "200k tri"
    );

    for (label, inner, outer) in cases {
        let points = shell(QUERIES, inner, outer);
        let mut per_query = Vec::new();

        for target in [4_000usize, 40_000, 200_000] {
            let mesh = sphere_of(target);
            let bvh = Bvh::build(&mesh);
            let bvh = match bvh {
                Ok(b) => b,
                Err(e) => {
                    println!("   {label}: could not build a BVH: {e}");
                    return;
                }
            };
            let seconds = best_of(5, || {
                for p in &points {
                    std::hint::black_box(bvh.nearest(*p));
                }
            });
            per_query.push(seconds * 1e9 / QUERIES as f64);
        }

        let growth = per_query[2] / per_query[0];
        println!(
            "   {:<22} {:>10.0}ns {:>10.0}ns {:>10.0}ns   x{:.1}",
            label, per_query[0], per_query[1], per_query[2], growth
        );
    }

    println!(
        "\n   A 50x mesh with a logarithmic search predicts about x1.5.\n   \
         Anything near x50 is visiting the whole model."
    );

    // ------------------------------------------------------------------
    // The same queries, bounded to a band around the surface — which is all a
    // truncated field ever needs.
    println!("\n\nthe same queries, bounded to 0.1 of the model (a truncated field)\n");
    println!(
        "   {:<22} {:>12} {:>12} {:>12}   growth",
        "position", "4k tri", "40k tri", "200k tri"
    );

    for (label, inner, outer) in cases {
        let points = shell(QUERIES, inner, outer);
        let mut per_query = Vec::new();

        for target in [4_000usize, 40_000, 200_000] {
            let mesh = sphere_of(target);
            let Ok(bvh) = Bvh::build(&mesh) else { return };
            let seconds = best_of(5, || {
                for p in &points {
                    std::hint::black_box(bvh.nearest_within(*p, 0.1));
                }
            });
            per_query.push(seconds * 1e9 / QUERIES as f64);
        }

        let growth = per_query[2] / per_query[0];
        println!(
            "   {:<22} {:>10.0}ns {:>10.0}ns {:>10.0}ns   x{:.1}",
            label, per_query[0], per_query[1], per_query[2], growth
        );
    }

    println!(
        "\n   A query with no triangle inside the band should cost almost nothing:\n   \
         the root box is further away than the limit, so the model is never visited."
    );
}
