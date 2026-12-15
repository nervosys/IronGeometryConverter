//! Times decimation at several mesh sizes, to confirm it is not quadratic.
//!
//! An `O(F^2)` implementation looks perfectly healthy on the meshes a unit test
//! can afford and hangs on a real one, so the scaling is checked directly
//! rather than inferred from a single timing.

use igc_geom::primitives;
use std::time::Instant;

fn main() {
    println!(
        "{:>8}  {:>10}  {:>9}  {:>8}",
        "faces", "seconds", "us/face", "ratio"
    );
    let mut previous: Option<(f64, f64)> = None;

    for segments in [32usize, 64, 96, 128] {
        let mesh = primitives::sphere_mesh::<f64>(1.0, segments, segments / 2);
        let faces = mesh.num_faces() as f64;

        let mut work = mesh.clone();
        let started = Instant::now();
        let report = igc_ops::quadric_decimate(&mut work, mesh.num_faces() / 4).unwrap();
        let seconds = started.elapsed().as_secs_f64();

        let ratio = match previous {
            // Quadratic scaling would show a ratio near 4 when the face count
            // doubles; linearithmic stays near 2.
            Some((before_faces, before_seconds)) => {
                let growth = faces / before_faces;
                (seconds / before_seconds) / growth
            }
            None => 1.0,
        };
        println!(
            "{:>8}  {:>10.3}  {:>9.2}  {:>8.2}",
            report.faces_before,
            seconds,
            seconds / faces * 1e6,
            ratio
        );
        previous = Some((faces, seconds));
    }
}
