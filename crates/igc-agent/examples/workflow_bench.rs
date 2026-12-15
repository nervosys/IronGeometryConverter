//! What the intended workflows actually cost.
//!
//! ## Method, stated because a benchmark without one is a rumour
//!
//! The headline figure is the **fastest of several runs**, not the mean or the
//! median. That is deliberate and it is not cherry-picking: contention only
//! ever *adds* time. Another process stealing the core, a page fault, a
//! scheduler decision — every one of them makes a run slower and none makes it
//! faster, so the minimum is the closest estimate of what the work actually
//! costs and the only figure that stays stable on a machine doing other things.
//! The median and the spread are printed beside it as a health check: when the
//! spread is large, the machine was busy and even the minimum should be read
//! with suspicion.
//!
//! The first version of this benchmark reported medians and produced spreads of
//! +/-130%, because the machine was at 93% CPU with sixteen other build
//! processes on it. The numbers were measuring the neighbours.
//!
//! ## Reading the scaling table
//!
//! Wall-clock alone cannot tell you whether an operation is well behaved, so
//! each stage declares the complexity it is *supposed* to have and the table
//! checks the observed growth against that expectation. An `O(n log n)` stage
//! whose per-element cost climbs is fine; a linear one that does the same is
//! not.
//!
//! A row above its allowance is a candidate and not a verdict. Each stage here
//! is timed in its own block, so a busy patch on a shared machine can land
//! entirely on one size and invent a ratio — this benchmark produced x2.91 and
//! x6.30 for the same stage on identical code. `scaling_probe` is the companion
//! that settles it: it interleaves the sizes and measures against a control
//! that is known to be linear.
//!
//! Build in release. A debug build measures the borrow checker's bookkeeping:
//!
//! ```text
//! cargo run --release -p igc-agent --example workflow_bench
//! ```

use std::time::{Duration, Instant};

use igc_encode::{Canonical, GridSpec, Normalization, SignedDistance};
use igc_geom::{Mesh, primitives};

/// Most runs of a measurement, and the time budget that may cut it short.
///
/// Expensive stages would otherwise dominate the run: a 64³ grid against a
/// 200k-triangle mesh takes seconds, and nine of those is a minute for one row.
const MAX_RUNS: usize = 9;
const MIN_RUNS: usize = 3;
const BUDGET: Duration = Duration::from_millis(2500);

/// What an operation's cost is supposed to do as the model grows.
#[derive(Clone, Copy, PartialEq)]
enum Expected {
    /// Per-element cost should stay flat, give or take the cache.
    Linear,
    /// Per-element cost should grow like log n — a sort, or a tree build.
    LinearLog,
}

impl Expected {
    /// How much per-element growth is acceptable between the smallest and
    /// largest model before the stage is worth a second look.
    ///
    /// The allowance used to be 2.5, on the reasoning that the working set
    /// crosses out of cache between 4k and 200k triangles and the memory
    /// hierarchy alone would cost a factor of two. That reasoning was wrong,
    /// and `scaling_probe` measured it: a plain sum over the same faces grows
    /// by x1.01. Sequential linear work on this data is flat, and an allowance
    /// of 2.5 was hiding exactly what the table exists to find.
    ///
    /// 1.5 leaves room for run-to-run noise without concealing an effect. A row
    /// that exceeds it is a *candidate*, not a verdict: this benchmark times
    /// each stage in its own block, so a busy patch can land on one size and
    /// invent a ratio. `scaling_probe` interleaves the sizes and compares
    /// against the control, and that is what adjudicates.
    fn tolerance(self, smallest: usize, largest: usize) -> f64 {
        // Measured, not assumed. See scaling_probe.
        let cache = 1.5;
        match self {
            Expected::Linear => cache,
            Expected::LinearLog => {
                let ratio = (largest as f64).ln() / (smallest as f64).ln();
                cache * ratio
            }
        }
    }

    fn name(self) -> &'static str {
        match self {
            Expected::Linear => "O(n)",
            Expected::LinearLog => "O(n log n)",
        }
    }
}

struct Measurement {
    stage: String,
    elements: usize,
    unit: &'static str,
    best: Duration,
    median: Duration,
    worst: Duration,
    runs: usize,
    expected: Option<Expected>,
}

impl Measurement {
    fn per_element_ns(&self) -> f64 {
        if self.elements == 0 {
            return 0.0;
        }
        self.best.as_secs_f64() * 1e9 / self.elements as f64
    }

    fn spread(&self) -> f64 {
        let b = self.best.as_secs_f64();
        if b <= 0.0 {
            return 0.0;
        }
        ((self.worst.as_secs_f64() - b) / b) * 100.0
    }
}

/// Run `f` once to warm up, then repeatedly until the budget or `MAX_RUNS`.
fn measure<T>(
    stage: impl Into<String>,
    elements: usize,
    unit: &'static str,
    expected: Option<Expected>,
    mut f: impl FnMut() -> T,
) -> Measurement {
    // The warm-up is discarded: the first call pays for lazily allocated
    // buffers and a cold cache, and on the small models that alone can be most
    // of the measurement.
    std::hint::black_box(f());

    let mut times = Vec::with_capacity(MAX_RUNS);
    let started_all = Instant::now();
    while times.len() < MAX_RUNS {
        let started = Instant::now();
        std::hint::black_box(f());
        times.push(started.elapsed());
        if times.len() >= MIN_RUNS && started_all.elapsed() > BUDGET {
            break;
        }
    }
    times.sort();

    Measurement {
        stage: stage.into(),
        elements,
        unit,
        best: times[0],
        median: times[times.len() / 2],
        worst: times[times.len() - 1],
        runs: times.len(),
        expected,
    }
}

fn sphere_of(target: usize) -> Mesh<f64> {
    let rings = ((target as f64 / 4.0).sqrt().round() as usize).max(4);
    primitives::sphere_mesh::<f64>(1.0, rings * 2, rings)
}

fn report(m: &Measurement) {
    println!(
        "   {:<24} {:>9.2} ms (med {:>8.2})  {:>7.1} ns/{:<7} spread {:>5.0}%  n={}",
        m.stage,
        m.best.as_secs_f64() * 1e3,
        m.median.as_secs_f64() * 1e3,
        m.per_element_ns(),
        m.unit,
        m.spread(),
        m.runs,
    );
}

fn main() -> igc_core::Result<()> {
    println!("IronGeometryConverter workflow benchmark");
    println!("fastest of up to {MAX_RUNS} runs after a warm-up; spread is (worst-best)/best");
    println!("a large spread means the machine was busy and the row is soft\n");

    let sizes = [4_000usize, 40_000, 200_000];
    let mut mesh_stages: Vec<Measurement> = Vec::new();

    // ------------------------------------------------ the mesh-sized stages
    for target in sizes {
        let mesh = sphere_of(target);
        let faces = mesh.num_faces();
        println!("-- {faces} triangles, {} vertices --", mesh.num_vertices());

        let mut here = vec![
            measure("topology", faces, "tri", Some(Expected::Linear), || {
                igc_geom::Adjacency::build(&mesh).report(&mesh)
            }),
            measure(
                "mass properties",
                faces,
                "tri",
                Some(Expected::Linear),
                || igc_ops::mass_properties(&mesh, 1.0),
            ),
            measure(
                "element quality",
                faces,
                "tri",
                Some(Expected::Linear),
                || igc_ops::quality_report(&mesh, 0.3),
            ),
            measure("repair", faces, "tri", Some(Expected::Linear), || {
                let mut m = mesh.clone();
                igc_ops::repair(&mut m, mesh.tolerance())
            }),
            measure("build BVH", faces, "tri", Some(Expected::LinearLog), || {
                igc_ops::Bvh::build(&mesh)
            }),
            measure(
                "surface samples 16k",
                faces,
                "tri",
                Some(Expected::Linear),
                || igc_encode::sample_surface(&mesh, 16_384, 0),
            ),
        ];

        for m in &here {
            report(m);
        }
        mesh_stages.append(&mut here);
        println!();
    }

    scaling(&mesh_stages, &sizes);

    // ------------------------------------------ the encodings, two variables
    //
    // A grid's cost depends on the number of cells *and* on the size of the
    // mesh each cell is queried against, so sweeping both at once produces a
    // per-cell figure that moves for two reasons and explains neither. These
    // sweep one at a time.
    println!("\nencodings — cost per cell, sweeping one variable at a time\n");

    let fixed_mesh = sphere_of(40_000);
    let frame = Normalization::fit(&fixed_mesh, Canonical::UnitCube)?;
    let field = SignedDistance::build(&fixed_mesh)?;

    println!(
        "   resolution sweep, against a fixed {}-triangle mesh:",
        fixed_mesh.num_faces()
    );
    for resolution in [16usize, 32, 48] {
        let spec = GridSpec::new(resolution).with_half_extent(1.1);
        let cells = resolution.pow(3);
        report(&measure(
            format!("  sdf {resolution}^3"),
            cells,
            "cell",
            None,
            || igc_encode::sdf_grid(&fixed_mesh, spec, &frame, &field),
        ));
        report(&measure(
            format!("  occupancy {resolution}^3"),
            cells,
            "cell",
            None,
            || igc_encode::occupancy_grid(spec, &frame, &field),
        ));
    }

    // The same grids, truncated to a band. Truncation is what a model consumer
    // actually trains on, and the cells it skips are the expensive ones.
    println!("\n   the same grids truncated to a 0.25 band:");
    for resolution in [16usize, 32, 48] {
        let spec = GridSpec::new(resolution)
            .with_half_extent(1.1)
            .truncated_at(0.25);
        let cells = resolution.pow(3);
        report(&measure(
            format!("  sdf {resolution}^3 truncated"),
            cells,
            "cell",
            None,
            || igc_encode::sdf_grid(&fixed_mesh, spec, &frame, &field),
        ));
    }

    println!("\n   mesh sweep, at a fixed 32^3 grid:");
    let spec = GridSpec::new(32).with_half_extent(1.1);
    let cells = 32usize.pow(3);
    for target in sizes {
        let mesh = sphere_of(target);
        let frame = Normalization::fit(&mesh, Canonical::UnitCube)?;
        let field = SignedDistance::build(&mesh)?;
        report(&measure(
            format!("  sdf vs {} tri", mesh.num_faces()),
            cells,
            "cell",
            None,
            || igc_encode::sdf_grid(&mesh, spec, &frame, &field),
        ));
        let truncated = spec.truncated_at(0.25);
        report(&measure(
            "  ...truncated".to_string(),
            cells,
            "cell",
            None,
            || igc_encode::sdf_grid(&mesh, truncated, &frame, &field),
        ));
    }

    Ok(())
}

/// Per-element cost across sizes, checked against declared complexity.
fn scaling(results: &[Measurement], sizes: &[usize]) {
    println!("scaling — per-element cost at each size, against declared complexity\n");

    let mut seen: Vec<&str> = Vec::new();
    for m in results {
        if !seen.contains(&m.stage.as_str()) {
            seen.push(m.stage.as_str());
        }
    }

    let (smallest, largest) = (sizes[0], sizes[sizes.len() - 1]);

    for stage in seen {
        let series: Vec<&Measurement> = results.iter().filter(|m| m.stage == stage).collect();
        if series.len() < 2 {
            continue;
        }
        let Some(expected) = series[0].expected else {
            continue;
        };

        let first = series[0].per_element_ns();
        let last = series[series.len() - 1].per_element_ns();
        let growth = if first > 0.0 { last / first } else { 0.0 };
        let allowed = expected.tolerance(smallest, largest);

        print!("   {:<24}", stage);
        for m in &series {
            print!(" {:>8.1}", m.per_element_ns());
        }
        let verdict = if growth <= allowed {
            "as declared"
        } else {
            "above the allowance — run scaling_probe to adjudicate"
        };
        println!(
            "   x{growth:.2} vs {} allowance x{allowed:.2}  {verdict}",
            expected.name()
        );
    }
}
