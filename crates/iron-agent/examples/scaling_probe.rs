//! Is a stage really superlinear, or is the machine just busy?
//!
//! The workflow benchmark flagged `mass properties`, `repair` and `topology` as
//! growing faster per element than `O(n)` should. It also produced x2.91 and
//! x6.30 for the same stage on identical code in two runs, which is a strong
//! hint that at least some of the answer is the neighbours: this machine has
//! been running thirty-odd other build processes throughout.
//!
//! Two changes make the question answerable without a quiet machine.
//!
//! **Interleaving.** Each round times every size back to back, and the rounds
//! repeat. Timing all of one size and then all of the next lets a busy patch
//! land entirely on one of them, which is exactly how a ratio gets invented.
//! Interleaved, a busy patch hits both, and the *ratio* of the minima survives
//! even when neither absolute figure does.
//!
//! **A control.** Summing face areas is unambiguously linear in the faces and
//! walks the same memory as the stages under suspicion. Whatever growth *it*
//! shows is the price of the cache hierarchy, not of an algorithm. A stage that
//! grows no faster than the control has nothing to answer for; one that grows
//! considerably faster does.
//!
//! ## Compare within a run, never between runs
//!
//! Only the *ratios* here travel. The absolute figures do not: the control
//! itself has been measured at 2.4 and at 4.1 ns per triangle on this machine
//! within minutes, staying consistent inside each run and moving between them.
//!
//! That is not a curiosity, it is the trap. `element quality` appeared to
//! improve by 28% immediately after an unrelated change, which was tempting to
//! bank — and it cannot have been caused by it, because `quality_report` never
//! builds an `Adjacency`. Six runs put it between 30.5 and 47.9 ns per triangle
//! with no before-and-after separation. It was variance, and the ratio to the
//! control said so in every run: at or below 1.0, linear throughout.
//!
//! Recompiling also moves things that were not edited, because function
//! addresses shift and the instruction cache behaves differently. Take a
//! speedup seriously when there is a causal path to it and the ratio moves;
//! treat a number that improves without one as noise until shown otherwise.
//!
//! ```text
//! cargo run --release -p iron-agent --example scaling_probe
//! ```

use std::time::{Duration, Instant};

use iron_geom::{Mesh, primitives};

const ROUNDS: usize = 12;
const SIZES: [usize; 3] = [4_000, 40_000, 200_000];

fn sphere_of(target: usize) -> Mesh<f64> {
    let rings = ((target as f64 / 4.0).sqrt().round() as usize).max(4);
    primitives::sphere_mesh::<f64>(1.0, rings * 2, rings)
}

/// One stage, timed at every size, interleaved.
fn probe(
    name: &str,
    meshes: &[Mesh<f64>],
    control: Option<&[f64]>,
    mut run: impl FnMut(&Mesh<f64>),
) -> Vec<f64> {
    let mut best = vec![Duration::MAX; meshes.len()];

    // A warm-up round, discarded: the first touch of each mesh pays for a cold
    // cache and would land entirely on the first size.
    for mesh in meshes {
        std::hint::black_box(run(mesh));
    }

    for _ in 0..ROUNDS {
        for (i, mesh) in meshes.iter().enumerate() {
            let started = Instant::now();
            std::hint::black_box(run(mesh));
            let elapsed = started.elapsed();
            if elapsed < best[i] {
                best[i] = elapsed;
            }
        }
    }

    let per_element: Vec<f64> = best
        .iter()
        .zip(meshes)
        .map(|(d, m)| d.as_secs_f64() * 1e9 / m.num_faces() as f64)
        .collect();

    let growth = per_element[per_element.len() - 1] / per_element[0];

    print!("   {name:<20}");
    for p in &per_element {
        print!(" {p:>9.1}");
    }
    print!("   x{growth:.2}");

    match control {
        None => println!("   <- the control: this much growth is the cache"),
        Some(baseline) => {
            let control_growth = baseline[baseline.len() - 1] / baseline[0];
            let relative = growth / control_growth;
            let verdict = if relative <= 1.3 {
                "no worse than the control"
            } else if relative <= 2.0 {
                "somewhat above the control"
            } else {
                "WELL above the control — a real effect"
            };
            println!("   {relative:.2}x the control  {verdict}");
        }
    }

    per_element
}

fn main() {
    println!("scaling probe: interleaved, against a known-linear control");
    println!("best of {ROUNDS} interleaved rounds; ns per triangle\n");

    let meshes: Vec<Mesh<f64>> = SIZES.iter().map(|s| sphere_of(*s)).collect();
    print!("   {:<20}", "stage");
    for m in &meshes {
        print!(" {:>9}", m.num_faces());
    }
    println!("   growth");

    // The control first: a plain sum over faces, touching the same buffers.
    let control = probe("sum of areas", &meshes, None, |mesh| {
        let mut total = 0.0;
        for f in 0..mesh.num_faces() {
            total += mesh.face_area(f);
        }
        std::hint::black_box(total);
    });

    probe("element quality", &meshes, Some(&control), |mesh| {
        iron_ops::quality_report(mesh, 0.3);
    });

    probe("mass properties", &meshes, Some(&control), |mesh| {
        let _ = iron_ops::mass_properties(mesh, 1.0);
    });

    probe("topology", &meshes, Some(&control), |mesh| {
        iron_geom::Adjacency::build(mesh);
    });

    probe("repair", &meshes, Some(&control), |mesh| {
        let mut m = mesh.clone();
        let _ = iron_ops::repair(&mut m, mesh.tolerance());
    });

    // ------------------------------------------------------------------
    // All three suspects build an `Adjacency`, so the question narrowed to one
    // structure. It used to group edge uses in a `HashMap<Edge, Vec<EdgeUse>>`
    // -- one heap allocation per edge, roughly 300k on the largest mesh here,
    // plus SipHash on every lookup -- and two more `Vec`s per vertex besides.
    // It now stores all three flat, and this row is what that bought: 1118
    // ns/tri at 200k before, 166 after, with growth x3.15 down to x0.97.
    //
    // The alternative costs nothing to try: collect the uses into one flat
    // vector, sort it, and walk the runs. Same grouping, one allocation, and a
    // linear cache-friendly pass instead of many scattered small ones.
    println!();
    probe("adjacency (flat)", &meshes, Some(&control), |mesh| {
        iron_geom::Adjacency::build(mesh);
    });
    probe("edges by sorting", &meshes, Some(&control), |mesh| {
        std::hint::black_box(group_edges_by_sorting(mesh));
    });

    println!(
        "\n   `repair` clones its mesh, so its row includes an allocation and a\n   \
         copy the others do not pay for. That is part of what it costs a caller,\n   \
         but it is not evidence about the repair algorithm's complexity."
    );
}


/// The edge grouping an `Adjacency` performs, done by sorting instead.
///
/// Not a replacement: it only counts the distinct edges. But it does the part
/// that dominates -- visiting every face corner, forming a canonical edge key,
/// and gathering each edge's uses together -- so if this is far faster, the map
/// and its per-edge allocation are the cost rather than the work itself. Read
/// it as an upper bound on what a rewrite could win, not as the win.
fn group_edges_by_sorting(mesh: &Mesh<f64>) -> usize {
    let mut uses: Vec<(u32, u32, u32)> = Vec::with_capacity(mesh.num_corners());
    for f in 0..mesh.num_faces() {
        let corners = mesh.face(f);
        for (k, v) in corners.iter().enumerate() {
            let w = corners[(k + 1) % corners.len()];
            if *v != w {
                let (a, b) = if *v <= w { (*v, w) } else { (w, *v) };
                uses.push((a, b, f as u32));
            }
        }
    }
    uses.sort_unstable_by_key(|(a, b, _)| (*a, *b));

    let mut distinct = 0;
    let mut i = 0;
    while i < uses.len() {
        let (a, b, _) = uses[i];
        let mut j = i + 1;
        while j < uses.len() && uses[j].0 == a && uses[j].1 == b {
            j += 1;
        }
        distinct += 1;
        i = j;
    }
    distinct
}