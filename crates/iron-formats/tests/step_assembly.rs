//! STEP assemblies: bodies are placed where the product structure says, arcs keep
//! their real extent, and the data the tessellator used to guess is read from the
//! file. The data files live in the igv repository's F3D reference set; the tests
//! skip (loudly) when it is not checked out beside this one.

use iron_formats::{ImportContext, Registry};
use iron_geom::brep::Curve;
use iron_geom::{Document, GeometryRef, TessellationOptions};
use std::path::PathBuf;

fn load(name: &str) -> Option<Document<f64>> {
    let dir = std::env::var_os("IGV_F3D_DATA")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(
                "../../../../modeling/visualization/IronGeometryVisualizer/reference/f3d/testing/data",
            )
        });
    let bytes = match std::fs::read(dir.join(name)) {
        Ok(b) => b,
        Err(_) => {
            eprintln!("skipped: {} not found in {}", name, dir.display());
            return None;
        }
    };
    let context = ImportContext {
        file_name: Some(name.into()),
        ..Default::default()
    };
    Some(Registry::with_builtins().read(&bytes, &context).unwrap().0)
}

/// World-space bounds of every tessellated B-rep, and the faces skipped.
fn world_bounds(doc: &Document<f64>) -> ([f64; 3], [f64; 3], usize) {
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    let mut skipped = 0;
    for (geometry, matrix) in doc.scene.flatten() {
        let GeometryRef::Brep(id) = geometry else {
            continue;
        };
        let (mut mesh, report) = doc
            .brep(id)
            .unwrap()
            .tessellate_with_report(&TessellationOptions::default());
        skipped += report.skipped.len();
        mesh.transform(&matrix);
        for p in &mesh.positions {
            for (k, v) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
                lo[k] = lo[k].min(v);
                hi[k] = hi[k].max(v);
            }
        }
    }
    (lo, hi, skipped)
}

#[test]
fn two_parts_are_placed_apart_not_stacked_at_the_origin() {
    let Some(doc) = load("two-parts-transform.stp") else {
        return;
    };
    // Assembly > Part01 > BodyInner, and Assembly > BodyOuter.
    let names: Vec<&str> = doc.scene.nodes.iter().map(|n| n.name.as_str()).collect();
    assert_eq!(
        names,
        ["Assembly", "Part01", "BodyInner", "BodyOuter"],
        "{names:?}"
    );
    assert_eq!(doc.breps.len(), 2);
    let part = &doc.scene.nodes[1];
    assert!((part.transform.translation.x() - 58.0).abs() < 1e-9);
    // BodyOuter sits at the origin: x in [-25.56, 26.88]; BodyInner is 58 along.
    let (lo, hi, skipped) = world_bounds(&doc);
    assert_eq!(skipped, 0);
    assert!((lo[0] + 25.559332).abs() < 1e-6, "{lo:?}");
    assert!((hi[0] - (26.884739 + 58.0)).abs() < 1e-6, "{hi:?}");
    assert!((hi[1] - 10.977447).abs() < 1e-6 && (lo[1] + 20.919821).abs() < 1e-6);
}

#[test]
fn every_step_reference_file_still_meshes_without_skipping() {
    for name in [
        "cheese.stp",
        "f3d.stp",
        "two-parts-transform.stp",
        "xcaf-colors.stp",
    ] {
        let Some(doc) = load(name) else { continue };
        let (lo, hi, skipped) = world_bounds(&doc);
        eprintln!(
            "{name}: {} nodes, {} breps, bounds {lo:?} .. {hi:?}",
            doc.scene.nodes.len(),
            doc.breps.len()
        );
        assert_eq!(skipped, 0, "{name}");
        assert!(
            lo.iter().chain(hi.iter()).all(|v| v.is_finite()) && lo[0] < hi[0],
            "{name}: {lo:?} {hi:?}"
        );
    }
}

#[test]
fn cheese_loops_are_oriented_by_the_file_and_its_arcs_are_arcs() {
    let Some(doc) = load("cheese.stp") else {
        return;
    };
    let b = &doc.breps[0];
    assert!(b.faces.iter().all(|f| f.loops_oriented));
    // Some edge is a circular arc that is not a whole circle.
    let partial = b.curves.iter().any(|c| match c {
        Curve::Circle { range, .. } => (range.1 - range.0) < std::f64::consts::TAU - 1e-6,
        _ => false,
    });
    assert!(partial, "no partial arc in cheese.stp");
}
