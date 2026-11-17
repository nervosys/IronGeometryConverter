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

/// (distinct materials, faces with a material, faces) of a document's B-reps.
fn colour_counts(doc: &Document<f64>) -> (usize, usize, usize) {
    let faces: Vec<_> = doc.breps.iter().flat_map(|b| &b.faces).collect();
    (
        doc.materials.len(),
        faces.iter().filter(|f| f.material.is_some()).count(),
        faces.len(),
    )
}

#[test]
fn step_colours_are_read_from_the_reference_files() {
    // cheese.stp: a DRAUGHTING_PRE_DEFINED_COLOUR('yellow') on its one solid.
    if let Some(doc) = load("cheese.stp") {
        assert_eq!(colour_counts(&doc), (1, 11, 11));
        assert_eq!(doc.materials[0].base_color, [1.0, 1.0, 0.0, 1.0]);
    }
    // f3d.stp: two COLOUR_RGB styled items; the colours are sRGB in the file and
    // linear in the document, so (0.4706, 0.5451, 1.0) comes out darker (0.1878, 0.2582, 1.0).
    if let Some(doc) = load("f3d.stp") {
        assert_eq!(colour_counts(&doc), (2, 8, 8));
        let blue = &doc.materials[0].base_color;
        assert!(
            (blue[0] - 0.1878).abs() < 1e-3 && blue[2] == 1.0,
            "{blue:?}"
        );
    }
    // two-parts-transform.stp: one colour per body.
    if let Some(doc) = load("two-parts-transform.stp") {
        assert_eq!(colour_counts(&doc), (2, 12, 12));
        for brep in &doc.breps {
            let first = brep.faces[0].material;
            assert!(brep.faces.iter().all(|f| f.material == first));
        }
    }
    // xcaf-colors.stp: bodies coloured red, green and blue, with the faces that
    // OVER_RIDING_STYLED_ITEMs recolour taking their own.
    if let Some(doc) = load("xcaf-colors.stp") {
        let (materials, coloured, faces) = colour_counts(&doc);
        assert_eq!((materials, faces), (3, 384));
        assert!(coloured > 300, "{coloured}");
        let mut names: Vec<&str> = doc.materials.iter().map(|m| m.name.as_str()).collect();
        names.sort_unstable();
        assert_eq!(names, ["#0000FF", "#00FF00", "#FF0000"]);
    }
}

#[test]
fn coloured_breps_tessellate_with_a_material_per_triangle() {
    for name in ["cheese.stp", "f3d.stp", "two-parts-transform.stp"] {
        let Some(doc) = load(name) else { continue };
        for brep in &doc.breps {
            let mesh = brep.tessellate(&TessellationOptions::default());
            let attribute = mesh.attributes.get("material").expect("material attribute");
            let iron_geom::AttributeData::Int(v) = &attribute.data else {
                panic!("not an integer attribute");
            };
            assert_eq!(v.len(), mesh.num_faces(), "{name}");
            assert!(
                v.iter()
                    .all(|m| (0..doc.materials.len() as i64).contains(m)),
                "{name}: {v:?}"
            );
        }
    }
}
