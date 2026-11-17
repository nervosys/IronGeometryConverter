//! STEP B-rep files read through the registry and meshed with the trimmed
//! tessellator. The data files live in the igv repository's F3D reference set;
//! the tests skip (loudly) when it is not checked out beside this one.

use iron_formats::{ImportContext, Registry};
use iron_geom::{Document, TessellationOptions};
use std::path::PathBuf;

fn data(name: &str) -> Option<Vec<u8>> {
    let dir = std::env::var_os("IGV_F3D_DATA")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(
            "../../../../modeling/visualization/IronGeometryVisualizer/reference/f3d/testing/data",
        )
        });
    match std::fs::read(dir.join(name)) {
        Ok(b) => Some(b),
        Err(_) => {
            eprintln!("skipped: {} not found in {}", name, dir.display());
            None
        }
    }
}

fn load(name: &str) -> Option<Document<f64>> {
    let bytes = data(name)?;
    let context = ImportContext {
        file_name: Some(name.into()),
        ..Default::default()
    };
    Some(Registry::with_builtins().read(&bytes, &context).unwrap().0)
}

/// Mesh every B-rep of the document; returns (triangles, bounds min, bounds max, skipped faces, faces).
fn mesh(doc: &Document<f64>) -> (usize, [f64; 3], [f64; 3], usize, usize) {
    let (mut tris, mut skipped, mut faces) = (0, 0, 0);
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for b in &doc.breps {
        let (m, report) = b.tessellate_with_report(&TessellationOptions::default());
        m.validate().unwrap();
        tris += m.num_faces();
        skipped += report.skipped.len();
        for s in &report.skipped {
            eprintln!("skipped: {s:?}");
        }
        faces += report.faces;
        for p in &m.positions {
            for (k, v) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
                lo[k] = lo[k].min(v);
                hi[k] = hi[k].max(v);
            }
        }
    }
    (tris, lo, hi, skipped, faces)
}

#[test]
fn cheese_is_a_solid_wedge_of_triangles() {
    let Some(doc) = load("cheese.stp") else {
        return;
    };
    let (tris, lo, hi, skipped, faces) = mesh(&doc);
    assert_eq!(faces, 11);
    assert_eq!(skipped, 0);
    assert!((300..60_000).contains(&tris), "{tris} triangles");
    // The wedge spans x in [0, 32], y in [0, 32 sin 45 + ..], z in [-8, 8].
    assert!(
        lo[0] > -1e-6 && hi[0] < 32.0 + 1e-6 && hi[0] > 30.0,
        "x {} {}",
        lo[0],
        hi[0]
    );
    assert!(lo[1] > -1e-6 && hi[1] < 32.0, "y {} {}", lo[1], hi[1]);
    assert!((lo[2] + 8.0).abs() < 1e-6 && (hi[2] - 8.0).abs() < 1e-6);

    // The solid is closed, so its mesh must enclose a positive volume: the sum
    // of signed tetrahedra is positive only if every face winds outward.
    let b = &doc.breps[0];
    let m = b.tessellate(&TessellationOptions::default());
    let v = m.signed_volume();
    // A 45 degree wedge of a sphere of radius 32 clipped to |z| <= 8, less the cavities.
    assert!(v > 5_000.0 && v < 9_000.0, "volume {v}");
}

#[test]
fn the_planar_step_files_mesh_without_skipping_a_face() {
    for (name, min_tris) in [
        ("f3d.stp", 8),
        ("two-parts-transform.stp", 20),
        ("xcaf-colors.stp", 700),
    ] {
        let Some(doc) = load(name) else { continue };
        let (tris, lo, hi, skipped, faces) = mesh(&doc);
        assert!(faces > 0, "{name}");
        assert_eq!(skipped, 0, "{name}");
        assert!(tris >= min_tris && tris < 200_000, "{name}: {tris}");
        assert!(lo.iter().chain(hi.iter()).all(|v| v.is_finite()), "{name}");
    }
}
