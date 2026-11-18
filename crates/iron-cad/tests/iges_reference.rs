//! The F3D reference IGES files, read by `iron_cad::iges::read` and meshed by
//! the engine's tessellator. The data lives in the igv repository's F3D
//! reference set (`IGV_F3D_DATA`, or beside this checkout); every test skips
//! (loudly) when it is absent.

use iron_geom::{Document, GeometryRef, TessellationOptions};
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
            eprintln!("skipped: {name} not found in {}", dir.display());
            None
        }
    }
}

/// Triangles, surface area and bounds of every B-rep of the document, and how
/// many faces the tessellator skipped.
fn mesh(doc: &Document<f64>) -> (usize, f64, [f64; 3], [f64; 3], usize, usize) {
    let (mut tris, mut area, mut skipped, mut faces) = (0, 0.0, 0, 0);
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for b in &doc.breps {
        let (m, report) = b.tessellate_with_report(&TessellationOptions::default());
        m.validate().unwrap();
        tris += m.num_faces();
        area += m.surface_area();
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
    (tris, area, lo, hi, skipped, faces)
}

fn load(name: &str) -> Option<Document<f64>> {
    let bytes = data(name)?;
    Some(iron_cad::iges::read(&bytes, name).unwrap())
}

#[test]
fn cheese_reads_every_face_and_meshes_without_skips() {
    let Some(doc) = load("cheese.igs") else {
        return;
    };
    for p in &doc.provenance {
        eprintln!("{}: {}", p.operation, p.detail);
    }
    let (tris, area, lo, hi, skipped, faces) = mesh(&doc);
    eprintln!("cheese: {faces} faces, {tris} triangles, area {area}, {lo:?} .. {hi:?}");
    assert!(faces >= 11, "{faces}");
    assert_eq!(skipped, 0);
    assert!(tris > 100);
    // The STEP file of the same part (cheese.stp) reads to area 2255.60 and
    // volume 5911.08 through iron-formats; the faces here are oriented
    // coherently, so the volume is positive and the sphere cavities are the
    // right side of their loops.
    assert!((area - 2255.6).abs() < 0.5, "area {area}");
    let volume: f64 = doc
        .breps
        .iter()
        .map(|b| {
            b.tessellate(&TessellationOptions::default())
                .signed_volume()
        })
        .sum();
    assert!((volume - 5911.08).abs() < 2.0, "volume {volume}");
    assert!(lo[2] > -8.001 && hi[2] < 8.001);
}

#[test]
fn f3d_reads_and_meshes() {
    let Some(doc) = load("f3d.igs") else { return };
    for p in &doc.provenance {
        eprintln!("{}: {}", p.operation, p.detail);
    }
    let (tris, area, lo, hi, skipped, faces) = mesh(&doc);
    eprintln!("f3d: {faces} faces, {tris} triangles, area {area}, {lo:?} .. {hi:?}");
    assert!(faces > 0);
    assert_eq!(skipped, 0);
    let _ = doc
        .scene
        .nodes
        .iter()
        .any(|n| n.geometry.iter().any(|g| matches!(g, GeometryRef::Brep(_))));
}

#[test]
fn the_invalid_files_are_errors_not_panics() {
    for name in [
        "invalid.igs",
        "invalid_second_line.igs",
        "invalid_third_line.igs",
    ] {
        let Some(bytes) = data(name) else { continue };
        let err = iron_cad::iges::read(&bytes, name).unwrap_err().to_string();
        assert!(err.contains("truncated"), "{name}: {err}");
    }
}
