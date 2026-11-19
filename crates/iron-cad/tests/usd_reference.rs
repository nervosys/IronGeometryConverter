//! The F3D reference USD files, read by `iron_cad::usd`. The data lives in the
//! igv repository's F3D reference set (`IGV_F3D_DATA`, or beside this
//! checkout); every test skips (loudly) when it is absent.
//!
//! What is pinned is what the files hold, checked against their own data: the
//! vertex count of each is the length of its `points` array (the unit tests in
//! `src/usd/tests.rs` cross-check that against the crate's tables), the
//! triangle count is the sum of its faces' fans, and the bounds are those of
//! the points under the prims' transforms and the stage's units.

use iron_cad::usd::{UsdzContent, read_usdc, read_usdz};
use iron_geom::Document;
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

/// Vertices, triangles (after triangulation) and world bounds of the document.
fn measure(doc: &Document<f64>) -> (usize, usize, [f64; 3], [f64; 3]) {
    let b = doc.bounds();
    let mut vertices = 0;
    let mut triangles = 0;
    for mesh in &doc.meshes {
        mesh.validate().unwrap();
        vertices += mesh.num_vertices();
        triangles += mesh.triangulated().num_faces();
    }
    (
        vertices,
        triangles,
        [b.min.x(), b.min.y(), b.min.z()],
        [b.max.x(), b.max.y(), b.max.z()],
    )
}

fn near(a: [f64; 3], b: [f64; 3], what: &str) {
    for k in 0..3 {
        assert!((a[k] - b[k]).abs() < 1e-4, "{what}: {a:?} != {b:?}");
    }
}

fn dump(name: &str, doc: &Document<f64>) {
    let (v, t, lo, hi) = measure(doc);
    eprintln!(
        "{name}: {} mesh(es), {v} vertices, {t} triangles, {} material(s), {lo:?} .. {hi:?}",
        doc.meshes.len(),
        doc.materials.len()
    );
    for p in &doc.provenance {
        eprintln!("  {}: {}", p.operation, p.detail);
    }
}

fn package(name: &str) -> Option<Document<f64>> {
    let bytes = data(name)?;
    match read_usdz(&bytes, name).unwrap() {
        UsdzContent::Document(doc) => {
            doc.validate().unwrap();
            dump(name, &doc);
            Some(doc)
        }
        UsdzContent::Text(_) => panic!("{name}: the root layer is text"),
    }
}

#[test]
fn purpose_reads_three_meshes_in_centimetres_scaled_to_metres() {
    let Some(bytes) = data("purpose.usdc") else {
        return;
    };
    let doc = read_usdc(&bytes, "purpose.usdc").unwrap();
    doc.validate().unwrap();
    dump("purpose.usdc", &doc);
    let (v, t, lo, hi) = measure(&doc);
    assert_eq!(doc.meshes.len(), 3);
    assert_eq!(v, 7220);
    assert_eq!(t, 14300);
    assert_eq!(doc.materials.len(), 0);
    // metersPerUnit is 0.01 as a float, not exactly a centimetre, so the
    // coordinates are scaled into metres rather than the frame renamed.
    near(lo, [-0.5; 3], "purpose lo");
    near(hi, [0.5; 3], "purpose hi");
    assert_eq!(doc.frame.up, iron_core::Axis::YPos);
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("metersPerUnit"))
    );
}

#[test]
fn suzanne_is_a_z_up_blender_export_and_skips_its_camera_and_light() {
    let Some(bytes) = data("suzanne.usd") else {
        return;
    };
    let doc = read_usdc(&bytes, "suzanne.usd").unwrap();
    doc.validate().unwrap();
    dump("suzanne.usd", &doc);
    let (v, t, lo, hi) = measure(&doc);
    assert_eq!((doc.meshes.len(), v, t), (1, 507, 968));
    assert_eq!(doc.materials.len(), 0);
    near(lo, [-1.3671875, -0.8515625, -0.984375], "suzanne lo");
    near(hi, [1.3671875, 0.8515625, 0.984375], "suzanne hi");
    assert_eq!(doc.frame.up, iron_core::Axis::ZPos);
    // Faces are quads and triangles: the mesh keeps them.
    assert!(doc.meshes[0].num_faces() < 968);
    let skipped: String = doc.provenance.iter().map(|p| p.detail.clone()).collect();
    assert!(
        skipped.contains("Camera") && skipped.contains("SphereLight"),
        "{skipped}"
    );
}

#[test]
fn animated_cube_reads_its_first_pose_and_its_textured_material() {
    let Some(doc) = package("AnimatedCube.usdz") else {
        return;
    };
    let (v, t, lo, hi) = measure(&doc);
    assert_eq!((doc.meshes.len(), v, t), (1, 36, 12));
    assert_eq!(doc.materials.len(), 1);
    near(lo, [-1.0; 3], "cube lo");
    near(hi, [1.0; 3], "cube hi");
    let m = &doc.materials[0];
    assert_eq!(
        m.textures.get("base_color").map(String::as_str),
        Some("0/AnimatedCube_BaseColor.png")
    );
    assert!(m.textures.contains_key("metallic") || m.textures.contains_key("metallic_roughness"));
}

#[test]
fn rigged_simple_reads_its_bind_pose_and_names_what_it_skips() {
    let Some(doc) = package("RiggedSimple.usdz") else {
        return;
    };
    let (v, t, lo, hi) = measure(&doc);
    assert_eq!((doc.meshes.len(), v, t), (1, 160, 188));
    assert_eq!(doc.materials.len(), 1);
    near(lo, [-1.0, -4.575077, -1.0], "rigged lo");
    near(hi, [1.0, 4.575077, 1.0], "rigged hi");
    let notes: String = doc.provenance.iter().map(|p| p.detail.clone()).collect();
    assert!(
        notes.contains("Skeleton") && notes.contains("SkelAnimation"),
        "{notes}"
    );
}

#[test]
fn small_is_a_textured_ground_quad() {
    let Some(doc) = package("small.usdz") else {
        return;
    };
    let (v, t, lo, hi) = measure(&doc);
    assert_eq!((doc.meshes.len(), v, t), (1, 4, 2));
    assert_eq!(doc.materials.len(), 1);
    near(lo, [-46.75, 0.0, -49.7], "small lo");
    near(hi, [53.25, 0.0, 50.3], "small hi");
    assert_eq!(doc.frame.up, iron_core::Axis::ZPos);
    assert_eq!(
        doc.materials[0]
            .textures
            .get("base_color")
            .map(String::as_str),
        Some("textures/ground.ACEScg.exr")
    );
}

#[test]
fn a_package_whose_root_is_text_is_handed_back_as_text() {
    let Some(bytes) = data("McUsd.usdz") else {
        return;
    };
    match read_usdz(&bytes, "McUsd.usdz").unwrap() {
        UsdzContent::Text(t) => {
            assert!(t.starts_with(b"#usda"));
            assert_eq!(t.len(), 141292);
        }
        UsdzContent::Document(_) => panic!("McUsd's root layer is text"),
    }
}

#[test]
fn text_and_invalid_files_are_errors_not_crashes() {
    if let Some(bytes) = data("Teapot.usd") {
        // A text layer: the binary reader says so.
        assert!(read_usdc(&bytes, "Teapot.usd").is_err());
    }
    if let Some(bytes) = data("invalid.usd") {
        let e = read_usdc(&bytes, "invalid.usd").unwrap_err().to_string();
        assert!(e.contains("usdc"), "{e}");
    }
}

#[test]
fn every_reference_file_survives_truncation() {
    for name in ["purpose.usdc", "suzanne.usd", "invalid.usd"] {
        let Some(bytes) = data(name) else { continue };
        let step = (bytes.len() / 300).max(1);
        for cut in (0..bytes.len()).step_by(step) {
            let _ = read_usdc(&bytes[..cut], name);
        }
    }
    for name in ["AnimatedCube.usdz", "small.usdz"] {
        let Some(bytes) = data(name) else { continue };
        let step = (bytes.len() / 300).max(1);
        for cut in (0..bytes.len()).step_by(step) {
            let _ = read_usdz(&bytes[..cut], name);
        }
    }
}
