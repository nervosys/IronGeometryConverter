//! VTK readers against F3D's test data. The tests skip (loudly) when the F3D
//! reference set is not checked out; set IGV_F3D_DATA to point at it.

use iron_core::Result;
use iron_formats::{ImportContext, Registry};
use iron_geom::Document;
use std::path::PathBuf;

fn load(name: &str) -> Option<Result<Document<f64>>> {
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
    Some(
        Registry::with_builtins()
            .read(&bytes, &context)
            .map(|r| r.0),
    )
}

/// (points, triangles) of the first mesh, or (points, 0) of the first cloud.
fn counts(doc: &Document<f64>) -> (usize, usize) {
    if let Some(m) = doc.meshes.first() {
        (m.positions.len(), m.indices.len() / 3)
    } else {
        (doc.clouds[0].positions.len(), 0)
    }
}

fn check(name: &str, points: usize, triangles: Option<usize>) {
    let Some(result) = load(name) else { return };
    let doc = result.unwrap_or_else(|e| panic!("{name}: {e}"));
    let (p, t) = counts(&doc);
    eprintln!("{name}: {p} points, {t} triangles");
    assert_eq!(p, points, "{name} points");
    match triangles {
        Some(t0) => assert_eq!(t, t0, "{name} triangles"),
        None => assert_eq!(t, 0, "{name} should be a point cloud"),
    }
}

#[test]
fn cow_in_legacy_and_xml_agree() {
    check("cow.vtk", 2903, Some(5804));
    check("cow.vtp", 2903, Some(5804));
    check("(ノಠ益ಠ )ノ.vtp", 2903, Some(5804));
}

#[test]
fn cowlow() {
    check("cowlow.vtp", 634, Some(579));
}

#[test]
fn small_polydata() {
    check("backface.vtp", 8, Some(4));
    check("f3d.vtp", 24, Some(8));
}

#[test]
fn point_clouds() {
    check("pointsCloud.vtp", 100, None);
    check("pointsCloud.vtu", 100, None);
}

#[test]
fn unstructured_grids() {
    check("bluntfin_t.vtu", 1128, Some(1372));
    check("from_abq.vtu", 1840, Some(2168));
}

/// Cells that are all lines or vertices leave nothing to triangulate: a cloud.
#[test]
fn a_grid_of_lines_becomes_a_cloud() {
    check("pdiag.vtu", 6992, None);
}

#[test]
fn lzma_compression_is_refused_clearly() {
    if let Some(result) = load("dragon.vtu") {
        let e = result.expect_err("LZMA data cannot be read").to_string();
        assert!(e.contains("LZMA"), "{e}");
    }
}

#[test]
fn invalid_body_errors_without_panicking() {
    if let Some(result) = load("invalid_body.vtp") {
        assert!(result.is_err(), "invalid_body.vtp should be refused");
    }
}

/// Invalid only as F3D Gaussian-splat data (the spherical-harmonic arrays are
/// missing); as geometry it is a perfectly good 100-point cloud.
#[test]
fn invalid_spherical_harmonics_is_still_a_point_cloud() {
    check("invalid_spherical_harmonics.vtp", 100, None);
}
