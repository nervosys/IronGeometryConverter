//! Binary USD through the registry, on real files from the F3D reference set:
//! detection, the crate reader, and a USDZ whose root layer is text handed on
//! to the USDA reader. Skips (loudly) when the data is not checked out; set
//! `IGV_F3D_DATA` to its absolute path.

use iron_formats::{Format, ImportContext, Registry};
use iron_geom::Document;
use std::path::PathBuf;

fn data_dir() -> PathBuf {
    std::env::var_os("IGV_F3D_DATA")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(
                "../../../../modeling/visualization/IronGeometryVisualizer/reference/f3d/testing/data",
            )
        })
}

fn read(name: &str) -> Option<(Document<f64>, Format)> {
    let bytes = match std::fs::read(data_dir().join(name)) {
        Ok(b) => b,
        Err(_) => {
            eprintln!("skipped: {name} not found in {}", data_dir().display());
            return None;
        }
    };
    let context = ImportContext {
        file_name: Some(name.into()),
        ..Default::default()
    };
    let (document, detection) = Registry::with_builtins()
        .read(&bytes, &context)
        .unwrap_or_else(|e| panic!("{name}: {e}"));
    document.validate().unwrap_or_else(|e| panic!("{name}: {e}"));
    Some((document, detection.format))
}

fn triangles(document: &Document<f64>) -> usize {
    document
        .meshes
        .iter()
        .map(|m| m.triangulated().num_faces())
        .sum()
}

#[test]
fn a_crate_file_reads_through_the_port() {
    let Some((document, format)) = read("purpose.usdc") else {
        return;
    };
    assert_eq!(format, Format::UsdBinary);
    assert_eq!(triangles(&document), 14300);
}

#[test]
fn a_binary_dot_usd_is_detected_by_its_magic() {
    let Some((document, format)) = read("suzanne.usd") else {
        return;
    };
    assert_eq!(format, Format::UsdBinary);
    assert_eq!(triangles(&document), 968);
}

#[test]
fn a_package_reads_with_its_material() {
    let Some((document, format)) = read("AnimatedCube.usdz") else {
        return;
    };
    assert_eq!(format, Format::UsdBinary);
    assert_eq!(triangles(&document), 12);
    assert_eq!(document.materials.len(), 1);
}

#[test]
fn a_package_with_a_text_root_goes_to_the_usda_reader() {
    let Some((document, format)) = read("McUsd.usdz") else {
        return;
    };
    assert_eq!(format, Format::UsdBinary);
    assert!(
        document
            .provenance
            .iter()
            .any(|r| r.detail.contains("root layer is USDA text")),
        "{:?}",
        document.provenance
    );
}
