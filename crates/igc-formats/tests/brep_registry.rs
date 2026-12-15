//! OpenCascade BREP through the registry, on real files from the F3D reference
//! set: recognised by content alone (no extension), text and binary, and read
//! as exact B-reps. Skips (loudly) when the data is not checked out; set
//! `IGV_F3D_DATA` to its absolute path.

use igc_formats::{Format, ImportContext, Registry};
use igc_geom::{Document, TessellationOptions};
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

/// Read with no file name, so detection has only the bytes to go on.
fn read(name: &str) -> Option<(Document<f64>, Format)> {
    let bytes = match std::fs::read(data_dir().join(name)) {
        Ok(b) => b,
        Err(_) => {
            eprintln!("skipped: {name} not found in {}", data_dir().display());
            return None;
        }
    };
    let (document, detection) = Registry::with_builtins()
        .read(&bytes, &ImportContext::default())
        .unwrap_or_else(|e| panic!("{name}: {e}"));
    document
        .validate()
        .unwrap_or_else(|e| panic!("{name}: {e}"));
    Some((document, detection.format))
}

fn area(document: &Document<f64>) -> f64 {
    document
        .breps
        .iter()
        .map(|b| b.tessellate(&TessellationOptions::default()).surface_area())
        .sum()
}

#[test]
fn binary_cheese_matches_the_step_reader() {
    let Some((document, format)) = read("cheese.brep") else {
        return;
    };
    assert_eq!(format, Format::OcctBrep);
    // The STEP reader's area for the same model.
    let a = area(&document);
    assert!((a - 2255.596).abs() < 0.01, "area {a}");
}

#[test]
fn text_and_binary_f3d_read_alike() {
    let (Some((text, f1)), Some((binary, f2))) = (read("f3d.brep"), read("f3d.bin.brep")) else {
        return;
    };
    assert_eq!((f1, f2), (Format::OcctBrep, Format::OcctBrep));
    let (a, b) = (area(&text), area(&binary));
    assert!(
        (a - 55.0189).abs() < 1e-3 && (a - b).abs() < 1e-9,
        "{a} vs {b}"
    );
}
