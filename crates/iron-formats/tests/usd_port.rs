//! `iron_cad::usd` (the port of cadmpeg's USDC and USDZ reader) against
//! cadmpeg's own USD codec, on the F3D reference files and on small crates
//! the port's own writer makes. The port replaces cadmpeg for binary USD once
//! it reads what cadmpeg reads; this test reports triangles, bounds and
//! materials for both and asserts the port covers what cadmpeg covers. It
//! goes when cadmpeg does.
//!
//! The reference files are the igv repository's F3D set (`IGV_F3D_DATA`);
//! those tests skip (loudly) when it is absent. The synthetic crates are
//! made by `iron-cad/src/usd/testkit.rs`, included here by path, and the same
//! bytes go to both readers.

#![cfg(feature = "native-cad")]

use iron_formats::{ImportContext, Importer};
use iron_geom::Document;
use std::path::PathBuf;

#[path = "../../iron-cad/src/usd/testkit.rs"]
mod testkit;

/// What a document comes to once meshed, in millimetres.
#[derive(Debug, Clone, Copy)]
struct Measure {
    triangles: usize,
    vertices: usize,
    lo: [f64; 3],
    hi: [f64; 3],
    materials: usize,
    nodes: usize,
}

/// Triangles, vertices and world-space bounds of every mesh a node places,
/// the unit of the frame taken to millimetres.
fn measure(doc: &Document<f64>) -> Measure {
    let mm = doc.frame.unit.to_metres() * 1000.0;
    let mut m = Measure {
        triangles: 0,
        vertices: 0,
        lo: [f64::MAX; 3],
        hi: [f64::MIN; 3],
        materials: doc.materials.len(),
        nodes: doc.scene.nodes.len(),
    };
    for (geometry, matrix) in doc.scene.flatten() {
        let iron_geom::GeometryRef::Mesh(id) = geometry else {
            continue;
        };
        let Some(mesh) = doc.mesh(id) else { continue };
        m.triangles += mesh.triangulated().num_faces();
        m.vertices += mesh.num_vertices();
        for p in &mesh.positions {
            let p = matrix.transform_point(*p);
            for (k, v) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
                m.lo[k] = m.lo[k].min(v * mm);
                m.hi[k] = m.hi[k].max(v * mm);
            }
        }
    }
    m
}

fn through_cadmpeg(name: &str, data: &[u8]) -> iron_core::Result<Document<f64>> {
    let context = ImportContext {
        file_name: Some(name.into()),
        ..Default::default()
    };
    iron_formats::cad::CadImporter::new(iron_formats::Format::UsdBinary).read(data, &context)
}

fn row(file: &str, who: &str, m: &Measure) {
    eprintln!(
        "{file:<18} {who:<8} verts {:>7} tris {:>7}  bounds [{:.4} {:.4} {:.4}] .. [{:.4} {:.4} {:.4}] mm  materials {} nodes {}",
        m.vertices,
        m.triangles,
        m.lo[0],
        m.lo[1],
        m.lo[2],
        m.hi[0],
        m.hi[1],
        m.hi[2],
        m.materials,
        m.nodes
    );
}

/// The port covers what cadmpeg reads: at least its triangles, and bounds
/// within 1 % of the extent.
fn covers(name: &str, ours: &Measure, theirs: &Measure) {
    assert!(
        ours.triangles >= theirs.triangles,
        "{name}: port {} triangles < cadmpeg {}",
        ours.triangles,
        theirs.triangles
    );
    for k in 0..3 {
        let slack = 1e-3 + 0.01 * (theirs.hi[k] - theirs.lo[k]);
        assert!(
            (ours.lo[k] - theirs.lo[k]).abs() <= slack,
            "{name}: axis {k} low {} vs {}",
            ours.lo[k],
            theirs.lo[k]
        );
        assert!(
            (ours.hi[k] - theirs.hi[k]).abs() <= slack,
            "{name}: axis {k} high {} vs {}",
            ours.hi[k],
            theirs.hi[k]
        );
    }
}

/// Reads `data` through the port by its kind: a package or a crate.
fn through_port(name: &str, data: &[u8]) -> iron_core::Result<Option<Document<f64>>> {
    if data.starts_with(b"PK") {
        match iron_cad::usd::read_usdz(data, name)? {
            iron_cad::usd::UsdzContent::Document(d) => Ok(Some(d)),
            iron_cad::usd::UsdzContent::Text(_) => Ok(None),
        }
    } else {
        iron_cad::usd::read_usdc(data, name).map(Some)
    }
}

/// Compares the two readers on one file; returns (cadmpeg, port).
fn compare(name: &str, data: &[u8]) -> (Option<Measure>, Measure) {
    let theirs = match through_cadmpeg(name, data) {
        Ok(d) => Some(measure(&d)),
        Err(e) => {
            eprintln!("{name:<18} cadmpeg  refused: {e}");
            None
        }
    };
    let ours_doc = through_port(name, data)
        .unwrap_or_else(|e| panic!("{name}: {e}"))
        .unwrap_or_else(|| panic!("{name}: the root layer is text"));
    ours_doc
        .validate()
        .unwrap_or_else(|e| panic!("{name}: {e}"));
    let ours = measure(&ours_doc);
    if let Some(t) = &theirs {
        row(name, "cadmpeg", t);
    }
    row(name, "port", &ours);
    (theirs, ours)
}

fn check(name: &str, data: &[u8]) -> (Option<Measure>, Measure) {
    let (theirs, ours) = compare(name, data);
    assert!(ours.triangles > 0, "{name}: no triangles");
    if let Some(t) = &theirs {
        covers(name, &ours, t);
    }
    (theirs, ours)
}

fn data(name: &str) -> Option<Vec<u8>> {
    let dir = std::env::var_os("IGV_F3D_DATA").map(PathBuf::from)?;
    match std::fs::read(dir.join(name)) {
        Ok(b) => Some(b),
        Err(_) => {
            eprintln!("skipped: {name} not found in {}", dir.display());
            None
        }
    }
}

#[test]
fn purpose_usdc_reads_the_same() {
    let Some(bytes) = data("purpose.usdc") else {
        return;
    };
    check("purpose.usdc", &bytes);
}

#[test]
fn suzanne_reads_the_same() {
    let Some(bytes) = data("suzanne.usd") else {
        return;
    };
    check("suzanne.usd", &bytes);
}

#[test]
fn animated_cube_reads_the_same() {
    let Some(bytes) = data("AnimatedCube.usdz") else {
        return;
    };
    let (theirs, ours) = check("AnimatedCube.usdz", &bytes);
    if let Some(t) = theirs {
        assert!(ours.materials >= t.materials.min(1));
    }
}

#[test]
fn rigged_simple_reads_the_same() {
    let Some(bytes) = data("RiggedSimple.usdz") else {
        return;
    };
    check("RiggedSimple.usdz", &bytes);
}

#[test]
fn small_usdz_reads_the_same() {
    let Some(bytes) = data("small.usdz") else {
        return;
    };
    check("small.usdz", &bytes);
}

#[test]
fn a_package_with_a_text_root_hands_the_text_back() {
    let Some(bytes) = data("McUsd.usdz") else {
        return;
    };
    match iron_cad::usd::read_usdz(&bytes, "McUsd.usdz").unwrap() {
        iron_cad::usd::UsdzContent::Text(t) => assert!(t.starts_with(b"#usda")),
        iron_cad::usd::UsdzContent::Document(_) => panic!("McUsd's root layer is text"),
    }
}

#[test]
fn invalid_usd_is_refused_by_both() {
    let Some(bytes) = data("invalid.usd") else {
        return;
    };
    assert!(through_cadmpeg("invalid.usd", &bytes).is_err());
    assert!(iron_cad::usd::read_usdc(&bytes, "invalid.usd").is_err());
}

#[test]
fn a_small_crate_reads_the_same_through_both() {
    let bytes = testkit::two_triangles();
    let (theirs, ours) = compare("two_triangles.usdc", &bytes);
    assert_eq!(ours.triangles, 2);
    if let Some(t) = theirs {
        covers("two_triangles.usdc", &ours, &t);
    }
}

#[test]
fn a_package_of_a_small_crate_reads_through_both() {
    let pkg = testkit::usdz(&[("scene.usdc", &testkit::two_triangles())]);
    let (theirs, ours) = compare("two_triangles.usdz", &pkg);
    assert_eq!(ours.triangles, 2);
    if let Some(t) = theirs {
        covers("two_triangles.usdz", &ours, &t);
    }
}
