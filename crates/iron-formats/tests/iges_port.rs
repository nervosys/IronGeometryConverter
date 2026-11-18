//! `iron_cad::iges::read` (the registry's IGES reader) against cadmpeg's IGES
//! decoder on the F3D reference files and on cadmpeg's own example cube. The
//! port replaced cadmpeg for IGES once it read the reference files at least as
//! well; this test reports triangles, area, bounds and materials for both and
//! asserts the port still covers what cadmpeg covers. It goes when cadmpeg does.
//!
//! The data lives in the igv repository's F3D reference set (`IGV_F3D_DATA`);
//! the file tests skip, loudly, when it is absent.

#![cfg(feature = "native-cad")]

use cadmpeg_ir::codec::write::EncodeInput;
use cadmpeg_ir::codec::write::target::TargetRequest;
use iron_formats::{ImportContext, Importer};
use iron_geom::{Document, TessellationOptions};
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

fn bytes(name: &str) -> Option<Vec<u8>> {
    match std::fs::read(data_dir().join(name)) {
        Ok(b) => Some(b),
        Err(_) => {
            eprintln!("skipped: {name} not found in {}", data_dir().display());
            None
        }
    }
}

/// What a document comes to once meshed.
#[derive(Debug, Clone, Copy)]
struct Measure {
    triangles: usize,
    area: f64,
    lo: [f64; 3],
    hi: [f64; 3],
    materials: usize,
    /// B-rep faces the tessellator could not mesh (0 for mesh documents).
    skipped: usize,
    faces: usize,
}

fn measure(doc: &Document<f64>) -> Measure {
    let mut m = Measure {
        triangles: 0,
        area: 0.0,
        lo: [f64::MAX; 3],
        hi: [f64::MIN; 3],
        materials: doc.materials.len(),
        skipped: 0,
        faces: 0,
    };
    let mut take = |mesh: &iron_geom::Mesh<f64>| {
        m.triangles += mesh.num_faces();
        m.area += mesh.surface_area();
        for p in &mesh.positions {
            for (k, v) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
                m.lo[k] = m.lo[k].min(v);
                m.hi[k] = m.hi[k].max(v);
            }
        }
    };
    for mesh in &doc.meshes {
        take(mesh);
    }
    let mut skipped = 0;
    let mut faces = 0;
    for b in &doc.breps {
        let (mesh, report) = b.tessellate_with_report(&TessellationOptions::default());
        skipped += report.skipped.len();
        faces += report.faces;
        take(&mesh);
    }
    m.skipped = skipped;
    m.faces = faces;
    m
}

fn through_cadmpeg(name: &str, data: &[u8]) -> iron_core::Result<Document<f64>> {
    let context = ImportContext {
        file_name: Some(name.into()),
        ..Default::default()
    };
    // Straight to the cadmpeg-backed importer: the registry now reads IGES
    // through the port itself.
    iron_formats::cad::CadImporter::new(iron_formats::Format::Iges).read(data, &context)
}

fn row(file: &str, who: &str, m: &Measure) {
    eprintln!(
        "{file:<12} {who:<8} tris {:>6}  area {:>12.4}  bounds [{:.4} {:.4} {:.4}] .. [{:.4} {:.4} {:.4}]  materials {}  faces {}  skipped {}",
        m.triangles,
        m.area,
        m.lo[0],
        m.lo[1],
        m.lo[2],
        m.hi[0],
        m.hi[1],
        m.hi[2],
        m.materials,
        m.faces,
        m.skipped
    );
}

/// Compare the two readers on one file; returns (cadmpeg, port).
fn compare(name: &str, data: &[u8]) -> (Option<Measure>, Measure) {
    let theirs = through_cadmpeg(name, data).ok().map(|d| measure(&d));
    let ours_doc = iron_cad::iges::read(data, name).unwrap_or_else(|e| panic!("{name}: {e}"));
    ours_doc
        .validate()
        .unwrap_or_else(|e| panic!("{name}: {e}"));
    let ours = measure(&ours_doc);
    match &theirs {
        Some(t) => row(name, "cadmpeg", t),
        None => eprintln!("{name:<12} cadmpeg  refused the file"),
    }
    row(name, "port", &ours);
    (theirs, ours)
}

fn covers(ours: &Measure, theirs: &Measure) {
    assert!(
        ours.area >= theirs.area * 0.99,
        "port area {} < cadmpeg {}",
        ours.area,
        theirs.area
    );
    // cadmpeg samples spheres and cones coarsely and over-reaches them by a
    // few tenths of a percent (cheese.igs: 31.997 against the sphere's true
    // 31.887), so a bound may fall short of cadmpeg's by 1 % of the extent.
    for k in 0..3 {
        let slack = 1e-3 + 0.01 * (theirs.hi[k] - theirs.lo[k]);
        assert!(ours.lo[k] <= theirs.lo[k] + slack, "axis {k} low");
        assert!(ours.hi[k] >= theirs.hi[k] - slack, "axis {k} high");
    }
    assert!(ours.materials >= theirs.materials, "materials");
}

#[test]
fn cheese_reads_at_least_as_well_as_cadmpeg() {
    let Some(data) = bytes("cheese.igs") else {
        return;
    };
    let (theirs, ours) = compare("cheese.igs", &data);
    assert_eq!(ours.skipped, 0, "the tessellator skipped faces");
    assert!(ours.faces >= 11);
    if let Some(t) = theirs {
        assert!(ours.triangles > 0 && t.triangles > 0);
        covers(&ours, &t);
    }
}

#[test]
fn f3d_reads_at_least_as_well_as_cadmpeg() {
    let Some(data) = bytes("f3d.igs") else {
        return;
    };
    let (theirs, ours) = compare("f3d.igs", &data);
    assert_eq!(ours.skipped, 0, "the tessellator skipped faces");
    if let Some(t) = theirs {
        covers(&ours, &t);
    }
}

#[test]
fn the_invalid_files_are_refused_by_both_without_panicking() {
    for name in [
        "invalid.igs",
        "invalid_second_line.igs",
        "invalid_third_line.igs",
    ] {
        let Some(data) = bytes(name) else { continue };
        let theirs = through_cadmpeg(name, &data);
        let ours = iron_cad::iges::read(&data, name);
        eprintln!(
            "{name}: cadmpeg {} / port {}",
            theirs
                .as_ref()
                .map(|_| "read".to_string())
                .unwrap_or_else(|e| e.to_string()),
            ours.as_ref()
                .map(|_| "read".to_string())
                .unwrap_or_else(|e| e.to_string()),
        );
        assert!(theirs.is_err(), "{name}");
        let err = ours.unwrap_err().to_string();
        assert!(err.contains("truncated"), "{name}: {err}");
    }
}

/// cadmpeg's own 10 mm cube, written out by its IGES encoder.
fn cube_as_iges() -> Vec<u8> {
    let ir = cadmpeg_ir::examples::unit_cube().expect("the example cube builds");
    let format = cadmpeg_registry::Format::from_name("iges")
        .expect("registry loads")
        .expect("format is known");
    let mut bytes = Vec::new();
    cadmpeg_registry::build_encoder(format)
        .plan(EncodeInput::new(&ir, None), TargetRequest::Inherit)
        .expect("the cube encodes")
        .write_to(&mut bytes)
        .expect("the cube writes");
    bytes
}

#[test]
fn cadmpegs_cube_reads_the_same_through_the_port() {
    let data = cube_as_iges();
    let (theirs, ours) = compare("cube.igs", &data);
    let t = theirs.expect("cadmpeg reads its own cube");
    assert_eq!(ours.skipped, 0);
    assert!(
        (ours.area - t.area).abs() < 1e-6 * t.area.max(1.0),
        "{} vs {}",
        ours.area,
        t.area
    );
    for k in 0..3 {
        assert!((ours.lo[k] - t.lo[k]).abs() < 1e-6 && (ours.hi[k] - t.hi[k]).abs() < 1e-6);
    }
}

#[test]
fn a_cut_down_file_never_panics_the_port() {
    let data = cube_as_iges();
    for cut in (0..data.len()).step_by(97) {
        let _ = iron_cad::iges::read(&data[..cut], "cut.igs");
    }
}
