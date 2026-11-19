//! The F3D reference shape files, read by `iron_cad::brep::read` and meshed by
//! the engine's tessellator. The data lives in the igv repository's F3D
//! reference set (`IGV_F3D_DATA`, or beside this checkout); every test skips
//! (loudly) when it is absent.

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
            eprintln!("skipped: {name} not found in {}", dir.display());
            None
        }
    }
}

#[derive(Debug)]
struct Meshed {
    tris: usize,
    area: f64,
    volume: f64,
    lo: [f64; 3],
    hi: [f64; 3],
    skipped: usize,
    faces: usize,
}

fn mesh(doc: &Document<f64>) -> Meshed {
    let mut m = Meshed {
        tris: 0,
        area: 0.0,
        volume: 0.0,
        lo: [f64::MAX; 3],
        hi: [f64::MIN; 3],
        skipped: 0,
        faces: 0,
    };
    for b in &doc.breps {
        let (mesh, report) = b.tessellate_with_report(&TessellationOptions::default());
        mesh.validate().unwrap();
        m.tris += mesh.num_faces();
        m.area += mesh.surface_area();
        m.volume += mesh.signed_volume();
        m.skipped += report.skipped.len();
        for s in &report.skipped {
            eprintln!("skipped: {s:?}");
        }
        m.faces += report.faces;
        for p in &mesh.positions {
            for (k, v) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
                m.lo[k] = m.lo[k].min(v);
                m.hi[k] = m.hi[k].max(v);
            }
        }
    }
    m
}

fn load(name: &str) -> Option<(Document<f64>, Meshed)> {
    let bytes = data(name)?;
    let doc = iron_cad::brep::read(&bytes, name).unwrap();
    for p in &doc.provenance {
        eprintln!("{}: {}", p.operation, p.detail);
    }
    let m = mesh(&doc);
    eprintln!("{name}: {m:?}");
    Some((doc, m))
}

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1.0)
}

#[test]
fn cheese_is_the_step_solid() {
    let Some((doc, m)) = load("cheese.brep") else {
        return;
    };
    doc.validate().unwrap();
    assert_eq!(doc.breps.len(), 1);
    assert_eq!(doc.breps[0].solids.len(), 1);
    assert!(doc.breps[0].shells[0].closed);
    assert_eq!(m.faces, 11);
    assert_eq!(m.skipped, 0, "the tessellator skipped faces");
    // The same part read from STEP: area 2255.596, volume 5911.08.
    assert!(close(m.area, 2255.596, 1e-5), "area {}", m.area);
    assert!(close(m.volume, 5911.08, 1e-5), "volume {}", m.volume);
    assert!(m.tris > 1000);
    assert_eq!(
        doc.metadata.get("cad_format").map(String::as_str),
        Some("brep")
    );
    assert_eq!(
        doc.metadata.get("brep_encoding").map(String::as_str),
        Some("binary V4")
    );
}

#[test]
fn the_text_and_binary_f3d_shapes_agree() {
    let (Some((_, text)), Some((_, bin))) = (load("f3d.brep"), load("f3d.bin.brep")) else {
        return;
    };
    for m in [&text, &bin] {
        assert_eq!(m.faces, 8);
        assert_eq!(m.skipped, 0);
    }
    assert_eq!(text.tris, bin.tris);
    assert!(
        close(text.area, bin.area, 1e-12),
        "{} {}",
        text.area,
        bin.area
    );
    assert!(close(text.volume, bin.volume, 1e-12));
    assert!(close(text.area, 55.0189, 1e-5), "{}", text.area);
    assert!(close(text.volume, 12.5, 1e-9), "{}", text.volume);
    for k in 0..3 {
        assert_eq!(text.lo[k], bin.lo[k]);
        assert_eq!(text.hi[k], bin.hi[k]);
    }
    assert!(close(text.hi[2], 4.5, 1e-9) && close(text.lo[2], -4.5, 1e-9));
}

#[test]
fn invalid_shape_files_are_refused_cleanly() {
    for name in ["invalid.brep", "invalid_truncated.brep"] {
        let Some(bytes) = data(name) else {
            continue;
        };
        let e = iron_cad::brep::read(&bytes, name).unwrap_err();
        assert!(!e.to_string().is_empty(), "{name}");
    }
}

#[test]
fn every_prefix_of_the_reference_files_is_survived() {
    for name in ["f3d.brep", "f3d.bin.brep"] {
        let Some(bytes) = data(name) else {
            continue;
        };
        for n in (0..bytes.len()).step_by(37) {
            let _ = iron_cad::brep::read(&bytes[..n], name);
        }
    }
}

#[test]
fn cheese_wrapped_in_an_fcstd_reads_through_the_freecad_reader() {
    let Some(bytes) = data("cheese.brep") else {
        return;
    };
    let mut z = iron_codec::zip::ZipWriter::new();
    let xml = r#"<Document SchemaVersion="4"><Objects Count="1"><Object type="Part::Feature" name="Cheese"/></Objects><ObjectData Count="1"><Object name="Cheese"><Properties Count="1"><Property name="Shape" type="Part::PropertyPartShape"><Part file="Cheese.brp"/></Property></Properties></Object></ObjectData></Document>"#;
    z.add(
        "Document.xml",
        xml.as_bytes(),
        iron_codec::zip::METHOD_STORED,
    )
    .unwrap();
    z.add("Cheese.brp", &bytes, iron_codec::zip::METHOD_STORED)
        .unwrap();
    let doc = iron_cad::freecad::read(&z.finish(), "cheese.FCStd").unwrap();
    let m = mesh(&doc);
    assert!(close(m.area, 2255.596, 1e-5), "area {}", m.area);
    assert!(close(m.volume, 5911.08, 1e-5), "volume {}", m.volume);
}
