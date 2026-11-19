//! `iron_cad::sat::read` (the port of cadmpeg's ACIS reader) against cadmpeg's
//! own SAT codec on hand-written streams. The port replaces cadmpeg for SAT
//! once it reads what cadmpeg reads; this test reports triangles, area, bounds
//! and materials for both and asserts the port covers what cadmpeg covers. It
//! goes when cadmpeg does.
//!
//! cadmpeg has no SAT encoder in its example set, and no real SAT file is
//! kept in this repository, so the streams are the ones `iron-cad`'s own tests
//! use (`iron-cad/src/acis/fixtures.rs`, included here by path): the same
//! bytes go to both readers.

#![cfg(feature = "native-cad")]

use iron_formats::{ImportContext, Importer};
use iron_geom::{Document, TessellationOptions};

#[path = "../../iron-cad/src/acis/fixtures.rs"]
mod fixtures;
use fixtures::*;

/// What a document comes to once meshed.
#[derive(Debug, Clone, Copy)]
struct Measure {
    triangles: usize,
    area: f64,
    lo: [f64; 3],
    hi: [f64; 3],
    materials: usize,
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
    let (mut skipped, mut faces) = (0, 0);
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
    iron_formats::cad::CadImporter::new(iron_formats::Format::Sat).read(data, &context)
}

fn row(file: &str, who: &str, m: &Measure) {
    eprintln!(
        "{file:<14} {who:<8} tris {:>6}  area {:>12.4}  bounds [{:.4} {:.4} {:.4}] .. [{:.4} {:.4} {:.4}]  materials {}  faces {}  skipped {}",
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

/// Compare the two readers on one stream; returns (cadmpeg, port).
fn compare(name: &str, data: &[u8]) -> (Option<Measure>, Measure) {
    let theirs = match through_cadmpeg(name, data) {
        Ok(d) => Some(measure(&d)),
        Err(e) => {
            eprintln!("{name:<14} cadmpeg  refused: {e}");
            None
        }
    };
    let ours_doc = iron_cad::sat::read(data, name).unwrap_or_else(|e| panic!("{name}: {e}"));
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

/// The port covers what cadmpeg reads: area within `area_tol` (relative) of
/// cadmpeg's, never short of it by more, and bounds within 1 % of the extent.
fn covers(ours: &Measure, theirs: &Measure, area_tol: f64) {
    assert!(
        ours.area >= theirs.area * (1.0 - area_tol),
        "port area {} < cadmpeg {}",
        ours.area,
        theirs.area
    );
    for k in 0..3 {
        let slack = 1e-3 + 0.01 * (theirs.hi[k] - theirs.lo[k]);
        assert!(ours.lo[k] <= theirs.lo[k] + slack, "axis {k} low");
        assert!(ours.hi[k] >= theirs.hi[k] - slack, "axis {k} high");
    }
}

fn check(name: &str, data: &[u8], area_tol: f64, expect_area: Option<f64>) {
    check_against(name, data, area_tol, expect_area, true);
}

/// `versus_cadmpeg` is false where cadmpeg's own figure is wrong and only the
/// analytic area can be asserted (each such test says why).
fn check_against(
    name: &str,
    data: &[u8],
    area_tol: f64,
    expect_area: Option<f64>,
    versus_cadmpeg: bool,
) {
    let (theirs, ours) = compare(name, data);
    let theirs = theirs.filter(|_| versus_cadmpeg);
    assert_eq!(ours.skipped, 0, "{name}: the tessellator skipped faces");
    assert!(ours.triangles > 0, "{name}: no triangles");
    if let Some(a) = expect_area {
        assert!(
            (ours.area / a - 1.0).abs() < area_tol.max(1e-6),
            "{name}: port area {} against {a}",
            ours.area
        );
    }
    if let Some(t) = theirs {
        covers(&ours, &t, area_tol);
        if area_tol <= 1e-6 {
            assert!(
                (ours.area - t.area).abs() < 1e-6 * t.area.max(1.0),
                "{name}: {} vs {}",
                ours.area,
                t.area
            );
        }
    }
}

#[test]
fn the_text_cube_reads_the_same() {
    let d = cube(&CubeOpts::default());
    check("cube.sat", d.text().as_bytes(), 1e-6, Some(600.0));
}

#[test]
fn the_binary_cube_reads_the_same() {
    // Scale 10 (centimetres), the unit of every writer of SAB.
    let mut d = cube(&CubeOpts {
        size: 1.0,
        ..CubeOpts::default()
    });
    d.scale = 10.0;
    check("cube.sab", &d.sab(), 1e-6, Some(600.0));
}

#[test]
fn a_transformed_cube_reads_the_same() {
    let rot = [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
    let d = cube(&CubeOpts {
        transform: Some((rot, 2.0, [100.0, 0.0, 0.0])),
        ..CubeOpts::default()
    });
    // cadmpeg leaves the transform on the body and meshes the untransformed
    // cube (area 600, bounds 0..10); the port applies it.
    check_against("xform.sat", d.text().as_bytes(), 1e-6, Some(2400.0), false);
}

#[test]
fn a_coloured_cube_keeps_its_materials() {
    let d = cube(&CubeOpts {
        face_colour: Some([1.0, 0.0, 0.0]),
        body_colour: Some([0.0, 0.0, 1.0]),
        ..CubeOpts::default()
    });
    let (theirs, ours) = compare("colour.sat", d.text().as_bytes());
    assert_eq!(ours.materials, 2);
    assert_eq!(theirs.map(|t| t.materials), Some(2));
    check("colour.sat", d.text().as_bytes(), 1e-6, Some(600.0));
}

#[test]
fn a_cylinder_reads_the_same() {
    let d = cylinder(5.0, 20.0);
    check("cylinder.sat", d.text().as_bytes(), 0.02, None);
}

#[test]
fn a_cylinder_with_a_seam_reads_the_same() {
    let d = cylinder_seam(5.0, 20.0);
    check("cyl_seam.sat", d.text().as_bytes(), 0.02, None);
}

#[test]
fn a_cone_frustum_reads_the_same() {
    let d = frustum(5.0, 3.0, 10.0);
    check("frustum.sat", d.text().as_bytes(), 0.02, None);
}

#[test]
fn a_sphere_reads_the_same() {
    let d = sphere([1.0, 2.0, 3.0], 10.0);
    check(
        "sphere.sat",
        d.text().as_bytes(),
        0.02,
        Some(4.0 * std::f64::consts::PI * 100.0),
    );
}

#[test]
fn a_torus_reads_the_same() {
    let d = torus(10.0, 3.0);
    // cadmpeg meshes the loopless torus twice over (area 2302 against the
    // exact 4 pi^2 R r = 1184).
    check_against(
        "torus.sat",
        d.text().as_bytes(),
        0.02,
        Some(4.0 * std::f64::consts::PI.powi(2) * 30.0),
        false,
    );
}

#[test]
fn a_torus_patch_reads_the_same() {
    let d = torus_patch(5.0, 2.0);
    check(
        "torus_patch.sat",
        d.text().as_bytes(),
        0.02,
        Some(std::f64::consts::PI.powi(2) * 5.0),
    );
}

#[test]
fn a_spline_patch_reads_the_same() {
    for rational in [false, true] {
        let d = spline_patch(rational);
        check(
            "spline.sat",
            d.text().as_bytes(),
            1e-3,
            Some(10.0 * 500.0f64.sqrt()),
        );
    }
}

#[test]
fn an_intersection_curve_edge_reads_the_same() {
    let d = cube(&CubeOpts {
        intcurve_edge: true,
        ..CubeOpts::default()
    });
    // cadmpeg loses a face to the intersection curve (area 500 against 600).
    check_against(
        "intcurve.sat",
        d.text().as_bytes(),
        1e-6,
        Some(600.0),
        false,
    );
}

#[test]
fn the_older_save_layout_reads_the_same() {
    let d = cube(&CubeOpts::default()).legacy();
    check("legacy.sat", d.text().as_bytes(), 1e-6, Some(600.0));
}

#[test]
fn a_cut_down_stream_never_panics_the_port() {
    let d = cube(&CubeOpts::default());
    let t = d.text();
    for cut in (0..t.len()).step_by(37) {
        let _ = iron_cad::sat::read(&t.as_bytes()[..cut], "cut.sat");
    }
}
