//! `iron_cad::rhino::read` (the port of cadmpeg's Rhino reader) against
//! cadmpeg's own 3dm codec. The port replaces cadmpeg for Rhino once it reads
//! what cadmpeg reads; this test reports triangles, area, volume and bounds
//! for both and asserts the port covers what cadmpeg covers, and that it
//! comes to the exact figures of each shape. It goes when cadmpeg does.
//!
//! No 3dm file is kept in this repository (cadmpeg ships none either, and its
//! encoder cannot write the shapes below), so the archives are built by
//! `iron-cad/src/rhino/testkit.rs`, included here by path. The same bytes go
//! to both readers; where cadmpeg refuses an archive, no coverage is claimed
//! for it and the port is held to the exact figures alone.

#![cfg(feature = "native-cad")]

use iron_formats::{ImportContext, Importer};
use iron_geom::{Document, GeometryRef, TessellationOptions};

#[path = "../../iron-cad/src/rhino/testkit.rs"]
mod testkit;
use testkit::*;

/// What a document comes to once meshed.
#[derive(Debug, Clone, Copy)]
struct Measure {
    triangles: usize,
    area: f64,
    volume: f64,
    lo: [f64; 3],
    hi: [f64; 3],
    materials: usize,
    skipped: usize,
    faces: usize,
}

/// Everything the scene shows (so a shared definition counts as often as it
/// is placed), meshed; or, when no node shows anything, everything the
/// document holds.
fn measure(doc: &Document<f64>) -> Measure {
    let mut m = Measure {
        triangles: 0,
        area: 0.0,
        volume: 0.0,
        lo: [f64::MAX; 3],
        hi: [f64::MIN; 3],
        materials: doc.materials.len(),
        skipped: 0,
        faces: 0,
    };
    let mut take = |mesh: &iron_geom::Mesh<f64>, xf: Option<&iron_core::Mat4<f64>>| {
        m.triangles += mesh.num_faces();
        m.area += mesh.surface_area();
        m.volume += mesh.signed_volume();
        for p in &mesh.positions {
            let p = xf.map_or(*p, |x| x.transform_point(*p));
            for (k, v) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
                m.lo[k] = m.lo[k].min(v);
                m.hi[k] = m.hi[k].max(v);
            }
        }
    };
    let (mut skipped, mut faces) = (0, 0);
    let placed = doc.scene.flatten();
    for (g, xf) in &placed {
        match g {
            GeometryRef::Mesh(id) => take(doc.mesh(*id).unwrap(), Some(xf)),
            GeometryRef::Brep(id) => {
                let (mesh, report) = doc
                    .brep(*id)
                    .unwrap()
                    .tessellate_with_report(&TessellationOptions::default());
                skipped += report.skipped.len();
                faces += report.faces;
                take(&mesh, Some(xf));
            }
            _ => {}
        }
    }
    if placed.is_empty() {
        for mesh in &doc.meshes {
            take(mesh, None);
        }
        for b in &doc.breps {
            let (mesh, report) = b.tessellate_with_report(&TessellationOptions::default());
            skipped += report.skipped.len();
            faces += report.faces;
            take(&mesh, None);
        }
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
    iron_formats::cad::CadImporter::new(iron_formats::Format::Rhino).read(data, &context)
}

fn row(file: &str, who: &str, m: &Measure) {
    eprintln!(
        "{file:<22} {who:<8} tris {:>6}  area {:>12.4}  volume {:>12.4}  bounds [{:.4} {:.4} {:.4}] .. [{:.4} {:.4} {:.4}]  materials {}  faces {}  skipped {}",
        m.triangles,
        m.area,
        m.volume,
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

/// Compare the two readers on one archive; returns (cadmpeg, port).
fn compare(name: &str, bytes: &[u8]) -> (Option<Measure>, Measure) {
    let theirs = match through_cadmpeg(name, bytes) {
        Ok(d) => Some(measure(&d)),
        Err(e) => {
            eprintln!("{name:<22} cadmpeg  refused: {e}");
            None
        }
    };
    let doc = iron_cad::rhino::read(bytes, name).unwrap_or_else(|e| panic!("{name}: {e}"));
    doc.validate().unwrap_or_else(|e| panic!("{name}: {e}"));
    let ours = measure(&doc);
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

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1.0)
}

/// One archive: the port's exact figures, and coverage of cadmpeg where it
/// reads the file.
fn check(name: &str, bytes: &[u8], area: f64, volume: Option<f64>, tol: f64) {
    let (theirs, ours) = compare(name, bytes);
    assert_eq!(ours.skipped, 0, "{name}: the tessellator skipped faces");
    assert!(ours.triangles > 0, "{name}");
    assert!(
        close(ours.area, area, tol),
        "{name}: area {} != {area}",
        ours.area
    );
    if let Some(v) = volume {
        assert!(
            close(ours.volume, v, tol),
            "{name}: volume {} != {v}",
            ours.volume
        );
    }
    if let Some(t) = theirs {
        covers(&ours, &t, tol.max(0.01));
    }
}

fn archive(version: u32, class: impl Fn(Fmt, i64) -> Vec<u8>) -> Vec<u8> {
    let mut a = Archive::new(version);
    let f = a.fmt();
    let c = class(f, a.writer);
    a.objects.push(object(f, &c, None));
    a.bytes()
}

// ---- solids ----------------------------------------------------------------

#[test]
fn boxes_read_the_same_as_cadmpeg() {
    for v in [2, 3, 4, 5, 50, 60, 70, 80, 90] {
        let bytes = archive(v, |f, w| box_brep(f, w, [10.0; 3]));
        check(&format!("box.v{v}.3dm"), &bytes, 600.0, Some(1000.0), 1e-9);
    }
}

#[test]
fn a_cylinder_reads_the_same_as_cadmpeg() {
    let pi = std::f64::consts::PI;
    let bytes = archive(70, |f, w| cylinder_brep(f, w, 3.0, 5.0));
    check(
        "cylinder.3dm",
        &bytes,
        2.0 * pi * 3.0 * 5.0 + 2.0 * pi * 9.0,
        Some(pi * 9.0 * 5.0),
        0.01,
    );
}

#[test]
fn a_sphere_reads_the_same_as_cadmpeg() {
    let pi = std::f64::consts::PI;
    let bytes = archive(70, |f, w| sphere_brep(f, w, 4.0));
    check(
        "sphere.3dm",
        &bytes,
        4.0 * pi * 16.0,
        Some(4.0 / 3.0 * pi * 64.0),
        0.03,
    );
}

#[test]
fn a_trimmed_nurbs_face_reads_the_same_as_cadmpeg() {
    let (w, d, k) = (8.0, 3.0, 0.1);
    let s =
        |x: f64| 0.5 * (x * (1.0 + 4.0 * k * k * x * x).sqrt() + (2.0 * k * x).asinh() / (2.0 * k));
    let want = d * (s(0.75 * w) - s(0.25 * w));
    let bytes = archive(70, |f, wr| parabola_face_brep(f, wr, w, d, k));
    check("parabola.3dm", &bytes, want, None, 0.01);
}

#[test]
fn extrusions_read_the_same_as_cadmpeg() {
    let pi = std::f64::consts::PI;
    let rect = archive(70, |f, _| extrusion(f, &rect_profile(f, 4.0, 6.0), 10.0));
    check("extrusion.rect.3dm", &rect, 248.0, Some(240.0), 1e-9);
    let circle = archive(70, |f, _| extrusion(f, &circle_profile(f, 3.0), 5.0));
    check(
        "extrusion.circle.3dm",
        &circle,
        2.0 * pi * 9.0 + 2.0 * pi * 15.0,
        Some(pi * 45.0),
        0.01,
    );
}

// ---- meshes ----------------------------------------------------------------

#[test]
fn meshes_read_the_same_as_cadmpeg() {
    for (v, compressed) in [(5, false), (70, false), (70, true)] {
        let bytes = archive(v, |f, _| cube_mesh(f, compressed, 10.0));
        check(
            &format!("mesh.v{v}.{}.3dm", if compressed { "zlib" } else { "raw" }),
            &bytes,
            600.0,
            Some(1000.0),
            1e-6,
        );
    }
}

// ---- instances, units, colours ---------------------------------------------

fn blocks(version: u32) -> Vec<u8> {
    let mut a = Archive::new(version);
    let f = a.fmt();
    let w = a.writer;
    a.objects.push(object(
        f,
        &box_brep(f, w, [10.0; 3]),
        Some(&Attr::new(1).named("member").member()),
    ));
    a.idefs.push(idef(f, true, 100, "Block", &[1]));
    for (i, t) in [(2u8, [100.0, 0.0, 0.0]), (3, [0.0, 200.0, 0.0])] {
        a.objects.push(object(
            f,
            &iref(f, 100, translation(t[0], t[1], t[2])),
            Some(&Attr::new(i)),
        ));
    }
    a.bytes()
}

#[test]
fn a_block_placed_twice_reads_the_same_as_cadmpeg() {
    let bytes = blocks(70);
    let (theirs, ours) = compare("blocks.3dm", &bytes);
    // Two placed boxes of 600 mm2 and 1000 mm3, apart.
    assert!(close(ours.area, 1200.0, 1e-9), "area {}", ours.area);
    assert!(close(ours.volume, 2000.0, 1e-9), "volume {}", ours.volume);
    assert_eq!((ours.lo, ours.hi), ([0.0; 3], [110.0, 210.0, 10.0]));
    // The two instances share one B-rep.
    let doc = iron_cad::rhino::read(&bytes, "blocks.3dm").unwrap();
    assert_eq!(doc.breps.len(), 1);
    if let Some(t) = theirs {
        // cadmpeg may or may not place the instances; the port is never short.
        assert!(
            ours.area >= t.area * 0.99,
            "port area {} < cadmpeg {}",
            ours.area,
            t.area
        );
    }
}

#[test]
fn inches_become_millimetres_as_in_cadmpeg() {
    let mut a = Archive::new(70);
    a.unit = Some((8, 0.0));
    let f = a.fmt();
    a.objects
        .push(object(f, &box_brep(f, a.writer, [1.0; 3]), None));
    let bytes = a.bytes();
    let (theirs, ours) = compare("inch.3dm", &bytes);
    assert!(
        close(ours.volume, 25.4f64.powi(3), 1e-9),
        "volume {}",
        ours.volume
    );
    if let Some(t) = theirs {
        covers(&ours, &t, 0.01);
    }
}

#[test]
fn layer_and_object_colours_are_materials() {
    let mut a = Archive::new(70);
    let f = a.fmt();
    let w = a.writer;
    a.layers
        .push(layer(f, 0, "Red", [255, 0, 0], true, Some(1), None));
    a.objects.push(object(
        f,
        &box_brep(f, w, [1.0; 3]),
        Some(&Attr::new(1).layer(0).named("a")),
    ));
    a.objects.push(object(
        f,
        &box_brep_at(f, w, [5.0, 0.0, 0.0], [1.0; 3], &[]),
        Some(&Attr::new(2).layer(0).named("b").colour([0, 0, 255])),
    ));
    let bytes = a.bytes();
    let (theirs, ours) = compare("colours.3dm", &bytes);
    assert_eq!(ours.materials, 2);
    let doc = iron_cad::rhino::read(&bytes, "colours.3dm").unwrap();
    let colours: Vec<[f32; 4]> = doc.materials.iter().map(|m| m.base_color).collect();
    assert!(colours.contains(&[1.0, 0.0, 0.0, 1.0]), "{colours:?}");
    assert!(colours.contains(&[0.0, 0.0, 1.0, 1.0]), "{colours:?}");
    if let Some(t) = theirs {
        covers(&ours, &t, 0.01);
    }
}

// ---- refusals --------------------------------------------------------------

#[test]
fn refusals_are_clean() {
    let good = archive(70, |f, w| box_brep(f, w, [1.0; 3]));
    let mut v1 = good.clone();
    v1[24..32].copy_from_slice(b"       1");
    for bytes in [
        &b""[..],
        b"PK\x03\x04",
        b"not an archive",
        &v1,
        &good[..good.len() / 2],
    ] {
        assert!(iron_cad::rhino::read(bytes, "x.3dm").is_err());
    }
}
