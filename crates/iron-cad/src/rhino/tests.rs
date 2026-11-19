//! Tests of the Rhino reader: archives made by `testkit`, measured against
//! the shapes they hold.

use super::read;
use super::testkit::*;
use iron_codec::deflate::{Level, zlib_compress};
use iron_core::{CoordinateFrame, LengthUnit};
use iron_geom::attribute::names;
use iron_geom::{Document, GeometryRef, TessellationOptions};

const ALL_VERSIONS: [u32; 9] = [2, 3, 4, 5, 50, 60, 70, 80, 90];

// ---- measuring -------------------------------------------------------------

struct Measured {
    area: f64,
    volume: f64,
    lo: [f64; 3],
    hi: [f64; 3],
    faces: usize,
    meshed: usize,
}

/// The area, volume and extent of everything the nodes show, each geometry
/// as many times as it is shown.
fn measure(doc: &Document<f64>) -> Measured {
    let mut m = Measured {
        area: 0.0,
        volume: 0.0,
        lo: [f64::MAX; 3],
        hi: [f64::MIN; 3],
        faces: 0,
        meshed: 0,
    };
    for (g, xf) in doc.scene.flatten() {
        let mesh = match g {
            GeometryRef::Brep(id) => {
                let (mesh, rep) = doc
                    .brep(id)
                    .unwrap()
                    .tessellate_with_report(&TessellationOptions::default());
                m.faces += rep.faces;
                m.meshed += rep.meshed;
                mesh
            }
            GeometryRef::Mesh(id) => doc.mesh(id).unwrap().clone(),
            _ => continue,
        };
        m.area += mesh.surface_area();
        m.volume += mesh.signed_volume();
        for v in &mesh.positions {
            let p = xf.transform_point(*v);
            for (k, c) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
                m.lo[k] = m.lo[k].min(c);
                m.hi[k] = m.hi[k].max(c);
            }
        }
    }
    m
}

fn within(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-12)
}

#[track_caller]
fn expect(what: &str, got: f64, want: f64, rel: f64) {
    assert!(within(got, want, rel), "{what}: got {got}, want {want}");
}

fn archive_with(version: u32, class: impl Fn(Fmt, i64) -> Vec<u8>) -> Vec<u8> {
    let mut a = Archive::new(version);
    let f = a.fmt();
    let c = class(f, a.writer);
    a.objects.push(object(f, &c, None));
    a.bytes()
}

fn provenance(doc: &Document<f64>) -> String {
    doc.provenance
        .iter()
        .map(|p| format!("{}: {}", p.operation, p.detail))
        .collect::<Vec<_>>()
        .join("\n")
}

fn load(bytes: &[u8]) -> Document<f64> {
    let doc = read(bytes, "t.3dm").unwrap();
    doc.validate().unwrap();
    doc
}

// ---- solids ----------------------------------------------------------------

#[test]
fn box_is_exact_in_every_version() {
    for v in ALL_VERSIONS {
        let doc = load(&archive_with(v, |f, w| box_brep(f, w, [10.0; 3])));
        assert_eq!(doc.breps.len(), 1, "version {v}");
        let m = measure(&doc);
        expect(&format!("area v{v}"), m.area, 600.0, 1e-9);
        expect(&format!("volume v{v}"), m.volume, 1000.0, 1e-9);
        assert_eq!((m.faces, m.meshed), (6, 6), "version {v}");
        assert_eq!(m.lo, [0.0; 3]);
        assert_eq!(m.hi, [10.0; 3]);
        assert_eq!(doc.metadata["cad_format"], "rhino");
        assert_eq!(doc.frame, CoordinateFrame::CAD_MM);
        let b = &doc.breps[0];
        assert_eq!(b.solids.len(), 1);
        assert!(b.shells.iter().all(|s| s.closed));
    }
}

#[test]
fn box_without_a_writer_stamp_uses_the_old_edge_layout() {
    let mut a = Archive::new(70);
    a.writer = 200_000_000;
    let f = a.fmt();
    a.objects
        .push(object(f, &box_brep(f, a.writer, [2.0, 3.0, 4.0]), None));
    let m = measure(&load(&a.bytes()));
    expect("area", m.area, 2.0 * (6.0 + 8.0 + 12.0), 1e-9);
    expect("volume", m.volume, 24.0, 1e-9);
}

#[test]
fn cylinder_is_a_cylinder() {
    for v in [5, 70] {
        let doc = load(&archive_with(v, |f, w| cylinder_brep(f, w, 3.0, 5.0)));
        let m = measure(&doc);
        let pi = std::f64::consts::PI;
        expect("area", m.area, 2.0 * pi * 3.0 * 5.0 + 2.0 * pi * 9.0, 0.01);
        expect("volume", m.volume, pi * 9.0 * 5.0, 0.01);
        assert_eq!((m.faces, m.meshed), (3, 3));
        assert!(
            doc.breps[0]
                .surfaces
                .iter()
                .any(|s| matches!(s, iron_geom::brep::Surface::Cylinder { .. })),
            "the revolved line became a cylinder"
        );
        for k in 0..2 {
            expect("extent", m.hi[k] - m.lo[k], 6.0, 0.01);
        }
        expect("height", m.hi[2] - m.lo[2], 5.0, 1e-9);
    }
}

#[test]
fn sphere_is_cut_and_meshes() {
    let doc = load(&archive_with(70, |f, w| sphere_brep(f, w, 4.0)));
    let m = measure(&doc);
    let pi = std::f64::consts::PI;
    expect("area", m.area, 4.0 * pi * 16.0, 0.02);
    expect("volume", m.volume, 4.0 / 3.0 * pi * 64.0, 0.03);
    assert_eq!(m.faces, m.meshed);
    assert!(
        doc.breps[0]
            .surfaces
            .iter()
            .any(|s| matches!(s, iron_geom::brep::Surface::Sphere { .. }))
    );
}

#[test]
fn trimmed_nurbs_face_has_the_trimmed_area() {
    let (w, d, k) = (8.0, 3.0, 0.1);
    let doc = load(&archive_with(70, |f, wr| {
        parabola_face_brep(f, wr, w, d, k)
    }));
    // Arc length of z = k x^2 from w/4 to 3w/4.
    let s =
        |x: f64| 0.5 * (x * (1.0 + 4.0 * k * k * x * x).sqrt() + (2.0 * k * x).asinh() / (2.0 * k));
    let want = d * (s(0.75 * w) - s(0.25 * w));
    let m = measure(&doc);
    expect("area", m.area, want, 0.01);
    assert_eq!((m.faces, m.meshed), (1, 1));
    expect("width", m.hi[0] - m.lo[0], 0.5 * w, 1e-6);
    // An open face is drawn from both sides.
    let node = doc.scene.get(0).unwrap();
    let mat = doc
        .materials
        .iter()
        .find(|m| Some(m.id) == node.material)
        .unwrap();
    assert!(mat.double_sided);
}

#[test]
fn face_colours_reach_the_faces() {
    let mut a = Archive::new(70);
    let f = a.fmt();
    let red = Some([255, 0, 0, 255]);
    let c = box_brep_at(
        f,
        a.writer,
        [0.0; 3],
        [1.0; 3],
        &[red, None, None, None, None, red],
    );
    a.objects.push(object(f, &c, None));
    let doc = load(&a.bytes());
    let faces = &doc.breps[0].faces;
    assert_eq!(faces.iter().filter(|f| f.material.is_some()).count(), 2);
    let i = faces.iter().find_map(|f| f.material).unwrap() as usize;
    assert_eq!(doc.materials[i].base_color, [1.0, 0.0, 0.0, 1.0]);
}

// ---- extrusions ------------------------------------------------------------

#[test]
fn rectangle_extrusion_is_a_box() {
    for v in [5, 90] {
        let doc = load(&archive_with(v, |f, _| {
            extrusion(f, &rect_profile(f, 4.0, 6.0), 10.0)
        }));
        let m = measure(&doc);
        expect("area", m.area, 2.0 * 24.0 + 2.0 * 10.0 * 10.0, 1e-9);
        expect("volume", m.volume, 240.0, 1e-9);
        assert_eq!((m.faces, m.meshed), (6, 6));
        assert_eq!(m.hi, [4.0, 6.0, 10.0]);
    }
}

#[test]
fn circle_extrusion_is_a_cylinder() {
    let doc = load(&archive_with(70, |f, _| {
        extrusion(f, &circle_profile(f, 3.0), 5.0)
    }));
    let m = measure(&doc);
    let pi = std::f64::consts::PI;
    expect("area", m.area, 2.0 * pi * 9.0 + 2.0 * pi * 3.0 * 5.0, 0.01);
    expect("volume", m.volume, pi * 9.0 * 5.0, 0.01);
    assert!(doc.breps[0].shells.iter().all(|s| s.closed));
}

#[test]
fn extrusion_of_a_hole_has_a_void() {
    let f = Fmt { version: 70 };
    let outer = rect_profile(f, 10.0, 10.0);
    // The hole is written the wrong way round; the reader turns it.
    let hole = polyline(
        f,
        &[
            [2.0, 2.0, 0.0],
            [2.0, 4.0, 0.0],
            [4.0, 4.0, 0.0],
            [4.0, 2.0, 0.0],
            [2.0, 2.0, 0.0],
        ],
    );
    let profiles = polycurve(f, &[outer, hole]);
    let body = W::new()
        .i32(1)
        .i32(2)
        .bytes(&profiles)
        .pt([0.0; 3])
        .pt([0.0, 0.0, 5.0])
        .iv(0.0, 1.0)
        .pt([0.0, 1.0, 0.0])
        .u8(0)
        .u8(0)
        .pt([0.0, 0.0, 1.0])
        .pt([0.0, 0.0, 1.0])
        .iv(0.0, 5.0)
        .u8(0)
        .i32(2)
        .u8(1)
        .u8(1)
        .done();
    let class = f.class(EXTRUSION, &f.anon(&body));
    let m = measure(&load(&single(&class)));
    expect("volume", m.volume, (100.0 - 4.0) * 5.0, 1e-9);
    expect("area", m.area, 2.0 * 96.0 + 5.0 * (40.0 + 8.0), 1e-9);
}

// ---- meshes ----------------------------------------------------------------

#[test]
fn mesh_object_raw_and_compressed() {
    for (v, compressed) in [(5, false), (70, false), (70, true), (90, true)] {
        let doc = load(&archive_with(v, |f, _| cube_mesh(f, compressed, 10.0)));
        assert_eq!((doc.breps.len(), doc.meshes.len()), (0, 1));
        let m = measure(&doc);
        expect("area", m.area, 600.0, 1e-6);
        expect("volume", m.volume, 1000.0, 1e-6);
        assert_eq!(doc.meshes[0].indices.len(), 36);
        assert_eq!(m.hi, [10.0; 3]);
    }
}

#[test]
fn mesh_channels_survive() {
    for compressed in [false, true] {
        let v = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]];
        let n = [[0.0, 0.0, 1.0]; 3];
        let c = [[255, 0, 0, 255], [0, 255, 0, 255], [0, 0, 255, 255]];
        let doc = load(&archive_with(70, |f, _| {
            mesh(f, compressed, &v, &[[0, 1, 2, 2]], Some(&n), Some(&c))
        }));
        let mesh = &doc.meshes[0];
        assert_eq!(mesh.indices, vec![0, 1, 2]);
        let normals = mesh.attributes.get(names::NORMAL).unwrap();
        assert_eq!(normals.data.as_vec3().unwrap().len(), 3);
        assert!(mesh.attributes.get(names::COLOR).is_some());
    }
}

#[test]
fn corrupt_compressed_buffers_drop_their_channel() {
    let f = Fmt { version: 70 };
    let v = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]];
    let n = [[0.0, 0.0, 1.0]; 3];
    let mut bytes = archive_with(70, |f, _| {
        mesh(f, true, &v, &[[0, 1, 2, 2]], Some(&n), None)
    });
    let _ = f;
    // The normals' CRC is the one that follows the vertices' buffer: break a
    // byte of the stored normal data instead.
    let at = bytes
        .windows(4)
        .rposition(|w| w == 1.0f32.to_le_bytes())
        .unwrap();
    bytes[at] ^= 0x40;
    let doc = load(&bytes);
    let mesh = &doc.meshes[0];
    assert_eq!(mesh.indices.len(), 3);
    assert!(mesh.attributes.get(names::NORMAL).is_none());
    assert!(provenance(&doc).contains("normals"), "{}", provenance(&doc));
}

// ---- units -----------------------------------------------------------------

fn unit_archive(unit: Option<(i32, f64)>) -> Vec<u8> {
    let mut a = Archive::new(70);
    a.unit = unit;
    let f = a.fmt();
    a.objects
        .push(object(f, &box_brep(f, a.writer, [1.0; 3]), None));
    a.bytes()
}

#[test]
fn inches_become_millimetres() {
    let doc = load(&unit_archive(Some((8, 0.0))));
    let m = measure(&doc);
    expect("volume", m.volume, 25.4f64.powi(3), 1e-9);
    assert_eq!(doc.frame, CoordinateFrame::CAD_MM);
    assert_eq!(doc.metadata["rhino_unit"], "inches");
}

#[test]
fn metres_and_custom_units() {
    let m = measure(&load(&unit_archive(Some((4, 0.0)))));
    expect("metres", m.hi[0], 1000.0, 1e-12);
    let m = measure(&load(&unit_archive(Some((11, 0.05)))));
    expect("custom 5 cm", m.hi[0], 50.0, 1e-12);
}

#[test]
fn no_unit_keeps_the_numbers() {
    for u in [None, Some((0, 0.0)), Some((255, 0.0)), Some((11, 0.0))] {
        let doc = load(&unit_archive(u));
        assert_eq!(measure(&doc).hi[0], 1.0, "{u:?}");
        assert_eq!(doc.frame.unit, LengthUnit::Unitless, "{u:?}");
    }
}

// ---- layers, materials, colours --------------------------------------------

fn two_boxes() -> (Archive, Fmt) {
    let mut a = Archive::new(70);
    let f = a.fmt();
    a.layers
        .push(layer(f, 0, "Default", [0, 0, 0], true, Some(1), None));
    a.layers
        .push(layer(f, 1, "Red", [255, 0, 0], true, Some(2), None));
    (a, f)
}

fn node_colour(doc: &Document<f64>, name: &str) -> Option<[f32; 4]> {
    let n = doc
        .scene
        .get(doc.scene.find_by_name(name).unwrap())
        .unwrap();
    doc.materials
        .iter()
        .find(|m| Some(m.id) == n.material)
        .map(|m| m.base_color)
}

#[test]
fn colour_by_layer_and_by_object() {
    let (mut a, f) = two_boxes();
    let w = a.writer;
    a.objects.push(object(
        f,
        &box_brep(f, w, [1.0; 3]),
        Some(&Attr::new(1).layer(1).named("by layer")),
    ));
    a.objects.push(object(
        f,
        &box_brep(f, w, [2.0; 3]),
        Some(&Attr::new(2).layer(1).named("by object").colour([0, 0, 255])),
    ));
    a.objects.push(object(
        f,
        &box_brep(f, w, [3.0; 3]),
        Some(&Attr::new(3).layer(0).named("plain")),
    ));
    let doc = load(&a.bytes());
    assert_eq!(node_colour(&doc, "by layer"), Some([1.0, 0.0, 0.0, 1.0]));
    assert_eq!(node_colour(&doc, "by object"), Some([0.0, 0.0, 1.0, 1.0]));
    assert_eq!(
        node_colour(&doc, "plain"),
        None,
        "a black default layer is no colour"
    );
    let n = doc
        .scene
        .get(doc.scene.find_by_name("by layer").unwrap())
        .unwrap();
    assert_eq!(n.metadata["rhino_layer"], "Red");
}

#[test]
fn srgb_colours_are_linear() {
    let (mut a, f) = two_boxes();
    let w = a.writer;
    a.objects.push(object(
        f,
        &box_brep(f, w, [1.0; 3]),
        Some(&Attr::new(1).named("grey").colour([128, 128, 128])),
    ));
    let c = node_colour(&load(&a.bytes()), "grey").unwrap();
    assert!((c[0] - 0.2158).abs() < 1e-3, "{c:?}");
}

#[test]
fn material_colour_and_transparency() {
    let (mut a, f) = two_boxes();
    let w = a.writer;
    a.materials
        .push(material(f, 7, "Green glass", [0, 255, 0], 0.25));
    a.objects.push(object(
        f,
        &box_brep(f, w, [1.0; 3]),
        Some(&Attr::new(1).layer(1).named("glass").material(7)),
    ));
    let doc = load(&a.bytes());
    assert_eq!(node_colour(&doc, "glass"), Some([0.0, 1.0, 0.0, 0.75]));
}

#[test]
fn hidden_objects_and_layers_are_kept_hidden() {
    let mut a = Archive::new(70);
    let f = a.fmt();
    let w = a.writer;
    a.layers
        .push(layer(f, 0, "Parent", [0; 3], false, Some(1), None));
    a.layers
        .push(layer(f, 1, "Child", [0; 3], true, Some(2), Some(1)));
    a.layers
        .push(layer(f, 2, "Shown", [0; 3], true, Some(3), None));
    for (i, (name, l, hide)) in [
        ("child", 1, false),
        ("shown", 2, false),
        ("hidden", 2, true),
    ]
    .into_iter()
    .enumerate()
    {
        let mut at = Attr::new(i as u8 + 1).layer(l).named(name);
        if hide {
            at = at.hidden();
        }
        a.objects
            .push(object(f, &box_brep(f, w, [1.0; 3]), Some(&at)));
    }
    let doc = load(&a.bytes());
    let vis = |n: &str| {
        doc.scene
            .get(doc.scene.find_by_name(n).unwrap())
            .unwrap()
            .visible
    };
    assert!(!vis("child"), "a layer hidden by its parent");
    assert!(vis("shown"));
    assert!(!vis("hidden"));
    let n = doc
        .scene
        .get(doc.scene.find_by_name("child").unwrap())
        .unwrap();
    assert_eq!(n.metadata["rhino_layer"], "Parent::Child");
}

// ---- instances -------------------------------------------------------------

fn instance_archive(v6: bool, version: u32) -> Archive {
    let mut a = Archive::new(version);
    let f = a.fmt();
    let w = a.writer;
    a.objects.push(object(
        f,
        &box_brep(f, w, [10.0; 3]),
        Some(&Attr::new(1).named("member").member()),
    ));
    a.idefs.push(idef(f, v6, 100, "Block", &[1]));
    a.objects.push(object(
        f,
        &iref(f, 100, translation(100.0, 0.0, 0.0)),
        Some(&Attr::new(2).named("first")),
    ));
    a.objects.push(object(
        f,
        &iref(f, 100, translation(0.0, 200.0, 0.0)),
        Some(&Attr::new(3).named("second")),
    ));
    a
}

#[test]
fn instances_share_geometry() {
    for (v6, version) in [(true, 70), (false, 70), (true, 5), (false, 50)] {
        let doc = load(&instance_archive(v6, version).bytes());
        assert_eq!(doc.breps.len(), 1, "one B-rep for both instances");
        let flat = doc.scene.flatten();
        assert_eq!(flat.len(), 2, "{v6} {version}");
        let ts: Vec<[f64; 3]> = flat
            .iter()
            .map(|(_, m)| {
                let t = m.translation();
                [t.x(), t.y(), t.z()]
            })
            .collect();
        assert!(
            ts.contains(&[100.0, 0.0, 0.0]) && ts.contains(&[0.0, 200.0, 0.0]),
            "{ts:?}"
        );
        let m = measure(&doc);
        expect("area", m.area, 1200.0, 1e-9);
        expect("volume", m.volume, 2000.0, 1e-9);
        assert_eq!(m.hi, [110.0, 210.0, 10.0]);
        assert_eq!(m.lo, [0.0, 0.0, 0.0]);
    }
}

#[test]
fn instance_translation_is_scaled_by_the_unit() {
    let mut a = instance_archive(true, 70);
    a.unit = Some((8, 0.0));
    let doc = load(&a.bytes());
    let m = measure(&doc);
    assert!(
        within(m.hi[0], 100.0 * 25.4 + 10.0 * 25.4, 1e-9),
        "{:?}",
        m.hi
    );
}

#[test]
fn an_instance_inherits_the_colour_of_a_layer_member() {
    let mut a = Archive::new(70);
    let f = a.fmt();
    let w = a.writer;
    a.layers
        .push(layer(f, 0, "Red", [255, 0, 0], true, Some(1), None));
    a.objects.push(object(
        f,
        &box_brep(f, w, [1.0; 3]),
        Some(&Attr::new(1).named("member").member().colour([0, 0, 255])),
    ));
    a.idefs.push(idef(f, true, 100, "B", &[1]));
    a.objects.push(object(
        f,
        &iref(f, 100, translation(0.0, 0.0, 0.0)),
        Some(&Attr::new(2).named("inst")),
    ));
    let doc = load(&a.bytes());
    assert_eq!(node_colour(&doc, "member"), Some([0.0, 0.0, 1.0, 1.0]));
}

#[test]
fn nested_instances_compose() {
    let mut a = instance_archive(true, 70);
    let f = a.fmt();
    // An outer block holding the reference "first".
    a.objects.push(object(
        f,
        &iref(f, 100, translation(5.0, 0.0, 0.0)),
        Some(&Attr::new(10).named("inner").member()),
    ));
    a.idefs.push(idef(f, true, 101, "Outer", &[10]));
    a.objects.push(object(
        f,
        &iref(f, 101, translation(0.0, 0.0, 1000.0)),
        Some(&Attr::new(11).named("outer")),
    ));
    let doc = load(&a.bytes());
    assert_eq!(doc.breps.len(), 1);
    assert_eq!(doc.scene.flatten().len(), 3);
    let m = measure(&doc);
    assert_eq!(m.hi[2], 1010.0);
}

/// A chain of `n` blocks, each holding one reference to the next, which ends
/// in a box.
fn chain(n: u8, loop_back: bool) -> Archive {
    let mut a = Archive::new(70);
    let f = a.fmt();
    let w = a.writer;
    a.objects.push(object(
        f,
        &box_brep(f, w, [1.0; 3]),
        Some(&Attr::new(250).named("leaf").member()),
    ));
    for i in 0..n {
        let target = if i + 1 < n {
            100 + i + 1
        } else if loop_back {
            100
        } else {
            101 + n
        };
        a.objects.push(object(
            f,
            &iref(f, target, translation(1.0, 0.0, 0.0)),
            Some(&Attr::new(10 + i).named("link").member()),
        ));
        a.idefs.push(idef(f, true, 100 + i, "link", &[10 + i]));
    }
    a.idefs.push(idef(f, true, 101 + n, "end", &[250]));
    a.objects.push(object(
        f,
        &iref(f, 100, translation(0.0, 0.0, 0.0)),
        Some(&Attr::new(200).named("top")),
    ));
    a
}

#[test]
fn deep_and_cyclic_instances_are_cut() {
    let shallow = read(&chain(10, false).bytes(), "t").unwrap();
    assert_eq!(shallow.scene.flatten().len(), 1);
    // Too deep: the chain is cut and reported; if no box was reached the
    // archive holds no geometry, which is an error and not a panic.
    match read(&chain(60, false).bytes(), "t") {
        Ok(d) => assert!(provenance(&d).contains("deeper")),
        Err(e) => assert!(e.to_string().contains("no geometry"), "{e}"),
    }
    match read(&chain(5, true).bytes(), "t") {
        Ok(d) => assert!(provenance(&d).contains("contains itself")),
        Err(e) => assert!(e.to_string().contains("no geometry"), "{e}"),
    }
}

#[test]
fn many_instances_stop_at_the_node_budget() {
    // 100 blocks of 100 references each: 10^4 references, 10^6 nodes if they
    // were all expanded.
    let mut a = Archive::new(70);
    let f = a.fmt();
    let w = a.writer;
    a.objects.push(object(
        f,
        &box_brep(f, w, [1.0; 3]),
        Some(&Attr::new(1).named("leaf").member()),
    ));
    a.idefs.push(idef(f, true, 100, "leaf", &[1]));
    // Each level lists its reference object 100 times.
    a.objects.push(object(
        f,
        &iref(f, 100, translation(0.0, 0.0, 0.0)),
        Some(&Attr::new(2).named("l1").member()),
    ));
    a.idefs.push(idef(f, true, 101, "l1", &[2; 100]));
    a.objects.push(object(
        f,
        &iref(f, 101, translation(0.0, 0.0, 0.0)),
        Some(&Attr::new(3).named("l2").member()),
    ));
    a.idefs.push(idef(f, true, 102, "l2", &[3; 100]));
    a.objects.push(object(
        f,
        &iref(f, 102, translation(0.0, 0.0, 0.0)),
        Some(&Attr::new(4).named("l3").member()),
    ));
    a.idefs.push(idef(f, true, 103, "l3", &[4; 100]));
    a.objects.push(object(
        f,
        &iref(f, 103, translation(0.0, 0.0, 0.0)),
        Some(&Attr::new(5).named("top")),
    ));
    let doc = load(&a.bytes());
    assert!(doc.scene.len() <= super::build::MAX_NODES + 8);
    assert!(provenance(&doc).contains("node limit"));
}

// ---- what is not read ------------------------------------------------------

#[test]
fn unread_objects_are_counted() {
    let mut a = Archive::new(70);
    let f = a.fmt();
    let w = a.writer;
    a.objects.push(object(f, &box_brep(f, w, [1.0; 3]), None));
    a.objects.push(object(
        f,
        &f.class(POINT, &W::new().u8(0x10).pt([0.0; 3]).done()),
        None,
    ));
    a.objects
        .push(object(f, &line(f, [0.0; 3], [1.0, 0.0, 0.0]), None));
    let doc = load(&a.bytes());
    let p = provenance(&doc);
    assert!(p.contains("1 point"), "{p}");
    assert!(p.contains("1 curve"), "{p}");
}

#[test]
fn a_failed_face_is_drawn_from_its_render_mesh() {
    let f = Fmt { version: 70 };
    let w = 200_900_000;
    let mut spec = box_spec(f, [0.0; 3], [10.0; 3], &[]);
    // Lose the surface of the top face, and give the face its render mesh.
    spec.surfaces[1] = Vec::new();
    spec.render = vec![None; 6];
    let quad = mesh(
        f,
        false,
        &[
            [0.0, 0.0, 10.0],
            [10.0, 0.0, 10.0],
            [10.0, 10.0, 10.0],
            [0.0, 10.0, 10.0],
        ],
        &[[0, 1, 2, 3]],
        None,
        None,
    );
    spec.render[1] = Some(quad);
    let doc = load(&single(&brep(f, w, &spec)));
    assert_eq!(doc.breps.len(), 1);
    assert_eq!(doc.meshes.len(), 1);
    let p = provenance(&doc);
    assert!(p.contains("render mesh"), "{p}");
    assert!(
        p.contains("1 B-rep face(s) drawn from their render mesh"),
        "{p}"
    );
    let m = measure(&doc);
    expect("area", m.area, 500.0 + 100.0, 1e-9);
}

#[test]
fn a_failed_face_without_a_render_mesh_is_said() {
    let f = Fmt { version: 70 };
    let mut spec = box_spec(f, [0.0; 3], [10.0; 3], &[]);
    spec.surfaces[1] = Vec::new();
    let doc = load(&single(&brep(f, 200_900_000, &spec)));
    assert!(
        provenance(&doc).contains("no render mesh"),
        "{}",
        provenance(&doc)
    );
    expect("area", measure(&doc).area, 500.0, 1e-9);
}

#[test]
fn old_and_foreign_files_are_refused() {
    let good = single(&box_brep(Fmt { version: 70 }, 200_900_000, [1.0; 3]));
    let mut v1 = good.clone();
    v1[24..32].copy_from_slice(b"       1");
    let e = read(&v1, "t").unwrap_err().to_string();
    assert!(e.contains("version 1"), "{e}");
    let mut v7 = good.clone();
    v7[24..32].copy_from_slice(b"      77");
    assert!(read(&v7, "t").is_err());
    assert!(read(b"", "t").is_err());
    assert!(read(b"PK\x03\x04 not a 3dm file at all, no", "t").is_err());
    // An archive with no object holds no geometry.
    let empty = Archive::new(70).bytes();
    let e = read(&empty, "t").unwrap_err().to_string();
    assert!(e.contains("no geometry"), "{e}");
}

// ---- hostile input ---------------------------------------------------------

fn varied() -> Vec<Vec<u8>> {
    let mut out = vec![
        instance_archive(true, 70).bytes(),
        instance_archive(false, 5).bytes(),
        archive_with(70, |f, w| cylinder_brep(f, w, 3.0, 5.0)),
        archive_with(70, |f, w| sphere_brep(f, w, 3.0)),
        archive_with(70, |f, w| parabola_face_brep(f, w, 8.0, 3.0, 0.1)),
        archive_with(90, |f, _| extrusion(f, &rect_profile(f, 4.0, 6.0), 10.0)),
        archive_with(70, |f, _| cube_mesh(f, true, 2.0)),
        archive_with(3, |f, _| cube_mesh(f, false, 2.0)),
    ];
    let (mut a, f) = two_boxes();
    let w = a.writer;
    a.materials.push(material(f, 7, "m", [0, 255, 0], 0.25));
    a.objects.push(object(
        f,
        &box_brep(f, w, [1.0; 3]),
        Some(&Attr::new(1).layer(1).named("b").material(7)),
    ));
    out.push(a.bytes());
    out
}

#[test]
fn truncation_at_every_offset_never_panics() {
    for bytes in varied() {
        let step = (bytes.len() / 700).max(1);
        for cut in (0..bytes.len()).step_by(step) {
            let _ = read(&bytes[..cut], "t");
        }
        let _ = read(&bytes[..bytes.len() - 1], "t");
    }
}

#[test]
fn byte_flips_never_panic() {
    for bytes in varied() {
        let step = (bytes.len() / 200).max(1);
        for at in (0..bytes.len()).step_by(step) {
            for x in [0x01u8, 0xff] {
                let mut b = bytes.clone();
                b[at] ^= x;
                let _ = read(&b, "t");
            }
        }
    }
}

#[test]
fn huge_counts_never_panic_or_allocate() {
    for bytes in varied() {
        let step = (bytes.len() / 150).max(1);
        for at in (0..bytes.len().saturating_sub(4)).step_by(step) {
            for v in [0x7fff_ffffu32, 0x0100_0000] {
                let mut b = bytes.clone();
                b[at..at + 4].copy_from_slice(&v.to_le_bytes());
                let _ = read(&b, "t");
            }
        }
    }
}

#[test]
fn a_zlib_bomb_is_refused() {
    // A buffer that declares 36 bytes but inflates to 64 MiB.
    let f = Fmt { version: 70 };
    let bomb = zlib_compress(&vec![0u8; 64 << 20], Level::FAST);
    assert!(bomb.len() < 200 << 10);
    let mut w = W::new()
        .u8(0x31)
        .i32(3)
        .i32(1)
        .zeros(64 + 16 + 64 + 4)
        .zeros(5)
        .i32(4)
        .u32(0)
        .u32(1)
        .u32(2)
        .u32(2)
        .u32(36)
        .u32(crc32(&[0; 36]))
        .u8(1)
        .bytes(&f.anon(&bomb));
    w = w.u32(0).u32(0).u32(0).u32(0);
    let class = f.class(MESH, &w.done());
    assert!(read(&single(&class), "t").is_err());
    // And one that declares more than a buffer may hold.
    let w = W::new()
        .u8(0x31)
        .i32(3)
        .i32(1)
        .zeros(64 + 16 + 64 + 4)
        .zeros(5)
        .i32(4)
        .u32(0)
        .u32(1)
        .u32(2)
        .u32(2)
        .u32(0xf000_0000)
        .u32(0)
        .u8(1)
        .bytes(&f.anon(&zlib_stored(&[0; 36])));
    assert!(read(&single(&f.class(MESH, &w.done())), "t").is_err());
}

#[test]
fn enormous_declared_sizes_are_refused() {
    let f = Fmt { version: 70 };
    let verts = u32::MAX / 2;
    let w = W::new()
        .u8(0x11)
        .u32(verts)
        .u32(verts)
        .zeros(64 + 16 + 64 + 4)
        .zeros(5)
        .i32(4);
    assert!(read(&single(&f.class(MESH, &w.done())), "t").is_err());
}

#[test]
fn a_chunk_longer_than_its_parent_is_refused() {
    let mut bytes = single(&box_brep(Fmt { version: 70 }, 200_900_000, [1.0; 3]));
    // The first table's length.
    let at = 32 + 4;
    bytes[at..at + 8].copy_from_slice(&i64::MAX.to_le_bytes());
    assert!(read(&bytes, "t").is_err());
}
