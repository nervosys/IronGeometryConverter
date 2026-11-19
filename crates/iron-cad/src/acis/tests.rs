//! Tests of the ACIS reader on small hand-written SAT and SAB streams.
//!
//! The streams are made by [`super::fixtures`], so each test names only what
//! it is about.

use super::fixtures::*;
use crate::sat::read;
use iron_geom::{Document, TessellationOptions};

const NAME: &str = "t";

fn mesh_of(doc: &Document<f64>) -> iron_geom::Mesh<f64> {
    let mut all: Option<iron_geom::Mesh<f64>> = None;
    for b in &doc.breps {
        let (m, report) = b.tessellate_with_report(&TessellationOptions::default());
        assert!(report.skipped.is_empty(), "skipped: {:?}", report.skipped);
        m.validate().unwrap();
        all = match all {
            None => Some(m),
            Some(mut a) => {
                let base = a.positions.len() as u32;
                a.positions.extend(m.positions.iter().copied());
                a.indices.extend(m.indices.iter().map(|i| i + base));
                Some(a)
            }
        };
    }
    all.expect("a body")
}

fn area(doc: &Document<f64>) -> f64 {
    doc.breps
        .iter()
        .map(|b| b.tessellate(&TessellationOptions::default()).surface_area())
        .sum()
}

fn volume(doc: &Document<f64>) -> f64 {
    doc.breps
        .iter()
        .map(|b| {
            b.tessellate(&TessellationOptions::default())
                .signed_volume()
        })
        .sum()
}

fn bounds(doc: &Document<f64>) -> ([f64; 3], [f64; 3]) {
    let m = mesh_of(doc);
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for p in &m.positions {
        for (k, v) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
            lo[k] = lo[k].min(v);
            hi[k] = hi[k].max(v);
        }
    }
    (lo, hi)
}

fn near(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} is not within {tol} of {b}");
}

fn text(d: &Doc) -> Document<f64> {
    read(d.text().as_bytes(), NAME).unwrap_or_else(|e| panic!("{e}\n{}", d.text()))
}

#[test]
fn a_cube_of_planes_has_the_area_and_volume_of_a_cube() {
    let doc = text(&cube(&CubeOpts::default()));
    assert_eq!(doc.breps.len(), 1);
    let b = &doc.breps[0];
    b.validate().unwrap();
    assert_eq!((b.faces.len(), b.edges.len(), b.vertices.len()), (6, 12, 8));
    assert_eq!(b.solids.len(), 1);
    assert!(b.shells[0].closed);
    near(area(&doc), 600.0, 1e-6);
    near(volume(&doc), 1000.0, 1e-6);
    let (lo, hi) = bounds(&doc);
    for k in 0..3 {
        near(lo[k], 0.0, 1e-9);
        near(hi[k], 10.0, 1e-9);
    }
    assert_eq!(
        doc.metadata.get("cad_format").map(String::as_str),
        Some("sat")
    );
}

#[test]
fn units_come_from_the_header_scale() {
    let mut d = cube(&CubeOpts {
        size: 1.0,
        ..CubeOpts::default()
    });
    d.scale = 25.4;
    let doc = text(&d);
    near(volume(&doc), 25.4f64.powi(3), 1e-6);
}

#[test]
fn the_binary_cube_matches_the_text_cube() {
    let mut d = cube(&CubeOpts {
        size: 1.0,
        ..CubeOpts::default()
    });
    d.scale = 10.0;
    let doc = read(&d.sab(), NAME).unwrap();
    near(area(&doc), 600.0, 1e-6);
    near(volume(&doc), 1000.0, 1e-6);
    assert_eq!(
        doc.metadata.get("cad_format").map(String::as_str),
        Some("sab")
    );
}

#[test]
fn a_cylinder_is_a_cone_of_zero_half_angle_between_two_circles() {
    let doc = text(&cylinder(5.0, 20.0));
    let b = &doc.breps[0];
    assert!(b.surfaces.iter().any(|s| s.kind() == "cylinder"));
    assert!(b.curves.iter().any(|c| c.kind() == "circle"));
    let r = 5.0f64;
    let pi = std::f64::consts::PI;
    let exact_area = 2.0 * pi * r * 20.0 + 2.0 * pi * r * r;
    let exact_volume = pi * r * r * 20.0;
    // The meshed circle is a polygon inside the true one.
    assert!(
        (area(&doc) / exact_area - 1.0).abs() < 0.01,
        "{}",
        area(&doc)
    );
    assert!(
        (volume(&doc) / exact_volume - 1.0).abs() < 0.01,
        "{}",
        volume(&doc)
    );
}

#[test]
fn a_sphere_with_no_loop_is_cut_into_hemispheres() {
    let doc = text(&sphere([1.0, 2.0, 3.0], 10.0));
    let pi = std::f64::consts::PI;
    assert!(
        (area(&doc) / (4.0 * pi * 100.0) - 1.0).abs() < 0.01,
        "{}",
        area(&doc)
    );
    let v = volume(&doc);
    assert!(
        (v / (4.0 / 3.0 * pi * 1000.0) - 1.0).abs() < 0.02,
        "volume {v}"
    );
    let (lo, hi) = bounds(&doc);
    near(lo[0], -9.0, 0.2);
    near(hi[2], 13.0, 0.2);
}

#[test]
fn a_torus_with_no_loop_is_cut_into_four_patches() {
    let doc = text(&torus(10.0, 3.0));
    let pi = std::f64::consts::PI;
    let exact = 4.0 * pi * pi * 10.0 * 3.0;
    assert!(
        (area(&doc) / exact - 1.0).abs() < 0.02,
        "{} vs {exact}",
        area(&doc)
    );
    assert!((volume(&doc) / (2.0 * pi * pi * 10.0 * 9.0) - 1.0).abs() < 0.02);
}

#[test]
fn a_torus_patch_bounded_by_four_arcs_has_the_analytic_area() {
    let doc = text(&torus_patch(5.0, 2.0));
    let b = &doc.breps[0];
    assert_eq!(b.faces.len(), 1);
    assert_eq!(b.surfaces[0].kind(), "torus");
    let exact = std::f64::consts::PI.powi(2) * 5.0 * 2.0 / 2.0;
    assert!(
        (area(&doc) / exact - 1.0).abs() < 0.02,
        "{} vs {exact}",
        area(&doc)
    );
}

#[test]
fn a_spline_face_reads_its_stored_bspline_in_either_spelling() {
    for rational in [false, true] {
        let doc = text(&spline_patch(rational));
        let b = &doc.breps[0];
        assert_eq!(b.surfaces[0].kind(), "nurbs");
        let exact = 10.0 * 500.0f64.sqrt();
        near(area(&doc), exact, 1e-3);
    }
}

#[test]
fn an_intersection_curve_edge_follows_its_bspline() {
    let doc = text(&cube(&CubeOpts {
        intcurve_edge: true,
        ..CubeOpts::default()
    }));
    assert!(doc.breps[0].curves.iter().any(|c| c.kind() == "nurbs"));
    near(area(&doc), 600.0, 1e-6);
    near(volume(&doc), 1000.0, 1e-6);
}

#[test]
fn a_transform_rotates_scales_and_translates_the_body() {
    let rot = [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
    let doc = text(&cube(&CubeOpts {
        transform: Some((rot, 2.0, [100.0, 0.0, 0.0])),
        ..CubeOpts::default()
    }));
    near(area(&doc), 2400.0, 1e-5);
    near(volume(&doc), 8000.0, 1e-4);
    let (lo, hi) = bounds(&doc);
    near(lo[0], 80.0, 1e-9);
    near(hi[0], 100.0, 1e-9);
    near(lo[1], 0.0, 1e-9);
    near(hi[1], 20.0, 1e-9);
    near(hi[2], 20.0, 1e-9);
}

#[test]
fn a_reflecting_transform_keeps_the_solid_outward() {
    let mirror = [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let doc = text(&cube(&CubeOpts {
        transform: Some((mirror, 1.0, [0.0; 3])),
        ..CubeOpts::default()
    }));
    near(volume(&doc), 1000.0, 1e-6);
    let (lo, hi) = bounds(&doc);
    near(lo[0], -10.0, 1e-9);
    near(hi[0], 0.0, 1e-9);
}

#[test]
fn colours_come_from_face_then_body_attributes_as_linear_materials() {
    let doc = text(&cube(&CubeOpts {
        face_colour: Some([1.0, 0.0, 0.0]),
        body_colour: Some([0.0, 0.0, 1.0]),
        ..CubeOpts::default()
    }));
    let b = &doc.breps[0];
    assert_eq!(doc.materials.len(), 2);
    let red = b.faces[0].material.expect("face colour") as usize;
    let blue = b.faces[1].material.expect("body colour") as usize;
    assert_eq!(doc.materials[red].base_color, [1.0, 0.0, 0.0, 1.0]);
    assert_eq!(doc.materials[blue].base_color, [0.0, 0.0, 1.0, 1.0]);
    assert!(b.faces[1..].iter().all(|f| f.material == Some(blue as u32)));
}

#[test]
fn a_mid_grey_attribute_is_stored_linear() {
    let doc = text(&cube(&CubeOpts {
        body_colour: Some([0.5, 0.5, 0.5]),
        ..CubeOpts::default()
    }));
    let c = doc.materials[0].base_color;
    assert!((c[0] - 0.2140).abs() < 1e-3, "{c:?}");
}

#[test]
fn what_is_not_read_is_recorded() {
    let mut d = cube(&CubeOpts::default());
    d.add("pcurve", vec![]);
    d.add("wire", vec![]);
    let doc = text(&d);
    let skipped: Vec<_> = doc
        .provenance
        .iter()
        .filter(|p| p.operation == "import_sat_skipped")
        .collect();
    assert!(
        skipped
            .iter()
            .any(|p| p.detail.contains("pcurve") && p.detail.contains("wire")),
        "{skipped:?}"
    );
}

#[test]
fn a_cone_is_placed_by_its_apex() {
    let doc = text(&cone(5.0, 10.0));
    let b = &doc.breps[0];
    let iron_geom::brep::Surface::Cone {
        apex,
        axis,
        half_angle,
    } = &b.surfaces[0]
    else {
        panic!("{:?}", b.surfaces[0]);
    };
    // The radius shrinks along +z, so the cone opens towards -z from its apex.
    near(apex.z(), 10.0, 1e-9);
    near(axis.z(), -1.0, 1e-9);
    near(*half_angle, 0.5f64.atan(), 1e-9);
    let pi = std::f64::consts::PI;
    let slant = 125.0f64.sqrt();
    let exact_area = pi * 5.0 * slant + pi * 25.0;
    assert!(
        (area(&doc) / exact_area - 1.0).abs() < 0.02,
        "{}",
        area(&doc)
    );
}

#[test]
fn a_cone_frustum_meshes_between_its_two_circles() {
    let doc = text(&frustum(5.0, 3.0, 10.0));
    let pi = std::f64::consts::PI;
    let exact = pi * 10.0 * (25.0 + 5.0 * 3.0 + 9.0) / 3.0;
    assert!(
        (volume(&doc) / exact - 1.0).abs() < 0.02,
        "{}",
        volume(&doc)
    );
    let (lo, hi) = bounds(&doc);
    near(lo[2], 0.0, 1e-9);
    near(hi[2], 10.0, 1e-9);
    near(hi[0], 5.0, 0.05);
}

#[test]
fn a_cylinder_whose_side_loop_runs_a_seam_twice_meshes() {
    let doc = text(&cylinder_seam(5.0, 20.0));
    let pi = std::f64::consts::PI;
    assert!((volume(&doc) / (pi * 25.0 * 20.0) - 1.0).abs() < 0.01);
}

#[test]
fn an_elliptic_cylinder_is_read_as_an_exact_patch() {
    let doc = text(&elliptic_cylinder(5.0, 0.5, 20.0));
    let b = &doc.breps[0];
    assert_eq!(b.faces.len(), 3);
    assert!(b.surfaces.iter().any(|s| s.kind() == "nurbs"));
    let (lo, hi) = {
        let (m, _) = b.tessellate_with_report(&TessellationOptions::default());
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN; 3];
        for p in &m.positions {
            for (k, v) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
                lo[k] = lo[k].min(v);
                hi[k] = hi[k].max(v);
            }
        }
        (lo, hi)
    };
    near(hi[2] - lo[2], 20.0, 1e-6);
    near(hi[0], 5.0, 0.05);
    near(hi[1], 2.5, 0.05);
}

#[test]
fn the_older_save_layout_without_ids_reads_the_same() {
    let d = cube(&CubeOpts::default()).legacy();
    let doc = text(&d);
    near(area(&doc), 600.0, 1e-6);
    near(volume(&doc), 1000.0, 1e-6);
}

#[test]
fn a_shell_whose_faces_all_look_inward_is_turned_over() {
    let mut d = cube(&CubeOpts::default());
    for (name, toks) in &mut d.recs {
        if name == "face" {
            toks[8] = T::Rev;
        }
    }
    let doc = text(&d);
    near(volume(&doc), 1000.0, 1e-6);
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("inside out"))
    );
}

#[test]
fn several_bodies_make_several_nodes() {
    let mut d = cube(&CubeOpts::default());
    d.append(&cylinder(5.0, 20.0));
    let doc = text(&d);
    assert_eq!(doc.breps.len(), 2);
    assert_eq!(doc.scene.nodes.len(), 2);
}

#[test]
fn binary_cylinders_and_spheres_read_too() {
    let mut d = cylinder(0.5, 2.0);
    d.scale = 10.0;
    let doc = read(&d.sab(), NAME).unwrap();
    let pi = std::f64::consts::PI;
    assert!((volume(&doc) / (pi * 25.0 * 20.0) - 1.0).abs() < 0.01);
    let mut d = sphere([0.0; 3], 1.0);
    d.scale = 10.0;
    let doc = read(&d.sab(), NAME).unwrap();
    assert!((area(&doc) / (4.0 * pi * 100.0) - 1.0).abs() < 0.01);
}

// ---- refusals -----------------------------------------------------------

fn refusal(bytes: &[u8]) -> String {
    format!("{}", read(bytes, NAME).unwrap_err())
}

#[test]
fn compressed_data_is_refused_with_a_reason() {
    assert!(refusal(&[0x1f, 0x8b, 8, 0, 0, 0, 0, 0]).contains("compressed"));
    assert!(refusal(b"PK\x03\x04rest").contains("zip"));
    assert!(refusal(&[0x78, 0x9c, 1, 2, 3]).contains("compressed"));
}

#[test]
fn an_unknown_version_is_refused() {
    let t = cube(&CubeOpts::default())
        .text()
        .replacen("20800", "123456", 1);
    let e = refusal(t.as_bytes());
    assert!(e.contains("save-format version"), "{e}");
}

#[test]
fn a_stream_with_no_terminator_is_truncated() {
    let t = cube(&CubeOpts::default())
        .text()
        .replace("End-of-ACIS-data", "");
    assert!(refusal(t.as_bytes()).contains("truncated"));
}

#[test]
fn nothing_and_nonsense_are_refused() {
    refusal(b"");
    refusal(b"hello world");
    refusal(&[0u8; 100]);
    refusal(b"700 0 1 0\n");
}

#[test]
fn a_stream_with_no_body_is_refused() {
    let mut d = Doc::new();
    d.add("point", vec![T::R(-1), T::I(-1), T::R(-1), T::P([0.0; 3])]);
    let e = refusal(d.text().as_bytes());
    assert!(e.contains("no body"), "{e}");
}

// ---- hostile input ------------------------------------------------------

#[test]
fn truncating_a_stream_anywhere_never_panics() {
    let d = cube(&CubeOpts {
        face_colour: Some([1.0, 0.0, 0.0]),
        ..CubeOpts::default()
    });
    let t = d.text();
    for cut in 0..t.len() {
        let _ = read(&t.as_bytes()[..cut], "cut");
    }
    let b = d.sab();
    for cut in 0..b.len() {
        let _ = read(&b[..cut], "cut");
    }
}

fn scramble(original: &[u8], rounds: usize, seed: u64) {
    let mut state = seed;
    let mut next = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state
    };
    for _ in 0..rounds {
        let mut b = original.to_vec();
        for _ in 0..1 + (next() % 8) as usize {
            let at = (next() as usize) % b.len();
            match next() % 4 {
                0 => b[at] = b'0' + (next() % 10) as u8,
                1 => b[at] = b"$#{} -.@"[(next() % 8) as usize],
                2 => b[at] = next() as u8,
                _ => {
                    let to = (at + (next() % 100) as usize).min(b.len());
                    b.drain(at..to);
                }
            }
            if b.is_empty() {
                break;
            }
        }
        let _ = read(&b, "fuzz");
    }
}

#[test]
fn flipped_and_scrambled_bytes_never_panic() {
    for d in [
        cube(&CubeOpts::default()),
        cube(&CubeOpts {
            intcurve_edge: true,
            ..CubeOpts::default()
        }),
        cylinder(5.0, 10.0),
        sphere([0.0; 3], 4.0),
        torus(10.0, 3.0),
        spline_patch(true),
    ] {
        scramble(d.text().as_bytes(), 120, 0x2545_f491_4f6c_dd1d);
        scramble(&d.sab(), 120, 0x9e37_79b9_7f4a_7c15);
    }
}

const HEAD: &str = "20800 0 1 0\n9 Synthetic 5 ACIS1 4 date\n1 1e-06 1e-10\n";

#[test]
fn huge_counts_and_lengths_are_refused_not_allocated() {
    for t in [
        format!("{HEAD}body @99999999999999 x #\nEnd-of-ACIS-data\n"),
        format!(
            "{HEAD}spline-surface $-1 -1 $-1 forward {{ nubs 1 1 both open open none none 99999999 99999999 0 1 }} #\nEnd-of-ACIS-data\n"
        ),
        "99999999999999999999 0 1 0\n".to_string(),
    ] {
        let _ = read(t.as_bytes(), "huge");
    }
    // A spline whose knot count outruns its fields.
    let mut d = spline_patch(false);
    for (name, toks) in &mut d.recs {
        if name == "spline-surface" {
            for t in toks.iter_mut() {
                if let T::I(3) = t {
                    *t = T::I(1 << 30);
                }
            }
        }
    }
    let _ = read(d.text().as_bytes(), "huge");
}

#[test]
fn deeply_nested_subtypes_are_refused() {
    let mut s = format!("{HEAD}spline-surface $-1 -1 $-1 forward ");
    s.push_str(&"{ ".repeat(100_000));
    s.push_str(" #\nEnd-of-ACIS-data\n");
    let _ = read(s.as_bytes(), "deep");
}

#[test]
fn reference_cycles_do_not_hang() {
    let mut d = cube(&CubeOpts::default());
    for (name, toks) in &mut d.recs {
        // Every `next` of the chains points back up the chain.
        match name.as_str() {
            "lump" => toks[3] = T::R(1),
            "shell" => toks[3] = T::R(2),
            "face" => toks[3] = T::R(3),
            "loop" => toks[3] = T::R(9),
            "coedge" => toks[3] = T::R(15),
            _ => {}
        }
    }
    let _ = read(d.text().as_bytes(), "cycle");
    // A coedge ring that never returns to its start.
    let mut d = cube(&CubeOpts::default());
    for (i, (name, toks)) in d.recs.iter_mut().enumerate() {
        if name == "coedge" {
            toks[3] = T::R(i as i64 + 1);
            toks[6] = T::R(i as i64);
        }
    }
    let _ = read(d.text().as_bytes(), "cycle");
    // Everything pointing at the body.
    let mut d = cube(&CubeOpts::default());
    for (name, toks) in &mut d.recs {
        if name != "point" && name != "plane-surface" && name != "straight-curve" {
            for t in toks.iter_mut() {
                if let T::R(n) = t {
                    *n = 0;
                }
            }
        }
    }
    let _ = read(d.text().as_bytes(), "cycle");
}

#[test]
fn many_records_pointing_at_one_chain_do_not_multiply_the_work() {
    let mut d = cube(&CubeOpts::default());
    for _ in 0..20_000 {
        d.add(
            "body",
            vec![T::R(-1), T::I(-1), T::R(-1), T::R(1), T::R(-1), T::R(-1)],
        );
    }
    let start = std::time::Instant::now();
    let doc = text(&d);
    assert_eq!(doc.breps.len(), 1);
    assert!(start.elapsed().as_secs() < 20);
}
