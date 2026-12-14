//! `iron_cad::pvz::read` (the port of cadmpeg's Creo View reader) against
//! cadmpeg's own `.pvz` codec on code-built packages. The port replaces
//! cadmpeg for `.pvz` once it reads what cadmpeg reads; this test reports
//! triangles, area, bounds and materials for both and asserts the port covers
//! what cadmpeg covers. It goes when cadmpeg does.
//!
//! No `.pvz` file is kept in this repository (cadmpeg ships none either), so
//! the packages are the ones `iron-cad`'s own tests use
//! (`iron-cad/src/pvz/testkit.rs`, included here by path): the same bytes go
//! to both readers. They are cadmpeg-codec-pvz's `test_support` packages.

#![cfg(feature = "native-cad")]
#![allow(dead_code)]

use iron_core::Vec3;
use iron_formats::{ImportContext, Importer};
use iron_geom::{Document, GeometryRef, TessellationOptions};

// What the included kit needs of the crate it sits in. The file is declared
// here rather than inside `mod pvz`, where its path would be resolved through a
// `tests/pvz` directory that does not exist: Windows lets `..` step out of a
// missing directory, Linux does not.
#[path = "../../iron-cad/src/pvz/layout.rs"]
mod pvz_layout;
mod pvz {
    pub(crate) use super::pvz_layout as layout;
}
#[path = "../../iron-cad/src/pvz/testkit.rs"]
mod testkit;
use testkit::solids::*;
use testkit::*;

/// What a document comes to once meshed, with every node's placement applied.
#[derive(Debug, Clone, Copy)]
struct Measure {
    triangles: usize,
    area: f64,
    lo: [f64; 3],
    hi: [f64; 3],
    materials: usize,
    skipped: usize,
    nodes: usize,
}

fn world(doc: &Document<f64>, node: usize, p: Vec3<f64>) -> Vec3<f64> {
    let mut p = p;
    let mut at = Some(node);
    while let Some(index) = at {
        p = doc.scene.nodes[index].transform.transform_point(p);
        at = doc.scene.nodes[index].parent;
    }
    p
}

fn measure(doc: &Document<f64>) -> Measure {
    let mut m = Measure {
        triangles: 0,
        area: 0.0,
        lo: [f64::MAX; 3],
        hi: [f64::MIN; 3],
        materials: doc.materials.len(),
        skipped: 0,
        nodes: doc.scene.nodes.len(),
    };
    for (index, node) in doc.scene.nodes.iter().enumerate() {
        for geometry in &node.geometry {
            let mesh = match geometry {
                GeometryRef::Mesh(id) => doc.mesh(*id).cloned(),
                GeometryRef::Brep(id) => doc.breps.iter().find(|b| b.id == *id).map(|b| {
                    let (mesh, report) = b.tessellate_with_report(&TessellationOptions::default());
                    m.skipped += report.skipped.len();
                    mesh
                }),
                _ => None,
            };
            let Some(mesh) = mesh else { continue };
            m.triangles += mesh.num_faces();
            // Area of the placed copy: every triangle in world coordinates.
            let placed: Vec<Vec3<f64>> = mesh
                .positions
                .iter()
                .map(|p| world(doc, index, *p))
                .collect();
            for t in mesh.indices.as_chunks::<3>().0 {
                let (a, b, c) = (
                    placed[t[0] as usize],
                    placed[t[1] as usize],
                    placed[t[2] as usize],
                );
                m.area += 0.5 * (b - a).cross(c - a).length();
            }
            for p in &mesh.positions {
                let q = world(doc, index, *p);
                for (k, v) in [q.x(), q.y(), q.z()].into_iter().enumerate() {
                    m.lo[k] = m.lo[k].min(v);
                    m.hi[k] = m.hi[k].max(v);
                }
            }
        }
    }
    if m.triangles == 0 {
        (m.lo, m.hi) = ([0.0; 3], [0.0; 3]);
    }
    m
}

fn through_cadmpeg(name: &str, data: &[u8]) -> iron_core::Result<Document<f64>> {
    let context = ImportContext {
        file_name: Some(name.into()),
        ..Default::default()
    };
    iron_formats::cad::CadImporter::new(iron_formats::Format::CreoView).read(data, &context)
}

fn row(file: &str, who: &str, m: &Measure) {
    eprintln!(
        "{file:<20} {who:<8} tris {:>5}  area {:>10.3}  bounds [{:.3} {:.3} {:.3}] .. [{:.3} {:.3} {:.3}]  materials {}  nodes {}  skipped {}",
        m.triangles,
        m.area,
        m.lo[0],
        m.lo[1],
        m.lo[2],
        m.hi[0],
        m.hi[1],
        m.hi[2],
        m.materials,
        m.nodes,
        m.skipped
    );
}

/// Compare the two readers on one package; returns (cadmpeg, port).
fn compare(name: &str, data: &[u8]) -> (Option<Measure>, Measure) {
    let theirs = match through_cadmpeg(name, data) {
        Ok(d) => Some(measure(&d)),
        Err(e) => {
            eprintln!("{name:<20} cadmpeg  refused: {e}");
            None
        }
    };
    let ours_doc = iron_cad::pvz::read(data, name).unwrap_or_else(|e| panic!("{name}: {e}"));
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

/// The port covers what cadmpeg reads: at least as many triangles (for flat
/// faces), area never
/// short of cadmpeg's by more than `area_tol` (relative), and bounds within 1 %
/// of the extent.
fn covers(name: &str, ours: &Measure, theirs: &Measure, area_tol: f64) {
    // A curved face is meshed to each tessellator's own tolerance (cadmpeg's
    // cylinder is 2818 triangles, the port's 124 for the same area), so the
    // triangle count is a coverage figure only where every face is flat.
    assert!(
        area_tol > 0.01 || ours.triangles >= theirs.triangles,
        "{name}: port triangles {} < cadmpeg {}",
        ours.triangles,
        theirs.triangles
    );
    assert!(
        ours.area >= theirs.area * (1.0 - area_tol),
        "{name}: port area {} < cadmpeg {}",
        ours.area,
        theirs.area
    );
    for k in 0..3 {
        let slack = 1e-3 + 0.01 * (theirs.hi[k] - theirs.lo[k]);
        assert!(ours.lo[k] <= theirs.lo[k] + slack, "{name}: axis {k} low");
        assert!(ours.hi[k] >= theirs.hi[k] - slack, "{name}: axis {k} high");
    }
}

fn check(name: &str, data: &[u8], area_tol: f64, expect_area: Option<f64>) {
    let (theirs, ours) = compare(name, data);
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
        covers(name, &ours, &t, area_tol);
    }
}

#[test]
fn every_structure_signature_reads_the_assembly() {
    // Two meshes, the bracket twice (one placed with scale 2): the tetrahedron
    // of edge 10 mm has area 50 * (3 + sqrt 3) and the plate is 20 x 20.
    let tetra = 50.0 * (3.0 + 3.0_f64.sqrt());
    let expect = tetra + 4.0 * tetra + 400.0;
    for digits in ["0301", "0302", "0303", "0304", "0305"] {
        let name = format!("assembly_{digits}.pvz");
        check(
            &name,
            &assembly(&format!("PV-PVS{digits}")),
            1e-3,
            Some(expect),
        );
    }
}

#[test]
fn the_xml_structure_reads_the_same() {
    let structure = br#"<PV_FILE type="PVS" version="0302">
<section_index><internal_section type="2"/><internal_section type="3"/></section_index>
<section_structure>
  <component name="TOP.ASM">
    <component_instance index="1" translation="0.1,0,0" orientation="0,1,0,-1,0,0,0,0,1" id="1"/>
  </component>
  <component name="BRACKET.PRT">
    <shape_source file_name="bracket.ol" bbox="0,0,0,0.01,0.01,0.01"/>
  </component>
</section_structure>
<section_properties>
  <property_component_ref><property name="Source_file_name" value="top.asm"/></property_component_ref>
</section_properties>
</PV_FILE>"#;
    let bytes = package(&[("model.pvs", structure), ("bracket.ol", &bracket_member())]);
    check(
        "xml_structure.pvz",
        &bytes,
        1e-3,
        Some(50.0 * (3.0 + 3.0_f64.sqrt())),
    );
}

#[test]
fn the_exact_cubes_read_the_same() {
    // Two cubes of side 10 mm and the plate's tessellation (400).
    check("exact_cubes.pvz", &exact_assembly(), 1e-3, Some(1600.0));
}

#[test]
fn a_structure_without_geometry_reads_the_same() {
    let bytes = package(&[("model.pvs", &assembly_structure("PV-PVS0304"))]);
    let (theirs, ours) = compare("structure_without_geometry.pvz", &bytes);
    assert_eq!(ours.triangles, 0);
    assert_eq!(ours.nodes, 4);
    if let Some(t) = theirs {
        assert_eq!(t.triangles, 0);
    }
}

#[test]
fn a_cylinder_reads_the_same() {
    let (r, h) = (RADIUS * 1000.0, HEIGHT * 1000.0);
    let area = 2.0 * std::f64::consts::PI * r * (r + h);
    check(
        "exact_cylinder.pvz",
        &solid_package(cylinder_stream()),
        0.02,
        Some(area),
    );
}

#[test]
fn a_cone_reads_the_same() {
    let (r, h) = (RADIUS * 1000.0, HEIGHT * 1000.0);
    let area = std::f64::consts::PI * r * (r + r.hypot(h));
    check(
        "exact_cone_apex.pvz",
        &solid_package(cone_stream()),
        0.02,
        Some(area),
    );
}

#[test]
fn a_rational_bspline_face_reads_the_same() {
    check(
        "exact_bspline_face.pvz",
        &cube_package(1, PlanarCarrier::RationalBspline),
        1e-3,
        Some(600.0),
    );
}

#[test]
fn secondary_pcurves_read_the_same() {
    check(
        "exact_secondary_pcurves.pvz",
        &cube_package(1, PlanarCarrier::SecondaryPcurves),
        1e-3,
        Some(600.0),
    );
}

#[test]
fn a_holed_block_reads_the_same() {
    let (side, hole, thickness) = (
        BLOCK_SIDE * 1000.0,
        HOLE_SIDE * 1000.0,
        BLOCK_THICKNESS * 1000.0,
    );
    let face = side * side - hole * hole;
    let area = 2.0 * face + 4.0 * (side + hole) * thickness;
    check(
        "exact_holed_block.pvz",
        &solid_package(polyhedron_stream(&holed_block())),
        1e-3,
        Some(area),
    );
}

#[test]
fn a_closed_and_an_open_shell_read_the_same() {
    // The cube (600) and a 10 x 10 sheet: 700. cadmpeg meshes the sheet too.
    check(
        "cube_and_sheet.pvz",
        &part_package(&cube_and_sheet_member()),
        1e-3,
        Some(700.0),
    );
}
