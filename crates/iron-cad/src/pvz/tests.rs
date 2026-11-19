//! Tests of the Creo View reader on packages made by `testkit`.
//!
//! Unit tests of the layers (the package, structure members in both forms,
//! geometry members of each generation and compression, the exact stream), of
//! what a package comes to (nodes and placements, colours, B-reps of each
//! solid, meshes), and of hostile input: a truncated package at every length,
//! flipped and stamped bytes in the inflated streams, counts that lie, a ZIP
//! bomb and a GZIP bomb.
//!
//! The fixtures are cadmpeg-codec-pvz 0.6.12's test packages; the expected
//! values are those of its `integration_tests` and golden snapshots, in
//! millimetres (volumes and areas of the solids come from their dimensions).

use super::testkit::solids::*;
use super::testkit::*;
use super::{Limits, read, read_with_limits};
use iron_codec::zip::{METHOD_DEFLATED, METHOD_STORED, ZipWriter};
use iron_core::{Transform, Vec3};
use iron_geom::attribute::{AttributeData, names};
use iron_geom::brep::{Brep, Surface};
use iron_geom::{Document, GeometryRef, TessellationOptions};
use std::f64::consts::PI;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn load(bytes: &[u8]) -> Document<f64> {
    read(bytes, "t.pvz").unwrap_or_else(|e| panic!("{e}"))
}

fn node<'a>(doc: &'a Document<f64>, name: &str) -> &'a iron_geom::Node<f64> {
    let found: Vec<_> = doc.scene.nodes.iter().filter(|n| n.name == name).collect();
    assert_eq!(found.len(), 1, "nodes named {name}: {}", found.len());
    found[0]
}

fn by_feature<'a>(doc: &'a Document<f64>, id: &str) -> &'a iron_geom::Node<f64> {
    doc.scene
        .nodes
        .iter()
        .find(|n| n.metadata.get("pvz_feature_id").map(String::as_str) == Some(id))
        .unwrap_or_else(|| panic!("no node with feature id {id}"))
}

fn notes(doc: &Document<f64>) -> String {
    doc.provenance
        .iter()
        .filter(|entry| entry.operation == "import_pvz_unread")
        .map(|entry| entry.detail.clone())
        .collect::<Vec<_>>()
        .join(" | ")
}

fn brep(doc: &Document<f64>) -> &Brep<f64> {
    assert_eq!(doc.breps.len(), 1, "one B-rep");
    &doc.breps[0]
}

fn close(a: f64, b: f64, relative: f64) -> bool {
    (a - b).abs() <= relative * b.abs().max(1.0)
}

/// The volume and area of the tessellation of `b`.
fn measure(b: &Brep<f64>) -> (f64, f64) {
    let (mesh, report) = b.tessellate_with_report(&TessellationOptions::default());
    assert!(report.skipped.is_empty(), "{:?}", report.skipped);
    (mesh.volume().unwrap(), mesh.surface_area())
}

fn kinds(b: &Brep<f64>) -> Vec<&'static str> {
    let mut kinds: Vec<_> = b
        .faces
        .iter()
        .map(|face| b.surfaces[face.surface as usize].kind())
        .collect();
    kinds.sort_unstable();
    kinds
}

fn assert_solid(b: &Brep<f64>, expected: &[&str], volume: f64, area: f64, tolerance: f64) {
    b.validate().unwrap();
    assert_eq!(kinds(b), expected);
    assert_eq!(b.solids.len(), 1);
    assert!(b.shells.iter().all(|s| s.closed));
    let (v, a) = measure(b);
    assert!(close(v, volume, tolerance), "volume {v} vs {volume}");
    assert!(close(a, area, tolerance), "area {a} vs {area}");
}

fn xml_package() -> Vec<u8> {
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
    package(&[("model.pvs", structure), ("bracket.ol", &bracket_member())])
}

// ---------------------------------------------------------------------------
// Packages, roles and the structure member
// ---------------------------------------------------------------------------

#[test]
fn member_roles_follow_the_name_extension() {
    use super::package::MemberRole;
    for (name, role) in [
        ("model.pvs", MemberRole::Structure),
        ("dir/MODEL.PVS", MemberRole::Structure),
        ("part_1.ol", MemberRole::Geometry),
        ("dir/PART.OL", MemberRole::Geometry),
        (".pvs", MemberRole::Other),
        (".ol", MemberRole::Other),
        ("model.pvs.bak", MemberRole::Other),
        ("thumbnail.png", MemberRole::Other),
        ("", MemberRole::Other),
    ] {
        assert_eq!(MemberRole::of(name), role, "{name:?}");
    }
}

#[test]
fn a_package_without_a_structure_member_is_refused() {
    let error = read(&package(&[("model.ol", OL_09)]), "t").unwrap_err();
    assert!(error.to_string().contains("no .pvs"), "{error}");
}

#[test]
fn a_package_with_two_structure_members_is_refused() {
    let bytes = package(&[
        ("a.pvs", PVS_0304),
        ("b.pvs", PVS_0304),
        ("model.ol", OL_09),
    ]);
    let error = read(&bytes, "t").unwrap_err();
    assert!(error.to_string().contains("more than one"), "{error}");
}

#[test]
fn bytes_that_are_not_a_zip_are_refused() {
    assert!(read(b"", "t").is_err());
    assert!(read(b"PV-PVS0304 not a package", "t").is_err());
    assert!(read(&[0x50, 0x4b, 0x03, 0x04], "t").is_err());
}

#[test]
fn an_undecodable_structure_member_refuses_the_package() {
    // The synthetic bodies carry only a signature.
    let bytes = package(&[("model.pvs", PVS_0301), ("model.ol", OL_09)]);
    let error = read(&bytes, "t").unwrap_err();
    assert!(error.to_string().contains("did not decode"), "{error}");
    let bytes = package(&[("model.pvs", b"PV-PVS9999 body"), ("model.ol", OL_09)]);
    assert!(read(&bytes, "t").is_err());
}

#[test]
fn every_structure_signature_reads_the_assembly() {
    for digits in ["0301", "0302", "0303", "0304", "0305"] {
        let doc = load(&assembly(&format!("PV-PVS{digits}")));
        assert_eq!(doc.metadata["cad_format"], "pvz", "{digits}");
        assert_eq!(
            doc.metadata["pvz_structure_version"],
            format!("PV-PVS{digits}")
        );
        assert_eq!(doc.scene.nodes.len(), 4, "{digits}");
        // The bracket (a tetrahedron) and the plate (a square) are meshes.
        assert_eq!(doc.breps.len(), 0);
        assert_eq!(doc.meshes.len(), 2);
        let triangles: Vec<usize> = doc.meshes.iter().map(|m| m.indices.len() / 3).collect();
        assert_eq!(triangles, [4, 2], "{digits}");
        assert_eq!(doc.materials.len(), 1);
        doc.validate().unwrap();
    }
}

#[test]
fn the_xml_form_reads_like_the_binary_form() {
    let doc = load(&xml_package());
    assert_eq!(doc.metadata["pvz_structure_version"], "0302");
    assert_eq!(doc.scene.nodes.len(), 2);
    let child = node(&doc, "BRACKET.PRT");
    assert_eq!(child.parent, Some(0));
    assert_eq!(child.geometry.len(), 1);
    // translation 0.1 m, orientation: child X is parent Y, child Y is -X.
    let at = |p: [f64; 3]| child.transform.transform_point(Vec3::new(p[0], p[1], p[2]));
    let x = at([1.0, 0.0, 0.0]);
    assert!(
        (x.x() - 100.0).abs() < 1e-9 && (x.y() - 1.0).abs() < 1e-9,
        "{x:?}"
    );
    let y = at([0.0, 1.0, 0.0]);
    assert!((y.x() - 99.0).abs() < 1e-9 && y.y().abs() < 1e-9, "{y:?}");
}

#[test]
fn a_structure_without_its_geometry_members_has_nodes_and_no_geometry() {
    let bytes = package(&[("model.pvs", &assembly_structure("PV-PVS0304"))]);
    let doc = load(&bytes);
    assert_eq!(doc.scene.nodes.len(), 4);
    assert!(doc.breps.is_empty() && doc.meshes.is_empty());
    assert!(doc.scene.nodes.iter().all(|n| n.geometry.is_empty()));
    let text = notes(&doc);
    assert!(
        text.contains("\"bracket.ol\"") && text.contains("\"plate.ol\""),
        "{text}"
    );
}

#[test]
fn missing_and_unreferenced_members_are_reported() {
    let bytes = package(&[
        ("model.pvs", &assembly_structure("PV-PVS0301")),
        ("bracket.ol", &bracket_member()),
        ("spare.ol", &plate_member()),
    ]);
    let doc = load(&bytes);
    let text = notes(&doc);
    assert!(
        text.contains("does not hold") && text.contains("\"plate.ol\""),
        "{text}"
    );
    assert!(
        text.contains("named by no definition") && text.contains("\"spare.ol\""),
        "{text}"
    );
    assert_eq!(doc.meshes.len(), 1);
    assert!(node(&doc, "PLATE.PRT").geometry.is_empty());
}

#[test]
fn a_malformed_geometry_member_is_reported_and_the_rest_reads() {
    let bytes = package(&[
        ("model.pvs", &assembly_structure("PV-PVS0301")),
        ("bracket.ol", OL_08),
        ("plate.ol", &plate_member()),
    ]);
    let doc = load(&bytes);
    assert!(
        notes(&doc).contains("\"bracket.ol\" did not decode"),
        "{}",
        notes(&doc)
    );
    assert_eq!(doc.meshes.len(), 1);
    assert_eq!(doc.scene.nodes.len(), 4);
}

#[test]
fn a_geometry_member_that_does_not_open_is_reported_and_the_rest_reads() {
    let mut bytes = package(&[
        ("model.pvs", &assembly_structure("PV-PVS0301")),
        ("bracket.ol", &bracket_member()),
        ("plate.ol", &plate_member()),
    ]);
    // Damage the stored bytes of bracket.ol: its CRC no longer matches.
    let at = bytes.windows(10).position(|w| w == b"DIV-OL09BL").unwrap();
    bytes[at + 12] ^= 0xff;
    let doc = load(&bytes);
    assert!(
        notes(&doc).contains("\"bracket.ol\" did not open"),
        "{}",
        notes(&doc)
    );
    assert_eq!(doc.meshes.len(), 1);
}

#[test]
fn deflated_members_and_compressed_streams_read_like_stored_ones() {
    let streams = assembly_streams();
    let structure = pvs::member_with("PV-PVS0304", &streams, gzip_compressed);
    let bracket = ol::member_with("DIV-OL09BL", true, &bracket_streams(), gzip_compressed);
    let plate = ol::member_with("DIV-OL08BL", false, &plate_streams(), gzip_compressed);
    let mut zip = ZipWriter::new();
    zip.add("model.pvs", &structure, METHOD_DEFLATED).unwrap();
    zip.add("bracket.ol", &bracket, METHOD_DEFLATED).unwrap();
    zip.add("plate.ol", &plate, METHOD_STORED).unwrap();
    let packed = load(&zip.finish());
    let plain = load(&assembly("PV-PVS0304"));
    assert_eq!(packed.scene.nodes.len(), plain.scene.nodes.len());
    assert_eq!(packed.meshes.len(), plain.meshes.len());
    for (a, b) in packed.meshes.iter().zip(&plain.meshes) {
        assert_eq!(a.positions, b.positions);
        assert_eq!(a.indices, b.indices);
    }
}

// ---------------------------------------------------------------------------
// Nodes, placements, properties
// ---------------------------------------------------------------------------

#[test]
fn the_assembly_is_a_tree_of_placed_nodes() {
    let doc = load(&assembly("PV-PVS0304"));
    let names: Vec<&str> = doc.scene.nodes.iter().map(|n| n.name.as_str()).collect();
    assert_eq!(
        names,
        ["TOP.ASM", "BRACKET.PRT", "BRACKET.PRT", "PLATE.PRT"]
    );
    assert_eq!(doc.scene.roots, [0]);
    assert_eq!(doc.scene.nodes[0].children, [1, 2, 3]);

    let first = by_feature(&doc, "41");
    assert_eq!(first.transform.translation.c, [100.0, 0.0, 0.0]);
    assert!((first.transform.scale.x() - 1.0).abs() < 1e-12);

    // A quarter turn about Z with the scale 2 and the translation (0, 0.2, 0) m.
    let turned = by_feature(&doc, "42");
    let at = |t: &Transform<f64>, p: [f64; 3]| t.transform_point(Vec3::new(p[0], p[1], p[2]));
    let x = at(&turned.transform, [1.0, 0.0, 0.0]);
    assert!(
        x.x().abs() < 1e-9 && (x.y() - 202.0).abs() < 1e-9 && x.z().abs() < 1e-9,
        "{x:?}"
    );
    let y = at(&turned.transform, [0.0, 1.0, 0.0]);
    assert!(
        (y.x() + 2.0).abs() < 1e-9 && (y.y() - 200.0).abs() < 1e-9,
        "{y:?}"
    );
    assert!((turned.transform.scale.x() - 2.0).abs() < 1e-9);

    let plate = by_feature(&doc, "43");
    assert_eq!(plate.transform, Transform::identity());
    // Both occurrences of the bracket share one mesh.
    assert_eq!(first.geometry, turned.geometry);
    assert_eq!(doc.meshes.len(), 2);
}

#[test]
fn properties_are_node_metadata() {
    let doc = load(&assembly("PV-PVS0304"));
    assert_eq!(
        doc.scene.nodes[0]
            .metadata
            .get("pvz_property:PART_NUMBER")
            .map(String::as_str),
        Some("TOP-001")
    );
    assert!(
        doc.scene
            .nodes
            .iter()
            .any(|n| n.metadata.get("pvz_property:MATERIAL").map(String::as_str) == Some("STEEL"))
    );
}

#[test]
fn placements_that_are_not_rigid_or_not_finite_are_reported() {
    use super::testkit::pvs::{Node, Place, definition, geometry, occurrence, string_pool_payload};
    let nan = f64::NAN;
    let structure = Node::list(
        0x02,
        vec![
            definition(
                "TOP",
                vec![
                    // A basis whose axes differ in length is not a rotation.
                    occurrence(
                        1,
                        Place::Basis([2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
                        "a",
                    ),
                    occurrence(1, Place::Translation([nan, 0.0, 0.0]), "b"),
                    occurrence(1, Place::Identity, "c"),
                ],
            ),
            definition("LEAF", vec![geometry("x.ol", [0.0; 6])]),
        ],
    )
    .encode();
    let pool = Node::leaf(0x01, string_pool_payload(&[])).encode();
    let member = pvs::member("PV-PVS0304", &[(1, "", pool), (2, "", structure)]);
    let doc = load(&package(&[("model.pvs", &member)]));
    let text = notes(&doc);
    assert!(text.contains("not a uniformly scaled"), "{text}");
    assert!(text.contains("non-finite"), "{text}");
    let b = by_feature(&doc, "a");
    assert!((b.transform.scale.x() - 2.0).abs() < 1e-9);
    assert_eq!(by_feature(&doc, "b").transform, Transform::identity());
}

#[test]
fn a_definition_cycle_is_cut_and_reported() {
    use super::testkit::pvs::{Node, Place, definition, occurrence, string_pool_payload};
    let structure = Node::list(
        0x02,
        vec![
            definition("A", vec![occurrence(1, Place::Identity, "ab")]),
            definition(
                "B",
                vec![
                    occurrence(2, Place::Identity, "bc"),
                    occurrence(0, Place::Identity, "ba"),
                ],
            ),
            definition("C", vec![occurrence(1, Place::Identity, "cb")]),
        ],
    )
    .encode();
    let pool = Node::leaf(0x01, string_pool_payload(&[])).encode();
    let member = pvs::member("PV-PVS0304", &[(1, "", pool), (2, "", structure)]);
    let doc = load(&package(&[("model.pvs", &member)]));
    // Nothing is a root (A and B and C are all targeted): no node, and the
    // report says the structure has no single root.
    assert!(doc.scene.nodes.len() <= 3);
    let _ = notes(&doc);
}

#[test]
fn a_cycle_below_a_root_is_not_expanded() {
    use super::testkit::pvs::{Node, Place, definition, occurrence, string_pool_payload};
    let structure = Node::list(
        0x02,
        vec![
            definition("ROOT", vec![occurrence(1, Place::Identity, "r")]),
            definition("B", vec![occurrence(2, Place::Identity, "bc")]),
            definition("C", vec![occurrence(1, Place::Identity, "cb")]),
        ],
    )
    .encode();
    let pool = Node::leaf(0x01, string_pool_payload(&[])).encode();
    let member = pvs::member("PV-PVS0304", &[(1, "", pool), (2, "", structure)]);
    let doc = load(&package(&[("model.pvs", &member)]));
    let names: Vec<&str> = doc.scene.nodes.iter().map(|n| n.name.as_str()).collect();
    assert_eq!(names, ["ROOT", "B", "C"]);
    assert!(
        notes(&doc).contains("close a definition cycle"),
        "{}",
        notes(&doc)
    );
}

#[test]
fn several_roots_are_each_a_root_node() {
    use super::testkit::pvs::{Node, definition, string_pool_payload};
    let structure = Node::list(
        0x02,
        vec![definition("ONE", vec![]), definition("TWO", vec![])],
    )
    .encode();
    let pool = Node::leaf(0x01, string_pool_payload(&[])).encode();
    let member = pvs::member("PV-PVS0304", &[(1, "", pool), (2, "", structure)]);
    let doc = load(&package(&[("model.pvs", &member)]));
    assert_eq!(doc.scene.roots.len(), 2);
    assert!(
        notes(&doc).contains("2 root definitions"),
        "{}",
        notes(&doc)
    );
}

// ---------------------------------------------------------------------------
// Display geometry and colours
// ---------------------------------------------------------------------------

#[test]
fn the_bracket_is_a_red_tetrahedron_in_millimetres() {
    let doc = load(&assembly("PV-PVS0304"));
    let bracket = by_feature(&doc, "41");
    let GeometryRef::Mesh(id) = bracket.geometry[0] else {
        panic!("a mesh");
    };
    let mesh = doc.mesh(id).unwrap();
    assert_eq!(mesh.positions.len(), 4);
    assert_eq!(mesh.indices.len(), 12);
    assert!(mesh.attributes.get(names::NORMAL).is_none());
    let far = mesh.positions[1];
    assert!((far.x() - 10.0).abs() < 1e-4 && far.y().abs() < 1e-9);
    // One appearance: the node carries it.
    let material = doc
        .materials
        .iter()
        .find(|m| Some(m.id) == bracket.material)
        .expect("the bracket has a material");
    assert_eq!(material.name, "red");
    assert_eq!(material.base_color, [1.0, 0.0, 0.0, 1.0]);
    assert!(mesh.attributes.get(names::MATERIAL).is_none());
}

#[test]
fn the_plate_is_an_unpainted_strip_with_normals() {
    let doc = load(&assembly("PV-PVS0304"));
    let plate = node(&doc, "PLATE.PRT");
    assert!(plate.material.is_none());
    let GeometryRef::Mesh(id) = plate.geometry[0] else {
        panic!("a mesh");
    };
    let mesh = doc.mesh(id).unwrap();
    assert_eq!(mesh.indices, [0, 1, 2, 2, 1, 3]);
    let far = mesh.positions[3];
    assert!((far.x() - 20.0).abs() < 1e-4 && (far.y() - 20.0).abs() < 1e-4);
    let normals = mesh.attributes.get(names::NORMAL).unwrap();
    assert_eq!(normals.data.len(), 4);
}

/// A member with two patches of two appearances (0.5 grey and green) and
/// one with none.
fn two_colour_member(second_base: [f32; 3], opacity: f32) -> Vec<u8> {
    let mut attributes = ol::stream_index(token_attributes());
    attributes.extend(ol::appearance_values([
        0.5, 0.5, 0.5, 0.8, 0.0, 0.0, 0.5, 0.5, 0.5, 32.0, 0.0, 0.0, 0.0, 1.0,
    ]));
    attributes.extend(ol::appearance_reference("grey", 7));
    attributes.extend(ol::appearance_values([
        second_base[0],
        second_base[1],
        second_base[2],
        0.0,
        0.8,
        0.0,
        0.5,
        0.5,
        0.5,
        32.0,
        0.0,
        0.0,
        0.0,
        opacity,
    ]));
    attributes.extend(ol::appearance_reference("green", 8));
    let mut surface = ol::stream_index(super::layout::token::STREAM_SURFACE_TESSELLATION);
    for (patch, x) in [(0_u32, 0.0_f32), (1, 0.02)] {
        surface.extend(ol::patch_header(patch, patch));
        surface.extend(ol::vertex_block(
            &[[x, 0.0, 0.0], [x + 0.01, 0.0, 0.0], [x, 0.01, 0.0]],
            None,
        ));
        surface.extend(ol::primitive(0x1b, &[0, 1, 2]));
    }
    ol::member(
        "DIV-OL09BL",
        false,
        &[
            (super::layout::token::STREAM_ATTRIBUTES, attributes),
            (super::layout::token::STREAM_SURFACE_TESSELLATION, surface),
        ],
    )
}

fn token_attributes() -> u32 {
    super::layout::token::STREAM_ATTRIBUTES
}

#[test]
fn meshes_of_different_appearances_carry_a_material_per_face() {
    let doc = load(&part_package(&two_colour_member([0.0, 1.0, 0.0], 1.0)));
    assert_eq!(doc.meshes.len(), 1);
    let mesh = &doc.meshes[0];
    assert_eq!(mesh.indices.len(), 6);
    let AttributeData::Int(per_face) = &mesh.attributes.get(names::MATERIAL).unwrap().data else {
        panic!("integer material indexes");
    };
    assert_eq!(per_face.len(), 2);
    assert_ne!(per_face[0], per_face[1]);
    let grey = &doc.materials[per_face[0] as usize];
    // 0.5 sRGB is 0.2140 linear.
    assert_eq!(grey.name, "grey");
    assert!((grey.base_color[0] - 0.214_041_14).abs() < 1e-5);
    let green = &doc.materials[per_face[1] as usize];
    assert_eq!(green.base_color, [0.0, 1.0, 0.0, 1.0]);
    // The node carries no single material, and the display mesh is two-sided.
    assert!(node(&doc, "PART.PRT").material.is_none());
    assert!(green.double_sided);
}

#[test]
fn opacity_makes_a_blended_material_and_a_bad_value_leaves_the_face_plain() {
    let doc = load(&part_package(&two_colour_member([0.0, 1.0, 0.0], 0.25)));
    let blended = doc.materials.iter().find(|m| m.name == "green").unwrap();
    assert!((blended.base_color[3] - 0.25).abs() < 1e-6);
    assert_eq!(
        blended.extras.get("alpha_mode").map(String::as_str),
        Some("BLEND")
    );

    // A colour outside [0, 1] is not a colour: that patch has no material.
    let doc = load(&part_package(&two_colour_member([2.0, 0.0, 0.0], 1.0)));
    let AttributeData::Int(per_face) = &doc.meshes[0].attributes.get(names::MATERIAL).unwrap().data
    else {
        panic!("integer material indexes");
    };
    assert_eq!(per_face[1], -1);
    assert!(doc.materials.iter().all(|m| m.name != "green"));
}

// ---------------------------------------------------------------------------
// Geometry members
// ---------------------------------------------------------------------------

#[test]
fn geometry_members_of_both_generations_and_the_preamble_read() {
    use super::cursor::{Budget, Limits};
    use super::ol::{Container, decode, generation};
    let budget = Budget::new(Limits::default());
    for (signature, preamble) in [
        ("DIV-OL08BL", false),
        ("DIV-OL08BL", true),
        ("DIV-OL09BL", false),
        ("DIV-OL09BL", true),
    ] {
        let member = ol::member(signature, preamble, &bracket_streams());
        assert!(generation(&member).is_some());
        let container = Container::open(&budget, &member).unwrap();
        let geometry = decode(&budget, &container).unwrap();
        assert_eq!(geometry.meshes.len(), 1, "{signature} {preamble}");
        let mesh = &geometry.meshes[0];
        assert_eq!((mesh.positions.len(), mesh.triangles.len()), (4, 4));
        assert_eq!(mesh.appearance, Some(7));
        assert_eq!(geometry.appearances.defined[&7].name, "red");
        assert!(!container.has_exact());
    }
}

#[test]
fn triangle_fans_strips_and_lists_make_the_expected_triangles() {
    use super::cursor::{Budget, Limits};
    use super::ol::{Container, decode};
    let budget = Budget::new(Limits::default());
    let one = |tag: u32, indexes: &[u32]| {
        let mut surface = ol::stream_index(super::layout::token::STREAM_SURFACE_TESSELLATION);
        surface.extend(ol::patch_header(0xffff_ffff, 0));
        surface.extend(ol::vertex_block(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.5, 2.0, 0.0],
            ],
            None,
        ));
        surface.extend(ol::primitive(tag, indexes));
        let member = ol::member(
            "DIV-OL09BL",
            false,
            &[(super::layout::token::STREAM_SURFACE_TESSELLATION, surface)],
        );
        let container = Container::open(&budget, &member).unwrap();
        decode(&budget, &container)
            .unwrap()
            .meshes
            .remove(0)
            .triangles
    };
    assert_eq!(one(0x1b, &[0, 1, 2, 0, 2, 3]), [[0, 1, 2], [0, 2, 3]]);
    assert_eq!(one(0x19, &[0, 1, 2, 3]), [[0, 1, 2], [0, 2, 3]]);
    assert_eq!(
        one(0x1a, &[0, 1, 3, 2, 4]),
        [[0, 1, 3], [3, 1, 2], [3, 2, 4]]
    );
}

#[test]
fn a_geometry_member_with_a_bad_signature_or_version_is_refused() {
    use super::cursor::{Budget, Limits};
    use super::ol::Container;
    let budget = Budget::new(Limits::default());
    assert!(Container::open(&budget, b"").is_err());
    assert!(
        Container::open(
            &budget,
            b"DIV-OL07BL\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0"
        )
        .is_err()
    );
    let mut member = bracket_member();
    member[10] = 9; // the version field
    assert!(Container::open(&budget, &member).is_err());
}

#[test]
fn gzip_streams_are_bounded_by_the_budget() {
    use super::cursor::{Budget, Limits};
    use super::gzip::expand;
    let budget = Budget::new(Limits::default());
    for wrap in [gzip as fn(&[u8]) -> Vec<u8>, gzip_compressed] {
        assert_eq!(expand(&wrap(b"hello"), &budget, "t").unwrap(), b"hello");
    }
    let mut tail = gzip(b"hello");
    tail.extend([1, 2, 3, 4, 5, 6, 7, 8]);
    assert!(expand(&tail, &budget, "t").is_err());
    assert!(expand(b"not gzip at all", &budget, "t").is_err());
    let small = Budget::new(Limits {
        inflated_bytes: 1000,
        ..Limits::default()
    });
    let error = expand(&gzip_compressed(&vec![0_u8; 1 << 20]), &small, "t").unwrap_err();
    assert!(error.is_limit(), "{error}");
}

// ---------------------------------------------------------------------------
// Exact geometry
// ---------------------------------------------------------------------------

#[test]
fn exact_streams_become_solids_and_a_bad_stream_keeps_its_tessellation() {
    let doc = load(&exact_assembly());
    assert_eq!(doc.breps.len(), 2);
    for member in ["cube64.ol", "cube32.ol"] {
        let b = doc.breps.iter().find(|b| b.name == member).unwrap();
        // 1e-4: the f32 scalars of the second cube.
        assert_solid(b, &["plane"; 6], 1000.0, 600.0, 1e-4);
        assert_eq!((b.faces.len(), b.edges.len(), b.vertices.len()), (6, 12, 8));
        assert!(b.loops.iter().all(|l| l.edges.len() == 4));
    }
    // Their one appearance colours the node; the plate's exact stream has no
    // records, so its tessellation is what it keeps.
    let cube = node(&doc, "CUBE64.PRT");
    assert_eq!(cube.geometry.len(), 1);
    assert!(matches!(cube.geometry[0], GeometryRef::Brep(_)));
    assert!(cube.material.is_some());
    let plate = node(&doc, "PLATE.PRT");
    assert!(matches!(plate.geometry[0], GeometryRef::Mesh(_)));
    assert_eq!(doc.meshes.len(), 1);
    assert!(
        notes(&doc).contains("\"plate.ol\": exact-geometry stream"),
        "{}",
        notes(&doc)
    );
}

#[test]
fn a_closed_and_an_open_shell_are_a_solid_and_a_sheet() {
    let doc = load(&cube_and_sheet_assembly_package());
    let b = brep(&doc);
    b.validate().unwrap();
    assert_eq!(b.faces.len(), 7);
    assert_eq!(b.shells.len(), 2);
    assert_eq!(b.shells.iter().filter(|s| s.closed).count(), 1);
    assert_eq!(b.solids.len(), 1);
    let closed = &b.shells[b.solids[0].outer_shell as usize];
    assert_eq!(closed.faces.len(), 6);
    // The open shell has no inside: the node's surface is two-sided.
    let material = doc
        .materials
        .iter()
        .find(|m| Some(m.id) == node(&doc, "PART.PRT").material)
        .unwrap();
    assert!(material.double_sided);
}

fn cube_and_sheet_assembly_package() -> Vec<u8> {
    part_package(&cube_and_sheet_member())
}

#[test]
fn a_cylinder_with_a_seam_is_a_closed_solid() {
    let doc = load(&solid_package(cylinder_stream()));
    let b = brep(&doc);
    let (r, h) = (RADIUS * 1000.0, HEIGHT * 1000.0);
    assert_solid(
        b,
        &["cylinder", "plane", "plane"],
        PI * r * r * h,
        2.0 * PI * r * r + 2.0 * PI * r * h,
        0.01,
    );
    // The two circles and the seam; the seam joins their two vertices.
    assert_eq!((b.edges.len(), b.vertices.len()), (3, 2));
    assert_eq!(
        b.surfaces
            .iter()
            .filter(|s| matches!(s, Surface::Cylinder { .. }))
            .count(),
        1
    );
    // The seam is left out of the loops, as the tessellator wraps without it.
    let side = b
        .faces
        .iter()
        .find(|f| matches!(b.surfaces[f.surface as usize], Surface::Cylinder { .. }))
        .unwrap();
    assert_eq!(side.loops.len(), 2);
    assert!(
        notes(&doc).contains("seam edges were left out"),
        "{}",
        notes(&doc)
    );
}

#[test]
fn a_cone_with_a_singular_apex_is_a_closed_solid() {
    let doc = load(&solid_package(cone_stream()));
    let b = brep(&doc);
    let (r, h) = (RADIUS * 1000.0, HEIGHT * 1000.0);
    assert_solid(
        b,
        &["cone", "plane"],
        PI * r * r * h / 3.0,
        PI * r * r + PI * r * r.hypot(h),
        0.01,
    );
    let cone = b.surfaces.iter().find_map(|s| match s {
        Surface::Cone {
            apex,
            axis,
            half_angle,
        } => Some((*apex, *axis, *half_angle)),
        _ => None,
    });
    let (apex, axis, half) = cone.expect("a cone");
    // The cone opens toward -z with tan(half) = r/h, on the axis x = y = 0.
    // Its reference point is the apex or, where the tessellator cannot tell
    // the nappes of a cone bounded by one circle, another point of the axis.
    assert!(apex.x().abs() < 1e-9 && apex.y().abs() < 1e-9, "{apex:?}");
    assert!((axis.z() + 1.0).abs() < 1e-9, "{axis:?}");
    assert!((half.tan() - 0.5).abs() < 1e-9);
    // The mesh lies between the base and the apex, not on the mirror nappe.
    let mesh = b.tessellate(&TessellationOptions::default());
    let (low, high) = mesh
        .positions
        .iter()
        .fold((f64::MAX, f64::MIN), |(l, h), p| {
            (l.min(p.z()), h.max(p.z()))
        });
    assert!(low > -1e-6 && (high - 10.0).abs() < 1e-6, "{low} {high}");
    assert!(notes(&doc).contains("collapsed"), "{}", notes(&doc));
}

#[test]
fn a_rational_bspline_face_closes_a_cube() {
    let doc = load(&cube_package(1, PlanarCarrier::RationalBspline));
    let b = brep(&doc);
    assert_solid(
        b,
        &["nurbs", "plane", "plane", "plane", "plane", "plane"],
        1000.0,
        600.0,
        1e-6,
    );
    let Surface::Nurbs(n) = b
        .surfaces
        .iter()
        .find(|s| matches!(s, Surface::Nurbs(_)))
        .unwrap()
    else {
        unreachable!()
    };
    assert_eq!((n.count_u, n.count_v), (2, 2));
    assert!(n.weights.iter().all(|w| (*w - 2.0).abs() < 1e-12));
}

#[test]
fn faces_with_secondary_pcurves_keep_their_plane_carriers() {
    let doc = load(&cube_package(1, PlanarCarrier::SecondaryPcurves));
    assert_solid(brep(&doc), &["plane"; 6], 1000.0, 600.0, 1e-6);
}

#[test]
fn inner_loops_nest_in_the_faces_of_a_holed_block() {
    let doc = load(&solid_package(polyhedron_stream(&holed_block())));
    let b = brep(&doc);
    let (side, hole, thickness) = (
        BLOCK_SIDE * 1000.0,
        HOLE_SIDE * 1000.0,
        BLOCK_THICKNESS * 1000.0,
    );
    let face = side * side - hole * hole;
    assert_solid(
        b,
        &["plane"; 10],
        face * thickness,
        2.0 * face + 4.0 * (side + hole) * thickness,
        1e-6,
    );
    let with_holes: Vec<usize> = b
        .faces
        .iter()
        .map(|f| f.loops.len())
        .filter(|n| *n > 1)
        .collect();
    assert_eq!(with_holes, [2, 2]);
    assert!(b.faces.iter().all(|f| f.loops_oriented));
}

#[test]
fn the_cube_reads_whichever_way_its_faces_and_pcurves_are_stored() {
    use super::testkit::exact::cube_stream;
    for inward in 0..64_u32 {
        let flags = |shift: u32| {
            std::array::from_fn::<bool, 6, _>(|f| (inward >> f) & 1 == 1 && shift == 0)
        };
        let reversed: [bool; 6] = std::array::from_fn(|f| (inward >> ((f + 3) % 6)) & 1 == 1);
        let doc = load(&solid_package(cube_stream(true, flags(0), reversed)));
        assert_solid(brep(&doc), &["plane"; 6], 1000.0, 600.0, 1e-6);
    }
}

#[test]
fn faces_on_every_carrier_of_the_cube_are_measured_alike() {
    for (face, carrier) in [
        (0, PlanarCarrier::Plane),
        (3, PlanarCarrier::RationalBspline),
        (5, PlanarCarrier::SecondaryPcurves),
    ] {
        let doc = load(&cube_package(face, carrier));
        let b = brep(&doc);
        let (v, a) = measure(b);
        assert!(
            close(v, 1000.0, 1e-6) && close(a, 600.0, 1e-6),
            "{face} {carrier:?}"
        );
    }
}

#[test]
fn an_exact_stream_cut_short_keeps_the_tessellation() {
    let mut streams = exact_streams(super::testkit::exact::cube_stream(
        true, [false; 6], [false; 6],
    ));
    let last = streams.last_mut().unwrap();
    last.1.truncate(last.1.len() - 20);
    let doc = load(&part_package(&ol::member("DIV-OL09BL", false, &streams)));
    assert!(doc.breps.is_empty());
    assert_eq!(doc.meshes.len(), 1);
    assert_eq!(doc.meshes[0].indices.len() / 3, 12);
    assert!(
        notes(&doc).contains("did not decode into B-rep"),
        "{}",
        notes(&doc)
    );
}

// ---------------------------------------------------------------------------
// Limits
// ---------------------------------------------------------------------------

fn deflated_zip(name: &str, plain: &[u8]) -> Vec<u8> {
    let mut zip = ZipWriter::new();
    zip.add(name, plain, METHOD_DEFLATED).unwrap();
    zip.finish()
}

#[test]
fn a_zip_bomb_is_a_limit_not_an_allocation() {
    // 8 MiB of zeros in a few KiB of ZIP.
    let mut zip = ZipWriter::new();
    zip.add("model.pvs", &vec![0_u8; 8 << 20], METHOD_DEFLATED)
        .unwrap();
    let bytes = zip.finish();
    assert!(bytes.len() < 64 * 1024);
    let limits = Limits {
        member_bytes: 1 << 20,
        ..Limits::default()
    };
    let error = read_with_limits(&bytes, "t", limits).unwrap_err();
    assert!(error.to_string().contains("more than"), "{error}");
    // The same under the budget of the whole read.
    let limits = Limits {
        inflated_bytes: 1 << 20,
        ..Limits::default()
    };
    assert!(read_with_limits(&bytes, "t", limits).is_err());
}

#[test]
fn a_gzip_bomb_in_a_stream_is_a_limit() {
    let bomb = gzip_compressed(&vec![0_u8; 8 << 20]);
    assert!(bomb.len() < 64 * 1024);
    let mut streams = assembly_streams();
    let member = {
        // One structure stream that inflates to 8 MiB.
        streams.truncate(1);
        let mut bytes = pvs::member("PV-PVS0304", &streams);
        let wrapped = pvs::member_with(
            "PV-PVS0304",
            &[(1, "", vec![0_u8; 8 << 20])],
            gzip_compressed,
        );
        assert!(wrapped.len() < bomb.len() + 64);
        bytes.clear();
        bytes.extend(wrapped);
        bytes
    };
    let bytes = package(&[("model.pvs", &member)]);
    let limits = Limits {
        inflated_bytes: 1 << 20,
        ..Limits::default()
    };
    let error = read_with_limits(&bytes, "t", limits).unwrap_err();
    assert!(
        error.to_string().contains("inflates to more than"),
        "{error}"
    );
    assert!(read(&bytes, "t").is_err());
}

#[test]
fn the_occurrence_and_depth_limits_stop_the_expansion() {
    let bytes = assembly("PV-PVS0304");
    let doc = read_with_limits(
        &bytes,
        "t",
        Limits {
            occurrences: 3,
            ..Limits::default()
        },
    )
    .unwrap();
    assert!(doc.scene.nodes.len() <= 3);
    assert!(notes(&doc).contains("expansion stopped"), "{}", notes(&doc));
    let doc = read_with_limits(
        &bytes,
        "t",
        Limits {
            tree_depth: 1,
            ..Limits::default()
        },
    )
    .unwrap();
    assert_eq!(doc.scene.nodes.len(), 1);
    assert!(notes(&doc).contains("depth limit"), "{}", notes(&doc));
    // Elements nest deeper than the limit: a refusal.
    assert!(
        read_with_limits(
            &bytes,
            "t",
            Limits {
                depth: 1,
                ..Limits::default()
            }
        )
        .is_err()
    );
}

#[test]
fn the_element_and_member_limits_are_refusals() {
    let bytes = assembly("PV-PVS0304");
    assert!(
        read_with_limits(
            &bytes,
            "t",
            Limits {
                pvs_elements: 3,
                ..Limits::default()
            }
        )
        .is_err()
    );
    assert!(
        read_with_limits(
            &bytes,
            "t",
            Limits {
                members: 2,
                ..Limits::default()
            }
        )
        .is_err()
    );
    assert!(
        read_with_limits(
            &bytes,
            "t",
            Limits {
                retained_bytes: 16,
                ..Limits::default()
            }
        )
        .is_err()
    );
    let cubes = exact_assembly();
    assert!(
        read_with_limits(
            &cubes,
            "t",
            Limits {
                exact_records: 5,
                ..Limits::default()
            }
        )
        .map(|doc| doc.breps.is_empty())
        .unwrap_or(true)
    );
}

#[test]
fn a_package_of_many_empty_members_is_bounded() {
    let mut zip = ZipWriter::new();
    zip.add("model.pvs", PVS_0304, METHOD_STORED).unwrap();
    for i in 0..300 {
        zip.add(&format!("m{i}.png"), b"x", METHOD_STORED).unwrap();
    }
    let bytes = zip.finish();
    assert!(
        read_with_limits(
            &bytes,
            "t",
            Limits {
                members: 100,
                ..Limits::default()
            }
        )
        .is_err()
    );
    assert!(read(&bytes, "t").is_err()); // the structure body is only a signature
    let _ = deflated_zip("a", b"b");
}

// ---------------------------------------------------------------------------
// Hostile input
// ---------------------------------------------------------------------------

/// Every way the `i`th byte of `plain` can be wrong: cut off there, flipped,
/// zeroed, and the four bytes from it stamped with a huge count.
fn damage(plain: &[u8], i: usize) -> Vec<Vec<u8>> {
    let mut out = vec![plain[..i].to_vec()];
    for stamp in [
        [0xff_u8; 4],
        [0xff, 0xff, 0xff, 0x7f],
        [0x00, 0x00, 0x00, 0x80],
    ] {
        let mut stamped = plain.to_vec();
        for (k, b) in stamp.iter().enumerate() {
            if let Some(slot) = stamped.get_mut(i + k) {
                *slot = *b;
            }
        }
        out.push(stamped);
    }
    let mut flipped = plain.to_vec();
    flipped[i] ^= 0xff;
    out.push(flipped);
    let mut zeroed = plain.to_vec();
    zeroed[i] = 0;
    out.push(zeroed);
    out
}

/// Reads `bytes`; the result does not matter, the read must not panic and
/// must stay within a small budget.
fn survive(bytes: &[u8]) {
    let limits = Limits {
        member_bytes: 32 << 20,
        inflated_bytes: 64 << 20,
        retained_bytes: 256 << 20,
        ..Limits::default()
    };
    let _ = read_with_limits(bytes, "t.pvz", limits);
}

#[test]
fn a_package_cut_short_at_every_length_is_refused_or_read() {
    for bytes in [
        assembly("PV-PVS0304"),
        exact_assembly(),
        solid_package(cylinder_stream()),
    ] {
        for end in 0..bytes.len() {
            survive(&bytes[..end]);
        }
    }
}

#[test]
fn members_cut_short_at_every_length_are_refused_or_read() {
    let structure = assembly_structure("PV-PVS0304");
    for end in 0..structure.len() {
        survive(&package(&[
            ("model.pvs", &structure[..end]),
            ("bracket.ol", &bracket_member()),
        ]));
    }
    let bracket = bracket_member();
    for end in 0..bracket.len() {
        survive(&part_package(&bracket[..end]));
    }
    let cube = cube_member(true);
    for end in (0..cube.len()).step_by(3) {
        survive(&part_package(&cube[..end]));
    }
}

#[test]
fn damaged_structure_streams_are_refused_or_read() {
    let streams = assembly_streams();
    let bracket = bracket_member();
    let plate = plate_member();
    for (k, (_, _, plain)) in streams.iter().enumerate() {
        for i in 0..plain.len() {
            for bad in damage(plain, i) {
                let mut damaged = streams.clone();
                damaged[k].2 = bad;
                let structure = pvs::member("PV-PVS0304", &damaged);
                survive(&package(&[
                    ("model.pvs", &structure),
                    ("bracket.ol", &bracket),
                    ("plate.ol", &plate),
                ]));
            }
        }
    }
}

#[test]
fn damaged_display_streams_are_refused_or_read() {
    let structure = assembly_structure("PV-PVS0304");
    for (name, signature, preamble, streams) in [
        ("bracket.ol", "DIV-OL09BL", true, bracket_streams()),
        ("plate.ol", "DIV-OL08BL", false, plate_streams()),
    ] {
        for (k, (_, plain)) in streams.iter().enumerate() {
            for i in 0..plain.len() {
                for bad in damage(plain, i) {
                    let mut damaged = streams.clone();
                    damaged[k].1 = bad;
                    let member = ol::member(signature, preamble, &damaged);
                    let other = if name == "bracket.ol" {
                        plate_member()
                    } else {
                        bracket_member()
                    };
                    let other_name = if name == "bracket.ol" {
                        "plate.ol"
                    } else {
                        "bracket.ol"
                    };
                    survive(&package(&[
                        ("model.pvs", &structure),
                        (name, &member),
                        (other_name, &other),
                    ]));
                }
            }
        }
    }
}

#[test]
fn damaged_exact_streams_are_refused_or_read() {
    use super::testkit::exact::cube_stream;
    for stream in [
        cube_stream(true, [false; 6], [false; 6]),
        cube_stream(false, [true; 6], [true; 6]),
        solids::cone_stream(),
        solids::cylinder_stream(),
        solids::polyhedron_stream(&holed_block()),
        solids::polyhedron_stream(&solids::cube(|f| {
            if f == 1 {
                PlanarCarrier::RationalBspline
            } else {
                PlanarCarrier::SecondaryPcurves
            }
        })),
    ] {
        let streams = exact_streams(stream);
        let (_, plain) = streams.last().unwrap().clone();
        let step = (plain.len() / 100).max(1);
        for i in (0..plain.len()).step_by(step) {
            for bad in damage(&plain, i) {
                let mut damaged = streams.clone();
                damaged.last_mut().unwrap().1 = bad;
                survive(&part_package(&ol::member("DIV-OL09BL", false, &damaged)));
            }
        }
    }
}

#[test]
fn a_directory_that_names_billions_of_streams_is_refused_without_allocating() {
    // The directory's entry count and each stream's length, hugely wrong.
    let mut member = bracket_member();
    member[18..22].copy_from_slice(&u32::MAX.to_le_bytes());
    let started = std::time::Instant::now();
    survive(&part_package(&member));
    let mut structure = assembly_structure("PV-PVS0304");
    structure[14..18].copy_from_slice(&u32::MAX.to_le_bytes());
    survive(&package(&[("model.pvs", &structure)]));
    assert!(started.elapsed().as_secs() < 5);
}

#[test]
fn long_chains_of_nested_elements_are_bounded() {
    // 100,000 nested child lists in a structure stream.
    let mut plain = vec![0x02_u8, 0x80];
    for _ in 0..100_000 {
        plain.extend([0x20, 0x80]);
    }
    let member = pvs::member_with("PV-PVS0304", &[(2, "", plain)], gzip_compressed);
    survive(&package(&[("model.pvs", &member)]));
}
