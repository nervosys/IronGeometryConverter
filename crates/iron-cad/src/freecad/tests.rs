//! Tests of the FreeCAD reader: archives built by hand from the cube shape
//! file of the shape reader's tests.

use super::*;
use crate::brep::tests::{Cube, cube, plain};
use iron_codec::zip::{METHOD_STORED, ZipWriter};
use iron_geom::TessellationOptions;
use std::fmt::Write as _;

// ---- building archives ----------------------------------------------------------------------

fn archive(entries: &[(&str, &[u8])]) -> Vec<u8> {
    let mut z = ZipWriter::new();
    for (name, data) in entries {
        z.add(name, data, METHOD_STORED).unwrap();
    }
    z.finish()
}

/// `<Property>` for a placement written as a quaternion.
fn pl(name: &str, p: [f64; 3], q: [f64; 4]) -> String {
    format!(
        r#"<Property name="{name}" type="App::PropertyPlacement"><PropertyPlacement Px="{}" Py="{}" Pz="{}" Q0="{}" Q1="{}" Q2="{}" Q3="{}"/></Property>"#,
        p[0], p[1], p[2], q[0], q[1], q[2], q[3]
    )
}

fn shape_prop(file: &str) -> String {
    format!(
        r#"<Property name="Shape" type="Part::PropertyPartShape"><Part file="{file}"/></Property>"#
    )
}

fn group(members: &[&str]) -> String {
    let mut s = format!(
        r#"<Property name="Group" type="App::PropertyLinkList"><LinkList count="{}">"#,
        members.len()
    );
    for m in members {
        write!(s, r#"<Link value="{m}"/>"#).unwrap();
    }
    s.push_str("</LinkList></Property>");
    s
}

fn xlink(target: &str) -> String {
    format!(
        r#"<Property name="LinkedObject" type="App::PropertyXLink"><XLink file="" name="{target}"/></Property>"#
    )
}

fn boolean(name: &str, v: bool) -> String {
    format!(r#"<Property name="{name}" type="App::PropertyBool"><Bool value="{v}"/></Property>"#)
}

fn label(text: &str) -> String {
    format!(
        r#"<Property name="Label" type="App::PropertyString"><String value="{text}"/></Property>"#
    )
}

fn document_xml(objects: &[(&str, &str, Vec<String>)]) -> String {
    let mut decl = String::new();
    let mut data = String::new();
    for (name, kind, props) in objects {
        write!(decl, r#"<Object type="{kind}" name="{name}"/>"#).unwrap();
        write!(
            data,
            r#"<Object name="{name}"><Properties Count="{}">{}</Properties></Object>"#,
            props.len(),
            props.concat()
        )
        .unwrap();
    }
    format!(
        r#"<?xml version='1.0' encoding='utf-8'?><Document SchemaVersion="4" ProgramVersion="1.0.0" FileVersion="1"><Objects Count="{0}">{decl}</Objects><ObjectData Count="{0}">{data}</ObjectData></Document>"#,
        objects.len()
    )
}

fn gui_xml(providers: &[(&str, Vec<String>)]) -> String {
    let mut s = format!(
        r#"<Document SchemaVersion="1"><ViewProviderData Count="{}">"#,
        providers.len()
    );
    for (name, props) in providers {
        write!(
            s,
            r#"<ViewProvider name="{name}"><Properties Count="{}">{}</Properties></ViewProvider>"#,
            props.len(),
            props.concat()
        )
        .unwrap();
    }
    s.push_str("</ViewProviderData></Document>");
    s
}

fn visibility(v: bool) -> String {
    format!(
        r#"<Property name="Visibility" type="App::PropertyBool"><Bool value="{v}"/></Property>"#
    )
}

fn shape_colour(packed: u32) -> String {
    format!(
        r#"<Property name="ShapeColor" type="App::PropertyColor"><PropertyColor value="{packed}"/></Property>"#
    )
}

fn diffuse(file: &str) -> String {
    format!(
        r#"<Property name="DiffuseColor" type="App::PropertyColorList"><ColorList file="{file}"/></Property>"#
    )
}

fn colour_list(colours: &[u32]) -> Vec<u8> {
    let mut b = (colours.len() as u32).to_le_bytes().to_vec();
    for c in colours {
        b.extend_from_slice(&c.to_le_bytes());
    }
    b
}

fn cube_text() -> Vec<u8> {
    cube(plain(false))
}

fn cube_text_shifted(x: f64) -> Vec<u8> {
    cube(Cube {
        shift: Some(x),
        ..plain(false)
    })
}

struct Measured {
    lo: [f64; 3],
    hi: [f64; 3],
    volume: f64,
}

fn measure(doc: &Document<f64>) -> Measured {
    let mut m = Measured {
        lo: [f64::MAX; 3],
        hi: [f64::MIN; 3],
        volume: 0.0,
    };
    for b in &doc.breps {
        let mesh = b.tessellate(&TessellationOptions::default());
        m.volume += mesh.signed_volume();
        for v in &mesh.positions {
            for (k, c) in [v.x(), v.y(), v.z()].into_iter().enumerate() {
                m.lo[k] = m.lo[k].min(c);
                m.hi[k] = m.hi[k].max(c);
            }
        }
    }
    m
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

fn one_cube_archive(extra: Vec<String>) -> Vec<u8> {
    let mut props = vec![shape_prop("Box.Shape.brp")];
    props.extend(extra);
    let xml = document_xml(&[("Box", "Part::Box", props)]);
    archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Box.Shape.brp", &cube_text()),
    ])
}

// ---- the plain document ------------------------------------------------------------------------

#[test]
fn one_object_is_one_node() {
    let doc = read(&one_cube_archive(vec![label("My box")]), "box.FCStd").unwrap();
    doc.validate().unwrap();
    assert_eq!(doc.breps.len(), 1);
    assert_eq!(doc.scene.nodes.len(), 1);
    assert_eq!(doc.breps[0].name, "My box");
    assert_eq!(
        doc.metadata.get("cad_format").map(String::as_str),
        Some("fcstd")
    );
    assert_eq!(
        doc.metadata.get("freecad_version").map(String::as_str),
        Some("1.0.0")
    );
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.operation == "import_freecad")
    );
    let m = measure(&doc);
    assert!(near(m.volume, 1.0));
    assert_eq!(doc.frame, CoordinateFrame::CAD_MM);
}

#[test]
fn a_container_places_its_members() {
    // A quarter turn about z, then 10 along x.
    let xml = document_xml(&[
        (
            "Part",
            "App::Part",
            vec![
                group(&["Box"]),
                r#"<Property name="Placement" type="App::PropertyPlacement"><PropertyPlacement Px="10" Py="0" Pz="0" Ox="0" Oy="0" Oz="1" A="1.5707963267948966"/></Property>"#.to_string(),
            ],
        ),
        ("Box", "Part::Box", vec![shape_prop("Box.Shape.brp")]),
    ]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Box.Shape.brp", &cube_text()),
    ]);
    let doc = read(&bytes, "p.FCStd").unwrap();
    let m = measure(&doc);
    assert!(
        near(m.lo[0], 9.0) && near(m.hi[0], 10.0),
        "{:?} {:?}",
        m.lo,
        m.hi
    );
    assert!(near(m.lo[1], 0.0) && near(m.hi[1], 1.0));
    assert!(near(m.volume, 1.0));
}

#[test]
fn nested_containers_compose() {
    let t = |x: f64| pl("Placement", [x, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]);
    let xml = document_xml(&[
        ("Outer", "App::Part", vec![group(&["Inner"]), t(100.0)]),
        (
            "Inner",
            "App::DocumentObjectGroup",
            vec![group(&["Box"]), t(20.0)],
        ),
        ("Box", "Part::Box", vec![shape_prop("Box.Shape.brp")]),
    ]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Box.Shape.brp", &cube_text()),
    ]);
    let m = measure(&read(&bytes, "n.FCStd").unwrap());
    assert!(near(m.lo[0], 120.0) && near(m.hi[0], 121.0), "{:?}", m.lo);
}

#[test]
fn a_shape_files_own_location_is_not_applied_twice() {
    // The object's Placement and the shape's root location are the same frame.
    let xml = document_xml(&[(
        "Box",
        "Part::Box",
        vec![
            shape_prop("Box.Shape.brp"),
            pl("Placement", [5.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
        ],
    )]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Box.Shape.brp", &cube_text_shifted(5.0)),
    ]);
    let m = measure(&read(&bytes, "s.FCStd").unwrap());
    assert!(near(m.lo[0], 5.0) && near(m.hi[0], 6.0), "{:?}", m.lo);
}

// ---- visibility --------------------------------------------------------------------------------------

fn two_boxes(gui: Option<String>, props: [Vec<String>; 2]) -> Vec<u8> {
    let [a, b] = props;
    let mut pa = vec![shape_prop("A.Shape.brp")];
    pa.extend(a);
    let mut pb = vec![shape_prop("B.Shape.brp")];
    pb.extend(b);
    let xml = document_xml(&[("A", "Part::Box", pa), ("B", "Part::Box", pb)]);
    let mut entries: Vec<(&str, Vec<u8>)> = vec![
        ("Document.xml", xml.into_bytes()),
        ("A.Shape.brp", cube_text()),
        ("B.Shape.brp", cube_text_shifted(3.0)),
    ];
    if let Some(g) = gui {
        entries.push(("GuiDocument.xml", g.into_bytes()));
    }
    let refs: Vec<(&str, &[u8])> = entries.iter().map(|(n, d)| (*n, d.as_slice())).collect();
    archive(&refs)
}

#[test]
fn a_hidden_object_is_left_out() {
    let gui = gui_xml(&[
        ("A", vec![visibility(false)]),
        ("B", vec![visibility(true)]),
    ]);
    let doc = read(&two_boxes(Some(gui), [vec![], vec![]]), "v").unwrap();
    assert_eq!(doc.breps.len(), 1);
    let m = measure(&doc);
    assert!(near(m.lo[0], 3.0), "{:?}", m.lo);
}

#[test]
fn the_objects_own_visibility_is_used_without_a_gui_file() {
    let doc = read(
        &two_boxes(None, [vec![boolean("Visibility", false)], vec![]]),
        "v",
    )
    .unwrap();
    assert_eq!(doc.breps.len(), 1);
    // The gui file wins when it has the object.
    let gui = gui_xml(&[("A", vec![visibility(true)])]);
    let doc = read(
        &two_boxes(Some(gui), [vec![boolean("Visibility", false)], vec![]]),
        "v",
    )
    .unwrap();
    assert_eq!(doc.breps.len(), 2);
}

#[test]
fn a_document_with_nothing_shown_is_refused() {
    let gui = gui_xml(&[
        ("A", vec![visibility(false)]),
        ("B", vec![visibility(false)]),
    ]);
    let e = read(&two_boxes(Some(gui), [vec![], vec![]]), "v").unwrap_err();
    assert!(e.to_string().contains("no geometry"), "{e}");
}

#[test]
fn the_members_of_a_body_are_not_shown() {
    let xml = document_xml(&[
        (
            "Body",
            "PartDesign::Body",
            vec![group(&["Pad"]), shape_prop("Body.Shape.brp")],
        ),
        ("Pad", "PartDesign::Pad", vec![shape_prop("Pad.Shape.brp")]),
        (
            "Tool",
            "Part::Feature",
            vec![
                r#"<Property name="AddSubShape" type="Part::PropertyPartShape"><Part file="Tool.brp"/></Property>"#.to_string(),
            ],
        ),
    ]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Body.Shape.brp", &cube_text()),
        ("Pad.Shape.brp", &cube_text_shifted(50.0)),
        ("Tool.brp", &cube_text_shifted(60.0)),
    ]);
    let doc = read(&bytes, "b").unwrap();
    assert_eq!(doc.breps.len(), 1);
    let m = measure(&doc);
    assert!(near(m.lo[0], 0.0) && near(m.hi[0], 1.0), "{:?}", m.hi);
}

// ---- links ---------------------------------------------------------------------------------------------

fn link_archive(link_transform: bool) -> Vec<u8> {
    let xml = document_xml(&[
        (
            "Source",
            "Part::Box",
            vec![
                shape_prop("Source.Shape.brp"),
                pl("Placement", [7.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
            ],
        ),
        (
            "Link",
            "App::Link",
            vec![
                xlink("Source"),
                boolean("LinkTransform", link_transform),
                pl("LinkPlacement", [0.0, 30.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
            ],
        ),
    ]);
    archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Source.Shape.brp", &cube_text_shifted(7.0)),
    ])
}

#[test]
fn a_link_with_link_transform_is_placed_on_top_of_the_linked_object() {
    let doc = read(&link_archive(true), "l").unwrap();
    assert_eq!(doc.breps.len(), 2);
    let linked = {
        let mut one = Document::new(CoordinateFrame::CAD_MM);
        one.breps.push(doc.breps[1].clone());
        measure(&one)
    };
    assert!(
        near(linked.lo[0], 7.0) && near(linked.lo[1], 30.0),
        "{:?}",
        linked.lo
    );
}

#[test]
fn a_link_without_link_transform_replaces_the_linked_objects_placement() {
    let doc = read(&link_archive(false), "l").unwrap();
    assert_eq!(doc.breps.len(), 2);
    let linked = {
        let mut one = Document::new(CoordinateFrame::CAD_MM);
        one.breps.push(doc.breps[1].clone());
        measure(&one)
    };
    assert!(
        near(linked.lo[0], 0.0) && near(linked.lo[1], 30.0),
        "{:?}",
        linked.lo
    );
    assert!(near(linked.volume, 1.0));
}

#[test]
fn links_that_cannot_be_read_are_counted_not_fatal() {
    let xml = document_xml(&[
        ("Box", "Part::Box", vec![shape_prop("Box.Shape.brp")]),
        ("Self", "App::Link", vec![xlink("Self")]),
        ("Nowhere", "App::Link", vec![xlink("Missing")]),
        (
            "Elsewhere",
            "App::Link",
            vec![r#"<Property name="LinkedObject" type="App::PropertyXLink"><XLink file="other.FCStd" name="Box"/></Property>"#.to_string()],
        ),
        (
            "Scaled",
            "App::Link",
            vec![
                xlink("Box"),
                r#"<Property name="Scale" type="App::PropertyFloat"><Float value="2"/></Property>"#.to_string(),
            ],
        ),
    ]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Box.Shape.brp", &cube_text()),
    ]);
    let doc = read(&bytes, "l").unwrap();
    assert_eq!(doc.breps.len(), 1);
    let skipped = doc
        .provenance
        .iter()
        .filter(|p| p.operation == "import_freecad_skipped")
        .count();
    assert!(skipped >= 3, "{skipped}");
}

#[test]
fn many_links_to_one_shape_decode_it_once() {
    let mut objs = vec![(
        "Box".to_string(),
        "Part::Box",
        vec![shape_prop("Box.Shape.brp")],
    )];
    for i in 0..200 {
        objs.push((
            format!("L{i}"),
            "App::Link",
            vec![
                xlink("Box"),
                boolean("LinkTransform", true),
                pl(
                    "LinkPlacement",
                    [i as f64 * 2.0, 0.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0],
                ),
            ],
        ));
    }
    let refs: Vec<(&str, &str, Vec<String>)> = objs
        .iter()
        .map(|(n, k, p)| (n.as_str(), *k, p.clone()))
        .collect();
    let xml = document_xml(&refs);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Box.Shape.brp", &cube_text()),
    ]);
    let doc = read(&bytes, "many").unwrap();
    assert_eq!(doc.breps.len(), 201);
    let m = measure(&doc);
    assert!(near(m.hi[0], 399.0), "{:?}", m.hi);
}

// ---- colour ----------------------------------------------------------------------------------------------------

fn materials_of(doc: &Document<f64>) -> Vec<[f32; 3]> {
    doc.materials
        .iter()
        .filter(|m| m.name.ends_with("-colour") || m.name.contains("colour"))
        .map(|m| [m.base_color[0], m.base_color[1], m.base_color[2]])
        .collect()
}

#[test]
fn the_shape_colour_colours_every_face() {
    // 0xFF0000FF: pure red; stored linear, so 1, 0, 0.
    let gui = gui_xml(&[("Box", vec![shape_colour(0xFF00_00FF)])]);
    let xml = document_xml(&[("Box", "Part::Box", vec![shape_prop("Box.Shape.brp")])]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("GuiDocument.xml", gui.as_bytes()),
        ("Box.Shape.brp", &cube_text()),
    ]);
    let doc = read(&bytes, "c").unwrap();
    let mats = materials_of(&doc);
    assert_eq!(mats.len(), 1);
    assert!((mats[0][0] - 1.0).abs() < 1e-6 && mats[0][1] == 0.0 && mats[0][2] == 0.0);
    assert!(doc.breps[0].faces.iter().all(|f| f.material.is_some()));
}

#[test]
fn a_colour_list_colours_each_face() {
    let gui = gui_xml(&[(
        "Box",
        vec![shape_colour(0x8080_80FF), diffuse("DiffuseColor")],
    )]);
    let xml = document_xml(&[("Box", "Part::Box", vec![shape_prop("Box.Shape.brp")])]);
    let colours = colour_list(&[
        0xFF00_00FF,
        0x00FF_00FF,
        0x0000_FFFF,
        0xFF00_00FF,
        0x00FF_00FF,
        0x0000_FFFF,
    ]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("GuiDocument.xml", gui.as_bytes()),
        ("DiffuseColor", &colours),
        ("Box.Shape.brp", &cube_text()),
    ]);
    let doc = read(&bytes, "c").unwrap();
    assert_eq!(materials_of(&doc).len(), 3);
    // Faces numbered 1..6 take the colours in that order.
    let b = &doc.breps[0];
    let mut by_index: Vec<(u32, u32)> = Vec::new();
    let d = crate::brep::decode(&cube_text()).unwrap();
    for (face, idx) in b.faces.iter().zip(&d.parts[0].face_index) {
        by_index.push((*idx, face.material.unwrap()));
    }
    by_index.sort_unstable();
    assert_eq!(by_index[0].1, by_index[3].1);
    assert_eq!(by_index[1].1, by_index[4].1);
    assert_ne!(by_index[0].1, by_index[1].1);
}

#[test]
fn a_colour_list_of_the_wrong_length_is_not_applied() {
    let gui = gui_xml(&[("Box", vec![diffuse("DiffuseColor")])]);
    let xml = document_xml(&[("Box", "Part::Box", vec![shape_prop("Box.Shape.brp")])]);
    let colours = colour_list(&[0xFF00_00FF, 0x00FF_00FF]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("GuiDocument.xml", gui.as_bytes()),
        ("DiffuseColor", &colours),
        ("Box.Shape.brp", &cube_text()),
    ]);
    let doc = read(&bytes, "c").unwrap();
    assert!(doc.breps[0].faces.iter().all(|f| f.material.is_none()));
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("face count"))
    );
}

#[test]
fn a_shape_appearance_list_gives_the_colour() {
    // Version 3: a count, then 24 bytes a material, then three strings each.
    let mut m = 1u32.to_le_bytes().to_vec();
    for v in [0u32, 0x00FF_00FF, 0, 0] {
        m.extend_from_slice(&v.to_le_bytes());
    }
    m.extend_from_slice(&0.5f32.to_le_bytes());
    m.extend_from_slice(&0.0f32.to_le_bytes());
    for _ in 0..3 {
        m.extend_from_slice(&0u32.to_le_bytes());
    }
    let gui = gui_xml(&[(
        "Box",
        vec![
            r#"<Property name="ShapeAppearance" type="App::PropertyMaterialList"><MaterialList file="ShapeAppearance" version="3"/></Property>"#.to_string(),
        ],
    )]);
    let xml = document_xml(&[("Box", "Part::Box", vec![shape_prop("Box.Shape.brp")])]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("GuiDocument.xml", gui.as_bytes()),
        ("ShapeAppearance", &m),
        ("Box.Shape.brp", &cube_text()),
    ]);
    let doc = read(&bytes, "c").unwrap();
    let mats = materials_of(&doc);
    assert_eq!(mats.len(), 1);
    assert!(mats[0][1] > 0.99 && mats[0][0] == 0.0);
}

// ---- refusals and hostile input ----------------------------------------------------------------------------------

#[test]
fn what_is_not_an_archive_is_refused() {
    for bytes in [&b""[..], b"PK", b"not a zip at all", &[0u8; 100][..]] {
        assert!(read(bytes, "x").is_err());
    }
}

#[test]
fn an_archive_without_document_xml_is_refused() {
    let e = read(&archive(&[("Other.txt", b"hi")]), "x").unwrap_err();
    assert!(e.to_string().contains("Document.xml"), "{e}");
}

#[test]
fn malformed_xml_and_a_wrong_root_are_refused() {
    for xml in ["<Document><Objects>", "not xml", "<Other/>", ""] {
        let e = read(&archive(&[("Document.xml", xml.as_bytes())]), "x");
        assert!(e.is_err(), "{xml}");
    }
}

#[test]
fn a_missing_or_broken_shape_file_is_counted_and_the_rest_read() {
    let xml = document_xml(&[
        ("Good", "Part::Box", vec![shape_prop("Good.brp")]),
        ("Missing", "Part::Box", vec![shape_prop("Missing.brp")]),
        ("Broken", "Part::Box", vec![shape_prop("Broken.brp")]),
    ]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Good.brp", &cube_text()),
        ("Broken.brp", b"CASCADE Topology V1\nLocations 3\n"),
    ]);
    let doc = read(&bytes, "x").unwrap();
    assert_eq!(doc.breps.len(), 1);
    let skipped = doc
        .provenance
        .iter()
        .filter(|p| p.operation == "import_freecad_skipped")
        .count();
    assert_eq!(skipped, 2);
}

#[test]
fn containers_that_hold_each_other_do_not_hang() {
    let xml = document_xml(&[
        ("A", "App::Part", vec![group(&["B", "A"])]),
        ("B", "App::Part", vec![group(&["A", "Box"])]),
        ("Box", "Part::Box", vec![shape_prop("Box.Shape.brp")]),
    ]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Box.Shape.brp", &cube_text()),
    ]);
    // A shape in a loop of containers is still read.
    let doc = read(&bytes, "x").unwrap();
    assert_eq!(doc.breps.len(), 1);
}

#[test]
fn a_very_deep_chain_of_containers_is_bounded() {
    let mut objs: Vec<(String, &str, Vec<String>)> = Vec::new();
    for i in 0..500 {
        let child = if i == 499 {
            "Box".to_string()
        } else {
            format!("C{}", i + 1)
        };
        objs.push((
            format!("C{i}"),
            "App::Part",
            vec![
                group(&[child.as_str()]),
                pl("Placement", [1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]),
            ],
        ));
    }
    objs.push(("Box".into(), "Part::Box", vec![shape_prop("Box.Shape.brp")]));
    let refs: Vec<(&str, &str, Vec<String>)> = objs
        .iter()
        .map(|(n, k, p)| (n.as_str(), *k, p.clone()))
        .collect();
    let xml = document_xml(&refs);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Box.Shape.brp", &cube_text()),
    ]);
    let doc = read(&bytes, "x").unwrap();
    assert_eq!(doc.breps.len(), 1);
}

#[test]
fn unreadable_placements_and_duplicate_names_are_survived() {
    let xml = document_xml(&[
        (
            "Box",
            "Part::Box",
            vec![
                shape_prop("Box.Shape.brp"),
                r#"<Property name="Placement" type="App::PropertyPlacement"><PropertyPlacement Px="nan" Py="0" Pz="0" Q0="0" Q1="0" Q2="0" Q3="1"/></Property>"#.to_string(),
            ],
        ),
        ("Box", "Part::Box", vec![shape_prop("Box.Shape.brp")]),
        (
            "Zero",
            "Part::Box",
            vec![
                shape_prop("Box.Shape.brp"),
                pl("Placement", [0.0; 3], [0.0, 0.0, 0.0, 0.0]),
            ],
        ),
    ]);
    let bytes = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("Box.Shape.brp", &cube_text()),
    ]);
    let doc = read(&bytes, "x").unwrap();
    assert_eq!(doc.breps.len(), 2);
    let notes: Vec<&str> = doc
        .provenance
        .iter()
        .filter(|p| p.operation == "import_freecad_skipped")
        .map(|p| p.detail.as_str())
        .collect();
    assert!(
        notes.iter().any(|n| n.contains("declared twice")),
        "{notes:?}"
    );
    assert!(notes.iter().any(|n| n.contains("placement")), "{notes:?}");
}

#[test]
fn every_prefix_and_mutation_of_an_archive_is_survived() {
    let gui = gui_xml(&[("Box", vec![shape_colour(0xFF00_00FF)])]);
    let xml = document_xml(&[
        ("Part", "App::Part", vec![group(&["Box"])]),
        ("Box", "Part::Box", vec![shape_prop("Box.Shape.brp")]),
    ]);
    let full = archive(&[
        ("Document.xml", xml.as_bytes()),
        ("GuiDocument.xml", gui.as_bytes()),
        ("Box.Shape.brp", &cube_text()),
    ]);
    for n in (0..full.len()).step_by(7) {
        let _ = read(&full[..n], "x");
    }
    let mut state = 0xD1B5_4A32_D192_ED03u64;
    let mut next = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state
    };
    for _ in 0..1500 {
        let mut b = full.clone();
        for _ in 0..1 + next() % 3 {
            let at = (next() % b.len() as u64) as usize;
            b[at] = (next() & 0xff) as u8;
        }
        let _ = read(&b, "x");
    }
}
