use super::*;
use crate::format::{Confidence, detect};
use iron_core::LengthUnit;
use iron_geom::attribute::{AttributeData, Domain, names};
use std::io::Write;

fn package(model: &str) -> Vec<u8> {
    let mut zip = zip::ZipWriter::new(std::io::Cursor::new(Vec::new()));
    let options = zip::write::SimpleFileOptions::default()
        .compression_method(zip::CompressionMethod::Deflated);
    for (name, body) in [
        (
            "[Content_Types].xml",
            r#"<?xml version="1.0"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>"#,
        ),
        (
            "_rels/.rels",
            r#"<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>"#,
        ),
        ("3D/3dmodel.model", model),
    ] {
        zip.start_file(name, options).unwrap();
        zip.write_all(body.as_bytes()).unwrap();
    }
    zip.finish().unwrap().into_inner()
}

const TETRA: &str = r#"<vertices>
  <vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/>
  <vertex x="0" y="1" z="0"/><vertex x="0" y="0" z="1"/>
</vertices>"#;

fn model(body: &str, unit: &str) -> String {
    format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="{unit}" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
<metadata name="Title">Tetra</metadata>
<resources>{body}</resources></model>"#
    )
}

fn read_bytes(bytes: &[u8]) -> Result<iron_geom::Document<f64>> {
    ThreeMfImporter.read(bytes, &ImportContext::default())
}

#[test]
fn a_mesh_object_with_a_build_item_and_units_reads() {
    let xml = model(
        &format!(
            r#"<object id="1" name="tetra" type="model"><mesh>{TETRA}<triangles>
  <triangle v1="0" v2="2" v3="1"/><triangle v1="0" v2="1" v3="3"/>
  <triangle v1="0" v2="3" v3="2"/><triangle v1="1" v2="2" v3="3"/>
</triangles></mesh></object>"#
        ),
        "inch",
    )
    .replace(
        "</resources>",
        r#"</resources><build><item objectid="1" transform="1 0 0 0 1 0 0 0 1 5 6 7"/></build>"#,
    );
    let doc = read_bytes(&package(&xml)).unwrap();
    assert_eq!(doc.frame.unit, LengthUnit::Inch);
    assert_eq!(doc.metadata["Title"], "Tetra");
    assert_eq!(doc.meshes.len(), 1);
    assert_eq!(doc.meshes[0].num_faces(), 4);
    assert_eq!(doc.meshes[0].num_vertices(), 4);
    assert!((doc.meshes[0].volume().unwrap() - 1.0 / 6.0).abs() < 1e-12);
    let node = &doc.scene.nodes[0];
    assert_eq!(node.name, "tetra");
    assert!((node.transform.translation.x() - 5.0).abs() < 1e-12);
    assert!((node.transform.translation.z() - 7.0).abs() < 1e-12);
}

#[test]
fn the_default_unit_is_millimetre() {
    let xml = r#"<model xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources/></model>"#;
    let doc = read_bytes(&package(xml)).unwrap();
    assert_eq!(doc.frame.unit, LengthUnit::Millimetre);
}

#[test]
fn components_instance_one_mesh_with_their_own_transforms() {
    let xml = model(
        &format!(
            r#"<object id="1"><mesh>{TETRA}<triangles><triangle v1="0" v2="2" v3="1"/></triangles></mesh></object>
<object id="2"><components>
  <component objectid="1"/>
  <component objectid="1" transform="0 1 0 -1 0 0 0 0 1 10 0 0"/>
</components></object>"#
        ),
        "millimeter",
    )
    .replace(
        "</resources>",
        r#"</resources><build><item objectid="2" partnumber="asm"/></build>"#,
    );
    let doc = read_bytes(&package(&xml)).unwrap();
    assert_eq!(doc.meshes.len(), 1, "the shared mesh is stored once");
    assert_eq!(doc.scene.len(), 3);
    let nodes = &doc.scene.nodes;
    assert_eq!(nodes[0].children.len(), 2);
    let second = &nodes[nodes[0].children[1]];
    assert!((second.transform.translation.x() - 10.0).abs() < 1e-12);
    // A quarter turn about z: the x axis maps to y.
    let mapped = second.transform.to_mat4().linear().c[0];
    assert!((mapped.y() - 1.0).abs() < 1e-9 && mapped.x().abs() < 1e-9);
    assert_eq!(nodes[0].geometry.len(), 0);
    assert_eq!(nodes[nodes[0].children[0]].geometry.len(), 1);
}

#[test]
fn base_materials_become_materials_on_the_node_or_per_face() {
    let xml = model(
        &format!(
            r##"<basematerials id="10"><base name="red" displaycolor="#FF0000"/><base name="blue" displaycolor="#0000FF80"/></basematerials>
<object id="1" pid="10" pindex="1"><mesh>{TETRA}<triangles>
  <triangle v1="0" v2="2" v3="1"/><triangle v1="0" v2="1" v3="3"/>
</triangles></mesh></object>
<object id="2"><mesh>{TETRA}<triangles>
  <triangle v1="0" v2="2" v3="1" pid="10" p1="0"/><triangle v1="0" v2="1" v3="3" pid="10" p1="1"/>
</triangles></mesh></object>"##
        ),
        "millimeter",
    )
    .replace(
        "</resources>",
        r#"</resources><build><item objectid="1"/><item objectid="2"/></build>"#,
    );
    let doc = read_bytes(&package(&xml)).unwrap();
    assert_eq!(doc.materials.len(), 2);
    assert_eq!(doc.materials[0].name, "red");
    assert_eq!(doc.materials[0].base_color, [1.0, 0.0, 0.0, 1.0]);
    assert!((doc.materials[1].base_color[3] - 128.0 / 255.0).abs() < 1e-6);

    let nodes = &doc.scene.nodes;
    // Object 1 uses blue throughout, from the object's own pid/pindex.
    assert_eq!(nodes[0].material, Some(doc.materials[1].id));
    assert!(doc.meshes[0].attributes.get(names::MATERIAL).is_none());
    // Object 2 mixes them, per triangle.
    let faces = doc.meshes[1].attributes.get(names::MATERIAL).unwrap();
    assert_eq!(faces.domain, Domain::Face);
    assert_eq!(faces.data.as_ints().unwrap(), &[0, 1]);
}

#[test]
fn colour_groups_become_per_corner_linear_colours() {
    let xml = model(
        &format!(
            r##"<m:colorgroup id="5" xmlns:m="http://schemas.microsoft.com/3dmanufacturing/material/2015/02">
  <m:color color="#FFFFFF"/><m:color color="#000000"/><m:color color="#FF0000"/></m:colorgroup>
<object id="1"><mesh>{TETRA}<triangles>
  <triangle v1="0" v2="2" v3="1" pid="5" p1="0" p2="1" p3="2"/>
  <triangle v1="0" v2="1" v3="3"/>
</triangles></mesh></object>"##
        ),
        "millimeter",
    )
    .replace(
        "</resources>",
        r#"</resources><build><item objectid="1"/></build>"#,
    );
    let doc = read_bytes(&package(&xml)).unwrap();
    let colors = doc.meshes[0].attributes.get(names::COLOR).unwrap();
    assert_eq!(colors.domain, Domain::Corner);
    let AttributeData::Vec4(c) = &colors.data else {
        panic!("colours are RGBA");
    };
    assert_eq!(c.len(), 6);
    assert_eq!((c[0].c[0], c[1].c[0], c[2].c[0]), (1.0, 0.0, 1.0));
    assert_eq!((c[2].c[1], c[2].c[2], c[2].c[3]), (0.0, 0.0, 1.0));
    // A triangle with no colour is white.
    assert_eq!(c[3].c[0], 1.0);
}

#[test]
fn mid_grey_is_converted_from_srgb() {
    let linear = imp::parse_color_for_test("#808080").unwrap();
    assert!((linear[0] - 0.2158).abs() < 1e-3, "{linear:?}");
}

#[test]
fn a_triangle_naming_a_missing_vertex_is_refused() {
    let xml = model(
        &format!(
            r#"<object id="1"><mesh>{TETRA}<triangles><triangle v1="0" v2="1" v3="9"/></triangles></mesh></object>"#
        ),
        "millimeter",
    )
    .replace(
        "</resources>",
        r#"</resources><build><item objectid="1"/></build>"#,
    );
    assert!(read_bytes(&package(&xml)).is_err());
}

#[test]
fn a_component_cycle_is_refused_rather_than_followed() {
    let xml = model(
        r#"<object id="1"><components><component objectid="2"/></components></object>
<object id="2"><components><component objectid="1"/></components></object>"#,
        "millimeter",
    )
    .replace(
        "</resources>",
        r#"</resources><build><item objectid="1"/></build>"#,
    );
    assert!(read_bytes(&package(&xml)).is_err());
}

#[test]
fn something_that_is_not_a_package_is_an_error_not_a_panic() {
    assert!(read_bytes(b"PK\x03\x04 and then nonsense").is_err());
    assert!(read_bytes(b"").is_err());
}

#[test]
fn a_3mf_is_detected_by_its_model_part_and_by_its_extension() {
    let xml = model("", "millimeter");
    let bytes = package(&xml);
    let found = detect(&bytes, None).unwrap();
    assert_eq!(found.format, Format::ThreeMf);
    assert_eq!(found.confidence, Confidence::Certain);

    // Not a 3MF by content, but named one.
    let named = detect(b"PK\x03\x04\0\0\0\0", Some(std::path::Path::new("x.3mf"))).unwrap();
    assert_eq!(named.format, Format::ThreeMf);

    let registry = crate::Registry::with_builtins();
    assert!(registry.can_read(Format::ThreeMf));
    assert!(!registry.can_write(Format::ThreeMf));
    let doc = registry
        .read_as(Format::ThreeMf, &bytes, &ImportContext::default())
        .unwrap();
    assert!(doc.meshes.is_empty());
}

#[test]
fn the_reference_file_reads_where_it_is_available() {
    let Ok(dir) = std::env::var("IGV_F3D_DATA") else {
        return;
    };
    let Ok(bytes) = std::fs::read(std::path::Path::new(&dir).join("cube_gears.3mf")) else {
        return;
    };
    let doc = read_bytes(&bytes).unwrap();
    assert!(!doc.meshes.is_empty());
    assert!(!doc.scene.is_empty());
    doc.validate().unwrap();
}
