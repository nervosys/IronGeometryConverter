use super::*;
use iron_geom::primitives;

fn read_json(value: &Value) -> Result<Document<f64>> {
    GltfImporter::json().read(value.to_string().as_bytes(), &ImportContext::default())
}

fn with_buffer(mut value: Value, data: &[u8]) -> Value {
    value["buffers"] = json!([{
        "byteLength": data.len(),
        "uri": format!("data:application/octet-stream;base64,{}", encode_base64(data)),
    }]);
    value
}

fn f32_bytes(values: &[f32]) -> Vec<u8> {
    values.iter().flat_map(|v| v.to_le_bytes()).collect()
}

fn pad4(bytes: &mut Vec<u8>) {
    while !bytes.len().is_multiple_of(4) {
        bytes.push(0);
    }
}

fn write_json(doc: &Document<f64>) -> Value {
    let bytes = GltfExporter::json()
        .write(doc, &ExportContext::default())
        .unwrap();
    serde_json::from_slice(&bytes).unwrap()
}

fn round_trip_doc(doc: &Document<f64>, binary: bool) -> Document<f64> {
    let exporter = if binary {
        GltfExporter::glb()
    } else {
        GltfExporter::json()
    };
    let bytes = exporter.write(doc, &ExportContext::default()).unwrap();
    let importer = if binary {
        GltfImporter::glb()
    } else {
        GltfImporter::json()
    };
    importer.read(&bytes, &ImportContext::default()).unwrap()
}

fn said(doc: &Document<f64>, needle: &str) -> bool {
    doc.provenance.iter().any(|e| e.detail.contains(needle))
}

/// Every accessor but one is bounded by the buffer it reads from. A
/// view-less accessor reads as zeros by definition, so it declares elements
/// the file does not carry and nothing limited it.
///
/// Measured before the fix: this 231-byte document took **132 seconds** to
/// be refused, and then refused for an unrelated reason — half a billion
/// separate heap allocations, because the zero-fill is a `Vec` per element.
/// After: 837µs, refused for the actual reason.
///
/// Found by auditing every allocation in the workspace whose size comes
/// from input, after the same defect turned up in three crates. This one
/// the fuzzers had not reached.
#[test]
fn a_viewless_accessor_cannot_declare_unbounded_elements() {
    let json = r#"{"asset":{"version":"2.0"},
      "accessors":[{"type":"VEC3","componentType":5126,"count":500000000}],
      "meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],
      "nodes":[{"mesh":0}],"scenes":[{"nodes":[0]}],"scene":0}"#;

    let started = std::time::Instant::now();
    let error = GltfImporter::json()
        .read(json.as_bytes(), &ImportContext::default())
        .expect_err("an accessor declaring 500 million elements with no buffer was accepted");
    let elapsed = started.elapsed();

    let said = format!("{error}");
    assert!(said.contains("no bufferView"), "{said}");
    // The refusal must be cheap, not merely eventual. Generous enough not
    // to be flaky on a loaded machine, and four orders of magnitude below
    // what it cost before.
    assert!(
        elapsed < std::time::Duration::from_secs(5),
        "refusing took {elapsed:?}, which means it allocated first"
    );
}

/// The limit must not reject a view-less accessor of an ordinary size,
/// which the specification defines and exporters do rely on.
#[test]
fn a_small_viewless_accessor_still_reads_as_zeros() {
    let json = r#"{"asset":{"version":"2.0"},
      "accessors":[{"type":"VEC3","componentType":5126,"count":3}],
      "meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],
      "nodes":[{"mesh":0}],"scenes":[{"nodes":[0]}],"scene":0}"#;

    let doc = GltfImporter::json()
        .read(json.as_bytes(), &ImportContext::default())
        .expect("a three-element view-less accessor was refused");
    assert_eq!(doc.meshes[0].num_vertices(), 3);
    assert_eq!(doc.meshes[0].positions[0], Vec3::new(0.0, 0.0, 0.0));
}

fn cad_document() -> Document<f64> {
    // A Z-up millimetre part: the case the frame conversion exists for.
    let mut doc = Document::new(CoordinateFrame::CAD_MM);
    let mut mesh = primitives::box_mesh::<f64>(Vec3::new(100.0, 50.0, 25.0));
    mesh.compute_vertex_normals();
    doc.add_mesh_node(mesh.with_name("bracket"), None).unwrap();
    doc
}

fn round_trip(binary: bool) -> Document<f64> {
    round_trip_doc(&cad_document(), binary)
}

#[test]
fn both_containers_round_trip() {
    for binary in [false, true] {
        let back = round_trip(binary);
        assert_eq!(back.meshes.len(), 1, "binary = {binary}");
        assert_eq!(back.meshes[0].num_faces(), 12);
        assert_eq!(back.frame, CoordinateFrame::GLTF);
    }
}

#[test]
fn a_z_up_millimetre_part_arrives_y_up_in_metres() {
    // The conversion that otherwise leaves a part on its side at a thousand
    // times its size.
    let back = round_trip(true);
    let bounds = back.bounds();

    // 100 x 50 x 25 mm becomes 0.1 x 0.05 x 0.025 m, with the CAD Z axis
    // becoming glTF's Y.
    let extents = bounds.extents();
    assert!((extents.x() - 0.1).abs() < 1e-6, "{extents:?}");
    assert!(
        (extents.y() - 0.025).abs() < 1e-6,
        "height moved to Y: {extents:?}"
    );
    assert!((extents.z() - 0.05).abs() < 1e-6, "{extents:?}");
}

#[test]
fn the_conversion_does_not_turn_the_solid_inside_out() {
    let back = round_trip(true);
    let mut mesh = back.meshes[0].clone();
    let matrix = back.scene.world_transform(0);
    mesh.transform(&matrix);
    assert!(
        mesh.signed_volume() > 0.0,
        "volume came back {}",
        mesh.signed_volume()
    );
}

#[test]
fn vertex_normals_survive_the_round_trip() {
    let back = round_trip(true);
    let normals = back.meshes[0].attributes.vec3(names::NORMAL).unwrap();
    assert_eq!(normals.len(), back.meshes[0].num_vertices());
    assert!(normals.iter().all(|n| (n.length() - 1.0).abs() < 1e-5));
}

#[test]
fn quads_are_triangulated_on_export_because_gltf_draws_triangles() {
    let mut doc = Document::new(CoordinateFrame::GLTF);
    doc.add_mesh_node(primitives::box_quads::<f64>(Vec3::splat(1.0)), None)
        .unwrap();

    let back = round_trip_doc(&doc, true);
    assert_eq!(back.meshes[0].num_faces(), 12);
    assert!((back.meshes[0].surface_area() - 6.0).abs() < 1e-5);
}

#[test]
fn the_node_hierarchy_is_preserved() {
    let json = json!({
        "asset": {"version": "2.0"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [
            {"name": "parent", "translation": [1, 0, 0], "children": [1]},
            {"name": "child", "translation": [0, 2, 0]}
        ]
    });
    let doc = read_json(&json).unwrap();

    assert_eq!(doc.scene.len(), 2);
    let child = doc.scene.find_by_name("child").unwrap();
    let world = doc
        .scene
        .world_transform(child)
        .transform_point(Vec3::zero());
    assert!(
        (world - Vec3::new(1.0, 2.0, 0.0)).length() < 1e-12,
        "{world:?}"
    );
}

#[test]
fn interleaved_attributes_are_read_with_their_stride() {
    // Position and normal interleaved in one buffer with a 24-byte stride.
    // Ignoring byteStride reads the normals as positions.
    let mut data: Vec<u8> = Vec::new();
    for i in 0..3u32 {
        data.extend(f32_bytes(&[i as f32, 0.0, 0.0, 0.0, 1.0, 0.0]));
    }
    let json = with_buffer(
        json!({
            "asset": {"version": "2.0"},
            "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": data.len(), "byteStride": 24}],
            "accessors": [
                {"bufferView": 0, "byteOffset": 0, "componentType": 5126, "count": 3, "type": "VEC3"},
                {"bufferView": 0, "byteOffset": 12, "componentType": 5126, "count": 3, "type": "VEC3"}
            ],
            "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1}, "mode": 4}]}],
            "nodes": [{"mesh": 0}],
            "scenes": [{"nodes": [0]}]
        }),
        &data,
    );

    let doc = read_json(&json).unwrap();
    let mesh = &doc.meshes[0];
    assert_eq!(mesh.positions[2], Vec3::new(2.0, 0.0, 0.0));
    assert_eq!(
        mesh.attributes.vec3(names::NORMAL).unwrap()[0],
        Vec3::unit_y()
    );
}

#[test]
fn a_line_primitive_is_skipped_and_reported() {
    let json = json!({
        "asset": {"version": "2.0"},
        "meshes": [{"name": "wire", "primitives": [{"attributes": {"POSITION": 0}, "mode": 3}]}],
        "nodes": [{"mesh": 0}],
        "scenes": [{"nodes": [0]}]
    });
    let doc = read_json(&json).unwrap();

    assert_eq!(doc.meshes.len(), 0);
    assert!(
        said(&doc, "line primitive"),
        "the skip must be on the record: {:?}",
        doc.provenance
    );
}

#[test]
fn materials_round_trip_their_pbr_parameters() {
    let mut doc = cad_document();
    let mut material = Material::named("anodised");
    material.base_color = [0.2, 0.3, 0.9, 1.0];
    material.metallic = 0.9;
    material.roughness = 0.35;
    doc.add_material(material);

    let back = round_trip_doc(&doc, true);
    let m = &back.materials[0];
    assert_eq!(m.name, "anodised");
    assert!((m.metallic - 0.9).abs() < 1e-6);
    assert!((m.base_color[2] - 0.9).abs() < 1e-6);
}

#[test]
fn base64_round_trips_including_the_padded_lengths() {
    for length in 0..16 {
        let bytes: Vec<u8> = (0..length as u8).collect();
        let encoded = encode_base64(&bytes);
        assert_eq!(decode_base64(&encoded).unwrap(), bytes, "length {length}");
    }
}

#[test]
fn a_truncated_glb_is_reported_rather_than_read_as_garbage() {
    let bytes = GltfExporter::glb()
        .write(&cad_document(), &ExportContext::default())
        .unwrap();
    let err = GltfImporter::glb()
        .read(&bytes[..bytes.len() / 2], &ImportContext::default())
        .unwrap_err();
    assert!(err.to_string().contains("declares"), "{err}");
}

#[test]
fn a_missing_external_buffer_explains_which_file_is_missing() {
    let json = json!({
        "asset": {"version": "2.0"},
        "buffers": [{"byteLength": 12, "uri": "geometry.bin"}],
    });
    let err = read_json(&json).unwrap_err();
    assert!(err.to_string().contains("geometry.bin"), "{err}");
}

// ---------------------------------------------------------------------------
// The scene graph
// ---------------------------------------------------------------------------

/// Two nodes listing each other as children. The reader recursed, and this
/// 120-byte file overflowed the stack — a process abort, not an error, and
/// so the end of any host application that loaded it through a plugin.
#[test]
fn a_node_cycle_is_broken_rather_than_overflowing_the_stack() {
    let doc = read_json(&json!({
        "asset": {"version": "2.0"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"name": "a", "children": [1]}, {"name": "b", "children": [0]}]
    }))
    .unwrap();
    assert_eq!(doc.scene.len(), 2);
    doc.scene.validate().unwrap();
    assert!(said(&doc, "already been placed"), "{:?}", doc.provenance);
}

#[test]
fn a_hierarchy_deeper_than_the_limit_is_refused_and_one_within_it_is_read() {
    let chain = |depth: usize| -> Value {
        let nodes: Vec<Value> = (0..depth)
            .map(|i| {
                if i + 1 < depth {
                    json!({ "children": [i + 1] })
                } else {
                    json!({})
                }
            })
            .collect();
        json!({ "asset": {"version": "2.0"}, "scenes": [{"nodes": [0]}], "nodes": nodes })
    };

    let doc = read_json(&chain(MAX_NODE_DEPTH)).unwrap();
    assert_eq!(doc.scene.len(), MAX_NODE_DEPTH);

    let err = read_json(&chain(MAX_NODE_DEPTH + 1)).unwrap_err();
    assert!(err.to_string().contains("nested"), "{err}");
}

/// With no scene, every node used to be treated as a root — so each child
/// was placed twice, once under its parent and once on its own.
#[test]
fn without_a_scene_only_unclaimed_nodes_are_roots() {
    let doc = read_json(&json!({
        "asset": {"version": "2.0"},
        "nodes": [{"name": "parent", "children": [1]}, {"name": "child"}]
    }))
    .unwrap();
    assert_eq!(doc.scene.len(), 2);
    assert_eq!(doc.scene.roots.len(), 1);
}

#[test]
fn the_default_scene_is_the_one_the_file_names() {
    let doc = read_json(&json!({
        "asset": {"version": "2.0"},
        "scene": 1,
        "scenes": [{"nodes": [0]}, {"nodes": [1]}],
        "nodes": [{"name": "first"}, {"name": "second"}]
    }))
    .unwrap();
    assert_eq!(doc.scene.len(), 1);
    assert_eq!(doc.scene.nodes[0].name, "second");
    assert!(said(&doc, "2 scenes"), "{:?}", doc.provenance);
}

// ---------------------------------------------------------------------------
// What is refused
// ---------------------------------------------------------------------------

#[test]
fn only_gltf_2_is_read() {
    let err = read_json(&json!({"asset": {"version": "1.0"}})).unwrap_err();
    assert!(err.to_string().contains("only glTF 2.x"), "{err}");

    let err = read_json(&json!({"asset": {"version": "2.0", "minVersion": "2.1"}})).unwrap_err();
    assert!(err.to_string().contains("2.1"), "{err}");

    let mut glb = GltfExporter::glb()
        .write(&cad_document(), &ExportContext::default())
        .unwrap();
    glb[4] = 1;
    let err = GltfImporter::glb()
        .read(&glb, &ImportContext::default())
        .unwrap_err();
    assert!(err.to_string().contains("version 1"), "{err}");
}

/// A Draco-compressed primitive's accessors carry no bufferView, which the
/// specification defines as zeros. Without this refusal the file would read
/// "successfully" with every vertex at the origin.
#[test]
fn a_required_extension_this_reader_lacks_is_refused_by_name() {
    let err = read_json(&json!({
        "asset": {"version": "2.0"},
        "extensionsUsed": ["KHR_draco_mesh_compression"],
        "extensionsRequired": ["KHR_draco_mesh_compression"]
    }))
    .unwrap_err();
    assert!(
        err.to_string().contains("KHR_draco_mesh_compression"),
        "{err}"
    );

    // One that is implemented is accepted when required...
    read_json(&json!({
        "asset": {"version": "2.0"},
        "extensionsUsed": ["KHR_mesh_quantization"],
        "extensionsRequired": ["KHR_mesh_quantization"]
    }))
    .unwrap();

    // ...and one merely used is read past, on the record.
    let doc = read_json(&json!({
        "asset": {"version": "2.0"},
        "extensionsUsed": ["KHR_lights_punctual"]
    }))
    .unwrap();
    assert!(said(&doc, "KHR_lights_punctual"), "{:?}", doc.provenance);
}

// ---------------------------------------------------------------------------
// The accessor model
// ---------------------------------------------------------------------------

/// Ignoring `sparse` reads the base perfectly well, so the file loads — and
/// the substituted values are simply not there.
#[test]
fn sparse_values_are_substituted_into_the_base() {
    let mut data = f32_bytes(&[1.0; 12]);
    data.extend(2u16.to_le_bytes());
    pad4(&mut data);
    data.extend(f32_bytes(&[5.0, 6.0, 7.0]));

    let gltf = |sparse_index: u16| {
        let mut data = data.clone();
        data[48..50].copy_from_slice(&sparse_index.to_le_bytes());
        with_buffer(
            json!({
                "asset": {"version": "2.0"},
                "bufferViews": [
                    {"buffer": 0, "byteOffset": 0, "byteLength": 48},
                    {"buffer": 0, "byteOffset": 48, "byteLength": 2},
                    {"buffer": 0, "byteOffset": 52, "byteLength": 12}
                ],
                "accessors": [{
                    "bufferView": 0, "componentType": 5126, "count": 4, "type": "VEC3",
                    "sparse": {
                        "count": 1,
                        "indices": {"bufferView": 1, "componentType": 5123},
                        "values": {"bufferView": 2}
                    }
                }],
                "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "mode": 0}]}],
                "nodes": [{"mesh": 0}],
                "scenes": [{"nodes": [0]}]
            }),
            &data,
        )
    };

    let doc = read_json(&gltf(2)).unwrap();
    let points = &doc.clouds[0].positions;
    assert_eq!(points[1], Vec3::new(1.0, 1.0, 1.0));
    assert_eq!(points[2], Vec3::new(5.0, 6.0, 7.0));

    let err = read_json(&gltf(9)).unwrap_err();
    assert!(err.to_string().contains("sparse index 9"), "{err}");
}

/// Quantised files store texture coordinates and colours as normalised
/// integers. Read raw, a UV of 65535 is not 1.0.
#[test]
fn normalised_integers_are_mapped_to_unit_range() {
    let mut data = f32_bytes(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]); // 36
    for v in [65535u16, 0, 0, 65535, 32768, 32768] {
        data.extend(v.to_le_bytes()); // 12, at 36
    }
    data.extend([255u8, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 128]); // 12, at 48

    let json = with_buffer(
        json!({
            "asset": {"version": "2.0"},
            "extensionsUsed": ["KHR_mesh_quantization"],
            "bufferViews": [
                {"buffer": 0, "byteOffset": 0, "byteLength": 36},
                {"buffer": 0, "byteOffset": 36, "byteLength": 12},
                {"buffer": 0, "byteOffset": 48, "byteLength": 12}
            ],
            "accessors": [
                {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"},
                {"bufferView": 1, "componentType": 5123, "normalized": true, "count": 3, "type": "VEC2"},
                {"bufferView": 2, "componentType": 5121, "normalized": true, "count": 3, "type": "VEC4"}
            ],
            "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "TEXCOORD_0": 1, "COLOR_0": 2}}]}],
            "nodes": [{"mesh": 0}],
            "scenes": [{"nodes": [0]}]
        }),
        &data,
    );
    let doc = read_json(&json).unwrap();
    let mesh = &doc.meshes[0];
    let uv = mesh.attributes.vec2(names::UV).unwrap();
    assert_eq!(uv[0], Vec2::new(1.0, 0.0));
    assert!((uv[2].x() - 32768.0 / 65535.0).abs() < 1e-12);
    let AttributeData::Vec4(color) = &mesh.attributes.get(names::COLOR).unwrap().data else {
        panic!("colour is not RGBA");
    };
    assert_eq!(color[0], Vec4::new(1.0, 0.0, 0.0, 1.0));
    assert!((color[2].w() - 128.0 / 255.0).abs() < 1e-12);

    // The signed mapping clamps the one value with no positive twin.
    assert_eq!(ComponentType::I8.normalize(-128.0), -1.0);
    assert_eq!(ComponentType::I16.normalize(32767.0), 1.0);
}

#[test]
fn normalized_is_refused_where_the_specification_forbids_it() {
    let json = json!({
        "asset": {"version": "2.0"},
        "accessors": [{"componentType": 5126, "normalized": true, "count": 3, "type": "VEC3"}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}}]}],
        "nodes": [{"mesh": 0}],
        "scenes": [{"nodes": [0]}]
    });
    let err = read_json(&json).unwrap_err();
    assert!(err.to_string().contains("normalized"), "{err}");
}

/// The previous reader bounded an accessor by its buffer only, so it read
/// straight past the end of the view it was declared in.
#[test]
fn an_accessor_cannot_read_past_its_view() {
    let data = f32_bytes(&[0.0; 18]);
    let json = with_buffer(
        json!({
            "asset": {"version": "2.0"},
            "bufferViews": [{"buffer": 0, "byteLength": 36}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 6, "type": "VEC3"}],
            "meshes": [{"primitives": [{"attributes": {"POSITION": 0}}]}],
            "nodes": [{"mesh": 0}],
            "scenes": [{"nodes": [0]}]
        }),
        &data,
    );
    let err = read_json(&json).unwrap_err();
    assert!(err.to_string().contains("bufferView 0"), "{err}");
}

#[test]
fn a_stride_shorter_than_the_element_is_refused() {
    let data = f32_bytes(&[0.0; 9]);
    let json = with_buffer(
        json!({
            "asset": {"version": "2.0"},
            "bufferViews": [{"buffer": 0, "byteLength": 36, "byteStride": 8}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"}],
            "meshes": [{"primitives": [{"attributes": {"POSITION": 0}}]}],
            "nodes": [{"mesh": 0}],
            "scenes": [{"nodes": [0]}]
        }),
        &data,
    );
    let err = read_json(&json).unwrap_err();
    assert!(err.to_string().contains("byteStride"), "{err}");
}

/// Matrix columns start on four-byte boundaries, so a `MAT3` of bytes is
/// twelve bytes, not nine.
#[test]
fn small_matrices_have_padded_columns() {
    let l = layout("MAT3", ComponentType::U8).unwrap();
    assert_eq!(l.element, 12);
    assert_eq!(l.offsets, vec![0, 1, 2, 4, 5, 6, 8, 9, 10]);
    let l = layout("MAT2", ComponentType::I16).unwrap();
    assert_eq!(l.element, 8);
    assert_eq!(l.offsets, vec![0, 2, 4, 6]);
    let l = layout("MAT4", ComponentType::F32).unwrap();
    assert_eq!(l.element, 64);
}

// ---------------------------------------------------------------------------
// Primitive modes
// ---------------------------------------------------------------------------

#[test]
fn strips_and_fans_unroll_by_the_specifications_formulas() {
    assert_eq!(assemble(5, &[0, 1, 2, 3]).0, vec![0, 1, 2, 1, 3, 2]);
    assert_eq!(assemble(6, &[0, 1, 2, 3]).0, vec![1, 2, 0, 2, 3, 0]);
    // A restart joint in a strip is dropped and counted, not kept.
    let (triangles, dropped) = assemble(5, &[0, 1, 2, 2, 3, 4]);
    assert_eq!(dropped, 2);
    assert_eq!(triangles.len() / 3, 2);
}

/// A unit square drawn as a strip. A strip that does not alternate its
/// swap turns every second triangle inside out.
#[test]
fn a_strip_reads_as_consistently_wound_triangles() {
    let data = f32_bytes(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0]);
    let json = with_buffer(
        json!({
            "asset": {"version": "2.0"},
            "bufferViews": [{"buffer": 0, "byteLength": 48}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 4, "type": "VEC3"}],
            "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "mode": 5}]}],
            "nodes": [{"mesh": 0}],
            "scenes": [{"nodes": [0]}]
        }),
        &data,
    );
    let doc = read_json(&json).unwrap();
    let mesh = &doc.meshes[0];
    assert_eq!(mesh.num_faces(), 2);
    assert!((mesh.surface_area() - 1.0).abs() < 1e-12);
    for f in 0..2 {
        let t = mesh.face(f);
        let [a, b, c] = [0, 1, 2].map(|k| mesh.positions[t[k] as usize]);
        assert!((b - a).cross(c - a).z() > 0.0, "triangle {f} faces away");
    }
}

#[test]
fn points_round_trip_as_a_point_cloud() {
    let mut doc = Document::new(CoordinateFrame::GLTF);
    let mut cloud =
        PointCloud::from_points(vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 3.0)])
            .with_name("scan");
    cloud.attributes.set(
        names::COLOR,
        Domain::Vertex,
        AttributeData::Vec4(vec![
            Vec4::new(1.0, 0.0, 0.0, 1.0),
            Vec4::new(0.0, 0.5, 1.0, 1.0),
        ]),
    );
    let id = doc.add_cloud(cloud);
    let mut node = Node::new("scan");
    node.geometry.push(GeometryRef::PointCloud(id));
    doc.scene.add(node, None).unwrap();

    for binary in [false, true] {
        let back = round_trip_doc(&doc, binary);
        assert_eq!(back.clouds.len(), 1);
        assert_eq!(back.meshes.len(), 0);
        assert_eq!(back.clouds[0].positions[1], Vec3::new(1.0, 2.0, 3.0));
        assert!(back.clouds[0].attributes.get(names::COLOR).is_some());
    }
}

// ---------------------------------------------------------------------------
// What the writer keeps
// ---------------------------------------------------------------------------

/// A mesh placed by two nodes is written once and referenced twice. The
/// writer used to bake every placement and copy the data per placement.
#[test]
fn instancing_survives_a_round_trip() {
    let mut doc = Document::new(CoordinateFrame::GLTF);
    let id = doc.add_mesh(primitives::box_mesh::<f64>(Vec3::splat(1.0)).with_name("bolt"));
    for x in [0.0, 5.0] {
        let mut node = Node::new(format!("bolt@{x}"));
        node.transform.translation = Vec3::new(x, 0.0, 0.0);
        node.geometry.push(GeometryRef::Mesh(id));
        doc.scene.add(node, None).unwrap();
    }

    let written = write_json(&doc);
    assert_eq!(written["meshes"].as_array().unwrap().len(), 1);
    assert_eq!(written["nodes"][0]["mesh"], 0);
    assert_eq!(written["nodes"][1]["mesh"], 0);
    assert_eq!(
        written["accessors"].as_array().unwrap().len(),
        2,
        "positions and indices, once"
    );

    let back = round_trip_doc(&doc, true);
    assert_eq!(back.meshes.len(), 1);
    let placed: Vec<_> = back
        .scene
        .nodes
        .iter()
        .filter(|n| !n.geometry.is_empty())
        .collect();
    assert_eq!(placed.len(), 2);
    assert_eq!(placed[0].geometry, placed[1].geometry);
}

#[test]
fn the_hierarchy_survives_a_round_trip() {
    let mut doc = Document::new(CoordinateFrame::GLTF);
    let mut parent = Node::new("arm");
    parent.transform.translation = Vec3::new(1.0, 0.0, 0.0);
    parent.metadata.insert("part_number".into(), "A-113".into());
    let parent = doc.scene.add(parent, None).unwrap();
    let id = doc.add_mesh(primitives::box_mesh::<f64>(Vec3::splat(0.1)).with_name("hand"));
    let mut child = Node::new("hand");
    child.transform.translation = Vec3::new(0.0, 2.0, 0.0);
    child.geometry.push(GeometryRef::Mesh(id));
    doc.scene.add(child, Some(parent)).unwrap();

    let back = round_trip_doc(&doc, false);
    assert_eq!(back.scene.len(), 2);
    let hand = back.scene.find_by_name("hand").unwrap();
    assert_eq!(
        back.scene.nodes[hand].parent,
        back.scene.find_by_name("arm")
    );
    let world = back
        .scene
        .world_transform(hand)
        .transform_point(Vec3::zero());
    assert!(
        (world - Vec3::new(1.0, 2.0, 0.0)).length() < 1e-6,
        "{world:?}"
    );
    let arm = back.scene.find_by_name("arm").unwrap();
    assert_eq!(back.scene.nodes[arm].metadata["part_number"], "A-113");
}

/// A mesh whose primitives use two materials and their own vertex data. A
/// node has one material, so the reader used to give every primitive the
/// first; each group now gets a child node carrying its own.
#[test]
fn each_primitive_keeps_its_own_material() {
    let data = f32_bytes(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
    let json = with_buffer(
        json!({
            "asset": {"version": "2.0"},
            "bufferViews": [{"buffer": 0, "byteLength": 36}],
            "accessors": [
                {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"},
                {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"}
            ],
            "materials": [{"name": "red"}, {"name": "blue"}],
            "meshes": [{"primitives": [
                {"attributes": {"POSITION": 0}, "material": 0},
                {"attributes": {"POSITION": 1}, "material": 1}
            ]}],
            "nodes": [{"name": "part", "mesh": 0}],
            "scenes": [{"nodes": [0]}]
        }),
        &data,
    );
    let doc = read_json(&json).unwrap();
    let materials: Vec<&str> = doc
        .scene
        .nodes
        .iter()
        .filter_map(|n| n.material)
        .filter_map(|m| doc.material(m))
        .map(|m| m.name.as_str())
        .collect();
    assert_eq!(materials, vec!["red", "blue"]);

    // And the writer assigns them back to primitives, which it never did:
    // materials were written but no primitive referred to one.
    let written = write_json(&doc);
    let assigned: Vec<Value> = written["meshes"]
        .as_array()
        .unwrap()
        .iter()
        .flat_map(|m| m["primitives"].as_array().unwrap().clone())
        .map(|p| p["material"].clone())
        .collect();
    assert_eq!(assigned, vec![json!(0), json!(1)]);
}

/// Primitives sharing one vertex set are one surface split by material.
/// Read as separate meshes, each carried a full copy of the shared
/// vertices; read as one mesh with a per-face material, a round trip
/// through the writer — which emits exactly that layout — is exact.
#[test]
fn primitives_sharing_vertices_read_as_one_mesh_with_face_materials() {
    let mut doc = Document::new(CoordinateFrame::GLTF);
    doc.add_material(Material::named("steel"));
    doc.add_material(Material::named("rubber"));
    let mut mesh = primitives::box_mesh::<f64>(Vec3::splat(1.0));
    let faces = mesh.num_faces();
    let tags: Vec<i64> = (0..faces)
        .map(|f| if f < 4 { -1 } else { (f % 2) as i64 })
        .collect();
    mesh.attributes.set(
        names::MATERIAL,
        Domain::Face,
        AttributeData::Int(tags.clone()),
    );
    let vertices = mesh.num_vertices();
    doc.add_mesh_node(mesh, None).unwrap();

    let back = round_trip_doc(&doc, true);
    assert_eq!(back.meshes.len(), 1);
    let mesh = &back.meshes[0];
    assert_eq!(
        mesh.num_vertices(),
        vertices,
        "no vertex copied per primitive"
    );
    let mut read = mesh
        .attributes
        .get(names::MATERIAL)
        .unwrap()
        .data
        .as_ints()
        .unwrap()
        .to_vec();
    // Faces come back grouped by material; the multiset is what must hold.
    let mut expected = tags;
    read.sort();
    expected.sort();
    assert_eq!(
        read, expected,
        "a face with no material must not inherit one"
    );
}

/// Per-corner texture coordinates — every OBJ's UV seams — have no glTF
/// equivalent, and the writer dropped them. They are now kept by splitting
/// each vertex where its corners disagree.
#[test]
fn corner_attributes_are_kept_by_splitting_vertices() {
    let positions = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    ];
    let mut mesh = Mesh::from_triangles(positions, vec![0, 1, 2, 0, 2, 3]);
    // Vertex 0 sits on a seam: (0, 0) in one triangle, (0.5, 0.5) in the other.
    let uv = [
        (0.0, 0.0),
        (1.0, 0.0),
        (1.0, 1.0),
        (0.5, 0.5),
        (1.0, 1.0),
        (0.0, 1.0),
    ];
    mesh.attributes.set(
        names::UV,
        Domain::Corner,
        AttributeData::Vec2(uv.iter().map(|(u, v)| Vec2::new(*u, *v)).collect()),
    );
    let mut doc = Document::new(CoordinateFrame::GLTF);
    doc.add_mesh_node(mesh, None).unwrap();

    let back = round_trip_doc(&doc, true);
    let mesh = &back.meshes[0];
    assert_eq!(
        mesh.num_vertices(),
        5,
        "one vertex split at the seam, the rest shared"
    );
    let read = mesh.attributes.vec2(names::UV).unwrap();
    for (corner, (u, v)) in uv.iter().enumerate() {
        let got = read[mesh.indices[corner] as usize];
        assert!(
            (got - Vec2::new(*u, *v)).length() < 1e-6,
            "corner {corner}: {got:?}"
        );
    }
}

#[test]
fn a_per_face_material_becomes_one_primitive_per_material() {
    let mut doc = Document::new(CoordinateFrame::GLTF);
    doc.add_material(Material::named("steel"));
    doc.add_material(Material::named("rubber"));
    let mut mesh = primitives::box_mesh::<f64>(Vec3::splat(1.0));
    let faces = mesh.num_faces();
    mesh.attributes.set(
        names::MATERIAL,
        Domain::Face,
        AttributeData::Int((0..faces).map(|f| (f % 2) as i64).collect()),
    );
    doc.add_mesh_node(mesh, None).unwrap();

    let written = write_json(&doc);
    let primitives = written["meshes"][0]["primitives"].as_array().unwrap();
    assert_eq!(primitives.len(), 2);
    assert_eq!(primitives[0]["material"], 0);
    assert_eq!(primitives[1]["material"], 1);
    // The two share their vertex data.
    assert_eq!(primitives[0]["attributes"], primitives[1]["attributes"]);
}

#[test]
fn texture_references_alpha_and_extensions_round_trip() {
    let mut doc = cad_document();
    let mut m = Material::named("lamp");
    m.textures
        .insert("base_color".into(), "tex dir/albedo 1.png".into());
    m.textures.insert("normal".into(), "normal.png".into());
    m.emissive = [2.0, 1.0, 0.5];
    m.ior = 1.33;
    m.extras.insert("alpha_mode".into(), "MASK".into());
    m.extras.insert("alpha_cutoff".into(), "0.25".into());
    m.extras.insert("normal_scale".into(), "0.5".into());
    m.extras.insert("vendor".into(), "acme".into());
    doc.add_material(m);

    let written = write_json(&doc);
    assert_eq!(written["images"][0]["uri"], "tex%20dir/albedo%201.png");
    let used = written["extensionsUsed"].as_array().unwrap();
    assert!(used.contains(&json!("KHR_materials_emissive_strength")));
    assert!(used.contains(&json!("KHR_materials_ior")));
    let factor = written["materials"][0]["emissiveFactor"]
        .as_array()
        .unwrap();
    assert!(
        factor.iter().all(|v| v.as_f64().unwrap() <= 1.0),
        "core caps emissive at 1"
    );

    let back = round_trip_doc(&doc, false);
    let m = &back.materials[0];
    assert_eq!(m.textures["base_color"], "tex dir/albedo 1.png");
    assert_eq!(m.textures["normal"], "normal.png");
    assert!((m.emissive[0] - 2.0).abs() < 1e-5, "{:?}", m.emissive);
    assert!((m.ior - 1.33).abs() < 1e-6);
    assert_eq!(m.extras["alpha_mode"], "MASK");
    assert_eq!(m.extras["alpha_cutoff"], "0.25");
    assert_eq!(m.extras["normal_scale"], "0.5");
    assert_eq!(m.extras["vendor"], "acme");
}

#[test]
fn an_embedded_image_is_referenced_not_dropped_and_an_absent_one_is_counted() {
    let json = json!({
        "asset": {"version": "2.0"},
        "images": [{"uri": "data:image/png;base64,AAAA"}, {"name": "empty"}],
        "textures": [{"source": 0}, {"source": 1}],
        "materials": [{"pbrMetallicRoughness": {
            "baseColorTexture": {"index": 0},
            "metallicRoughnessTexture": {"index": 1}
        }}]
    });
    let doc = read_json(&json).unwrap();
    let textures = &doc.materials[0].textures;
    assert_eq!(textures["base_color"], "embedded:0");
    assert!(!textures.contains_key("metallic_roughness"));
    assert!(said(&doc, "does not contain"), "{:?}", doc.provenance);
}

/// An engine attribute `field` travels as glTF's `_field` and comes back as
/// `field`. A foreign `_normal` must not overwrite the real normals.
#[test]
fn application_attributes_round_trip_under_their_own_names() {
    let mut mesh = primitives::box_mesh::<f64>(Vec3::splat(1.0));
    let n = mesh.num_vertices();
    mesh.attributes.set(
        names::FIELD,
        Domain::Vertex,
        AttributeData::Scalar((0..n).map(|i| i as f64).collect()),
    );
    mesh.attributes.set(
        "_normal",
        Domain::Vertex,
        AttributeData::Scalar(vec![7.0; n]),
    );
    let mut doc = Document::new(CoordinateFrame::GLTF);
    doc.add_mesh_node(mesh, None).unwrap();

    let written = write_json(&doc);
    let attributes = &written["meshes"][0]["primitives"][0]["attributes"];
    assert!(attributes.get("_field").is_some(), "{attributes}");

    let back = round_trip_doc(&doc, true);
    let mesh = &back.meshes[0];
    let field = mesh
        .attributes
        .get(names::FIELD)
        .unwrap()
        .data
        .as_scalars()
        .unwrap();
    assert_eq!(field[3], 3.0);
    assert!(mesh.attributes.get(names::NORMAL).is_none());
    assert!(mesh.attributes.get("_normal").is_some());
}

#[test]
fn a_skin_attribute_is_reported_as_unread() {
    let mut data = f32_bytes(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
    data.extend(f32_bytes(&[1.0, 0.0, 0.0, 0.0].repeat(3)));
    let json = with_buffer(
        json!({
            "asset": {"version": "2.0"},
            "bufferViews": [{"buffer": 0, "byteLength": 36}, {"buffer": 0, "byteOffset": 36, "byteLength": 48}],
            "accessors": [
                {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"},
                {"bufferView": 1, "componentType": 5126, "count": 3, "type": "VEC4"}
            ],
            "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "WEIGHTS_0": 1}}]}],
            "nodes": [{"mesh": 0}],
            "scenes": [{"nodes": [0]}]
        }),
        &data,
    );
    let doc = read_json(&json).unwrap();
    assert!(said(&doc, "WEIGHTS_0"), "{:?}", doc.provenance);
}

/// Every top-level array in glTF must hold at least one entry, so writing
/// `"meshes": []` for an empty document produced an invalid file.
#[test]
fn an_empty_document_writes_a_valid_file() {
    let doc = Document::new(CoordinateFrame::GLTF);
    let written = write_json(&doc);
    for key in [
        "nodes",
        "meshes",
        "accessors",
        "bufferViews",
        "buffers",
        "materials",
    ] {
        assert!(written.get(key).is_none(), "`{key}` written empty");
    }
    round_trip_doc(&doc, true);
    round_trip_doc(&doc, false);
}

#[test]
fn percent_decoding_does_not_split_a_character() {
    assert_eq!(percent_decode("a%20b"), "a b");
    // The previous decoder sliced the string at a byte offset inside `é`
    // and panicked.
    assert_eq!(percent_decode("%aé.bin"), "%aé.bin");
    assert_eq!(percent_decode("100%"), "100%");
    assert_eq!(percent_encode("tex dir/é.png"), "tex%20dir/%C3%A9.png");
    assert_eq!(
        percent_decode(&percent_encode("tex dir/é.png")),
        "tex dir/é.png"
    );
}

/// A GLB with one triangle and one image in the binary chunk's second view.
fn glb_with_embedded_image(image: &[u8], mime: Option<&str>, view_length: usize) -> Vec<u8> {
    let mut bin = f32_bytes(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
    bin.extend(f32_bytes(&[0.0, 0.0, 1.0, 0.0, 0.0, 1.0]));
    let image_offset = bin.len();
    bin.extend_from_slice(image);
    pad4(&mut bin);
    let mut image_json = json!({ "bufferView": 2, "name": "label" });
    if let Some(mime) = mime {
        image_json["mimeType"] = json!(mime);
    }
    let json_doc = json!({
        "asset": { "version": "2.0" },
        "scene": 0,
        "scenes": [{ "nodes": [0] }],
        "nodes": [{ "mesh": 0 }],
        "meshes": [{ "primitives": [{
            "attributes": { "POSITION": 0, "TEXCOORD_0": 1 }, "material": 0
        }] }],
        "materials": [{
            "pbrMetallicRoughness": { "baseColorTexture": { "index": 0 } },
            "extensions": { "KHR_materials_unlit": {} }
        }],
        "textures": [{ "source": 0 }],
        "images": [image_json],
        "accessors": [
            { "bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3",
              "min": [0.0, 0.0, 0.0], "max": [1.0, 1.0, 0.0] },
            { "bufferView": 1, "componentType": 5126, "count": 3, "type": "VEC2" }
        ],
        "bufferViews": [
            { "buffer": 0, "byteOffset": 0, "byteLength": 36 },
            { "buffer": 0, "byteOffset": 36, "byteLength": 24 },
            { "buffer": 0, "byteOffset": image_offset, "byteLength": view_length }
        ],
        "buffers": [{ "byteLength": bin.len() }],
        "extensionsUsed": ["KHR_materials_unlit"]
    });
    let mut json_bytes = json_doc.to_string().into_bytes();
    while !json_bytes.len().is_multiple_of(4) {
        json_bytes.push(b' ');
    }
    let total = 12 + 8 + json_bytes.len() + 8 + bin.len();
    let mut out = Vec::new();
    out.extend_from_slice(b"glTF");
    out.extend_from_slice(&2u32.to_le_bytes());
    out.extend_from_slice(&(total as u32).to_le_bytes());
    out.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
    out.extend_from_slice(&CHUNK_JSON.to_le_bytes());
    out.extend_from_slice(&json_bytes);
    out.extend_from_slice(&(bin.len() as u32).to_le_bytes());
    out.extend_from_slice(&CHUNK_BIN.to_le_bytes());
    out.extend_from_slice(&bin);
    out
}

#[test]
fn a_glb_image_in_a_buffer_view_is_exposed_as_encoded_bytes() {
    let png = b"\x89PNG\r\n\x1a\nnot really a png";
    let glb = glb_with_embedded_image(png, Some("image/png"), png.len());
    let (doc, images) = GltfImporter::glb()
        .read_with_images(&glb, &ImportContext::default())
        .unwrap();
    assert_eq!(images.len(), 1);
    let image = images[0].as_ref().unwrap();
    assert_eq!(image.bytes, png);
    assert_eq!(image.mime_type, "image/png");
    assert_eq!(image.name.as_deref(), Some("label"));
    assert_eq!(
        doc.materials[0]
            .textures
            .get("base_color")
            .map(String::as_str),
        Some("embedded:0")
    );
    assert_eq!(parse_embedded_reference("embedded:0"), Some(0));
    // Embedded images are no longer reported as lost.
    assert!(!said(&doc, "embedded in the file"));
}

#[test]
fn an_image_without_a_mime_type_is_sniffed_from_its_bytes() {
    let glb = glb_with_embedded_image(&[0xFF, 0xD8, 0xFF, 0xE0, 1, 2, 3], None, 7);
    let (_, images) = GltfImporter::glb()
        .read_with_images(&glb, &ImportContext::default())
        .unwrap();
    assert_eq!(images[0].as_ref().unwrap().mime_type, "image/jpeg");
}

#[test]
fn a_data_uri_image_is_exposed_and_a_file_uri_image_is_not() {
    let png = b"\x89PNGdata";
    let value = json!({
        "asset": { "version": "2.0" },
        "materials": [{
            "pbrMetallicRoughness": {
                "baseColorTexture": { "index": 0 },
                "metallicRoughnessTexture": { "index": 1 }
            }
        }],
        "textures": [{ "source": 0 }, { "source": 1 }],
        "images": [
            { "uri": format!("data:image/png;base64,{}", encode_base64(png)) },
            { "uri": "maps/mr.png" }
        ]
    });
    let (doc, images) = GltfImporter::json()
        .read_with_images(value.to_string().as_bytes(), &ImportContext::default())
        .unwrap();
    assert_eq!(images[0].as_ref().unwrap().bytes, png);
    assert_eq!(images[0].as_ref().unwrap().mime_type, "image/png");
    assert!(images[1].is_none());
    let textures = &doc.materials[0].textures;
    assert_eq!(textures["base_color"], "embedded:0");
    assert_eq!(textures["metallic_roughness"], "maps/mr.png");
}

#[test]
fn a_percent_encoded_data_uri_keeps_its_binary_bytes() {
    let value = json!({
        "asset": { "version": "2.0" },
        "images": [{ "uri": "data:image/png,%89PNG%0D%0A%1A%0A%FF%00" }]
    });
    let (_, images) = GltfImporter::json()
        .read_with_images(value.to_string().as_bytes(), &ImportContext::default())
        .unwrap();
    assert_eq!(
        images[0].as_ref().unwrap().bytes,
        b"\x89PNG\r\n\x1a\n\xff\x00"
    );
}

#[test]
fn images_aliasing_one_view_cannot_multiply_the_copy() {
    // Three images name the same view, which fills the whole buffer: the
    // first is copied, the rest would exceed the buffers' total size.
    let bin = b"\x89PNG\r\n\x1a\nabcdefgh";
    let value = json!({
        "asset": { "version": "2.0" },
        "buffers": [{
            "byteLength": bin.len(),
            "uri": format!("data:application/octet-stream;base64,{}", encode_base64(bin))
        }],
        "bufferViews": [{ "buffer": 0, "byteLength": bin.len() }],
        "images": [
            { "bufferView": 0, "mimeType": "image/png" },
            { "bufferView": 0, "mimeType": "image/png" },
            { "bufferView": 0, "mimeType": "image/png" }
        ]
    });
    let (_, images) = GltfImporter::json()
        .read_with_images(value.to_string().as_bytes(), &ImportContext::default())
        .unwrap();
    assert_eq!(images[0].as_ref().unwrap().bytes, bin);
    assert!(images[1].is_none() && images[2].is_none());
}

#[test]
fn an_image_view_past_the_buffer_is_not_exposed() {
    // The view claims far more bytes than the buffer holds.
    let glb = glb_with_embedded_image(b"\x89PNG....", Some("image/png"), 9999);
    if let Ok((_, images)) = GltfImporter::glb().read_with_images(&glb, &ImportContext::default()) {
        assert!(images[0].is_none());
    }
}

#[test]
fn khr_materials_unlit_sets_the_unlit_extra_and_survives_a_round_trip() {
    let value = json!({
        "asset": { "version": "2.0" },
        "materials": [
            { "extensions": { "KHR_materials_unlit": {} } },
            { "name": "lit" }
        ],
        "extensionsUsed": ["KHR_materials_unlit"]
    });
    let doc = read_json(&value).unwrap();
    assert_eq!(
        doc.materials[0].extras.get("unlit").map(String::as_str),
        Some("true")
    );
    assert!(!doc.materials[1].extras.contains_key("unlit"));
    assert!(!said(&doc, "KHR_materials_unlit"));

    let written = write_json(&doc);
    assert!(written["materials"][0]["extensions"]["KHR_materials_unlit"].is_object());
    assert!(written["materials"][1]["extensions"]["KHR_materials_unlit"].is_null());
    assert!(
        written["extensionsUsed"]
            .as_array()
            .unwrap()
            .iter()
            .any(|e| e == "KHR_materials_unlit")
    );
    // Not duplicated as a free-form extra.
    assert!(written["materials"][0]["extras"]["unlit"].is_null());
}

#[test]
fn factors_a_material_leaves_out_take_the_gltf_defaults() {
    // The specification's defaults are 1 for the base colour, metallic and
    // roughness factors; the engine's own Material defaults must not leak in.
    let value = json!({
        "asset": { "version": "2.0" },
        "materials": [
            { "name": "bare" },
            { "name": "partial", "pbrMetallicRoughness": { "metallicFactor": 0.25 } }
        ]
    });
    let doc = read_json(&value).unwrap();
    let bare = &doc.materials[0];
    assert_eq!(bare.base_color, [1.0; 4]);
    assert_eq!((bare.metallic, bare.roughness), (1.0, 1.0));
    let partial = &doc.materials[1];
    assert_eq!(partial.base_color, [1.0; 4]);
    assert_eq!((partial.metallic, partial.roughness), (0.25, 1.0));
}

#[test]
fn a_translucent_material_with_no_mode_is_written_blended_and_opaque_stays_opaque() {
    // A STEP or 3MF colour with alpha below 1 names no mode: glTF's default,
    // OPAQUE, would drop the alpha, so it is written as BLEND.
    let mut doc = Document::new(CoordinateFrame::GLTF);
    doc.add_mesh_node(primitives::box_quads::<f64>(Vec3::splat(1.0)), None)
        .unwrap();
    let mut glass = iron_geom::scene::Material::named("glass");
    glass.base_color = [1.0, 1.0, 1.0, 0.4];
    doc.add_material(glass);
    let written = write_json(&doc);
    assert_eq!(written["materials"][0]["alphaMode"], "BLEND");

    // A glTF file that says OPAQUE over an alpha below 1 is read and written so.
    let value = json!({
        "asset": { "version": "2.0" },
        "materials": [{ "pbrMetallicRoughness": { "baseColorFactor": [1, 1, 1, 0.4] } }]
    });
    let doc = read_json(&value).unwrap();
    assert_eq!(
        doc.materials[0]
            .extras
            .get("alpha_mode")
            .map(String::as_str),
        Some("OPAQUE")
    );
    assert!(write_json(&doc)["materials"][0]["alphaMode"].is_null());
}

#[test]
fn khr_texture_transform_is_kept_and_written_back() {
    let transform = json!({ "offset": [0.5, 0.25], "rotation": 1.5, "scale": [2.0, 3.0] });
    let value = json!({
        "asset": { "version": "2.0" },
        "extensionsUsed": ["KHR_texture_transform"],
        "images": [{ "uri": "wood.png" }],
        "textures": [{ "source": 0 }],
        "materials": [{
            "pbrMetallicRoughness": {
                "baseColorTexture": {
                    "index": 0,
                    "extensions": { "KHR_texture_transform": transform.clone() }
                }
            }
        }]
    });
    let doc = read_json(&value).unwrap();
    let kept = doc.materials[0].extras.get("base_color_transform").unwrap();
    assert_eq!(serde_json::from_str::<Value>(kept).unwrap(), transform);
    // Supported now, so not reported as an extension that was ignored.
    assert!(!said(&doc, "KHR_texture_transform"));

    let written = write_json(&doc);
    let info = &written["materials"][0]["pbrMetallicRoughness"]["baseColorTexture"];
    assert_eq!(info["extensions"]["KHR_texture_transform"], transform);
    assert!(
        written["extensionsUsed"]
            .as_array()
            .unwrap()
            .iter()
            .any(|e| e == "KHR_texture_transform")
    );
    // Interpreted, so not repeated as a free-form extra.
    assert!(written["materials"][0]["extras"]["base_color_transform"].is_null());
}

#[test]
fn a_real_asset_with_embedded_textures_exposes_them() {
    // The igv repository's reference data; skipped where it is not checked out.
    let Ok(dir) = std::env::var("IGV_F3D_DATA") else {
        return;
    };
    let path = std::path::Path::new(&dir).join("WaterBottle.glb");
    let Ok(bytes) = std::fs::read(&path) else {
        return;
    };
    let (doc, images) = GltfImporter::glb()
        .read_with_images(&bytes, &ImportContext::default())
        .unwrap();
    assert!(images.iter().flatten().count() >= 4);
    for image in images.iter().flatten() {
        let known = ["image/png", "image/jpeg"].contains(&image.mime_type.as_str());
        assert!(known, "{}", image.mime_type);
        let magic = image.bytes.starts_with(&[0x89, b'P', b'N', b'G'])
            || image.bytes.starts_with(&[0xFF, 0xD8]);
        assert!(magic);
    }
    assert!(
        doc.materials[0]
            .textures
            .values()
            .all(|t| parse_embedded_reference(t).is_some())
    );
    assert!(doc.materials[0].textures.contains_key("base_color"));
}
