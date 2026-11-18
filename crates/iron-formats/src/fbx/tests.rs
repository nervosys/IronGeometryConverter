//! Tests for the FBX reader.
//!
//! Binary files are built here, with a small writer, rather than checked in:
//! the writer can produce both record layouts (32-bit offsets before FBX 7.5,
//! 64-bit from it) and both array encodings, and the files can be as small as
//! the case needs.

use super::FbxImporter;
use super::parse::{self, Prop};
use crate::registry::{ImportContext, Importer};
use iron_codec::deflate::{Level, zlib_compress};
use iron_core::{CoordinateFrame, LengthUnit, Vec3};
use iron_geom::attribute::{AttributeData, Domain, names};
use iron_geom::{Document, GeometryRef};

// ---------------------------------------------------------------------------
// A writer for binary FBX
// ---------------------------------------------------------------------------

#[derive(Clone)]
enum P {
    Y(i16),
    C(u8),
    I(i32),
    L(i64),
    F(f32),
    D(f64),
    S(String),
    R(Vec<u8>),
    Dv(Vec<f64>),
    Fv(Vec<f32>),
    Iv(Vec<i32>),
    Lv(Vec<i64>),
    /// An array with a hand-written header, for the corrupt cases.
    Array {
        tag: u8,
        count: u32,
        encoding: u32,
        data: Vec<u8>,
    },
}

fn s(text: &str) -> P {
    P::S(text.to_string())
}

#[derive(Clone)]
struct N {
    name: String,
    props: Vec<P>,
    kids: Vec<N>,
}

fn n(name: &str, props: Vec<P>, kids: Vec<N>) -> N {
    N {
        name: name.to_string(),
        props,
        kids,
    }
}

#[derive(Clone, Copy)]
struct Layout {
    version: u32,
    compress: bool,
}

fn array_bytes(out: &mut Vec<u8>, tag: u8, raw: &[u8], count: usize, layout: Layout) {
    out.push(tag);
    out.extend((count as u32).to_le_bytes());
    if layout.compress {
        let packed = zlib_compress(raw, Level::DEFAULT);
        out.extend(1u32.to_le_bytes());
        out.extend((packed.len() as u32).to_le_bytes());
        out.extend(packed);
    } else {
        out.extend(0u32.to_le_bytes());
        out.extend((raw.len() as u32).to_le_bytes());
        out.extend(raw);
    }
}

fn write_prop(out: &mut Vec<u8>, p: &P, layout: Layout) {
    match p {
        P::Y(v) => {
            out.push(b'Y');
            out.extend(v.to_le_bytes());
        }
        P::C(v) => {
            out.push(b'C');
            out.push(*v);
        }
        P::I(v) => {
            out.push(b'I');
            out.extend(v.to_le_bytes());
        }
        P::L(v) => {
            out.push(b'L');
            out.extend(v.to_le_bytes());
        }
        P::F(v) => {
            out.push(b'F');
            out.extend(v.to_le_bytes());
        }
        P::D(v) => {
            out.push(b'D');
            out.extend(v.to_le_bytes());
        }
        P::S(v) => {
            out.push(b'S');
            out.extend((v.len() as u32).to_le_bytes());
            out.extend(v.as_bytes());
        }
        P::R(v) => {
            out.push(b'R');
            out.extend((v.len() as u32).to_le_bytes());
            out.extend(v);
        }
        P::Dv(v) => {
            let raw: Vec<u8> = v.iter().flat_map(|x| x.to_le_bytes()).collect();
            array_bytes(out, b'd', &raw, v.len(), layout);
        }
        P::Fv(v) => {
            let raw: Vec<u8> = v.iter().flat_map(|x| x.to_le_bytes()).collect();
            array_bytes(out, b'f', &raw, v.len(), layout);
        }
        P::Iv(v) => {
            let raw: Vec<u8> = v.iter().flat_map(|x| x.to_le_bytes()).collect();
            array_bytes(out, b'i', &raw, v.len(), layout);
        }
        P::Lv(v) => {
            let raw: Vec<u8> = v.iter().flat_map(|x| x.to_le_bytes()).collect();
            array_bytes(out, b'l', &raw, v.len(), layout);
        }
        P::Array {
            tag,
            count,
            encoding,
            data,
        } => {
            out.push(*tag);
            out.extend(count.to_le_bytes());
            out.extend(encoding.to_le_bytes());
            out.extend((data.len() as u32).to_le_bytes());
            out.extend(data);
        }
    }
}

fn write_node(out: &mut Vec<u8>, node: &N, layout: Layout) {
    let wide = layout.version >= 7500;
    let start = out.len();
    out.extend(vec![0u8; if wide { 24 } else { 12 }]);
    out.push(node.name.len() as u8);
    out.extend(node.name.as_bytes());
    let props_at = out.len();
    for p in &node.props {
        write_prop(out, p, layout);
    }
    let list_len = out.len() - props_at;
    for kid in &node.kids {
        write_node(out, kid, layout);
    }
    if !node.kids.is_empty() {
        out.extend(vec![0u8; if wide { 25 } else { 13 }]);
    }
    let end = out.len();
    if wide {
        out[start..start + 8].copy_from_slice(&(end as u64).to_le_bytes());
        out[start + 8..start + 16].copy_from_slice(&(node.props.len() as u64).to_le_bytes());
        out[start + 16..start + 24].copy_from_slice(&(list_len as u64).to_le_bytes());
    } else {
        out[start..start + 4].copy_from_slice(&(end as u32).to_le_bytes());
        out[start + 4..start + 8].copy_from_slice(&(node.props.len() as u32).to_le_bytes());
        out[start + 8..start + 12].copy_from_slice(&(list_len as u32).to_le_bytes());
    }
}

fn write_binary(roots: &[N], layout: Layout) -> Vec<u8> {
    let mut out = b"Kaydara FBX Binary  \0\x1a\0".to_vec();
    out.extend(layout.version.to_le_bytes());
    for r in roots {
        write_node(&mut out, r, layout);
    }
    out.extend(vec![0u8; if layout.version >= 7500 { 25 } else { 13 }]);
    out.extend([0u8; 16]);
    out
}

// ---------------------------------------------------------------------------
// Scene fragments
// ---------------------------------------------------------------------------

fn p70(entries: Vec<(&str, &str, Vec<P>)>) -> N {
    n(
        "Properties70",
        vec![],
        entries
            .into_iter()
            .map(|(name, kind, values)| {
                let mut props = vec![s(name), s(kind), s(""), s("")];
                props.extend(values);
                n("P", props, vec![])
            })
            .collect(),
    )
}

fn vec3_prop(name: &str, v: [f64; 3]) -> (&str, &str, Vec<P>) {
    (name, "Vector3D", vec![P::D(v[0]), P::D(v[1]), P::D(v[2])])
}

fn model(id: i64, name: &str, sub: &str, props: Vec<(&str, &str, Vec<P>)>) -> N {
    n(
        "Model",
        vec![P::L(id), P::S(format!("{name}\0\x01Model")), s(sub)],
        vec![n("Version", vec![P::I(232)], vec![]), p70(props)],
    )
}

fn geometry(id: i64, name: &str, vertices: Vec<f64>, indices: Vec<i32>, layers: Vec<N>) -> N {
    let mut kids = vec![
        n("Vertices", vec![P::Dv(vertices)], vec![]),
        n("PolygonVertexIndex", vec![P::Iv(indices)], vec![]),
    ];
    kids.extend(layers);
    n(
        "Geometry",
        vec![P::L(id), P::S(format!("{name}\0\x01Geometry")), s("Mesh")],
        kids,
    )
}

fn material(id: i64, name: &str, props: Vec<(&str, &str, Vec<P>)>) -> N {
    n(
        "Material",
        vec![P::L(id), P::S(format!("{name}\0\x01Material")), s("")],
        vec![n("ShadingModel", vec![s("phong")], vec![]), p70(props)],
    )
}

fn texture(id: i64, name: &str, relative: &str) -> N {
    n(
        "Texture",
        vec![P::L(id), P::S(format!("{name}\0\x01Texture")), s("")],
        vec![n("RelativeFilename", vec![s(relative)], vec![])],
    )
}

fn oo(src: i64, dst: i64) -> N {
    n("C", vec![s("OO"), P::L(src), P::L(dst)], vec![])
}

fn op(src: i64, dst: i64, property: &str) -> N {
    n(
        "C",
        vec![s("OP"), P::L(src), P::L(dst), s(property)],
        vec![],
    )
}

fn layer(
    kind: &str,
    index: i32,
    mapping: &str,
    reference: &str,
    data: (&str, P),
    indices: Option<(&str, Vec<i32>)>,
) -> N {
    let mut kids = vec![
        n("Version", vec![P::I(101)], vec![]),
        n("Name", vec![s("")], vec![]),
        n("MappingInformationType", vec![s(mapping)], vec![]),
        n("ReferenceInformationType", vec![s(reference)], vec![]),
        n(data.0, vec![data.1], vec![]),
    ];
    if let Some((name, values)) = indices {
        kids.push(n(name, vec![P::Iv(values)], vec![]));
    }
    n(kind, vec![P::I(index)], kids)
}

fn global_settings(up: i32, up_sign: i32, front: i32, front_sign: i32, unit: f64) -> N {
    n(
        "GlobalSettings",
        vec![],
        vec![p70(vec![
            ("UpAxis", "int", vec![P::I(up)]),
            ("UpAxisSign", "int", vec![P::I(up_sign)]),
            ("FrontAxis", "int", vec![P::I(front)]),
            ("FrontAxisSign", "int", vec![P::I(front_sign)]),
            ("CoordAxis", "int", vec![P::I(0)]),
            ("CoordAxisSign", "int", vec![P::I(1)]),
            ("UnitScaleFactor", "double", vec![P::D(unit)]),
        ])],
    )
}

fn file(version: u32, settings: N, objects: Vec<N>, connections: Vec<N>) -> Vec<N> {
    vec![
        n(
            "FBXHeaderExtension",
            vec![],
            vec![n("FBXVersion", vec![P::I(version as i32)], vec![])],
        ),
        settings,
        n("Objects", vec![], objects),
        n("Connections", vec![], connections),
    ]
}

/// Corners of the unit cube, and its six quads.
fn cube() -> (Vec<f64>, Vec<i32>) {
    let vertices = vec![
        -1.0, -1.0, -1.0, 1.0, -1.0, -1.0, 1.0, 1.0, -1.0, -1.0, 1.0, -1.0, -1.0, -1.0, 1.0, 1.0,
        -1.0, 1.0, 1.0, 1.0, 1.0, -1.0, 1.0, 1.0,
    ];
    let quads = [
        [0, 3, 2, 1],
        [4, 5, 6, 7],
        [0, 1, 5, 4],
        [2, 3, 7, 6],
        [0, 4, 7, 3],
        [1, 2, 6, 5],
    ];
    let mut indices = Vec::new();
    for q in quads {
        indices.extend([q[0], q[1], q[2], !q[3]]);
    }
    (vertices, indices)
}

fn cube_file(version: u32) -> Vec<N> {
    let (v, i) = cube();
    file(
        version,
        global_settings(1, 1, 2, 1, 1.0),
        vec![
            geometry(10, "Cube", v, i, vec![]),
            model(20, "Cube", "Mesh", vec![]),
        ],
        vec![oo(10, 20), oo(20, 0)],
    )
}

fn read(bytes: &[u8]) -> iron_core::Result<Document<f64>> {
    FbxImporter.read(bytes, &ImportContext::default())
}

fn read_nodes(roots: &[N]) -> Document<f64> {
    let bytes = write_binary(
        roots,
        Layout {
            version: 7400,
            compress: false,
        },
    );
    read(&bytes).expect("a well-formed file reads")
}

fn world_point(doc: &Document<f64>, node: usize, p: [f64; 3]) -> Vec3<f64> {
    doc.scene
        .world_transform(node)
        .transform_point(Vec3::new(p[0], p[1], p[2]))
}

fn near(a: Vec3<f64>, b: [f64; 3]) {
    let d = (a - Vec3::new(b[0], b[1], b[2])).length();
    assert!(d < 1e-9, "{a:?} is not {b:?}");
}

// ---------------------------------------------------------------------------
// The container
// ---------------------------------------------------------------------------

#[test]
fn a_cube_reads_in_every_record_layout_and_array_encoding() {
    let mut reference: Option<Document<f64>> = None;
    for version in [7400, 7500] {
        for compress in [false, true] {
            let bytes = write_binary(&cube_file(version), Layout { version, compress });
            let doc = read(&bytes).unwrap_or_else(|e| panic!("{version} {compress}: {e}"));
            let stats = doc.statistics();
            assert_eq!(stats.vertices, 8, "{version} {compress}");
            assert_eq!(stats.faces, 12, "six quads are twelve triangles");
            assert_eq!(stats.nodes, 1);
            doc.validate().unwrap();
            match &reference {
                None => reference = Some(doc),
                Some(first) => {
                    assert_eq!(first.meshes[0].positions, doc.meshes[0].positions);
                    assert_eq!(first.meshes[0].indices, doc.meshes[0].indices);
                }
            }
        }
    }
}

#[test]
fn every_scalar_and_array_type_is_read() {
    let roots = vec![n(
        "Everything",
        vec![
            P::Y(-2),
            P::C(7),
            P::I(-70000),
            P::L(1 << 40),
            P::F(1.5),
            P::D(-2.25),
            s("text"),
            P::R(vec![1, 2, 3]),
            P::Dv(vec![1.0, 2.0]),
            P::Fv(vec![0.5, 0.25]),
            P::Iv(vec![-1, 2]),
            P::Lv(vec![1 << 40, -3]),
        ],
        vec![],
    )];
    for compress in [false, true] {
        let bytes = write_binary(
            &roots,
            Layout {
                version: 7400,
                compress,
            },
        );
        let tree = parse::parse(&bytes).unwrap();
        assert!(tree.binary);
        assert_eq!(tree.version, 7400);
        assert_eq!(
            tree.nodes[0].props,
            vec![
                Prop::Int(-2),
                Prop::Int(7),
                Prop::Int(-70000),
                Prop::Int(1 << 40),
                Prop::Float(1.5),
                Prop::Float(-2.25),
                Prop::Str("text".into()),
                Prop::Raw(vec![1, 2, 3]),
                Prop::Floats(vec![1.0, 2.0]),
                Prop::Floats(vec![0.5, 0.25]),
                Prop::Ints(vec![-1, 2]),
                Prop::Ints(vec![1 << 40, -3]),
            ]
        );
    }
}

#[test]
fn an_ascii_cube_reads_like_the_binary_one() {
    let text = r#"; FBX 7.4.0 project file
; ------------------------------------------------
FBXHeaderExtension:  {
	FBXHeaderVersion: 1003
	FBXVersion: 7400
	Creator: "hand written"
}
GlobalSettings:  {
	Version: 1000
	Properties70:  {
		P: "UpAxis", "int", "Integer", "",1
		P: "UpAxisSign", "int", "Integer", "",1
		P: "FrontAxis", "int", "Integer", "",2
		P: "FrontAxisSign", "int", "Integer", "",1
		P: "CoordAxis", "int", "Integer", "",0
		P: "CoordAxisSign", "int", "Integer", "",1
		P: "UnitScaleFactor", "double", "Number", "",100
	}
}
Definitions:  {
	Version: 100
	Count: 2
	ObjectType: "Model" {
		Count: 1
		PropertyTemplate: "FbxNode" {
			Properties70:  {
				P: "Lcl Translation", "Lcl Translation", "", "A",0,0,0
			}
		}
	}
}
Objects:  {
	Geometry: 10, "Geometry::Cube", "Mesh" {
		Vertices: *24 {
			a: -1,-1,-1,1,-1,-1,1,1,-1,-1,1,-1,-1,-1,1,1,-1,1,1,1,1,-1,1,1
		}
		PolygonVertexIndex: *24 {
			a: 0,3,2,-2,4,5,6,-8,0,1,5,-5,2,3,7,-7,0,4,7,-4,1,2,6,-6
		}
	}
	Model: 20, "Model::Cube", "Mesh" {
		Version: 232
		Properties70:  {
			P: "Lcl Translation", "Lcl Translation", "", "A",5,0,0
		}
	}
}
Connections:  {
	C: "OO",10,20
	C: "OO",20,0
}
"#;
    let doc = read(text.as_bytes()).unwrap();
    let stats = doc.statistics();
    assert_eq!((stats.vertices, stats.faces, stats.nodes), (8, 12, 1));
    // The unit is 100 cm, a metre; the template's translation was overridden.
    assert_eq!(doc.frame.unit, LengthUnit::Metre);
    near(world_point(&doc, 0, [0.0, 0.0, 0.0]), [5.0, 0.0, 0.0]);
    assert_eq!(
        doc.metadata.get("fbx_version").map(String::as_str),
        Some("7400")
    );
    assert_eq!(
        doc.metadata.get("creator").map(String::as_str),
        Some("hand written")
    );
    doc.validate().unwrap();
}

#[test]
fn ascii_comments_empty_arrays_and_bare_words_are_tolerated() {
    let text = "; FBX 7.3.0 project file\nObjects:  {\n; a comment\n Thing: 1, T, 2.5e1, -3 {\n  Empty: *0 {\n   a: \n  }\n  Edges: *3 {\n a: 1,2,\n 3\n }\n }\n}\n";
    let tree = parse::parse(text.as_bytes()).unwrap();
    assert_eq!(tree.version, 7300);
    let thing = &tree.nodes[0].children[0];
    assert_eq!(
        thing.props,
        vec![
            Prop::Int(1),
            Prop::Str("T".into()),
            Prop::Float(25.0),
            Prop::Int(-3)
        ]
    );
    assert_eq!(
        thing.child("Empty").unwrap().props,
        vec![Prop::Ints(vec![])]
    );
    assert_eq!(
        thing.child("Edges").unwrap().props,
        vec![Prop::Ints(vec![1, 2, 3])]
    );
}

#[test]
fn fbx_6_is_refused_with_a_reason() {
    let bytes = write_binary(
        &cube_file(6100),
        Layout {
            version: 6100,
            compress: false,
        },
    );
    let err = read(&bytes).unwrap_err().to_string();
    assert!(err.contains("6.1") && err.contains("7"), "{err}");
}

#[test]
fn a_file_without_objects_is_an_error() {
    let bytes = write_binary(
        &[global_settings(1, 1, 2, 1, 1.0)],
        Layout {
            version: 7400,
            compress: false,
        },
    );
    assert!(read(&bytes).unwrap_err().to_string().contains("Objects"));
}

// ---------------------------------------------------------------------------
// Hostile input
// ---------------------------------------------------------------------------

#[test]
fn every_truncation_of_a_file_is_handled_without_panicking() {
    for version in [7400, 7500] {
        let bytes = write_binary(
            &cube_file(version),
            Layout {
                version,
                compress: true,
            },
        );
        let mut errors = 0;
        for cut in 0..bytes.len() {
            if read(&bytes[..cut]).is_err() {
                errors += 1;
            }
        }
        assert!(errors > bytes.len() / 2, "most prefixes are not files");
    }
}

#[test]
fn flipping_any_byte_never_panics() {
    for version in [7400, 7500] {
        for compress in [false, true] {
            let bytes = write_binary(&cube_file(version), Layout { version, compress });
            for i in 0..bytes.len() {
                for mask in [0xffu8, 0x01, 0x80] {
                    let mut broken = bytes.clone();
                    broken[i] ^= mask;
                    let _ = read(&broken);
                }
            }
        }
    }
}

#[test]
fn ascii_truncations_and_garbage_never_panic() {
    let text = "; FBX 7.4.0 project file\nObjects:  {\n\tGeometry: 10, \"Geometry::Cube\", \"Mesh\" {\n\t\tVertices: *3 {\n\t\t\ta: 0,0,0\n\t\t}\n\t}\n}\nConnections:  {\n\tC: \"OO\",10,0\n}\n";
    for cut in 0..text.len() {
        let _ = read(&text.as_bytes()[..cut]);
    }
    for garbage in [
        "",
        "{{{{",
        "}",
        ":",
        "a: *99999999999 { a: 1,2",
        "\"unclosed",
        "Objects: {",
    ] {
        let _ = read(garbage.as_bytes());
    }
}

#[test]
fn an_absurd_array_length_is_refused_before_anything_is_reserved() {
    // 4 billion doubles, with no bytes behind them.
    for (encoding, data) in [(0u32, vec![]), (1u32, vec![0x78, 0x9c, 3, 0, 0, 0, 0, 1])] {
        let roots = vec![n(
            "Bomb",
            vec![P::Array {
                tag: b'd',
                count: u32::MAX,
                encoding,
                data,
            }],
            vec![],
        )];
        let bytes = write_binary(
            &roots,
            Layout {
                version: 7400,
                compress: false,
            },
        );
        let err = parse::parse(&bytes).unwrap_err().to_string();
        assert!(err.contains("fbx"), "{err}");
    }
}

#[test]
fn a_compressed_array_must_inflate_to_exactly_its_declared_size() {
    let raw: Vec<u8> = (0..20u32)
        .flat_map(|v| f64::from(v).to_le_bytes())
        .collect();
    let packed = zlib_compress(&raw, Level::DEFAULT);
    // Declared 10 doubles, but the stream holds 20.
    let roots = vec![n(
        "Liar",
        vec![P::Array {
            tag: b'd',
            count: 10,
            encoding: 1,
            data: packed,
        }],
        vec![],
    )];
    let bytes = write_binary(
        &roots,
        Layout {
            version: 7400,
            compress: false,
        },
    );
    assert!(parse::parse(&bytes).is_err());
}

#[test]
fn a_raw_array_must_be_exactly_the_bytes_it_declares() {
    let roots = vec![n(
        "Short",
        vec![P::Array {
            tag: b'i',
            count: 4,
            encoding: 0,
            data: vec![0; 8],
        }],
        vec![],
    )];
    let bytes = write_binary(
        &roots,
        Layout {
            version: 7400,
            compress: false,
        },
    );
    assert!(parse::parse(&bytes).is_err());
}

#[test]
fn nesting_past_the_limit_is_refused_in_both_containers() {
    let mut node = n("Leaf", vec![], vec![]);
    for _ in 0..(parse::MAX_DEPTH + 10) {
        node = n("Deeper", vec![], vec![node]);
    }
    for version in [7400, 7500] {
        let bytes = write_binary(
            std::slice::from_ref(&node),
            Layout {
                version,
                compress: false,
            },
        );
        assert!(
            parse::parse(&bytes)
                .unwrap_err()
                .to_string()
                .contains("deeper")
        );
    }

    let ascii = "A: {".repeat(100_000);
    assert!(parse::parse(ascii.as_bytes()).is_err());
}

#[test]
fn a_property_count_larger_than_the_list_is_refused() {
    let mut bytes = write_binary(
        &[n("Thing", vec![P::I(1)], vec![])],
        Layout {
            version: 7400,
            compress: false,
        },
    );
    // The first record's property count, at offset 27 + 4.
    bytes[31..35].copy_from_slice(&u32::MAX.to_le_bytes());
    assert!(parse::parse(&bytes).is_err());
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

#[test]
fn polygons_are_fan_triangulated_with_their_corner_data() {
    // A pentagon, then a triangle, then a two-corner "polygon" that is dropped.
    let vertices = vec![
        0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 2.0, 1.0, 0.0, 1.0, 2.0, 0.0, 0.0, 1.0, 0.0, 5.0, 0.0, 0.0,
        6.0, 0.0, 0.0,
    ];
    let indices = vec![0, 1, 2, 3, !4, 4, 5, !6, 0, !1];
    // One UV per polygon corner, whose value is the corner's position in the list.
    let uv: Vec<f64> = (0..10).flat_map(|c| [f64::from(c), 0.0]).collect();
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![
            geometry(
                10,
                "Poly",
                vertices,
                indices,
                vec![layer(
                    "LayerElementUV",
                    0,
                    "ByPolygonVertex",
                    "Direct",
                    ("UV", P::Dv(uv)),
                    None,
                )],
            ),
            model(20, "Poly", "Mesh", vec![]),
        ],
        vec![oo(10, 20), oo(20, 0)],
    ));
    let mesh = &doc.meshes[0];
    assert_eq!(
        mesh.indices,
        vec![0, 1, 2, 0, 2, 3, 0, 3, 4, 4, 5, 6],
        "a fan from each polygon's first corner"
    );
    let uvs = mesh.attributes.get(names::UV).unwrap();
    assert_eq!(uvs.domain, Domain::Corner);
    let u: Vec<f64> = uvs.data.as_vec2().unwrap().iter().map(|v| v.x()).collect();
    assert_eq!(
        u,
        vec![0.0, 1.0, 2.0, 0.0, 2.0, 3.0, 0.0, 3.0, 4.0, 5.0, 6.0, 7.0],
        "corner data follows the fan"
    );
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("1 polygon(s) dropped")),
        "{:?}",
        doc.provenance
    );
    doc.validate().unwrap();
}

#[test]
fn mapping_and_reference_modes_land_in_the_right_domains() {
    // Two triangles sharing an edge: vertices 0 1 2 and 2 1 3.
    let vertices = vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0];
    let indices = vec![0, 1, !2, 2, 1, !3];
    let layers = vec![
        // By polygon vertex, indexed: six corners from two distinct normals.
        layer(
            "LayerElementNormal",
            0,
            "ByPolygonVertex",
            "IndexToDirect",
            ("Normals", P::Dv(vec![0.0, 0.0, 1.0, 0.0, 0.0, -1.0])),
            Some(("NormalsIndex", vec![0, 0, 0, 1, 1, 1])),
        ),
        // By vertex, direct: one per vertex.
        layer(
            "LayerElementColor",
            0,
            "ByVertice",
            "Direct",
            (
                "Colors",
                P::Dv(vec![
                    1.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 0.0, 0.5,
                ]),
            ),
            None,
        ),
        // By polygon, direct, a second UV set.
        layer(
            "LayerElementUV",
            1,
            "ByPolygon",
            "Direct",
            ("UV", P::Dv(vec![0.25, 0.5, 0.75, 1.0])),
            None,
        ),
        // All the same, indexed.
        layer(
            "LayerElementUV",
            0,
            "AllSame",
            "IndexToDirect",
            ("UV", P::Dv(vec![0.0, 0.0, 0.5, 0.5])),
            Some(("UVIndex", vec![1])),
        ),
    ];
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![
            geometry(10, "Two", vertices, indices, layers),
            model(20, "Two", "Mesh", vec![]),
        ],
        vec![oo(10, 20), oo(20, 0)],
    ));
    let mesh = &doc.meshes[0];
    mesh.validate().unwrap();

    let normal = mesh.attributes.get(names::NORMAL).unwrap();
    assert_eq!(normal.domain, Domain::Corner);
    let nz: Vec<f64> = normal
        .data
        .as_vec3()
        .unwrap()
        .iter()
        .map(|v| v.z())
        .collect();
    assert_eq!(nz, vec![1.0, 1.0, 1.0, -1.0, -1.0, -1.0]);

    let color = mesh.attributes.get(names::COLOR).unwrap();
    assert_eq!(color.domain, Domain::Vertex);
    match &color.data {
        AttributeData::Vec4(c) => {
            assert_eq!(c.len(), 4);
            assert_eq!(c[3].c, [1.0, 1.0, 0.0, 0.5]);
        }
        other => panic!("{other:?}"),
    }

    // The UV layers are named in file order: the AllSame one came second.
    let first = mesh.attributes.get(names::UV).unwrap();
    assert_eq!(first.domain, Domain::Face);
    assert_eq!(first.data.as_vec2().unwrap()[1].x(), 0.75);
    let second = mesh.attributes.get("uv1").unwrap();
    assert_eq!(second.domain, Domain::Corner);
    assert!(second.data.as_vec2().unwrap().iter().all(|v| v.x() == 0.5));
}

#[test]
fn a_layer_with_indices_out_of_range_is_dropped_and_recorded() {
    let vertices = vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0];
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![
            geometry(
                10,
                "Tri",
                vertices,
                vec![0, 1, !2],
                vec![layer(
                    "LayerElementUV",
                    0,
                    "ByPolygonVertex",
                    "IndexToDirect",
                    ("UV", P::Dv(vec![0.0, 0.0])),
                    Some(("UVIndex", vec![0, 1, 7])),
                )],
            ),
            model(20, "Tri", "Mesh", vec![]),
        ],
        vec![oo(10, 20), oo(20, 0)],
    ));
    assert_eq!(doc.statistics().faces, 1);
    assert!(doc.meshes[0].attributes.get(names::UV).is_none());
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("layers dropped"))
    );
}

#[test]
fn negative_and_out_of_range_vertex_indices_do_not_panic() {
    let vertices = vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0];
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![
            geometry(
                10,
                "Bad",
                vertices,
                vec![0, 1, !2, 0, 1, !99, 0, 1, i32::MIN],
                vec![],
            ),
            model(20, "Bad", "Mesh", vec![]),
        ],
        vec![oo(10, 20), oo(20, 0)],
    ));
    assert_eq!(doc.statistics().faces, 1);
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("2 polygon(s) dropped"))
    );
}

// ---------------------------------------------------------------------------
// Transforms
// ---------------------------------------------------------------------------

fn single_model(props: Vec<(&str, &str, Vec<P>)>) -> Document<f64> {
    read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![model(20, "M", "Null", props)],
        vec![oo(20, 0)],
    ))
}

#[test]
fn translation_rotation_and_scaling_compose_as_scale_then_rotate_then_translate() {
    let doc = single_model(vec![
        vec3_prop("Lcl Translation", [10.0, 0.0, 0.0]),
        vec3_prop("Lcl Rotation", [0.0, 0.0, 90.0]),
        vec3_prop("Lcl Scaling", [2.0, 2.0, 2.0]),
    ]);
    near(world_point(&doc, 0, [1.0, 0.0, 0.0]), [10.0, 2.0, 0.0]);
}

#[test]
fn the_rotation_order_decides_which_axis_turns_first() {
    // 90 degrees about X and then 90 about Y, versus the reverse.
    let xyz = single_model(vec![vec3_prop("Lcl Rotation", [90.0, 90.0, 0.0])]);
    near(world_point(&xyz, 0, [0.0, 1.0, 0.0]), [1.0, 0.0, 0.0]);

    let zyx = single_model(vec![
        vec3_prop("Lcl Rotation", [90.0, 90.0, 0.0]),
        ("RotationOrder", "enum", vec![P::I(5)]),
    ]);
    // Y first leaves (0,1,0) alone, then X turns it onto Z.
    near(world_point(&zyx, 0, [0.0, 1.0, 0.0]), [0.0, 0.0, 1.0]);

    // Every order is a rotation: it preserves length.
    for order in 0..=6 {
        let doc = single_model(vec![
            vec3_prop("Lcl Rotation", [30.0, 40.0, 50.0]),
            ("RotationOrder", "enum", vec![P::I(order)]),
        ]);
        let p = world_point(&doc, 0, [1.0, 2.0, 3.0]);
        assert!((p.length() - 14f64.sqrt()).abs() < 1e-9, "order {order}");
    }
}

#[test]
fn a_pre_rotation_turns_before_the_local_rotation_and_a_post_rotation_undoes_after() {
    let pre = single_model(vec![
        vec3_prop("PreRotation", [0.0, 0.0, 90.0]),
        vec3_prop("Lcl Rotation", [90.0, 0.0, 0.0]),
    ]);
    // Rpre * R: X first (y to z), then Z (z stays).
    near(world_point(&pre, 0, [0.0, 1.0, 0.0]), [0.0, 0.0, 1.0]);
    // And the other way round would put it elsewhere.
    near(world_point(&pre, 0, [1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]);

    // The post-rotation enters inverted.
    let post = single_model(vec![vec3_prop("PostRotation", [0.0, 0.0, 90.0])]);
    near(world_point(&post, 0, [1.0, 0.0, 0.0]), [0.0, -1.0, 0.0]);

    // And is ignored with the rotation inactive.
    let inactive = single_model(vec![
        vec3_prop("PreRotation", [0.0, 0.0, 90.0]),
        ("RotationActive", "bool", vec![P::I(0)]),
    ]);
    near(world_point(&inactive, 0, [1.0, 0.0, 0.0]), [1.0, 0.0, 0.0]);
}

#[test]
fn pivots_and_offsets_move_the_centre_of_rotation_and_scaling() {
    let rot = single_model(vec![
        vec3_prop("RotationPivot", [1.0, 0.0, 0.0]),
        vec3_prop("Lcl Rotation", [0.0, 0.0, 90.0]),
    ]);
    near(world_point(&rot, 0, [2.0, 0.0, 0.0]), [1.0, 1.0, 0.0]);

    let scale = single_model(vec![
        vec3_prop("ScalingPivot", [1.0, 0.0, 0.0]),
        vec3_prop("Lcl Scaling", [2.0, 2.0, 2.0]),
    ]);
    near(world_point(&scale, 0, [2.0, 0.0, 0.0]), [3.0, 0.0, 0.0]);

    let offsets = single_model(vec![
        vec3_prop("RotationOffset", [0.0, 3.0, 0.0]),
        vec3_prop("ScalingOffset", [0.0, 0.0, 4.0]),
        vec3_prop("Lcl Translation", [1.0, 0.0, 0.0]),
    ]);
    near(world_point(&offsets, 0, [0.0, 0.0, 0.0]), [1.0, 3.0, 4.0]);
}

#[test]
fn a_geometric_transform_moves_the_geometry_and_not_the_children() {
    let (v, i) = cube();
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![
            geometry(10, "Cube", v, i, vec![]),
            model(
                20,
                "Parent",
                "Mesh",
                vec![
                    vec3_prop("GeometricTranslation", [0.0, 10.0, 0.0]),
                    vec3_prop("GeometricScaling", [2.0, 2.0, 2.0]),
                ],
            ),
            model(30, "Child", "Null", vec![]),
        ],
        vec![oo(10, 20), oo(20, 0), oo(30, 20)],
    ));
    let bounds = doc.meshes[0].bounds();
    assert!((bounds.max.y() - 12.0).abs() < 1e-9 && (bounds.min.y() - 8.0).abs() < 1e-9);
    // Neither node carries it.
    near(world_point(&doc, 0, [0.0, 0.0, 0.0]), [0.0, 0.0, 0.0]);
    near(world_point(&doc, 1, [0.0, 0.0, 0.0]), [0.0, 0.0, 0.0]);
}

#[test]
fn a_mirroring_geometric_transform_keeps_faces_pointing_outward() {
    let (v, i) = cube();
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![
            geometry(10, "Cube", v, i, vec![]),
            model(
                20,
                "Mirror",
                "Mesh",
                vec![vec3_prop("GeometricScaling", [-1.0, 1.0, 1.0])],
            ),
        ],
        vec![oo(10, 20), oo(20, 0)],
    ));
    // The signed volume stays positive.
    let mesh = &doc.meshes[0];
    let mut volume = 0.0;
    for t in 0..mesh.num_faces() {
        let [a, b, c] = mesh.triangle(t).unwrap();
        volume += a.dot(b.cross(c)) / 6.0;
    }
    assert!((volume - 8.0).abs() < 1e-9, "{volume}");
}

#[test]
fn the_hierarchy_comes_from_model_to_model_connections() {
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![
            model(
                1,
                "Root",
                "Null",
                vec![vec3_prop("Lcl Translation", [1.0, 0.0, 0.0])],
            ),
            model(
                2,
                "Mid",
                "LimbNode",
                vec![vec3_prop("Lcl Translation", [0.0, 2.0, 0.0])],
            ),
            model(
                3,
                "Leaf",
                "LimbNode",
                vec![vec3_prop("Lcl Translation", [0.0, 0.0, 3.0])],
            ),
            model(4, "Other", "Null", vec![]),
        ],
        vec![oo(1, 0), oo(2, 1), oo(3, 2), oo(4, 0)],
    ));
    doc.validate().unwrap();
    assert_eq!(doc.scene.roots.len(), 2);
    let leaf = doc.scene.find_by_name("Leaf").unwrap();
    near(world_point(&doc, leaf, [0.0, 0.0, 0.0]), [1.0, 2.0, 3.0]);
    assert_eq!(doc.scene.walk()[leaf].1.max(2), 2);
    assert_eq!(
        doc.scene.nodes[leaf]
            .metadata
            .get("fbx_type")
            .map(String::as_str),
        Some("LimbNode")
    );
}

#[test]
fn a_parent_cycle_is_broken_rather_than_looped() {
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![model(1, "A", "Null", vec![]), model(2, "B", "Null", vec![])],
        vec![oo(1, 2), oo(2, 1)],
    ));
    doc.validate().unwrap();
    assert_eq!(doc.scene.len(), 2);
    assert!(doc.provenance.iter().any(|p| p.detail.contains("cycle")));
}

#[test]
fn a_template_supplies_the_default_a_model_does_not_override() {
    let mut roots = file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![model(20, "M", "Null", vec![])],
        vec![oo(20, 0)],
    );
    roots.insert(
        2,
        n(
            "Definitions",
            vec![],
            vec![n(
                "ObjectType",
                vec![s("Model")],
                vec![n(
                    "PropertyTemplate",
                    vec![s("FbxNode")],
                    vec![p70(vec![vec3_prop("Lcl Translation", [0.0, 7.0, 0.0])])],
                )],
            )],
        ),
    );
    let doc = read_nodes(&roots);
    near(world_point(&doc, 0, [0.0, 0.0, 0.0]), [0.0, 7.0, 0.0]);
}

// ---------------------------------------------------------------------------
// Frame and units
// ---------------------------------------------------------------------------

#[test]
fn the_global_settings_choose_the_frame_and_unit() {
    let read_with = |up, up_sign, front, front_sign, unit| {
        read_nodes(&file(
            7400,
            global_settings(up, up_sign, front, front_sign, unit),
            vec![model(1, "M", "Null", vec![])],
            vec![oo(1, 0)],
        ))
    };
    let y_up = read_with(1, 1, 2, 1, 1.0);
    assert_eq!(
        y_up.frame,
        CoordinateFrame::GLTF.with_unit(LengthUnit::Centimetre)
    );

    // The Z-up, Y-forward layout Blender and 3ds Max write.
    let z_up = read_with(2, 1, 1, -1, 100.0);
    assert_eq!(z_up.frame, CoordinateFrame::BLENDER);

    let inch = read_with(1, 1, 2, 1, 2.54);
    assert_eq!(inch.frame.unit, LengthUnit::Inch);

    // A unit with no name is scaled into centimetres, on the roots.
    let odd = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 3.0),
        vec![model(
            1,
            "M",
            "Null",
            vec![vec3_prop("Lcl Translation", [1.0, 0.0, 0.0])],
        )],
        vec![oo(1, 0)],
    ));
    assert_eq!(odd.frame.unit, LengthUnit::Centimetre);
    near(world_point(&odd, 0, [0.0, 0.0, 0.0]), [3.0, 0.0, 0.0]);
    assert!(
        odd.provenance
            .iter()
            .any(|p| p.detail.contains("UnitScaleFactor"))
    );

    // Two axes the same is not a frame.
    let broken = read_with(1, 1, 1, 1, 1.0);
    broken.validate().unwrap();
}

#[test]
fn a_file_with_no_global_settings_takes_the_callers_frame() {
    let mut roots = cube_file(7400);
    roots.retain(|r| r.name != "GlobalSettings");
    let bytes = write_binary(
        &roots,
        Layout {
            version: 7400,
            compress: false,
        },
    );
    let context = ImportContext::default().assuming(CoordinateFrame::UNREAL);
    let doc = FbxImporter.read(&bytes, &context).unwrap();
    assert_eq!(doc.frame, CoordinateFrame::UNREAL);
}

// ---------------------------------------------------------------------------
// Materials
// ---------------------------------------------------------------------------

fn colour(name: &str, v: [f64; 3]) -> (&str, &str, Vec<P>) {
    (name, "Color", vec![P::D(v[0]), P::D(v[1]), P::D(v[2])])
}

fn number(name: &str, v: f64) -> (&str, &str, Vec<P>) {
    (name, "Number", vec![P::D(v)])
}

#[test]
fn material_colours_opacity_and_emission_are_read() {
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![material(
            5,
            "Glass",
            vec![
                colour("DiffuseColor", [0.5, 0.25, 1.0]),
                number("DiffuseFactor", 0.5),
                number("Opacity", 0.75),
                number("TransparencyFactor", 0.5),
                colour("EmissiveColor", [1.0, 0.0, 0.0]),
                number("EmissiveFactor", 0.5),
                colour("SpecularColor", [1.0, 1.0, 1.0]),
                number("Shininess", 98.0),
            ],
        )],
        vec![],
    ));
    let m = &doc.materials[0];
    assert_eq!(m.name, "Glass");
    assert_eq!(
        m.base_color,
        [0.25, 0.125, 0.5, 0.5],
        "alpha is the less opaque reading"
    );
    assert_eq!(m.emissive, [0.5, 0.0, 0.0]);
    assert_eq!(m.extras.get("shininess").map(String::as_str), Some("98"));
    assert_eq!(
        m.extras.get("fbx_shading_model").map(String::as_str),
        Some("phong")
    );
    // sqrt(2 / (98 + 2))
    assert!((m.roughness - 0.141_421_36).abs() < 1e-6, "{}", m.roughness);
    assert!(m.extras.contains_key("specular_color"));
}

#[test]
fn a_material_with_nothing_set_gets_the_fbx_defaults() {
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![material(5, "Plain", vec![])],
        vec![],
    ));
    assert_eq!(doc.materials[0].base_color, [0.8, 0.8, 0.8, 1.0]);
    assert_eq!(doc.materials[0].emissive, [0.0; 3]);
}

#[test]
fn textures_attach_by_the_property_they_are_connected_to() {
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![
            material(5, "M", vec![]),
            texture(6, "albedo", "textures\\wood.png"),
            texture(7, "normal", "wood_n.png"),
            texture(8, "other", "x.png"),
        ],
        vec![
            op(6, 5, "DiffuseColor"),
            op(7, 5, "NormalMap"),
            op(8, 5, "SomethingNew"),
        ],
    ));
    let m = &doc.materials[0];
    assert_eq!(
        m.textures.get("base_color").map(String::as_str),
        Some("textures/wood.png")
    );
    assert_eq!(
        m.textures.get("normal").map(String::as_str),
        Some("wood_n.png")
    );
    assert_eq!(m.textures.len(), 2);
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("SomethingNew"))
    );
}

#[test]
fn a_texture_falls_back_to_its_video_and_notes_embedded_content() {
    let video = n(
        "Video",
        vec![P::L(9), P::S("clip\0\x01Video".into()), s("Clip")],
        vec![
            n(
                "FileName",
                vec![s("C:\\Users\\someone\\art\\skin.tga")],
                vec![],
            ),
            n("Content", vec![P::R(vec![1, 2, 3, 4])], vec![]),
        ],
    );
    let bare_texture = n(
        "Texture",
        vec![P::L(6), P::S("t\0\x01Texture".into()), s("")],
        vec![],
    );
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![material(5, "M", vec![]), bare_texture, video],
        vec![op(6, 5, "DiffuseColor"), oo(9, 6)],
    ));
    // A path from another machine reduces to the file name.
    assert_eq!(
        doc.materials[0]
            .textures
            .get("base_color")
            .map(String::as_str),
        Some("skin.tga")
    );
    assert!(doc.provenance.iter().any(|p| p.detail.contains("embedded")));
}

fn two_quad_file(slots: Vec<i32>, mapping: &str, materials: &[i64]) -> Vec<N> {
    let vertices = vec![
        0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 2.0, 0.0, 0.0, 2.0, 1.0, 0.0,
    ];
    let indices = vec![0, 1, 2, !3, 1, 4, 5, !2];
    let mut objects = vec![
        geometry(
            10,
            "Quads",
            vertices,
            indices,
            vec![layer(
                "LayerElementMaterial",
                0,
                mapping,
                "IndexToDirect",
                ("Materials", P::Iv(slots)),
                None,
            )],
        ),
        model(20, "Quads", "Mesh", vec![]),
    ];
    let mut conns = vec![oo(10, 20), oo(20, 0)];
    for (k, id) in materials.iter().enumerate() {
        objects.push(material(
            *id,
            &format!("mat{k}"),
            vec![colour("DiffuseColor", [k as f64, 0.0, 0.0])],
        ));
        conns.push(oo(*id, 20));
    }
    file(7400, global_settings(1, 1, 2, 1, 1.0), objects, conns)
}

#[test]
fn per_polygon_materials_become_a_face_attribute_over_the_models_materials() {
    // The model lists material 51 first and 50 second; slots index that list.
    let doc = read_nodes(&two_quad_file(vec![1, 0], "ByPolygon", &[51, 50]));
    let mesh = &doc.meshes[0];
    assert_eq!(doc.materials.len(), 2);
    let attr = mesh
        .attributes
        .get(names::MATERIAL)
        .expect("faces are tagged");
    assert_eq!(attr.domain, Domain::Face);
    // Each quad is two triangles; slot 1 is the model's second material.
    assert_eq!(attr.data.as_ints().unwrap(), &[1, 1, 0, 0]);
    assert_eq!(doc.scene.nodes[0].material, None);
    mesh.validate().unwrap();
}

#[test]
fn one_material_for_every_face_goes_on_the_node() {
    for (slots, mapping) in [(vec![0, 0], "ByPolygon"), (vec![0], "AllSame")] {
        let doc = read_nodes(&two_quad_file(slots, mapping, &[50, 51]));
        assert!(doc.meshes[0].attributes.get(names::MATERIAL).is_none());
        assert_eq!(doc.scene.nodes[0].material, Some(doc.materials[0].id));
    }
}

#[test]
fn a_slot_with_no_material_is_minus_one() {
    let doc = read_nodes(&two_quad_file(vec![0, 5], "ByPolygon", &[50]));
    let attr = doc.meshes[0].attributes.get(names::MATERIAL).unwrap();
    assert_eq!(attr.data.as_ints().unwrap(), &[0, 0, -1, -1]);
}

#[test]
fn a_geometry_used_by_two_models_is_one_mesh_placed_twice() {
    let (v, i) = cube();
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![
            geometry(10, "Cube", v, i, vec![]),
            model(20, "A", "Mesh", vec![]),
            model(
                21,
                "B",
                "Mesh",
                vec![vec3_prop("Lcl Translation", [5.0, 0.0, 0.0])],
            ),
        ],
        vec![oo(10, 20), oo(10, 21), oo(20, 0), oo(21, 0)],
    ));
    assert_eq!(doc.meshes.len(), 1, "instanced, not copied");
    assert_eq!(doc.scene.len(), 2);
    let placed: Vec<_> = doc.scene.flatten().into_iter().map(|(g, _)| g).collect();
    assert_eq!(placed.len(), 2);
    assert!(matches!(placed[0], GeometryRef::Mesh(id) if id == doc.meshes[0].id));
    assert_eq!(doc.bounds().extents().x(), 7.0);
}

#[test]
fn non_mesh_geometry_cameras_and_animation_are_noted_not_read() {
    let doc = read_nodes(&file(
        7400,
        global_settings(1, 1, 2, 1, 1.0),
        vec![
            model(1, "Cam", "Camera", vec![]),
            n(
                "Geometry",
                vec![P::L(2), P::S("curve\0\x01Geometry".into()), s("NurbsCurve")],
                vec![],
            ),
            n(
                "AnimationStack",
                vec![P::L(3), P::S("Take\0\x01AnimStack".into()), s("")],
                vec![],
            ),
        ],
        vec![oo(2, 1), oo(1, 0)],
    ));
    assert_eq!(doc.scene.len(), 1);
    assert!(doc.meshes.is_empty());
    let note = doc
        .provenance
        .iter()
        .find(|p| p.detail.starts_with("not read"))
        .expect("recorded");
    assert!(
        note.detail.contains("AnimationStack")
            && note.detail.contains("Camera")
            && note.detail.contains("NurbsCurve"),
        "{}",
        note.detail
    );
}

#[test]
fn hidden_models_are_kept_and_marked() {
    let doc = single_model(vec![("Visibility", "Visibility", vec![P::D(0.0)])]);
    assert!(!doc.scene.nodes[0].visible);
}
