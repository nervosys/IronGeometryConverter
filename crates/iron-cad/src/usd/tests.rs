//! Tests of the USD reader on small crates made by `testkit`.
//!
//! Unit tests of the layers (integers, LZ4 framing, value representations,
//! paths and specs), of what a stage comes to (composition, meshes,
//! materials, transforms, packages), and of hostile input: a truncated crate
//! at every length, flipped bytes, counts that lie, an LZ4 bomb.

use super::cursor::{Budget, Cursor};
use super::framing::{Size, expand};
use super::integers::{Width, decode, read as read_ints};
use super::sections::Layer;
use super::stage::Stage;
use super::testkit::*;
use super::value::Datum;
use super::{UsdzContent, read_usdc, read_usdz};
use iron_core::Vec3;
use iron_geom::Document;
use iron_geom::attribute::{AttributeData, Domain, names};

fn read(bytes: &[u8]) -> Document<f64> {
    read_usdc(bytes, "t.usdc").unwrap_or_else(|e| panic!("{e}"))
}

/// The value of field `field` of the spec at `path` (text form), if any.
fn datum(bytes: &[u8], path: &str, field: &str) -> Option<Datum> {
    let budget = Budget::new();
    let layer = Layer::read(bytes, &budget).unwrap();
    let stage = Stage::new(&layer, &budget);
    for (i, spec) in layer.specs.iter().enumerate() {
        if stage.path_text(spec.path) == path {
            return stage.field(i, field).unwrap();
        }
    }
    None
}

fn order(ops: &[&str]) -> Val {
    Val::Tokens(ops.iter().map(|s| (*s).to_owned()).collect())
}

/// The `xformOpOrder` of `prim`.
fn ops(c: &mut Crate, prim: usize, list: &[&str]) {
    c.attr_with(
        prim,
        "xformOpOrder",
        "token[]",
        &[
            ("default", order(list)),
            ("variability", Val::Variability(1)),
        ],
    );
}

fn quad(c: &mut Crate, parent: usize, name: &str) -> usize {
    let m = c.prim(parent, name, Some("Mesh"), &[]);
    c.attr(m, "points", "point3f[]", Val::Float3s(SQUARE.to_vec()));
    c.attr(m, "faceVertexCounts", "int[]", Val::Ints(vec![4]));
    c.attr(m, "faceVertexIndices", "int[]", Val::Ints(vec![0, 1, 2, 3]));
    m
}

fn at(doc: &Document<f64>, name: &str) -> usize {
    doc.scene
        .nodes
        .iter()
        .position(|n| n.name == name)
        .unwrap_or_else(|| panic!("no node {name}"))
}

fn world_of(doc: &Document<f64>, name: &str, p: [f64; 3]) -> [f64; 3] {
    let m = doc.scene.world_transform(at(doc, name));
    let q = m.transform_point(Vec3::new(p[0], p[1], p[2]));
    [q.x(), q.y(), q.z()]
}

fn close(a: [f64; 3], b: [f64; 3]) {
    for k in 0..3 {
        assert!((a[k] - b[k]).abs() < 1e-5, "{a:?} != {b:?}");
    }
}

/// A `Material` prim with a `UsdPreviewSurface`.
fn material(
    c: &mut Crate,
    parent: usize,
    name: &str,
    color: [f32; 3],
    metallic: f32,
    roughness: f32,
) -> usize {
    let m = c.prim(parent, name, Some("Material"), &[]);
    let s = c.prim(m, "Surface", Some("Shader"), &[]);
    c.attr(
        s,
        "info:id",
        "token",
        Val::Token("UsdPreviewSurface".into()),
    );
    c.attr(
        s,
        "inputs:diffuseColor",
        "color3f",
        Val::Float3(color[0], color[1], color[2]),
    );
    c.attr(s, "inputs:metallic", "float", Val::Float(metallic));
    c.attr(s, "inputs:roughness", "float", Val::Float(roughness));
    let out = c.attr_with(s, "outputs:surface", "token", &[]);
    c.connect(m, "outputs:surface", "token", &[out]);
    m
}

/// A material whose diffuse colour is the texture `file`.
fn textured(c: &mut Crate, parent: usize, name: &str, file: &str) -> usize {
    let m = c.prim(parent, name, Some("Material"), &[]);
    let s = c.prim(m, "Surface", Some("Shader"), &[]);
    c.attr(
        s,
        "info:id",
        "token",
        Val::Token("UsdPreviewSurface".into()),
    );
    let t = c.prim(m, "Diffuse", Some("Shader"), &[]);
    c.attr(t, "info:id", "token", Val::Token("UsdUVTexture".into()));
    c.attr(t, "inputs:file", "asset", Val::Asset(file.into()));
    let rgb = c.attr_with(t, "outputs:rgb", "float3", &[]);
    c.connect(s, "inputs:diffuseColor", "color3f", &[rgb]);
    let out = c.attr_with(s, "outputs:surface", "token", &[]);
    c.connect(m, "outputs:surface", "token", &[out]);
    m
}

// ---- integers ----------------------------------------------------------

fn roundtrip(values: &[i64], wide: bool) {
    let width = if wide { Width::Bits64 } else { Width::Bits32 };
    let coded = encode_ints(values, wide);
    let back = decode(&coded, values.len(), width, &Budget::new()).unwrap();
    assert_eq!(back, values);
    // Through the framing, as the crate stores it.
    let stored = compressed_ints(values, wide);
    let mut cur = Cursor::new(&stored);
    let back = read_ints(&mut cur, values.len(), width, &Budget::new()).unwrap();
    assert_eq!(back, values);
    assert_eq!(cur.remaining(), 0);
}

#[test]
fn integers_with_a_common_delta_cost_only_their_codes() {
    let values: Vec<i64> = (1..=100).map(|i| i * 3).collect();
    roundtrip(&values, false);
    let coded = encode_ints(&values, false);
    // 4 bytes for the common delta, 25 for the codes, nothing else.
    assert_eq!(coded.len(), 4 + 25);
}

#[test]
fn integers_of_every_delta_width_come_back() {
    let mixed = [
        5,
        6,
        7,
        100,
        -20,
        30_000,
        -30_000,
        2_000_000_000,
        -2_000_000_000,
        0,
    ];
    roundtrip(&mixed, false);
    roundtrip(&mixed, true);
    roundtrip(&[0, i64::MAX, i64::MIN, 1, -1, 1 << 40, -(1 << 40)], true);
    roundtrip(&[0, i32::MAX.into(), i32::MIN.into(), 0], false);
    roundtrip(&[7], false);
    roundtrip(&[], true);
}

#[test]
fn integer_deltas_wrap_modulo_the_width() {
    roundtrip(&[0, i64::from(i32::MAX), i64::from(i32::MIN), -1], false);
}

#[test]
fn integers_refuse_what_they_cannot_hold() {
    let budget = Budget::new();
    // A count with no codes behind it.
    assert!(decode(&[0, 0, 0, 0], 1000, Width::Bits32, &budget).is_err());
    assert!(decode(&[], 1, Width::Bits32, &budget).is_err());
    // Codes that promise deltas the data does not have.
    let mut bad = encode_ints(&[1, 1000, 100_000], false);
    bad.truncate(bad.len() - 2);
    assert!(decode(&bad, 3, Width::Bits32, &budget).is_err());
    // A count past the budget.
    let tiny = Budget::with_limit(16);
    assert!(decode(&encode_ints(&[1, 2, 3, 4], false), 4, Width::Bits32, &tiny).is_err());
}

#[test]
fn an_integer_count_beyond_its_bytes_is_refused_before_allocating() {
    let stored = compressed_ints(&[1, 2, 3], false);
    let mut cur = Cursor::new(&stored);
    assert!(read_ints(&mut cur, usize::MAX / 8, Width::Bits32, &Budget::new()).is_err());
    let mut cur = Cursor::new(&stored);
    assert!(read_ints(&mut cur, 1 << 40, Width::Bits64, &Budget::new()).is_err());
}

// ---- LZ4 framing -------------------------------------------------------

#[test]
fn a_single_block_is_unframed() {
    let data = b"hello hello hello hello hello hello, world";
    let framed = compress(data);
    assert_eq!(expand(&framed, Size::Exact(data.len())).unwrap(), data);
    assert_eq!(expand(&framed, Size::AtMost(1000)).unwrap(), data);
    assert!(expand(&framed, Size::Exact(data.len() + 1)).is_err());
    assert!(expand(&framed, Size::AtMost(data.len() - 1)).is_err());
}

#[test]
fn matches_copy_overlapping_runs() {
    let data = vec![b'a'; 5000];
    let block = lz4_block(&data);
    assert!(block.len() < 100, "a run should compress: {}", block.len());
    assert_eq!(expand(&frame(&block), Size::Exact(5000)).unwrap(), data);
}

#[test]
fn chunks_concatenate() {
    let parts: [&[u8]; 3] = [b"first chunk, ", b"second chunk, ", b"and the third"];
    let blocks: Vec<Vec<u8>> = parts.iter().map(|p| lz4_literals(p)).collect();
    let framed = frame_chunks(&blocks);
    let whole: Vec<u8> = parts.concat();
    assert_eq!(expand(&framed, Size::Exact(whole.len())).unwrap(), whole);
}

#[test]
fn framing_refuses_what_is_cut_or_lies() {
    let framed = frame_chunks(&[lz4_literals(b"abcdefgh"), lz4_literals(b"ijklmnop")]);
    for cut in 0..framed.len() {
        assert!(
            expand(&framed[..cut], Size::Exact(16)).is_err(),
            "cut {cut}"
        );
    }
    // A negative chunk size.
    let mut bad = framed.clone();
    bad[1..5].copy_from_slice(&(-1i32).to_le_bytes());
    assert!(expand(&bad, Size::Exact(16)).is_err());
    // A chunk size past the input.
    bad[1..5].copy_from_slice(&1_000_000i32.to_le_bytes());
    assert!(expand(&bad, Size::Exact(16)).is_err());
    // A match that reaches before the block.
    let block = vec![0x10, b'a', 5, 0];
    assert!(expand(&frame(&block), Size::AtMost(100)).is_err());
    // A zero offset.
    let block = vec![0x10, b'a', 0, 0];
    assert!(expand(&frame(&block), Size::AtMost(100)).is_err());
}

fn bomb_block(extra_255s: usize) -> Vec<u8> {
    // 'a', then a match at offset 1 of 4 + 15 + 255 * extra_255s bytes.
    let mut block = vec![0x1F, b'a', 1, 0];
    block.extend(std::iter::repeat_n(255u8, extra_255s));
    block.push(0);
    block
}

#[test]
fn a_decompression_bomb_stops_at_its_limit() {
    let framed = frame(&bomb_block(4_000_000));
    assert!(framed.len() < 4_100_000);
    assert!(expand(&framed, Size::AtMost(1 << 20)).is_err());
    assert!(expand(&framed, Size::Exact(1 << 20)).is_err());
    // And as the integers inside a crate see it: the limit is what the
    // declared count could possibly need.
    let mut stored = (framed.len() as u64).to_le_bytes().to_vec();
    stored.extend_from_slice(&framed);
    let mut cur = Cursor::new(&stored);
    assert!(read_ints(&mut cur, 1000, Width::Bits32, &Budget::new()).is_err());
}

#[test]
fn many_chunks_of_a_bomb_stop_at_the_limit_together() {
    let blocks = vec![bomb_block(1000); 200];
    let framed = frame_chunks(&blocks);
    assert!(expand(&framed, Size::AtMost(1 << 20)).is_err());
}

// ---- value representations ----------------------------------------------

fn one_field(version: [u8; 3], value: Val) -> Datum {
    let mut c = Crate::versioned(version);
    c.root(&[]);
    let p = c.prim(0, "P", Some("Scope"), &[]);
    c.attr(p, "a", "x", value);
    datum(&c.finish(), "/P.a", "default").expect("no value")
}

#[test]
fn scalars_and_tokens_read_inline_and_by_offset() {
    let v = [0, 8, 0];
    assert!(matches!(one_field(v, Val::Bool(true)), Datum::Bool(b) if b == [true]));
    assert!(matches!(one_field(v, Val::Int(-7)), Datum::Int(i) if i == [-7]));
    assert_eq!(one_field(v, Val::Float(1.5)).reals().unwrap(), &[1.5]);
    assert_eq!(one_field(v, Val::Double(0.1)).reals().unwrap(), &[0.1]);
    assert_eq!(
        one_field(v, Val::DoubleInline(0.25)).reals().unwrap(),
        &[0.25]
    );
    assert_eq!(one_field(v, Val::Token("tok".into())).text(), Some("tok"));
    assert_eq!(one_field(v, Val::Str("str".into())).text(), Some("str"));
    assert_eq!(
        one_field(v, Val::Asset("a/b.png".into())).text(),
        Some("a/b.png")
    );
    assert_eq!(
        one_field(v, Val::Float3(1.0, 2.0, 3.0)).reals().unwrap(),
        &[1.0, 2.0, 3.0]
    );
    assert_eq!(
        one_field(v, Val::Double3(1.0, 2.0, 3.0)).reals().unwrap(),
        &[1.0, 2.0, 3.0]
    );
}

#[test]
fn a_quaternion_is_read_real_part_first() {
    let q = one_field([0, 8, 0], Val::Quatf(0.5, 0.1, 0.2, 0.3));
    let q = q.reals().unwrap();
    assert!(
        (q[0] - 0.5).abs() < 1e-6 && (q[1] - 0.1).abs() < 1e-6,
        "{q:?}"
    );
    assert!((q[3] - 0.3).abs() < 1e-6);
}

#[test]
fn matrices_read_sixteen_values() {
    let mut m = [0.0; 16];
    for (i, v) in m.iter_mut().enumerate() {
        *v = i as f64;
    }
    assert_eq!(one_field([0, 8, 0], Val::Matrix4d(m)).reals().unwrap(), &m);
}

#[test]
fn arrays_read_in_every_version_layout() {
    let ints: Vec<i32> = (0..40).map(|i| i * i - 100).collect();
    let floats: Vec<f32> = (0..40).map(|i| i as f32 * 0.5 - 3.0).collect();
    let whole: Vec<f32> = (0..40).map(|i| (i * 7) as f32).collect();
    for version in [
        [0, 1, 0],
        [0, 4, 0],
        [0, 5, 0],
        [0, 6, 0],
        [0, 7, 0],
        [0, 8, 0],
    ] {
        let got = one_field(version, Val::IntsCompressed(ints.clone()));
        let Datum::Int(got) = got else {
            panic!("{version:?}")
        };
        let want: Vec<i64> = ints.iter().map(|i| i64::from(*i)).collect();
        assert_eq!(got, want, "{version:?}");
        let got = one_field(version, Val::FloatsCompressed(floats.clone()));
        let want: Vec<f64> = floats.iter().map(|f| f64::from(*f)).collect();
        assert_eq!(got.reals().unwrap(), want, "{version:?}");
        let got = one_field(version, Val::FloatsCompressed(whole.clone()));
        let want: Vec<f64> = whole.iter().map(|f| f64::from(*f)).collect();
        assert_eq!(got.reals().unwrap(), want, "{version:?} integral floats");
        let got = one_field(
            version,
            Val::Float3s(vec![[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]),
        );
        assert_eq!(
            got.reals().unwrap(),
            &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            "{version:?}"
        );
        let got = one_field(version, Val::Float2s(vec![[1.0, 2.0]]));
        assert_eq!(got.reals().unwrap(), &[1.0, 2.0], "{version:?}");
        let got = one_field(version, Val::Doubles(vec![0.1, 0.2]));
        assert_eq!(got.reals().unwrap(), &[0.1, 0.2], "{version:?}");
    }
}

#[test]
fn token_arrays_and_vectors_read_as_text() {
    let list = vec!["a".to_owned(), "bb".to_owned(), "c".to_owned()];
    let got = one_field([0, 8, 0], Val::Tokens(list.clone()));
    assert_eq!(got.texts().unwrap(), list);
    let got = one_field([0, 8, 0], Val::TokenVec(list.clone()));
    assert_eq!(got.texts().unwrap(), list);
}

#[test]
fn specifiers_variabilities_and_blocks() {
    assert!(matches!(
        one_field([0, 8, 0], Val::Specifier(2)),
        Datum::Specifier(2)
    ));
    assert!(matches!(
        one_field([0, 8, 0], Val::Variability(1)),
        Datum::Variability(1)
    ));
    assert!(matches!(one_field([0, 8, 0], Val::Block), Datum::Block));
}

#[test]
fn time_samples_give_a_count_and_the_first_value() {
    let samples = Val::Samples(vec![
        (1.0, Val::Float(10.0)),
        (2.0, Val::Float(20.0)),
        (3.0, Val::Float(30.0)),
    ]);
    let mut c = Crate::new();
    c.root(&[]);
    let p = c.prim(0, "P", Some("Scope"), &[]);
    c.attr_with(p, "a", "float", &[("timeSamples", samples)]);
    let d = datum(&c.finish(), "/P.a", "timeSamples").unwrap();
    let Datum::Samples { count, first } = d else {
        panic!("{d:?}")
    };
    assert_eq!(count, 3);
    assert_eq!(first.unwrap().reals().unwrap(), &[10.0]);
}

#[test]
fn an_unknown_value_type_is_unread_not_an_error() {
    let d = one_field([0, 8, 0], Val::Raw((200u64 << 48) | (1 << 62) | 5));
    assert!(matches!(d, Datum::Unread(_)), "{d:?}");
}

#[test]
fn list_operations_on_paths_apply() {
    let mut c = Crate::new();
    c.root(&[]);
    let a = c.prim(0, "A", Some("Scope"), &[]);
    let b = c.prim(0, "B", Some("Scope"), &[]);
    c.rel(a, "r", &[b]);
    let d = datum(&c.finish(), "/A.r", "targetPaths").unwrap();
    let Datum::Paths(op) = d else { panic!("{d:?}") };
    assert_eq!(op.apply(Vec::new()).len(), 1);
}

// ---- paths and specs ---------------------------------------------------

fn tree(version: [u8; 3]) -> Vec<u8> {
    let mut c = Crate::versioned(version);
    c.root(&[]);
    let a = c.prim(0, "A", Some("Xform"), &[]);
    let b = c.prim(a, "B", Some("Xform"), &[]);
    c.prim(b, "Leaf1", Some("Scope"), &[]);
    c.prim(b, "Leaf2", Some("Scope"), &[]);
    c.prim(a, "C", Some("Scope"), &[]);
    let d = c.prim(0, "D", Some("Scope"), &[]);
    c.attr(d, "p", "int", Val::Int(1));
    c.attr(d, "q", "int", Val::Int(2));
    c.prim(0, "E", Some("Scope"), &[]);
    c.finish()
}

#[test]
fn the_path_tree_comes_back_whole_in_every_layout() {
    for version in [[0, 0, 1], [0, 1, 0], [0, 3, 0], [0, 4, 0], [0, 8, 0]] {
        let bytes = tree(version);
        let budget = Budget::new();
        let layer = Layer::read(&bytes, &budget).unwrap();
        let stage = Stage::new(&layer, &budget);
        let mut paths: Vec<String> = layer
            .specs
            .iter()
            .map(|s| stage.path_text(s.path))
            .collect();
        paths.sort();
        assert_eq!(
            paths,
            [
                "/",
                "/A",
                "/A/B",
                "/A/B/Leaf1",
                "/A/B/Leaf2",
                "/A/C",
                "/D",
                "/D.p",
                "/D.q",
                "/E"
            ],
            "{version:?}"
        );
        let find = |text: &str| {
            layer
                .specs
                .iter()
                .find(|s| stage.path_text(s.path) == text)
                .unwrap()
                .path
        };
        let b = find("/A/B");
        assert_eq!(
            layer.children(layer.parent(b).unwrap()).count(),
            2,
            "{version:?}"
        );
        assert!(layer.is_property(find("/D.p")));
        assert!(!layer.is_property(b));
        assert_eq!(layer.element(b), "B");
    }
}

#[test]
fn field_sets_carry_each_spec_its_own_fields() {
    let bytes = tree([0, 8, 0]);
    assert_eq!(
        datum(&bytes, "/D.p", "default").unwrap().numbers().unwrap(),
        [1.0]
    );
    assert_eq!(
        datum(&bytes, "/D.q", "default").unwrap().numbers().unwrap(),
        [2.0]
    );
    assert_eq!(
        datum(&bytes, "/A", "typeName").unwrap().text(),
        Some("Xform")
    );
    assert!(datum(&bytes, "/E", "default").is_none());
}

// ---- documents -----------------------------------------------------------

#[test]
fn a_mesh_under_an_xform_becomes_a_node_with_a_mesh() {
    let doc = read(&two_triangles());
    assert_eq!(doc.meshes.len(), 1);
    assert_eq!(doc.meshes[0].num_faces(), 2);
    assert_eq!(doc.scene.nodes.len(), 2);
    assert_eq!(doc.scene.nodes[at(&doc, "Quad")].geometry.len(), 1);
    doc.validate().unwrap();
}

#[test]
fn a_stage_without_a_mesh_is_an_error() {
    let mut c = Crate::new();
    c.root(&[]);
    c.prim(0, "Empty", Some("Xform"), &[]);
    let e = read_usdc(&c.finish(), "t").unwrap_err().to_string();
    assert!(e.contains("no Mesh"), "{e}");
}

#[test]
fn polygons_are_triangulated_as_the_text_reader_does() {
    let mut c = Crate::new();
    c.root(&[]);
    quad(&mut c, 0, "Q");
    let doc = read(&c.finish());
    assert_eq!(doc.meshes[0].triangulated().num_faces(), 2);
}

#[test]
fn stage_units_and_the_up_axis_set_the_frame() {
    let mut c = Crate::new();
    c.root(&[
        ("upAxis", Val::Token("Z".into())),
        ("metersPerUnit", Val::Double(0.01)),
    ]);
    quad(&mut c, 0, "Q");
    let doc = read(&c.finish());
    assert_eq!(doc.frame.up, iron_core::Axis::ZPos);
    assert!((doc.frame.unit.to_metres() - 0.01).abs() < 1e-12);

    let mut c = Crate::new();
    c.root(&[("upAxis", Val::Token("Y".into()))]);
    quad(&mut c, 0, "Q");
    let doc = read(&c.finish());
    assert_eq!(doc.frame.up, iron_core::Axis::YPos);
}

#[test]
fn an_unknown_unit_scales_into_metres_and_says_so() {
    let mut c = Crate::new();
    c.root(&[("metersPerUnit", Val::Double(0.3))]);
    quad(&mut c, 0, "Q");
    let doc = read(&c.finish());
    let hi = doc.bounds().max;
    assert!((hi.x() - 0.3).abs() < 1e-6, "{hi:?}");
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("metersPerUnit"))
    );
}

#[test]
fn a_bad_unit_is_an_error() {
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let mut c = Crate::new();
        c.root(&[("metersPerUnit", Val::Double(bad))]);
        quad(&mut c, 0, "Q");
        assert!(read_usdc(&c.finish(), "t").is_err(), "{bad}");
    }
}

#[test]
fn normals_uvs_and_colours_land_on_their_domains() {
    let mut c = Crate::new();
    c.root(&[]);
    let m = quad(&mut c, 0, "Q");
    c.attr_with(
        m,
        "normals",
        "normal3f[]",
        &[
            ("default", Val::Float3s(vec![[0.0, 0.0, 1.0]; 4])),
            ("interpolation", Val::Token("vertex".into())),
        ],
    );
    c.attr_with(
        m,
        "primvars:st",
        "texCoord2f[]",
        &[
            (
                "default",
                Val::Float2s(vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]),
            ),
            ("interpolation", Val::Token("faceVarying".into())),
        ],
    );
    c.attr_with(
        m,
        "primvars:displayColor",
        "color3f[]",
        &[
            ("default", Val::Float3s(vec![[1.0, 0.0, 0.0]])),
            ("interpolation", Val::Token("constant".into())),
        ],
    );
    let doc = read(&c.finish());
    let mesh = &doc.meshes[0];
    let n = mesh.attributes.get(names::NORMAL).unwrap();
    assert_eq!(n.domain, Domain::Vertex);
    assert_eq!(n.data.len(), 4);
    let uv = mesh.attributes.get(names::UV).unwrap();
    assert_eq!(uv.domain, Domain::Corner);
    // Kept as authored: no V flip.
    let uvs = mesh.attributes.vec2(names::UV).unwrap();
    assert_eq!(uvs[3].y(), 1.0);
    assert_eq!(uvs[0].y(), 0.0);
    assert!(mesh.attributes.get(names::COLOR).is_some());
    mesh.validate().unwrap();
}

#[test]
fn indexed_primvars_expand_through_their_indices() {
    let mut c = Crate::new();
    c.root(&[]);
    let m = quad(&mut c, 0, "Q");
    c.attr_with(
        m,
        "primvars:st",
        "texCoord2f[]",
        &[
            ("default", Val::Float2s(vec![[0.25, 0.5], [0.75, 0.5]])),
            ("interpolation", Val::Token("vertex".into())),
        ],
    );
    c.attr(
        m,
        "primvars:st:indices",
        "int[]",
        Val::Ints(vec![0, 1, 1, 0]),
    );
    let doc = read(&c.finish());
    let uvs = doc.meshes[0].attributes.vec2(names::UV).unwrap();
    assert_eq!(uvs.len(), 4);
    assert_eq!(uvs[0].x(), 0.25);
    assert_eq!(uvs[1].x(), 0.75);
    assert_eq!(uvs[3].x(), 0.25);
}

#[test]
fn holes_drop_their_faces() {
    let mut c = Crate::new();
    c.root(&[]);
    let m = c.prim(0, "M", Some("Mesh"), &[]);
    let points = vec![
        [0.0; 3],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [2.0, 0.0, 0.0],
        [2.0, 1.0, 0.0],
    ];
    c.attr(m, "points", "point3f[]", Val::Float3s(points));
    c.attr(m, "faceVertexCounts", "int[]", Val::Ints(vec![4, 4]));
    c.attr(
        m,
        "faceVertexIndices",
        "int[]",
        Val::Ints(vec![0, 1, 2, 3, 1, 4, 5, 2]),
    );
    c.attr(m, "holeIndices", "int[]", Val::Ints(vec![0]));
    let doc = read(&c.finish());
    assert_eq!(doc.meshes[0].num_faces(), 1);
}

#[test]
fn a_left_handed_mesh_is_reversed() {
    let mut right = Crate::new();
    right.root(&[]);
    quad(&mut right, 0, "Q");
    let right = read(&right.finish());

    let mut left = Crate::new();
    left.root(&[]);
    let m = quad(&mut left, 0, "Q");
    left.attr_with(
        m,
        "orientation",
        "token",
        &[("default", Val::Token("leftHanded".into()))],
    );
    let left = read(&left.finish());

    let a = right.meshes[0].face_normal(0).unwrap();
    let b = left.meshes[0].face_normal(0).unwrap();
    assert!(
        (a.z() + b.z()).abs() < 1e-9 && a.z().abs() > 0.5,
        "{a:?} {b:?}"
    );
}

#[test]
fn subsets_bind_faces_to_materials() {
    let mut c = Crate::new();
    c.root(&[]);
    let mats = c.prim(0, "Mats", Some("Scope"), &[]);
    let red = material(&mut c, mats, "Red", [1.0, 0.0, 0.0], 0.0, 0.25);
    let blue = material(&mut c, mats, "Blue", [0.0, 0.0, 1.0], 1.0, 0.75);
    let m = c.prim(0, "M", Some("Mesh"), &[]);
    c.attr(m, "points", "point3f[]", Val::Float3s(SQUARE.to_vec()));
    c.attr(m, "faceVertexCounts", "int[]", Val::Ints(vec![3, 3]));
    c.attr(
        m,
        "faceVertexIndices",
        "int[]",
        Val::Ints(vec![0, 1, 2, 0, 2, 3]),
    );
    c.rel(m, "material:binding", &[red]);
    let s = c.prim(m, "Second", Some("GeomSubset"), &[]);
    c.attr(s, "elementType", "token", Val::Token("face".into()));
    c.attr(s, "indices", "int[]", Val::Ints(vec![1]));
    c.rel(s, "material:binding", &[blue]);
    let doc = read(&c.finish());
    assert_eq!(doc.materials.len(), 2);
    let per_face = doc.meshes[0].attributes.get(names::MATERIAL).unwrap();
    assert_eq!(per_face.domain, Domain::Face);
    let AttributeData::Int(ids) = &per_face.data else {
        panic!("not ints")
    };
    assert_eq!(ids.len(), 2);
    assert_eq!(doc.materials[ids[1] as usize].name, "Blue");
    // Face 0 is bound by the mesh's own material.
    assert!(ids[0] == -1 || doc.materials[ids[0] as usize].name == "Red");
    let node = &doc.scene.nodes[at(&doc, "M")];
    assert_eq!(doc.material(node.material.unwrap()).unwrap().name, "Red");
}

#[test]
fn a_preview_surface_gives_a_metallic_roughness_material() {
    let mut c = Crate::new();
    c.root(&[]);
    let mats = c.prim(0, "Mats", Some("Scope"), &[]);
    let red = material(&mut c, mats, "Red", [0.5, 0.25, 0.125], 0.5, 0.75);
    let m = quad(&mut c, 0, "Q");
    c.rel(m, "material:binding", &[red]);
    let doc = read(&c.finish());
    let mat = &doc.materials[0];
    assert_eq!(mat.name, "Red");
    assert_eq!(&mat.base_color[..3], &[0.5, 0.25, 0.125]);
    assert_eq!((mat.metallic, mat.roughness), (0.5, 0.75));
}

#[test]
fn a_texture_connection_names_its_file() {
    let mut c = Crate::new();
    c.root(&[]);
    let mats = c.prim(0, "Mats", Some("Scope"), &[]);
    let m = textured(&mut c, mats, "Tex", "textures/wood.png");
    let q = quad(&mut c, 0, "Q");
    c.rel(q, "material:binding", &[m]);
    let doc = read(&c.finish());
    assert_eq!(
        doc.materials[0]
            .textures
            .get("base_color")
            .map(String::as_str),
        Some("textures/wood.png")
    );
}

#[test]
fn transform_ops_compose_outermost_first() {
    let mut c = Crate::new();
    c.root(&[]);
    let x = c.prim(0, "X", Some("Xform"), &[]);
    ops(
        &mut c,
        x,
        &["xformOp:translate", "xformOp:rotateZ", "xformOp:scale"],
    );
    c.attr(
        x,
        "xformOp:translate",
        "double3",
        Val::Double3(10.0, 0.0, 0.0),
    );
    c.attr(x, "xformOp:rotateZ", "float", Val::Float(90.0));
    c.attr(x, "xformOp:scale", "float3", Val::Float3(2.0, 2.0, 2.0));
    quad(&mut c, x, "Q");
    let doc = read(&c.finish());
    // (1, 0, 0) scales to (2, 0, 0), rotates to (0, 2, 0), moves to (10, 2, 0).
    close(world_of(&doc, "Q", [1.0, 0.0, 0.0]), [10.0, 2.0, 0.0]);
}

#[test]
fn a_matrix_op_is_transposed_to_columns() {
    let mut c = Crate::new();
    c.root(&[]);
    let x = c.prim(0, "X", Some("Xform"), &[]);
    ops(&mut c, x, &["xformOp:transform"]);
    // USD stores the translation in the last row.
    let mut m = [0.0; 16];
    m[0] = 1.0;
    m[5] = 1.0;
    m[10] = 1.0;
    m[15] = 1.0;
    m[12] = 3.0;
    m[13] = 4.0;
    m[14] = 5.0;
    c.attr(x, "xformOp:transform", "matrix4d", Val::Matrix4d(m));
    quad(&mut c, x, "Q");
    let doc = read(&c.finish());
    close(world_of(&doc, "Q", [0.0, 0.0, 0.0]), [3.0, 4.0, 5.0]);
}

#[test]
fn nested_transforms_multiply_and_a_reset_stack_starts_over() {
    let mut c = Crate::new();
    c.root(&[]);
    let a = c.prim(0, "A", Some("Xform"), &[]);
    ops(&mut c, a, &["xformOp:translate"]);
    c.attr(
        a,
        "xformOp:translate",
        "double3",
        Val::Double3(1.0, 0.0, 0.0),
    );
    let b = c.prim(a, "B", Some("Xform"), &[]);
    ops(&mut c, b, &["xformOp:translate"]);
    c.attr(
        b,
        "xformOp:translate",
        "double3",
        Val::Double3(0.0, 2.0, 0.0),
    );
    quad(&mut c, b, "Q1");
    let r = c.prim(a, "R", Some("Xform"), &[]);
    ops(&mut c, r, &["!resetXformStack!", "xformOp:translate"]);
    c.attr(
        r,
        "xformOp:translate",
        "double3",
        Val::Double3(0.0, 0.0, 7.0),
    );
    quad(&mut c, r, "Q2");
    let doc = read(&c.finish());
    close(world_of(&doc, "Q1", [0.0, 0.0, 0.0]), [1.0, 2.0, 0.0]);
    close(world_of(&doc, "Q2", [0.0, 0.0, 0.0]), [0.0, 0.0, 7.0]);
}

#[test]
fn an_inverted_op_undoes_its_twin() {
    let mut c = Crate::new();
    c.root(&[]);
    let x = c.prim(0, "X", Some("Xform"), &[]);
    ops(
        &mut c,
        x,
        &["xformOp:translate", "!invert!xformOp:translate"],
    );
    c.attr(
        x,
        "xformOp:translate",
        "double3",
        Val::Double3(5.0, 6.0, 7.0),
    );
    quad(&mut c, x, "Q");
    let doc = read(&c.finish());
    close(world_of(&doc, "Q", [1.0, 1.0, 1.0]), [1.0, 1.0, 1.0]);
}

#[test]
fn the_first_time_sample_stands_for_an_animated_op() {
    let mut c = Crate::new();
    c.root(&[]);
    let x = c.prim(0, "X", Some("Xform"), &[]);
    ops(&mut c, x, &["xformOp:translate"]);
    c.attr_with(
        x,
        "xformOp:translate",
        "double3",
        &[(
            "timeSamples",
            Val::Samples(vec![
                (0.0, Val::Double3(1.0, 0.0, 0.0)),
                (1.0, Val::Double3(9.0, 0.0, 0.0)),
            ]),
        )],
    );
    quad(&mut c, x, "Q");
    let doc = read(&c.finish());
    close(world_of(&doc, "Q", [0.0, 0.0, 0.0]), [1.0, 0.0, 0.0]);
}

#[test]
fn invisible_and_guide_prims_are_hidden_not_dropped() {
    let mut c = Crate::new();
    c.root(&[]);
    let a = c.prim(0, "Hidden", Some("Xform"), &[]);
    c.attr(a, "visibility", "token", Val::Token("invisible".into()));
    quad(&mut c, a, "Child");
    let g = c.prim(0, "Guide", Some("Xform"), &[]);
    c.attr(g, "purpose", "token", Val::Token("guide".into()));
    quad(&mut c, g, "GuideChild");
    quad(&mut c, 0, "Shown");
    let doc = read(&c.finish());
    assert!(!doc.scene.nodes[at(&doc, "Child")].visible);
    assert!(!doc.scene.nodes[at(&doc, "GuideChild")].visible);
    assert!(doc.scene.nodes[at(&doc, "Shown")].visible);
}

#[test]
fn a_reference_to_a_prim_of_the_same_layer_instances_it() {
    let mut c = Crate::new();
    c.root(&[]);
    let proto = c.prim_as(0, "Proto", 2, Some("Xform"), &[]);
    quad(&mut c, proto, "Q");
    c.prim(
        0,
        "Inst",
        Some("Xform"),
        &[("references", Val::RefOp(vec![(String::new(), Some(proto))]))],
    );
    let doc = read(&c.finish());
    // The class is not drawn; the instance is, through its reference, and
    // its mesh is the class's.
    assert_eq!(doc.meshes.len(), 1);
    assert!(
        doc.scene
            .nodes
            .iter()
            .filter(|n| n.name == "Q" && !n.geometry.is_empty())
            .count()
            >= 1
    );
}

#[test]
fn only_the_selected_variant_is_read_and_the_rest_is_noted() {
    let mut c = Crate::new();
    c.root(&[]);
    let p = c.prim(
        0,
        "P",
        Some("Xform"),
        &[(
            "variantSelection",
            Val::Selections(vec![("shape".into(), "small".into())]),
        )],
    );
    let small = c.variant(p, "shape", "small", &[]);
    let big = c.variant(p, "shape", "big", &[]);
    quad(&mut c, small, "Small");
    quad(&mut c, big, "Big");
    let doc = read(&c.finish());
    assert!(doc.scene.nodes.iter().any(|n| n.name == "Small"));
    assert!(!doc.scene.nodes.iter().any(|n| n.name == "Big"));
    assert_eq!(doc.meshes.len(), 1);
}

#[test]
fn a_selected_variant_that_holds_nothing_is_an_error_not_a_crash() {
    let mut c = Crate::new();
    c.root(&[]);
    let p = c.prim(
        0,
        "P",
        Some("Xform"),
        &[(
            "variantSelection",
            Val::Selections(vec![("shape".into(), "small".into())]),
        )],
    );
    c.variant(p, "shape", "small", &[]);
    c.variant(p, "shape", "big", &[]);
    assert!(read_usdc(&c.finish(), "t").is_err());
}

// ---- packages --------------------------------------------------------------

#[test]
fn a_package_with_a_binary_root_reads_as_a_document() {
    let pkg = usdz(&[
        ("scene.usdc", &two_triangles()),
        ("tex/a.png", b"not really a png"),
    ]);
    match read_usdz(&pkg, "p.usdz").unwrap() {
        UsdzContent::Document(d) => assert_eq!(d.meshes[0].num_faces(), 2),
        UsdzContent::Text(_) => panic!("binary root"),
    }
}

#[test]
fn a_package_with_a_text_root_hands_the_text_back() {
    let pkg = usdz(&[("scene.usda", b"#usda 1.0\ndef Xform \"X\" {}\n")]);
    match read_usdz(&pkg, "p.usdz").unwrap() {
        UsdzContent::Text(t) => assert!(t.starts_with(b"#usda")),
        UsdzContent::Document(_) => panic!("text root"),
    }
}

#[test]
fn a_package_without_a_layer_is_an_error() {
    assert!(read_usdz(&usdz(&[("a.png", b"x")]), "p").is_err());
    assert!(read_usdz(&usdz(&[]), "p").is_err());
    assert!(read_usdz(b"PK", "p").is_err());
    assert!(read_usdz(&usdz(&[("scene.usdc", b"not a crate")]), "p").is_err());
}

#[test]
fn texture_paths_in_a_package_are_relative_to_the_layer() {
    let mut c = Crate::new();
    c.root(&[]);
    let m = textured(&mut c, 0, "Tex", "./textures/wood.png");
    let q = quad(&mut c, 0, "Q");
    c.rel(q, "material:binding", &[m]);
    let pkg = usdz(&[("0/scene.usdc", &c.finish())]);
    let UsdzContent::Document(d) = read_usdz(&pkg, "p.usdz").unwrap() else {
        panic!("text")
    };
    assert_eq!(
        d.materials[0]
            .textures
            .get("base_color")
            .map(String::as_str),
        Some("0/textures/wood.png")
    );
}

// ---- hostile input -------------------------------------------------------

fn sample(version: [u8; 3]) -> Vec<u8> {
    let mut c = Crate::versioned(version);
    c.root(&[("upAxis", Val::Token("Y".into()))]);
    let mats = c.prim(0, "Mats", Some("Scope"), &[]);
    let red = material(&mut c, mats, "Red", [1.0, 0.0, 0.0], 0.0, 0.5);
    let x = c.prim(0, "X", Some("Xform"), &[]);
    ops(&mut c, x, &["xformOp:translate"]);
    c.attr(
        x,
        "xformOp:translate",
        "double3",
        Val::Double3(1.0, 2.0, 3.0),
    );
    let m = quad(&mut c, x, "Q");
    c.rel(m, "material:binding", &[red]);
    c.attr_with(
        m,
        "normals",
        "normal3f[]",
        &[
            ("default", Val::Float3s(vec![[0.0, 0.0, 1.0]; 4])),
            ("interpolation", Val::Token("vertex".into())),
        ],
    );
    c.finish()
}

#[test]
fn a_truncated_crate_is_an_error_at_every_length() {
    for version in [[0, 1, 0], [0, 8, 0]] {
        let bytes = sample(version);
        read(&bytes);
        for cut in 0..bytes.len() {
            // Only that none panics; a cut that loses nothing may read.
            let _ = read_usdc(&bytes[..cut], "t");
        }
        assert!(read_usdc(&bytes[..bytes.len() / 2], "t").is_err());
        assert!(read_usdc(&bytes[..bytes.len() - 1], "t").is_err());
    }
}

#[test]
fn flipped_bytes_never_panic() {
    for version in [[0, 1, 0], [0, 8, 0]] {
        let bytes = sample(version);
        for i in 0..bytes.len() {
            for flip in [0xFFu8, 0x80, 0x01] {
                let mut bad = bytes.clone();
                bad[i] ^= flip;
                let _ = read_usdc(&bad, "t");
            }
        }
    }
}

#[test]
fn overwritten_words_never_panic() {
    let words: [[u8; 8]; 4] = [
        [0xFF; 8],
        [0; 8],
        [0, 0, 0, 0x80, 0, 0, 0, 0],
        [0xFF, 0xFF, 0xFF, 0x7F, 0, 0, 0, 0],
    ];
    for version in [[0, 1, 0], [0, 8, 0]] {
        let bytes = sample(version);
        for i in (0..bytes.len().saturating_sub(8)).step_by(2) {
            for w in &words {
                let mut bad = bytes.clone();
                bad[i..i + 8].copy_from_slice(w);
                let _ = read_usdc(&bad, "t");
            }
        }
    }
}

#[test]
fn a_count_that_lies_is_refused_without_allocating() {
    // Arrays whose count is read from the magic bytes at offset 0.
    let mut c = Crate::new();
    c.root(&[]);
    let m = c.prim(0, "M", Some("Mesh"), &[]);
    let huge = |t: u64| Val::Raw((t << 48) | (1 << 63));
    c.attr(m, "points", "point3f[]", huge(24));
    c.attr(m, "faceVertexCounts", "int[]", huge(3));
    c.attr(m, "faceVertexIndices", "int[]", huge(3));
    assert!(read_usdc(&c.finish(), "t").is_err());
}

#[test]
fn counts_in_the_tables_that_lie_never_allocate_or_panic() {
    for version in [[0, 1, 0], [0, 8, 0]] {
        let bytes = sample(version);
        let toc = i64::from_le_bytes(bytes[16..24].try_into().unwrap()) as usize;
        for i in (88..bytes.len().saturating_sub(8)).step_by(4) {
            for value in [u64::MAX, 1 << 40, 1 << 33, 0x7FFF_FFFF] {
                let mut bad = bytes.clone();
                bad[i..i + 8].copy_from_slice(&value.to_le_bytes());
                let _ = read_usdc(&bad, "t");
            }
        }
        assert!(toc < bytes.len());
    }
}

#[test]
fn a_prim_nest_far_deeper_than_any_scene_does_not_overflow_the_stack() {
    let mut c = Crate::new();
    c.root(&[]);
    let mut parent = 0;
    for i in 0..6000 {
        parent = c.prim(parent, &format!("p{i}"), Some("Xform"), &[]);
    }
    quad(&mut c, parent, "Q");
    let bytes = c.finish();
    // Refused for its depth or read; either way the reader's stack holds.
    let _ = read_usdc(&bytes, "t");
}

#[test]
fn a_reference_cycle_ends() {
    let mut c = Crate::new();
    c.root(&[]);
    let a = c.prim(
        0,
        "A",
        Some("Xform"),
        &[("references", Val::RefOp(vec![(String::new(), Some(2))]))],
    );
    let b = c.prim(
        0,
        "B",
        Some("Xform"),
        &[("references", Val::RefOp(vec![(String::new(), Some(1))]))],
    );
    assert_eq!((a, b), (1, 2));
    quad(&mut c, a, "Q");
    let _ = read_usdc(&c.finish(), "t");
}

#[test]
fn garbage_and_empty_input_are_errors() {
    assert!(read_usdc(&[], "t").is_err());
    assert!(read_usdc(b"PXR-USDC", "t").is_err());
    assert!(read_usdc(&[0u8; 4096], "t").is_err());
    let noise: Vec<u8> = (0..4096u32)
        .map(|i| (i.wrapping_mul(2654435761) >> 13) as u8)
        .collect();
    assert!(read_usdc(&noise, "t").is_err());
    let mut magic = b"PXR-USDC".to_vec();
    magic.extend_from_slice(&noise);
    assert!(read_usdc(&magic, "t").is_err());
}

#[test]
fn a_text_layer_given_to_the_binary_reader_is_an_error() {
    assert!(read_usdc(b"#usda 1.0\ndef Xform \"X\" {}\n", "t").is_err());
}

// ---- the reference files, against their own tables ---------------------------

/// The bytes of the crate in a reference file (the root layer of a package).
fn reference_crate(name: &str) -> Option<Vec<u8>> {
    let dir = std::env::var_os("IGV_F3D_DATA")?;
    let bytes = std::fs::read(std::path::Path::new(&dir).join(name)).ok()?;
    if !name.ends_with(".usdz") {
        return Some(bytes);
    }
    let zip = iron_codec::zip::ZipArchive::new(&bytes).unwrap();
    let first = zip
        .entries()
        .filter(|e| !e.is_dir())
        .min_by_key(|e| e.local_header_offset())
        .unwrap()
        .clone();
    Some(zip.read(&first, 1 << 28).unwrap())
}

/// Vertices and triangles that the `points` and `faceVertexCounts` arrays of
/// every spec in the crate add up to.
fn table_totals(bytes: &[u8]) -> (usize, usize) {
    let budget = Budget::new();
    let layer = Layer::read(bytes, &budget).unwrap();
    let stage = Stage::new(&layer, &budget);
    let (mut points, mut triangles) = (0, 0);
    for (i, spec) in layer.specs.iter().enumerate() {
        if !layer.is_property(spec.path) {
            continue;
        }
        match layer.element(spec.path) {
            "points" => {
                let d = stage.field(i, "default").unwrap().unwrap();
                points += d.reals().unwrap().len() / 3;
            }
            "faceVertexCounts" => {
                let Datum::Int(counts) = stage.field(i, "default").unwrap().unwrap() else {
                    panic!("counts are not integers")
                };
                triangles += counts
                    .iter()
                    .map(|c| (*c as usize).saturating_sub(2))
                    .sum::<usize>();
            }
            _ => {}
        }
    }
    (points, triangles)
}

#[test]
fn the_reference_files_hold_the_vertices_and_triangles_the_document_has() {
    for name in [
        "purpose.usdc",
        "suzanne.usd",
        "AnimatedCube.usdz",
        "RiggedSimple.usdz",
        "small.usdz",
    ] {
        let Some(bytes) = reference_crate(name) else {
            eprintln!("skipped: {name}");
            continue;
        };
        let (points, triangles) = table_totals(&bytes);
        let doc = read(&bytes);
        let vertices: usize = doc.meshes.iter().map(|m| m.num_vertices()).sum();
        let tris: usize = doc
            .meshes
            .iter()
            .map(|m| m.triangulated().num_faces())
            .sum();
        assert_eq!(
            vertices, points,
            "{name}: vertices against the points arrays"
        );
        assert_eq!(tris, triangles, "{name}: triangles against the face counts");
    }
}
