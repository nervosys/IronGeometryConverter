use super::*;

fn chunk(id: u16, body: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&id.to_le_bytes());
    out.extend_from_slice(&((body.len() + 6) as u32).to_le_bytes());
    out.extend_from_slice(body);
    out
}

fn cat(parts: &[Vec<u8>]) -> Vec<u8> {
    parts.concat()
}

fn cstr(s: &str) -> Vec<u8> {
    let mut v = s.as_bytes().to_vec();
    v.push(0);
    v
}

fn f32s(v: &[f32]) -> Vec<u8> {
    v.iter().flat_map(|x| x.to_le_bytes()).collect()
}

fn points(p: &[[f32; 3]]) -> Vec<u8> {
    let mut b = (p.len() as u16).to_le_bytes().to_vec();
    for v in p {
        b.extend(f32s(v));
    }
    chunk(POINT_ARRAY, &b)
}

fn faces(f: &[[u16; 3]], sub: &[Vec<u8>]) -> Vec<u8> {
    let mut b = (f.len() as u16).to_le_bytes().to_vec();
    for t in f {
        for i in t {
            b.extend(i.to_le_bytes());
        }
        b.extend(0u16.to_le_bytes());
    }
    b.extend(sub.concat());
    chunk(FACE_ARRAY, &b)
}

fn mat_group(name: &str, list: &[u16]) -> Vec<u8> {
    let mut b = cstr(name);
    b.extend((list.len() as u16).to_le_bytes());
    for i in list {
        b.extend(i.to_le_bytes());
    }
    chunk(MSH_MAT_GROUP, &b)
}

fn smoothing(groups: &[u32]) -> Vec<u8> {
    chunk(
        SMOOTH_GROUP,
        &groups
            .iter()
            .flat_map(|g| g.to_le_bytes())
            .collect::<Vec<u8>>(),
    )
}

fn uvs(u: &[[f32; 2]]) -> Vec<u8> {
    let mut b = (u.len() as u16).to_le_bytes().to_vec();
    for v in u {
        b.extend(f32s(v));
    }
    chunk(TEX_VERTS, &b)
}

fn object(name: &str, parts: &[Vec<u8>]) -> Vec<u8> {
    let mut b = cstr(name);
    b.extend(chunk(TRI_OBJECT, &parts.concat()));
    chunk(NAMED_OBJECT, &b)
}

fn file(mdata: &[Vec<u8>], extra: &[Vec<u8>]) -> Vec<u8> {
    let mut body = chunk(MDATA, &mdata.concat());
    body.extend(extra.concat());
    chunk(MAIN, &body)
}

fn read(bytes: &[u8]) -> Result<Document<f64>> {
    ThreeDsImporter.read(bytes, &ImportContext::default())
}

fn triangle_file() -> Vec<u8> {
    file(
        &[object(
            "Tri",
            &[
                points(&[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
                faces(&[[0, 1, 2]], &[]),
            ],
        )],
        &[],
    )
}

const CUBE_FACES: [[u16; 3]; 12] = [
    [0, 2, 3],
    [0, 3, 1],
    [4, 5, 7],
    [4, 7, 6],
    [0, 1, 5],
    [0, 5, 4],
    [2, 6, 7],
    [2, 7, 3],
    [0, 4, 6],
    [0, 6, 2],
    [1, 3, 7],
    [1, 7, 5],
];

fn cube_points() -> Vec<[f32; 3]> {
    (0..8)
        .map(|i| {
            [
                if i & 1 == 0 { -1.0 } else { 1.0 },
                if i & 2 == 0 { -1.0 } else { 1.0 },
                if i & 4 == 0 { -1.0 } else { 1.0 },
            ]
        })
        .collect()
}

fn cube(groups: &[u32], extra: &[Vec<u8>]) -> Vec<u8> {
    let first: Vec<u16> = (0..6).collect();
    let second: Vec<u16> = (6..12).collect();
    let mut sub = vec![mat_group("red", &first), mat_group("blue", &second)];
    sub.push(smoothing(groups));
    let mut mdata = vec![
        material("red", 255, 0, 0),
        material("blue", 0, 0, 255),
        object("Cube", &[points(&cube_points()), faces(&CUBE_FACES, &sub)]),
    ];
    mdata.extend_from_slice(extra);
    file(&mdata, &[])
}

fn material(name: &str, r: u8, g: u8, b: u8) -> Vec<u8> {
    chunk(
        MAT_ENTRY,
        &cat(&[
            chunk(MAT_NAME, &cstr(name)),
            chunk(MAT_DIFFUSE, &chunk(0x0011, &[r, g, b])),
        ]),
    )
}

#[test]
fn reads_one_triangle() {
    let doc = read(&triangle_file()).unwrap();
    assert_eq!(doc.meshes.len(), 1);
    let mesh = &doc.meshes[0];
    assert_eq!((mesh.num_vertices(), mesh.num_faces()), (3, 1));
    assert_eq!(mesh.name, "Tri");
    assert_eq!(mesh.positions[1].x(), 1.0);
    assert_eq!(doc.scene.len(), 1);
    assert!(!mesh.attributes.contains(names::NORMAL));
    assert!(!doc.provenance.is_empty());
}

#[test]
fn two_materials_assign_per_face() {
    let doc = read(&cube(&[1; 12], &[])).unwrap();
    assert_eq!(doc.materials.len(), 2);
    assert_eq!(doc.materials[0].base_color, [1.0, 0.0, 0.0, 1.0]);
    let ids = doc.meshes[0]
        .attributes
        .get(names::MATERIAL)
        .and_then(|a| a.data.as_ints())
        .unwrap()
        .to_vec();
    assert_eq!(ids.len(), 12);
    assert!(ids[..6].iter().all(|i| *i == 0));
    assert!(ids[6..].iter().all(|i| *i == 1));
}

#[test]
fn one_smoothing_group_shares_vertices_and_normals() {
    let doc = read(&cube(&[1; 12], &[])).unwrap();
    let mesh = &doc.meshes[0];
    assert_eq!(mesh.num_vertices(), 8);
    let normals = mesh.attributes.vec3(names::NORMAL).unwrap();
    for (p, n) in mesh.positions.iter().zip(normals) {
        assert!((n.length() - 1.0).abs() < 1e-9);
        assert!(p.dot(*n) > 0.0, "normal points outward");
    }
}

#[test]
fn different_smoothing_groups_split_vertices() {
    let groups: Vec<u32> = (0..12).map(|f| if f < 6 { 1 } else { 2 }).collect();
    let doc = read(&cube(&groups, &[])).unwrap();
    let mesh = &doc.meshes[0];
    // Vertex 0 and 3 touch only... compute the expected count from the data.
    let mut keys = std::collections::HashSet::new();
    for (f, tri) in CUBE_FACES.iter().enumerate() {
        for v in tri {
            keys.insert((*v, groups[f]));
        }
    }
    assert_eq!(mesh.num_vertices(), keys.len());
    assert!(mesh.num_vertices() > 8);
    assert_eq!(
        mesh.attributes.vec3(names::NORMAL).unwrap().len(),
        keys.len()
    );
}

#[test]
fn flat_faces_get_their_own_vertices() {
    let doc = read(&cube(&[0; 12], &[])).unwrap();
    let mesh = &doc.meshes[0];
    assert_eq!(mesh.num_vertices(), 36);
    let normals = mesh.attributes.vec3(names::NORMAL).unwrap();
    for f in 0..12 {
        let n = mesh.face_normal(f).unwrap();
        let got = normals[mesh.face(f)[0] as usize];
        assert!((n.dot(got) - 1.0).abs() < 1e-9);
    }
}

#[test]
fn texture_coordinates_follow_split_vertices() {
    let u = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]];
    let bytes = file(
        &[object(
            "Tri",
            &[
                points(&[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
                faces(&[[0, 1, 2]], &[smoothing(&[1])]),
                uvs(&u),
            ],
        )],
        &[],
    );
    let doc = read(&bytes).unwrap();
    let got = doc.meshes[0].attributes.vec2(names::UV).unwrap();
    assert_eq!(got.len(), 3);
    assert_eq!(got[1].x(), 1.0);
    assert_eq!(got[2].y(), 1.0);
}

#[test]
fn master_scale_scales_positions() {
    let bytes = file(
        &[
            chunk(MASTER_SCALE, &f32s(&[2.0])),
            object(
                "Tri",
                &[
                    points(&[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
                    faces(&[[0, 1, 2]], &[]),
                ],
            ),
        ],
        &[],
    );
    let doc = read(&bytes).unwrap();
    assert_eq!(doc.meshes[0].positions[1].x(), 2.0);
    assert_eq!(doc.meshes[0].positions[2].y(), 2.0);
}

#[test]
fn material_properties() {
    let entry = chunk(
        MAT_ENTRY,
        &cat(&[
            chunk(MAT_NAME, &cstr("glass")),
            chunk(MAT_DIFFUSE, &chunk(0x0013, &f32s(&[0.25, 0.5, 0.75]))),
            chunk(MAT_TRANSPARENCY, &chunk(0x0030, &25u16.to_le_bytes())),
            chunk(MAT_SHININESS, &chunk(0x0031, &f32s(&[80.0]))),
            chunk(MAT_TWO_SIDE, &[]),
            chunk(MAT_TEXMAP, &cat(&[chunk(MAT_MAPNAME, &cstr("glass.png"))])),
        ]),
    );
    let doc = read(&file(&[entry], &[])).unwrap();
    let m = &doc.materials[0];
    assert_eq!(m.name, "glass");
    // The float twin holds display values too: sRGB 0.25/0.5/0.75 in linear.
    let want = [0.050876, 0.214041, 0.522522, 0.75];
    for (got, want) in m.base_color.iter().zip(want) {
        assert!((got - want).abs() < 1e-5, "{:?}", m.base_color);
    }
    assert!((m.roughness - 0.2).abs() < 1e-6);
    assert!(m.double_sided);
    assert_eq!(
        m.textures.get("base_color").map(String::as_str),
        Some("glass.png")
    );
}

#[test]
fn colours_are_decoded_from_srgb_and_the_main_chunk_wins() {
    let diffuse = |chunks: &[Vec<u8>]| {
        let entry = chunk(
            MAT_ENTRY,
            &cat(&[
                chunk(MAT_NAME, &cstr("m")),
                chunk(MAT_DIFFUSE, &cat(chunks)),
            ]),
        );
        let doc = read(&file(&[entry], &[])).unwrap();
        doc.materials[0].base_color
    };
    // A gamma-encoded byte colour alone is converted from sRGB.
    let c = diffuse(&[chunk(0x0011, &[255, 128, 0])]);
    assert_eq!(c[0], 1.0);
    assert!((c[1] - 0.2158605).abs() < 1e-5, "{c:?}");
    assert_eq!(c[2], 0.0);
    // Gamma-encoded floats too.
    let c = diffuse(&[chunk(0x0010, &f32s(&[0.5, 0.5, 0.5]))]);
    assert!((c[0] - 0.2140411).abs() < 1e-5, "{c:?}");
    // The twin chunk alone is display values too, as real files write it.
    let c = diffuse(&[chunk(0x0012, &[255, 128, 0])]);
    assert!((c[1] - 0.2158605).abs() < 1e-5, "{c:?}");
    // With both written, the main chunk is used, whichever comes first.
    let main = chunk(0x0011, &[255, 255, 255]);
    let twin = chunk(0x0012, &[51, 102, 153]);
    let want = [1.0, 1.0, 1.0, 1.0];
    assert_eq!(diffuse(&[main.clone(), twin.clone()]), want);
    assert_eq!(diffuse(&[twin, main]), want);
}

fn node_tag(name: &str, id: u16, parent: u16) -> Vec<u8> {
    let mut hdr = cstr(name);
    hdr.extend(0u16.to_le_bytes());
    hdr.extend(0u16.to_le_bytes());
    hdr.extend(parent.to_le_bytes());
    chunk(
        OBJECT_NODE_TAG,
        &cat(&[
            chunk(NODE_ID, &id.to_le_bytes()),
            chunk(NODE_HDR, &hdr),
            chunk(PIVOT, &f32s(&[1.0, 2.0, 3.0])),
        ]),
    )
}

#[test]
fn keyframer_builds_the_node_tree() {
    let tri = |name: &str| {
        object(
            name,
            &[
                points(&[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
                faces(&[[0, 1, 2]], &[]),
            ],
        )
    };
    let kf = chunk(
        KFDATA,
        &cat(&[node_tag("Child", 1, 0), node_tag("Parent", 0, 0xFFFF)]),
    );
    let doc = read(&file(&[tri("Parent"), tri("Child")], &[kf])).unwrap();
    assert_eq!(doc.scene.len(), 2);
    let parent = doc.scene.find_by_name("Parent").unwrap();
    let child = doc.scene.find_by_name("Child").unwrap();
    assert_eq!(doc.scene.nodes[child].parent, Some(parent));
    assert_eq!(doc.scene.roots, vec![parent]);
    assert_eq!(
        doc.scene.nodes[child]
            .metadata
            .get("3ds.pivot")
            .map(String::as_str),
        Some("1 2 3")
    );
    assert_eq!(doc.scene.flatten().len(), 2);
}

#[test]
fn child_chunk_past_its_parent_is_an_error() {
    let mut inner = chunk(MASTER_SCALE, &f32s(&[1.0]));
    inner[2..6].copy_from_slice(&1000u32.to_le_bytes());
    let bytes = chunk(MAIN, &chunk(MDATA, &inner));
    let err = read(&bytes).unwrap_err().to_string();
    assert!(err.contains("remain in its parent"), "{err}");
}

#[test]
fn main_chunk_must_fit_the_file() {
    let mut bytes = triangle_file();
    bytes.truncate(bytes.len() - 1);
    assert!(read(&bytes).is_err());
    assert!(read(b"nope").is_err());
    assert!(read(&[]).is_err());
}

#[test]
fn face_past_the_points_is_an_error() {
    let bytes = file(
        &[object(
            "Bad",
            &[points(&[[0.0; 3], [1.0; 3]]), faces(&[[0, 1, 2]], &[])],
        )],
        &[],
    );
    assert!(read(&bytes).is_err());
}

#[test]
fn deep_nesting_is_bounded() {
    let mut body = chunk(MASTER_SCALE, &f32s(&[1.0]));
    for _ in 0..200 {
        body = chunk(MDATA, &body);
    }
    let err = read(&chunk(MAIN, &body)).unwrap_err().to_string();
    assert!(err.contains("nest deeper"), "{err}");
}

#[test]
fn truncation_and_corruption_never_panic() {
    let groups: Vec<u32> = (0..12).map(|f| 1 << (f % 3)).collect();
    let kf = chunk(KFDATA, &node_tag("Cube", 0, 0xFFFF));
    let bytes = cube(&groups, &[]);
    let with_kf = file(
        &[object(
            "Cube",
            &[
                points(&cube_points()),
                faces(&CUBE_FACES, &[smoothing(&groups)]),
            ],
        )],
        &[kf],
    );
    for sample in [triangle_file(), bytes, with_kf] {
        for len in 0..sample.len() {
            let _ = read(&sample[..len]);
        }
        for i in 0..sample.len() {
            let mut flipped = sample.clone();
            flipped[i] ^= 0xFF;
            let _ = read(&flipped);
            flipped[i] = sample[i].wrapping_add(1);
            let _ = read(&flipped);
        }
    }
}
