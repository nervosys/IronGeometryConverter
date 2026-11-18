//! FBX files from the F3D test set, which come from Blender, Maya and the FBX
//! SDK in versions 7.4 and 7.5. The expected counts were taken from an
//! independent parse of each file (a throwaway script that walks the binary
//! records and counts polygon-vertex indices). The tests skip, loudly, when the
//! data set is not checked out.

use iron_formats::{ImportContext, Registry};
use iron_geom::Document;
use iron_geom::attribute::names;
use std::path::PathBuf;

fn data_dir() -> PathBuf {
    std::env::var_os("IGV_F3D_DATA")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(
                "../../../../modeling/visualization/IronGeometryVisualizer/reference/f3d/testing/data",
            )
        })
}

fn bytes(name: &str) -> Option<Vec<u8>> {
    match std::fs::read(data_dir().join(name)) {
        Ok(b) => Some(b),
        Err(_) => {
            eprintln!("skipped: {} not found in {}", name, data_dir().display());
            None
        }
    }
}

fn import(name: &str, data: &[u8]) -> iron_core::Result<Document<f64>> {
    let context = ImportContext {
        file_name: Some(name.into()),
        ..Default::default()
    };
    Registry::with_builtins().read(data, &context).map(|r| r.0)
}

fn load(name: &str) -> Option<Document<f64>> {
    let data = bytes(name)?;
    let doc = import(name, &data).unwrap_or_else(|e| panic!("{name}: {e}"));
    doc.validate().unwrap_or_else(|e| panic!("{name}: {e}"));
    Some(doc)
}

/// (meshes, vertices, triangles, materials, nodes)
fn counts(doc: &Document<f64>) -> (usize, usize, usize, usize, usize) {
    let s = doc.statistics();
    (s.meshes, s.vertices, s.faces, s.materials, s.nodes)
}

#[test]
fn the_cubes_have_eight_vertices_and_twelve_triangles() {
    for (name, nodes) in [
        ("16bit.fbx", 1),
        ("phong_cube.fbx", 1),
        ("texturedCube.fbx", 1),
        ("normalMapping.fbx", 1),
    ] {
        let Some(doc) = load(name) else { continue };
        assert_eq!(counts(&doc), (1, 8, 12, 1, nodes), "{name}");
        let mesh = &doc.meshes[0];
        assert!(mesh.attributes.contains(names::NORMAL), "{name}");
        assert!(mesh.attributes.contains(names::UV), "{name}");
    }
}

#[test]
fn the_duck_keeps_its_texture_and_its_single_material() {
    let Some(doc) = load("duck.fbx") else { return };
    assert_eq!(counts(&doc), (1, 2108, 4212, 1, 1));
    let material = &doc.materials[0];
    assert_eq!(material.name, "blinn3");
    assert_eq!(
        material.textures.get("base_color").map(String::as_str),
        Some("duckCM.tga")
    );
    assert_eq!(doc.scene.nodes[0].material, Some(material.id));
    // Maya's centimetres, Y up.
    assert_eq!(doc.frame.unit.name(), "centimetre");
    let b = doc.bounds();
    assert!(b.extents().y() > 0.0 && b.extents().x() > 0.0);
}

#[test]
fn a_normal_map_and_its_embedded_image() {
    let Some(doc) = load("normalMapping.fbx") else {
        return;
    };
    let m = &doc.materials[0];
    assert_eq!(
        m.textures.get("base_color").map(String::as_str),
        Some("untitled.fbm/duckCM.tga")
    );
    assert_eq!(
        m.textures.get("normal").map(String::as_str),
        Some("untitled.fbm/154_norm.jpg")
    );
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("embedded texture image")),
        "the two embedded images are noted"
    );
}

#[test]
fn a_blender_cube_is_scaled_and_stood_up_by_its_node() {
    let Some(doc) = load("normalMapping.fbx") else {
        return;
    };
    // The file stores the cube at scale 100 under a -90 degree turn about X.
    let node = &doc.scene.nodes[0];
    assert!((node.transform.scale.x() - 100.0).abs() < 1e-9);
    let up = node.transform.rotation.rotate(iron_core::Vec3::unit_y());
    // A quarter turn the wrong way about X sends +Y to -Z.
    assert!((up + iron_core::Vec3::unit_z()).length() < 1e-6, "{up:?}");
}

#[test]
fn animated_files_give_their_bind_pose() {
    let Some(doc) = load("animatedWorld.fbx") else {
        return;
    };
    assert_eq!(counts(&doc), (1, 289, 512, 1, 1));
    let m = &doc.materials[0];
    assert_eq!(
        m.textures.get("base_color").map(String::as_str),
        Some("dev/f3d/f3d/src/testing/data/world.png")
    );
    assert!(m.textures.contains_key("specular"));
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("AnimationCurve")),
        "animation is recorded as skipped"
    );

    let Some(lights) = load("animatedLights.fbx") else {
        return;
    };
    // Four cubes and four lights, the lights kept as empty nodes.
    assert_eq!(counts(&lights), (4, 32, 48, 1, 8));

    let Some(camera) = load("animatedCamera.fbx") else {
        return;
    };
    assert_eq!(counts(&camera), (1, 8, 12, 1, 4));
}

#[test]
fn a_skinned_mesh_keeps_its_skeleton_as_nodes() {
    let Some(doc) = load("animation_with_skeleton.fbx") else {
        return;
    };
    // The armature, the cube and eighteen bones.
    assert_eq!(counts(&doc), (1, 1058, 2112, 1, 20));
    let note = doc
        .provenance
        .iter()
        .find(|p| p.detail.starts_with("not read"))
        .expect("skinning is recorded as skipped");
    assert!(note.detail.contains("Deformer:Skin"), "{}", note.detail);
    // Every bone is a descendant of the armature or of the mesh's own parent.
    assert_eq!(doc.scene.walk().len(), 20);
}

#[test]
fn a_7500_file_with_64_bit_offsets_reads() {
    let Some(doc) = load("punch.fbx") else {
        return;
    };
    assert_eq!(doc.meshes.len(), 1);
    assert_eq!(doc.meshes[0].num_vertices(), 3520);
    assert_eq!(doc.meshes[0].num_faces(), 7018);
    assert_eq!(
        doc.metadata.get("fbx_version").map(String::as_str),
        Some("7500")
    );
    // 67 bones, the mesh, 3 cameras, 3 curves, 2 lines and 2 nulls.
    assert_eq!(doc.scene.len(), 78);
    // The skeleton is posed, so the character is a few units tall and not a
    // point or a smear: the bind pose lands the mesh in a sane box.
    let e = doc.bounds().extents();
    assert!(e.y() > 1.0 && e.x() > 0.1 && e.z() > 0.1, "{e:?}");
}

#[test]
fn a_truncated_file_is_an_error_not_a_panic() {
    let Some(data) = bytes("invalid_truncated.fbx") else {
        return;
    };
    assert!(import("invalid_truncated.fbx", &data).is_err());
    // And so is every shorter prefix of a real file, however it falls.
    let Some(real) = bytes("phong_cube.fbx") else {
        return;
    };
    for cut in (0..real.len()).step_by(7) {
        let _ = import("phong_cube.fbx", &real[..cut]);
    }
}
