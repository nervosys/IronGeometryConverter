//! Binary USD through the registry, on real files from the F3D reference set:
//! detection, the crate reader, and a USDZ whose root layer is text handed on
//! to the USDA reader. Skips (loudly) when the data is not checked out; set
//! `IGV_F3D_DATA` to its absolute path.

use iron_formats::gltf::{EmbeddedImage, parse_embedded_reference};
use iron_formats::usdc::UsdBinaryImporter;
use iron_formats::{Format, ImportContext, Importer, Registry};
use iron_geom::Document;
use std::collections::BTreeSet;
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

fn read(name: &str) -> Option<(Document<f64>, Format)> {
    let bytes = match std::fs::read(data_dir().join(name)) {
        Ok(b) => b,
        Err(_) => {
            eprintln!("skipped: {name} not found in {}", data_dir().display());
            return None;
        }
    };
    let context = ImportContext {
        file_name: Some(name.into()),
        ..Default::default()
    };
    let (document, detection) = Registry::with_builtins()
        .read(&bytes, &context)
        .unwrap_or_else(|e| panic!("{name}: {e}"));
    document
        .validate()
        .unwrap_or_else(|e| panic!("{name}: {e}"));
    Some((document, detection.format))
}

fn triangles(document: &Document<f64>) -> usize {
    document
        .meshes
        .iter()
        .map(|m| m.triangulated().num_faces())
        .sum()
}

#[test]
fn a_crate_file_reads_through_the_port() {
    let Some((document, format)) = read("purpose.usdc") else {
        return;
    };
    assert_eq!(format, Format::UsdBinary);
    assert_eq!(triangles(&document), 14300);
}

#[test]
fn a_binary_dot_usd_is_detected_by_its_magic() {
    let Some((document, format)) = read("suzanne.usd") else {
        return;
    };
    assert_eq!(format, Format::UsdBinary);
    assert_eq!(triangles(&document), 968);
}

#[test]
fn a_package_reads_with_its_material() {
    let Some((document, format)) = read("AnimatedCube.usdz") else {
        return;
    };
    assert_eq!(format, Format::UsdBinary);
    assert_eq!(triangles(&document), 12);
    assert_eq!(document.materials.len(), 1);
}

#[test]
fn a_package_with_a_text_root_goes_to_the_usda_reader() {
    let Some((document, format)) = read("McUsd.usdz") else {
        return;
    };
    assert_eq!(format, Format::UsdBinary);
    assert!(
        document
            .provenance
            .iter()
            .any(|r| r.detail.contains("root layer is USDA text")),
        "{:?}",
        document.provenance
    );
}

fn read_images(name: &str) -> Option<(Document<f64>, Vec<EmbeddedImage>)> {
    let bytes = std::fs::read(data_dir().join(name)).ok()?;
    let context = ImportContext {
        file_name: Some(name.into()),
        ..Default::default()
    };
    let (document, images) = UsdBinaryImporter
        .read_with_images(&bytes, &context)
        .unwrap_or_else(|e| panic!("{name}: {e}"));
    document
        .validate()
        .unwrap_or_else(|e| panic!("{name}: {e}"));
    Some((document, images))
}

/// Every texture reference of the document, as image indices.
fn referenced(document: &Document<f64>) -> BTreeSet<usize> {
    document
        .materials
        .iter()
        .flat_map(|m| m.textures.values())
        .map(|t| parse_embedded_reference(t).unwrap_or_else(|| panic!("`{t}` is not embedded")))
        .collect()
}

#[test]
fn a_crate_package_embeds_its_textures() {
    let Some((document, images)) = read_images("AnimatedCube.usdz") else {
        eprintln!("skipped: AnimatedCube.usdz");
        return;
    };
    assert_eq!(document.materials.len(), 1);
    assert_eq!(images.len(), 2);
    assert!(images.iter().all(|i| i.mime_type == "image/png"));
    assert!(images.iter().all(|i| i.bytes.starts_with(b"\x89PNG")));
    let textures = &document.materials[0].textures;
    assert_eq!(textures["base_color"], "embedded:0");
    assert_eq!(textures["metallic_roughness"], "embedded:1");
    assert_eq!(referenced(&document), BTreeSet::from([0, 1]));
    // The plain reader gives the same document.
    let (plain, _) = read("AnimatedCube.usdz").unwrap();
    assert_eq!(plain.materials, document.materials);
}

#[test]
fn a_text_root_package_embeds_its_textures() {
    let Some((document, images)) = read_images("McUsd.usdz") else {
        eprintln!("skipped: McUsd.usdz");
        return;
    };
    assert_eq!(document.materials.len(), 23);
    assert_eq!(images.len(), 74);
    for image in &images {
        assert!(
            matches!(image.mime_type.as_str(), "image/png" | "image/jpeg"),
            "{:?}",
            image.name
        );
        assert!(!image.bytes.is_empty());
    }
    // Every texture is an embedded image, and every image is used.
    assert_eq!(referenced(&document), (0..images.len()).collect());
    let grass = document
        .materials
        .iter()
        .find(|m| m.name == "grass_block_top")
        .expect("grass_block_top");
    assert!(grass.textures.contains_key("base_color"));
    assert!(grass.textures.contains_key("normal"));
    // A cut-out material keeps its mask and shares one image for colour and
    // opacity.
    let fern = document
        .materials
        .iter()
        .find(|m| m.name == "fern")
        .expect("fern");
    assert_eq!(fern.extras["alpha_mode"], "MASK");
    assert_eq!(fern.textures["base_color"], fern.textures["opacity"]);
    // Every mesh node is bound to a material.
    assert!(document.scene.nodes.iter().all(|n| n.material.is_some()));
    // No path was left behind for the viewer to look for.
    assert!(
        !document
            .provenance
            .iter()
            .any(|r| r.detail.contains("name no member")),
        "{:?}",
        document.provenance
    );
}

/// A crate in a package and the same stage as text read to equal materials:
/// the text is written by hand to say what the crate of `AnimatedCube.usdz`
/// holds (a base colour image, and one image for metalness and roughness).
#[test]
fn the_text_and_crate_readers_agree_on_a_material() {
    let Some((crate_doc, _)) = read_images("AnimatedCube.usdz") else {
        eprintln!("skipped: AnimatedCube.usdz");
        return;
    };
    let bytes = std::fs::read(data_dir().join("AnimatedCube.usdz")).unwrap();
    let archive = iron_codec::zip::ZipArchive::new(&bytes).unwrap();
    let names: Vec<String> = archive.entries().map(|e| e.name.clone()).collect();
    let find = |suffix: &str| {
        names
            .iter()
            .find(|n| n.ends_with(suffix))
            .unwrap_or_else(|| panic!("no member ends with {suffix}: {names:?}"))
            .clone()
    };
    let (base, packed) = (
        find("AnimatedCube_BaseColor.png"),
        find("AnimatedCube_MetallicRoughness.png"),
    );
    let tex = |name: &str, file: &str| {
        format!(
            "def Shader \"{name}\"\n{{\n\
                uniform token info:id = \"UsdUVTexture\"\n\
                asset inputs:file = @./{file}@\n\
                float3 outputs:rgb\n float outputs:g\n float outputs:b\n\
            }}\n"
        )
    };
    let text = format!(
        "#usda 1.0\n(\n upAxis = \"Y\"\n)\n\
         def Xform \"World\"\n{{\n\
         def Material \"AnimatedCube\"\n{{\n\
             token outputs:surface.connect = </World/AnimatedCube/Surface.outputs:surface>\n\
             def Shader \"Surface\"\n{{\n\
                 uniform token info:id = \"UsdPreviewSurface\"\n\
                 color3f inputs:diffuseColor.connect = </World/AnimatedCube/Base.outputs:rgb>\n\
                 float inputs:metallic.connect = </World/AnimatedCube/Packed.outputs:b>\n\
                 float inputs:roughness.connect = </World/AnimatedCube/Packed.outputs:g>\n\
                 token outputs:surface\n\
             }}\n{}{}}}\n\
         def Mesh \"m\"\n{{\n\
             point3f[] points = [(0,0,0), (1,0,0), (0,1,0)]\n\
             int[] faceVertexCounts = [3]\n\
             int[] faceVertexIndices = [0, 1, 2]\n\
             rel material:binding = </World/AnimatedCube>\n\
         }}\n}}\n",
        tex("Base", &base),
        tex("Packed", &packed)
    );
    let text_doc = iron_formats::usda::UsdaImporter
        .read(text.as_bytes(), &ImportContext::default())
        .unwrap();
    let (mut a, mut b) = (
        crate_doc.materials[0].clone(),
        text_doc.materials[0].clone(),
    );
    // Same material but for the ids, and the paths: the crate came from a
    // package, so its textures are already embedded references; compare the
    // text reader's paths with what the crate's were before embedding.
    a.id = b.id;
    a.textures.clear();
    let paths = std::mem::take(&mut b.textures);
    assert_eq!(a, b);
    assert_eq!(paths["base_color"], base);
    assert_eq!(paths["metallic_roughness"], packed);
}

#[test]
fn a_text_layer_reads_its_textured_material() {
    let Some((document, format)) = read("two_quads_interp.usda") else {
        return;
    };
    assert_eq!(format, Format::Usda);
    assert_eq!(document.materials.len(), 1);
    let m = &document.materials[0];
    assert_eq!(m.name, "ColorTexture");
    assert_eq!(m.roughness, 0.2);
    assert_eq!(m.textures["base_color"], "16bit.png");
    assert_eq!(m.textures.len(), 1);
    assert_eq!(document.scene.nodes[0].material, Some(m.id));
}

#[test]
fn a_text_layer_reads_a_packed_map_and_a_bound_mesh() {
    let Some((document, format)) = read("Teapot.usd") else {
        return;
    };
    assert_eq!(format, Format::Usda);
    assert_eq!(document.materials.len(), 1);
    let m = &document.materials[0];
    assert_eq!(m.name, "PorcelainFlowers");
    assert_eq!(m.ior, 1.327);
    assert_eq!(m.textures["base_color"], "textures/tea_set_01_diff_2k.jpg");
    // One image drives metalness and roughness; the same one is the occlusion.
    assert_eq!(
        m.textures["metallic_roughness"],
        "textures/tea_set_01_arm_2k.jpg"
    );
    assert_eq!(m.textures["occlusion"], m.textures["metallic_roughness"]);
    assert_eq!(m.textures.len(), 3);
    assert_eq!(document.scene.nodes[0].material, Some(m.id));
}
