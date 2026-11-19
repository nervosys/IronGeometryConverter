//! Textures of a package as embedded images, on packages built here.

use super::*;
use crate::gltf::parse_embedded_reference;
use iron_codec::zip::ZipWriter;

const PNG: &[u8] = b"\x89PNG\r\n\x1a\nfake png";
const JPEG: &[u8] = b"\xFF\xD8\xFF\xE0fake jpeg";

const LAYER: &str = "#usda 1.0\n(\n    upAxis = \"Y\"\n)\n\
    def Xform \"World\"\n{\n\
        def Material \"M\"\n    {\n\
            token outputs:surface.connect = </World/M/Surface.outputs:surface>\n\
            def Shader \"Surface\"\n        {\n\
                uniform token info:id = \"UsdPreviewSurface\"\n\
                color3f inputs:diffuseColor.connect = </World/M/Base.outputs:rgb>\n\
                normal3f inputs:normal.connect = </World/M/Normal.outputs:rgb>\n\
                float inputs:occlusion.connect = </World/M/Occ.outputs:r>\n\
                color3f inputs:emissiveColor.connect = </World/M/Glow.outputs:rgb>\n\
                token outputs:surface\n\
            }\n\
            def Shader \"Base\"\n        {\n\
                uniform token info:id = \"UsdUVTexture\"\n\
                asset inputs:file = @./tex/a.png@\n\
                float3 outputs:rgb\n\
            }\n\
            def Shader \"Normal\"\n        {\n\
                uniform token info:id = \"UsdUVTexture\"\n\
                asset inputs:file = @../shared/b.jpg@\n\
                float3 outputs:rgb\n\
            }\n\
            def Shader \"Occ\"\n        {\n\
                uniform token info:id = \"UsdUVTexture\"\n\
                asset inputs:file = @tex/missing.png@\n\
                float outputs:r\n\
            }\n\
            def Shader \"Glow\"\n        {\n\
                uniform token info:id = \"UsdUVTexture\"\n\
                asset inputs:file = @tex/../tex/a.png@\n\
                float3 outputs:rgb\n\
            }\n\
        }\n\
        def Mesh \"m\"\n    {\n\
            point3f[] points = [(0,0,0), (1,0,0), (0,1,0)]\n\
            int[] faceVertexCounts = [3]\n\
            int[] faceVertexIndices = [0, 1, 2]\n\
            rel material:binding = </World/M>\n\
        }\n\
    }\n";

fn package(root: &str, members: &[(&str, &[u8])]) -> Vec<u8> {
    let mut zip = ZipWriter::new();
    zip.add(root, LAYER.as_bytes(), 0).unwrap();
    for (name, data) in members {
        zip.add(name, data, 8).unwrap();
    }
    zip.finish()
}

fn context() -> ImportContext {
    ImportContext {
        file_name: Some("pkg.usdz".into()),
        ..Default::default()
    }
}

#[test]
fn package_textures_become_embedded_images() {
    let bytes = package(
        "scene/main.usda",
        &[
            ("scene/tex/a.png", PNG),
            ("shared/b.jpg", JPEG),
            ("unused.png", PNG),
        ],
    );
    let (doc, images) = UsdBinaryImporter
        .read_with_images(&bytes, &context())
        .unwrap();
    // `./tex/a.png` and `tex/../tex/a.png` are one member, one image.
    assert_eq!(images.len(), 2);
    assert_eq!(images[0].mime_type, "image/png");
    assert_eq!(images[0].bytes, PNG);
    assert_eq!(images[0].name.as_deref(), Some("scene/tex/a.png"));
    assert_eq!(images[1].mime_type, "image/jpeg");
    assert_eq!(images[1].bytes, JPEG);

    let m = &doc.materials[0];
    assert_eq!(m.textures["base_color"], embedded_reference(0));
    assert_eq!(m.textures["emissive"], embedded_reference(0));
    assert_eq!(m.textures["normal"], embedded_reference(1));
    assert_eq!(parse_embedded_reference(&m.textures["normal"]), Some(1));
    // A path with no member stays a path, relative to the root layer, and the
    // provenance names it.
    assert_eq!(m.textures["occlusion"], "scene/tex/missing.png");
    let notes: Vec<&str> = doc.provenance.iter().map(|r| r.detail.as_str()).collect();
    assert!(
        notes
            .iter()
            .any(|n| n.contains("scene/tex/missing.png") && n.contains("no member")),
        "{notes:?}"
    );
    assert!(
        notes.iter().any(|n| n.contains("2 texture image(s)")),
        "{notes:?}"
    );

    // The plain reader gives the same document.
    let plain = UsdBinaryImporter.read(&bytes, &context()).unwrap();
    assert_eq!(plain.materials, doc.materials);
    assert_eq!(plain.provenance, doc.provenance);
}

#[test]
fn a_root_at_the_top_of_the_package_resolves_beside_itself() {
    let bytes = package("main.usda", &[("tex/a.png", PNG), ("shared/b.jpg", JPEG)]);
    let (doc, images) = UsdBinaryImporter
        .read_with_images(&bytes, &context())
        .unwrap();
    // `../shared/b.jpg` climbs out of the package, so it names nothing and is
    // kept as stated.
    assert_eq!(images.len(), 1);
    let m = &doc.materials[0];
    assert_eq!(m.textures["base_color"], "embedded:0");
    assert_eq!(m.textures["normal"], "../shared/b.jpg");
}

#[test]
fn a_directory_is_not_an_image() {
    let mut zip = ZipWriter::new();
    zip.add("main.usda", LAYER.as_bytes(), 0).unwrap();
    zip.add("tex/a.png/", b"", 0).unwrap();
    let (doc, images) = UsdBinaryImporter
        .read_with_images(&zip.finish(), &context())
        .unwrap();
    assert!(images.is_empty());
    assert_eq!(doc.materials[0].textures["base_color"], "tex/a.png");
}

#[test]
fn image_formats_the_signature_does_not_know_go_by_extension() {
    assert_eq!(image_mime("a.EXR", b"v/1\x01"), "image/x-exr");
    assert_eq!(image_mime("a.png", b"\x89PNG"), "image/png");
    assert_eq!(image_mime("a.bin", b"?"), "application/octet-stream");
}
