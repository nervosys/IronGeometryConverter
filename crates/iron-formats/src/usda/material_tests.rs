//! Tests of the material reader and writer on hand-written USDA.

use super::*;
use iron_geom::{Material, primitives};

fn read(text: &str) -> Result<Document<f64>> {
    UsdaImporter.read(text.as_bytes(), &ImportContext::default())
}

/// A `UsdPreviewSurface` material `name` in `/World/Looks`, with `inputs`
/// (full lines) on its shader and `extra` (more prims and properties) beside
/// it.
fn material(name: &str, inputs: &str, extra: &str) -> String {
    format!(
        "        def Material \"{name}\"\n        {{\n\
            token outputs:surface.connect = </World/Looks/{name}/Surface.outputs:surface>\n\
            def Shader \"Surface\"\n            {{\n\
                uniform token info:id = \"UsdPreviewSurface\"\n\
                {inputs}\n\
                token outputs:surface\n\
            }}\n\
            {extra}\n\
        }}\n"
    )
}

const TRI: &str = "point3f[] points = [(0,0,0), (1,0,0), (0,1,0)]\n\
    int[] faceVertexCounts = [3]\n\
    int[] faceVertexIndices = [0, 1, 2]\n";

/// A stage: `looks` inside `/World/Looks`, then `body` inside `/World`.
fn stage(looks: &str, body: &str) -> String {
    format!(
        "#usda 1.0\n(\n    upAxis = \"Y\"\n)\n\
         def Xform \"World\"\n{{\n    def Scope \"Looks\"\n    {{\n{looks}    }}\n{body}}}\n"
    )
}

/// A mesh `name` of one triangle, with `extra` property lines.
fn tri_mesh(name: &str, extra: &str) -> String {
    format!("    def Mesh \"{name}\"\n    {{\n{TRI}{extra}    }}\n")
}

fn bound_to(material: &str) -> String {
    format!("        rel material:binding = </World/Looks/{material}>\n")
}

const RED: &str = "color3f inputs:diffuseColor = (0.8, 0.1, 0.1)\n\
    float inputs:metallic = 0.25\n\
    float inputs:roughness = 0.4\n\
    float inputs:opacity = 0.5\n\
    color3f inputs:emissiveColor = (0.1, 0.2, 0.3)\n\
    float inputs:ior = 1.33";

#[test]
fn a_material_bound_to_a_mesh_is_read() {
    let text = stage(&material("Red", RED, ""), &tri_mesh("m", &bound_to("Red")));
    let doc = read(&text).unwrap();
    assert_eq!(doc.materials.len(), 1);
    let m = &doc.materials[0];
    assert_eq!(m.name, "Red");
    assert_eq!(m.base_color, [0.8, 0.1, 0.1, 0.5]);
    assert_eq!((m.metallic, m.roughness, m.ior), (0.25, 0.4, 1.33));
    assert_eq!(m.emissive, [0.1, 0.2, 0.3]);
    assert_eq!(m.extras["usd_shader"], "UsdPreviewSurface");
    assert_eq!(m.extras["alpha_mode"], "BLEND");
    assert!(m.textures.is_empty());
    assert_eq!(doc.scene.nodes[0].material, Some(m.id));
    assert!(doc.meshes[0].attributes.get(names::MATERIAL).is_none());
    // The Material, Shader and Scope prims are not meshes or nodes.
    assert_eq!(doc.scene.nodes.len(), 1);
}

#[test]
fn a_bound_ancestor_binds_its_meshes_and_the_nearest_binding_wins() {
    let looks = format!(
        "{}{}",
        material("Red", RED, ""),
        material("Blue", "color3f inputs:diffuseColor = (0, 0, 1)", "")
    );
    let text = stage(
        &looks,
        &format!(
            "    def Xform \"outer\"\n    {{\n{}{}\
                 def Xform \"inner\"\n    {{\n\
                     rel material:binding:preview = </World/Looks/Blue>\n{}\
                 }}\n{}\
             }}\n",
            bound_to("Red"),
            tri_mesh("a", ""),
            tri_mesh("b", ""),
            tri_mesh("c", ""),
        ),
    );
    let doc = read(&text).unwrap();
    let by_name = |n: &str| {
        doc.scene
            .nodes
            .iter()
            .find(|node| node.name == n)
            .and_then(|node| node.material)
            .and_then(|id| doc.materials.iter().find(|m| m.id == id))
            .map(|m| m.name.clone())
    };
    assert_eq!(by_name("a").as_deref(), Some("Red"));
    assert_eq!(by_name("b").as_deref(), Some("Blue"));
    assert_eq!(by_name("c").as_deref(), Some("Red"));
    // Each material is made once, in the order the walk first needs it.
    let order: Vec<&str> = doc.materials.iter().map(|m| m.name.as_str()).collect();
    assert_eq!(order, ["Red", "Blue"]);
    assert_eq!(doc.materials[1].base_color, [0.0, 0.0, 1.0, 1.0]);
}

/// A mesh's own binding is not mistaken for a subset's, nor the reverse.
#[test]
fn geom_subsets_bind_faces_and_leave_the_rest_to_the_node() {
    let looks = format!(
        "{}{}{}",
        material("Red", RED, ""),
        material("Blue", "color3f inputs:diffuseColor = (0, 0, 1)", ""),
        material("Green", "color3f inputs:diffuseColor = (0, 1, 0)", "")
    );
    let text = stage(
        &looks,
        "    def Mesh \"m\"\n    {\n\
            point3f[] points = [(0,0,0), (1,0,0), (1,1,0), (0,1,0)]\n\
            int[] faceVertexCounts = [3, 3, 3, 3]\n\
            int[] faceVertexIndices = [0,1,2, 0,2,3, 0,1,3, 1,2,3]\n\
            rel material:binding = </World/Looks/Green>\n\
            def GeomSubset \"a\"\n        {\n\
                uniform token elementType = \"face\"\n\
                uniform token familyName = \"materialBind\"\n\
                int[] indices = [0, 3]\n\
                rel material:binding = </World/Looks/Red>\n\
            }\n\
            def GeomSubset \"b\"\n        {\n\
                uniform token elementType = \"face\"\n\
                int[] indices = [3, 2, 9]\n\
                rel material:binding = </World/Looks/Blue>\n\
            }\n\
            def GeomSubset \"points\"\n        {\n\
                uniform token elementType = \"point\"\n\
                int[] indices = [1]\n\
                rel material:binding = </World/Looks/Red>\n\
            }\n\
        }\n",
    );
    let doc = read(&text).unwrap();
    let names: Vec<&str> = doc.materials.iter().map(|m| m.name.as_str()).collect();
    // The node's material first, then the subsets in order.
    assert_eq!(names, ["Green", "Red", "Blue"]);
    assert_eq!(doc.scene.nodes[0].material, Some(doc.materials[0].id));
    let attr = doc.meshes[0].attributes.get(names::MATERIAL).unwrap();
    assert_eq!(attr.domain, Domain::Face);
    // Face 3 is in both subsets: the first wins. Face 9 does not exist.
    assert_eq!(attr.data, AttributeData::Int(vec![1, -1, 2, 1]));
    let notes = format!("{:?}", doc.provenance);
    assert!(
        notes.contains("1 geometry subset(s) that are not of faces"),
        "{notes}"
    );
}

#[test]
fn textures_are_read_through_their_connections() {
    let tex = |name: &str, file: &str, extra: &str| {
        format!(
            "def Shader \"{name}\"\n            {{\n\
                uniform token info:id = \"UsdUVTexture\"\n\
                asset inputs:file = @{file}@ (\n colorSpace = \"sRGB\"\n )\n\
                {extra}\n\
                float3 outputs:rgb\n float outputs:g\n float outputs:b\n float outputs:r\n\
            }}\n"
        )
    };
    let inputs = "color3f inputs:diffuseColor.connect = </World/Looks/Tex/Base.outputs:rgb>\n\
         normal3f inputs:normal.connect = </World/Looks/Tex/Normal.outputs:rgb>\n\
         float inputs:occlusion.connect = </World/Looks/Tex/Occ.outputs:r>\n\
         float inputs:metallic.connect = </World/Looks/Tex/Packed.outputs:b>\n\
         float inputs:roughness.connect = </World/Looks/Tex/Packed.outputs:g>\n\
         float inputs:opacity.connect = </World/Looks/Tex/Alpha.outputs:r>\n\
         color3f inputs:emissiveColor.connect = </World/Looks/Tex/Glow.outputs:rgb>\n\
         float inputs:opacityThreshold = 0.5\n";
    let extra = format!(
        "{}{}{}{}{}{}",
        tex(
            "Base",
            "./tex/base.png",
            "float4 inputs:scale = (0.5, 0.25, 1, 1)"
        ),
        tex("Normal", "tex/normal.png", ""),
        tex("Occ", "../shared/occ.png", ""),
        tex("Packed", "tex/orm.png", ""),
        tex("Alpha", "tex/alpha.png", ""),
        tex("Glow", "tex/glow.png", "float4 inputs:scale = (2, 2, 2, 1)"),
    );
    let text = stage(
        &material("Tex", inputs, &extra),
        &tri_mesh("m", &bound_to("Tex")),
    );
    let doc = UsdaImporter
        .read_in(text.as_bytes(), &ImportContext::default(), "pkg/scene")
        .unwrap();
    let m = &doc.materials[0];
    let slot = |s: &str| m.textures.get(s).map(String::as_str);
    assert_eq!(slot("base_color"), Some("pkg/scene/tex/base.png"));
    assert_eq!(slot("normal"), Some("pkg/scene/tex/normal.png"));
    assert_eq!(slot("occlusion"), Some("pkg/shared/occ.png"));
    assert_eq!(slot("opacity"), Some("pkg/scene/tex/alpha.png"));
    assert_eq!(slot("emissive"), Some("pkg/scene/tex/glow.png"));
    // One image that drives both is glTF's packed map.
    assert_eq!(slot("metallic_roughness"), Some("pkg/scene/tex/orm.png"));
    assert_eq!((slot("metallic"), slot("roughness")), (None, None));
    assert_eq!(m.textures.len(), 6);
    // A texture's scale is the factor; a metallic or roughness texture with
    // none is the image alone.
    assert_eq!(&m.base_color[..3], &[0.5, 0.25, 1.0]);
    assert_eq!(m.emissive, [2.0, 2.0, 2.0]);
    assert_eq!((m.metallic, m.roughness), (1.0, 1.0));
    assert_eq!(m.extras["alpha_mode"], "MASK");
    assert_eq!(m.extras["alpha_cutoff"], "0.5");
}

/// A lone file keeps the paths it states, without a leading `./`.
#[test]
fn a_lone_layer_leaves_texture_paths_as_stated() {
    let inputs = "color3f inputs:diffuseColor.connect = </World/Looks/M/Base.outputs:rgb>";
    let extra = "def Shader \"Base\"\n {\n uniform token info:id = \"UsdUVTexture\"\n asset inputs:file = @./t/a.png@\n float3 outputs:rgb\n }\n";
    let text = stage(
        &material("M", inputs, extra),
        &tri_mesh("m", &bound_to("M")),
    );
    let doc = read(&text).unwrap();
    assert_eq!(doc.materials[0].textures["base_color"], "t/a.png");
}

/// A material's interface inputs: a texture file and a constant are set on
/// the material and connected from the shaders.
#[test]
fn interface_inputs_are_followed() {
    let inputs = "float inputs:roughness.connect = </World/Looks/M.inputs:rough>\n\
        color3f inputs:diffuseColor.connect = </World/Looks/M/Base.outputs:rgb>";
    let extra = "def Shader \"Base\"\n {\n uniform token info:id = \"UsdUVTexture\"\n \
        asset inputs:file.connect = </World/Looks/M.inputs:file>\n float3 outputs:rgb\n }\n\
        float inputs:rough = 0.9\n asset inputs:file = @interface.png@\n";
    let text = stage(
        &material("M", inputs, extra),
        &tri_mesh("m", &bound_to("M")),
    );
    let doc = read(&text).unwrap();
    let m = &doc.materials[0];
    assert_eq!(m.roughness, 0.9);
    assert_eq!(m.textures["base_color"], "interface.png");
}

/// A material nothing binds is not made: the crate reader makes materials
/// where they are used, and this reader must give the same list.
#[test]
fn a_material_with_no_binding_is_not_made() {
    let text = stage(&material("Red", RED, ""), &tri_mesh("m", ""));
    let doc = read(&text).unwrap();
    assert!(doc.materials.is_empty());
    assert_eq!(doc.scene.nodes[0].material, None);
}

/// A binding that names no prim binds nothing, and ends the inheritance.
#[test]
fn a_binding_to_nothing_binds_nothing() {
    let text = stage(
        &material("Red", RED, ""),
        &format!(
            "    def Xform \"g\"\n    {{\n{}{}}}\n",
            bound_to("Red"),
            tri_mesh("m", "        rel material:binding = </Nowhere>\n"),
        ),
    );
    let doc = read(&text).unwrap();
    // The group's binding makes the material, as the crate reader does for the
    // group's node; the mesh's own binding overrides it with nothing.
    assert_eq!(doc.materials.len(), 1);
    assert_eq!(doc.scene.nodes[0].material, None);
}

#[test]
fn other_surfaces_and_nodes_are_counted_not_read() {
    let mdl = "        def Material \"Mdl\"\n        {\n\
            token outputs:mdl:surface.connect = </World/Looks/Mdl/Shader.outputs:out>\n\
            def Shader \"Shader\"\n            {\n\
                uniform token info:id = \"mdlMaterial\"\n\
                token outputs:out\n\
            }\n\
        }\n";
    let inputs = "color3f inputs:diffuseColor.connect = </World/Looks/M/Mix.outputs:rgb>";
    let extra = "def Shader \"Mix\"\n {\n uniform token info:id = \"UsdPrimvarReader_float2\"\n float3 outputs:rgb\n }\n";
    let looks = format!("{mdl}{}", material("M", inputs, extra));
    let text = stage(
        &looks,
        &format!(
            "{}{}",
            tri_mesh("a", &bound_to("Mdl")),
            tri_mesh("b", &bound_to("M"))
        ),
    );
    let doc = read(&text).unwrap();
    assert_eq!(doc.materials.len(), 2);
    // A surface that is not a preview surface is a bare material.
    assert!(doc.materials[0].extras.is_empty());
    let notes = doc
        .provenance
        .iter()
        .map(|r| r.detail.as_str())
        .collect::<Vec<_>>()
        .join("\n");
    assert!(notes.contains("1 x mdlMaterial"), "{notes}");
    assert!(
        notes.contains("1 shader nodes other than UsdUVTexture"),
        "{notes}"
    );
    assert!(notes.contains("2 material(s)"), "{notes}");
}

#[test]
fn a_connection_loop_is_refused() {
    let inputs = "float inputs:roughness.connect = </World/Looks/M.inputs:a>";
    let extra = "float inputs:a.connect = </World/Looks/M.inputs:b>\n float inputs:b.connect = </World/Looks/M.inputs:a>\n";
    let text = stage(
        &material("M", inputs, extra),
        &tri_mesh("m", &bound_to("M")),
    );
    let error = read(&text).unwrap_err();
    assert!(error.to_string().contains("too many nodes"), "{error}");
}

/// Everything the reader takes from a material comes back from a write.
#[test]
fn materials_round_trip_through_the_writer() {
    let mut doc = Document::new(CoordinateFrame::CAD_MM);
    let mut red = Material::named("Red paint");
    red.base_color = [0.8, 0.1, 0.1, 0.5];
    red.metallic = 0.25;
    red.roughness = 0.4;
    red.emissive = [0.1, 0.2, 0.3];
    red.ior = 1.33;
    red.extras.insert("alpha_mode".into(), "MASK".into());
    red.extras.insert("alpha_cutoff".into(), "0.5".into());
    for (slot, file) in [
        ("normal", "tex/n.png"),
        ("occlusion", "tex/o.png"),
        ("opacity", "tex/a.png"),
        ("metallic_roughness", "tex/orm.png"),
        ("base_color", "tex/b.png"),
        ("emissive", "tex/e.png"),
    ] {
        red.textures.insert(slot.into(), file.into());
    }
    // An embedded image has no path to write; the name repeats Red's.
    let mut blue = Material::named("Red paint");
    blue.base_color = [0.0, 0.0, 1.0, 1.0];
    blue.textures
        .insert("base_color".into(), "embedded:0".into());
    let mut green = Material::named("");
    green.base_color = [0.0, 1.0, 0.0, 1.0];
    green.metallic = 0.5;
    green.roughness = 0.9;
    green.textures.insert("metallic".into(), "tex/m.png".into());
    green
        .textures
        .insert("roughness".into(), "tex/r.png".into());
    let red_id = doc.add_material(red);
    doc.add_material(blue);
    doc.add_material(green);

    doc.add_mesh_node(primitives::box_mesh::<f64>(Vec3::splat(10.0)), None)
        .unwrap();
    doc.scene.nodes[0].material = Some(red_id);
    // A second mesh with faces bound one by one, and none for the node.
    let b = doc
        .add_mesh_node(primitives::box_mesh::<f64>(Vec3::splat(2.0)), None)
        .unwrap();
    let faces = doc.mesh(b).unwrap().num_faces();
    let per_face: Vec<i64> = (0..faces)
        .map(|f| match f % 3 {
            0 => 2,
            1 => 1,
            _ => -1,
        })
        .collect();
    doc.mesh_mut(b).unwrap().attributes.set(
        names::MATERIAL,
        Domain::Face,
        AttributeData::Int(per_face.clone()),
    );

    let bytes = UsdaExporter.write(&doc, &ExportContext::default()).unwrap();
    let text = String::from_utf8(bytes).unwrap();
    assert!(text.contains("info:id = \"UsdPreviewSurface\""), "{text}");
    assert!(text.contains("rel material:binding"), "{text}");
    assert!(text.contains("familyName = \"materialBind\""), "{text}");
    let back = read(&text).unwrap();

    // Red is bound to the first mesh; then the second mesh's subsets in
    // material order: Blue, then Green.
    assert_eq!(back.materials.len(), 3);
    let (r, bl, g) = (&back.materials[0], &back.materials[1], &back.materials[2]);
    assert_eq!(r.name, "Red_paint");
    // A texture drives the opacity, so the constant alpha is 1, as read.
    assert_eq!(r.base_color, [0.8, 0.1, 0.1, 1.0]);
    assert_eq!((r.metallic, r.roughness, r.ior), (0.25, 0.4, 1.33));
    assert_eq!(r.emissive, [0.1, 0.2, 0.3]);
    assert_eq!(r.extras["alpha_mode"], "MASK");
    assert_eq!(r.extras["alpha_cutoff"], "0.5");
    assert_eq!(r.textures, doc.materials[0].textures);
    // The duplicate name gets a name of its own.
    assert_ne!(bl.name, r.name);
    assert_eq!(bl.base_color, [0.0, 0.0, 1.0, 1.0]);
    assert!(bl.textures.is_empty(), "{:?}", bl.textures);
    assert_eq!(g.base_color, [0.0, 1.0, 0.0, 1.0]);
    assert_eq!((g.metallic, g.roughness), (0.5, 0.9));
    assert_eq!(g.textures, doc.materials[2].textures);

    assert_eq!(back.scene.nodes[0].material, Some(r.id));
    assert_eq!(back.scene.nodes[1].material, None);
    let attr = back.meshes[1].attributes.get(names::MATERIAL).unwrap();
    // The reader makes Blue (1) before Green (2), as the writer numbered them.
    assert_eq!(attr.data, AttributeData::Int(per_face));
}
