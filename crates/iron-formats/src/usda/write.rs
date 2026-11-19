//! Materials in the USDA writer: `UsdPreviewSurface` with the inputs
//! [`super::material`] reads, texture files through `UsdUVTexture`, and the
//! bindings, so a written stage reads back to the same materials.

use iron_core::EntityId;
use iron_geom::attribute::names;
use iron_geom::{Attribute, AttributeData, Document, Domain, Material, Mesh};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt::Write as _;

/// Where the written materials are, by their index in `doc.materials`.
pub(super) struct Looks {
    names: Vec<String>,
    by_id: HashMap<EntityId, usize>,
}

impl Looks {
    fn path(&self, index: usize) -> String {
        format!("/World/Looks/{}", self.names[index])
    }
}

/// A float as USD text; a value that is not finite is written as 0.
fn num(x: f32) -> String {
    if x.is_finite() {
        x.to_string()
    } else {
        "0".to_owned()
    }
}

/// One texture a surface input is driven by.
struct TextureUse {
    /// The prim name of the `UsdUVTexture` shader.
    shader: &'static str,
    file: String,
    scale: Option<[f32; 4]>,
    /// The output read: `rgb`, or a channel.
    output: &'static str,
    /// The input of the surface it drives.
    input: &'static str,
}

/// The textures of `material` that a preview surface can carry: those that
/// name a file. A reference into the file's own embedded images (`embedded:n`)
/// has no path to write and is left out.
fn texture_uses(material: &Material) -> Vec<TextureUse> {
    let [r, g, b, _] = material.base_color;
    let [er, eg, eb] = material.emissive;
    let (m, ro) = (material.metallic, material.roughness);
    let mut out = Vec::new();
    for (slot, file) in &material.textures {
        if file.is_empty() || file.starts_with("embedded:") || file.contains('@') {
            continue;
        }
        let mut add = |shader, scale, output, input| {
            out.push(TextureUse {
                shader,
                file: file.clone(),
                scale,
                output,
                input,
            });
        };
        match slot.as_str() {
            "base_color" => add(
                "Tex_base_color",
                Some([r, g, b, 1.0]),
                "rgb",
                "diffuseColor",
            ),
            "emissive" => add(
                "Tex_emissive",
                Some([er, eg, eb, 1.0]),
                "rgb",
                "emissiveColor",
            ),
            "normal" => add("Tex_normal", None, "rgb", "normal"),
            "occlusion" => add("Tex_occlusion", None, "r", "occlusion"),
            "opacity" => add("Tex_opacity", None, "r", "opacity"),
            "metallic" => add("Tex_metallic", Some([m; 4]), "r", "metallic"),
            "roughness" => add("Tex_roughness", Some([ro; 4]), "r", "roughness"),
            // glTF's packed map: roughness in green, metalness in blue.
            "metallic_roughness" => {
                add("Tex_metallic", Some([m; 4]), "b", "metallic");
                add("Tex_roughness", Some([ro; 4]), "g", "roughness");
            }
            _ => {}
        }
    }
    out
}

/// Writes `def Scope "Looks"` with one `UsdPreviewSurface` material per
/// document material, inside the open `World` prim.
pub(super) fn write_materials(out: &mut String, doc: &Document<f64>) -> Looks {
    let mut looks = Looks {
        names: Vec::new(),
        by_id: HashMap::new(),
    };
    if doc.materials.is_empty() {
        return looks;
    }
    let mut taken: HashSet<String> = HashSet::new();
    for (i, material) in doc.materials.iter().enumerate() {
        let base: String = material
            .name
            .chars()
            .map(|c| {
                if c.is_alphanumeric() || c == '_' {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        let mut name = if base.is_empty() || base.starts_with(|c: char| c.is_numeric()) {
            format!("Material_{i}")
        } else {
            base
        };
        while !taken.insert(name.clone()) {
            name = format!("{name}_{i}");
        }
        looks.names.push(name);
        looks.by_id.insert(material.id, i);
    }
    let _ = writeln!(out, "    def Scope \"Looks\"\n    {{");
    for (i, material) in doc.materials.iter().enumerate() {
        let path = looks.path(i);
        let uses = texture_uses(material);
        let _ = writeln!(
            out,
            "        def Material \"{}\"\n        {{",
            looks.names[i]
        );
        let _ = writeln!(
            out,
            "            token outputs:surface.connect = <{path}/Surface.outputs:surface>"
        );
        let _ = writeln!(out, "            def Shader \"Surface\"\n            {{");
        let _ = writeln!(
            out,
            "                uniform token info:id = \"UsdPreviewSurface\""
        );
        let [r, g, b, a] = material.base_color;
        let [er, eg, eb] = material.emissive;
        let mut input = |ty: &str, name: &str, constant: Option<String>| {
            if let Some(u) = uses.iter().find(|u| u.input == name) {
                let _ = writeln!(
                    out,
                    "                {ty} inputs:{name}.connect = <{path}/{}.outputs:{}>",
                    u.shader, u.output
                );
            } else if let Some(value) = constant {
                let _ = writeln!(out, "                {ty} inputs:{name} = {value}");
            }
        };
        input(
            "color3f",
            "diffuseColor",
            Some(format!("({}, {}, {})", num(r), num(g), num(b))),
        );
        input("float", "metallic", Some(num(material.metallic)));
        input("float", "roughness", Some(num(material.roughness)));
        input("float", "opacity", Some(num(a)));
        input(
            "color3f",
            "emissiveColor",
            Some(format!("({}, {}, {})", num(er), num(eg), num(eb))),
        );
        input("float", "ior", Some(num(material.ior)));
        input("normal3f", "normal", None);
        input("float", "occlusion", None);
        if material.extras.get("alpha_mode").map(String::as_str) == Some("MASK")
            && let Some(cutoff) = material
                .extras
                .get("alpha_cutoff")
                .and_then(|c| c.parse::<f32>().ok())
        {
            let _ = writeln!(
                out,
                "                float inputs:opacityThreshold = {}",
                num(cutoff)
            );
        }
        let _ = writeln!(out, "                token outputs:surface");
        let _ = writeln!(out, "            }}");
        // A packed map drives two inputs through one shader of each name.
        let mut written: HashSet<&str> = HashSet::new();
        for u in &uses {
            if !written.insert(u.shader) {
                continue;
            }
            let _ = writeln!(
                out,
                "            def Shader \"{}\"\n            {{",
                u.shader
            );
            let _ = writeln!(
                out,
                "                uniform token info:id = \"UsdUVTexture\""
            );
            let _ = writeln!(out, "                asset inputs:file = @{}@", u.file);
            if let Some([x, y, z, w]) = u.scale {
                let _ = writeln!(
                    out,
                    "                float4 inputs:scale = ({}, {}, {}, {})",
                    num(x),
                    num(y),
                    num(z),
                    num(w)
                );
            }
            let ty = if u.output == "rgb" { "float3" } else { "float" };
            let _ = writeln!(out, "                {ty} outputs:{}", u.output);
            let _ = writeln!(out, "            }}");
        }
        let _ = writeln!(out, "        }}");
    }
    let _ = writeln!(out, "    }}");
    looks
}

/// Writes the material binding of a mesh prim, and a `GeomSubset` per
/// material for a mesh whose faces carry `names::MATERIAL`.
pub(super) fn write_bindings(
    out: &mut String,
    looks: &Looks,
    node_material: Option<EntityId>,
    mesh: &Mesh<f64>,
) {
    if let Some(index) = node_material.and_then(|id| looks.by_id.get(&id)) {
        let _ = writeln!(
            out,
            "        rel material:binding = <{}>",
            looks.path(*index)
        );
    }
    let Some(Attribute {
        domain: Domain::Face,
        data: AttributeData::Int(per_face),
    }) = mesh.attributes.get(names::MATERIAL)
    else {
        return;
    };
    let mut faces: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (face, material) in per_face.iter().enumerate() {
        if let Ok(m) = usize::try_from(*material)
            && m < looks.names.len()
        {
            faces.entry(m).or_default().push(face);
        }
    }
    for (m, list) in faces {
        let listed: Vec<String> = list.iter().map(usize::to_string).collect();
        let _ = writeln!(out, "        def GeomSubset \"Subset_{m}\"\n        {{");
        let _ = writeln!(out, "            uniform token elementType = \"face\"");
        let _ = writeln!(
            out,
            "            uniform token familyName = \"materialBind\""
        );
        let _ = writeln!(out, "            int[] indices = [{}]", listed.join(", "));
        let _ = writeln!(
            out,
            "            rel material:binding = <{}>",
            looks.path(m)
        );
        let _ = writeln!(out, "        }}");
    }
}
