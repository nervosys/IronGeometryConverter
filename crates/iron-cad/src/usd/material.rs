//! `UsdPreviewSurface` materials read onto `iron_geom::Material`.
//!
//! Follows cadmpeg-codec-usd 0.6.12 `schema/shading.rs` and
//! `schema/texture.rs` (spec section 15) for the surface and the
//! `UsdUVTexture` network, and `model.rs`'s `base_color` and
//! `surface_appearance`. The code was modified: only the preview surface
//! (`UsdPreviewSurface` and its MaterialX twin) is read, not the Standard
//! Surface, OpenPBR and MDL families; the result is the engine's
//! metallic-roughness material, with colours as USD stores them (linear) and
//! texture files as the paths the layer states (resolved against the layer's
//! directory in a package).
//!
//! A material comes from the surface output of the bound `Material` prim:
//! the shader it connects to, and for each input either a constant or a
//! connection followed (through interface inputs, up to
//! [`MAX_CONNECTION_HOPS`]) to a `UsdUVTexture` and its `file`.

use super::cursor::malformed;
use super::stage::{Prim, Stage};
use iron_core::Result;
use iron_geom::{Document, Material};
use std::collections::HashMap;

/// Longest chain of input connections followed to a value.
const MAX_CONNECTION_HOPS: usize = 16;
/// The surface outputs of a material, in the order the reader prefers them.
const SURFACE_OUTPUTS: [&str; 3] = [
    "outputs:surface",
    "outputs:mtlx:surface",
    "outputs:mdl:surface",
];
/// The surface shaders read, by `info:id`.
const PREVIEW_IDS: [&str; 2] = ["UsdPreviewSurface", "ND_UsdPreviewSurface_surfaceshader"];

/// What an input of the surface comes to.
#[derive(Debug, Default)]
struct Input {
    /// The authored constant, or the fallback of a connected input.
    value: Option<Vec<f64>>,
    /// The texture that drives it.
    texture: Option<Texture>,
}

#[derive(Debug, Clone)]
struct Texture {
    file: String,
    /// The multiplier of the sampled value (`inputs:scale`), when authored.
    scale: Option<[f64; 4]>,
}

/// `path` as a member name: relative to `dir`, `.` and `..` folded.
pub(crate) fn join_asset(dir: &str, asset: &str) -> String {
    if asset.is_empty() || asset.starts_with('/') || asset.contains(':') || asset.contains('[') {
        return asset.to_owned();
    }
    let mut parts: Vec<&str> = dir.split('/').filter(|p| !p.is_empty()).collect();
    for part in asset.split('/') {
        match part {
            "" | "." => {}
            ".." => {
                if parts.pop().is_none() {
                    return asset.to_owned();
                }
            }
            _ => parts.push(part),
        }
    }
    parts.join("/")
}

/// The materials of a document, by the path of the prim that made each.
#[derive(Debug, Default)]
pub(crate) struct Materials {
    made: HashMap<usize, Option<usize>>,
    /// Surfaces that are not preview surfaces, by shader id.
    pub(crate) unsupported: HashMap<String, usize>,
}

impl Materials {
    /// The index in `doc.materials` of the material at path `path`.
    pub(crate) fn resolve(
        &mut self,
        stage: &Stage<'_, '_>,
        doc: &mut Document<f64>,
        path: usize,
        dir: &str,
    ) -> Result<Option<usize>> {
        if let Some(done) = self.made.get(&path) {
            return Ok(*done);
        }
        let made = if stage.layer.spec_at(path).is_some() && !stage.layer.is_property(path) {
            let prim = stage.prim_at(path)?;
            let material = self.read(stage, &prim, dir)?;
            doc.add_material(material);
            Some(doc.materials.len() - 1)
        } else {
            None
        };
        self.made.insert(path, made);
        Ok(made)
    }

    fn read(&mut self, stage: &Stage<'_, '_>, material: &Prim, dir: &str) -> Result<Material> {
        let mut out = Material::named(material.name.clone());
        // The surface shader the material's surface output connects to.
        let mut shader = None;
        let mut other = None;
        for output in SURFACE_OUTPUTS {
            let Some(source) = stage.connections(material, output)?.into_iter().next() else {
                continue;
            };
            let Some(parent) = stage.layer.parent(source) else {
                continue;
            };
            if stage.layer.spec_at(parent).is_none() {
                continue;
            }
            let prim = stage.prim_at(parent)?;
            let id = stage.attr_text(&prim, "info:id")?;
            match id {
                Some(id) if PREVIEW_IDS.contains(&id.as_str()) => {
                    shader = Some((prim, id));
                    break;
                }
                other_id => {
                    other.get_or_insert(other_id.unwrap_or_default());
                }
            }
        }
        let Some((shader, id)) = shader else {
            if let Some(id) = other {
                *self.unsupported.entry(id).or_default() += 1;
            }
            return Ok(out);
        };
        out.extras.insert("usd_shader".into(), id);

        let input = |name: &str| -> Result<Input> { resolve_input(stage, &shader, name, dir, 0) };
        // USD's own defaults for an input the shader does not state.
        out.base_color = [0.18, 0.18, 0.18, 1.0];
        out.metallic = 0.0;
        out.roughness = 0.5;
        out.emissive = [0.0; 3];

        let color = input("inputs:diffuseColor")?;
        match (&color.texture, color.value.as_deref()) {
            (Some(t), _) => {
                let f = t.scale.unwrap_or([1.0; 4]);
                out.base_color[..3].copy_from_slice(&[f[0] as f32, f[1] as f32, f[2] as f32]);
                out.textures.insert("base_color".into(), t.file.clone());
            }
            (None, Some([r, g, b, ..])) => {
                out.base_color[..3].copy_from_slice(&[*r as f32, *g as f32, *b as f32]);
            }
            _ => {}
        }
        let scalar = |input: &Input| input.value.as_ref().and_then(|v| v.first().copied());
        let opacity = input("inputs:opacity")?;
        if let Some(t) = &opacity.texture {
            out.textures.insert("opacity".into(), t.file.clone());
        } else if let Some(a) = scalar(&opacity) {
            out.base_color[3] = a as f32;
        }
        let metallic = input("inputs:metallic")?;
        if let Some(t) = &metallic.texture {
            out.metallic = t.scale.map_or(1.0, |s| s[0] as f32);
            out.textures.insert("metallic".into(), t.file.clone());
        } else if let Some(m) = scalar(&metallic) {
            out.metallic = m as f32;
        }
        let roughness = input("inputs:roughness")?;
        if let Some(t) = &roughness.texture {
            out.roughness = t.scale.map_or(1.0, |s| s[0] as f32);
            out.textures.insert("roughness".into(), t.file.clone());
        } else if let Some(r) = scalar(&roughness) {
            out.roughness = r as f32;
        }
        let emissive = input("inputs:emissiveColor")?;
        match (&emissive.texture, emissive.value.as_deref()) {
            (Some(t), _) => {
                let f = t.scale.unwrap_or([1.0; 4]);
                out.emissive = [f[0] as f32, f[1] as f32, f[2] as f32];
                out.textures.insert("emissive".into(), t.file.clone());
            }
            (None, Some([r, g, b, ..])) => out.emissive = [*r as f32, *g as f32, *b as f32],
            _ => {}
        }
        if let Some(t) = input("inputs:normal")?.texture {
            out.textures.insert("normal".into(), t.file);
        }
        if let Some(t) = input("inputs:occlusion")?.texture {
            out.textures.insert("occlusion".into(), t.file);
        }
        if let Some(ior) = scalar(&input("inputs:ior")?) {
            out.ior = ior as f32;
        }
        if let Some(cutoff) = scalar(&input("inputs:opacityThreshold")?).filter(|c| *c > 0.0) {
            out.extras.insert("alpha_mode".into(), "MASK".into());
            out.extras.insert("alpha_cutoff".into(), cutoff.to_string());
        } else if out.base_color[3] < 1.0 {
            out.extras.insert("alpha_mode".into(), "BLEND".into());
        }
        // One image that drives both is glTF's packed map.
        if out.textures.contains_key("metallic")
            && out.textures.get("metallic") == out.textures.get("roughness")
            && let Some(file) = out.textures.remove("metallic")
        {
            out.textures.remove("roughness");
            out.textures.insert("metallic_roughness".into(), file);
        }
        Ok(out)
    }
}

/// The value of input `name` of `prim`, following its connection.
fn resolve_input(
    stage: &Stage<'_, '_>,
    prim: &Prim,
    name: &str,
    dir: &str,
    hops: usize,
) -> Result<Input> {
    if hops > MAX_CONNECTION_HOPS {
        return Err(malformed("a shader input connects through too many nodes"));
    }
    let own = stage.attr_reals(prim, name)?;
    let Some(source) = stage.connections(prim, name)?.into_iter().next() else {
        return Ok(Input {
            value: own,
            texture: None,
        });
    };
    let (Some(parent), true) = (stage.layer.parent(source), stage.layer.is_property(source)) else {
        return Ok(Input {
            value: own,
            texture: None,
        });
    };
    if stage.layer.spec_at(parent).is_none() {
        return Ok(Input {
            value: own,
            texture: None,
        });
    }
    let target = stage.prim_at(parent)?;
    let output = stage.layer.element(source).to_owned();
    if output.starts_with("outputs:") && stage.type_name(&target)?.as_deref() == Some("Shader") {
        // The output of a node: a texture is read, other nodes are not.
        let texture = if stage.attr_text(&target, "info:id")?.as_deref() == Some("UsdUVTexture") {
            let file = resolve_text(stage, &target, "inputs:file", 0)?;
            let scale = stage
                .attr_reals(&target, "inputs:scale")?
                .filter(|s| s.len() == 4)
                .map(|s| [s[0], s[1], s[2], s[3]]);
            file.filter(|f| !f.is_empty()).map(|file| Texture {
                file: join_asset(dir, file.strip_prefix("./").unwrap_or(&file)),
                scale,
            })
        } else {
            stage
                .notes
                .borrow_mut()
                .bump("shader nodes other than UsdUVTexture");
            None
        };
        return Ok(Input {
            value: own,
            texture,
        });
    }
    // An interface input of a material or node graph.
    let mut resolved = resolve_input(stage, &target, &output, dir, hops + 1)?;
    if resolved.value.is_none() {
        resolved.value = own;
    }
    Ok(resolved)
}

/// The text of input `name`, following interface connections.
fn resolve_text(
    stage: &Stage<'_, '_>,
    prim: &Prim,
    name: &str,
    hops: usize,
) -> Result<Option<String>> {
    if hops > MAX_CONNECTION_HOPS {
        return Err(malformed("a shader input connects through too many nodes"));
    }
    let Some(source) = stage.connections(prim, name)?.into_iter().next() else {
        return stage.attr_text(prim, name);
    };
    match stage.layer.parent(source) {
        Some(parent) if stage.layer.spec_at(parent).is_some() => {
            let target = stage.prim_at(parent)?;
            resolve_text(stage, &target, stage.layer.element(source), hops + 1)
        }
        _ => stage.attr_text(prim, name),
    }
}
