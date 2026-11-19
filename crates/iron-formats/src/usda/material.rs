//! `UsdPreviewSurface` materials in a `.usda` layer, read onto
//! `iron_geom::Material` exactly as `iron_cad::usd` reads them from a crate
//! (its `material.rs` and `build.rs`), so the two readers give equal materials
//! for the same stage.
//!
//! This is the text scanner's share of that work, in the style of the rest of
//! `usda.rs`: no grammar, only the properties a material needs, found by name
//! in the text a prim owns (its body without the bodies of its child prims).
//!
//! - A material comes from the shader its `outputs:surface` connects to. Only
//!   `UsdPreviewSurface` (and its MaterialX twin) is read; other surfaces are
//!   counted.
//! - Each input is a constant or a connection followed, through the interface
//!   inputs of materials and node graphs, to a `UsdUVTexture` and its
//!   `inputs:file`. Other nodes are counted.
//! - Colours are linear, as USD stores them. Texture files are the paths the
//!   layer states, resolved against the layer's directory in a package.
//! - `rel material:binding` (and `:full`, `:preview`) on a mesh or an ancestor,
//!   the nearest winning, binds the node's material; `GeomSubset` children
//!   bind per face through `names::MATERIAL`.

use super::{Prim, is_ident, skip_parens, skip_string, skip_ws};
use iron_core::{IronError, Location, Result};
use iron_geom::{Document, Material};
use std::collections::{BTreeMap, HashMap};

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
/// The relationships that bind a material, in order of preference.
pub(super) const BINDINGS: [&str; 3] = [
    "material:binding",
    "material:binding:full",
    "material:binding:preview",
];

fn malformed(what: &str) -> IronError {
    IronError::parse("usda", Location::Unknown, what.to_string())
}

/// `path` as a member name: relative to `dir`, `.` and `..` folded.
///
/// The same rule as `iron_cad::usd`'s, so a text root and a crate root give the
/// same member names.
pub(super) fn join_asset(dir: &str, asset: &str) -> String {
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

// ---------------------------------------------------------------------------
// The prim tree
// ---------------------------------------------------------------------------

/// The nesting of the `def` blocks of a layer, and where each owns text.
pub(super) struct Tree<'t> {
    text: &'t str,
    prims: &'t [Prim],
    parent: Vec<Option<usize>>,
    children: Vec<Vec<usize>>,
    /// A prim by its parent (`usize::MAX` for a root) and name.
    by_name: HashMap<(usize, &'t str), usize>,
}

impl<'t> Tree<'t> {
    /// `prims` is in the order `prims()` returns it: parents before children.
    pub(super) fn new(text: &'t str, prims: &'t [Prim]) -> Self {
        let mut parent = vec![None; prims.len()];
        let mut children = vec![Vec::new(); prims.len()];
        let mut by_name = HashMap::new();
        let mut open: Vec<usize> = Vec::new();
        for (i, prim) in prims.iter().enumerate() {
            while open.last().is_some_and(|top| prims[*top].end < prim.start) {
                open.pop();
            }
            parent[i] = open.last().copied();
            if let Some(p) = parent[i] {
                children[p].push(i);
            }
            by_name
                .entry((parent[i].unwrap_or(usize::MAX), prim.name.as_str()))
                .or_insert(i);
            open.push(i);
        }
        Self {
            text,
            prims,
            parent,
            children,
            by_name,
        }
    }

    pub(super) fn prim(&self, i: usize) -> &'t Prim {
        &self.prims[i]
    }

    pub(super) fn parent(&self, i: usize) -> Option<usize> {
        self.parent[i]
    }

    pub(super) fn children(&self, i: usize) -> &[usize] {
        &self.children[i]
    }

    /// The text prim `i` owns: its body without its child prims' blocks.
    pub(super) fn own(&self, i: usize) -> Vec<&'t str> {
        let prim = &self.prims[i];
        let mut out = Vec::with_capacity(self.children[i].len() + 1);
        let mut at = prim.start;
        for &c in &self.children[i] {
            let child = &self.prims[c];
            if child.def_at >= at {
                out.push(&self.text[at..child.def_at]);
                at = child.end + 1;
            }
        }
        if at <= prim.end {
            out.push(&self.text[at..prim.end]);
        }
        out
    }

    /// The prim at absolute path `path` (`/World/Looks/Mat`), if one is named.
    pub(super) fn find(&self, path: &str) -> Option<usize> {
        let rest = path.strip_prefix('/')?;
        let mut at = usize::MAX;
        for name in rest.split('/') {
            at = *self.by_name.get(&(at, name))?;
        }
        (!rest.is_empty()).then_some(at)
    }
}

// ---------------------------------------------------------------------------
// Property values
// ---------------------------------------------------------------------------

/// The raw text of the value of property `name` + `suffix` in `text`: a
/// tuple, array, string, asset or path, or the bare token after the `=`.
///
/// The name must be a whole identifier followed by `=`, so `inputs:roughness`
/// does not match `inputs:roughness.connect` or `primvars:inputs:roughness`.
fn raw_value<'a>(text: &'a str, name: &str, suffix: &str) -> Option<&'a str> {
    let key = format!("{name}{suffix}");
    let b = text.as_bytes();
    for (at, _) in text.match_indices(&key) {
        if at > 0 && is_ident(b[at - 1]) {
            continue;
        }
        let j = skip_ws(b, at + key.len());
        if b.get(j) != Some(&b'=') {
            continue;
        }
        let start = skip_ws(b, j + 1);
        let end = match b.get(start)? {
            b'(' => skip_parens(b, start)?,
            b'[' => start + text[start..].find(']')? + 1,
            b'"' | b'\'' => skip_string(b, start),
            b'<' => start + text[start..].find('>')? + 1,
            b'@' => {
                let quote = if text[start..].starts_with("@@@") {
                    "@@@"
                } else {
                    "@"
                };
                let from = start + quote.len();
                from + text[from..].find(quote)? + quote.len()
            }
            _ => {
                let mut e = start;
                while e < b.len() && !b[e].is_ascii_whitespace() && b[e] != b')' && b[e] != b',' {
                    e += 1;
                }
                e
            }
        };
        return Some(&text[start..end]);
    }
    None
}

/// `raw_value` over the spans a prim owns.
fn raw<'a>(own: &[&'a str], name: &str, suffix: &str) -> Option<&'a str> {
    own.iter().find_map(|s| raw_value(s, name, suffix))
}

/// The numbers of a value: `0.5`, `(1, 0, 0)` or `[1, 2]`. A value that holds
/// anything else (`None`, an unparseable token) is not a value.
fn numbers(raw: &str) -> Option<Vec<f64>> {
    let out: Option<Vec<f64>> = raw
        .split([',', '(', ')', '[', ']'])
        .flat_map(str::split_whitespace)
        .map(|t| t.parse::<f64>().ok())
        .collect();
    out.filter(|v| !v.is_empty())
}

/// The string of a quoted or asset (`@path@`) value.
fn text_of(raw: &str) -> Option<String> {
    let raw = raw.trim();
    for quote in ["@@@", "@", "\"\"\"", "'''", "\"", "'"] {
        if let Some(inner) = raw
            .strip_prefix(quote)
            .and_then(|r| r.strip_suffix(quote))
            .filter(|_| raw.len() >= 2 * quote.len())
        {
            return Some(inner.to_owned());
        }
    }
    None
}

/// The first path of a relationship or connection value: `</a/b>`, or
/// `[</a/b>, ...]`.
fn first_path(raw: &str) -> Option<&str> {
    let from = raw.find('<')? + 1;
    let len = raw[from..].find('>')?;
    Some(&raw[from..from + len])
}

/// A prim path and the property of a connection target: `/M/S.outputs:rgb`.
fn split_target(target: &str) -> Option<(&str, &str)> {
    let dot = target.find('.')?;
    Some((&target[..dot], &target[dot + 1..]))
}

/// The first target of the strongest binding relationship in `own`.
pub(super) fn binding_target(own: &[&str]) -> Option<String> {
    BINDINGS
        .iter()
        .find_map(|rel| raw(own, rel, "").and_then(first_path))
        .map(str::to_owned)
}

// ---------------------------------------------------------------------------
// Materials
// ---------------------------------------------------------------------------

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

/// The materials of a document, by the prim that made each.
#[derive(Default)]
pub(super) struct Materials {
    made: HashMap<usize, usize>,
    /// Surfaces that are not preview surfaces, by shader id.
    unsupported: BTreeMap<String, usize>,
    /// Shader nodes behind an input that are not `UsdUVTexture`.
    other_nodes: usize,
}

impl Materials {
    /// The index in `doc.materials` of the material prim `prim`, made on first
    /// use. `dir` is the directory of the layer inside its package.
    pub(super) fn resolve(
        &mut self,
        tree: &Tree<'_>,
        doc: &mut Document<f64>,
        prim: usize,
        dir: &str,
    ) -> Result<usize> {
        if let Some(done) = self.made.get(&prim) {
            return Ok(*done);
        }
        let material = self.read(tree, prim, dir)?;
        doc.add_material(material);
        let index = doc.materials.len() - 1;
        self.made.insert(prim, index);
        Ok(index)
    }

    /// What was left unread, for the provenance.
    pub(super) fn unread(&self) -> Vec<String> {
        let mut out = Vec::new();
        if !self.unsupported.is_empty() {
            let list: Vec<String> = self
                .unsupported
                .iter()
                .map(|(t, n)| format!("{n} x {}", if t.is_empty() { "(no id)" } else { t }))
                .collect();
            out.push(format!(
                "surface shaders other than UsdPreviewSurface: {}",
                list.join(", ")
            ));
        }
        if self.other_nodes > 0 {
            out.push(format!(
                "{} shader nodes other than UsdUVTexture",
                self.other_nodes
            ));
        }
        out
    }

    fn read(&mut self, tree: &Tree<'_>, material: usize, dir: &str) -> Result<Material> {
        let mut out = Material::named(tree.prim(material).name.clone());
        let own = tree.own(material);
        // The surface shader the material's surface output connects to.
        let mut shader = None;
        let mut other = None;
        for output in SURFACE_OUTPUTS {
            let Some(source) = raw(&own, output, ".connect").and_then(first_path) else {
                continue;
            };
            let Some(prim) = split_target(source).and_then(|(p, _)| tree.find(p)) else {
                continue;
            };
            let id = raw(&tree.own(prim), "info:id", "").and_then(text_of);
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

        // USD's own defaults for an input the shader does not state.
        out.base_color = [0.18, 0.18, 0.18, 1.0];
        out.metallic = 0.0;
        out.roughness = 0.5;
        out.emissive = [0.0; 3];

        let mut input =
            |name: &str| -> Result<Input> { self.resolve_input(tree, shader, name, dir, 0) };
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

    /// The value of input `name` of `prim`, following its connection.
    fn resolve_input(
        &mut self,
        tree: &Tree<'_>,
        prim: usize,
        name: &str,
        dir: &str,
        hops: usize,
    ) -> Result<Input> {
        if hops > MAX_CONNECTION_HOPS {
            return Err(malformed("a shader input connects through too many nodes"));
        }
        let own = tree.own(prim);
        let value = raw(&own, name, "").and_then(numbers);
        let constant = |value| {
            Ok(Input {
                value,
                texture: None,
            })
        };
        let Some(source) = raw(&own, name, ".connect").and_then(first_path) else {
            return constant(value);
        };
        let Some((target, output)) =
            split_target(source).and_then(|(path, output)| tree.find(path).map(|t| (t, output)))
        else {
            return constant(value);
        };
        if output.starts_with("outputs:") && tree.prim(target).kind == "Shader" {
            // The output of a node: a texture is read, other nodes are not.
            let target_own = tree.own(target);
            let id = raw(&target_own, "info:id", "").and_then(text_of);
            let texture = if id.as_deref() == Some("UsdUVTexture") {
                let file = resolve_text(tree, target, "inputs:file", 0)?;
                let scale = raw(&target_own, "inputs:scale", "")
                    .and_then(numbers)
                    .filter(|s| s.len() == 4)
                    .map(|s| [s[0], s[1], s[2], s[3]]);
                file.filter(|f| !f.is_empty()).map(|file| Texture {
                    file: join_asset(dir, file.strip_prefix("./").unwrap_or(&file)),
                    scale,
                })
            } else {
                self.other_nodes += 1;
                None
            };
            return Ok(Input { value, texture });
        }
        // An interface input of a material or node graph.
        let mut resolved = self.resolve_input(tree, target, output, dir, hops + 1)?;
        if resolved.value.is_none() {
            resolved.value = value;
        }
        Ok(resolved)
    }
}

/// The text of input `name`, following interface connections.
fn resolve_text(tree: &Tree<'_>, prim: usize, name: &str, hops: usize) -> Result<Option<String>> {
    if hops > MAX_CONNECTION_HOPS {
        return Err(malformed("a shader input connects through too many nodes"));
    }
    let own = tree.own(prim);
    let Some(source) = raw(&own, name, ".connect").and_then(first_path) else {
        return Ok(raw(&own, name, "").and_then(text_of));
    };
    match split_target(source).and_then(|(path, output)| tree.find(path).map(|t| (t, output))) {
        Some((target, output)) => resolve_text(tree, target, output, hops + 1),
        None => Ok(raw(&own, name, "").and_then(text_of)),
    }
}

/// The string of property `name` in `text`.
pub(super) fn raw_text(text: &str, name: &str) -> Option<String> {
    raw_value(text, name, "").and_then(text_of)
}
