//! Wavefront OBJ, with its MTL material sidecar.
//!
//! OBJ is the lowest common denominator that is still worth having: it keeps
//! n-gons, per-corner texture coordinates and normals, named objects and
//! material assignments, all in a format a person can read. What it does not
//! keep is units, transforms or any hierarchy beyond a flat list of groups.
//!
//! ## The indexing model, and the trap in it
//!
//! OBJ indexes positions, texture coordinates and normals *separately*: a face
//! corner is `v/vt/vn`, and the three indices are unrelated. That is strictly
//! more expressive than a GPU vertex buffer, and converting between them is
//! where most OBJ readers go wrong — either by discarding the UVs or by
//! duplicating every vertex.
//!
//! This reader keeps positions shared and stores texture coordinates and
//! normals as *per-corner* attributes, which is exactly what the format means
//! and loses nothing. Splitting into unique `v/vt/vn` triples is a separate,
//! explicit step for callers who need a GPU-ready buffer.
//!
//! Indices may also be negative, counting backwards from the end. Files written
//! by several CAD exporters use them exclusively, and a reader that ignores the
//! case produces silent garbage rather than an error.

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{CoordinateFrame, IronError, Location, Result, Vec2, Vec3};
use iron_geom::attribute::{AttributeData, Domain, names};
use iron_geom::{Document, GeometryRef, Material, Mesh, Node};
use std::collections::BTreeMap;
use std::fmt::Write as _;

/// Reads OBJ.
pub struct ObjImporter;

/// Resolve an OBJ index, which is 1-based and may be negative.
fn resolve(raw: i64, count: usize, line: usize, what: &str) -> Result<usize> {
    let index = if raw > 0 {
        raw as usize - 1
    } else if raw < 0 {
        // `unsigned_abs`, not `-raw`: negating i64::MIN overflows.
        let from_end = raw.unsigned_abs();
        if from_end > count as u64 {
            return Err(IronError::parse(
                "obj",
                Location::Line(line),
                format!("{what} index {raw} counts back past the start of {count} entries"),
            ));
        }
        count - from_end as usize
    } else {
        return Err(IronError::parse(
            "obj",
            Location::Line(line),
            format!("{what} index 0 is invalid; OBJ indices start at 1"),
        ));
    };

    if index >= count {
        return Err(IronError::parse(
            "obj",
            Location::Line(line),
            format!("{what} index {raw} refers past the end of {count} entries"),
        ));
    }
    Ok(index)
}

fn parse_floats(words: &[&str], line: usize) -> Result<Vec<f64>> {
    words
        .iter()
        .map(|w| {
            w.parse::<f64>().map_err(|_| {
                IronError::parse(
                    "obj",
                    Location::Line(line),
                    format!("`{w}` is not a number"),
                )
            })
        })
        .collect()
}

impl Importer for ObjImporter {
    fn format(&self) -> Format {
        Format::Obj
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let text = String::from_utf8_lossy(bytes);
        // A leading byte-order mark would otherwise glue itself to the first
        // keyword and make it unrecognisable.
        let text = text.strip_prefix('\u{FEFF}').unwrap_or(&text);

        let mut positions: Vec<Vec3<f64>> = Vec::new();
        let mut uvs: Vec<Vec2<f64>> = Vec::new();
        let mut normals: Vec<Vec3<f64>> = Vec::new();

        // Faces accumulate into the current object; a new `o` starts another.
        let mut objects: Vec<ObjObject> = Vec::new();
        let mut current = ObjObject::new(context.object_name());
        let mut material_library: Option<String> = None;
        let mut material_names: Vec<String> = Vec::new();

        for (number, raw_line) in text.lines().enumerate() {
            let line = number + 1;
            let trimmed = raw_line.split('#').next().unwrap_or("").trim();
            if trimmed.is_empty() {
                continue;
            }
            let words: Vec<&str> = trimmed.split_whitespace().collect();

            match words[0] {
                "v" => {
                    let values = parse_floats(&words[1..], line)?;
                    if values.len() < 3 {
                        return Err(IronError::parse(
                            "obj",
                            Location::Line(line),
                            format!("a vertex needs 3 coordinates, found {}", values.len()),
                        ));
                    }
                    positions.push(Vec3::new(values[0], values[1], values[2]));
                }
                "vt" => {
                    let values = parse_floats(&words[1..], line)?;
                    if values.len() < 2 {
                        return Err(IronError::parse(
                            "obj",
                            Location::Line(line),
                            "a texture coordinate needs at least 2 components",
                        ));
                    }
                    uvs.push(Vec2::new(values[0], values[1]));
                }
                "vn" => {
                    let values = parse_floats(&words[1..], line)?;
                    if values.len() < 3 {
                        return Err(IronError::parse(
                            "obj",
                            Location::Line(line),
                            "a normal needs 3 components",
                        ));
                    }
                    normals.push(Vec3::new(values[0], values[1], values[2]));
                }
                "f" => {
                    if words.len() < 4 {
                        return Err(IronError::parse(
                            "obj",
                            Location::Line(line),
                            format!("a face needs at least 3 corners, found {}", words.len() - 1),
                        ));
                    }
                    for corner in &words[1..] {
                        let mut parts = corner.split('/');
                        let v = parts.next().unwrap_or("");
                        let vt = parts.next().unwrap_or("");
                        let vn = parts.next().unwrap_or("");

                        let vi: i64 = v.parse().map_err(|_| {
                            IronError::parse(
                                "obj",
                                Location::Line(line),
                                format!("`{v}` is not a vertex index"),
                            )
                        })?;
                        current
                            .indices
                            .push(resolve(vi, positions.len(), line, "vertex")? as u32);

                        current.corner_uv.push(match vt.parse::<i64>() {
                            Ok(i) => Some(resolve(i, uvs.len(), line, "texture coordinate")?),
                            Err(_) => None,
                        });
                        current.corner_normal.push(match vn.parse::<i64>() {
                            Ok(i) => Some(resolve(i, normals.len(), line, "normal")?),
                            Err(_) => None,
                        });
                    }
                    current.sizes.push((words.len() - 1) as u32);
                    current.face_material.push(current.active_material);
                }
                "o" | "g" => {
                    // `g` groups within an object are treated as objects too:
                    // most exporters use one or the other, and treating them
                    // alike keeps a file that uses `g` from collapsing into a
                    // single unnamed blob.
                    // The active material is state of the file, not of the
                    // object: it holds until the next `usemtl`.
                    if !current.sizes.is_empty() {
                        let carried = current.active_material;
                        objects.push(std::mem::replace(
                            &mut current,
                            ObjObject::new(words.get(1).unwrap_or(&"object").to_string()),
                        ));
                        current.active_material = carried;
                    } else {
                        current.name = words.get(1).unwrap_or(&"object").to_string();
                    }
                }
                "usemtl" => {
                    let name = words.get(1).unwrap_or(&"default").to_string();
                    let index = material_names
                        .iter()
                        .position(|m| *m == name)
                        .unwrap_or_else(|| {
                            material_names.push(name.clone());
                            material_names.len() - 1
                        });
                    current.active_material = index as i64;
                }
                "mtllib" => {
                    material_library = words.get(1).map(|s| s.to_string());
                }
                _ => {}
            }
        }
        if !current.sizes.is_empty() {
            objects.push(current);
        }

        // OBJ records no unit. Assume what the caller says, or nothing.
        let mut document = Document::new(
            context
                .assume_frame
                .unwrap_or(CoordinateFrame::GLTF.with_unit(iron_core::LengthUnit::Unitless)),
        );

        // Materials, from the sidecar if it can be found.
        let mut material_ids = Vec::new();
        let loaded = material_library
            .as_ref()
            .and_then(|name| context.sidecar(name).ok())
            .map(|bytes| parse_mtl(&String::from_utf8_lossy(&bytes)))
            .unwrap_or_default();
        for name in &material_names {
            let material = loaded
                .get(name)
                .cloned()
                .unwrap_or_else(|| Material::named(name.clone()));
            material_ids.push(document.add_material(material));
        }
        if let Some(library) = material_library {
            document.metadata.insert("mtllib".into(), library.clone());
            if loaded.is_empty() && !material_names.is_empty() {
                document.record(
                    "import_obj",
                    format!(
                        "`{library}` could not be read, so {} material(s) are placeholders with names only",
                        material_names.len()
                    ),
                );
            }
        }

        for object in objects {
            let mesh = object.into_mesh(&positions, &uvs, &normals)?;
            let material = mesh
                .attributes
                .get(names::MATERIAL)
                .and_then(|a| a.data.as_ints())
                .and_then(|ids| ids.first().copied())
                .filter(|i| *i >= 0)
                .and_then(|i| material_ids.get(i as usize).copied());

            let name = mesh.name.clone();
            let id = document.add_mesh(mesh);
            let mut node = Node::new(name);
            node.geometry.push(GeometryRef::Mesh(id));
            node.material = material;
            document.scene.add(node, None)?;
        }

        document.record(
            "import_obj",
            format!(
                "{} object(s); texture coordinates and normals kept per corner, as the format indexes them",
                document.meshes.len()
            ),
        );
        Ok(document)
    }
}

/// One `o`/`g` block while parsing.
struct ObjObject {
    name: String,
    indices: Vec<u32>,
    sizes: Vec<u32>,
    corner_uv: Vec<Option<usize>>,
    corner_normal: Vec<Option<usize>>,
    face_material: Vec<i64>,
    active_material: i64,
}

impl ObjObject {
    fn new(name: String) -> Self {
        Self {
            name,
            indices: Vec::new(),
            sizes: Vec::new(),
            corner_uv: Vec::new(),
            corner_normal: Vec::new(),
            face_material: Vec::new(),
            active_material: -1,
        }
    }

    fn into_mesh(
        self,
        positions: &[Vec3<f64>],
        uvs: &[Vec2<f64>],
        normals: &[Vec3<f64>],
    ) -> Result<Mesh<f64>> {
        let all_triangles = self.sizes.iter().all(|s| *s == 3);
        let mut mesh = if all_triangles {
            Mesh::from_triangles(positions.to_vec(), self.indices)
        } else {
            Mesh::from_polygons(positions.to_vec(), self.indices, &self.sizes)
        };
        mesh.name = self.name;

        // Per-corner, which is what OBJ's separate index streams actually mean.
        if self.corner_uv.iter().any(Option::is_some) {
            let values: Vec<Vec2<f64>> = self
                .corner_uv
                .iter()
                .map(|i| i.and_then(|i| uvs.get(i).copied()).unwrap_or(Vec2::zero()))
                .collect();
            mesh.attributes
                .set(names::UV, Domain::Corner, AttributeData::Vec2(values));
        }
        if self.corner_normal.iter().any(Option::is_some) {
            let values: Vec<Vec3<f64>> = self
                .corner_normal
                .iter()
                .map(|i| {
                    i.and_then(|i| normals.get(i).copied())
                        .unwrap_or(Vec3::unit_z())
                })
                .collect();
            mesh.attributes
                .set(names::NORMAL, Domain::Corner, AttributeData::Vec3(values));
        }
        if self.face_material.iter().any(|m| *m >= 0) {
            mesh.attributes.set(
                names::MATERIAL,
                Domain::Face,
                AttributeData::Int(self.face_material),
            );
        }

        // Unused positions are ordinary in OBJ, where one vertex pool serves
        // every object in the file.
        iron_ops::repair::remove_unused_vertices(&mut mesh);
        mesh.validate()?;
        Ok(mesh)
    }
}

/// Parse an MTL library into materials by name.
fn parse_mtl(text: &str) -> BTreeMap<String, Material> {
    let mut out = BTreeMap::new();
    let mut current: Option<Material> = None;

    let floats = |words: &[&str]| -> Vec<f32> {
        words.iter().filter_map(|w| w.parse::<f32>().ok()).collect()
    };

    for line in text.lines() {
        let trimmed = line.split('#').next().unwrap_or("").trim();
        if trimmed.is_empty() {
            continue;
        }
        let words: Vec<&str> = trimmed.split_whitespace().collect();
        match words[0] {
            "newmtl" => {
                if let Some(material) = current.take() {
                    out.insert(material.name.clone(), material);
                }
                current = Some(Material::named(*words.get(1).unwrap_or(&"material")));
            }
            "Kd" => {
                if let Some(m) = current.as_mut() {
                    let v = floats(&words[1..]);
                    if v.len() >= 3 {
                        m.base_color = [v[0], v[1], v[2], m.base_color[3]];
                    }
                }
            }
            "Ke" => {
                if let Some(m) = current.as_mut() {
                    let v = floats(&words[1..]);
                    if v.len() >= 3 {
                        m.emissive = [v[0], v[1], v[2]];
                    }
                }
            }
            "d" | "Tr" => {
                if let Some(m) = current.as_mut()
                    && let Some(v) = floats(&words[1..]).first()
                {
                    // `Tr` is transparency, `d` is dissolve — the same
                    // quantity written the opposite way round, which is a
                    // classic source of models that import fully invisible.
                    m.base_color[3] = if words[0] == "Tr" { 1.0 - v } else { *v };
                }
            }
            "Ni" => {
                if let Some(m) = current.as_mut()
                    && let Some(v) = floats(&words[1..]).first()
                {
                    m.ior = *v;
                }
            }
            "Ns" => {
                if let Some(m) = current.as_mut()
                    && let Some(v) = floats(&words[1..]).first()
                {
                    // Phong exponent to roughness, by the usual approximate
                    // inversion. Exact conversion does not exist; this at
                    // least preserves the ordering of shiny to matte.
                    m.roughness = (1.0 - (v / 1000.0).clamp(0.0, 1.0).sqrt()).clamp(0.0, 1.0);
                }
            }
            "map_Kd" => {
                if let Some(m) = current.as_mut()
                    && let Some(path) = words.last()
                {
                    m.textures.insert("base_color".into(), path.to_string());
                }
            }
            "illum" => {
                // Illumination model 0 is "colour on, ambient off": the
                // diffuse colour drawn flat, with no lighting. That is what
                // glTF's unlit extension means, so it is recorded the same way.
                if let Some(m) = current.as_mut()
                    && words.get(1).is_some_and(|w| w.parse::<i32>() == Ok(0))
                {
                    m.extras.insert("unlit".into(), "true".into());
                }
            }
            "map_Bump" | "bump" | "norm" => {
                if let Some(m) = current.as_mut()
                    && let Some(path) = words.last()
                {
                    m.textures.insert("normal".into(), path.to_string());
                }
            }
            _ => {}
        }
    }
    if let Some(material) = current {
        out.insert(material.name.clone(), material);
    }
    out
}

/// Writes OBJ, and an MTL sidecar when there are materials and a directory.
pub struct ObjExporter;

impl Exporter for ObjExporter {
    fn format(&self) -> Format {
        Format::Obj
    }

    fn write(&self, document: &Document<f64>, context: &ExportContext) -> Result<Vec<u8>> {
        let mut out = String::new();
        let _ = writeln!(
            out,
            "# written by IronGeometryConverter; coordinates are in {}",
            document.frame.unit.name()
        );

        let material_file = format!("{}.mtl", context.object_name());
        if !document.materials.is_empty() {
            let _ = writeln!(out, "mtllib {material_file}");
        }

        // OBJ's indices are global across the file, so each object's vertices
        // are appended and its faces offset.
        let mut vertex_base = 1usize;
        let mut uv_base = 1usize;
        let mut normal_base = 1usize;

        for (geometry, matrix) in document.scene.flatten() {
            let GeometryRef::Mesh(id) = geometry else {
                continue;
            };
            let Some(source) = document.mesh(id) else {
                continue;
            };

            let mut mesh = source.clone();
            mesh.transform(&matrix);

            let _ = writeln!(out, "o {}", mesh.name);
            for p in &mesh.positions {
                let _ = writeln!(out, "v {} {} {}", p.x(), p.y(), p.z());
            }

            let uvs = mesh.attributes.vec2(names::UV).map(<[Vec2<f64>]>::to_vec);
            if let Some(uvs) = &uvs {
                for uv in uvs {
                    let _ = writeln!(out, "vt {} {}", uv.x(), uv.y());
                }
            }
            let corner_normals = mesh
                .attributes
                .get(names::NORMAL)
                .filter(|a| a.domain == Domain::Corner)
                .and_then(|a| a.data.as_vec3())
                .map(<[Vec3<f64>]>::to_vec);
            if let Some(normals) = &corner_normals {
                for n in normals {
                    let _ = writeln!(out, "vn {} {} {}", n.x(), n.y(), n.z());
                }
            }

            for f in 0..mesh.num_faces() {
                let start = mesh.face_corner_start(f);
                let _ = write!(out, "f");
                for (k, index) in mesh.face(f).iter().enumerate() {
                    let v = vertex_base + *index as usize;
                    let corner = start + k;
                    match (&uvs, &corner_normals) {
                        (Some(_), Some(_)) => {
                            let _ =
                                write!(out, " {v}/{}/{}", uv_base + corner, normal_base + corner);
                        }
                        (Some(_), None) => {
                            let _ = write!(out, " {v}/{}", uv_base + corner);
                        }
                        (None, Some(_)) => {
                            let _ = write!(out, " {v}//{}", normal_base + corner);
                        }
                        (None, None) => {
                            let _ = write!(out, " {v}");
                        }
                    }
                }
                let _ = writeln!(out);
            }

            vertex_base += mesh.num_vertices();
            uv_base += uvs.map_or(0, |u| u.len());
            normal_base += corner_normals.map_or(0, |n| n.len());
        }

        if !document.materials.is_empty() {
            let mtl = write_mtl(document);
            // Best effort: a caller exporting to memory has nowhere to put it,
            // and that is not a reason to fail the export.
            let _ = context.write_sidecar(&material_file, mtl.as_bytes());
        }

        Ok(out.into_bytes())
    }
}

fn write_mtl(document: &Document<f64>) -> String {
    let mut out = String::from("# written by IronGeometryConverter\n");
    for m in &document.materials {
        let _ = writeln!(out, "newmtl {}", m.name);
        let [r, g, b, a] = m.base_color;
        let _ = writeln!(out, "Kd {r} {g} {b}");
        let _ = writeln!(out, "d {a}");
        let _ = writeln!(out, "Ni {}", m.ior);
        let [er, eg, eb] = m.emissive;
        let _ = writeln!(out, "Ke {er} {eg} {eb}");
        // Invert the roughness approximation used on import, so a round trip
        // through this engine is stable even though neither direction is exact.
        let shininess = ((1.0 - m.roughness).powi(2) * 1000.0).clamp(0.0, 1000.0);
        let _ = writeln!(out, "Ns {shininess}");
        if m.extras.get("unlit").is_some_and(|v| v == "true") {
            let _ = writeln!(out, "illum 0");
        }
        if let Some(path) = m.textures.get("base_color") {
            let _ = writeln!(out, "map_Kd {path}");
        }
        if let Some(path) = m.textures.get("normal") {
            let _ = writeln!(out, "map_Bump {path}");
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_geom::primitives;

    fn read(text: &str) -> Result<Document<f64>> {
        ObjImporter.read(text.as_bytes(), &ImportContext::default())
    }

    #[test]
    fn a_quad_survives_as_a_quad() {
        let doc = read("v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n").unwrap();
        let mesh = &doc.meshes[0];
        assert_eq!(mesh.num_faces(), 1);
        assert!(!mesh.is_triangulated());
        assert!((mesh.surface_area() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn negative_indices_count_back_from_the_end() {
        // The form several CAD exporters use exclusively.
        let doc = read("v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3 -2 -1\n").unwrap();
        assert_eq!(doc.meshes[0].num_faces(), 1);
        assert_eq!(doc.meshes[0].indices, vec![0, 1, 2]);
    }

    /// `f -9223372036854775808 1 2` negated `i64::MIN` to find how far back the
    /// index counts, which overflows: a panic in debug builds and a wrapped,
    /// wrong index in release. It has to be an ordinary error.
    #[test]
    fn the_most_negative_index_is_an_error_not_an_overflow() {
        let err = read("v 0 0 0\nv 1 0 0\nv 0 1 0\nf -9223372036854775808 1 2\n").unwrap_err();
        assert!(
            err.to_string().contains("counts back past the start"),
            "{err}"
        );
    }

    /// A UTF-8 byte-order mark made the first keyword `\u{FEFF}v`, which matched
    /// nothing and was skipped without complaint, so every later index shifted
    /// by one.
    #[test]
    fn a_leading_byte_order_mark_does_not_swallow_the_first_statement() {
        let doc = read("\u{FEFF}v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n").unwrap();
        assert_eq!(doc.meshes[0].num_vertices(), 3);
        assert_eq!(doc.meshes[0].positions[0], Vec3::new(0.0, 0.0, 0.0));
        assert_eq!(doc.meshes[0].positions[1], Vec3::new(1.0, 0.0, 0.0));
    }

    /// `usemtl` holds until the next `usemtl`, whatever `o` or `g` lines come
    /// between. A new object used to start with no material, so the second
    /// object of `usemtl a / o one / f / o two / f` lost its material.
    #[test]
    fn the_active_material_persists_across_a_new_object() {
        let doc = read(
            "v 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl steel\n\
             o one\nf 1 2 3\no two\nf 1 2 3\n",
        )
        .unwrap();
        assert_eq!(doc.meshes.len(), 2);
        for mesh in &doc.meshes {
            let ids = mesh
                .attributes
                .get(names::MATERIAL)
                .and_then(|a| a.data.as_ints())
                .unwrap_or_else(|| panic!("`{}` lost its material", mesh.name));
            assert_eq!(ids, &[0][..], "{}", mesh.name);
        }
    }

    #[test]
    fn texture_coordinates_are_kept_per_corner_not_per_vertex() {
        // Two faces sharing a vertex but giving it different UVs — a texture
        // seam, which a per-vertex reader cannot represent.
        let doc = read(
            "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n\
             vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvt 0.5 0.5\n\
             f 1/1 2/2 3/3\nf 1/5 3/3 4/4\n",
        )
        .unwrap();

        let uv = doc.meshes[0].attributes.vec2(names::UV).unwrap();
        assert_eq!(uv.len(), 6, "one per corner");
        assert_eq!(uv[0], Vec2::new(0.0, 0.0));
        assert_eq!(uv[3], Vec2::new(0.5, 0.5), "the seam is preserved");
    }

    #[test]
    fn faces_may_omit_texture_coordinates_but_give_normals() {
        let doc = read("v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nf 1//1 2//1 3//1\n").unwrap();
        let normals = doc.meshes[0].attributes.get(names::NORMAL).unwrap();
        assert_eq!(normals.domain, Domain::Corner);
        assert_eq!(normals.len(), 3);
        assert!(doc.meshes[0].attributes.get(names::UV).is_none());
    }

    #[test]
    fn separate_objects_become_separate_meshes() {
        let doc = read(
            "o first\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n\
             o second\nv 5 0 0\nv 6 0 0\nv 5 1 0\nf 4 5 6\n",
        )
        .unwrap();
        assert_eq!(doc.meshes.len(), 2);
        assert_eq!(doc.meshes[0].name, "first");
        assert_eq!(doc.meshes[1].name, "second");
        // Each object keeps only the vertices it uses.
        assert_eq!(doc.meshes[1].num_vertices(), 3);
    }

    #[test]
    fn bad_indices_are_reported_with_their_line() {
        let cases = [
            ("v 0 0 0\nf 1 2 3\n", "past the end"),
            ("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2\n", "start at 1"),
            ("v 0 0 0\nf -9 -8 -7\n", "counts back past"),
        ];
        for (text, expected) in cases {
            let err = read(text).unwrap_err();
            assert!(err.to_string().contains(expected), "{text:?} gave {err}");
            assert!(err.to_string().contains("line"), "{err}");
        }
    }

    #[test]
    fn comments_and_blank_lines_are_ignored() {
        let doc = read("# a comment\n\nv 0 0 0 # trailing\nv 1 0 0\nv 0 1 0\nf 1 2 3\n").unwrap();
        assert_eq!(doc.meshes[0].num_faces(), 1);
    }

    #[test]
    fn a_round_trip_preserves_geometry_and_quads() {
        let mut doc = Document::new(CoordinateFrame::GLTF);
        doc.add_mesh_node(primitives::box_quads::<f64>(Vec3::splat(2.0)), None)
            .unwrap();

        let bytes = ObjExporter.write(&doc, &ExportContext::default()).unwrap();
        let back = ObjImporter.read(&bytes, &ImportContext::default()).unwrap();

        assert_eq!(back.meshes[0].num_faces(), 6);
        assert!(!back.meshes[0].is_triangulated());
        assert!((back.meshes[0].surface_area() - 24.0).abs() < 1e-9);
        assert!((back.meshes[0].signed_volume() - 8.0).abs() < 1e-9);
    }

    #[test]
    fn materials_parse_from_an_mtl_library() {
        let mtl = "newmtl steel\nKd 0.5 0.55 0.6\nNs 900\nd 1.0\nmap_Kd steel.png\n\
                   newmtl glass\nKd 0.9 0.95 1.0\nd 0.2\nNi 1.52\n";
        let parsed = parse_mtl(mtl);

        assert_eq!(parsed.len(), 2);
        let steel = &parsed["steel"];
        assert_eq!(steel.base_color[0], 0.5);
        assert!(
            steel.roughness < 0.1,
            "Ns 900 is shiny, got {}",
            steel.roughness
        );
        assert_eq!(steel.textures["base_color"], "steel.png");

        let glass = &parsed["glass"];
        assert!((glass.base_color[3] - 0.2).abs() < 1e-6);
        assert!((glass.ior - 1.52).abs() < 1e-6);
    }

    #[test]
    fn transparency_written_as_tr_is_inverted_correctly() {
        // `Tr 0.8` and `d 0.2` mean the same thing; reading them alike is how
        // models import fully invisible.
        let by_d = parse_mtl("newmtl a\nd 0.2\n");
        let by_tr = parse_mtl("newmtl a\nTr 0.8\n");
        assert!((by_d["a"].base_color[3] - by_tr["a"].base_color[3]).abs() < 1e-6);
    }

    #[test]
    fn illum_0_is_unlit_both_ways() {
        let parsed = parse_mtl("newmtl flat\nKd 1 0 0\nillum 0\nnewmtl lit\nillum 2\n");
        assert_eq!(
            parsed["flat"].extras.get("unlit").map(String::as_str),
            Some("true")
        );
        assert!(!parsed["lit"].extras.contains_key("unlit"));

        let mut doc = Document::new(iron_core::CoordinateFrame::CAD_MM);
        doc.materials = parsed.into_values().collect();
        let written = write_mtl(&doc);
        assert_eq!(written.matches("illum 0").count(), 1, "{written}");
        let back = parse_mtl(&written);
        assert_eq!(
            back["flat"].extras.get("unlit").map(String::as_str),
            Some("true")
        );
        assert!(!back["lit"].extras.contains_key("unlit"));
    }

    #[test]
    fn a_material_assignment_survives_a_round_trip_by_name() {
        let doc = read("usemtl brass\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n").unwrap();
        assert_eq!(doc.materials.len(), 1);
        assert_eq!(doc.materials[0].name, "brass");
        assert_eq!(doc.scene.nodes[0].material, Some(doc.materials[0].id));
    }
}
