//! The `Mesh` schema read onto `iron_geom::Mesh`.
//!
//! Follows cadmpeg-codec-usd 0.6.12 `schema/mesh.rs` (spec section 12) and
//! `model.rs`'s reading of display colours. The code was modified:
//!
//! - cadmpeg fans every face into triangles; this keeps the polygons, as
//!   `iron-formats`' `usda.rs` does (a mesh whose faces are all triangles is
//!   a triangle mesh), so a face index of a `GeomSubset` is a face of the
//!   mesh. A face with fewer than three corners or in `holeIndices` is
//!   dropped, with its attribute values.
//! - Topology errors are `usda.rs`'s: a negative count or index, counts that
//!   do not sum to the index count, and points with no topology are refused.
//! - Normals, texture coordinates and display colours become attributes of
//!   the mesh on the vertex, face or corner domain they are authored on.
//!   Texture coordinates are kept as authored; V is not flipped.
//! - A `leftHanded` mesh is reversed to the engine's counter-clockwise
//!   front, its normals unchanged.
//! - Geometry subsets with a material binding become the per-face
//!   `names::MATERIAL` attribute, indices into the document's materials,
//!   -1 where no subset binds a face.

use super::cursor::malformed;
use super::stage::{Prim, Stage};
use super::value::Datum;
use iron_core::{Result, Vec2, Vec3, Vec4};
use iron_geom::attribute::names;
use iron_geom::{AttributeData, Domain, Mesh};
use std::collections::BTreeSet;

/// The materials a subset's binding can name, in order of preference.
pub(crate) const BINDINGS: [&str; 3] = [
    "material:binding",
    "material:binding:full",
    "material:binding:preview",
];

/// Interpolation of a primvar (spec section 11.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Interp {
    Constant,
    Uniform,
    Vertex,
    FaceVarying,
}

/// Primvar values mapped onto the mesh.
enum Mapped<T> {
    Vertex(Vec<T>),
    Face(Vec<T>),
    Corner(Vec<T>),
}

/// The element counts of a mesh, and the face of each corner.
struct Topology<'t> {
    points: usize,
    counts: &'t [u32],
    corners: usize,
}

fn interpolation(
    stage: &Stage<'_, '_>,
    prim: &Prim,
    name: &str,
    fallback: Interp,
) -> Result<Option<Interp>> {
    Ok(
        match stage
            .attr_meta(prim, name, "interpolation")?
            .as_ref()
            .and_then(Datum::text)
        {
            None => Some(fallback),
            Some("constant") => Some(Interp::Constant),
            Some("uniform") => Some(Interp::Uniform),
            Some("vertex" | "varying") => Some(Interp::Vertex),
            Some("faceVarying") => Some(Interp::FaceVarying),
            Some(_) => None,
        },
    )
}

/// The values of primvar `name` after its `:indices`.
fn indexed<T: Copy>(
    stage: &Stage<'_, '_>,
    prim: &Prim,
    name: &str,
    values: Vec<T>,
) -> Result<Option<Vec<T>>> {
    match stage.attr_ints(prim, &format!("{name}:indices"))? {
        Some(selectors) => Ok(selectors
            .iter()
            .map(|s| {
                usize::try_from(*s)
                    .ok()
                    .and_then(|s| values.get(s).copied())
            })
            .collect::<Option<Vec<T>>>()),
        None => Ok(Some(values)),
    }
}

/// Maps primvar values onto the mesh, or `None` when the interpolation or
/// the count does not fit.
fn mapped<T: Copy>(values: Vec<T>, interp: Interp, topo: &Topology<'_>) -> Option<Mapped<T>> {
    match interp {
        Interp::Vertex => (values.len() == topo.points).then_some(Mapped::Vertex(values)),
        Interp::Constant => values
            .first()
            .map(|v| Mapped::Vertex(vec![*v; topo.points])),
        Interp::Uniform => (values.len() == topo.counts.len()).then_some(Mapped::Face(values)),
        Interp::FaceVarying => (values.len() == topo.corners).then_some(Mapped::Corner(values)),
    }
}

/// A per-face mapping as one value per corner.
fn face_to_corners<T: Copy>(values: &[T], topo: &Topology<'_>) -> Vec<T> {
    let mut out = Vec::with_capacity(topo.corners);
    for (value, count) in values.iter().zip(topo.counts) {
        out.extend(std::iter::repeat_n(*value, *count as usize));
    }
    out
}

fn triples(flat: &[f64]) -> Option<Vec<[f64; 3]>> {
    let (rows, rest) = flat.as_chunks::<3>();
    rest.is_empty().then(|| rows.to_vec())
}

fn pairs(flat: &[f64]) -> Option<Vec<[f64; 2]>> {
    let (rows, rest) = flat.as_chunks::<2>();
    rest.is_empty().then(|| rows.to_vec())
}

/// Sets `attribute` from mapped values, with faces expanded to corners when
/// `faces_ok` is false.
fn set_attribute<T: Copy>(
    mesh: &mut Mesh<f64>,
    name: &str,
    mapped: Mapped<T>,
    topo: &Topology<'_>,
    faces_ok: bool,
    wrap: impl Fn(Vec<T>) -> AttributeData<f64>,
) {
    let (domain, values) = match mapped {
        Mapped::Vertex(v) => (Domain::Vertex, v),
        Mapped::Corner(v) => (Domain::Corner, v),
        Mapped::Face(v) if faces_ok => (Domain::Face, v),
        Mapped::Face(v) => (Domain::Corner, face_to_corners(&v, topo)),
    };
    mesh.attributes.set(name, domain, wrap(values));
}

/// What the read of a mesh found beyond the mesh.
#[derive(Debug, Default)]
pub(crate) struct MeshNotes {
    pub(crate) dropped_faces: usize,
    pub(crate) dropped_primvars: usize,
    pub(crate) subdivision: bool,
    pub(crate) unread_subsets: usize,
}

/// A geometry subset of a mesh.
struct Subset {
    faces: Vec<i64>,
    binding: Option<usize>,
}

/// The texture-coordinate primvars of `prim` in the order they become
/// `uv`, `uv1`, ...: `st` first, then the rest by name.
fn texture_primvars(stage: &Stage<'_, '_>, prim: &Prim) -> Result<Vec<String>> {
    let mut found = BTreeSet::new();
    for name in stage.property_names(prim) {
        let Some(short) = name.strip_prefix("primvars:") else {
            continue;
        };
        if short.contains(':') {
            continue;
        }
        let Some(declared) = stage.attr_type(prim, name)? else {
            continue;
        };
        let st = short
            .strip_prefix("st")
            .is_some_and(|digits| digits.chars().all(|c| c.is_ascii_digit()));
        let float2 = matches!(declared.as_str(), "float2[]" | "double2[]" | "half2[]");
        if declared.starts_with("texCoord2") || (float2 && st) {
            found.insert(name.to_owned());
        }
    }
    let mut out: Vec<String> = Vec::new();
    if found.remove("primvars:st") {
        out.push("primvars:st".to_owned());
    }
    out.extend(found);
    Ok(out)
}

/// Reads `prim` as a mesh, or `None` when it has no points. `bind` resolves
/// the path of a material binding to the index of a material of the
/// document, for the geometry subsets.
pub(crate) fn read(
    stage: &Stage<'_, '_>,
    prim: &Prim,
    scale: f64,
    bind: &mut dyn FnMut(usize) -> Result<Option<usize>>,
    notes: &mut MeshNotes,
) -> Result<Option<Mesh<f64>>> {
    let name = prim.name.as_str();
    let Some(flat) = stage.attr_reals(prim, "points")? else {
        return Ok(None);
    };
    let Some(points) = triples(&flat) else {
        return Err(malformed(format!(
            "mesh `{name}`: points is not made of triples of numbers"
        )));
    };
    if points.is_empty() {
        return Ok(None);
    }
    let non_negative = |values: Vec<i64>, field: &str| -> Result<Vec<u32>> {
        values
            .into_iter()
            .map(|v| {
                u32::try_from(v).map_err(|_| {
                    malformed(format!(
                        "mesh `{name}`: {field} contains {v}, which is not a valid count or index"
                    ))
                })
            })
            .collect()
    };
    let indices = match stage.attr_ints(prim, "faceVertexIndices")? {
        Some(v) => non_negative(v, "faceVertexIndices")?,
        None => Vec::new(),
    };
    let counts = match stage.attr_ints(prim, "faceVertexCounts")? {
        Some(v) => non_negative(v, "faceVertexCounts")?,
        None => Vec::new(),
    };
    if indices.is_empty() || counts.is_empty() {
        return Err(malformed(format!(
            "mesh `{name}` has points but no faceVertexIndices/faceVertexCounts"
        )));
    }
    let declared: u64 = counts.iter().map(|c| u64::from(*c)).sum();
    if declared != indices.len() as u64 {
        return Err(malformed(format!(
            "mesh `{name}`: faceVertexCounts sum to {declared} but there are {} indices",
            indices.len()
        )));
    }

    let positions: Vec<Vec3<f64>> = points
        .iter()
        .map(|p| Vec3::new(p[0] * scale, p[1] * scale, p[2] * scale))
        .collect();
    let mut mesh = if counts.iter().all(|c| *c == 3) {
        Mesh::from_triangles(positions, indices)
    } else {
        Mesh::from_polygons(positions, indices, &counts)
    };
    mesh.name = name.to_owned();
    let topo = Topology {
        points: points.len(),
        counts: &counts,
        corners: mesh.indices.len(),
    };

    // Normals: `primvars:normals` overrides `normals` (spec section 11.3).
    let normals = if stage.has_property(prim, "primvars:normals") {
        Some(("primvars:normals", Interp::Constant))
    } else if stage.has_property(prim, "normals") {
        Some(("normals", Interp::Vertex))
    } else {
        None
    };
    if let Some((attr, fallback)) = normals {
        let values = stage
            .attr_reals(prim, attr)?
            .and_then(|flat| triples(&flat))
            .map(|t| {
                t.into_iter()
                    .map(|c| Vec3::new(c[0], c[1], c[2]))
                    .collect::<Vec<_>>()
            });
        let mapped = match (values, interpolation(stage, prim, attr, fallback)?) {
            (Some(values), Some(interp)) => {
                indexed(stage, prim, attr, values)?.and_then(|values| mapped(values, interp, &topo))
            }
            _ => None,
        };
        match mapped {
            Some(m) => set_attribute(
                &mut mesh,
                names::NORMAL,
                m,
                &topo,
                false,
                AttributeData::Vec3,
            ),
            None => notes.dropped_primvars += 1,
        }
    }

    // Texture coordinates.
    for (set, attr) in texture_primvars(stage, prim)?.iter().enumerate() {
        let values = stage
            .attr_reals(prim, attr)?
            .and_then(|flat| pairs(&flat))
            .map(|t| {
                t.into_iter()
                    .map(|c| Vec2::new(c[0], c[1]))
                    .collect::<Vec<_>>()
            });
        let mapped = match (values, interpolation(stage, prim, attr, Interp::Constant)?) {
            (Some(values), Some(interp)) => {
                indexed(stage, prim, attr, values)?.and_then(|values| mapped(values, interp, &topo))
            }
            _ => None,
        };
        let key = if set == 0 {
            names::UV.to_owned()
        } else {
            format!("{}{set}", names::UV)
        };
        match mapped {
            Some(m) => set_attribute(&mut mesh, &key, m, &topo, false, AttributeData::Vec2),
            None => notes.dropped_primvars += 1,
        }
    }

    // Display colour and opacity, as one RGBA attribute.
    let colors = match stage.attr_reals(prim, "primvars:displayColor")? {
        Some(flat) => match (
            triples(&flat),
            interpolation(stage, prim, "primvars:displayColor", Interp::Constant)?,
        ) {
            (Some(values), Some(interp)) => indexed(stage, prim, "primvars:displayColor", values)?
                .and_then(|values| mapped(values, interp, &topo)),
            _ => None,
        },
        None => None,
    };
    let opacity = match stage.attr_reals(prim, "primvars:displayOpacity")? {
        Some(values) => {
            match interpolation(stage, prim, "primvars:displayOpacity", Interp::Constant)? {
                Some(interp) => indexed(stage, prim, "primvars:displayOpacity", values)?
                    .and_then(|values| mapped(values, interp, &topo)),
                None => None,
            }
        }
        None => None,
    };
    if let Some(colors) = colors {
        let alpha = |index: usize, domain: Domain| -> f64 {
            match (&opacity, domain) {
                (Some(Mapped::Vertex(a)), Domain::Vertex) => a.get(index).copied(),
                (Some(Mapped::Face(a)), Domain::Face) => a.get(index).copied(),
                (Some(Mapped::Corner(a)), Domain::Corner) => a.get(index).copied(),
                (Some(Mapped::Vertex(a)), _) if a.iter().all(|v| *v == a[0]) => a.first().copied(),
                _ => None,
            }
            .unwrap_or(1.0)
        };
        let (domain, values) = match colors {
            Mapped::Vertex(v) => (Domain::Vertex, v),
            Mapped::Face(v) => (Domain::Face, v),
            Mapped::Corner(v) => (Domain::Corner, v),
        };
        let rgba: Vec<Vec4<f64>> = values
            .iter()
            .enumerate()
            .map(|(i, c)| Vec4::new(c[0], c[1], c[2], alpha(i, domain)))
            .collect();
        mesh.attributes
            .set(names::COLOR, domain, AttributeData::Vec4(rgba));
    } else if stage.has_property(prim, "primvars:displayColor") {
        notes.dropped_primvars += 1;
    }

    // Subsets bind materials to faces.
    let mut subsets = Vec::new();
    for (_, paths) in stage.children(prim)? {
        let child = stage.compose(&paths)?;
        if stage.type_name(&child)?.as_deref() != Some("GeomSubset") {
            continue;
        }
        if stage
            .attr_text(&child, "elementType")?
            .is_some_and(|e| e != "face")
        {
            notes.unread_subsets += 1;
            continue;
        }
        let faces = stage.attr_ints(&child, "indices")?.unwrap_or_default();
        let mut binding = None;
        for rel in BINDINGS {
            if let Some(target) = stage.targets(&child, rel)?.first() {
                binding = Some(*target);
                break;
            }
        }
        subsets.push(Subset { faces, binding });
    }
    let face_count = counts.len();
    let mut per_face: Vec<i64> = Vec::new();
    for subset in &subsets {
        let Some(target) = subset.binding else {
            continue;
        };
        let Some(material) = bind(target)? else {
            continue;
        };
        if per_face.is_empty() {
            per_face = vec![-1; face_count];
        }
        for face in &subset.faces {
            if let Some(slot) = usize::try_from(*face)
                .ok()
                .and_then(|f| per_face.get_mut(f))
                && *slot < 0
            {
                *slot = material as i64;
            }
        }
    }
    if per_face.iter().any(|m| *m >= 0) {
        mesh.attributes
            .set(names::MATERIAL, Domain::Face, AttributeData::Int(per_face));
    }

    // Faces that are not part of the surface: below three corners, or holes.
    let holes: BTreeSet<usize> = stage
        .attr_ints(prim, "holeIndices")?
        .unwrap_or_default()
        .into_iter()
        .filter_map(|h| usize::try_from(h).ok())
        .collect();
    let keep: Vec<bool> = counts
        .iter()
        .enumerate()
        .map(|(f, c)| *c >= 3 && !holes.contains(&f))
        .collect();
    if keep.iter().any(|k| !k) {
        notes.dropped_faces += keep.iter().filter(|k| !**k).count();
        drop_faces(&mut mesh, &counts, &keep);
    }

    if stage.attr_text(prim, "orientation")?.as_deref() == Some("leftHanded") {
        mesh.reverse_winding();
        // The normals were authored for the front side, which is the same side
        // once the winding is reversed.
        if let Some(a) = mesh.attributes.get_mut(names::NORMAL)
            && let AttributeData::Vec3(values) = &mut a.data
        {
            for v in values.iter_mut() {
                *v = -*v;
            }
        }
    }
    notes.subdivision |= !matches!(
        stage.attr_text(prim, "subdivisionScheme")?.as_deref(),
        Some("none")
    );

    mesh.validate()?;
    Ok(Some(mesh))
}

/// Removes the faces `keep` marks false, with their corners and attributes.
fn drop_faces(mesh: &mut Mesh<f64>, counts: &[u32], keep: &[bool]) {
    let mut kept_faces = Vec::new();
    let mut kept_corners = Vec::new();
    let mut sizes = Vec::new();
    let mut start = 0usize;
    for (face, count) in counts.iter().enumerate() {
        let end = start + *count as usize;
        if keep[face] {
            kept_faces.push(face);
            kept_corners.extend(start..end);
            sizes.push(*count);
        }
        start = end;
    }
    let indices: Vec<u32> = kept_corners.iter().map(|c| mesh.indices[*c]).collect();
    mesh.attributes.permute_domain(Domain::Face, &kept_faces);
    mesh.attributes
        .permute_domain(Domain::Corner, &kept_corners);
    if sizes.iter().all(|s| *s == 3) {
        mesh.face_offsets = None;
    } else {
        let mut offsets = Vec::with_capacity(sizes.len() + 1);
        let mut running = 0u32;
        for size in &sizes {
            offsets.push(running);
            running += size;
        }
        offsets.push(running);
        mesh.face_offsets = Some(offsets);
    }
    mesh.indices = indices;
}
