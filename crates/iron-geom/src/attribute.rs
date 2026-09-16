//! Named, typed attribute buffers.
//!
//! ## Why attributes are open-ended
//!
//! A mesh type with fixed fields — positions, normals, one UV set, colours — is
//! enough to render something and not much else. The data this engine has to
//! carry between CAD, FEA, CFD and physics is mostly *not* in that list: per-node
//! displacement and stress tensors, per-face material ids and boundary-condition
//! tags, per-vertex curvature, per-element quality metrics, thickness fields,
//! manufacturing flags. Formats invent their own names for all of it.
//!
//! So attributes here are a map from name to typed buffer, with a declared
//! [`Domain`]. Importers put what they find into it, exporters write out what
//! the target format understands, and nothing in between has to be modified to
//! carry a field it has never heard of.
//!
//! ## Why the domain is part of the type
//!
//! Because the single most common attribute bug is a buffer of the right length
//! for the wrong thing. A cube has 8 vertices, 6 faces and 24 face-corners; a
//! UV buffer of length 24 is per-corner, and silently indexing it per-vertex
//! reads another corner's data. Declaring the domain lets [`AttributeSet::validate`]
//! catch that at the boundary instead of leaving it as a rendering artefact.

use iron_autodiff::Scalar;
use iron_core::{IronError, Result, Vec2, Vec3, Vec4};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// What an attribute is attached to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Domain {
    /// One value per vertex. Shared between all faces that use the vertex, so
    /// it is necessarily continuous across edges.
    Vertex,
    /// One value per face.
    Face,
    /// One value per face-corner.
    ///
    /// The domain that makes UV seams and hard edges representable: two corners
    /// at the same vertex can hold different values, which is exactly what a
    /// texture seam is.
    Corner,
    /// A single value for the whole object.
    Object,
}

impl Domain {
    pub fn name(self) -> &'static str {
        match self {
            Self::Vertex => "vertex",
            Self::Face => "face",
            Self::Corner => "corner",
            Self::Object => "object",
        }
    }
}

/// A typed buffer of attribute values.
///
/// The float variants are generic over the scalar type, so a displacement field
/// participates in differentiation exactly as positions do. Integer and string
/// variants deliberately do not: a material id has no derivative, and making
/// that explicit in the type keeps a tag out of a gradient by construction.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", content = "data", rename_all = "snake_case")]
pub enum AttributeData<S: Scalar = f64> {
    Scalar(Vec<S>),
    Vec2(Vec<Vec2<S>>),
    Vec3(Vec<Vec3<S>>),
    Vec4(Vec<Vec4<S>>),
    Int(Vec<i64>),
    Bool(Vec<bool>),
    Text(Vec<String>),
}

impl<S: Scalar> AttributeData<S> {
    pub fn len(&self) -> usize {
        match self {
            Self::Scalar(v) => v.len(),
            Self::Vec2(v) => v.len(),
            Self::Vec3(v) => v.len(),
            Self::Vec4(v) => v.len(),
            Self::Int(v) => v.len(),
            Self::Bool(v) => v.len(),
            Self::Text(v) => v.len(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The name of the element type, for diagnostics and schema export.
    pub fn type_name(&self) -> &'static str {
        match self {
            Self::Scalar(_) => "scalar",
            Self::Vec2(_) => "vec2",
            Self::Vec3(_) => "vec3",
            Self::Vec4(_) => "vec4",
            Self::Int(_) => "int",
            Self::Bool(_) => "bool",
            Self::Text(_) => "text",
        }
    }

    /// Number of scalar components per element, or `None` for non-numeric data.
    pub fn components(&self) -> Option<usize> {
        Some(match self {
            Self::Scalar(_) => 1,
            Self::Vec2(_) => 2,
            Self::Vec3(_) => 3,
            Self::Vec4(_) => 4,
            Self::Int(_) | Self::Bool(_) | Self::Text(_) => return None,
        })
    }

    /// Whether this buffer participates in differentiation.
    pub fn is_differentiable(&self) -> bool {
        self.components().is_some()
    }

    /// Keep only the elements named by `indices`, in that order.
    ///
    /// The operation every topological edit needs: decimation, welding and
    /// splitting all reorder or drop elements, and every attached attribute has
    /// to follow. Doing it here, once, is what lets those algorithms stay
    /// ignorant of which attributes a particular mesh happens to carry.
    pub fn permute(&self, indices: &[usize]) -> Self {
        fn take<T: Clone>(src: &[T], idx: &[usize]) -> Vec<T> {
            idx.iter().filter_map(|i| src.get(*i).cloned()).collect()
        }
        match self {
            Self::Scalar(v) => Self::Scalar(take(v, indices)),
            Self::Vec2(v) => Self::Vec2(take(v, indices)),
            Self::Vec3(v) => Self::Vec3(take(v, indices)),
            Self::Vec4(v) => Self::Vec4(take(v, indices)),
            Self::Int(v) => Self::Int(take(v, indices)),
            Self::Bool(v) => Self::Bool(take(v, indices)),
            Self::Text(v) => Self::Text(take(v, indices)),
        }
    }

    pub fn as_scalars(&self) -> Option<&[S]> {
        match self {
            Self::Scalar(v) => Some(v),
            _ => None,
        }
    }

    pub fn as_vec3(&self) -> Option<&[Vec3<S>]> {
        match self {
            Self::Vec3(v) => Some(v),
            _ => None,
        }
    }

    pub fn as_vec2(&self) -> Option<&[Vec2<S>]> {
        match self {
            Self::Vec2(v) => Some(v),
            _ => None,
        }
    }

    pub fn as_ints(&self) -> Option<&[i64]> {
        match self {
            Self::Int(v) => Some(v),
            _ => None,
        }
    }
}

/// One named attribute.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Attribute<S: Scalar = f64> {
    pub domain: Domain,
    pub data: AttributeData<S>,
}

impl<S: Scalar> Attribute<S> {
    pub fn new(domain: Domain, data: AttributeData<S>) -> Self {
        Self { domain, data }
    }

    pub fn len(&self) -> usize {
        self.data.len()
    }

    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }
}

/// The attributes attached to one piece of geometry.
///
/// A `BTreeMap` rather than a hash map, so iteration order is the same on every
/// run and in every process. Exported files therefore compare byte-for-byte
/// across machines, which is what makes a content hash a usable identity and a
/// re-export a clean diff.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(transparent)]
pub struct AttributeSet<S: Scalar = f64> {
    map: BTreeMap<String, Attribute<S>>,
}

/// Attribute names the engine itself understands.
///
/// Importers are free to add anything, but these names are what the operations
/// in `iron-ops` and the format writers look for, so using them is what makes a
/// field survive a round trip through an unrelated tool.
pub mod names {
    /// Per-vertex or per-corner shading normal.
    pub const NORMAL: &str = "normal";
    /// Per-corner tangent, with handedness in `w`.
    pub const TANGENT: &str = "tangent";
    /// First texture coordinate set. Further sets are `uv1`, `uv2`, ...
    pub const UV: &str = "uv";
    /// Per-vertex colour, linear RGBA.
    pub const COLOR: &str = "color";
    /// Per-face material index into the document's material table.
    pub const MATERIAL: &str = "material";
    /// Per-face smoothing group, as read from OBJ and 3ds-style formats.
    pub const SMOOTHING_GROUP: &str = "smoothing_group";
    /// Per-vertex displacement, the usual optimisation variable.
    pub const DISPLACEMENT: &str = "displacement";
    /// Per-vertex or per-face scalar field from a solver.
    pub const FIELD: &str = "field";
    /// Per-vertex radius, for point clouds and particle data.
    pub const RADIUS: &str = "radius";
    /// Per-vertex laser-return intensity, for scanned clouds.
    pub const INTENSITY: &str = "intensity";
}

impl<S: Scalar> AttributeSet<S> {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn insert(&mut self, name: impl Into<String>, attribute: Attribute<S>) {
        self.map.insert(name.into(), attribute);
    }

    pub fn set(&mut self, name: impl Into<String>, domain: Domain, data: AttributeData<S>) {
        self.insert(name, Attribute::new(domain, data));
    }

    pub fn get(&self, name: &str) -> Option<&Attribute<S>> {
        self.map.get(name)
    }

    pub fn get_mut(&mut self, name: &str) -> Option<&mut Attribute<S>> {
        self.map.get_mut(name)
    }

    pub fn remove(&mut self, name: &str) -> Option<Attribute<S>> {
        self.map.remove(name)
    }

    pub fn contains(&self, name: &str) -> bool {
        self.map.contains_key(name)
    }

    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.map.keys().map(String::as_str)
    }

    pub fn iter(&self) -> impl Iterator<Item = (&str, &Attribute<S>)> {
        self.map.iter().map(|(k, v)| (k.as_str(), v))
    }

    /// Mutable iteration that still yields each attribute's name.
    ///
    /// Needed because several passes treat an attribute differently depending on
    /// what it means — a normal transforms by the inverse transpose, a tangent
    /// does not — and that meaning is carried by the name.
    pub fn iter_mut_named(&mut self) -> impl Iterator<Item = (&str, &mut Attribute<S>)> {
        self.map.iter_mut().map(|(k, v)| (k.as_str(), v))
    }

    pub fn len(&self) -> usize {
        self.map.len()
    }

    pub fn is_empty(&self) -> bool {
        self.map.is_empty()
    }

    /// Attributes on one domain.
    pub fn on_domain(&self, domain: Domain) -> impl Iterator<Item = (&str, &Attribute<S>)> {
        self.iter().filter(move |(_, a)| a.domain == domain)
    }

    /// Convenience accessor for a `Vec3` attribute.
    pub fn vec3(&self, name: &str) -> Option<&[Vec3<S>]> {
        self.get(name)?.data.as_vec3()
    }

    /// Convenience accessor for a `Vec2` attribute.
    pub fn vec2(&self, name: &str) -> Option<&[Vec2<S>]> {
        self.get(name)?.data.as_vec2()
    }

    /// Reorder or subset every attribute on `domain`.
    ///
    /// Attributes on other domains are left alone, which is what makes this
    /// callable from a vertex-remapping pass without disturbing face data.
    pub fn permute_domain(&mut self, domain: Domain, indices: &[usize]) {
        for attribute in self.map.values_mut() {
            if attribute.domain == domain {
                attribute.data = attribute.data.permute(indices);
            }
        }
    }

    /// Check every attribute's length against the element counts it claims.
    ///
    /// `corners` is the total number of face-corners, which for a triangle mesh
    /// is three times the face count but for a polygon mesh is not.
    pub fn validate(&self, vertices: usize, faces: usize, corners: usize) -> Result<()> {
        for (name, attribute) in self.iter() {
            let expected = match attribute.domain {
                Domain::Vertex => vertices,
                Domain::Face => faces,
                Domain::Corner => corners,
                Domain::Object => 1,
            };
            if attribute.len() != expected {
                return Err(IronError::invalid_geometry(format!(
                    "attribute `{name}` is per-{} with {} values, but the mesh has {expected}",
                    attribute.domain.name(),
                    attribute.len(),
                )));
            }
        }
        Ok(())
    }

    /// Drop every attribute that is not on `domain`.
    pub fn retain_domain(&mut self, domain: Domain) {
        self.map.retain(|_, a| a.domain == domain);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn uvs(n: usize) -> AttributeData<f64> {
        AttributeData::Vec2((0..n).map(|i| Vec2::new(i as f64, 0.0)).collect())
    }

    #[test]
    fn a_corner_attribute_sized_per_vertex_is_rejected() {
        // The cube case from the module docs: 8 vertices, 6 faces, 24 corners.
        let mut set = AttributeSet::<f64>::new();
        set.set(names::UV, Domain::Corner, uvs(8));

        let err = set.validate(8, 6, 24).unwrap_err();
        let msg = err.to_string();
        assert!(msg.contains("uv"), "{msg}");
        assert!(msg.contains("24"), "{msg}");
    }

    #[test]
    fn correctly_sized_attributes_validate() {
        let mut set = AttributeSet::<f64>::new();
        set.set(names::UV, Domain::Corner, uvs(24));
        set.set(
            names::MATERIAL,
            Domain::Face,
            AttributeData::Int(vec![0; 6]),
        );
        set.set(
            names::NORMAL,
            Domain::Vertex,
            AttributeData::Vec3(vec![Vec3::unit_z(); 8]),
        );
        set.validate(8, 6, 24).unwrap();
    }

    #[test]
    fn permuting_a_domain_leaves_other_domains_untouched() {
        let mut set = AttributeSet::<f64>::new();
        set.set(
            names::NORMAL,
            Domain::Vertex,
            AttributeData::Vec3(vec![
                Vec3::unit_x(),
                Vec3::unit_y(),
                Vec3::unit_z(),
            ]),
        );
        set.set(names::MATERIAL, Domain::Face, AttributeData::Int(vec![7, 8]));

        // Keep vertices 2 and 0, in that order.
        set.permute_domain(Domain::Vertex, &[2, 0]);

        assert_eq!(
            set.vec3(names::NORMAL).unwrap(),
            &[Vec3::unit_z(), Vec3::unit_x()]
        );
        assert_eq!(
            set.get(names::MATERIAL).unwrap().data.as_ints().unwrap(),
            &[7, 8]
        );
    }

    #[test]
    fn tags_are_not_differentiable_but_fields_are() {
        let material = AttributeData::<f64>::Int(vec![0, 1]);
        let field = AttributeData::<f64>::Scalar(vec![0.5, 1.5]);
        assert!(!material.is_differentiable());
        assert!(field.is_differentiable());
        assert_eq!(field.components(), Some(1));
        assert_eq!(material.components(), None);
    }

    #[test]
    fn iteration_order_is_stable_regardless_of_insertion_order() {
        let mut a = AttributeSet::<f64>::new();
        a.set("zeta", Domain::Vertex, uvs(1));
        a.set("alpha", Domain::Vertex, uvs(1));

        let mut b = AttributeSet::<f64>::new();
        b.set("alpha", Domain::Vertex, uvs(1));
        b.set("zeta", Domain::Vertex, uvs(1));

        let names_a: Vec<_> = a.names().collect();
        let names_b: Vec<_> = b.names().collect();
        assert_eq!(names_a, names_b);
        assert_eq!(names_a, vec!["alpha", "zeta"]);
    }

    #[test]
    fn permute_ignores_indices_past_the_end_rather_than_panicking() {
        // Reached when a caller's index map is stale. Dropping the bad entries
        // keeps the buffer consistent with whatever survived.
        let data = AttributeData::<f64>::Int(vec![1, 2, 3]);
        assert_eq!(data.permute(&[2, 99, 0]).as_ints().unwrap(), &[3, 1]);
    }
}
