//! The mesh type.

use crate::attribute::{Attribute, AttributeData, AttributeSet, Domain, names};
use iron_autodiff::{Scalar, scalar::stable_sum};
use iron_core::{Aabb3, EntityId, IronError, Mat4, Result, Tolerance, Vec3};
use serde::{Deserialize, Serialize};

/// A polygonal mesh.
///
/// ## One type for triangles and n-gons
///
/// Faces are stored as a flat index buffer plus optional offsets. When
/// [`Mesh::face_offsets`] is `None` the mesh is triangles, three indices per
/// face, and the offsets are implicit — which is the layout a GPU, an STL file
/// and a physics collider all want, with no conversion.
///
/// The alternative, a separate `TriMesh` and `PolyMesh`, was rejected because
/// of what it does to everything downstream: every operation either gets written
/// twice or forces a conversion, and a conversion that is *sometimes* applied is
/// how quad topology gets silently destroyed on the way through a pipeline that
/// only needed to move the object. Here, quads survive until something actually
/// requires triangles and calls [`Mesh::triangulated`].
///
/// ## What is not stored
///
/// No adjacency, no half-edges, no normals. Adjacency is derived on demand by
/// [`crate::topology`] because it is invalidated by every edit and is far larger
/// than the mesh itself. Normals live in [`Mesh::attributes`] under
/// [`names::NORMAL`], because whether they are per-vertex or per-corner is a
/// property of the model — a cube needs per-corner, a sphere does not — and
/// hard-coding one of them into the type forces the other to be faked.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Mesh<S: Scalar = f64> {
    pub id: EntityId,
    pub name: String,
    /// Vertex positions.
    pub positions: Vec<Vec3<S>>,
    /// Face-corner indices into [`Mesh::positions`], faces laid end to end.
    pub indices: Vec<u32>,
    /// Start of each face in [`Mesh::indices`], with a final sentinel equal to
    /// `indices.len()`. `None` means every face is a triangle.
    pub face_offsets: Option<Vec<u32>>,
    pub attributes: AttributeSet<S>,
}

impl<S: Scalar> Default for Mesh<S> {
    fn default() -> Self {
        Self::new()
    }
}

impl<S: Scalar> Mesh<S> {
    pub fn new() -> Self {
        Self {
            id: EntityId::NONE,
            name: String::new(),
            positions: Vec::new(),
            indices: Vec::new(),
            face_offsets: None,
            attributes: AttributeSet::new(),
        }
    }

    /// A triangle mesh from positions and triples of indices.
    pub fn from_triangles(positions: Vec<Vec3<S>>, indices: Vec<u32>) -> Self {
        Self {
            positions,
            indices,
            ..Self::new()
        }
    }

    /// A polygon mesh from positions, a flat index buffer and per-face sizes.
    ///
    /// Sizes that sum past `u32::MAX` cannot describe a real index buffer. The
    /// running total saturates, so the final offset no longer equals the index
    /// count and [`Mesh::validate`] refuses the mesh; callers that want the
    /// error immediately use [`Mesh::try_from_polygons`].
    pub fn from_polygons(positions: Vec<Vec3<S>>, indices: Vec<u32>, sizes: &[u32]) -> Self {
        let mut offsets = Vec::with_capacity(sizes.len() + 1);
        let mut running = 0u32;
        for size in sizes {
            offsets.push(running);
            running = running.saturating_add(*size);
        }
        offsets.push(running);
        Self {
            positions,
            indices,
            face_offsets: Some(offsets),
            ..Self::new()
        }
    }

    /// [`Mesh::from_polygons`], reporting a face-size overflow as an error.
    pub fn try_from_polygons(
        positions: Vec<Vec3<S>>,
        indices: Vec<u32>,
        sizes: &[u32],
    ) -> Result<Self> {
        sizes
            .iter()
            .try_fold(0u32, |sum, size| sum.checked_add(*size))
            .ok_or_else(|| {
                IronError::invalid_geometry("face sizes sum past the largest index offset (u32)")
            })?;
        Ok(Self::from_polygons(positions, indices, sizes))
    }

    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = name.into();
        self
    }

    pub fn num_vertices(&self) -> usize {
        self.positions.len()
    }

    pub fn num_faces(&self) -> usize {
        match &self.face_offsets {
            Some(o) => o.len().saturating_sub(1),
            None => self.indices.len() / 3,
        }
    }

    /// Total face-corners — the length of any per-corner attribute.
    pub fn num_corners(&self) -> usize {
        self.indices.len()
    }

    /// Whether every face is a triangle.
    pub fn is_triangulated(&self) -> bool {
        match &self.face_offsets {
            None => true,
            Some(_) => (0..self.num_faces()).all(|f| self.face(f).len() == 3),
        }
    }

    /// The corner indices of one face.
    pub fn face(&self, f: usize) -> &[u32] {
        match &self.face_offsets {
            Some(o) => {
                let start = o[f] as usize;
                let end = o[f + 1] as usize;
                &self.indices[start..end]
            }
            None => &self.indices[f * 3..f * 3 + 3],
        }
    }

    /// Where face `f`'s corners begin in the flat corner arrays.
    pub fn face_corner_start(&self, f: usize) -> usize {
        match &self.face_offsets {
            Some(o) => o[f] as usize,
            None => f * 3,
        }
    }

    pub fn faces(&self) -> impl Iterator<Item = &[u32]> {
        (0..self.num_faces()).map(|f| self.face(f))
    }

    pub fn position(&self, vertex: u32) -> Vec3<S> {
        self.positions[vertex as usize]
    }

    /// The three vertices of a triangle face.
    pub fn triangle(&self, f: usize) -> Option<[Vec3<S>; 3]> {
        let idx = self.face(f);
        if idx.len() != 3 {
            return None;
        }
        Some([
            self.position(idx[0]),
            self.position(idx[1]),
            self.position(idx[2]),
        ])
    }

    /// Fan-triangulate every face with more than three corners.
    ///
    /// A fan is correct for convex faces and wrong for concave ones, where it
    /// produces triangles outside the polygon. That is accepted here for one
    /// reason: the faces that reach this path come from formats whose faces are
    /// convex by specification or by construction — quads from subdivision
    /// cages, n-gons from CAD tessellation. A general ear-clipping triangulator
    /// needs a face normal to project onto, so it belongs with the operations in
    /// `iron-ops`, not in the container type.
    ///
    /// Per-corner attributes are fanned alongside the indices, which is the part
    /// that is easy to forget and produces scrambled UVs when it is.
    pub fn triangulated(&self) -> Self {
        if self.is_triangulated() {
            let mut out = self.clone();
            out.face_offsets = None;
            return out;
        }

        let mut indices = Vec::with_capacity(self.num_corners());
        // Which source corner each new corner came from, so corner attributes
        // can be permuted rather than recomputed.
        let mut corner_map = Vec::with_capacity(self.num_corners());
        let mut face_map = Vec::new();

        for f in 0..self.num_faces() {
            let corners = self.face(f);
            let base = self.face_corner_start(f);
            for k in 1..corners.len().saturating_sub(1) {
                indices.extend_from_slice(&[corners[0], corners[k], corners[k + 1]]);
                corner_map.extend_from_slice(&[base, base + k, base + k + 1]);
                face_map.push(f);
            }
        }

        let mut attributes = self.attributes.clone();
        attributes.permute_domain(Domain::Corner, &corner_map);
        attributes.permute_domain(Domain::Face, &face_map);

        Self {
            id: self.id,
            name: self.name.clone(),
            positions: self.positions.clone(),
            indices,
            face_offsets: None,
            attributes,
        }
    }

    pub fn bounds(&self) -> Aabb3<S> {
        Aabb3::from_points(self.positions.iter().copied())
    }

    /// Tolerances scaled to this mesh's own size.
    pub fn tolerance(&self) -> Tolerance {
        Tolerance::for_bounds(&self.bounds())
    }

    /// Geometric normal of a face, unnormalised.
    ///
    /// Newell's method rather than a corner cross-product. For a triangle the
    /// two agree; for an n-gon that is not exactly planar — which is every n-gon
    /// that survived a transform — a corner cross-product depends on which
    /// corner was picked, and picking the one at a near-degenerate corner gives
    /// a normal pointing anywhere at all. Newell's uses every corner, so the
    /// result is the area-weighted best fit and is stable.
    pub fn face_normal_unnormalized(&self, f: usize) -> Vec3<S> {
        let corners = self.face(f);
        let mut n = Vec3::zero();
        for k in 0..corners.len() {
            let a = self.position(corners[k]);
            let b = self.position(corners[(k + 1) % corners.len()]);
            n += Vec3::new(
                (a.y() - b.y()) * (a.z() + b.z()),
                (a.z() - b.z()) * (a.x() + b.x()),
                (a.x() - b.x()) * (a.y() + b.y()),
            );
        }
        n * S::half()
    }

    /// Unit face normal, or `None` for a degenerate face.
    pub fn face_normal(&self, f: usize) -> Option<Vec3<S>> {
        self.face_normal_unnormalized(f)
            .try_normalize(S::from_f64(1e-20))
    }

    /// Area of one face.
    pub fn face_area(&self, f: usize) -> S {
        self.face_normal_unnormalized(f).length()
    }

    /// Total surface area.
    pub fn surface_area(&self) -> S {
        stable_sum((0..self.num_faces()).map(|f| self.face_area(f)))
    }

    /// Signed volume enclosed by the mesh.
    ///
    /// By the divergence theorem, summing the signed volumes of tetrahedra from
    /// the origin to each face. Meaningful only for a closed, consistently
    /// oriented mesh — see [`Mesh::volume`], which checks first.
    ///
    /// The sign is the useful part even when the mesh is open: a negative
    /// volume on geometry that should be solid means the winding is inverted,
    /// which is the single most common defect in imported STL.
    pub fn signed_volume(&self) -> S {
        let six = S::from_f64(6.0);
        let terms = (0..self.num_faces()).flat_map(|f| {
            let corners = self.face(f);
            let anchor = self.position(corners[0]);
            // Fan the face from its own first corner; each tetrahedron's signed
            // volume is a scalar triple product.
            (1..corners.len().saturating_sub(1)).map(move |k| {
                let b = self.position(corners[k]);
                let c = self.position(corners[k + 1]);
                anchor.dot(b.cross(c)) / six
            })
        });
        stable_sum(terms)
    }

    /// Enclosed volume, refusing when the mesh is not closed.
    ///
    /// The refusal is the point. A volume computed from an open shell is a
    /// number, it is just not the volume of anything, and reporting it to a
    /// physics engine as a mass property produces a body that behaves
    /// inexplicably. Callers that genuinely want the number anyway can use
    /// [`Mesh::signed_volume`].
    pub fn volume(&self) -> Result<S> {
        let boundary = crate::topology::Adjacency::build(self).boundary_edge_count();
        if boundary > 0 {
            return Err(IronError::precondition(
                "volume",
                "a closed mesh",
                format!("{boundary} boundary edge(s)"),
            ));
        }
        Ok(self.signed_volume())
    }

    /// Area-weighted centroid of the surface.
    ///
    /// Weighted, because the unweighted average of vertex positions is pulled
    /// towards wherever the tessellation happens to be dense — the nose of a
    /// scanned head, the fillet on a bracket — and is not the centroid of
    /// anything.
    pub fn surface_centroid(&self) -> Option<Vec3<S>> {
        let mut total = S::ZERO;
        let mut acc = Vec3::zero();
        for f in 0..self.num_faces() {
            let corners = self.face(f);
            let area = self.face_area(f);
            let mut c = Vec3::zero();
            for i in corners {
                c += self.position(*i);
            }
            let c = c / S::from_f64(corners.len() as f64);
            acc += c * area;
            total += area;
        }
        if total.value() > 0.0 {
            Some(acc / total)
        } else {
            None
        }
    }

    /// Recompute per-face geometric normals into [`names::NORMAL`].
    pub fn compute_face_normals(&mut self) {
        let normals: Vec<Vec3<S>> = (0..self.num_faces())
            .map(|f| self.face_normal(f).unwrap_or(Vec3::unit_z()))
            .collect();
        self.attributes.set(
            names::NORMAL,
            Domain::Face,
            AttributeData::Vec3(normals),
        );
    }

    /// Recompute per-vertex normals into [`names::NORMAL`].
    ///
    /// Weighted by face area, by using the *unnormalised* face normal whose
    /// length is already twice the area. Normalising first and then averaging
    /// would give a sliver triangle the same vote as the large face beside it,
    /// which is what makes naive normals shade badly exactly where a mesh is
    /// poorly tessellated.
    ///
    /// The result is smooth everywhere. Meshes needing hard edges want
    /// per-corner normals, which importers supply from the file rather than
    /// having them reconstructed here — the crease angle is authoring intent
    /// and cannot be recovered from the triangles.
    pub fn compute_vertex_normals(&mut self) {
        let mut normals = vec![Vec3::<S>::zero(); self.num_vertices()];
        for f in 0..self.num_faces() {
            let n = self.face_normal_unnormalized(f);
            for i in self.face(f) {
                normals[*i as usize] += n;
            }
        }
        for n in &mut normals {
            *n = n.normalize_or(Vec3::unit_z());
        }
        self.attributes.set(
            names::NORMAL,
            Domain::Vertex,
            AttributeData::Vec3(normals),
        );
    }

    /// Apply a matrix to positions, and to any attribute that is a direction.
    ///
    /// Normals go through the inverse transpose; tangents and displacements are
    /// ordinary directions. Getting this wrong under non-uniform scale is the
    /// bug described on [`Mat4::transform_normal`].
    pub fn transform(&mut self, m: &Mat4<S>) {
        for p in &mut self.positions {
            *p = m.transform_point(*p);
        }

        let normal_matrix = m.linear().try_inverse(S::from_f64(1e-20)).map(|i| i.transpose());
        for (name, attribute) in self.attributes.iter_mut_named() {
            let AttributeData::Vec3(values) = &mut attribute.data else {
                continue;
            };
            if name == names::NORMAL {
                if let Some(nm) = normal_matrix {
                    for v in values.iter_mut() {
                        *v = nm.transform(*v).normalize_or(Vec3::unit_z());
                    }
                }
            } else if name == names::TANGENT || name == names::DISPLACEMENT {
                for v in values.iter_mut() {
                    *v = m.transform_vector(*v);
                }
            }
        }

        // A mirroring transform turns every face inside out. Reversing winding
        // here means the caller never has to remember to, which is precisely the
        // omission that produces black, inside-out mirrored parts.
        if m.flips_orientation() {
            self.reverse_winding();
        }
    }

    /// Reverse every face's corner order, flipping which side is outside.
    pub fn reverse_winding(&mut self) {
        let mut corner_map = Vec::with_capacity(self.num_corners());
        for f in 0..self.num_faces() {
            let start = self.face_corner_start(f);
            let n = self.face(f).len();
            // Keep corner 0 fixed and reverse the rest, so a face's "first"
            // corner is stable. Formats that record a per-face start corner —
            // and users reading index lists in a diff — depend on that.
            corner_map.push(start);
            corner_map.extend((1..n).rev().map(|k| start + k));
        }
        let reordered: Vec<u32> = corner_map.iter().map(|c| self.indices[*c]).collect();
        self.indices = reordered;
        self.attributes.permute_domain(Domain::Corner, &corner_map);

        // Face and vertex normals are geometric consequences of the winding, so
        // they invert with it.
        for (name, attribute) in self.attributes.iter_mut_named() {
            if name == names::NORMAL {
                if let AttributeData::Vec3(values) = &mut attribute.data {
                    for v in values.iter_mut() {
                        *v = -*v;
                    }
                }
            }
        }
    }

    /// Append another mesh, offsetting its indices.
    ///
    /// Attributes are merged only where both meshes carry the same name on the
    /// same domain; anything present on one side alone is dropped, because the
    /// alternative — inventing default values for the other half — produces a
    /// buffer that validates and lies.
    pub fn append(&mut self, other: &Self) {
        let offset = self.num_vertices() as u32;
        let old_faces = self.num_faces();
        let old_corners = self.num_corners();

        // Materialise offsets if either side has them, since the concatenation
        // of a triangle mesh and an n-gon mesh is an n-gon mesh.
        if self.face_offsets.is_some() || other.face_offsets.is_some() {
            let mut offsets = self.explicit_offsets();
            let base = self.indices.len() as u32;
            for o in other.explicit_offsets().into_iter().skip(1) {
                offsets.push(base + o);
            }
            self.face_offsets = Some(offsets);
        }

        self.positions.extend(other.positions.iter().copied());
        self.indices.extend(other.indices.iter().map(|i| i + offset));

        let mut merged = AttributeSet::new();
        for (name, mine) in self.attributes.iter() {
            let Some(theirs) = other.attributes.get(name) else {
                continue;
            };
            if theirs.domain != mine.domain {
                continue;
            }
            if let Some(data) = concat_attribute(&mine.data, &theirs.data) {
                merged.insert(name.to_string(), Attribute::new(mine.domain, data));
            }
        }
        self.attributes = merged;

        let _ = (old_faces, old_corners);
    }

    /// Offsets in explicit form, synthesising them for a triangle mesh.
    pub fn explicit_offsets(&self) -> Vec<u32> {
        match &self.face_offsets {
            Some(o) => o.clone(),
            None => (0..=self.num_faces()).map(|f| (f * 3) as u32).collect(),
        }
    }

    /// Keep only the vertices named by `keep`, in that order, and drop faces
    /// that referenced anything else.
    ///
    /// Returns the number of faces removed, so a caller can report what a
    /// cleanup actually did rather than claiming success either way.
    pub fn remap_vertices(&mut self, keep: &[usize]) -> usize {
        let mut new_index = vec![u32::MAX; self.num_vertices()];
        for (new, old) in keep.iter().enumerate() {
            if *old < new_index.len() {
                new_index[*old] = new as u32;
            }
        }

        let offsets = self.explicit_offsets();
        let mut indices = Vec::with_capacity(self.indices.len());
        let mut new_offsets = vec![0u32];
        let mut face_map = Vec::new();
        let mut corner_map = Vec::new();
        let mut dropped = 0;

        for f in 0..self.num_faces() {
            let start = offsets[f] as usize;
            let end = offsets[f + 1] as usize;
            let corners = &self.indices[start..end];
            if corners.iter().any(|i| new_index[*i as usize] == u32::MAX) {
                dropped += 1;
                continue;
            }
            for (k, i) in corners.iter().enumerate() {
                indices.push(new_index[*i as usize]);
                corner_map.push(start + k);
            }
            new_offsets.push(indices.len() as u32);
            face_map.push(f);
        }

        self.positions = keep
            .iter()
            .filter_map(|i| self.positions.get(*i).copied())
            .collect();
        self.indices = indices;
        self.face_offsets = Some(new_offsets);
        self.attributes.permute_domain(Domain::Vertex, keep);
        self.attributes.permute_domain(Domain::Face, &face_map);
        self.attributes.permute_domain(Domain::Corner, &corner_map);

        if self.is_triangulated() {
            self.face_offsets = None;
        }
        dropped
    }

    /// Check that the mesh is structurally well formed.
    ///
    /// Structure only — an index in range, a face with enough corners, a
    /// coordinate that is a real number, attribute buffers of the right length.
    /// Whether the mesh is closed or manifold is a *geometric* question asked of
    /// [`crate::topology::Adjacency`], because plenty of legitimate geometry is
    /// neither.
    pub fn validate(&self) -> Result<()> {
        let n = self.num_vertices() as u32;

        if let Some(offsets) = &self.face_offsets {
            if offsets.is_empty() {
                return Err(IronError::invalid_geometry(
                    "face offsets must end with a sentinel, but the array is empty",
                ));
            }
            if *offsets.last().unwrap() as usize != self.indices.len() {
                return Err(IronError::invalid_geometry(format!(
                    "face offsets end at {} but there are {} indices",
                    offsets.last().unwrap(),
                    self.indices.len()
                )));
            }
            if offsets.windows(2).any(|w| w[1] < w[0]) {
                return Err(IronError::invalid_geometry(
                    "face offsets are not monotonically increasing",
                ));
            }
        } else if self.indices.len() % 3 != 0 {
            return Err(IronError::invalid_geometry(format!(
                "a triangle mesh needs a multiple of 3 indices, found {}",
                self.indices.len()
            )));
        }

        if let Some(bad) = self.indices.iter().find(|i| **i >= n) {
            return Err(IronError::invalid_geometry(format!(
                "index {bad} refers past the end of {n} vertices"
            )));
        }

        for (i, p) in self.positions.iter().enumerate() {
            if !p.is_finite() {
                return Err(IronError::invalid_geometry(format!(
                    "vertex {i} is not a finite point"
                )));
            }
        }

        for f in 0..self.num_faces() {
            if self.face(f).len() < 3 {
                return Err(IronError::invalid_geometry(format!(
                    "face {f} has {} corners; a face needs at least 3",
                    self.face(f).len()
                )));
            }
        }

        self.attributes
            .validate(self.num_vertices(), self.num_faces(), self.num_corners())
    }

    /// Discard derivative information, producing a plain `f64` mesh.
    pub fn to_f64(&self) -> Mesh<f64> {
        Mesh {
            id: self.id,
            name: self.name.clone(),
            positions: self.positions.iter().map(|p| p.to_f64()).collect(),
            indices: self.indices.clone(),
            face_offsets: self.face_offsets.clone(),
            // Attributes are not carried across scalar types: doing so would
            // require re-encoding every variant, and the only caller — reading
            // an optimisation result back out — wants the positions.
            attributes: AttributeSet::new(),
        }
    }
}

impl Mesh<f64> {
    /// Lift into a differentiable mesh whose every coordinate is an independent
    /// variable.
    ///
    /// The entry point for shape optimisation: the returned vector is the
    /// parameter list, in `x, y, z` order per vertex, to be handed to
    /// [`iron_autodiff::Gradients::wrt_all`] after a reverse pass.
    pub fn as_variables(&self) -> (Mesh<iron_autodiff::Var>, Vec<iron_autodiff::Var>) {
        use iron_autodiff::Var;
        let mut params = Vec::with_capacity(self.num_vertices() * 3);
        let positions = self
            .positions
            .iter()
            .map(|p| {
                let v = Vec3::new(
                    Var::variable(p.x()),
                    Var::variable(p.y()),
                    Var::variable(p.z()),
                );
                params.extend_from_slice(&[v.x(), v.y(), v.z()]);
                v
            })
            .collect();

        let mesh = Mesh {
            id: self.id,
            name: self.name.clone(),
            positions,
            indices: self.indices.clone(),
            face_offsets: self.face_offsets.clone(),
            attributes: AttributeSet::new(),
        };
        (mesh, params)
    }
}

/// Concatenate two attribute buffers of the same variant.
fn concat_attribute<S: Scalar>(
    a: &AttributeData<S>,
    b: &AttributeData<S>,
) -> Option<AttributeData<S>> {
    fn join<T: Clone>(a: &[T], b: &[T]) -> Vec<T> {
        let mut v = a.to_vec();
        v.extend_from_slice(b);
        v
    }
    Some(match (a, b) {
        (AttributeData::Scalar(x), AttributeData::Scalar(y)) => AttributeData::Scalar(join(x, y)),
        (AttributeData::Vec2(x), AttributeData::Vec2(y)) => AttributeData::Vec2(join(x, y)),
        (AttributeData::Vec3(x), AttributeData::Vec3(y)) => AttributeData::Vec3(join(x, y)),
        (AttributeData::Vec4(x), AttributeData::Vec4(y)) => AttributeData::Vec4(join(x, y)),
        (AttributeData::Int(x), AttributeData::Int(y)) => AttributeData::Int(join(x, y)),
        (AttributeData::Bool(x), AttributeData::Bool(y)) => AttributeData::Bool(join(x, y)),
        (AttributeData::Text(x), AttributeData::Text(y)) => AttributeData::Text(join(x, y)),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives;

    /// `from_polygons` summed file-supplied face sizes with `running += size`
    /// on a `u32`: sizes of `[u32::MAX, 2]` panicked in a debug build and
    /// silently wrapped in release, producing offsets that no longer described
    /// the index buffer. The sum now saturates, so `validate` refuses the mesh
    /// instead, and `try_from_polygons` reports the overflow directly.
    #[test]
    fn face_sizes_that_overflow_u32_are_refused_not_wrapped() {
        let mesh = Mesh::<f64>::from_polygons(vec![Vec3::splat(0.0); 3], vec![0, 1, 2], &[u32::MAX, 2]);
        assert!(mesh.validate().is_err(), "an overflowed offset table validated");
    }

    /// The checked constructor reports the same overflow as an error.
    #[test]
    fn try_from_polygons_reports_face_size_overflow() {
        assert!(Mesh::<f64>::try_from_polygons(vec![], vec![], &[u32::MAX, 2]).is_err());
        assert!(Mesh::<f64>::try_from_polygons(vec![], vec![], &[3, 4]).is_ok());
    }

    #[test]
    fn a_cube_has_the_area_and_volume_of_a_cube() {
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        assert!((cube.surface_area() - 24.0).abs() < 1e-12);
        assert!((cube.volume().unwrap() - 8.0).abs() < 1e-12);
    }

    #[test]
    fn volume_refuses_an_open_mesh_instead_of_returning_a_number() {
        let mut open = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        // Remove one triangle, leaving a hole.
        open.indices.truncate(open.indices.len() - 3);

        let err = open.volume().unwrap_err();
        assert!(err.to_string().contains("closed"), "{err}");
        // The raw number is still reachable for callers who want it.
        assert!(open.signed_volume().is_finite());
    }

    #[test]
    fn inverted_winding_shows_up_as_negative_volume() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        assert!(cube.signed_volume() > 0.0);
        cube.reverse_winding();
        assert!((cube.signed_volume() + 8.0).abs() < 1e-12);
    }

    #[test]
    fn mirroring_reverses_winding_so_volume_stays_positive() {
        let mut cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        cube.transform(&Mat4::from_scale(Vec3::new(1.0, 1.0, -1.0)));
        assert!(
            cube.signed_volume() > 0.0,
            "a mirrored solid must not read as inside-out"
        );
    }

    #[test]
    fn a_quad_mesh_survives_until_triangles_are_asked_for() {
        let quad = Mesh::<f64>::from_polygons(
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(1.0, 1.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            ],
            vec![0, 1, 2, 3],
            &[4],
        );
        assert_eq!(quad.num_faces(), 1);
        assert!(!quad.is_triangulated());
        assert!((quad.surface_area() - 1.0).abs() < 1e-12);

        let tris = quad.triangulated();
        assert_eq!(tris.num_faces(), 2);
        assert!(tris.is_triangulated());
        assert!((tris.surface_area() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn triangulating_fans_corner_attributes_alongside_the_indices() {
        use crate::attribute::{AttributeData, Domain};
        use iron_core::Vec2;

        let mut quad = Mesh::<f64>::from_polygons(
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(1.0, 1.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            ],
            vec![0, 1, 2, 3],
            &[4],
        );
        let uv: Vec<Vec2<f64>> = (0..4).map(|i| Vec2::new(i as f64, 0.0)).collect();
        quad.attributes
            .set(names::UV, Domain::Corner, AttributeData::Vec2(uv));

        let tris = quad.triangulated();
        tris.validate().unwrap();
        let out = tris.attributes.vec2(names::UV).unwrap();
        // Fan (0,1,2) then (0,2,3): corner u-values follow the corners.
        assert_eq!(
            out.iter().map(|v| v.x()).collect::<Vec<_>>(),
            vec![0.0, 1.0, 2.0, 0.0, 2.0, 3.0]
        );
    }

    #[test]
    fn a_non_planar_ngon_gets_a_stable_normal() {
        // A saddle quad: no single corner cross-product represents it, but
        // Newell's method gives the same answer whichever corner you start at.
        let saddle = Mesh::<f64>::from_polygons(
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.3),
                Vec3::new(1.0, 1.0, 0.0),
                Vec3::new(0.0, 1.0, 0.3),
            ],
            vec![0, 1, 2, 3],
            &[4],
        );
        let rotated = Mesh::<f64>::from_polygons(
            saddle.positions.clone(),
            vec![1, 2, 3, 0],
            &[4],
        );
        let a = saddle.face_normal(0).unwrap();
        let b = rotated.face_normal(0).unwrap();
        assert!((a - b).length() < 1e-12, "{a:?} vs {b:?}");
    }

    #[test]
    fn vertex_normals_are_area_weighted() {
        // A large face in +z and a sliver in +x meeting at one vertex. An
        // unweighted average would tilt the normal 45 degrees; area weighting
        // leaves it nearly +z.
        let mesh_positions = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(0.0, 10.0, 0.0),
            Vec3::new(0.0, 0.0, 0.01),
        ];
        let mut m = Mesh::<f64>::from_triangles(mesh_positions, vec![0, 1, 2, 0, 3, 1]);
        m.compute_vertex_normals();
        let n = m.attributes.vec3(names::NORMAL).unwrap()[0];
        assert!(n.z() > 0.99, "got {n:?}");
    }

    #[test]
    fn validate_catches_an_out_of_range_index() {
        let bad = Mesh::<f64>::from_triangles(vec![Vec3::zero(); 3], vec![0, 1, 7]);
        let err = bad.validate().unwrap_err();
        assert!(err.to_string().contains("past the end"), "{err}");
    }

    #[test]
    fn validate_catches_a_non_finite_position() {
        let bad = Mesh::<f64>::from_triangles(
            vec![Vec3::zero(), Vec3::unit_x(), Vec3::splat(f64::NAN)],
            vec![0, 1, 2],
        );
        assert!(bad.validate().is_err());
    }

    #[test]
    fn remap_reports_the_faces_it_dropped() {
        let mut m = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let before = m.num_faces();
        // Keep only four of the eight corners: most faces must go.
        let dropped = m.remap_vertices(&[0, 1, 2, 3]);
        assert!(dropped > 0);
        assert_eq!(m.num_faces() + dropped, before);
        m.validate().unwrap();
        assert_eq!(m.num_vertices(), 4);
    }

    #[test]
    fn appending_concatenates_geometry_and_shared_attributes() {
        let mut a = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        let b = primitives::box_mesh::<f64>(Vec3::splat(1.0));
        a.compute_vertex_normals();
        let mut b2 = b.clone();
        b2.compute_vertex_normals();

        let faces = a.num_faces() + b2.num_faces();
        a.append(&b2);

        assert_eq!(a.num_faces(), faces);
        assert_eq!(a.num_vertices(), 16);
        a.validate().unwrap();
        assert_eq!(a.attributes.vec3(names::NORMAL).unwrap().len(), 16);
    }

    #[test]
    fn surface_area_is_differentiable_with_respect_to_vertex_positions() {
        use iron_autodiff::Tape;

        let _scope = Tape::scope();
        let cube = primitives::box_mesh::<f64>(Vec3::splat(2.0));
        let (diff, params) = cube.as_variables();

        let area = diff.surface_area();
        assert!((area.value() - 24.0).abs() < 1e-12);

        let g = area.backward();
        assert!(g.is_finite());
        // Every corner of a cube influences the area, and by symmetry each
        // coordinate's sensitivity has the same magnitude.
        let mags: Vec<f64> = g.wrt_all(&params).iter().map(|v| v.abs()).collect();
        assert!(mags.iter().all(|m| (*m - mags[0]).abs() < 1e-9), "{mags:?}");
        assert!(mags[0] > 0.0);
    }
}
