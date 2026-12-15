//! VTK files: legacy `.vtk` (ASCII and big-endian binary) and the XML
//! `.vtp` (PolyData) and `.vtu` (UnstructuredGrid) formats.
//!
//! Both encodings are read into one neutral model, [`Piece`]: a flat point
//! array, a flat list of cells tagged with VTK cell-type numbers, and named
//! point and cell data arrays. [`build`] turns that into a document.
//!
//! ## What becomes what
//!
//! * Surface cells (triangle, polygon, quad, pixel, triangle strip) are
//!   fan-triangulated into one triangle mesh.
//! * Volume cells (tetra, hexahedron, voxel, wedge, pyramid, and the corner
//!   nodes of their quadratic forms) contribute their boundary faces. A face
//!   shared by two cells is interior and dropped, so what is left is the outer
//!   surface of the solid.
//! * Point data lands on the vertex domain. Cell data lands on the face domain,
//!   repeated for every triangle a cell produced. Normals, 2D texture
//!   coordinates and colour arrays become the engine's own attributes; the rest
//!   are carried under their own names.
//! * A file with no surface cells (only vertices, or no cells at all) becomes a
//!   point cloud.
//!
//! Refused: structured points, structured and rectilinear grids, image data
//! and the composite XML types. Dropped, with a provenance note saying how many:
//! lines and polylines (the document model has no polyline entity), polyhedra,
//! cell types this reader does not know, and arrays whose length disagrees with
//! the point or cell count.

mod legacy;
mod xmlfmt;

#[cfg(test)]
mod tests;

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use igc_core::{CoordinateFrame, IronError, Location, Result, Vec2, Vec3, Vec4};
use igc_geom::attribute::{AttributeData, AttributeSet, Domain, names};
use igc_geom::{Document, GeometryRef, Mesh, PointCloud};
use std::collections::HashMap;

/// Reads one of the VTK encodings; which one is fixed at construction.
pub struct VtkImporter {
    format: Format,
}

impl VtkImporter {
    /// Legacy `.vtk`, ASCII or binary.
    pub fn legacy() -> Self {
        Self {
            format: Format::VtkLegacy,
        }
    }
    /// XML polygonal data, `.vtp`.
    pub fn poly_data() -> Self {
        Self {
            format: Format::VtkPolyData,
        }
    }
    /// XML unstructured grid, `.vtu`.
    pub fn unstructured() -> Self {
        Self {
            format: Format::VtkUnstructured,
        }
    }

    /// Read the document while giving a caller access to the original cells and arrays.
    ///
    /// The grid has validated point indices and array lengths. The document still
    /// carries the extracted boundary, as in the regular importer.
    pub fn read_with_grid<T>(
        &self,
        bytes: &[u8],
        context: &ImportContext,
        extract: impl FnOnce(VtkGrid<'_>) -> T,
    ) -> Result<(Document<f64>, T)> {
        let mut piece = match self.format {
            Format::VtkLegacy => legacy::parse(bytes)?,
            _ => xmlfmt::parse(bytes)?,
        };
        piece.finish()?;
        let result = extract(VtkGrid(&piece));
        Ok((build(piece, context)?, result))
    }
}

impl Importer for VtkImporter {
    fn format(&self) -> Format {
        self.format
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        self.read_with_grid(bytes, context, |_| ())
            .map(|(doc, ())| doc)
    }
}

/// Validated topology and original data arrays from a VTK import.
pub struct VtkGrid<'a>(&'a Piece);

impl<'a> VtkGrid<'a> {
    /// Positions as XYZ triples.
    pub fn points(&self) -> &'a [[f64; 3]] {
        self.0.points.as_chunks::<3>().0
    }

    /// Cells in file order as VTK type numbers and their point indices.
    pub fn cells(&self) -> impl Iterator<Item = (u8, &'a [u32])> + 'a {
        let piece = self.0;
        piece.types.iter().copied().zip(
            piece
                .starts
                .windows(2)
                .map(|range| &piece.conn[range[0]..range[1]]),
        )
    }

    pub fn point_data(&self) -> &'a [VtkArray] {
        &self.0.point_data
    }

    pub fn cell_data(&self) -> &'a [VtkArray] {
        &self.0.cell_data
    }
}

pub(crate) fn error(location: Location, detail: impl Into<String>) -> IronError {
    IronError::parse("vtk", location, detail)
}

/// Which engine attribute an array stands for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Role {
    Generic,
    Normal,
    Uv,
    /// Already scaled to 0..1.
    Color,
}

/// A named array of tuples, widened to `f64`.
#[derive(Debug, Clone)]
pub struct VtkArray {
    pub name: String,
    pub comps: usize,
    pub data: Vec<f64>,
    pub(crate) role: Role,
    /// The source type was integral, so one-component data is kept as integers.
    pub integer: bool,
}

pub(crate) use VtkArray as Array;

impl VtkArray {
    fn tuples(&self) -> usize {
        self.data.len().checked_div(self.comps).unwrap_or(0)
    }
}

// VTK cell type numbers.
pub(crate) const VERTEX: u8 = 1;
pub(crate) const POLY_VERTEX: u8 = 2;
pub(crate) const LINE: u8 = 3;
pub(crate) const POLY_LINE: u8 = 4;
pub(crate) const TRIANGLE: u8 = 5;
pub(crate) const TRIANGLE_STRIP: u8 = 6;
pub(crate) const POLYGON: u8 = 7;
pub(crate) const PIXEL: u8 = 8;
pub(crate) const QUAD: u8 = 9;
pub(crate) const TETRA: u8 = 10;
pub(crate) const VOXEL: u8 = 11;
pub(crate) const HEXAHEDRON: u8 = 12;
pub(crate) const WEDGE: u8 = 13;
pub(crate) const PYRAMID: u8 = 14;
pub(crate) const POLYHEDRON: u8 = 42;

/// Everything read from a file, or from one piece of an XML file.
#[derive(Debug, Default)]
pub(crate) struct Piece {
    /// x, y, z, x, y, z ...
    pub points: Vec<f64>,
    pub types: Vec<u8>,
    /// Start of each cell in `conn`, with a trailing sentinel.
    pub starts: Vec<usize>,
    pub conn: Vec<u32>,
    pub point_data: Vec<Array>,
    pub cell_data: Vec<Array>,
    pub notes: Vec<String>,
}

pub(crate) fn to_index(value: f64) -> Option<u32> {
    (value >= 0.0 && value <= f64::from(u32::MAX) && value.fract() == 0.0).then_some(value as u32)
}

impl Piece {
    pub fn new() -> Self {
        Self {
            starts: vec![0],
            ..Self::default()
        }
    }

    pub fn num_points(&self) -> usize {
        self.points.len() / 3
    }

    pub fn num_cells(&self) -> usize {
        self.types.len()
    }

    /// Append cells given as end offsets into `conn`. `ty` names a cell's type
    /// from its index within the group and its length.
    pub fn add_cells(
        &mut self,
        ends: &[f64],
        conn: &[f64],
        ty: &dyn Fn(usize, usize) -> u8,
    ) -> Result<()> {
        let mut ids = Vec::with_capacity(conn.len());
        for value in conn {
            ids.push(to_index(*value).ok_or_else(|| {
                error(
                    Location::Unknown,
                    format!("a connectivity entry ({value}) is not a point index"),
                )
            })?);
        }
        let mut previous = 0usize;
        let mut starts = Vec::with_capacity(ends.len());
        for (i, end) in ends.iter().enumerate() {
            let end = if end.is_finite() && *end >= 0.0 && end.fract() == 0.0 {
                *end as usize
            } else {
                usize::MAX
            };
            if end < previous || end > ids.len() {
                return Err(error(
                    Location::Unknown,
                    format!("cell {i} ends at offset {end}, outside its connectivity"),
                ));
            }
            starts.push((previous, end));
            previous = end;
        }
        let base = self.conn.len();
        for (i, (a, b)) in starts.iter().enumerate() {
            self.types.push(ty(i, b - a));
            self.conn.extend_from_slice(&ids[*a..*b]);
            self.starts.push(base + *b);
        }
        Ok(())
    }

    /// Check indices and drop arrays that do not match the counts.
    pub fn finish(&mut self) -> Result<()> {
        let points = self.num_points();
        if let Some(bad) = self.conn.iter().find(|i| **i as usize >= points) {
            return Err(error(
                Location::Unknown,
                format!("a cell refers to point {bad}, but there are only {points} points"),
            ));
        }
        let cells = self.num_cells();
        for (list, expected, what) in [
            (&mut self.point_data, points, "point"),
            (&mut self.cell_data, cells, "cell"),
        ] {
            let mut dropped = Vec::new();
            list.retain(|a| {
                let ok = a.comps > 0 && a.data.len() == a.comps * expected;
                if !ok {
                    dropped.push(a.name.clone());
                }
                ok
            });
            if !dropped.is_empty() {
                self.notes.push(format!(
                    "{what} data arrays not matching the {what} count: {}",
                    dropped.join(", ")
                ));
            }
        }
        Ok(())
    }

    /// Append `other`, shifting its point indices.
    pub fn merge(&mut self, other: Piece) -> Result<()> {
        let shift = u32::try_from(self.num_points()).map_err(|_| {
            error(
                Location::Unknown,
                "more points than a 32-bit index can address",
            )
        })?;
        let (old_points, old_cells) = (self.num_points(), self.num_cells());
        let base = self.conn.len();
        self.points.extend(other.points.iter());
        self.types.extend(other.types.iter());
        self.conn.extend(other.conn.iter().map(|i| i + shift));
        self.starts
            .extend(other.starts.iter().skip(1).map(|s| s + base));
        merge_arrays(
            &mut self.point_data,
            other.point_data,
            old_points,
            other.points.len() / 3,
        );
        merge_arrays(
            &mut self.cell_data,
            other.cell_data,
            old_cells,
            other.types.len(),
        );
        self.notes.extend(other.notes);
        Ok(())
    }
}

/// Concatenate two sets of arrays by name, zero-filling where one side lacks one.
fn merge_arrays(into: &mut Vec<Array>, mut other: Vec<Array>, old_rows: usize, new_rows: usize) {
    for a in into.iter_mut() {
        match other
            .iter()
            .position(|b| b.name == a.name && b.comps == a.comps)
        {
            Some(k) => {
                let b = other.swap_remove(k);
                a.data.extend(b.data);
            }
            None => a.data.resize(a.data.len() + new_rows * a.comps, 0.0),
        }
    }
    for b in other {
        let mut data = vec![0.0; old_rows * b.comps];
        data.extend(b.data);
        into.push(Array { data, ..b });
    }
}

/// The boundary-face tables of the linear volume cells, in VTK's outward
/// winding.
fn volume_faces(ty: u8) -> Option<&'static [&'static [usize]]> {
    Some(match ty {
        TETRA => &[&[0, 1, 3], &[1, 2, 3], &[2, 0, 3], &[0, 2, 1]],
        HEXAHEDRON => &[
            &[0, 4, 7, 3],
            &[1, 2, 6, 5],
            &[0, 1, 5, 4],
            &[3, 7, 6, 2],
            &[0, 3, 2, 1],
            &[4, 5, 6, 7],
        ],
        WEDGE => &[
            &[0, 2, 1],
            &[3, 4, 5],
            &[0, 1, 4, 3],
            &[1, 2, 5, 4],
            &[2, 0, 3, 5],
        ],
        PYRAMID => &[
            &[0, 3, 2, 1],
            &[0, 1, 4],
            &[1, 2, 4],
            &[2, 3, 4],
            &[3, 0, 4],
        ],
        _ => return None,
    })
}

/// Quadratic and bi/tri-linear Lagrange cells reduce to their corner nodes.
fn linear_equivalent(ty: u8) -> Option<(u8, usize)> {
    Some(match ty {
        22 => (TRIANGLE, 3),
        23 => (QUAD, 4),
        24 => (TETRA, 4),
        25 => (HEXAHEDRON, 8),
        26 => (WEDGE, 6),
        27 => (PYRAMID, 5),
        28 => (QUAD, 4),
        29 => (HEXAHEDRON, 8),
        _ => return None,
    })
}

struct Surface {
    indices: Vec<u32>,
    /// The cell each triangle came from.
    source: Vec<u32>,
}

impl Surface {
    fn fan(&mut self, ids: &[u32], cell: u32) {
        for k in 1..ids.len().saturating_sub(1) {
            self.indices
                .extend_from_slice(&[ids[0], ids[k], ids[k + 1]]);
            self.source.push(cell);
        }
    }
}

struct BoundaryFace {
    count: u32,
    ids: [u32; 4],
    len: usize,
    cell: u32,
    order: usize,
}

fn build_surface(piece: &Piece, notes: &mut Vec<String>) -> Surface {
    let mut surface = Surface {
        indices: Vec::new(),
        source: Vec::new(),
    };
    let mut boundary: HashMap<[u32; 4], BoundaryFace> = HashMap::new();
    let (mut lines, mut verts, mut polyhedra, mut malformed) = (0usize, 0usize, 0usize, 0usize);
    let mut unknown: Vec<u8> = Vec::new();

    for cell in 0..piece.num_cells() {
        let ids = &piece.conn[piece.starts[cell]..piece.starts[cell + 1]];
        let mut ty = piece.types[cell];
        let mut ids = ids;
        if let Some((linear, count)) = linear_equivalent(ty) {
            if ids.len() >= count {
                ids = &ids[..count];
            }
            ty = linear;
        }
        let tag = cell as u32;
        match ty {
            VERTEX | POLY_VERTEX => verts += 1,
            LINE | POLY_LINE => lines += 1,
            TRIANGLE | POLYGON | QUAD => {
                if (ty == TRIANGLE && ids.len() != 3)
                    || (ty == QUAD && ids.len() != 4)
                    || ids.len() < 3
                {
                    malformed += 1;
                } else {
                    surface.fan(ids, tag);
                }
            }
            PIXEL => {
                if ids.len() == 4 {
                    surface.fan(&[ids[0], ids[1], ids[3], ids[2]], tag);
                } else {
                    malformed += 1;
                }
            }
            TRIANGLE_STRIP => {
                if ids.len() < 3 {
                    malformed += 1;
                }
                for k in 0..ids.len().saturating_sub(2) {
                    let t = if k % 2 == 0 {
                        [ids[k], ids[k + 1], ids[k + 2]]
                    } else {
                        [ids[k + 1], ids[k], ids[k + 2]]
                    };
                    surface.indices.extend_from_slice(&t);
                    surface.source.push(tag);
                }
            }
            VOXEL | TETRA | HEXAHEDRON | WEDGE | PYRAMID => {
                let reordered: Vec<u32>;
                let (table_ty, ids) = if ty == VOXEL {
                    if ids.len() != 8 {
                        malformed += 1;
                        continue;
                    }
                    reordered = [0usize, 1, 3, 2, 4, 5, 7, 6]
                        .iter()
                        .map(|k| ids[*k])
                        .collect();
                    (HEXAHEDRON, &reordered[..])
                } else {
                    (ty, ids)
                };
                let table = volume_faces(table_ty).unwrap_or(&[]);
                let need = table
                    .iter()
                    .flat_map(|f| f.iter())
                    .max()
                    .map_or(0, |m| m + 1);
                if ids.len() < need {
                    malformed += 1;
                    continue;
                }
                for face in table {
                    let mut chosen = [u32::MAX; 4];
                    for (slot, k) in face.iter().enumerate() {
                        chosen[slot] = ids[*k];
                    }
                    let mut key = chosen;
                    key.sort_unstable();
                    let order = boundary.len();
                    let entry = boundary.entry(key).or_insert(BoundaryFace {
                        count: 0,
                        ids: chosen,
                        len: face.len(),
                        cell: tag,
                        order,
                    });
                    entry.count += 1;
                }
            }
            POLYHEDRON => polyhedra += 1,
            other => {
                if !unknown.contains(&other) {
                    unknown.push(other);
                }
            }
        }
    }

    let mut kept: Vec<&BoundaryFace> = boundary.values().filter(|f| f.count == 1).collect();
    kept.sort_unstable_by_key(|f| f.order);
    for face in kept {
        surface.fan(&face.ids[..face.len], face.cell);
    }

    if lines > 0 {
        notes.push(format!(
            "{lines} line/polyline cells dropped (no polyline entity in the document model)"
        ));
    }
    if polyhedra > 0 {
        notes.push(format!("{polyhedra} polyhedron cells dropped"));
    }
    if malformed > 0 {
        notes.push(format!("{malformed} cells with too few points dropped"));
    }
    if !unknown.is_empty() {
        notes.push(format!("cell types not supported, dropped: {unknown:?}"));
    }
    if verts > 0 && !surface.source.is_empty() {
        notes.push(format!(
            "{verts} vertex cells dropped alongside the surface"
        ));
    }
    surface
}

/// Pick a name no attribute has yet.
fn free_name(set: &AttributeSet<f64>, wanted: &str, domain: Domain) -> String {
    let reserved = [
        names::NORMAL,
        names::TANGENT,
        names::UV,
        names::COLOR,
        names::MATERIAL,
        names::SMOOTHING_GROUP,
        names::DISPLACEMENT,
        names::FIELD,
        names::RADIUS,
        names::INTENSITY,
    ];
    if !set.contains(wanted) && !reserved.contains(&wanted) {
        return wanted.to_string();
    }
    let mut candidate = format!("{wanted}.{}", domain.name());
    let mut n = 1;
    while set.contains(&candidate) || reserved.contains(&candidate.as_str()) {
        n += 1;
        candidate = format!("{wanted}.{}.{n}", domain.name());
    }
    candidate
}

/// An array as engine attribute data, taking rows `rows` of it (or all, in order).
fn attribute_data(array: &Array, rows: Option<&[u32]>) -> Vec<(Option<usize>, AttributeData<f64>)> {
    let c = array.comps;
    let count = rows.map_or(array.tuples(), <[u32]>::len);
    let row = |i: usize| -> &[f64] {
        let r = rows.map_or(i, |r| r[i] as usize);
        &array.data[r * c..(r + 1) * c]
    };
    let v2 = |r: &[f64]| Vec2::new(r[0], r[1]);
    let v3 = |r: &[f64]| Vec3::new(r[0], r[1], r[2]);
    let v4 = |r: &[f64]| Vec4::new(r[0], r[1], r[2], r[3]);
    let data = match (array.role, c) {
        (Role::Normal, 3) => AttributeData::Vec3((0..count).map(|i| v3(row(i))).collect()),
        (Role::Uv, 2) => AttributeData::Vec2((0..count).map(|i| v2(row(i))).collect()),
        (Role::Color, 3) => AttributeData::Vec4(
            (0..count)
                .map(|i| {
                    let r = row(i);
                    Vec4::new(r[0], r[1], r[2], 1.0)
                })
                .collect(),
        ),
        (Role::Color, 4) => AttributeData::Vec4((0..count).map(|i| v4(row(i))).collect()),
        (_, 1) if array.integer => {
            AttributeData::Int((0..count).map(|i| row(i)[0] as i64).collect())
        }
        (_, 1) => AttributeData::Scalar((0..count).map(|i| row(i)[0]).collect()),
        (_, 2) => AttributeData::Vec2((0..count).map(|i| v2(row(i))).collect()),
        (_, 3) => AttributeData::Vec3((0..count).map(|i| v3(row(i))).collect()),
        (_, 4) => AttributeData::Vec4((0..count).map(|i| v4(row(i))).collect()),
        _ => {
            return (0..c)
                .map(|k| {
                    (
                        Some(k),
                        AttributeData::Scalar((0..count).map(|i| row(i)[k]).collect()),
                    )
                })
                .collect();
        }
    };
    vec![(None, data)]
}

fn attach(set: &mut AttributeSet<f64>, arrays: &[Array], domain: Domain, rows: Option<&[u32]>) {
    for array in arrays {
        let special = match (array.role, array.comps) {
            (Role::Normal, 3) => Some(names::NORMAL),
            (Role::Uv, 2) => Some(names::UV),
            (Role::Color, 3 | 4) => Some(names::COLOR),
            _ => None,
        };
        for (column, data) in attribute_data(array, rows) {
            let name = match (special, column) {
                (Some(s), _) if !set.contains(s) => s.to_string(),
                (_, Some(k)) => free_name(set, &format!("{}_{k}", array.name), domain),
                _ => free_name(set, &array.name, domain),
            };
            set.set(name, domain, data);
        }
    }
}

fn build(mut piece: Piece, context: &ImportContext) -> Result<Document<f64>> {
    if piece.num_points() == 0 {
        return Err(error(Location::Unknown, "the file contains no points"));
    }
    let mut notes = std::mem::take(&mut piece.notes);
    let positions: Vec<Vec3<f64>> = piece
        .points
        .as_chunks::<3>()
        .0
        .iter()
        .map(|p| Vec3::new(p[0], p[1], p[2]))
        .collect();
    let surface = build_surface(&piece, &mut notes);
    let mut document = Document::new(
        context
            .assume_frame
            .unwrap_or(CoordinateFrame::UNITLESS_Z_UP),
    );
    let (points, faces) = (piece.num_points(), surface.source.len());

    if faces > 0 {
        let mut mesh = Mesh::from_triangles(positions, surface.indices);
        mesh.name = context.object_name();
        attach(
            &mut mesh.attributes,
            &piece.point_data,
            Domain::Vertex,
            None,
        );
        attach(
            &mut mesh.attributes,
            &piece.cell_data,
            Domain::Face,
            Some(&surface.source),
        );
        mesh.validate()?;
        document.add_mesh_node(mesh, None)?;
    } else {
        let mut cloud = PointCloud::from_points(positions).with_name(context.object_name());
        attach(
            &mut cloud.attributes,
            &piece.point_data,
            Domain::Vertex,
            None,
        );
        if !piece.cell_data.is_empty() {
            notes.push(format!(
                "{} cell data arrays dropped (the file has no surface cells)",
                piece.cell_data.len()
            ));
        }
        cloud.validate()?;
        let id = document.add_cloud(cloud);
        let mut node = igc_geom::Node::new(context.object_name());
        node.geometry.push(GeometryRef::PointCloud(id));
        document.scene.add(node, None)?;
    }

    document.record(
        "import_vtk",
        format!(
            "{points} points, {faces} triangles, {} point and {} cell arrays",
            piece.point_data.len(),
            piece.cell_data.len()
        ),
    );
    if !notes.is_empty() {
        document.record("import_vtk_omitted", notes.join("; "));
    }
    Ok(document)
}
