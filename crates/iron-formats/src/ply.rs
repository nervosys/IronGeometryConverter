//! Stanford PLY, ASCII and binary little-endian.
//!
//! PLY is the format scanning and reconstruction pipelines actually use, and it
//! is the only widely supported format whose header *declares its own schema*:
//! a file says which elements it contains, which properties each has and what
//! type each property is. That makes it the natural carrier for per-vertex data
//! the engine cannot anticipate — confidence, curvature, laser return,
//! classification, solver output.
//!
//! This reader is therefore driven by the header rather than by a fixed list of
//! expected properties. Anything it recognises by name becomes a typed
//! attribute; anything it does not is still read, still typed, and still carried
//! through, because a scan pipeline's custom property is exactly the thing a
//! converter must not silently drop.

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{CoordinateFrame, IronError, Location, Result, Vec3};
use iron_geom::attribute::{AttributeData, Domain, names};
use iron_geom::{Document, GeometryRef, Mesh, PointCloud};
use std::fmt::Write as _;

/// A scalar type a PLY property can have.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PlyType {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
    F64,
}

impl PlyType {
    fn parse(name: &str) -> Option<Self> {
        Some(match name {
            "char" | "int8" => Self::I8,
            "uchar" | "uint8" => Self::U8,
            "short" | "int16" => Self::I16,
            "ushort" | "uint16" => Self::U16,
            "int" | "int32" => Self::I32,
            "uint" | "uint32" => Self::U32,
            "float" | "float32" => Self::F32,
            "double" | "float64" => Self::F64,
            _ => return None,
        })
    }

    fn size(self) -> usize {
        match self {
            Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32 | Self::U32 | Self::F32 => 4,
            Self::F64 => 8,
        }
    }

    fn read(self, bytes: &[u8], at: usize) -> f64 {
        let s = &bytes[at..at + self.size()];
        match self {
            Self::I8 => s[0] as i8 as f64,
            Self::U8 => s[0] as f64,
            Self::I16 => i16::from_le_bytes([s[0], s[1]]) as f64,
            Self::U16 => u16::from_le_bytes([s[0], s[1]]) as f64,
            Self::I32 => i32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f64,
            Self::U32 => u32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f64,
            Self::F32 => f32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f64,
            Self::F64 => f64::from_le_bytes([s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]]),
        }
    }

    fn name(self) -> &'static str {
        match self {
            Self::I8 => "char",
            Self::U8 => "uchar",
            Self::I16 => "short",
            Self::U16 => "ushort",
            Self::I32 => "int",
            Self::U32 => "uint",
            Self::F32 => "float",
            Self::F64 => "double",
        }
    }
}

#[derive(Debug, Clone)]
struct Property {
    name: String,
    kind: PlyType,
    /// For a list property: the type of the leading count.
    list_count: Option<PlyType>,
}

#[derive(Debug, Clone)]
struct Element {
    name: String,
    count: usize,
    properties: Vec<Property>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Encoding {
    Ascii,
    BinaryLittleEndian,
    BinaryBigEndian,
}

struct Header {
    encoding: Encoding,
    elements: Vec<Element>,
    /// Byte offset where the data begins.
    data_start: usize,
}

/// Two properties of one element may not share a name.
///
/// The value columns are looked up by name, so a repeated name means every
/// declaration after the first writes into the *same* column: `x` declared
/// twice collects two values per row while `y` and `z` collect one each. The
/// positions loop then ran over the longer column and indexed the shorter ones,
/// which is an index-out-of-bounds panic reachable from a file.
///
/// Caught here, where the file is actually wrong, rather than later where only
/// the symptom is visible. The length check in `read` stays as a backstop.
fn reject_duplicate(element: &Element, name: &str, line: usize) -> Result<()> {
    if element.properties.iter().any(|p| p.name == name) {
        return Err(IronError::parse(
            "ply",
            Location::Line(line),
            format!(
                "element `{}` declares a property named `{name}` twice; \
                 the columns are addressed by name, so the second would \
                 overwrite the first",
                element.name
            ),
        ));
    }
    Ok(())
}

fn parse_header(bytes: &[u8]) -> Result<Header> {
    let mut encoding = None;
    let mut elements: Vec<Element> = Vec::new();
    let mut consumed = 0usize;
    let mut found_end = false;

    // Split the raw bytes and count them as they are, then decode each line.
    // Counting decoded text instead put the body in the wrong place twice
    // over: `str::lines` strips a `\r\n` but only `\n` was added back, so a
    // CRLF header started the body one byte early per line; and a lossily
    // decoded non-UTF-8 byte (a Latin-1 comment) grows to a three-byte
    // replacement character, which moved where a binary body begins.
    for (number, raw) in bytes.split(|&b| b == b'\n').enumerate() {
        consumed += raw.len() + 1;
        let line = String::from_utf8_lossy(raw);
        let words: Vec<&str> = line.split_whitespace().collect();
        if words.is_empty() {
            continue;
        }

        match words[0] {
            "ply" => {}
            "format" => {
                encoding = Some(match words.get(1).copied() {
                    Some("ascii") => Encoding::Ascii,
                    Some("binary_little_endian") => Encoding::BinaryLittleEndian,
                    Some("binary_big_endian") => Encoding::BinaryBigEndian,
                    other => {
                        return Err(IronError::parse(
                            "ply",
                            Location::Line(number + 1),
                            format!("unrecognised format `{}`", other.unwrap_or("")),
                        ));
                    }
                });
            }
            "element" => {
                let count = words
                    .get(2)
                    .and_then(|w| w.parse::<usize>().ok())
                    .ok_or_else(|| {
                        IronError::parse(
                            "ply",
                            Location::Line(number + 1),
                            "an element declaration needs a name and a count",
                        )
                    })?;
                elements.push(Element {
                    name: words.get(1).unwrap_or(&"element").to_string(),
                    count,
                    properties: Vec::new(),
                });
            }
            "property" => {
                let element = elements.last_mut().ok_or_else(|| {
                    IronError::parse(
                        "ply",
                        Location::Line(number + 1),
                        "a property appears before any element declaration",
                    )
                })?;
                if words.get(1) == Some(&"list") {
                    let count_type = words.get(2).and_then(|w| PlyType::parse(w));
                    let item_type = words.get(3).and_then(|w| PlyType::parse(w));
                    let (Some(count_type), Some(item_type)) = (count_type, item_type) else {
                        return Err(IronError::parse(
                            "ply",
                            Location::Line(number + 1),
                            "a list property needs a count type and an item type",
                        ));
                    };
                    let name = words.get(4).unwrap_or(&"list").to_string();
                    reject_duplicate(element, &name, number + 1)?;
                    element.properties.push(Property {
                        name,
                        kind: item_type,
                        list_count: Some(count_type),
                    });
                } else {
                    let kind = words
                        .get(1)
                        .and_then(|w| PlyType::parse(w))
                        .ok_or_else(|| {
                            IronError::parse(
                                "ply",
                                Location::Line(number + 1),
                                format!(
                                    "unrecognised property type `{}`",
                                    words.get(1).unwrap_or(&"")
                                ),
                            )
                        })?;
                    let name = words.get(2).unwrap_or(&"property").to_string();
                    reject_duplicate(element, &name, number + 1)?;
                    element.properties.push(Property {
                        name,
                        kind,
                        list_count: None,
                    });
                }
            }
            "end_header" => {
                found_end = true;
                break;
            }
            _ => {}
        }
    }

    if !found_end {
        return Err(IronError::parse(
            "ply",
            Location::Unknown,
            "the header has no `end_header` line",
        ));
    }
    let encoding = encoding.ok_or_else(|| {
        IronError::parse("ply", Location::Unknown, "the header declares no format")
    })?;
    if encoding == Encoding::BinaryBigEndian {
        return Err(IronError::Unsupported {
            format: "ply (binary big-endian)".into(),
            direction: "reading",
        });
    }

    Ok(Header {
        encoding,
        elements,
        // A file ending at `end_header` with no newline counted one byte more
        // than it has.
        data_start: consumed.min(bytes.len()),
    })
}

/// Values read for one element, by property name.
#[derive(Default)]
struct Columns {
    scalars: Vec<(String, Vec<f64>)>,
    lists: Vec<(String, Vec<Vec<f64>>)>,
}

impl Columns {
    fn scalar(&self, name: &str) -> Option<&[f64]> {
        self.scalars
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, v)| v.as_slice())
    }

    fn list(&self, name: &str) -> Option<&[Vec<f64>]> {
        self.lists
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, v)| v.as_slice())
    }
}

/// Reads PLY.
pub struct PlyImporter;

impl Importer for PlyImporter {
    fn format(&self) -> Format {
        Format::PlyAscii
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let header = parse_header(bytes)?;
        let mut cursor = header.data_start;
        let mut ascii_tokens: Vec<&str> = Vec::new();
        let mut ascii_at = 0usize;
        let body_text;

        if header.encoding == Encoding::Ascii {
            body_text = String::from_utf8_lossy(&bytes[header.data_start.min(bytes.len())..]);
            ascii_tokens = body_text.split_whitespace().collect();
        }

        let mut by_element: Vec<(String, Columns)> = Vec::new();

        for element in &header.elements {
            let mut columns = Columns::default();
            for property in &element.properties {
                if property.list_count.is_some() {
                    columns.lists.push((property.name.clone(), Vec::new()));
                } else {
                    columns.scalars.push((property.name.clone(), Vec::new()));
                }
            }

            for row in 0..element.count {
                for property in &element.properties {
                    match property.list_count {
                        None => {
                            let value = match header.encoding {
                                Encoding::Ascii => next_ascii(
                                    &ascii_tokens,
                                    &mut ascii_at,
                                    &element.name,
                                    &property.name,
                                    row,
                                )?,
                                _ => {
                                    need(bytes, cursor, property.kind.size(), &element.name, row)?;
                                    let v = property.kind.read(bytes, cursor);
                                    cursor += property.kind.size();
                                    v
                                }
                            };
                            let slot = columns
                                .scalars
                                .iter_mut()
                                .find(|(n, _)| *n == property.name)
                                .expect("declared above");
                            slot.1.push(value);
                        }
                        Some(count_type) => {
                            let count = match header.encoding {
                                Encoding::Ascii => next_ascii(
                                    &ascii_tokens,
                                    &mut ascii_at,
                                    &element.name,
                                    &property.name,
                                    row,
                                )? as usize,
                                _ => {
                                    need(bytes, cursor, count_type.size(), &element.name, row)?;
                                    let c = count_type.read(bytes, cursor) as usize;
                                    cursor += count_type.size();
                                    c
                                }
                            };
                            // A list length is read from the row itself and is
                            // as attacker-controlled as any header field. Each
                            // value needs a token or a fixed number of bytes,
                            // so the rest of the input bounds it.
                            let remaining = match header.encoding {
                                Encoding::Ascii => ascii_tokens.len().saturating_sub(ascii_at),
                                _ => {
                                    bytes.len().saturating_sub(cursor) / property.kind.size().max(1)
                                }
                            };
                            let mut values =
                                Vec::with_capacity(crate::format::reserve_for(count, remaining));
                            for _ in 0..count {
                                values.push(match header.encoding {
                                    Encoding::Ascii => next_ascii(
                                        &ascii_tokens,
                                        &mut ascii_at,
                                        &element.name,
                                        &property.name,
                                        row,
                                    )?,
                                    _ => {
                                        need(
                                            bytes,
                                            cursor,
                                            property.kind.size(),
                                            &element.name,
                                            row,
                                        )?;
                                        let v = property.kind.read(bytes, cursor);
                                        cursor += property.kind.size();
                                        v
                                    }
                                });
                            }
                            let slot = columns
                                .lists
                                .iter_mut()
                                .find(|(n, _)| *n == property.name)
                                .expect("declared above");
                            slot.1.push(values);
                        }
                    }
                }
            }
            by_element.push((element.name.clone(), columns));
        }

        build_document(by_element, context)
    }
}

fn need(bytes: &[u8], at: usize, size: usize, element: &str, row: usize) -> Result<()> {
    if at + size > bytes.len() {
        return Err(IronError::parse(
            "ply",
            Location::Byte(at),
            format!("the file ends partway through `{element}` row {row}"),
        ));
    }
    Ok(())
}

fn next_ascii(
    tokens: &[&str],
    at: &mut usize,
    element: &str,
    property: &str,
    row: usize,
) -> Result<f64> {
    let token = tokens.get(*at).ok_or_else(|| {
        IronError::parse(
            "ply",
            Location::Unknown,
            format!("the file ends before `{element}` row {row} property `{property}`"),
        )
    })?;
    *at += 1;
    token.parse::<f64>().map_err(|_| {
        IronError::parse(
            "ply",
            Location::Unknown,
            format!("`{token}` in `{element}` row {row} is not a number"),
        )
    })
}

/// PLY property names the engine maps onto its own attribute names.
fn known_attribute(name: &str) -> Option<(&'static str, usize)> {
    Some(match name {
        "nx" => (names::NORMAL, 0),
        "ny" => (names::NORMAL, 1),
        "nz" => (names::NORMAL, 2),
        "red" => (names::COLOR, 0),
        "green" => (names::COLOR, 1),
        "blue" => (names::COLOR, 2),
        "s" | "u" | "texture_u" => (names::UV, 0),
        "t" | "v" | "texture_v" => (names::UV, 1),
        "intensity" => (names::INTENSITY, 0),
        "radius" => (names::RADIUS, 0),
        _ => return None,
    })
}

fn build_document(
    elements: Vec<(String, Columns)>,
    context: &ImportContext,
) -> Result<Document<f64>> {
    let vertex = elements
        .iter()
        .find(|(name, _)| name == "vertex")
        .map(|(_, c)| c)
        .ok_or_else(|| {
            IronError::parse(
                "ply",
                Location::Unknown,
                "the file declares no `vertex` element, so it contains no geometry",
            )
        })?;

    let (Some(x), Some(y), Some(z)) = (vertex.scalar("x"), vertex.scalar("y"), vertex.scalar("z"))
    else {
        return Err(IronError::parse(
            "ply",
            Location::Unknown,
            "the `vertex` element has no x, y and z properties",
        ));
    };

    // Three separate property columns, and nothing has yet required them to be
    // the same length. A truncated file gives `x` more values than `y`, and
    // indexing `y[i]` over `0..x.len()` panics — reachable from a file, which
    // makes it a host crash rather than an error.
    //
    // Refused rather than truncated to the shortest. A short column means the
    // file is malformed, and quietly returning the vertices that happened to be
    // complete is the silently-wrong answer this project keeps choosing against:
    // the caller cannot tell a deliberate cloud from a damaged one.
    if x.len() != y.len() || y.len() != z.len() {
        return Err(IronError::parse(
            "ply",
            Location::Unknown,
            format!(
                "the `vertex` element has {} x, {} y and {} z values; \
                 a vertex needs all three",
                x.len(),
                y.len(),
                z.len()
            ),
        ));
    }

    let positions: Vec<Vec3<f64>> = (0..x.len()).map(|i| Vec3::new(x[i], y[i], z[i])).collect();

    // Faces, if any. PLY calls the list `vertex_indices` or `vertex_index`
    // depending on who wrote it, and files in the wild use both.
    let faces = elements
        .iter()
        .find(|(name, _)| name == "face")
        .and_then(|(_, c)| c.list("vertex_indices").or_else(|| c.list("vertex_index")));

    let mut document = Document::new(
        context
            .assume_frame
            .unwrap_or(CoordinateFrame::UNITLESS_Z_UP),
    );

    let mut splat_degree = None;
    match faces {
        Some(faces) if !faces.is_empty() => {
            let mut indices = Vec::new();
            let mut sizes = Vec::new();
            for face in faces {
                sizes.push(face.len() as u32);
                for i in face {
                    indices.push(*i as u32);
                }
            }
            let mut mesh = if sizes.iter().all(|s| *s == 3) {
                Mesh::from_triangles(positions, indices)
            } else {
                Mesh::from_polygons(positions, indices, &sizes)
            };
            mesh.name = context.object_name();
            let vertex_count = mesh.num_vertices();
            attach_vertex_attributes(&mut mesh.attributes, vertex, vertex_count);
            mesh.validate()?;
            document.add_mesh_node(mesh, None)?;
        }
        _ => {
            // No faces: a point cloud, which is what most scanner output is.
            let mut cloud = PointCloud::from_points(positions).with_name(context.object_name());
            let count = cloud.len();
            attach_vertex_attributes(&mut cloud.attributes, vertex, count);
            cloud.validate()?;
            splat_degree = crate::splat::splat_sh_degree(&cloud);
            let id = document.add_cloud(cloud);
            let mut node = iron_geom::Node::new(context.object_name());
            node.geometry.push(GeometryRef::PointCloud(id));
            document.scene.add(node, None)?;
        }
    }

    if let Some(degree) = splat_degree {
        crate::splat::tag_document(&mut document, degree);
    }

    document.record(
        "import_ply",
        format!(
            "{} vertex properties read, of which the engine recognises {}",
            vertex.scalars.len(),
            vertex
                .scalars
                .iter()
                .filter(|(n, _)| known_attribute(n).is_some())
                .count()
        ),
    );
    Ok(document)
}

/// Turn PLY vertex columns into engine attributes.
///
/// Recognised names are assembled into vectors; everything else is carried
/// through as a named scalar attribute rather than discarded, because a
/// scanner's custom column is often the entire reason the file exists.
fn attach_vertex_attributes(
    attributes: &mut iron_geom::AttributeSet<f64>,
    columns: &Columns,
    count: usize,
) {
    let mut normal = vec![Vec3::<f64>::zero(); count];
    let mut has_normal = false;
    let mut color = vec![iron_core::Vec4::<f64>::new(0.0, 0.0, 0.0, 1.0); count];
    let mut has_color = false;
    let mut uv = vec![iron_core::Vec2::<f64>::zero(); count];
    let mut has_uv = false;

    for (name, values) in &columns.scalars {
        if matches!(name.as_str(), "x" | "y" | "z") {
            continue;
        }
        match known_attribute(name) {
            Some((names::NORMAL, axis)) => {
                has_normal = true;
                for (i, v) in values.iter().take(count).enumerate() {
                    normal[i].c[axis] = *v;
                }
            }
            Some((names::COLOR, axis)) => {
                has_color = true;
                // PLY colours are conventionally 0..255 bytes; anything above 1
                // is taken to be in that range.
                let scale = if values.iter().any(|v| *v > 1.0) {
                    1.0 / 255.0
                } else {
                    1.0
                };
                for (i, v) in values.iter().take(count).enumerate() {
                    color[i].c[axis] = v * scale;
                }
            }
            Some((names::UV, axis)) => {
                has_uv = true;
                for (i, v) in values.iter().take(count).enumerate() {
                    uv[i].c[axis] = *v;
                }
            }
            Some((known, _)) => {
                attributes.set(
                    known,
                    Domain::Vertex,
                    AttributeData::Scalar(values.iter().take(count).copied().collect()),
                );
            }
            None => {
                attributes.set(
                    name.clone(),
                    Domain::Vertex,
                    AttributeData::Scalar(values.iter().take(count).copied().collect()),
                );
            }
        }
    }

    if has_normal {
        attributes.set(names::NORMAL, Domain::Vertex, AttributeData::Vec3(normal));
    }
    if has_color {
        attributes.set(names::COLOR, Domain::Vertex, AttributeData::Vec4(color));
    }
    if has_uv {
        attributes.set(names::UV, Domain::Vertex, AttributeData::Vec2(uv));
    }
}

/// Writes PLY.
pub struct PlyExporter {
    pub binary: bool,
}

impl PlyExporter {
    pub fn ascii() -> Self {
        Self { binary: false }
    }

    pub fn binary() -> Self {
        Self { binary: true }
    }
}

impl Exporter for PlyExporter {
    fn format(&self) -> Format {
        if self.binary {
            Format::PlyBinary
        } else {
            Format::PlyAscii
        }
    }

    fn write(&self, document: &Document<f64>, _: &ExportContext) -> Result<Vec<u8>> {
        // Flatten to a single mesh, since PLY holds one element list.
        let mut combined = Mesh::<f64>::new();
        for (geometry, matrix) in document.scene.flatten() {
            if let GeometryRef::Mesh(id) = geometry
                && let Some(mesh) = document.mesh(id)
            {
                let mut placed = mesh.clone();
                placed.transform(&matrix);
                combined.append(&placed);
            }
        }
        let mut cloud_points: Vec<Vec3<f64>> = Vec::new();
        if combined.num_vertices() == 0 {
            for (geometry, matrix) in document.scene.flatten() {
                if let GeometryRef::PointCloud(id) = geometry
                    && let Some(cloud) = document.cloud(id)
                {
                    cloud_points.extend(cloud.positions.iter().map(|p| matrix.transform_point(*p)));
                }
            }
        }

        let positions = if combined.num_vertices() > 0 {
            combined.positions.clone()
        } else {
            cloud_points
        };
        let faces: Vec<Vec<u32>> = (0..combined.num_faces())
            .map(|f| combined.face(f).to_vec())
            .collect();

        let mut header = String::from("ply\n");
        let _ = writeln!(
            header,
            "format {} 1.0",
            if self.binary {
                "binary_little_endian"
            } else {
                "ascii"
            }
        );
        let _ = writeln!(
            header,
            "comment written by IronGeometryConverter; units are {}",
            document.frame.unit.name()
        );
        let _ = writeln!(header, "element vertex {}", positions.len());
        for axis in ["x", "y", "z"] {
            let _ = writeln!(header, "property {} {axis}", PlyType::F64.name());
        }
        if !faces.is_empty() {
            let _ = writeln!(header, "element face {}", faces.len());
            let _ = writeln!(header, "property list uchar int vertex_indices");
        }
        header.push_str("end_header\n");

        let mut out = header.into_bytes();
        if self.binary {
            for p in &positions {
                for axis in 0..3 {
                    out.extend_from_slice(&p.c[axis].to_le_bytes());
                }
            }
            for face in &faces {
                out.push(face.len() as u8);
                for i in face {
                    out.extend_from_slice(&(*i as i32).to_le_bytes());
                }
            }
        } else {
            let mut text = String::new();
            for p in &positions {
                let _ = writeln!(text, "{} {} {}", p.x(), p.y(), p.z());
            }
            for face in &faces {
                let _ = write!(text, "{}", face.len());
                for i in face {
                    let _ = write!(text, " {i}");
                }
                let _ = writeln!(text);
            }
            out.extend_from_slice(text.as_bytes());
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_geom::primitives;

    fn read(bytes: &[u8]) -> Result<Document<f64>> {
        PlyImporter.read(bytes, &ImportContext::default())
    }

    /// `x`, `y` and `z` are three separate property columns, and a truncated
    /// file leaves them different lengths. The positions loop ran over
    /// `0..x.len()` and indexed all three:
    ///
    /// ```text
    /// panicked at ply.rs:470: index out of bounds: the len is 8 but the index is 8
    /// ```
    ///
    /// A panic reachable from a file is a host crash — `catch_unwind` in
    /// `iron-ffi` turns it into an error at the C boundary and nowhere else.
    ///
    /// Found by the `postprocess_imported` fuzz target on its first run, which
    /// is worth noting because that target was written to reach the *pipeline*
    /// and found a defect in a parser three other targets had been over.
    #[test]
    fn a_property_declared_twice_is_refused_not_indexed_past() {
        // Declares `x` twice. Both declarations push into the *same* column,
        // because the lookup finds the first property with that name — so `x`
        // ends up with two values per row while `y` and `z` get one each.
        let text = "ply\nformat ascii 1.0\nelement vertex 2\n\
                    property float x\nproperty float x\n\
                    property float y\nproperty float z\n\
                    end_header\n0 0 0 0\n1 1 2 3\n";
        let error = read(text.as_bytes()).expect_err("an element declaring `x` twice was accepted");
        let said = format!("{error}");
        // Caught at the declaration, where the file is actually wrong, rather
        // than several hundred lines later where only the ragged columns show.
        assert!(said.contains("twice"), "{said}");
        assert!(said.contains('x'), "{said}");
    }

    #[test]
    fn a_3dgs_ply_is_tagged_as_gaussian_splats() {
        let mut text = String::from(
            "ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\n",
        );
        for n in [
            "f_dc_0", "f_dc_1", "f_dc_2", "opacity", "scale_0", "scale_1", "scale_2", "rot_0",
            "rot_1", "rot_2", "rot_3",
        ] {
            text.push_str(&format!("property float {n}\n"));
        }
        for i in 0..9 {
            text.push_str(&format!("property float f_rest_{i}\n"));
        }
        text.push_str("end_header\n");
        text.push_str(&"0 ".repeat(3 + 11 + 9));
        text.push('\n');
        let doc = read(text.as_bytes()).unwrap();
        assert_eq!(
            doc.metadata.get("gaussian_splats").map(String::as_str),
            Some("3dgs")
        );
        assert_eq!(doc.metadata.get("sh_degree").map(String::as_str), Some("1"));

        let plain = "ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nend_header\n0 0 0\n";
        assert!(
            !read(plain.as_bytes())
                .unwrap()
                .metadata
                .contains_key("gaussian_splats")
        );
    }

    /// The guard must not refuse a file that is merely *short* in a consistent
    /// way, or it would be trading a panic for a false rejection.
    #[test]
    fn a_complete_but_short_vertex_list_still_reads() {
        let text = "ply\nformat ascii 1.0\nelement vertex 2\n\
                    property float x\nproperty float y\nproperty float z\n\
                    end_header\n0 0 0\n1 2 3\n";
        let doc = read(text.as_bytes()).expect("a valid two-vertex cloud was refused");
        let points = &doc.clouds[0].positions;
        assert_eq!(points.len(), 2);
        assert_eq!(points[1], Vec3::new(1.0, 2.0, 3.0));
    }

    #[test]
    fn an_ascii_mesh_round_trips() {
        let mut doc = Document::new(CoordinateFrame::GLTF);
        doc.add_mesh_node(primitives::box_mesh::<f64>(Vec3::splat(2.0)), None)
            .unwrap();

        let bytes = PlyExporter::ascii()
            .write(&doc, &ExportContext::default())
            .unwrap();
        let back = read(&bytes).unwrap();

        assert_eq!(back.meshes[0].num_faces(), 12);
        assert!((back.meshes[0].signed_volume() - 8.0).abs() < 1e-9);
    }

    #[test]
    fn a_binary_mesh_round_trips_exactly() {
        let mut doc = Document::new(CoordinateFrame::GLTF);
        doc.add_mesh_node(primitives::sphere_mesh::<f64>(1.5, 12, 6), None)
            .unwrap();
        let original = doc.meshes[0].positions.clone();

        let bytes = PlyExporter::binary()
            .write(&doc, &ExportContext::default())
            .unwrap();
        let back = read(&bytes).unwrap();

        assert_eq!(back.meshes[0].positions, original, "f64 must be bit-exact");
    }

    #[test]
    fn quads_survive_the_list_property() {
        let mut doc = Document::new(CoordinateFrame::GLTF);
        doc.add_mesh_node(primitives::box_quads::<f64>(Vec3::splat(1.0)), None)
            .unwrap();

        for exporter in [PlyExporter::ascii(), PlyExporter::binary()] {
            let bytes = exporter.write(&doc, &ExportContext::default()).unwrap();
            let back = read(&bytes).unwrap();
            assert_eq!(back.meshes[0].num_faces(), 6);
            assert!(!back.meshes[0].is_triangulated());
        }
    }

    #[test]
    fn a_file_with_no_faces_becomes_a_point_cloud() {
        let text = "ply\nformat ascii 1.0\nelement vertex 3\n\
                    property float x\nproperty float y\nproperty float z\n\
                    end_header\n0 0 0\n1 0 0\n0 1 0\n";
        let doc = read(text.as_bytes()).unwrap();

        assert_eq!(doc.meshes.len(), 0);
        assert_eq!(doc.clouds.len(), 1);
        assert_eq!(doc.clouds[0].len(), 3);
    }

    #[test]
    fn recognised_properties_become_typed_attributes() {
        let text = "ply\nformat ascii 1.0\nelement vertex 2\n\
                    property float x\nproperty float y\nproperty float z\n\
                    property float nx\nproperty float ny\nproperty float nz\n\
                    property uchar red\nproperty uchar green\nproperty uchar blue\n\
                    end_header\n\
                    0 0 0 0 0 1 255 0 0\n1 0 0 0 1 0 0 255 0\n";
        let doc = read(text.as_bytes()).unwrap();
        let cloud = &doc.clouds[0];

        let normals = cloud.attributes.vec3(names::NORMAL).unwrap();
        assert_eq!(normals[0], Vec3::unit_z());
        assert_eq!(normals[1], Vec3::unit_y());

        // Byte colours are normalised to 0..1.
        let colors = cloud.attributes.get(names::COLOR).unwrap();
        assert_eq!(colors.domain, Domain::Vertex);
        assert_eq!(colors.len(), 2);
    }

    #[test]
    fn unrecognised_properties_are_carried_through_rather_than_dropped() {
        // A scanner's own column. Discarding it would defeat the purpose of the
        // conversion for the pipeline that produced the file.
        let text = "ply\nformat ascii 1.0\nelement vertex 2\n\
                    property float x\nproperty float y\nproperty float z\n\
                    property float confidence\nproperty int scan_line\n\
                    end_header\n0 0 0 0.9 17\n1 0 0 0.4 18\n";
        let doc = read(text.as_bytes()).unwrap();
        let attributes = &doc.clouds[0].attributes;

        assert_eq!(
            attributes
                .get("confidence")
                .unwrap()
                .data
                .as_scalars()
                .unwrap(),
            &[0.9, 0.4]
        );
        assert_eq!(
            attributes
                .get("scan_line")
                .unwrap()
                .data
                .as_scalars()
                .unwrap(),
            &[17.0, 18.0]
        );
    }

    #[test]
    fn both_spellings_of_the_face_index_list_are_accepted() {
        for name in ["vertex_indices", "vertex_index"] {
            let text = format!(
                "ply\nformat ascii 1.0\nelement vertex 3\n\
                 property float x\nproperty float y\nproperty float z\n\
                 element face 1\nproperty list uchar int {name}\n\
                 end_header\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n"
            );
            let doc = read(text.as_bytes()).unwrap();
            assert_eq!(doc.meshes.len(), 1, "{name}");
            assert_eq!(doc.meshes[0].num_faces(), 1);
        }
    }

    #[test]
    fn a_truncated_binary_body_says_which_row_ran_out() {
        let mut bytes =
            b"ply\nformat binary_little_endian 1.0\nelement vertex 3\nproperty double x\nproperty double y\nproperty double z\nend_header\n"
                .to_vec();
        bytes.extend_from_slice(&[0u8; 8 * 4]); // only 1 1/3 vertices

        let err = read(&bytes).unwrap_err();
        assert!(err.to_string().contains("vertex"), "{err}");
        assert!(err.to_string().contains("row"), "{err}");
    }

    #[test]
    fn a_header_with_no_end_marker_is_rejected() {
        let err = read(b"ply\nformat ascii 1.0\nelement vertex 1\n").unwrap_err();
        assert!(err.to_string().contains("end_header"), "{err}");
    }

    #[test]
    fn a_file_with_no_vertex_element_is_rejected() {
        let text = "ply\nformat ascii 1.0\nelement camera 1\nproperty float fov\nend_header\n60\n";
        let err = read(text.as_bytes()).unwrap_err();
        assert!(err.to_string().contains("no geometry"), "{err}");
    }

    /// Splits a written binary PLY into its header and its body, so a test can
    /// alter the header's bytes and leave the body exactly as written.
    fn binary_box() -> (Vec<u8>, Vec<u8>, Vec<Vec3<f64>>) {
        let mut doc = Document::new(CoordinateFrame::GLTF);
        doc.add_mesh_node(primitives::box_mesh::<f64>(Vec3::splat(2.0)), None)
            .unwrap();
        let positions = doc.meshes[0].positions.clone();
        let bytes = PlyExporter::binary()
            .write(&doc, &ExportContext::default())
            .unwrap();
        let marker = b"end_header\n";
        let end = bytes
            .windows(marker.len())
            .position(|w| w == marker)
            .expect("the writer emitted no end_header")
            + marker.len();
        (bytes[..end].to_vec(), bytes[end..].to_vec(), positions)
    }

    /// Windows tools write CRLF. The header used to be measured on text with
    /// the `\r` already stripped, so the body began one byte early for every
    /// header line and the first "values" were the tail of `end_header`.
    #[test]
    fn an_ascii_file_with_crlf_line_endings_reads() {
        let text = "ply\r\nformat ascii 1.0\r\nelement vertex 3\r\n\
                    property float x\r\nproperty float y\r\nproperty float z\r\n\
                    element face 1\r\nproperty list uchar int vertex_indices\r\n\
                    end_header\r\n0 0 0\r\n1 0 0\r\n0 1 0\r\n3 0 1 2\r\n";
        let doc = read(text.as_bytes()).expect("a CRLF ASCII PLY was refused");
        assert_eq!(doc.meshes[0].num_faces(), 1);
        assert_eq!(doc.meshes[0].positions[1], Vec3::new(1.0, 0.0, 0.0));
    }

    /// Worse than a refusal for binary: an offset that is merely wrong reads
    /// as plausible numbers. Bit-exact positions are the only proof it is right.
    #[test]
    fn a_binary_file_with_a_crlf_header_reads_exactly() {
        let (header, body, positions) = binary_box();
        let mut bytes = Vec::new();
        for &b in &header {
            if b == b'\n' {
                bytes.push(b'\r');
            }
            bytes.push(b);
        }
        bytes.extend_from_slice(&body);
        let back = read(&bytes).expect("a binary PLY with a CRLF header was refused");
        assert_eq!(back.meshes[0].positions, positions);
    }

    /// A comment in Latin-1 is not valid UTF-8. Decoding it lossily before
    /// counting turned one byte into three and moved the start of the body.
    #[test]
    fn a_non_utf8_comment_does_not_move_a_binary_body() {
        let (header, body, positions) = binary_box();
        let mut bytes = b"ply\ncomment Gr\xF6\xDFe in mm\n".to_vec();
        bytes.extend_from_slice(&header[b"ply\n".len()..]);
        bytes.extend_from_slice(&body);
        let back = read(&bytes).expect("a Latin-1 comment made the file unreadable");
        assert_eq!(back.meshes[0].positions, positions);
    }

    #[test]
    fn big_endian_is_declined_rather_than_misread() {
        let text = "ply\nformat binary_big_endian 1.0\nelement vertex 1\n\
                    property float x\nend_header\n";
        let err = read(text.as_bytes()).unwrap_err();
        assert_eq!(err.kind(), "unsupported");
    }
}
