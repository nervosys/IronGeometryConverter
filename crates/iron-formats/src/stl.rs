//! STL, in both its encodings.
//!
//! STL is the worst format still in daily use and the most important one to get
//! right, because it is what every 3D printer, every mesh-repair tool and every
//! low-end CAD exporter speaks. It has no units, no names, no colours, no
//! hierarchy, and no vertex sharing — each triangle repeats its three corners in
//! full, so a closed solid arrives as a pile of loose faces that only *look*
//! joined.
//!
//! Two consequences shape this reader.
//!
//! The file's stated per-facet normals are **ignored**. They are redundant with
//! the winding, they are wrong in a large fraction of real files, and a reader
//! that trusts them produces geometry whose shading disagrees with its own
//! topology. The winding is authoritative; normals are recomputed from it.
//!
//! The mesh is left **unwelded**. Welding is a lossy decision with a tolerance
//! (see `iron_ops::repair::weld_vertices`), and doing it silently on import
//! would make two files that differ compare equal. The reader reports what it
//! found and leaves the choice to the caller.

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{CoordinateFrame, IronError, Location, Result, Vec3};
use iron_geom::{Document, Mesh};
use std::fmt::Write as _;

/// STL declares no unit, so an importer has to assume one.
///
/// Z-up and explicitly unitless — not millimetres, even though that is what an
/// STL usually contains. Recording "unknown" means a later conversion to a
/// format that does have units will decline to rescale rather than multiplying
/// by a factor nobody checked.
const ASSUMED_FRAME: CoordinateFrame = CoordinateFrame::UNITLESS_Z_UP;

/// The fixed size of a binary STL header.
const BINARY_HEADER: usize = 80;
/// Bytes per triangle record: 4 vectors of 3 floats, plus an attribute word.
const BINARY_TRIANGLE: usize = 50;

/// Whether `bytes` have exactly the length a binary STL declares for itself.
///
/// A binary file is an 80-byte header, a little-endian triangle count and
/// fifty bytes per triangle, so its length is fixed by its own count. That is
/// a far stronger signal than the header text, which is free-form and which
/// some exporters start with `solid` -- and which can say `facet` or `vertex`
/// too. An ASCII file matching it by accident would need its text to spell a
/// count that happens to equal its own length.
pub(crate) fn is_binary_sized(bytes: &[u8]) -> bool {
    if bytes.len() < BINARY_HEADER + 4 {
        return false;
    }
    let count = u32::from_le_bytes([
        bytes[BINARY_HEADER],
        bytes[BINARY_HEADER + 1],
        bytes[BINARY_HEADER + 2],
        bytes[BINARY_HEADER + 3],
    ]) as u64;
    bytes.len() as u64 == (BINARY_HEADER as u64 + 4) + count * BINARY_TRIANGLE as u64
}

fn frame(context: &ImportContext) -> CoordinateFrame {
    context.assume_frame.unwrap_or(ASSUMED_FRAME)
}

/// Reads binary STL.
pub struct StlBinaryImporter;

impl Importer for StlBinaryImporter {
    fn format(&self) -> Format {
        Format::StlBinary
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        if bytes.len() < BINARY_HEADER + 4 {
            return Err(IronError::parse(
                "stl",
                Location::Byte(bytes.len()),
                "too short to contain an 80-byte header and a triangle count",
            ));
        }

        let count = u32::from_le_bytes([
            bytes[BINARY_HEADER],
            bytes[BINARY_HEADER + 1],
            bytes[BINARY_HEADER + 2],
            bytes[BINARY_HEADER + 3],
        ]) as usize;

        // Saturating, so the guard below cannot be walked past by wrapping.
        //
        // On a 64-bit target this changes nothing: `u32::MAX * 50` is about
        // 2.1e11 and fits easily. On a 32-bit one it is the whole difference —
        // the product wraps to something small, `bytes.len() < expected` then
        // passes, and the loop afterwards indexes far past the end of the file.
        // `iron-ffi` is a C ABI that a host chooses the word size of, so "we
        // only build 64-bit" is not a property of this code.
        //
        // The same shape as findings 9 and 10 in docs/SECURITY-AUDIT.md: a
        // bounds check that computes its bound by wrapping is not a bounds
        // check.
        let expected = BINARY_HEADER + 4 + count.saturating_mul(BINARY_TRIANGLE);
        if bytes.len() < expected {
            // Worth being precise: a truncated download and a file whose count
            // field is wrong look identical otherwise, and the numbers say which.
            return Err(IronError::parse(
                "stl",
                Location::Byte(bytes.len()),
                format!(
                    "the header declares {count} triangles, which needs {expected} bytes, but the file is {}",
                    bytes.len()
                ),
            ));
        }

        let mut positions = Vec::with_capacity(count * 3);
        let mut indices = Vec::with_capacity(count * 3);
        for t in 0..count {
            let at = BINARY_HEADER + 4 + t * BINARY_TRIANGLE;
            // Skip the stored normal: the winding is authoritative.
            for corner in 0..3 {
                let base = at + 12 + corner * 12;
                positions.push(Vec3::new(
                    read_f32(bytes, base) as f64,
                    read_f32(bytes, base + 4) as f64,
                    read_f32(bytes, base + 8) as f64,
                ));
                indices.push((positions.len() - 1) as u32);
            }
        }

        finish(positions, indices, context)
    }
}

/// Reads ASCII STL.
pub struct StlAsciiImporter;

impl Importer for StlAsciiImporter {
    fn format(&self) -> Format {
        Format::StlAscii
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        match self.read_text(bytes, context) {
            // Detection from a file's first kilobyte cannot see its length, so a
            // binary STL whose header begins `solid` can arrive here. If the
            // bytes are exactly as long as a binary file declares itself to be,
            // that is what they are: reading them as text finds no facets, and
            // an empty mesh is not the answer.
            Ok(document) if document.meshes.iter().all(|m| m.num_faces() == 0) => {
                if is_binary_sized(bytes) {
                    StlBinaryImporter.read(bytes, context)
                } else {
                    Ok(document)
                }
            }
            Err(_) if is_binary_sized(bytes) => StlBinaryImporter.read(bytes, context),
            other => other,
        }
    }
}

impl StlAsciiImporter {
    fn read_text(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let text = String::from_utf8_lossy(bytes);
        let mut positions = Vec::new();
        let mut indices = Vec::new();
        let mut corners_in_facet = 0usize;

        for (number, line) in text.lines().enumerate() {
            let line = line.trim();
            let mut words = line.split_whitespace();
            match words.next() {
                Some("vertex") => {
                    let values: Vec<&str> = words.collect();
                    if values.len() < 3 {
                        return Err(IronError::parse(
                            "stl",
                            Location::Line(number + 1),
                            format!("a vertex needs 3 coordinates, found {}", values.len()),
                        ));
                    }
                    let mut p = Vec3::zero();
                    for (axis, value) in values.iter().take(3).enumerate() {
                        p.c[axis] = value.parse::<f64>().map_err(|_| {
                            IronError::parse(
                                "stl",
                                Location::Line(number + 1),
                                format!("`{value}` is not a number"),
                            )
                        })?;
                    }
                    positions.push(p);
                    corners_in_facet += 1;
                }
                Some("endloop") => {
                    if corners_in_facet == 3 {
                        let base = (positions.len() - 3) as u32;
                        indices.extend_from_slice(&[base, base + 1, base + 2]);
                    } else if corners_in_facet != 0 {
                        return Err(IronError::parse(
                            "stl",
                            Location::Line(number + 1),
                            format!("a facet must have 3 vertices, found {corners_in_facet}"),
                        ));
                    }
                    corners_in_facet = 0;
                }
                _ => {}
            }
        }

        finish(positions, indices, context)
    }
}

fn finish(
    positions: Vec<Vec3<f64>>,
    indices: Vec<u32>,
    context: &ImportContext,
) -> Result<Document<f64>> {
    let mut document = Document::new(frame(context));
    let mesh = Mesh::from_triangles(positions, indices).with_name(context.object_name());
    mesh.validate()?;

    let triangles = mesh.num_faces();
    document.add_mesh_node(mesh, None)?;
    document.metadata.insert(
        "source_format".into(),
        "stl (no units, no names, no vertex sharing)".into(),
    );
    document.record(
        "import_stl",
        format!(
            "{triangles} loose triangles; stated normals ignored in favour of winding, vertices left unwelded"
        ),
    );
    Ok(document)
}

fn read_f32(bytes: &[u8], at: usize) -> f32 {
    let mut b = [0u8; 4];
    b.copy_from_slice(&bytes[at..at + 4]);
    f32::from_le_bytes(b)
}

/// Every triangle of a document, in world space.
///
/// STL has no hierarchy, so instancing is baked here — a bolt placed fifty times
/// is written fifty times, which is the only thing the format can express.
fn world_triangles(document: &Document<f64>) -> Vec<[Vec3<f64>; 3]> {
    let mut out = Vec::new();
    for (geometry, matrix) in document.scene.flatten() {
        let iron_geom::GeometryRef::Mesh(id) = geometry else {
            continue;
        };
        let Some(mesh) = document.mesh(id) else {
            continue;
        };
        let triangulated = mesh.triangulated();
        let flips = matrix.flips_orientation();
        for f in 0..triangulated.num_faces() {
            let Some(t) = triangulated.triangle(f) else {
                continue;
            };
            let mut corners = [
                matrix.transform_point(t[0]),
                matrix.transform_point(t[1]),
                matrix.transform_point(t[2]),
            ];
            if flips {
                corners.swap(1, 2);
            }
            out.push(corners);
        }
    }
    out
}

fn facet_normal(t: &[Vec3<f64>; 3]) -> Vec3<f64> {
    (t[1] - t[0])
        .cross(t[2] - t[0])
        .try_normalize(1e-20)
        .unwrap_or(Vec3::zero())
}

/// Writes binary STL.
pub struct StlBinaryExporter;

impl Exporter for StlBinaryExporter {
    fn format(&self) -> Format {
        Format::StlBinary
    }

    fn write(&self, document: &Document<f64>, context: &ExportContext) -> Result<Vec<u8>> {
        let triangles = world_triangles(document);
        let mut out = Vec::with_capacity(BINARY_HEADER + 4 + triangles.len() * BINARY_TRIANGLE);

        // The 80-byte header is free-form. Recording the unit here is the only
        // place STL can carry it at all, and several tools display it.
        let mut header = format!(
            "IronGeometryConverter {} units={}",
            context.object_name(),
            document.frame.unit.name()
        )
        .into_bytes();
        header.resize(BINARY_HEADER, 0);
        // A binary STL whose header begins "solid" is mistaken for ASCII by many
        // readers, which is exactly the trap the detector guards against.
        // Starting with "IronGeometryConverter" avoids putting that trap in other tools.
        out.extend_from_slice(&header);
        out.extend_from_slice(&(triangles.len() as u32).to_le_bytes());

        for t in &triangles {
            let n = facet_normal(t);
            for v in [n, t[0], t[1], t[2]] {
                for axis in 0..3 {
                    out.extend_from_slice(&(v.c[axis] as f32).to_le_bytes());
                }
            }
            // Attribute byte count, unused.
            out.extend_from_slice(&0u16.to_le_bytes());
        }
        Ok(out)
    }
}

/// Writes ASCII STL.
pub struct StlAsciiExporter;

impl Exporter for StlAsciiExporter {
    fn format(&self) -> Format {
        Format::StlAscii
    }

    fn write(&self, document: &Document<f64>, context: &ExportContext) -> Result<Vec<u8>> {
        let name = context.object_name();
        let mut out = String::new();
        let _ = writeln!(out, "solid {name}");
        for t in world_triangles(document) {
            let n = facet_normal(&t);
            let _ = writeln!(out, "  facet normal {:e} {:e} {:e}", n.x(), n.y(), n.z());
            let _ = writeln!(out, "    outer loop");
            for v in &t {
                let _ = writeln!(out, "      vertex {:e} {:e} {:e}", v.x(), v.y(), v.z());
            }
            let _ = writeln!(out, "    endloop");
            let _ = writeln!(out, "  endfacet");
        }
        let _ = writeln!(out, "endsolid {name}");
        Ok(out.into_bytes())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_core::Mat4;
    use iron_geom::{GeometryRef, Node, primitives};

    fn cube_document() -> Document<f64> {
        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        doc.add_mesh_node(primitives::box_mesh(Vec3::splat(2.0)), None)
            .unwrap();
        doc
    }

    /// A binary file, one triangle, whose 80-byte header reads like ASCII STL.
    fn binary_with_a_solid_facet_header() -> Vec<u8> {
        let mut bytes = b"solid part\n facet normal 0 0 1\n vertex 0 0 0".to_vec();
        bytes.resize(80, b' ');
        bytes.extend_from_slice(&1u32.to_le_bytes());
        let mut triangle = Vec::new();
        for value in [
            0.0f32, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0,
        ] {
            triangle.extend_from_slice(&value.to_le_bytes());
        }
        triangle.extend_from_slice(&[0, 0]);
        bytes.extend_from_slice(&triangle);
        bytes
    }

    /// A binary STL whose header began `solid` and mentioned `facet` was
    /// detected as ASCII, and the ASCII reader found no facet lines in it and
    /// returned an empty mesh with no error. When the bytes are exactly as long
    /// as a binary file declares, they are read as one.
    #[test]
    fn a_binary_file_misdetected_as_ascii_is_read_as_binary() {
        let bytes = binary_with_a_solid_facet_header();
        let doc = StlAsciiImporter
            .read(&bytes, &ImportContext::default())
            .unwrap();
        assert_eq!(doc.meshes[0].num_faces(), 1);
    }

    #[test]
    fn a_text_file_with_no_facets_is_still_an_empty_ascii_mesh() {
        // The fallback applies only to bytes that are binary-shaped.
        let doc = StlAsciiImporter
            .read(b"solid empty\nendsolid empty\n", &ImportContext::default())
            .unwrap();
        assert_eq!(doc.meshes[0].num_faces(), 0);
    }

    fn round_trip(ascii: bool) -> Document<f64> {
        let doc = cube_document();
        let context = ExportContext::default();
        let bytes = if ascii {
            StlAsciiExporter.write(&doc, &context).unwrap()
        } else {
            StlBinaryExporter.write(&doc, &context).unwrap()
        };
        let import = ImportContext::default();
        if ascii {
            StlAsciiImporter.read(&bytes, &import).unwrap()
        } else {
            StlBinaryImporter.read(&bytes, &import).unwrap()
        }
    }

    #[test]
    fn both_encodings_round_trip_the_geometry() {
        for ascii in [true, false] {
            let back = round_trip(ascii);
            let mesh = &back.meshes[0];
            assert_eq!(mesh.num_faces(), 12, "ascii = {ascii}");
            // Unwelded, as the format demands.
            assert_eq!(mesh.num_vertices(), 36);
            assert!(
                (mesh.surface_area() - 24.0).abs() < 1e-4,
                "area is {}",
                mesh.surface_area()
            );
        }
    }

    #[test]
    fn welding_an_imported_stl_recovers_a_solid() {
        // The documented workflow: the reader does not weld, the caller does.
        let mut back = round_trip(false);
        let mesh = &mut back.meshes[0];
        assert!(mesh.volume().is_err(), "unwelded, so not closed");

        iron_ops::repair::weld_vertices(mesh, 1e-6).unwrap();
        assert!((mesh.volume().unwrap() - 8.0).abs() < 1e-4);
    }

    #[test]
    fn an_imported_stl_is_unitless_rather_than_assumed_to_be_millimetres() {
        let back = round_trip(false);
        assert_eq!(back.frame.unit, iron_core::LengthUnit::Unitless);
        assert!(!back.frame.unit.is_known());
    }

    #[test]
    fn a_caller_can_state_the_units_the_file_does_not() {
        let doc = cube_document();
        let bytes = StlBinaryExporter
            .write(&doc, &ExportContext::default())
            .unwrap();
        let back = StlBinaryImporter
            .read(
                &bytes,
                &ImportContext::default().assuming(CoordinateFrame::CAD_MM),
            )
            .unwrap();
        assert_eq!(back.frame, CoordinateFrame::CAD_MM);
    }

    #[test]
    fn stored_normals_are_ignored_in_favour_of_the_winding() {
        // A single triangle whose stored normal points the wrong way. A reader
        // that trusts it would produce geometry that shades inside-out.
        let mut bytes = vec![0u8; BINARY_HEADER];
        bytes.extend_from_slice(&1u32.to_le_bytes());
        let wrong_normal = [0.0f32, 0.0, -1.0];
        let corners = [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        for v in [wrong_normal, corners[0], corners[1], corners[2]] {
            for c in v {
                bytes.extend_from_slice(&c.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&0u16.to_le_bytes());

        let doc = StlBinaryImporter
            .read(&bytes, &ImportContext::default())
            .unwrap();
        let normal = doc.meshes[0].face_normal(0).unwrap();
        assert!((normal - Vec3::unit_z()).length() < 1e-9, "got {normal:?}");
    }

    #[test]
    fn a_truncated_binary_file_says_what_does_not_add_up() {
        let mut bytes = vec![0u8; BINARY_HEADER];
        bytes.extend_from_slice(&1000u32.to_le_bytes());
        bytes.extend_from_slice(&[0u8; 50]);

        let err = StlBinaryImporter
            .read(&bytes, &ImportContext::default())
            .unwrap_err();
        let message = err.to_string();
        assert!(message.contains("1000"), "{message}");
        assert!(message.contains("but the file is"), "{message}");
    }

    #[test]
    fn a_file_too_short_for_a_header_is_rejected() {
        assert!(
            StlBinaryImporter
                .read(b"tiny", &ImportContext::default())
                .is_err()
        );
    }

    #[test]
    fn an_ascii_vertex_with_a_bad_number_names_its_line() {
        let text =
            b"solid x\n facet normal 0 0 1\n  outer loop\n   vertex 0 0 0\n   vertex nope 0 0\n";
        let err = StlAsciiImporter
            .read(text, &ImportContext::default())
            .unwrap_err();
        assert!(err.to_string().contains("line 5"), "{err}");
        assert!(err.to_string().contains("nope"), "{err}");
    }

    #[test]
    fn instancing_is_baked_because_stl_cannot_express_it() {
        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        let id = doc.add_mesh(primitives::box_mesh(Vec3::splat(1.0)));
        for i in 0..3 {
            let mut node = Node::new(format!("copy{i}"));
            node.transform =
                iron_core::Transform::from_translation(Vec3::new(i as f64 * 5.0, 0.0, 0.0));
            node.geometry.push(GeometryRef::Mesh(id));
            doc.scene.add(node, None).unwrap();
        }

        let bytes = StlBinaryExporter
            .write(&doc, &ExportContext::default())
            .unwrap();
        let back = StlBinaryImporter
            .read(&bytes, &ImportContext::default())
            .unwrap();

        assert_eq!(
            back.meshes[0].num_faces(),
            36,
            "three cubes of 12 triangles"
        );
        assert!((back.bounds().extents().x() - 11.0).abs() < 1e-4);
    }

    #[test]
    fn a_mirrored_instance_is_written_the_right_way_out() {
        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        let id = doc.add_mesh(primitives::box_mesh(Vec3::splat(2.0)));
        let mut node = Node::new("mirrored");
        node.transform =
            iron_core::Transform::from_mat4(&Mat4::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
        node.geometry.push(GeometryRef::Mesh(id));
        doc.scene.add(node, None).unwrap();

        let bytes = StlBinaryExporter
            .write(&doc, &ExportContext::default())
            .unwrap();
        let mut back = StlBinaryImporter
            .read(&bytes, &ImportContext::default())
            .unwrap();
        iron_ops::repair::weld_vertices(&mut back.meshes[0], 1e-6).unwrap();

        assert!(
            back.meshes[0].signed_volume() > 0.0,
            "a mirrored solid must not export inside-out"
        );
    }

    #[test]
    fn the_binary_header_does_not_begin_with_solid() {
        // Writing "solid" into a binary header is how tools produce files that
        // every other reader mistakes for ASCII.
        let bytes = StlBinaryExporter
            .write(&cube_document(), &ExportContext::default())
            .unwrap();
        assert!(!bytes.starts_with(b"solid"));
        assert_eq!(
            crate::format::detect(&bytes, None).map(|d| d.format).ok(),
            None,
            "no extension and no text signature, so detection needs the extension"
        );
    }

    #[test]
    fn the_written_unit_appears_in_the_header_for_tools_that_show_it() {
        let bytes = StlBinaryExporter
            .write(&cube_document(), &ExportContext::default())
            .unwrap();
        let header = String::from_utf8_lossy(&bytes[..BINARY_HEADER]);
        assert!(header.contains("millimetre"), "{header}");
    }
}
