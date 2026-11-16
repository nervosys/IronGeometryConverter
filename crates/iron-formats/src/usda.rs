//! USD, in its ASCII `.usda` layer.
//!
//! USD is what Omniverse and Isaac Sim are built on, so it is the format that
//! matters when the destination is a robotics simulator rather than a renderer
//! or a CAD system. The binary `.usdc` crate format is not implemented here —
//! it is a versioned, compressed, internal-layout format with no published
//! stable specification, and approximating it would produce files that appear
//! to work and then fail inside the runtime. `.usda` is the interoperable layer
//! and every USD tool reads it.
//!
//! ## What USD gets right that most formats do not
//!
//! It states its own units and up-axis in the stage metadata —
//! `metersPerUnit` and `upAxis` — so a file is self-describing in exactly the
//! way STL is not. Both are read and written here, which is what lets a
//! millimetre CAD part land in an Isaac Sim stage at the correct physical size.

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{Axis, CoordinateFrame, IronError, LengthUnit, Location, Result, Vec3};
use iron_geom::{Document, GeometryRef, Mesh};
use std::fmt::Write as _;

/// Pull the bracketed list that follows `key` inside `text`.
fn array_after<'a>(text: &'a str, key: &str) -> Option<&'a str> {
    let at = text.find(key)?;
    let rest = &text[at + key.len()..];
    let open = rest.find('[')?;
    let close = rest[open..].find(']')?;
    Some(&rest[open + 1..open + close])
}

/// Parse `(1, 2, 3), (4, 5, 6)` into points.
fn parse_points(body: &str) -> Vec<Vec3<f64>> {
    let mut out = Vec::new();
    let mut current = Vec::new();
    let mut number = String::new();

    let flush = |number: &mut String, current: &mut Vec<f64>| {
        if !number.is_empty() {
            if let Ok(v) = number.parse::<f64>() {
                current.push(v);
            }
            number.clear();
        }
    };

    for c in body.chars() {
        match c {
            '(' => current.clear(),
            ')' => {
                flush(&mut number, &mut current);
                if current.len() >= 3 {
                    out.push(Vec3::new(current[0], current[1], current[2]));
                }
                current.clear();
            }
            ',' | ' ' | '\n' | '\r' | '\t' => flush(&mut number, &mut current),
            _ => number.push(c),
        }
    }
    out
}

/// Parse a flat comma-separated integer list.
/// USD writes indices and counts as signed integers, and they are meaningless
/// when negative.
///
/// `as u32` on an `i64` wraps, so `-1` became 4,294,967,295 and travelled on as
/// a plausible-looking count. Refusing here keeps the error at the point where
/// the cause is still legible, rather than at a later check reporting a number
/// that says nothing about what was actually in the file.
fn non_negative(values: Vec<i64>, field: &str, mesh: &str) -> Result<Vec<u32>> {
    values
        .into_iter()
        .map(|v| {
            u32::try_from(v).map_err(|_| {
                IronError::parse(
                    "usda",
                    Location::Unknown,
                    format!("mesh `{mesh}`: {field} contains {v}, which is not a valid count or index"),
                )
            })
        })
        .collect()
}

fn parse_ints(body: &str) -> Vec<i64> {
    body.split(|c: char| c == ',' || c.is_whitespace())
        .filter(|s| !s.is_empty())
        .filter_map(|s| s.parse::<i64>().ok())
        .collect()
}

/// Collect every `def` block in a `.usda` document, at any depth.
///
/// Recursive, because USD nests: a stage almost always wraps its meshes in an
/// `Xform` prim, and this exporter does too. Scanning only the top level finds
/// the `Xform` and nothing inside it — which reads as an empty stage.
fn prims(text: &str) -> Vec<(String, String, String)> {
    let mut out = Vec::new();
    for (kind, name, body) in top_level_prims(text) {
        out.extend(prims(&body));
        out.push((kind, name, body));
    }
    out
}

/// Split a `.usda` fragment into its outermost `def` blocks, by brace depth.
fn top_level_prims(text: &str) -> Vec<(String, String, String)> {
    let bytes = text.as_bytes();
    let mut out = Vec::new();
    let mut at = 0usize;

    while let Some(found) = text[at..].find("def ") {
        let start = at + found + 4;
        // `def Mesh "name" { ... }` — read the type and the quoted name.
        let header_end = match text[start..].find('{') {
            Some(i) => start + i,
            None => break,
        };
        let header = &text[start..header_end];
        let kind = header.split_whitespace().next().unwrap_or("").to_string();
        let name = header
            .split('"')
            .nth(1)
            .unwrap_or("prim")
            .to_string();

        // Match the braces so a nested prim does not end its parent early.
        let mut depth = 0usize;
        let mut cursor = header_end;
        let mut body_end = header_end;
        while cursor < bytes.len() {
            match bytes[cursor] {
                b'{' => depth += 1,
                b'}' => {
                    depth -= 1;
                    if depth == 0 {
                        body_end = cursor;
                        break;
                    }
                }
                _ => {}
            }
            cursor += 1;
        }
        if body_end <= header_end {
            break;
        }

        out.push((kind, name, text[header_end + 1..body_end].to_string()));
        at = body_end + 1;
    }
    out
}

/// Reads USDA.
pub struct UsdaImporter;

impl Importer for UsdaImporter {
    fn format(&self) -> Format {
        Format::Usda
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let text = String::from_utf8_lossy(bytes);
        if !text.trim_start().starts_with("#usda") {
            return Err(IronError::parse(
                "usda",
                Location::Line(1),
                "the file does not begin with the `#usda` version pragma",
            ));
        }

        // Stage metadata: the part that makes USD self-describing.
        let up_z = text.contains("upAxis = \"Z\"");
        let metres_per_unit = text
            .find("metersPerUnit")
            .and_then(|at| {
                text[at..]
                    .split('=')
                    .nth(1)?
                    .split(['\n', ')'])
                    .next()?
                    .trim()
                    .parse::<f64>()
                    .ok()
            })
            .unwrap_or(1.0);

        let unit = unit_from_metres(metres_per_unit);
        // A USD stage declares its own up-axis and unit, which is the point of
        // that metadata; a caller's assumption does not override it.
        let declared = if up_z {
            CoordinateFrame::ISAAC_SIM.with_unit(unit)
        } else {
            CoordinateFrame::GLTF.with_unit(unit)
        };
        let frame = if text.contains("metersPerUnit") || text.contains("upAxis") {
            declared
        } else {
            context.assume_frame.unwrap_or(declared)
        };
        let mut document = Document::new(frame);

        for (kind, name, body) in prims(&text) {
            if kind != "Mesh" {
                continue;
            }
            let Some(points) = array_after(&body, "points") else {
                continue;
            };
            let positions = parse_points(points);
            if positions.is_empty() {
                continue;
            }

            let indices: Vec<u32> = match array_after(&body, "faceVertexIndices") {
                Some(b) => non_negative(parse_ints(b), "faceVertexIndices", &name)?,
                None => Vec::new(),
            };
            let counts: Vec<u32> = match array_after(&body, "faceVertexCounts") {
                Some(b) => non_negative(parse_ints(b), "faceVertexCounts", &name)?,
                None => Vec::new(),
            };

            if indices.is_empty() || counts.is_empty() {
                return Err(IronError::parse(
                    "usda",
                    Location::Unknown,
                    format!("mesh `{name}` has points but no faceVertexIndices/faceVertexCounts"),
                ));
            }
            // Summed as `u64`, not `u32`. Every one of these comes from the
            // file, and `u32` addition overflows — a panic where overflow
            // checks are on, and a wrapped total that could *match*
            // `indices.len()` where they are not, which would let a mesh
            // through on arithmetic that had quietly gone around the houses.
            // The count of entries is bounded by the file length, so a `u64`
            // total of `u32` values cannot overflow in turn.
            let declared: u64 = counts.iter().map(|c| u64::from(*c)).sum();
            if declared != indices.len() as u64 {
                return Err(IronError::parse(
                    "usda",
                    Location::Unknown,
                    format!(
                        "mesh `{name}`: faceVertexCounts sum to {declared} but there are {} indices",
                        indices.len()
                    ),
                ));
            }

            let mut mesh = if counts.iter().all(|c| *c == 3) {
                Mesh::from_triangles(positions, indices)
            } else {
                Mesh::from_polygons(positions, indices, &counts)
            };
            mesh.name = name;
            mesh.validate()?;
            document.add_mesh_node(mesh, None)?;
        }

        if document.meshes.is_empty() {
            return Err(IronError::parse(
                "usda",
                Location::Unknown,
                "the stage contains no Mesh prims",
            ));
        }

        document.record(
            "import_usda",
            format!(
                "{} mesh prim(s); stage declares {} up and metersPerUnit {metres_per_unit}",
                document.meshes.len(),
                if up_z { "Z" } else { "Y" }
            ),
        );
        Ok(document)
    }
}

/// The unit whose metre value matches, or the nearest sensible one.
fn unit_from_metres(metres: f64) -> LengthUnit {
    for candidate in [
        LengthUnit::Metre,
        LengthUnit::Centimetre,
        LengthUnit::Millimetre,
        LengthUnit::Kilometre,
        LengthUnit::Inch,
        LengthUnit::Foot,
    ] {
        if (candidate.to_metres() - metres).abs() < 1e-9 {
            return candidate;
        }
    }
    LengthUnit::Metre
}

/// Writes USDA.
pub struct UsdaExporter;

impl Exporter for UsdaExporter {
    fn format(&self) -> Format {
        Format::Usda
    }

    fn write(&self, document: &Document<f64>, _: &ExportContext) -> Result<Vec<u8>> {
        let up = document.frame.up;
        // USD only admits Y or Z as the up axis. A document whose up axis is X —
        // legal here, and produced by some survey data — is converted rather
        // than written out with a stage declaration USD cannot express.
        let (converted, up_letter) = if matches!(up, Axis::ZPos | Axis::ZNeg) {
            (document.clone(), "Z")
        } else if matches!(up, Axis::YPos | Axis::YNeg) {
            (document.clone(), "Y")
        } else {
            let mut target = document.clone();
            target.convert_frame(CoordinateFrame::ISAAC_SIM.with_unit(document.frame.unit))?;
            (target, "Z")
        };

        let metres_per_unit = if converted.frame.unit.is_known() {
            converted.frame.unit.to_metres()
        } else {
            1.0
        };

        let mut out = String::from("#usda 1.0\n");
        let _ = writeln!(out, "(");
        let _ = writeln!(out, "    defaultPrim = \"World\"");
        let _ = writeln!(out, "    metersPerUnit = {metres_per_unit}");
        let _ = writeln!(out, "    upAxis = \"{up_letter}\"");
        let _ = writeln!(out, "    doc = \"written by IronGeometryConverter\"");
        let _ = writeln!(out, ")\n");
        let _ = writeln!(out, "def Xform \"World\"\n{{");

        for (index, (geometry, matrix)) in converted.scene.flatten().iter().enumerate() {
            let GeometryRef::Mesh(id) = geometry else {
                continue;
            };
            let Some(source) = converted.mesh(*id) else {
                continue;
            };
            let mut mesh = source.clone();
            mesh.transform(matrix);

            let name = sanitise(&mesh.name, index);
            let _ = writeln!(out, "    def Mesh \"{name}\"\n    {{");

            let points: Vec<String> = mesh
                .positions
                .iter()
                .map(|p| format!("({}, {}, {})", p.x(), p.y(), p.z()))
                .collect();
            let _ = writeln!(out, "        point3f[] points = [{}]", points.join(", "));

            let counts: Vec<String> = (0..mesh.num_faces())
                .map(|f| mesh.face(f).len().to_string())
                .collect();
            let _ = writeln!(
                out,
                "        int[] faceVertexCounts = [{}]",
                counts.join(", ")
            );

            let indices: Vec<String> = mesh.indices.iter().map(u32::to_string).collect();
            let _ = writeln!(
                out,
                "        int[] faceVertexIndices = [{}]",
                indices.join(", ")
            );

            // `subdivisionScheme = "none"` marks the mesh as a polygon mesh
            // rather than a subdivision cage. Without it USD renderers subdivide
            // it, and a CAD part arrives visibly rounded off at every edge.
            let _ = writeln!(out, "        uniform token subdivisionScheme = \"none\"");
            let _ = writeln!(out, "    }}");
        }

        let _ = writeln!(out, "}}");
        Ok(out.into_bytes())
    }
}

/// USD prim names must be valid identifiers.
fn sanitise(name: &str, index: usize) -> String {
    let cleaned: String = name
        .chars()
        .map(|c| if c.is_alphanumeric() || c == '_' { c } else { '_' })
        .collect();
    if cleaned.is_empty() || cleaned.chars().next().is_some_and(|c| c.is_numeric()) {
        format!("Mesh_{index}")
    } else {
        cleaned
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_geom::primitives;

    fn read(text: &str) -> Result<Document<f64>> {
        UsdaImporter.read(text.as_bytes(), &ImportContext::default())
    }

    /// `faceVertexCounts` were summed as `u32`, and every one of them comes
    /// from the file. Found by the fuzz target in `fuzz/` once the corpus was
    /// seeded from our own writers — random bytes never got this deep into a
    /// USDA document.
    ///
    /// ```text
    /// panicked at core/src/iter/traits/accum.rs: attempt to add with overflow
    /// ```
    ///
    /// The panic is again the lucky outcome. Without overflow checks the total
    /// wraps, and a wrapped total can *equal* `indices.len()` — so the check
    /// that exists to catch a disagreeing header would pass a mesh whose counts
    /// are nonsense.
    #[test]
    fn face_counts_that_overflow_their_sum_are_refused() {
        let text = "#usda 1.0\n\
            def Mesh \"m\"\n{\n\
                point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]\n\
                int[] faceVertexCounts = [4000000000, 4000000000]\n\
                int[] faceVertexIndices = [0, 1, 2]\n\
            }\n";
        let error = read(text).expect_err("counts summing past u32 were accepted");
        let said = format!("{error}");
        assert!(said.contains("sum to"), "{said}");
    }

    /// The other half: `as u32` on an `i64` wraps, so `-1` arrived as
    /// 4,294,967,295 and was reported as a count the file never contained.
    #[test]
    fn a_negative_count_is_named_rather_than_wrapped() {
        let text = "#usda 1.0\n\
            def Mesh \"m\"\n{\n\
                point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]\n\
                int[] faceVertexCounts = [-1]\n\
                int[] faceVertexIndices = [0, 1, 2]\n\
            }\n";
        let error = read(text).expect_err("a negative faceVertexCount was accepted");
        let said = format!("{error}");
        assert!(said.contains("-1"), "the error should quote what was in the file: {said}");
        assert!(
            !said.contains("4294967295"),
            "the wrapped value reached the message: {said}"
        );
    }

    const TRIANGLE: &str = "#usda 1.0\n(\n    upAxis = \"Z\"\n    metersPerUnit = 0.01\n)\n\
        def Mesh \"tri\"\n{\n\
            point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]\n\
            int[] faceVertexCounts = [3]\n\
            int[] faceVertexIndices = [0, 1, 2]\n\
        }\n";

    #[test]
    fn stage_metadata_gives_the_frame_and_unit() {
        let doc = read(TRIANGLE).unwrap();
        assert_eq!(doc.frame.unit, LengthUnit::Centimetre);
        assert_eq!(doc.frame.up, Axis::ZPos);
        assert_eq!(doc.meshes[0].num_faces(), 1);
        assert_eq!(doc.meshes[0].name, "tri");
    }

    #[test]
    fn a_y_up_stage_is_read_as_y_up() {
        let text = TRIANGLE.replace("upAxis = \"Z\"", "upAxis = \"Y\"");
        assert_eq!(read(&text).unwrap().frame.up, Axis::YPos);
    }

    #[test]
    fn quads_survive_the_face_vertex_counts() {
        let text = "#usda 1.0\n(\n)\n\
            def Mesh \"quad\"\n{\n\
                point3f[] points = [(0,0,0), (1,0,0), (1,1,0), (0,1,0)]\n\
                int[] faceVertexCounts = [4]\n\
                int[] faceVertexIndices = [0, 1, 2, 3]\n\
            }\n";
        let doc = read(text).unwrap();
        assert!(!doc.meshes[0].is_triangulated());
        assert!((doc.meshes[0].surface_area() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn inconsistent_counts_and_indices_are_reported() {
        let text = TRIANGLE.replace("faceVertexCounts = [3]", "faceVertexCounts = [4]");
        let err = read(&text).unwrap_err();
        assert!(err.to_string().contains("sum to 4"), "{err}");
    }

    #[test]
    fn a_file_without_the_pragma_is_rejected() {
        assert!(read("def Mesh \"x\" {}").is_err());
    }

    #[test]
    fn a_stage_with_no_meshes_is_reported_rather_than_returning_nothing() {
        let err = read("#usda 1.0\n(\n)\ndef Xform \"World\"\n{\n}\n").unwrap_err();
        assert!(err.to_string().contains("no Mesh prims"), "{err}");
    }

    #[test]
    fn nested_prims_do_not_terminate_their_parent_early() {
        let text = "#usda 1.0\n(\n)\n\
            def Xform \"World\"\n{\n\
                def Mesh \"inner\"\n    {\n\
                    point3f[] points = [(0,0,0), (1,0,0), (0,1,0)]\n\
                    int[] faceVertexCounts = [3]\n\
                    int[] faceVertexIndices = [0, 1, 2]\n\
                }\n\
            }\n";
        let doc = read(text).unwrap();
        assert_eq!(doc.meshes.len(), 1);
        assert_eq!(doc.meshes[0].name, "inner");
    }

    #[test]
    fn a_round_trip_preserves_geometry_and_the_declared_unit() {
        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        doc.add_mesh_node(primitives::box_mesh::<f64>(Vec3::splat(10.0)), None)
            .unwrap();

        let bytes = UsdaExporter.write(&doc, &ExportContext::default()).unwrap();
        let text = String::from_utf8_lossy(&bytes);
        assert!(text.contains("metersPerUnit = 0.001"), "{text}");
        assert!(text.contains("upAxis = \"Z\""));
        assert!(
            text.contains("subdivisionScheme = \"none\""),
            "otherwise USD renders a CAD part rounded off"
        );

        let back = read(&text).unwrap();
        assert_eq!(back.frame.unit, LengthUnit::Millimetre);
        assert_eq!(back.meshes[0].num_faces(), 12);
        assert!((back.meshes[0].signed_volume() - 1000.0).abs() < 1e-6);
    }

    #[test]
    fn prim_names_are_made_into_valid_identifiers() {
        assert_eq!(sanitise("bracket v2", 0), "bracket_v2");
        assert_eq!(sanitise("3rd-part", 1), "Mesh_1");
        assert_eq!(sanitise("", 2), "Mesh_2");
    }
}
