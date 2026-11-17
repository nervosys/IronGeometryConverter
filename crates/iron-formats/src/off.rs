//! OFF — the Object File Format.
//!
//! The simplest polygon format that still expresses n-gons: a magic word, three
//! counts, a list of vertices and a list of faces. It carries no units, no
//! normals and no hierarchy, and it is worth supporting precisely because of
//! that — it is the format computational-geometry research code reads and
//! writes, so it is the shortest path between this engine and a mesh-processing
//! paper's reference implementation.
//!
//! The declared edge count is ignored on read. It is redundant with the faces,
//! a large fraction of files in circulation get it wrong, and a reader that
//! validates against it rejects files that are otherwise perfectly good.

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{CoordinateFrame, IronError, Location, Result, Vec3};
use iron_geom::{Document, GeometryRef, Mesh};
use std::fmt::Write as _;

/// Reads OFF.
pub struct OffImporter;

impl Importer for OffImporter {
    fn format(&self) -> Format {
        Format::Off
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let text = String::from_utf8_lossy(bytes);
        // A leading byte-order mark would otherwise become part of the magic.
        let text = text.strip_prefix('\u{FEFF}').unwrap_or(&text);

        // Strip comments and blank lines, keeping the original line numbers for
        // error messages. The line structure is kept: OFF is line-oriented, and
        // the width of a vertex line or the tail of a face line is only
        // knowable from the line itself.
        let mut lines: Vec<(usize, Vec<&str>)> = Vec::new();
        for (number, line) in text.lines().enumerate() {
            let content = line.split('#').next().unwrap_or("");
            let words: Vec<&str> = content.split_whitespace().collect();
            if !words.is_empty() {
                lines.push((number + 1, words));
            }
        }

        let magic = lines
            .first()
            .and_then(|(_, w)| w.first().copied())
            .unwrap_or("");
        if !matches!(magic, "OFF" | "COFF" | "NOFF" | "CNOFF" | "STOFF") {
            return Err(IronError::parse(
                "off",
                Location::Line(1),
                format!("expected the file to begin with OFF, found `{magic}`"),
            ));
        }

        // The three counts follow the magic word, usually on the next line but
        // occasionally on the same one. Whatever line holds the third count ends
        // the header.
        // Plain non-negative integers. Parsed as `f64` and cast, as they once
        // were, `-1` and `nan` both became 0 and `3.7` became 3 — a file
        // misdeclaring its own size read as an empty or truncated model.
        let mut counts: Vec<usize> = Vec::new();
        let mut row = 0usize;
        while counts.len() < 3 {
            let Some((line, words)) = lines.get(row) else {
                return Err(IronError::parse(
                    "off",
                    Location::Unknown,
                    "the file ends where the vertex, face and edge counts were expected",
                ));
            };
            let skip = usize::from(row == 0);
            for word in &words[skip..] {
                if counts.len() == 3 {
                    break;
                }
                counts.push(word.parse::<usize>().map_err(|_| {
                    IronError::parse(
                        "off",
                        Location::Line(*line),
                        format!("expected a non-negative whole count, found `{word}`"),
                    )
                })?);
            }
            row += 1;
        }
        let vertex_count = counts[0];
        let face_count = counts[1];
        // The edge count (`counts[2]`) is declared and ignored; see the module
        // docs.

        // Vertices may carry extra columns (colour, normals). Each vertex is one
        // line, so the extras are simply the words after the first three; their
        // number is never needed. Bounded by the lines left, not by what the
        // header claims, so a lying count cannot reserve more than the file
        // could hold.
        let mut positions = Vec::with_capacity(crate::format::reserve_for(
            vertex_count,
            lines.len().saturating_sub(row),
        ));
        for _ in 0..vertex_count {
            let Some((line, words)) = lines.get(row) else {
                return Err(IronError::parse(
                    "off",
                    Location::Unknown,
                    "the file ends where a vertex was expected",
                ));
            };
            row += 1;
            if words.len() < 3 {
                return Err(IronError::parse(
                    "off",
                    Location::Line(*line),
                    format!("a vertex needs 3 coordinates, found {}", words.len()),
                ));
            }
            let mut p = [0.0f64; 3];
            for (axis, word) in words.iter().take(3).enumerate() {
                p[axis] = word.parse::<f64>().map_err(|_| {
                    IronError::parse(
                        "off",
                        Location::Line(*line),
                        format!("expected a vertex coordinate, found `{word}`"),
                    )
                })?;
            }
            positions.push(Vec3::new(p[0], p[1], p[2]));
        }

        // One face per line: the corner count, that many indices, and then
        // possibly a colour, which is ignored along with anything else trailing.
        let mut indices = Vec::new();
        let mut sizes = Vec::new();
        for face in 0..face_count {
            let Some((line, words)) = lines.get(row) else {
                return Err(IronError::parse(
                    "off",
                    Location::Unknown,
                    "the file ends where a face was expected",
                ));
            };
            row += 1;
            let line = *line;
            let corners = words[0].parse::<usize>().map_err(|_| {
                IronError::parse(
                    "off",
                    Location::Line(line),
                    format!("expected a face's corner count, found `{}`", words[0]),
                )
            })?;
            if corners < 3 {
                return Err(IronError::parse(
                    "off",
                    Location::Line(line),
                    format!("face {face} declares {corners} corners; a face needs at least 3"),
                ));
            }
            if words.len() - 1 < corners {
                return Err(IronError::parse(
                    "off",
                    Location::Line(line),
                    format!(
                        "face {face} declares {corners} corners but its line has {}",
                        words.len() - 1
                    ),
                ));
            }
            sizes.push(corners as u32);
            for word in &words[1..=corners] {
                let index = word.parse::<usize>().map_err(|_| {
                    IronError::parse(
                        "off",
                        Location::Line(line),
                        format!("expected a face index, found `{word}`"),
                    )
                })?;
                if index >= vertex_count {
                    return Err(IronError::parse(
                        "off",
                        Location::Line(line),
                        format!(
                            "face {face} refers to vertex {index}, but there are only {vertex_count}"
                        ),
                    ));
                }
                indices.push(index as u32);
            }
        }

        let mut mesh = if sizes.iter().all(|s| *s == 3) {
            Mesh::from_triangles(positions, indices)
        } else {
            Mesh::from_polygons(positions, indices, &sizes)
        };
        mesh.name = context.object_name();
        mesh.validate()?;

        let mut document = Document::new(
            context
                .assume_frame
                .unwrap_or(CoordinateFrame::UNITLESS_Z_UP),
        );
        document.add_mesh_node(mesh, None)?;
        document.record(
            "import_off",
            format!("{vertex_count} vertices, {face_count} faces"),
        );
        Ok(document)
    }
}

/// Writes OFF.
pub struct OffExporter;

impl Exporter for OffExporter {
    fn format(&self) -> Format {
        Format::Off
    }

    fn write(&self, document: &Document<f64>, _: &ExportContext) -> Result<Vec<u8>> {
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

        let mut out = String::from("OFF\n");
        let _ = writeln!(
            out,
            "# written by IronGeometryConverter; units are {}",
            document.frame.unit.name()
        );
        // The edge count is written as 0, which is what every modern writer does
        // and what every reader worth using ignores.
        let _ = writeln!(
            out,
            "{} {} 0",
            combined.num_vertices(),
            combined.num_faces()
        );
        for p in &combined.positions {
            let _ = writeln!(out, "{} {} {}", p.x(), p.y(), p.z());
        }
        for f in 0..combined.num_faces() {
            let face = combined.face(f);
            let _ = write!(out, "{}", face.len());
            for i in face {
                let _ = write!(out, " {i}");
            }
            let _ = writeln!(out);
        }
        Ok(out.into_bytes())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_geom::primitives;

    fn read(text: &str) -> Result<Document<f64>> {
        OffImporter.read(text.as_bytes(), &ImportContext::default())
    }

    /// A header may claim any number it likes, and reserving that number killed
    /// the process. `Vec::with_capacity` does not return an error when it
    /// cannot allocate -- it calls `abort`, which `catch_unwind` cannot
    /// intercept, so the guard in `iron-ffi` that stops a panic reaching C did
    /// not help either. A host opening an untrusted model simply vanished.
    ///
    /// Measured before the fix, from a nineteen-byte file:
    /// `memory allocation of 96000000000 bytes failed`.
    #[test]
    fn a_declared_count_no_file_could_hold_is_refused_not_reserved() {
        let error = read(
            "OFF
4000000000 0 0
",
        )
        .expect_err("a 19-byte file claiming four billion vertices was accepted");
        assert!(!format!("{error}").is_empty());
    }

    /// The counts above are refused before anything is reserved. Counts too
    /// large to multiply used to reach `infer_vertex_extras` and overflow it
    /// (found by the fuzz target); the inference is gone, but a claim past the
    /// range of `usize` arithmetic must still be an error rather than a panic.
    #[test]
    fn a_count_that_is_not_a_whole_number_is_refused_not_rounded() {
        // Each of these was once cast from `f64`: `-1` and `nan` to 0 (an
        // empty model), `3.7` to 3 (a truncated one), with no error.
        for header in ["-1 1 0", "nan 1 0", "3.7 1 0", "3 -2 0"] {
            let text = format!("OFF\n{header}\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n");
            let err = read(&text).expect_err(header);
            assert!(err.to_string().contains("whole count"), "{header}: {err}");
        }
    }

    #[test]
    fn header_counts_too_large_to_multiply_do_not_overflow() {
        for header in [
            "9223372036854775807 9223372036854775807 0",
            "1 18446744073709551615 0",
            "18446744073709551615 1 0",
        ] {
            let text = format!("OFF\n{header}\n0 0 0\n");
            assert!(read(&text).is_err(), "{header}");
        }
    }

    /// A valid quad OFF -- four vertices, four quads -- was rejected with
    /// "face 0 refers to vertex 4". The width of a vertex line was inferred
    /// from the total token count, which four 4-corner faces happen to make
    /// divide as a one-column extra, so every vertex was read four tokens
    /// wide. The vertex block is now read a line at a time.
    #[test]
    fn a_quad_mesh_is_not_mistaken_for_one_with_vertex_extras() {
        let doc = read(
            "OFF\n4 4 0\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n\
             4 0 1 2 3\n4 0 1 2 3\n4 0 1 2 3\n4 0 1 2 3\n",
        )
        .unwrap();
        assert_eq!(doc.meshes[0].num_vertices(), 4);
        assert_eq!(doc.meshes[0].num_faces(), 4);
        assert_eq!(doc.meshes[0].positions[2], Vec3::new(1.0, 1.0, 0.0));
    }

    /// A face line may end in a colour (`3 0 1 2 255 0 0`). Its first colour
    /// component was read as the next face's corner count.
    #[test]
    fn a_per_face_colour_is_not_read_as_the_next_face() {
        let doc = read(
            "OFF\n4 2 0\n0 0 0\n1 0 0\n0 1 0\n1 1 0\n\
             3 0 1 2 255 0 0\n3 1 3 2 0 255 0 128\n",
        )
        .unwrap();
        assert_eq!(doc.meshes[0].num_faces(), 2);
        assert_eq!(doc.meshes[0].indices, vec![0, 1, 2, 1, 3, 2]);
    }

    /// A UTF-8 byte-order mark turned the magic into `\u{FEFF}OFF`, and the file
    /// was refused as not being OFF at all.
    #[test]
    fn a_leading_byte_order_mark_does_not_hide_the_magic_word() {
        let doc = read("\u{FEFF}OFF\n3 1 0\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n").unwrap();
        assert_eq!(doc.meshes[0].num_faces(), 1);
    }

    #[test]
    fn a_tetrahedron_reads() {
        let doc = read(
            "OFF\n4 4 6\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n\
             3 0 2 1\n3 0 1 3\n3 0 3 2\n3 1 2 3\n",
        )
        .unwrap();
        let mesh = &doc.meshes[0];
        assert_eq!(mesh.num_vertices(), 4);
        assert_eq!(mesh.num_faces(), 4);
        assert!(iron_geom::Adjacency::build(mesh).is_watertight());
    }

    #[test]
    fn a_wrong_edge_count_is_ignored_rather_than_rejected() {
        // Most files in circulation get it wrong.
        let doc = read("OFF\n3 1 999\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n").unwrap();
        assert_eq!(doc.meshes[0].num_faces(), 1);
    }

    #[test]
    fn comments_and_quads_are_handled() {
        let doc = read("OFF\n# a comment\n4 1 0\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n4 0 1 2 3\n").unwrap();
        assert!(!doc.meshes[0].is_triangulated());
        assert!((doc.meshes[0].surface_area() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn an_out_of_range_index_names_the_face() {
        let err = read("OFF\n3 1 0\n0 0 0\n1 0 0\n0 1 0\n3 0 1 7\n").unwrap_err();
        assert!(err.to_string().contains("face 0"), "{err}");
        assert!(err.to_string().contains("only 3"), "{err}");
    }

    #[test]
    fn a_missing_magic_word_is_rejected() {
        let err = read("PLY\n3 1 0\n").unwrap_err();
        assert!(err.to_string().contains("begin with OFF"), "{err}");
    }

    #[test]
    fn a_round_trip_preserves_the_mesh() {
        let mut doc = Document::new(CoordinateFrame::GLTF);
        doc.add_mesh_node(primitives::box_quads::<f64>(Vec3::splat(3.0)), None)
            .unwrap();

        let bytes = OffExporter.write(&doc, &ExportContext::default()).unwrap();
        let back = read(&String::from_utf8_lossy(&bytes)).unwrap();

        assert_eq!(back.meshes[0].num_faces(), 6);
        assert!((back.meshes[0].signed_volume() - 27.0).abs() < 1e-9);
    }

    #[test]
    fn a_coloured_off_file_reads_its_positions_correctly() {
        // COFF puts four colour components after each vertex's coordinates.
        let doc = read(
            "COFF\n3 1 0\n\
             0 0 0 255 0 0 255\n1 0 0 0 255 0 255\n0 1 0 0 0 255 255\n\
             3 0 1 2\n",
        )
        .unwrap();
        assert_eq!(doc.meshes[0].num_vertices(), 3);
        assert_eq!(doc.meshes[0].positions[1], Vec3::new(1.0, 0.0, 0.0));
    }
}
