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

        // Strip comments and blank lines, keeping the original line numbers for
        // error messages.
        let mut tokens: Vec<(usize, &str)> = Vec::new();
        for (number, line) in text.lines().enumerate() {
            let content = line.split('#').next().unwrap_or("");
            for word in content.split_whitespace() {
                tokens.push((number + 1, word));
            }
        }

        let mut at = 0usize;
        let magic = tokens.first().map(|(_, w)| *w).unwrap_or("");
        if !matches!(magic, "OFF" | "COFF" | "NOFF" | "CNOFF" | "STOFF") {
            return Err(IronError::parse(
                "off",
                Location::Line(1),
                format!("expected the file to begin with OFF, found `{magic}`"),
            ));
        }
        // COFF adds per-vertex colour, NOFF adds normals. Both put the extra
        // values after the coordinates on each vertex line, which the trailing
        // values are simply skipped past below.
        at += 1;

        let number = |at: &mut usize, what: &str| -> Result<f64> {
            let (line, word) = *tokens.get(*at).ok_or_else(|| {
                IronError::parse(
                    "off",
                    Location::Unknown,
                    format!("the file ends where {what} was expected"),
                )
            })?;
            *at += 1;
            word.parse::<f64>().map_err(|_| {
                IronError::parse(
                    "off",
                    Location::Line(line),
                    format!("expected {what}, found `{word}`"),
                )
            })
        };

        let vertex_count = number(&mut at, "the vertex count")? as usize;
        let face_count = number(&mut at, "the face count")? as usize;
        // The edge count is declared and ignored; see the module docs.
        let _ = number(&mut at, "the edge count")?;

        // Vertices may carry extra columns (colour, normals). The count of
        // values per vertex is inferred from how many remain before the faces.
        // Bounded by what is left to read, not by what the header claims: each
        // vertex needs at least three numbers, so the file cannot hold more
        // than a third of the remaining tokens however many it says.
        let mut positions = Vec::with_capacity(crate::format::reserve_for(
            vertex_count,
            tokens.len().saturating_sub(at) / 3,
        ));
        let extra = infer_vertex_extras(&tokens, at, vertex_count, face_count);
        for _ in 0..vertex_count {
            let x = number(&mut at, "a vertex coordinate")?;
            let y = number(&mut at, "a vertex coordinate")?;
            let z = number(&mut at, "a vertex coordinate")?;
            positions.push(Vec3::new(x, y, z));
            at += extra;
        }

        let mut indices = Vec::new();
        let mut sizes = Vec::new();
        for face in 0..face_count {
            let corners = number(&mut at, "a face's corner count")? as usize;
            if corners < 3 {
                return Err(IronError::parse(
                    "off",
                    Location::Unknown,
                    format!("face {face} declares {corners} corners; a face needs at least 3"),
                ));
            }
            sizes.push(corners as u32);
            for _ in 0..corners {
                let index = number(&mut at, "a face index")? as usize;
                if index >= vertex_count {
                    return Err(IronError::parse(
                        "off",
                        Location::Unknown,
                        format!(
                            "face {face} refers to vertex {index}, but there are only {vertex_count}"
                        ),
                    ));
                }
                indices.push(index as u32);
            }
            // A face line may be followed by colour components, which are
            // skipped by advancing to the next integer that could be a corner
            // count. Detecting that reliably is not possible in general, so
            // trailing face colour is simply not read.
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
        document.record("import_off", format!("{vertex_count} vertices, {face_count} faces"));
        Ok(document)
    }
}

/// How many extra numbers each vertex line carries beyond its three coordinates.
///
/// Inferred by counting: the face block's own size is known from the corner
/// counts only after it is read, so instead the total remaining tokens are
/// divided out. Returns 0 when the arithmetic does not work out cleanly, which
/// is the safe answer — a plain OFF file.
fn infer_vertex_extras(
    tokens: &[(usize, &str)],
    at: usize,
    vertex_count: usize,
    face_count: usize,
) -> usize {
    if vertex_count == 0 {
        return 0;
    }
    let remaining = tokens.len().saturating_sub(at);
    // Each face contributes at least 4 tokens (a count and three corners).
    //
    // Saturating, not plain arithmetic: both counts come from the header and
    // are as attacker-controlled as any other field, so `face_count * 4`
    // overflows on a large enough claim. With overflow checks on that is a
    // panic, and without them it is worse — the product wraps to something
    // small, the `remaining <` guard below passes when it should not, and the
    // subtraction after it wraps in turn. Saturating at `usize::MAX` keeps the
    // guard doing what it reads as doing: a claim too large to be satisfied
    // fails it rather than sailing through it.
    let minimum_faces = face_count.saturating_mul(4);
    let vertex_tokens = vertex_count.saturating_mul(3);
    let needed = minimum_faces.saturating_add(vertex_tokens);
    if remaining < needed {
        return 0;
    }
    // Only trust the inference when it divides exactly and is a plausible width:
    // 3 for normals, 3 or 4 for colour.
    let spare = remaining - needed;
    let per_vertex = spare / vertex_count;
    if per_vertex.saturating_mul(vertex_count) == spare && (1..=4).contains(&per_vertex) {
        per_vertex
    } else {
        0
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
            if let GeometryRef::Mesh(id) = geometry {
                if let Some(mesh) = document.mesh(id) {
                    let mut placed = mesh.clone();
                    placed.transform(&matrix);
                    combined.append(&placed);
                }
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
        let _ = writeln!(out, "{} {} 0", combined.num_vertices(), combined.num_faces());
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
        let error = read("OFF
4000000000 0 0
")
            .expect_err("a 19-byte file claiming four billion vertices was accepted");
        assert!(!format!("{error}").is_empty());
    }

    /// The counts above are refused before anything is reserved, but they still
    /// reach `infer_vertex_extras`, which multiplied them. Found by the fuzz
    /// target in `fuzz/` after the reservation bomb was fixed:
    ///
    /// ```text
    /// panicked at off.rs:164: attempt to multiply with overflow
    /// ```
    ///
    /// The panic is the *lucky* outcome, and only happens where overflow checks
    /// are on. Without them the product wraps to something small, the guard
    /// that is supposed to reject an impossible claim passes instead, and the
    /// subtraction after it wraps too. A bounds check that computes its bound
    /// by wrapping is not a bounds check.
    #[test]
    fn header_counts_too_large_to_multiply_do_not_overflow_the_inference() {
        // Large enough that `face_count * 4` leaves `usize`.
        let huge = usize::MAX / 2;
        let tokens: Vec<(usize, &str)> = vec![(1, "0.0"); 64];

        assert_eq!(super::infer_vertex_extras(&tokens, 0, huge, huge), 0);
        assert_eq!(super::infer_vertex_extras(&tokens, 0, 1, usize::MAX), 0);
        assert_eq!(super::infer_vertex_extras(&tokens, 0, usize::MAX, 1), 0);
    }

    /// The inference still has to work, or the guard above would be satisfied by
    /// returning 0 for everything.
    #[test]
    fn a_plausible_extra_width_is_still_inferred() {
        // 2 vertices, 0 faces, 3 position tokens + 3 extra tokens each.
        let tokens: Vec<(usize, &str)> = vec![(1, "0.0"); 12];
        assert_eq!(super::infer_vertex_extras(&tokens, 0, 2, 0), 3);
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
        let doc = read(
            "OFF\n# a comment\n4 1 0\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n4 0 1 2 3\n",
        )
        .unwrap();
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
