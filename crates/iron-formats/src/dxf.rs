//! AutoCAD DXF — the drawing interchange format.
//!
//! DXF is a stream of *group code* / *value* pairs: an integer on one line, its
//! value on the next, with the code deciding what the value means. That makes
//! it trivially parseable and almost impossible to validate, which is why the
//! reader here is built around a small state machine over entity blocks rather
//! than a grammar.
//!
//! ## Scope
//!
//! DXF is primarily a 2-D drafting format that grew 3-D entities. This reader
//! takes the entities that carry geometry this engine can represent — `3DFACE`,
//! `POLYLINE`/`VERTEX` meshes, `LWPOLYLINE`, `LINE` and `POINT` — and reports
//! what it skipped. Dimensions, hatches, text and blocks are drafting
//! annotations with no geometric meaning here, and silently dropping them
//! without saying so would make a converted drawing look complete when it is
//! not.

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{CoordinateFrame, IronError, LengthUnit, Location, Result, Vec3};
use iron_geom::{Document, GeometryRef, Mesh, Node, PointCloud};
use std::collections::BTreeMap;
use std::fmt::Write as _;

/// One group-code / value pair.
#[derive(Debug, Clone)]
struct Pair {
    code: i32,
    value: String,
}

impl Pair {
    fn number(&self) -> f64 {
        self.value.trim().parse::<f64>().unwrap_or(0.0)
    }
}

fn read_pairs(text: &str) -> Result<Vec<Pair>> {
    // A byte-order mark is not part of the first group code, and a lone `\r`
    // is a line break to some writers: `str::lines` knows only `\n` and `\r\n`.
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let text = text.replace("\r\n", "\n").replace('\r', "\n");
    let mut lines = text.lines().enumerate();
    let mut out = Vec::new();

    while let Some((number, code_line)) = lines.next() {
        let code_text = code_line.trim();
        if code_text.is_empty() {
            continue;
        }
        let Ok(code) = code_text.parse::<i32>() else {
            return Err(IronError::parse(
                "dxf",
                Location::Line(number + 1),
                format!("expected a group code, found `{code_text}`"),
            ));
        };
        let Some((_, value)) = lines.next() else {
            return Err(IronError::parse(
                "dxf",
                Location::Line(number + 1),
                format!("group code {code} has no value; the file ends here"),
            ));
        };
        out.push(Pair {
            code,
            value: value.trim().to_string(),
        });
    }
    Ok(out)
}

/// A DXF entity, as its group pairs.
struct EntityPairs {
    kind: String,
    pairs: Vec<Pair>,
}

impl EntityPairs {
    /// The first value for a group code.
    fn get(&self, code: i32) -> Option<&Pair> {
        self.pairs.iter().find(|p| p.code == code)
    }

    fn number(&self, code: i32, fallback: f64) -> f64 {
        self.get(code).map(Pair::number).unwrap_or(fallback)
    }

    /// The point made of codes `base`, `base + 10`, `base + 20`.
    ///
    /// DXF numbers its coordinate codes by axis offset: 10/20/30 is the first
    /// point, 11/21/31 the second, and so on, which is what makes `3DFACE`'s
    /// four corners readable with one helper.
    fn point(&self, base: i32) -> Vec3<f64> {
        Vec3::new(
            self.number(base, 0.0),
            self.number(base + 10, 0.0),
            self.number(base + 20, 0.0),
        )
    }
}

/// Split the ENTITIES section into entities.
fn entities(pairs: &[Pair]) -> Vec<EntityPairs> {
    let mut out = Vec::new();
    let mut current: Option<EntityPairs> = None;
    let mut in_entities = false;

    let mut i = 0usize;
    while i < pairs.len() {
        let pair = &pairs[i];
        if pair.code == 2 && pair.value == "ENTITIES" {
            in_entities = true;
            i += 1;
            continue;
        }
        if pair.code == 0 && pair.value == "ENDSEC" {
            if let Some(entity) = current.take() {
                out.push(entity);
            }
            in_entities = false;
            i += 1;
            continue;
        }

        if in_entities && pair.code == 0 {
            if let Some(entity) = current.take() {
                out.push(entity);
            }
            current = Some(EntityPairs {
                kind: pair.value.to_ascii_uppercase(),
                pairs: Vec::new(),
            });
        } else if let Some(entity) = current.as_mut() {
            entity.pairs.push(pair.clone());
        }
        i += 1;
    }
    if let Some(entity) = current {
        out.push(entity);
    }
    out
}

/// The DXF `$INSUNITS` header code, which names the drawing's unit.
fn insunits_to_length(code: i64) -> LengthUnit {
    match code {
        1 => LengthUnit::Inch,
        2 => LengthUnit::Foot,
        3 => LengthUnit::Mile,
        4 => LengthUnit::Millimetre,
        5 => LengthUnit::Centimetre,
        6 => LengthUnit::Metre,
        7 => LengthUnit::Kilometre,
        9 => LengthUnit::Mil,
        10 => LengthUnit::Yard,
        12 => LengthUnit::Nanometre,
        13 => LengthUnit::Micrometre,
        // 0 is "unitless", which DXF states explicitly and which is worth
        // preserving rather than defaulting to millimetres. 8 is microinches,
        // which has no `LengthUnit`; claiming micrometres would be a 25.4x
        // error, so it stays unitless.
        _ => LengthUnit::Unitless,
    }
}

/// A polyface mesh being collected: `POLYLINE` with flag 64, followed by
/// `VERTEX` records that are either positions or faces naming them.
#[derive(Default)]
struct Polyface {
    vertices: Vec<Vec3<f64>>,
    /// 1-based vertex numbers, already made positive.
    faces: Vec<Vec<i64>>,
}

impl Polyface {
    fn append_to(
        self,
        positions: &mut Vec<Vec3<f64>>,
        indices: &mut Vec<u32>,
        sizes: &mut Vec<u32>,
    ) -> Result<()> {
        let base = positions.len();
        for face in &self.faces {
            if face.len() < 3 {
                continue;
            }
            for number in face {
                let in_range = usize::try_from(*number)
                    .ok()
                    .filter(|n| *n >= 1 && *n <= self.vertices.len());
                let Some(n) = in_range else {
                    return Err(IronError::parse(
                        "dxf",
                        Location::Unknown,
                        format!(
                            "a polyface record names vertex {number}, but the mesh has {}",
                            self.vertices.len()
                        ),
                    ));
                };
                indices.push((base + n - 1) as u32);
            }
            sizes.push(face.len() as u32);
        }
        positions.extend(self.vertices);
        Ok(())
    }
}

/// Reads DXF.
pub struct DxfImporter;

impl Importer for DxfImporter {
    fn format(&self) -> Format {
        Format::Dxf
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let text = String::from_utf8_lossy(bytes);
        let pairs = read_pairs(&text)?;

        // The header's $INSUNITS variable, if present.
        let mut unit = LengthUnit::Unitless;
        for (i, pair) in pairs.iter().enumerate() {
            if pair.code == 9
                && pair.value == "$INSUNITS"
                && let Some(value) = pairs.get(i + 1)
            {
                unit = insunits_to_length(value.number() as i64);
            }
        }

        // `$INSUNITS` is the drawing's own statement; a caller's assumption is
        // only a fallback for a drawing that omits it or declares `unitless`.
        let frame = if unit.is_known() {
            CoordinateFrame::CAD_MM.with_unit(unit)
        } else {
            context
                .assume_frame
                .unwrap_or(CoordinateFrame::CAD_MM.with_unit(unit))
        };
        let mut document = Document::new(frame);

        let mut positions: Vec<Vec3<f64>> = Vec::new();
        let mut indices: Vec<u32> = Vec::new();
        let mut sizes: Vec<u32> = Vec::new();
        let mut loose_points: Vec<Vec3<f64>> = Vec::new();
        let mut skipped: BTreeMap<String, usize> = BTreeMap::new();

        let found = entities(&pairs);
        let mut polyface: Option<Polyface> = None;
        for entity in &found {
            // A polyface ends at the first entity that is not one of its
            // VERTEX records.
            if entity.kind != "VERTEX"
                && let Some(done) = polyface.take()
            {
                done.append_to(&mut positions, &mut indices, &mut sizes)?;
            }
            match entity.kind.as_str() {
                "POLYLINE" if entity.number(70, 0.0) as i64 & 64 != 0 => {
                    polyface = Some(Polyface::default());
                }
                "VERTEX" if polyface.is_some() => {
                    let flags = entity.number(70, 0.0) as i64;
                    let build = polyface.as_mut().expect("checked just above");
                    if flags & 128 != 0 && flags & 64 == 0 {
                        // A face record: 1-based vertex numbers, negative for
                        // an invisible edge, 0 for an unused slot.
                        let face: Vec<i64> = (71..=74)
                            .map(|c| entity.number(c, 0.0) as i64)
                            .filter(|n| *n != 0)
                            .map(i64::abs)
                            .collect();
                        build.faces.push(face);
                    } else {
                        build.vertices.push(entity.point(10));
                    }
                }
                "3DFACE" => {
                    let corners = [
                        entity.point(10),
                        entity.point(11),
                        entity.point(12),
                        entity.point(13),
                    ];
                    // A triangular 3DFACE repeats its third corner as the
                    // fourth. Emitting it as a quad would create a degenerate
                    // face that every downstream operation then has to handle.
                    // A face with no fourth corner at all (codes 13/23/33
                    // absent) is a triangle too, not a quad reaching the origin.
                    let has_fourth = [13, 23, 33].iter().any(|c| entity.get(*c).is_some());
                    let quad = has_fourth && (corners[3] - corners[2]).length() > 1e-12;
                    let used = if quad { 4 } else { 3 };
                    for corner in corners.iter().take(used) {
                        positions.push(*corner);
                        indices.push((positions.len() - 1) as u32);
                    }
                    sizes.push(used as u32);
                }
                "LINE" => {
                    loose_points.push(entity.point(10));
                    loose_points.push(entity.point(11));
                }
                "POINT" | "VERTEX" => {
                    loose_points.push(entity.point(10));
                }
                "LWPOLYLINE" => {
                    // A lightweight polyline stores repeated 10/20 pairs at one
                    // elevation.
                    let elevation = entity.number(38, 0.0);
                    let xs: Vec<f64> = entity
                        .pairs
                        .iter()
                        .filter(|p| p.code == 10)
                        .map(Pair::number)
                        .collect();
                    let ys: Vec<f64> = entity
                        .pairs
                        .iter()
                        .filter(|p| p.code == 20)
                        .map(Pair::number)
                        .collect();
                    for (x, y) in xs.iter().zip(&ys) {
                        loose_points.push(Vec3::new(*x, *y, elevation));
                    }
                }
                "SEQEND" | "POLYLINE" => {}
                other => {
                    *skipped.entry(other.to_string()).or_default() += 1;
                }
            }
        }

        if let Some(done) = polyface.take() {
            done.append_to(&mut positions, &mut indices, &mut sizes)?;
        }

        if !sizes.is_empty() {
            let mut mesh = if sizes.iter().all(|s| *s == 3) {
                Mesh::from_triangles(positions, indices)
            } else {
                Mesh::from_polygons(positions, indices, &sizes)
            };
            mesh.name = context.object_name();
            mesh.validate()?;
            document.add_mesh_node(mesh, None)?;
        }

        if !loose_points.is_empty() {
            let cloud = PointCloud::from_points(loose_points)
                .with_name(format!("{}_curves", context.object_name()));
            let id = document.add_cloud(cloud);
            let mut node = Node::new("curves");
            node.geometry.push(GeometryRef::PointCloud(id));
            document.scene.add(node, None)?;
        }

        if document.is_empty() {
            return Err(IronError::parse(
                "dxf",
                Location::Unknown,
                format!(
                    "the drawing contains no geometry this engine can represent; it has {}",
                    describe(&skipped)
                ),
            ));
        }

        document.record(
            "import_dxf",
            format!(
                "unit declared as {}; {} entity block(s)",
                unit.name(),
                found.len()
            ),
        );
        if !skipped.is_empty() {
            // Said out loud rather than silently dropped: a drawing converted
            // without its annotations looks complete and is not.
            document.record(
                "import_dxf",
                format!(
                    "skipped drafting entities with no geometric meaning here: {}",
                    describe(&skipped)
                ),
            );
        }
        Ok(document)
    }
}

fn describe(counts: &BTreeMap<String, usize>) -> String {
    if counts.is_empty() {
        return "nothing".to_string();
    }
    counts
        .iter()
        .map(|(kind, n)| format!("{n} {kind}"))
        .collect::<Vec<_>>()
        .join(", ")
}

/// Writes DXF as 3DFACE entities.
pub struct DxfExporter;

impl Exporter for DxfExporter {
    fn format(&self) -> Format {
        Format::Dxf
    }

    fn write(&self, document: &Document<f64>, _: &ExportContext) -> Result<Vec<u8>> {
        let mut out = String::new();
        let mut pair = |code: i32, value: &str| {
            let _ = writeln!(out, "{code}\n{value}");
        };

        pair(0, "SECTION");
        pair(2, "HEADER");
        pair(9, "$INSUNITS");
        pair(
            70,
            match document.frame.unit {
                LengthUnit::Inch => "1",
                LengthUnit::Foot => "2",
                LengthUnit::Millimetre => "4",
                LengthUnit::Centimetre => "5",
                LengthUnit::Metre => "6",
                LengthUnit::Kilometre => "7",
                LengthUnit::Mile => "3",
                LengthUnit::Mil => "9",
                LengthUnit::Yard => "10",
                LengthUnit::Nanometre => "12",
                LengthUnit::Micrometre => "13",
                _ => "0",
            },
        );
        pair(0, "ENDSEC");

        pair(0, "SECTION");
        pair(2, "ENTITIES");

        for (geometry, matrix) in document.scene.flatten() {
            let GeometryRef::Mesh(id) = geometry else {
                continue;
            };
            let Some(source) = document.mesh(id) else {
                continue;
            };
            let mut mesh = source.clone();
            mesh.transform(&matrix);

            for f in 0..mesh.num_faces() {
                let corners = mesh.face(f);
                // 3DFACE holds three or four corners; anything larger is fanned.
                let fan = if corners.len() <= 4 {
                    vec![corners.to_vec()]
                } else {
                    (1..corners.len() - 1)
                        .map(|k| vec![corners[0], corners[k], corners[k + 1]])
                        .collect()
                };

                for group in fan {
                    pair(0, "3DFACE");
                    pair(8, "0");
                    for corner in 0..4 {
                        // A triangle repeats its last corner, as the format
                        // requires.
                        let index = group[corner.min(group.len() - 1)];
                        let p = mesh.position(index);
                        pair(10 + corner as i32, &p.x().to_string());
                        pair(20 + corner as i32, &p.y().to_string());
                        pair(30 + corner as i32, &p.z().to_string());
                    }
                }
            }
        }

        for (geometry, matrix) in document.scene.flatten() {
            let GeometryRef::PointCloud(id) = geometry else {
                continue;
            };
            let Some(cloud) = document.cloud(id) else {
                continue;
            };
            for p in &cloud.positions {
                let world = matrix.transform_point(*p);
                pair(0, "POINT");
                pair(8, "0");
                pair(10, &world.x().to_string());
                pair(20, &world.y().to_string());
                pair(30, &world.z().to_string());
            }
        }

        pair(0, "ENDSEC");
        pair(0, "EOF");
        Ok(out.into_bytes())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_geom::primitives;

    fn read(text: &str) -> Result<Document<f64>> {
        DxfImporter.read(text.as_bytes(), &ImportContext::default())
    }

    fn face(corners: &[(f64, f64, f64)]) -> String {
        let mut out = String::from("0\n3DFACE\n8\n0\n");
        for (i, (x, y, z)) in corners.iter().enumerate() {
            let _ = writeln!(out, "{}\n{x}\n{}\n{y}\n{}\n{z}", 10 + i, 20 + i, 30 + i);
        }
        out
    }

    #[test]
    fn a_triangular_3dface_is_read_as_a_triangle_not_a_degenerate_quad() {
        // The format repeats the third corner as the fourth; treating that
        // literally creates a zero-area corner on every triangle in the file.
        let text = format!(
            "0\nSECTION\n2\nENTITIES\n{}0\nENDSEC\n0\nEOF\n",
            face(&[
                (0.0, 0.0, 0.0),
                (1.0, 0.0, 0.0),
                (0.0, 1.0, 0.0),
                (0.0, 1.0, 0.0),
            ])
        );
        let doc = read(&text).unwrap();
        assert_eq!(doc.meshes[0].num_faces(), 1);
        assert_eq!(doc.meshes[0].face(0).len(), 3);
        assert!((doc.meshes[0].surface_area() - 0.5).abs() < 1e-12);
    }

    #[test]
    fn a_genuine_quad_stays_a_quad() {
        let text = format!(
            "0\nSECTION\n2\nENTITIES\n{}0\nENDSEC\n0\nEOF\n",
            face(&[
                (0.0, 0.0, 0.0),
                (1.0, 0.0, 0.0),
                (1.0, 1.0, 0.0),
                (0.0, 1.0, 0.0),
            ])
        );
        let doc = read(&text).unwrap();
        assert_eq!(doc.meshes[0].face(0).len(), 4);
        assert!((doc.meshes[0].surface_area() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn the_drawing_unit_is_recovered_from_insunits() {
        let text = "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n1\n0\nENDSEC\n\
                    0\nSECTION\n2\nENTITIES\n0\nPOINT\n10\n1\n20\n2\n30\n3\n0\nENDSEC\n0\nEOF\n";
        assert_eq!(read(text).unwrap().frame.unit, LengthUnit::Inch);

        let metric = text.replace("70\n1\n", "70\n4\n");
        assert_eq!(read(&metric).unwrap().frame.unit, LengthUnit::Millimetre);

        let none = text.replace("70\n1\n", "70\n0\n");
        assert_eq!(read(&none).unwrap().frame.unit, LengthUnit::Unitless);
    }

    #[test]
    fn lines_and_points_become_a_cloud() {
        let text = "0\nSECTION\n2\nENTITIES\n\
                    0\nLINE\n10\n0\n20\n0\n30\n0\n11\n1\n21\n1\n31\n1\n\
                    0\nPOINT\n10\n5\n20\n5\n30\n5\n\
                    0\nENDSEC\n0\nEOF\n";
        let doc = read(text).unwrap();
        assert_eq!(doc.clouds[0].len(), 3);
    }

    #[test]
    fn skipped_drafting_entities_are_reported() {
        let text = "0\nSECTION\n2\nENTITIES\n\
                    0\nPOINT\n10\n0\n20\n0\n30\n0\n\
                    0\nTEXT\n1\nlabel\n\
                    0\nDIMENSION\n1\nd\n\
                    0\nENDSEC\n0\nEOF\n";
        let doc = read(text).unwrap();
        let note = doc
            .provenance
            .iter()
            .find(|e| e.detail.contains("skipped"))
            .expect("the omission must be recorded");
        assert!(note.detail.contains("TEXT"), "{}", note.detail);
        assert!(note.detail.contains("DIMENSION"), "{}", note.detail);
    }

    #[test]
    fn a_drawing_with_nothing_representable_says_what_it_had() {
        let text = "0\nSECTION\n2\nENTITIES\n0\nTEXT\n1\nlabel\n0\nENDSEC\n0\nEOF\n";
        let err = read(text).unwrap_err();
        assert!(err.to_string().contains("1 TEXT"), "{err}");
    }

    #[test]
    fn a_dangling_group_code_is_reported() {
        let err = read("0\nSECTION\n2\n").unwrap_err();
        assert!(err.to_string().contains("no value"), "{err}");
    }

    #[test]
    fn a_round_trip_preserves_the_faces_and_the_unit() {
        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        doc.add_mesh_node(primitives::box_mesh::<f64>(Vec3::splat(4.0)), None)
            .unwrap();

        let bytes = DxfExporter.write(&doc, &ExportContext::default()).unwrap();
        let back = read(&String::from_utf8_lossy(&bytes)).unwrap();

        assert_eq!(back.frame.unit, LengthUnit::Millimetre);
        assert_eq!(back.meshes[0].num_faces(), 12);
        assert!((back.meshes[0].surface_area() - 96.0).abs() < 1e-9);
    }

    fn insunits_doc(code: i32) -> String {
        format!(
            "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n{code}\n0\nENDSEC\n\
             0\nSECTION\n2\nENTITIES\n0\nPOINT\n10\n1\n20\n2\n30\n3\n0\nENDSEC\n0\nEOF\n"
        )
    }

    /// `$INSUNITS` 8 is microinches and 13 is microns; 8 was read as
    /// micrometres, a 25.4x error, and microns were not recognised at all.
    #[test]
    fn insunits_8_is_microinches_and_13_is_microns() {
        assert_ne!(
            read(&insunits_doc(8)).unwrap().frame.unit,
            LengthUnit::Micrometre
        );
        assert_eq!(
            read(&insunits_doc(13)).unwrap().frame.unit,
            LengthUnit::Micrometre
        );
        assert_eq!(read(&insunits_doc(3)).unwrap().frame.unit, LengthUnit::Mile);
        assert_eq!(
            read(&insunits_doc(12)).unwrap().frame.unit,
            LengthUnit::Nanometre
        );
    }

    /// The exporter wrote micrometres as 8, which every other reader takes as
    /// microinches.
    #[test]
    fn micrometres_are_exported_as_insunits_13() {
        let mut doc = Document::new(CoordinateFrame::CAD_MM.with_unit(LengthUnit::Micrometre));
        doc.add_mesh_node(primitives::box_mesh::<f64>(Vec3::splat(4.0)), None)
            .unwrap();
        let bytes = DxfExporter.write(&doc, &ExportContext::default()).unwrap();
        let text = String::from_utf8_lossy(&bytes);
        assert!(text.contains("$INSUNITS\n70\n13\n"), "{text}");
        assert_eq!(read(&text).unwrap().frame.unit, LengthUnit::Micrometre);
    }

    /// A 3DFACE without codes 13/23/33 got a fourth corner at the origin and
    /// came out as a quad.
    #[test]
    fn a_3dface_with_no_fourth_corner_is_a_triangle() {
        let text = format!(
            "0\nSECTION\n2\nENTITIES\n{}0\nENDSEC\n0\nEOF\n",
            face(&[(5.0, 5.0, 0.0), (6.0, 5.0, 0.0), (5.0, 6.0, 0.0)])
        );
        let doc = read(&text).unwrap();
        assert_eq!(doc.meshes[0].face(0).len(), 3);
        assert!((doc.meshes[0].surface_area() - 0.5).abs() < 1e-12);
    }

    /// A polyface POLYLINE (flag 64) imported as loose points, and its face
    /// records (VERTEX flag 128, codes 71-74) as spurious points at the origin.
    #[test]
    fn a_polyface_polyline_becomes_a_mesh() {
        let vertex =
            |x: f64, y: f64| format!("0\nVERTEX\n8\n0\n10\n{x}\n20\n{y}\n30\n0\n70\n192\n");
        let record = |a: i32, b: i32, c: i32, d: i32| {
            format!(
                "0\nVERTEX\n8\n0\n10\n0\n20\n0\n30\n0\n70\n128\n71\n{a}\n72\n{b}\n73\n{c}\n74\n{d}\n"
            )
        };
        let text = format!(
            "0\nSECTION\n2\nENTITIES\n0\nPOLYLINE\n8\n0\n66\n1\n70\n64\n71\n4\n72\n2\n{}{}{}{}{}{}0\nSEQEND\n0\nENDSEC\n0\nEOF\n",
            vertex(0.0, 0.0),
            vertex(1.0, 0.0),
            vertex(1.0, 1.0),
            vertex(0.0, 1.0),
            record(1, 2, 3, 0),
            // Negative marks an invisible edge; the face is still there.
            record(1, -3, 4, 0),
        );
        let doc = read(&text).unwrap();
        assert!(doc.clouds.is_empty(), "face records leaked out as points");
        assert_eq!(doc.meshes[0].num_faces(), 2);
        assert!((doc.meshes[0].surface_area() - 1.0).abs() < 1e-12);
    }

    /// A UTF-8 byte-order mark made the first group code unparseable.
    #[test]
    fn a_byte_order_mark_is_ignored() {
        let text = format!("\u{feff}{}", insunits_doc(4));
        assert_eq!(read(&text).unwrap().frame.unit, LengthUnit::Millimetre);
    }

    /// `str::lines` does not split on a lone carriage return, so a classic
    /// Mac-style file was one giant line.
    #[test]
    fn a_lone_carriage_return_is_a_line_break() {
        let text = insunits_doc(4).replace('\n', "\r");
        assert_eq!(read(&text).unwrap().frame.unit, LengthUnit::Millimetre);
        let mixed = insunits_doc(4).replace('\n', "\r\n");
        assert_eq!(read(&mixed).unwrap().frame.unit, LengthUnit::Millimetre);
    }
}
