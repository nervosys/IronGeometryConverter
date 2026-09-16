//! Point-cloud text formats: XYZ and PCD.
//!
//! These are the formats a scanner, a photogrammetry run or a simulated depth
//! sensor actually emits, and both are column-oriented text whose meaning is
//! carried by convention rather than by structure.
//!
//! XYZ has no header at all. The column layout — three coordinates, then
//! possibly normals, possibly colour, possibly intensity — has to be inferred
//! from how many numbers each line has, and a reader that assumes one layout
//! silently mislabels every other. The inference here is explicit and reported,
//! so a caller can see what was assumed.
//!
//! PCD does have a header, and a good one: it names its fields and their sizes.
//! Only the ASCII form is read; the binary and compressed forms exist but are
//! rarer in interchange, and declining them loudly is better than guessing.

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{CoordinateFrame, IronError, Location, Result, Vec3, Vec4};
use iron_geom::attribute::{AttributeData, Domain, names};
use iron_geom::{Document, GeometryRef, Node, PointCloud};
use std::fmt::Write as _;

/// What the columns of an XYZ file were taken to mean.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum XyzLayout {
    /// `x y z`
    PositionOnly,
    /// `x y z intensity`
    WithIntensity,
    /// `x y z r g b`
    WithColor,
    /// `x y z nx ny nz`
    WithNormal,
    /// `x y z r g b nx ny nz`
    WithColorAndNormal,
}

impl XyzLayout {
    /// Infer a layout from the number of columns.
    ///
    /// Six columns are genuinely ambiguous: `x y z r g b` and `x y z nx ny nz`
    /// are both common. They are told apart by whether the trailing three
    /// values look like a unit vector, which is what a normal is and what a
    /// colour essentially never is.
    pub fn infer(columns: usize, sample_tail: &[f64]) -> Option<Self> {
        Some(match columns {
            3 => Self::PositionOnly,
            4 => Self::WithIntensity,
            6 => {
                let looks_normalised = sample_tail.len() == 3 && {
                    let length =
                        (sample_tail[0].powi(2) + sample_tail[1].powi(2) + sample_tail[2].powi(2))
                            .sqrt();
                    (length - 1.0).abs() < 1e-3
                };
                if looks_normalised {
                    Self::WithNormal
                } else {
                    Self::WithColor
                }
            }
            9 => Self::WithColorAndNormal,
            _ => return None,
        })
    }

    pub fn describe(self) -> &'static str {
        match self {
            Self::PositionOnly => "x y z",
            Self::WithIntensity => "x y z intensity",
            Self::WithColor => "x y z r g b",
            Self::WithNormal => "x y z nx ny nz",
            Self::WithColorAndNormal => "x y z r g b nx ny nz",
        }
    }
}

/// Reads XYZ.
pub struct XyzImporter;

impl Importer for XyzImporter {
    fn format(&self) -> Format {
        Format::Xyz
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let text = String::from_utf8_lossy(bytes);
        let mut rows: Vec<(usize, Vec<f64>)> = Vec::new();

        for (number, line) in text.lines().enumerate() {
            let content = line.split(['#', '/']).next().unwrap_or("").trim();
            if content.is_empty() {
                continue;
            }
            let values: std::result::Result<Vec<f64>, _> = content
                .split(|c: char| c.is_whitespace() || c == ',')
                .filter(|w| !w.is_empty())
                .map(str::parse::<f64>)
                .collect();
            match values {
                Ok(v) if v.len() >= 3 => rows.push((number + 1, v)),
                Ok(v) => {
                    return Err(IronError::parse(
                        "xyz",
                        Location::Line(number + 1),
                        format!("a point needs at least 3 coordinates, found {}", v.len()),
                    ));
                }
                Err(_) => {
                    // Header-like first lines are common; skip one, then insist.
                    if rows.is_empty() {
                        continue;
                    }
                    return Err(IronError::parse(
                        "xyz",
                        Location::Line(number + 1),
                        "expected numbers, found text",
                    ));
                }
            }
        }

        if rows.is_empty() {
            return Err(IronError::parse(
                "xyz",
                Location::Unknown,
                "the file contains no point rows",
            ));
        }

        let columns = rows[0].1.len();
        if let Some((line, row)) = rows.iter().find(|(_, r)| r.len() != columns) {
            return Err(IronError::parse(
                "xyz",
                Location::Line(*line),
                format!(
                    "this row has {} columns but the first row had {columns}; \
                     a ragged file cannot be given a consistent column meaning",
                    row.len()
                ),
            ));
        }

        let tail: Vec<f64> = if columns == 6 {
            rows[0].1[3..6].to_vec()
        } else {
            Vec::new()
        };
        let layout = XyzLayout::infer(columns, &tail).ok_or_else(|| {
            IronError::parse(
                "xyz",
                Location::Line(rows[0].0),
                format!("{columns} columns does not match any known XYZ layout"),
            )
        })?;

        let positions: Vec<Vec3<f64>> = rows
            .iter()
            .map(|(_, r)| Vec3::new(r[0], r[1], r[2]))
            .collect();
        let mut cloud = PointCloud::from_points(positions).with_name(context.object_name());

        match layout {
            XyzLayout::PositionOnly => {}
            XyzLayout::WithIntensity => {
                cloud.attributes.set(
                    names::INTENSITY,
                    Domain::Vertex,
                    AttributeData::Scalar(rows.iter().map(|(_, r)| r[3]).collect()),
                );
            }
            XyzLayout::WithNormal => {
                cloud.attributes.set(
                    names::NORMAL,
                    Domain::Vertex,
                    AttributeData::Vec3(
                        rows.iter().map(|(_, r)| Vec3::new(r[3], r[4], r[5])).collect(),
                    ),
                );
            }
            XyzLayout::WithColor => {
                cloud.attributes.set(
                    names::COLOR,
                    Domain::Vertex,
                    AttributeData::Vec4(rows.iter().map(|(_, r)| color(&r[3..6])).collect()),
                );
            }
            XyzLayout::WithColorAndNormal => {
                cloud.attributes.set(
                    names::COLOR,
                    Domain::Vertex,
                    AttributeData::Vec4(rows.iter().map(|(_, r)| color(&r[3..6])).collect()),
                );
                cloud.attributes.set(
                    names::NORMAL,
                    Domain::Vertex,
                    AttributeData::Vec3(
                        rows.iter().map(|(_, r)| Vec3::new(r[6], r[7], r[8])).collect(),
                    ),
                );
            }
        }

        cloud.validate()?;
        finish_cloud(cloud, context, "import_xyz", layout.describe())
    }
}

fn color(values: &[f64]) -> Vec4<f64> {
    let scale = if values.iter().any(|v| *v > 1.0) {
        1.0 / 255.0
    } else {
        1.0
    };
    Vec4::new(values[0] * scale, values[1] * scale, values[2] * scale, 1.0)
}

fn finish_cloud(
    cloud: PointCloud<f64>,
    context: &ImportContext,
    operation: &str,
    detail: &str,
) -> Result<Document<f64>> {
    let mut document = Document::new(
        context
            .assume_frame
            .unwrap_or(CoordinateFrame::UNITLESS_Z_UP),
    );
    let count = cloud.len();
    let name = cloud.name.clone();
    let id = document.add_cloud(cloud);
    let mut node = Node::new(name);
    node.geometry.push(GeometryRef::PointCloud(id));
    document.scene.add(node, None)?;
    document.record(operation, format!("{count} points, columns read as `{detail}`"));
    Ok(document)
}

/// Reads ASCII PCD.
pub struct PcdImporter;

impl Importer for PcdImporter {
    fn format(&self) -> Format {
        Format::Pcd
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let text = String::from_utf8_lossy(bytes);
        let mut fields: Vec<String> = Vec::new();
        let mut declared_points = 0usize;
        let mut data_line = None;

        for (number, line) in text.lines().enumerate() {
            let words: Vec<&str> = line.split_whitespace().collect();
            match words.first().copied() {
                Some("FIELDS") => fields = words[1..].iter().map(|s| s.to_string()).collect(),
                Some("POINTS") => {
                    declared_points = words.get(1).and_then(|w| w.parse().ok()).unwrap_or(0)
                }
                Some("DATA") => {
                    match words.get(1).copied() {
                        Some("ascii") => {}
                        Some(other) => {
                            return Err(IronError::Unsupported {
                                format: format!("pcd (DATA {other})"),
                                direction: "reading",
                            });
                        }
                        None => {
                            return Err(IronError::parse(
                                "pcd",
                                Location::Line(number + 1),
                                "DATA has no encoding",
                            ));
                        }
                    }
                    data_line = Some(number + 1);
                    break;
                }
                _ => {}
            }
        }

        let data_line = data_line.ok_or_else(|| {
            IronError::parse("pcd", Location::Unknown, "the header has no DATA line")
        })?;
        if fields.is_empty() {
            return Err(IronError::parse(
                "pcd",
                Location::Unknown,
                "the header declares no FIELDS",
            ));
        }

        let column = |name: &str| fields.iter().position(|f| f == name);
        let (Some(xi), Some(yi), Some(zi)) = (column("x"), column("y"), column("z")) else {
            return Err(IronError::parse(
                "pcd",
                Location::Unknown,
                "FIELDS does not include x, y and z",
            ));
        };

        // A point needs a line, so the file cannot hold more points than it has
        // lines left, whatever POINTS says.
        let mut positions = Vec::with_capacity(crate::format::reserve_for(
            declared_points,
            text.lines().count().saturating_sub(data_line),
        ));
        let mut intensity = Vec::new();
        let intensity_column = column("intensity");

        let mut rows = 0usize;
        for (offset, line) in text.lines().skip(data_line).enumerate() {
            let values: Vec<&str> = line.split_whitespace().collect();
            if values.is_empty() {
                continue;
            }
            if values.len() < fields.len() {
                return Err(IronError::parse(
                    "pcd",
                    Location::Line(data_line + offset + 1),
                    format!(
                        "this row has {} values but FIELDS declares {}",
                        values.len(),
                        fields.len()
                    ),
                ));
            }
            let number = |i: usize| values[i].parse::<f64>().unwrap_or(f64::NAN);
            let p = Vec3::new(number(xi), number(yi), number(zi));
            // Counted whether or not the point survives: a dropped invalid
            // return is still a row the file delivered.
            rows += 1;
            // PCD marks invalid returns with NaN, which is meaningful rather
            // than corrupt: those samples are dropped rather than rejected.
            if !p.is_finite() {
                continue;
            }
            positions.push(p);
            if let Some(i) = intensity_column {
                intensity.push(number(i));
            }
        }

        // The header's own claim, checked against what the body actually held.
        // Binary STL has always done this; PCD did not, and the gap was hidden
        // behind an allocation that aborted before anything could notice it. A
        // file declaring four billion points and carrying none parsed cleanly
        // as an empty cloud -- the silently-wrong answer this engine refuses
        // everywhere else.
        // Rows delivered, not points kept. A PCD may legitimately yield fewer
        // points than it declares -- an invalid return is marked with NaN and
        // dropped, which is meaningful data rather than corruption -- so the
        // count that must agree is how many rows the body actually carried.
        if rows != declared_points {
            return Err(IronError::parse(
                "pcd",
                Location::Line(data_line + 1),
                format!(
                    "the header declares {declared_points} points, but the body carries {rows} rows"
                ),
            ));
        }

        let mut cloud = PointCloud::from_points(positions).with_name(context.object_name());
        if !intensity.is_empty() {
            cloud.attributes.set(
                names::INTENSITY,
                Domain::Vertex,
                AttributeData::Scalar(intensity),
            );
        }
        cloud.validate()?;
        finish_cloud(cloud, context, "import_pcd", &fields.join(" "))
    }
}

/// Every point of a document, in world space.
fn world_points(document: &Document<f64>) -> Vec<Vec3<f64>> {
    let mut out = Vec::new();
    for (geometry, matrix) in document.scene.flatten() {
        match geometry {
            GeometryRef::PointCloud(id) => {
                if let Some(cloud) = document.cloud(id) {
                    out.extend(cloud.positions.iter().map(|p| matrix.transform_point(*p)));
                }
            }
            GeometryRef::Mesh(id) => {
                // A mesh exported to a point format contributes its vertices.
                // Sampling its surface would be denser and more faithful, and
                // would also invent points the model never contained — which is
                // the wrong default for a format used to carry measurements.
                if let Some(mesh) = document.mesh(id) {
                    out.extend(mesh.positions.iter().map(|p| matrix.transform_point(*p)));
                }
            }
            _ => {}
        }
    }
    out
}

/// Writes XYZ.
pub struct XyzExporter;

impl Exporter for XyzExporter {
    fn format(&self) -> Format {
        Format::Xyz
    }

    fn write(&self, document: &Document<f64>, _: &ExportContext) -> Result<Vec<u8>> {
        let mut out = String::new();
        for p in world_points(document) {
            let _ = writeln!(out, "{} {} {}", p.x(), p.y(), p.z());
        }
        Ok(out.into_bytes())
    }
}

/// Writes ASCII PCD.
pub struct PcdExporter;

impl Exporter for PcdExporter {
    fn format(&self) -> Format {
        Format::Pcd
    }

    fn write(&self, document: &Document<f64>, _: &ExportContext) -> Result<Vec<u8>> {
        let points = world_points(document);
        let mut out = String::from("# .PCD v0.7 - Point Cloud Data file format\n");
        let _ = writeln!(out, "VERSION 0.7");
        let _ = writeln!(out, "FIELDS x y z");
        let _ = writeln!(out, "SIZE 4 4 4");
        let _ = writeln!(out, "TYPE F F F");
        let _ = writeln!(out, "COUNT 1 1 1");
        let _ = writeln!(out, "WIDTH {}", points.len());
        let _ = writeln!(out, "HEIGHT 1");
        let _ = writeln!(out, "VIEWPOINT 0 0 0 1 0 0 0");
        let _ = writeln!(out, "POINTS {}", points.len());
        let _ = writeln!(out, "DATA ascii");
        for p in points {
            let _ = writeln!(out, "{} {} {}", p.x(), p.y(), p.z());
        }
        Ok(out.into_bytes())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read_xyz(text: &str) -> Result<Document<f64>> {
        XyzImporter.read(text.as_bytes(), &ImportContext::default())
    }

    #[test]
    fn three_columns_are_positions() {
        let doc = read_xyz("0 0 0\n1 2 3\n-1 -2 -3\n").unwrap();
        assert_eq!(doc.clouds[0].len(), 3);
        assert_eq!(doc.clouds[0].positions[1], Vec3::new(1.0, 2.0, 3.0));
    }

    #[test]
    fn six_columns_are_told_apart_by_whether_the_tail_is_a_unit_vector() {
        // The ambiguity that makes naive XYZ readers mislabel scanner output.
        let normals = read_xyz("0 0 0 0 0 1\n1 0 0 0 1 0\n").unwrap();
        assert!(normals.clouds[0].attributes.get(names::NORMAL).is_some());
        assert!(normals.clouds[0].attributes.get(names::COLOR).is_none());

        let colors = read_xyz("0 0 0 255 128 0\n1 0 0 0 64 255\n").unwrap();
        assert!(colors.clouds[0].attributes.get(names::COLOR).is_some());
        assert!(colors.clouds[0].attributes.get(names::NORMAL).is_none());
    }

    #[test]
    fn the_inferred_layout_is_recorded_so_a_caller_can_check_it() {
        let doc = read_xyz("0 0 0 0.5\n1 0 0 0.9\n").unwrap();
        let entry = doc.provenance.iter().find(|e| e.operation == "import_xyz").unwrap();
        assert!(entry.detail.contains("intensity"), "{}", entry.detail);
    }

    #[test]
    fn a_ragged_file_is_refused_rather_than_guessed_at() {
        let err = read_xyz("0 0 0\n1 0 0 0.5\n").unwrap_err();
        assert!(err.to_string().contains("line 2"), "{err}");
        assert!(err.to_string().contains("ragged"), "{err}");
    }

    #[test]
    fn comma_separated_and_commented_files_read() {
        let doc = read_xyz("# header\n0,0,0\n1,2,3\n").unwrap();
        assert_eq!(doc.clouds[0].len(), 2);
    }

    #[test]
    fn an_xyz_round_trip_preserves_the_points() {
        let cloud = PointCloud::from_points(vec![
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(-4.0, 5.5, 6.25),
        ]);
        let mut doc = Document::new(CoordinateFrame::UNITLESS_Z_UP);
        let id = doc.add_cloud(cloud);
        let mut node = Node::new("cloud");
        node.geometry.push(GeometryRef::PointCloud(id));
        doc.scene.add(node, None).unwrap();

        let bytes = XyzExporter.write(&doc, &ExportContext::default()).unwrap();
        let back = read_xyz(&String::from_utf8_lossy(&bytes)).unwrap();
        assert_eq!(back.clouds[0].positions, doc.clouds[0].positions);
    }

    /// The same attack `off.rs` documents, reached through POINTS: a 150-byte
    /// file aborted the process with a 96 GB allocation request.
    ///
    /// Fixing that exposed a second defect underneath. With the reservation
    /// bounded, the file was *accepted* as a valid empty cloud, because nothing
    /// compared the header's claim against the body. The abort had been hiding
    /// a silently wrong answer.
    ///
    /// The count that must agree is rows delivered, not points kept: an invalid
    /// return is marked NaN and dropped on purpose, so a good file may yield
    /// fewer points than it declares.
    #[test]
    fn a_pcd_declaring_more_points_than_it_carries_is_refused() {
        let text = "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n\
                    TYPE F F F\nCOUNT 1 1 1\nWIDTH 4000000000\nHEIGHT 1\n\
                    POINTS 4000000000\nDATA ascii\n";
        let error = PcdImporter
            .read(text.as_bytes(), &ImportContext::default())
            .expect_err("a 150-byte file claiming four billion points was accepted");
        let said = format!("{error}");
        assert!(said.contains("4000000000"), "{said}");
        assert!(said.contains("rows"), "{said}");
    }

    #[test]
    fn a_pcd_header_drives_the_column_mapping() {
        let text = "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n\
                    TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n\
                    1 2 3 0.5\n4 5 6 0.9\n";
        let doc = PcdImporter
            .read(text.as_bytes(), &ImportContext::default())
            .unwrap();

        assert_eq!(doc.clouds[0].len(), 2);
        assert_eq!(doc.clouds[0].positions[0], Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(
            doc.clouds[0]
                .attributes
                .get(names::INTENSITY)
                .unwrap()
                .data
                .as_scalars()
                .unwrap(),
            &[0.5, 0.9]
        );
    }

    #[test]
    fn pcd_rows_with_invalid_returns_are_dropped_not_rejected() {
        // NaN is how PCD marks a sample the sensor did not get.
        let text = "FIELDS x y z\nPOINTS 3\nDATA ascii\n1 2 3\nnan nan nan\n4 5 6\n";
        let doc = PcdImporter
            .read(text.as_bytes(), &ImportContext::default())
            .unwrap();
        assert_eq!(doc.clouds[0].len(), 2);
    }

    #[test]
    fn binary_pcd_is_declined_loudly() {
        let text = "FIELDS x y z\nPOINTS 1\nDATA binary\n";
        let err = PcdImporter
            .read(text.as_bytes(), &ImportContext::default())
            .unwrap_err();
        assert_eq!(err.kind(), "unsupported");
    }

    #[test]
    fn a_pcd_round_trip_preserves_the_points() {
        let mut doc = Document::new(CoordinateFrame::UNITLESS_Z_UP);
        let id = doc.add_cloud(PointCloud::from_points(vec![
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(4.0, 5.0, 6.0),
        ]));
        let mut node = Node::new("cloud");
        node.geometry.push(GeometryRef::PointCloud(id));
        doc.scene.add(node, None).unwrap();

        let bytes = PcdExporter.write(&doc, &ExportContext::default()).unwrap();
        let back = PcdImporter
            .read(&bytes, &ImportContext::default())
            .unwrap();
        assert_eq!(back.clouds[0].positions, doc.clouds[0].positions);
    }
}
