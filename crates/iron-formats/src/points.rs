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

/// The text with any leading UTF-8 byte-order mark removed. Editors on Windows
/// write one, and left in place it glues itself to the first token of the file.
fn without_bom(text: &str) -> &str {
    text.strip_prefix('\u{feff}').unwrap_or(text)
}

/// Lines split on `\r\n`, `\n` and a lone `\r`, empty ones included so that a
/// line's position in the iterator is its line number.
///
/// `str::lines` knows the first two only. Old Mac line endings are a lone `\r`,
/// and `1 2 3\r4 5 6\r7 8 9\r` came out of it as one line of nine numbers --
/// read, plausibly, as a single point in the nine-column layout.
fn split_lines(text: &str) -> impl Iterator<Item = &str> {
    let mut rest = Some(text);
    std::iter::from_fn(move || {
        let current = rest?;
        match current.find(['\r', '\n']) {
            Some(end) => {
                let skip = if current[end..].starts_with("\r\n") {
                    2
                } else {
                    1
                };
                rest = Some(&current[end + skip..]);
                Some(&current[..end])
            }
            None => {
                rest = None;
                (!current.is_empty()).then_some(current)
            }
        }
    })
}

/// Reads XYZ.
pub struct XyzImporter;

impl Importer for XyzImporter {
    fn format(&self) -> Format {
        Format::Xyz
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let text = String::from_utf8_lossy(bytes);
        let text = without_bom(&text);
        let mut rows: Vec<(usize, Vec<f64>)> = Vec::new();
        // A point count on the first line, as many tools write: (line, count).
        let mut declared: Option<(usize, usize)> = None;
        let mut first_content = true;

        for (number, line) in split_lines(text).enumerate() {
            let content = line.split(['#', '/']).next().unwrap_or("").trim();
            if content.is_empty() {
                continue;
            }
            // A lone integer cannot be a point (that needs three coordinates),
            // so on the first line it is the count some exporters put there.
            let is_first = std::mem::take(&mut first_content);
            if is_first
                && content.bytes().all(|b| b.is_ascii_digit())
                && let Ok(count) = content.parse::<usize>()
            {
                declared = Some((number + 1, count));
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
        if let Some((line, count)) = declared
            && count != rows.len()
        {
            return Err(IronError::parse(
                "xyz",
                Location::Line(line),
                format!(
                    "the first line declares {count} points, but the file carries {}",
                    rows.len()
                ),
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
                        rows.iter()
                            .map(|(_, r)| Vec3::new(r[3], r[4], r[5]))
                            .collect(),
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
                        rows.iter()
                            .map(|(_, r)| Vec3::new(r[6], r[7], r[8]))
                            .collect(),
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
    document.record(
        operation,
        format!("{count} points, columns read as `{detail}`"),
    );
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
        let text = without_bom(&text);
        let mut fields: Vec<String> = Vec::new();
        let mut counts: Option<Vec<usize>> = None;
        let mut declared_points = 0usize;
        let mut data_line = None;

        for (number, line) in split_lines(text).enumerate() {
            let words: Vec<&str> = line.split_whitespace().collect();
            match words.first().copied() {
                Some("FIELDS") => fields = words[1..].iter().map(|s| s.to_string()).collect(),
                Some("COUNT") => {
                    let parsed: std::result::Result<Vec<usize>, _> =
                        words[1..].iter().map(|w| w.parse::<usize>()).collect();
                    counts = Some(parsed.map_err(|_| {
                        IronError::parse(
                            "pcd",
                            Location::Line(number + 1),
                            "COUNT must be a list of non-negative integers",
                        )
                    })?);
                }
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

        // COUNT says how many columns each field occupies in a row (default 1).
        // It was ignored, so `FIELDS x y z` with `COUNT 3 1 1` read the second
        // and third columns of x as y and z. A field's column is the sum of the
        // counts before it, not its index in FIELDS.
        let counts = counts.unwrap_or_else(|| vec![1; fields.len()]);
        if counts.len() != fields.len() {
            return Err(IronError::parse(
                "pcd",
                Location::Unknown,
                format!(
                    "COUNT lists {} entries but FIELDS declares {}",
                    counts.len(),
                    fields.len()
                ),
            ));
        }
        let mut offsets = Vec::with_capacity(counts.len());
        let mut total_columns = 0usize;
        for count in &counts {
            offsets.push(total_columns);
            total_columns = total_columns.checked_add(*count).ok_or_else(|| {
                IronError::parse("pcd", Location::Unknown, "COUNT totals overflow")
            })?;
        }

        let column = |name: &str| fields.iter().position(|f| f == name);
        let (Some(xi), Some(yi), Some(zi)) = (column("x"), column("y"), column("z")) else {
            return Err(IronError::parse(
                "pcd",
                Location::Unknown,
                "FIELDS does not include x, y and z",
            ));
        };
        for (name, index) in [("x", xi), ("y", yi), ("z", zi)] {
            if counts[index] != 1 {
                return Err(IronError::parse(
                    "pcd",
                    Location::Unknown,
                    format!(
                        "field {name} has COUNT {}; a coordinate must have COUNT 1",
                        counts[index]
                    ),
                ));
            }
        }
        let (xi, yi, zi) = (offsets[xi], offsets[yi], offsets[zi]);

        // A point needs a line, so the file cannot hold more points than it has
        // lines left, whatever POINTS says.
        let mut positions = Vec::with_capacity(crate::format::reserve_for(
            declared_points,
            split_lines(text).count().saturating_sub(data_line),
        ));
        let mut intensity = Vec::new();
        let intensity_column = column("intensity").map(|i| offsets[i]);

        let mut rows = 0usize;
        for (offset, line) in split_lines(text).skip(data_line).enumerate() {
            let values: Vec<&str> = line.split_whitespace().collect();
            if values.is_empty() {
                continue;
            }
            if values.len() != total_columns {
                return Err(IronError::parse(
                    "pcd",
                    Location::Line(data_line + offset + 1),
                    format!(
                        "this row has {} columns but FIELDS and COUNT declare {total_columns}",
                        values.len()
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

    fn read_pcd(text: &str) -> Result<Document<f64>> {
        PcdImporter.read(text.as_bytes(), &ImportContext::default())
    }

    fn pcd(fields: &str, count: &str, rows: &str, points: usize) -> String {
        format!(
            "VERSION .7\nFIELDS {fields}\nSIZE 4 4 4\nTYPE F F F\nCOUNT {count}\n\
             WIDTH {points}\nHEIGHT 1\nPOINTS {points}\nDATA ascii\n{rows}"
        )
    }

    /// `COUNT` was ignored, so `FIELDS x y z` with `COUNT 3 1 1` and the row
    /// `1 2 3 4 5` read x=1, y=2, z=3 -- but x is a three-element field, so the
    /// y and z the file means are in columns 3 and 4. Now refused: x, y and z
    /// must have count 1.
    #[test]
    fn a_pcd_whose_coordinate_field_has_count_above_one_is_refused() {
        let err = read_pcd(&pcd("x y z", "3 1 1", "1 2 3 4 5\n", 1)).unwrap_err();
        assert!(err.to_string().contains("COUNT"), "{err}");
    }

    /// With `COUNT` honoured, a row must carry exactly the declared total of
    /// columns, neither fewer nor more.
    #[test]
    fn a_pcd_row_must_carry_exactly_the_declared_columns() {
        let ok = read_pcd(&pcd("x y z rgb", "1 1 1 2", "1 2 3 4 5\n", 1)).unwrap();
        assert_eq!(ok.clouds[0].positions[0], Vec3::new(1.0, 2.0, 3.0));
        let err = read_pcd(&pcd("x y z rgb", "1 1 1 2", "1 2 3 4 5 6\n", 1)).unwrap_err();
        assert!(err.to_string().contains("columns"), "{err}");
        let err = read_pcd(&pcd("x y z", "1 1 1", "1 2 3 4\n", 1)).unwrap_err();
        assert!(err.to_string().contains("columns"), "{err}");
    }

    /// A field after a multi-element one must be read from its shifted column,
    /// not from its index in FIELDS.
    #[test]
    fn a_pcd_field_after_a_multi_element_field_is_read_from_the_right_column() {
        let doc = read_pcd(&pcd("rgb x y z intensity", "2 1 1 1 1", "9 9 1 2 3 7\n", 1)).unwrap();
        assert_eq!(doc.clouds[0].positions[0], Vec3::new(1.0, 2.0, 3.0));
        let attr = doc.clouds[0].attributes.get(names::INTENSITY).unwrap();
        match &attr.data {
            AttributeData::Scalar(v) => assert_eq!(v[0], 7.0),
            other => panic!("{other:?}"),
        }
    }

    /// `str::lines` does not split on a lone `\r` (old Mac line endings), so
    /// `1 2 3\r4 5 6\r7 8 9\r` was one line of nine values, read as a single
    /// point in the nine-column layout. A lone `\r` now ends a line.
    #[test]
    fn xyz_with_lone_carriage_return_line_endings_reads_every_point() {
        let doc = read_xyz("1 2 3\r4 5 6\r7 8 9\r").unwrap();
        assert_eq!(doc.clouds[0].len(), 3);
        assert_eq!(doc.clouds[0].positions[2], Vec3::new(7.0, 8.0, 9.0));
    }

    /// A UTF-8 byte-order mark stayed glued to the first coordinate, so the
    /// number failed to parse and the first point was dropped as a "header".
    #[test]
    fn a_leading_byte_order_mark_does_not_cost_the_first_point() {
        let doc = read_xyz("\u{feff}1 2 3\n4 5 6\n").unwrap();
        assert_eq!(doc.clouds[0].len(), 2);
        let text = pcd("x y z", "1 1 1", "1 2 3\n", 1);
        let doc = read_pcd(&format!("\u{feff}{text}")).unwrap();
        assert_eq!(doc.clouds[0].len(), 1);
    }

    /// Many tools write the point count on the first line. A lone integer
    /// there was refused ("a point needs at least 3 coordinates").
    #[test]
    fn xyz_with_a_leading_point_count_line_is_accepted() {
        let doc = read_xyz("2\n1 2 3\n4 5 6\n").unwrap();
        assert_eq!(doc.clouds[0].len(), 2);
        assert_eq!(doc.clouds[0].positions[0], Vec3::new(1.0, 2.0, 3.0));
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
        let entry = doc
            .provenance
            .iter()
            .find(|e| e.operation == "import_xyz")
            .unwrap();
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
        let cloud =
            PointCloud::from_points(vec![Vec3::new(1.0, 2.0, 3.0), Vec3::new(-4.0, 5.5, 6.25)]);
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
        let back = PcdImporter.read(&bytes, &ImportContext::default()).unwrap();
        assert_eq!(back.clouds[0].positions, doc.clouds[0].positions);
    }
}
