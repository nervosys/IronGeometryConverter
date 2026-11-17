//! ISO 10303-21 — STEP, in its Part 21 text encoding.
//!
//! ## What this reader is for
//!
//! STEP is how mechanical CAD actually exchanges solids, and it is the one
//! format in this engine's list that carries *exact* geometry, real units and
//! assembly structure at the same time. Nothing downstream of a CAD department —
//! CAM, CMM inspection, FEA meshing, tolerance analysis — can work from
//! anything less.
//!
//! What this reader does is parse the Part 21 entity graph faithfully, recover
//! the file's declared unit, and build the [`Brep`] topology out of it,
//! preserving analytic surfaces as analytic surfaces. What it does not do is
//! evaluate trimmed NURBS or perform booleans; see [`iron_geom::brep`] for why
//! this engine deliberately stops short of being a kernel.
//!
//! ## Why the unit matters more than anything else here
//!
//! A STEP file states its unit in a `SI_UNIT` or `CONVERSION_BASED_UNIT` entity,
//! and it is very often inches when everything around it assumes millimetres.
//! Reading the geometry and ignoring the unit produces a part that is
//! self-consistently the wrong size by a factor of 25.4 — which no visual check
//! catches, because the shape is right.
//!
//! [`Brep`]: iron_geom::Brep

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{CoordinateFrame, IronError, LengthUnit, Location, Result, Vec3};
use iron_geom::brep::{Brep, BrepEdge, Curve, EdgeUse, Face, Loop, Shell, Solid, Surface};
use iron_geom::{Document, GeometryRef, Mesh, Node};
use std::collections::BTreeMap;
use std::fmt::Write as _;

/// One argument of a Part 21 entity.
#[derive(Debug, Clone, PartialEq)]
pub enum Arg {
    /// `#42`
    Ref(u64),
    Number(f64),
    Text(String),
    /// `.T.`, `.F.`, `.BOTH.` — an enumeration or boolean.
    Enum(String),
    List(Vec<Arg>),
    /// `$` — an omitted optional value.
    Null,
    /// `*` — a value derived from a supertype.
    Derived,
}

impl Arg {
    pub fn as_ref(&self) -> Option<u64> {
        match self {
            Self::Ref(id) => Some(*id),
            _ => None,
        }
    }

    pub fn as_number(&self) -> Option<f64> {
        match self {
            Self::Number(v) => Some(*v),
            _ => None,
        }
    }

    pub fn as_text(&self) -> Option<&str> {
        match self {
            Self::Text(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_list(&self) -> Option<&[Arg]> {
        match self {
            Self::List(v) => Some(v),
            _ => None,
        }
    }

    /// The references in a list argument.
    pub fn refs(&self) -> Vec<u64> {
        self.as_list()
            .map(|l| l.iter().filter_map(Arg::as_ref).collect())
            .unwrap_or_default()
    }
}

/// One `#id = TYPE(args);` record.
#[derive(Debug, Clone)]
pub struct Entity {
    pub id: u64,
    pub kind: String,
    pub args: Vec<Arg>,
    /// For a complex instance, `#9=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(...));`,
    /// every sub-entity with its own arguments. Empty for a simple instance.
    /// `kind` and `args` then hold the first of them.
    pub parts: Vec<(String, Vec<Arg>)>,
}

impl Entity {
    /// The arguments of the sub-entity of the given type: the entity itself if
    /// it is of that type, otherwise the matching part of a complex instance.
    pub fn part(&self, kind: &str) -> Option<&[Arg]> {
        if self.kind == kind {
            return Some(&self.args);
        }
        self.parts
            .iter()
            .find(|(k, _)| k == kind)
            .map(|(_, args)| args.as_slice())
    }

    pub fn arg(&self, index: usize) -> Option<&Arg> {
        self.args.get(index)
    }

    pub fn name(&self) -> &str {
        self.arg(0).and_then(Arg::as_text).unwrap_or("")
    }
}

/// A parsed Part 21 file.
#[derive(Debug)]
pub struct StepFile {
    pub entities: BTreeMap<u64, Entity>,
    /// The `FILE_NAME` and `FILE_DESCRIPTION` header values.
    pub header: BTreeMap<String, String>,
}

impl StepFile {
    pub fn get(&self, id: u64) -> Option<&Entity> {
        self.entities.get(&id)
    }

    /// Every entity of a given type.
    pub fn of_kind<'a>(&'a self, kind: &'a str) -> impl Iterator<Item = &'a Entity> {
        self.entities.values().filter(move |e| e.kind == kind)
    }

    /// Follow a reference and require it to be of a given type.
    fn expect(&self, id: u64, kind: &str) -> Option<&Entity> {
        self.get(id).filter(|e| e.kind == kind)
    }

    /// Resolve a `CARTESIAN_POINT` reference into a point.
    pub fn point(&self, id: u64) -> Option<Vec3<f64>> {
        let entity = self.expect(id, "CARTESIAN_POINT")?;
        let values = entity.arg(1)?.as_list()?;
        Some(Vec3::new(
            values.first().and_then(Arg::as_number).unwrap_or(0.0),
            values.get(1).and_then(Arg::as_number).unwrap_or(0.0),
            values.get(2).and_then(Arg::as_number).unwrap_or(0.0),
        ))
    }

    /// Resolve a `DIRECTION` reference.
    pub fn direction(&self, id: u64) -> Option<Vec3<f64>> {
        let entity = self.expect(id, "DIRECTION")?;
        let values = entity.arg(1)?.as_list()?;
        Some(Vec3::new(
            values.first().and_then(Arg::as_number).unwrap_or(0.0),
            values.get(1).and_then(Arg::as_number).unwrap_or(0.0),
            values.get(2).and_then(Arg::as_number).unwrap_or(0.0),
        ))
    }

    /// The origin and axis of an `AXIS2_PLACEMENT_3D`.
    pub fn placement(&self, id: u64) -> Option<(Vec3<f64>, Vec3<f64>)> {
        let entity = self.expect(id, "AXIS2_PLACEMENT_3D")?;
        let origin = entity
            .arg(1)
            .and_then(Arg::as_ref)
            .and_then(|r| self.point(r))?;
        let axis = entity
            .arg(2)
            .and_then(Arg::as_ref)
            .and_then(|r| self.direction(r))
            .unwrap_or(Vec3::unit_z());
        Some((origin, axis))
    }

    /// The length unit the file declares.
    ///
    /// The unit named by the file's `GLOBAL_UNIT_ASSIGNED_CONTEXT` is used when
    /// there is one. Otherwise the file's `CONVERSION_BASED_UNIT` wins (it is
    /// defined *in terms of* an SI unit, so it is the one meant), then its first
    /// length `SI_UNIT`. Units may be simple or complex instances. Returns
    /// `Unitless` when the file says nothing, so that no conversion is applied
    /// on a guess.
    pub fn length_unit(&self) -> LengthUnit {
        for context in self.entities.values() {
            let Some(args) = context.part("GLOBAL_UNIT_ASSIGNED_CONTEXT") else {
                continue;
            };
            let refs = args.first().map(Arg::refs).unwrap_or_default();
            if let Some(unit) = refs
                .iter()
                .filter_map(|r| self.get(*r))
                .find_map(Self::as_length_unit)
            {
                return unit;
            }
        }

        let declared = |conversion_based: bool| {
            self.entities.values().find_map(|e| {
                let based = e.part("CONVERSION_BASED_UNIT").is_some();
                if based == conversion_based {
                    Self::as_length_unit(e)
                } else {
                    None
                }
            })
        };
        declared(true)
            .or_else(|| declared(false))
            .unwrap_or(LengthUnit::Unitless)
    }

    /// The length unit an entity is, if it is one.
    fn as_length_unit(entity: &Entity) -> Option<LengthUnit> {
        if let Some(args) = entity.part("CONVERSION_BASED_UNIT") {
            let name = args.first().and_then(Arg::as_text)?;
            return LengthUnit::from_name(name).filter(|u| u.is_known());
        }
        if let Some(args) = entity.part("SI_UNIT") {
            // SI_UNIT(prefix, name): the name must be exactly METRE;
            // SQUARE_METRE and CUBIC_METRE are an area and a volume.
            match args.get(1) {
                Some(Arg::Enum(name)) if name.eq_ignore_ascii_case("METRE") => {}
                _ => return None,
            }
            return match args.first() {
                Some(Arg::Enum(p)) => match p.to_ascii_uppercase().as_str() {
                    "KILO" => Some(LengthUnit::Kilometre),
                    "CENTI" => Some(LengthUnit::Centimetre),
                    "MILLI" => Some(LengthUnit::Millimetre),
                    "MICRO" => Some(LengthUnit::Micrometre),
                    "NANO" => Some(LengthUnit::Nanometre),
                    _ => None,
                },
                _ => Some(LengthUnit::Metre),
            };
        }
        None
    }
}

/// Parse a Part 21 file.
pub fn parse(text: &str) -> Result<StepFile> {
    if !text.trim_start().starts_with("ISO-10303-21") {
        return Err(IronError::parse(
            "step",
            Location::Line(1),
            "the file does not begin with the ISO-10303-21 marker",
        ));
    }

    let mut entities = BTreeMap::new();
    let mut header = BTreeMap::new();
    let bytes = text.as_bytes();
    let mut at = 0usize;
    let mut in_header = false;

    while at < bytes.len() {
        at = skip_trivia(bytes, at);
        if at >= bytes.len() {
            break;
        }

        if text[at..].starts_with("HEADER;") {
            in_header = true;
            at += 7;
            continue;
        }
        if text[at..].starts_with("ENDSEC;") {
            in_header = false;
            at += 7;
            continue;
        }
        if text[at..].starts_with("DATA") {
            // `DATA;` or `DATA(...)`; skip to the semicolon.
            while at < bytes.len() && bytes[at] != b';' {
                at += 1;
            }
            at += 1;
            continue;
        }
        if text[at..].starts_with("END-ISO-10303-21") {
            break;
        }

        if bytes[at] == b'#' {
            at += 1;
            let start = at;
            while at < bytes.len() && bytes[at].is_ascii_digit() {
                at += 1;
            }
            let id: u64 = text[start..at].parse().map_err(|_| {
                IronError::parse("step", Location::Byte(start), "a malformed entity id")
            })?;

            while at < bytes.len() && (bytes[at].is_ascii_whitespace() || bytes[at] == b'=') {
                at += 1;
            }
            let (kind, args, parts, next) = parse_instance(text, at)?;
            at = next;
            entities.insert(
                id,
                Entity {
                    id,
                    kind,
                    args,
                    parts,
                },
            );
            continue;
        }

        if in_header && bytes[at].is_ascii_alphabetic() {
            let (kind, args, _, next) = parse_instance(text, at)?;
            at = next;
            if let Some(first) = args.first().and_then(Arg::as_text) {
                header.insert(kind, first.to_string());
            }
            continue;
        }

        // Anything else: advance to the next statement.
        while at < bytes.len() && bytes[at] != b';' {
            at += 1;
        }
        at += 1;
    }

    Ok(StepFile { entities, header })
}

/// A parsed instance: kind, arguments, the sub-entities of a complex instance
/// `(A()B(*)C(...))` (which is how exporters write units; `kind` and the
/// arguments are then those of the first), and the position after the `;`.
type Instance = (String, Vec<Arg>, Vec<(String, Vec<Arg>)>, usize);

/// Parse `TYPE(args)` starting at `at`, returning the position after the `;`.
fn parse_instance(text: &str, at: usize) -> Result<Instance> {
    let bytes = text.as_bytes();
    let mut cursor = at;
    let start = cursor;
    while cursor < bytes.len() && (bytes[cursor].is_ascii_alphanumeric() || bytes[cursor] == b'_') {
        cursor += 1;
    }
    let mut kind = text[start..cursor].to_ascii_uppercase();
    cursor = skip_trivia(bytes, cursor);

    let mut args = Vec::new();
    let mut parts = Vec::new();
    if kind.is_empty() && cursor < bytes.len() && bytes[cursor] == b'(' {
        // A complex instance: groups of `NAME(args)` inside one outer pair.
        cursor += 1;
        loop {
            cursor = skip_trivia(bytes, cursor);
            let name_start = cursor;
            while cursor < bytes.len()
                && (bytes[cursor].is_ascii_alphanumeric() || bytes[cursor] == b'_')
            {
                cursor += 1;
            }
            if cursor == name_start {
                break;
            }
            let name = text[name_start..cursor].to_ascii_uppercase();
            cursor = skip_trivia(bytes, cursor);
            let part_args = if cursor < bytes.len() && bytes[cursor] == b'(' {
                let (list, next) = parse_list(text, cursor, 1)?;
                cursor = next;
                list
            } else {
                Vec::new()
            };
            parts.push((name, part_args));
        }
        if let Some((first, first_args)) = parts.first() {
            kind = first.clone();
            args = first_args.clone();
        }
    } else if cursor < bytes.len() && bytes[cursor] == b'(' {
        let (list, next) = parse_list(text, cursor, 1)?;
        cursor = next;
        args = list;
    }

    // Whatever remains is skipped to the statement terminator.
    while cursor < bytes.len() && bytes[cursor] != b';' {
        cursor += 1;
    }
    Ok((kind, args, parts, (cursor + 1).min(bytes.len())))
}

/// The deepest nesting of parentheses accepted. Real AP203/AP214/AP242 data
/// nests lists about four deep (a list of lists of references); this is
/// generous, and exists because the parser recurses and a stack overflow
/// cannot be caught.
const MAX_LIST_DEPTH: usize = 64;

/// Skip whitespace and `/* ... */` comments.
fn skip_trivia(bytes: &[u8], mut at: usize) -> usize {
    while at < bytes.len() {
        if bytes[at].is_ascii_whitespace() {
            at += 1;
        } else if bytes[at] == b'/' && at + 1 < bytes.len() && bytes[at + 1] == b'*' {
            at += 2;
            while at + 1 < bytes.len() && !(bytes[at] == b'*' && bytes[at + 1] == b'/') {
                at += 1;
            }
            at = (at + 2).min(bytes.len());
        } else {
            break;
        }
    }
    at
}

/// Parse a parenthesised argument list starting at the `(`.
fn parse_list(text: &str, at: usize, depth: usize) -> Result<(Vec<Arg>, usize)> {
    let bytes = text.as_bytes();
    if depth > MAX_LIST_DEPTH {
        let line = 1 + bytes[..at].iter().filter(|b| **b == b'\n').count();
        return Err(IronError::parse(
            "step",
            Location::Line(line),
            format!("argument lists nest deeper than {MAX_LIST_DEPTH} levels"),
        ));
    }
    let mut cursor = at + 1;
    let mut out = Vec::new();

    loop {
        loop {
            cursor = skip_trivia(bytes, cursor);
            if cursor < bytes.len() && bytes[cursor] == b',' {
                cursor += 1;
            } else {
                break;
            }
        }
        if cursor >= bytes.len() {
            return Err(IronError::parse(
                "step",
                Location::Byte(at),
                "an argument list is never closed",
            ));
        }
        if bytes[cursor] == b')' {
            return Ok((out, cursor + 1));
        }

        match bytes[cursor] {
            b'(' => {
                let (nested, next) = parse_list(text, cursor, depth + 1)?;
                out.push(Arg::List(nested));
                cursor = next;
            }
            b'#' => {
                cursor += 1;
                let start = cursor;
                while cursor < bytes.len() && bytes[cursor].is_ascii_digit() {
                    cursor += 1;
                }
                out.push(Arg::Ref(text[start..cursor].parse().unwrap_or(0)));
            }
            b'\'' => {
                cursor += 1;
                let mut value = String::new();
                while cursor < bytes.len() {
                    if bytes[cursor] == b'\'' {
                        // A doubled quote is an escaped quote.
                        if cursor + 1 < bytes.len() && bytes[cursor + 1] == b'\'' {
                            value.push('\'');
                            cursor += 2;
                            continue;
                        }
                        cursor += 1;
                        break;
                    }
                    // `\\` is an escaped backslash (ISO 10303-21 §6.4.3).
                    if bytes[cursor] == b'\\' && bytes.get(cursor + 1) == Some(&b'\\') {
                        value.push('\\');
                        cursor += 2;
                        continue;
                    }
                    value.push(bytes[cursor] as char);
                    cursor += 1;
                }
                out.push(Arg::Text(value));
            }
            b'.' => {
                cursor += 1;
                let start = cursor;
                while cursor < bytes.len() && bytes[cursor] != b'.' {
                    cursor += 1;
                }
                out.push(Arg::Enum(text[start..cursor].to_string()));
                cursor += 1;
            }
            b'$' => {
                out.push(Arg::Null);
                cursor += 1;
            }
            b'*' => {
                out.push(Arg::Derived);
                cursor += 1;
            }
            _ => {
                let start = cursor;
                while cursor < bytes.len()
                    && !matches!(bytes[cursor], b',' | b')')
                    && !(bytes[cursor] == b'/' && bytes.get(cursor + 1) == Some(&b'*'))
                {
                    cursor += 1;
                }
                let token = text[start..cursor].trim();
                match token.parse::<f64>() {
                    Ok(v) => out.push(Arg::Number(v)),
                    // A typed value like `LENGTH_MEASURE(1.0)` — keep the name.
                    Err(_) => out.push(Arg::Enum(token.to_string())),
                }
            }
        }
    }
}

/// Escape a string for a Part 21 string literal: `'` is doubled, and so is `\`,
/// which would otherwise begin a control directive such as `\X\`.
fn escape_text(text: &str) -> String {
    text.replace('\\', "\\\\").replace('\'', "''")
}

/// Reads STEP.
pub struct StepImporter;

impl Importer for StepImporter {
    fn format(&self) -> Format {
        Format::Step
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        let text = String::from_utf8_lossy(bytes);
        let file = parse(&text)?;

        let unit = file.length_unit();
        // The file's own declaration wins. `assume_frame` is a fallback for
        // formats that state nothing, and a STEP file that says millimetres
        // means millimetres whatever the caller guessed.
        let frame = if unit.is_known() {
            CoordinateFrame::CAD_MM.with_unit(unit)
        } else {
            context
                .assume_frame
                .unwrap_or(CoordinateFrame::CAD_MM.with_unit(unit))
        };
        let mut document = Document::new(frame);

        for (key, value) in &file.header {
            document
                .metadata
                .insert(key.to_ascii_lowercase(), value.clone());
        }

        // A faceted b-rep is a solid whose faces are planar polygons, so it can
        // be turned into a mesh exactly. Many CAD exporters offer it precisely
        // for consumers that cannot evaluate surfaces.
        let (faceted, duplicates) = read_faceted_breps(&file);
        for mut mesh in faceted {
            mesh.name = context.object_name();
            mesh.validate()?;
            document.add_mesh_node(mesh, None)?;
        }
        if duplicates > 0 {
            document.record(
                "import_step",
                format!(
                    "{duplicates} FACETED_BREP entities named a shell already read; \
                     they are the same solid in the same place and were not rebuilt"
                ),
            );
        }

        let brep = read_brep(&file, context.object_name());
        let statistics = brep.statistics();
        if statistics.faces > 0 {
            brep.validate()?;
            let id = document.add_brep(brep);
            let mut node = Node::new(context.object_name());
            node.geometry.push(GeometryRef::Brep(id));
            document.scene.add(node, None)?;
        }

        document.record(
            "import_step",
            format!(
                "{} entities; unit declared as {}; {}",
                file.entities.len(),
                unit.name(),
                statistics.summary()
            ),
        );
        if unit == LengthUnit::Unitless {
            document.record(
                "import_step",
                "the file declares no length unit, so coordinates are left unscaled",
            );
        }
        Ok(document)
    }
}

/// Build meshes from `FACETED_BREP` entities, whose faces are planar polygons.
///
/// A `FACETED_BREP` has no placement of its own, so several naming the same
/// shell are the same solid in the same place; the shell is built once. Without
/// that, N solids over a shell of M faces cost N x M, which a file of N + M
/// lines can make enormous. The second value is how many were not rebuilt.
fn read_faceted_breps(file: &StepFile) -> (Vec<Mesh<f64>>, usize) {
    let mut out = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    let mut duplicates = 0usize;
    for solid in file.of_kind("FACETED_BREP") {
        let Some(shell_id) = solid.arg(1).and_then(Arg::as_ref) else {
            continue;
        };
        if !seen.insert(shell_id) {
            duplicates += 1;
            continue;
        }
        let Some(shell) = file.get(shell_id) else {
            continue;
        };

        let mut positions: Vec<Vec3<f64>> = Vec::new();
        let mut index_of: BTreeMap<u64, u32> = BTreeMap::new();
        let mut indices = Vec::new();
        let mut sizes = Vec::new();

        for face_id in shell.arg(1).map(Arg::refs).unwrap_or_default() {
            let Some(face) = file.get(face_id) else {
                continue;
            };
            for bound_id in face.arg(1).map(Arg::refs).unwrap_or_default() {
                let Some(bound) = file.get(bound_id) else {
                    continue;
                };
                let Some(loop_id) = bound.arg(1).and_then(Arg::as_ref) else {
                    continue;
                };
                let Some(polyloop) = file.expect(loop_id, "POLY_LOOP") else {
                    continue;
                };

                let corners = polyloop.arg(1).map(Arg::refs).unwrap_or_default();
                if corners.len() < 3 {
                    continue;
                }
                for point_id in &corners {
                    let index = *index_of.entry(*point_id).or_insert_with(|| {
                        positions.push(file.point(*point_id).unwrap_or(Vec3::zero()));
                        (positions.len() - 1) as u32
                    });
                    indices.push(index);
                }
                sizes.push(corners.len() as u32);
            }
        }

        if sizes.is_empty() {
            continue;
        }
        out.push(if sizes.iter().all(|s| *s == 3) {
            Mesh::from_triangles(positions, indices)
        } else {
            Mesh::from_polygons(positions, indices, &sizes)
        });
    }
    (out, duplicates)
}

/// Build the B-rep topology, preserving analytic surfaces.
fn read_brep(file: &StepFile, name: String) -> Brep<f64> {
    let mut brep = Brep::new().with_name(name);
    let mut vertex_of: BTreeMap<u64, u32> = BTreeMap::new();
    let mut edge_of: BTreeMap<u64, u32> = BTreeMap::new();
    let mut surface_of: BTreeMap<u64, u32> = BTreeMap::new();
    let mut loop_of: BTreeMap<u64, u32> = BTreeMap::new();
    let mut face_of: BTreeMap<u64, u32> = BTreeMap::new();

    let mut vertex = |brep: &mut Brep<f64>, id: u64| -> Option<u32> {
        if let Some(index) = vertex_of.get(&id) {
            return Some(*index);
        }
        let entity = file.get(id)?;
        let point_id = entity.arg(1).and_then(Arg::as_ref)?;
        let point = file.point(point_id)?;
        brep.vertices.push(point);
        let index = (brep.vertices.len() - 1) as u32;
        vertex_of.insert(id, index);
        Some(index)
    };

    // Edges, with their curve geometry where it is analytic.
    for entity in file.of_kind("EDGE_CURVE") {
        let (Some(start_id), Some(end_id)) = (
            entity.arg(1).and_then(Arg::as_ref),
            entity.arg(2).and_then(Arg::as_ref),
        ) else {
            continue;
        };
        let (Some(start), Some(end)) = (vertex(&mut brep, start_id), vertex(&mut brep, end_id))
        else {
            continue;
        };

        let curve = entity
            .arg(3)
            .and_then(Arg::as_ref)
            .and_then(|c| read_curve(file, c));
        let curve_index = curve.map(|c| {
            brep.curves.push(c);
            (brep.curves.len() - 1) as u32
        });

        brep.edges.push(BrepEdge {
            start,
            end,
            curve: curve_index,
        });
        edge_of.insert(entity.id, (brep.edges.len() - 1) as u32);
    }

    // Loops, from oriented edge chains.
    for entity in file.of_kind("EDGE_LOOP") {
        let mut uses = Vec::new();
        for oriented_id in entity.arg(1).map(Arg::refs).unwrap_or_default() {
            let Some(oriented) = file.expect(oriented_id, "ORIENTED_EDGE") else {
                continue;
            };
            let Some(edge_id) = oriented.arg(3).and_then(Arg::as_ref) else {
                continue;
            };
            let Some(edge) = edge_of.get(&edge_id) else {
                continue;
            };
            let reversed = matches!(oriented.arg(4), Some(Arg::Enum(e)) if e == "F");
            uses.push(EdgeUse {
                edge: *edge,
                reversed,
            });
        }
        if uses.is_empty() {
            continue;
        }
        brep.loops.push(Loop { edges: uses });
        loop_of.insert(entity.id, (brep.loops.len() - 1) as u32);
    }

    // Faces, with their surfaces.
    for entity in file.of_kind("ADVANCED_FACE") {
        let Some(surface_id) = entity.arg(2).and_then(Arg::as_ref) else {
            continue;
        };
        let surface_index = match surface_of.get(&surface_id) {
            Some(i) => *i,
            None => {
                let Some(surface) = read_surface(file, surface_id) else {
                    continue;
                };
                brep.surfaces.push(surface);
                let index = (brep.surfaces.len() - 1) as u32;
                surface_of.insert(surface_id, index);
                index
            }
        };

        let mut loops = Vec::new();
        for bound_id in entity.arg(1).map(Arg::refs).unwrap_or_default() {
            let Some(bound) = file.get(bound_id) else {
                continue;
            };
            // FACE_OUTER_BOUND is the outer loop and must come first; the
            // ordering is what distinguishes a face from its own complement.
            let outer = bound.kind == "FACE_OUTER_BOUND";
            if let Some(index) = bound
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|l| loop_of.get(&l))
            {
                if outer {
                    loops.insert(0, *index);
                } else {
                    loops.push(*index);
                }
            }
        }
        if loops.is_empty() {
            continue;
        }

        brep.faces.push(Face {
            surface: surface_index,
            loops,
            reversed: matches!(entity.arg(3), Some(Arg::Enum(e)) if e == "F"),
        });
        face_of.insert(entity.id, (brep.faces.len() - 1) as u32);
    }

    // Shells and solids.
    for kind in ["CLOSED_SHELL", "OPEN_SHELL"] {
        for entity in file.of_kind(kind) {
            let faces: Vec<u32> = entity
                .arg(1)
                .map(Arg::refs)
                .unwrap_or_default()
                .iter()
                .filter_map(|f| face_of.get(f).copied())
                .collect();
            if faces.is_empty() {
                continue;
            }
            brep.shells.push(Shell {
                faces,
                closed: kind == "CLOSED_SHELL",
            });
            if kind == "CLOSED_SHELL" {
                brep.solids.push(Solid {
                    outer_shell: (brep.shells.len() - 1) as u32,
                    voids: Vec::new(),
                });
            }
        }
    }

    brep
}

fn read_curve(file: &StepFile, id: u64) -> Option<Curve<f64>> {
    let entity = file.get(id)?;
    match entity.kind.as_str() {
        "LINE" => {
            let origin = entity
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|r| file.point(r))?;
            // A LINE's direction is a VECTOR, whose own direction and magnitude
            // give the segment; the endpoints come from the edge, so a unit
            // step is enough to record the direction.
            let vector_id = entity.arg(2).and_then(Arg::as_ref)?;
            let vector = file.get(vector_id)?;
            let direction = vector
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|r| file.direction(r))
                .unwrap_or(Vec3::unit_x());
            Some(Curve::Line {
                start: origin,
                end: origin + direction,
            })
        }
        "CIRCLE" => {
            let (centre, axis) = entity
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|r| file.placement(r))?;
            let radius = entity.arg(2).and_then(Arg::as_number)?;
            Some(Curve::Circle {
                centre,
                axis,
                radius,
                range: (0.0, std::f64::consts::TAU),
            })
        }
        _ => None,
    }
}

fn read_surface(file: &StepFile, id: u64) -> Option<Surface<f64>> {
    let entity = file.get(id)?;
    match entity.kind.as_str() {
        "PLANE" => {
            let (origin, normal) = entity
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|r| file.placement(r))?;
            Some(Surface::Plane { origin, normal })
        }
        "CYLINDRICAL_SURFACE" => {
            let (origin, axis) = entity
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|r| file.placement(r))?;
            let radius = entity.arg(2).and_then(Arg::as_number)?;
            Some(Surface::Cylinder {
                origin,
                axis,
                radius,
            })
        }
        "CONICAL_SURFACE" => {
            let (apex, axis) = entity
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|r| file.placement(r))?;
            let half_angle = entity.arg(3).and_then(Arg::as_number).unwrap_or(0.0);
            Some(Surface::Cone {
                apex,
                axis,
                half_angle,
            })
        }
        "SPHERICAL_SURFACE" => {
            let (centre, _) = entity
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|r| file.placement(r))?;
            let radius = entity.arg(2).and_then(Arg::as_number)?;
            Some(Surface::Sphere { centre, radius })
        }
        "TOROIDAL_SURFACE" => {
            let (centre, axis) = entity
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|r| file.placement(r))?;
            Some(Surface::Torus {
                centre,
                axis,
                major_radius: entity.arg(2).and_then(Arg::as_number)?,
                minor_radius: entity.arg(3).and_then(Arg::as_number)?,
            })
        }
        _ => None,
    }
}

/// Writes STEP as a faceted b-rep.
///
/// A faceted b-rep is a legitimate AP203 solid whose faces happen to be planar
/// polygons, so the result opens in any CAD system. It is emphatically *not* a
/// reconstruction of exact surfaces — this engine does not have a kernel and
/// will not pretend the tessellated cylinder it writes is a cylinder.
pub struct StepExporter;

impl Exporter for StepExporter {
    fn format(&self) -> Format {
        Format::Step
    }

    fn write(&self, document: &Document<f64>, context: &ExportContext) -> Result<Vec<u8>> {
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
        if combined.num_faces() == 0 {
            return Err(IronError::precondition(
                "step export",
                "at least one mesh face, since a faceted b-rep is built from polygons",
                "the document contains no mesh geometry",
            ));
        }

        let name = escape_text(&context.object_name());
        let mut out = String::new();
        let _ = writeln!(out, "ISO-10303-21;");
        let _ = writeln!(out, "HEADER;");
        let _ = writeln!(
            out,
            "FILE_DESCRIPTION(('faceted b-rep written by IronGeometryConverter'),'2;1');"
        );
        let _ = writeln!(
            out,
            "FILE_NAME('{name}','',(''),(''),'IronGeometryConverter','','');"
        );
        let _ = writeln!(out, "FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));");
        let _ = writeln!(out, "ENDSEC;");
        let _ = writeln!(out, "DATA;");

        let mut id = 1u64;
        let mut next = || {
            let current = id;
            id += 1;
            current
        };

        // Points, then vertex-free poly loops referring to them directly, which
        // is what a faceted b-rep is.
        let mut point_ids = Vec::with_capacity(combined.num_vertices());
        for p in &combined.positions {
            let pid = next();
            let _ = writeln!(
                out,
                "#{pid} = CARTESIAN_POINT('',({:.9},{:.9},{:.9}));",
                p.x(),
                p.y(),
                p.z()
            );
            point_ids.push(pid);
        }

        let mut face_ids = Vec::with_capacity(combined.num_faces());
        for f in 0..combined.num_faces() {
            let corners: Vec<String> = combined
                .face(f)
                .iter()
                .map(|i| format!("#{}", point_ids[*i as usize]))
                .collect();
            let loop_id = next();
            let _ = writeln!(out, "#{loop_id} = POLY_LOOP('',({}));", corners.join(","));
            let bound_id = next();
            let _ = writeln!(out, "#{bound_id} = FACE_OUTER_BOUND('',#{loop_id},.T.);");
            let face_id = next();
            let _ = writeln!(out, "#{face_id} = FACE_SURFACE('',(#{bound_id}),$,.T.);");
            face_ids.push(face_id);
        }

        let shell_id = next();
        let _ = writeln!(
            out,
            "#{shell_id} = CLOSED_SHELL('',({}));",
            face_ids
                .iter()
                .map(|f| format!("#{f}"))
                .collect::<Vec<_>>()
                .join(",")
        );
        let solid_id = next();
        let _ = writeln!(out, "#{solid_id} = FACETED_BREP('{name}',#{shell_id});");

        // The unit declaration, which is the part a receiving CAD system needs
        // most and which many exporters get wrong.
        //
        // The coordinates are written as they are, so the unit declared must be
        // the document's own: an SI prefix where one exists, and otherwise a
        // CONVERSION_BASED_UNIT defined against metres, as AP214 does for inches.
        // A unitless document declares nothing, and reads back as unitless.
        let unit = document.frame.unit;
        if unit.is_known() {
            let si =
                |prefix: &str| format!("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT({prefix},.METRE.) )");
            let length_id = next();
            let si_prefix = match unit {
                LengthUnit::Kilometre => Some(".KILO."),
                LengthUnit::Metre => Some("$"),
                LengthUnit::Centimetre => Some(".CENTI."),
                LengthUnit::Millimetre => Some(".MILLI."),
                LengthUnit::Micrometre => Some(".MICRO."),
                LengthUnit::Nanometre => Some(".NANO."),
                _ => None,
            };
            if let Some(prefix) = si_prefix {
                let _ = writeln!(out, "#{length_id} = {};", si(prefix));
            } else {
                let name = match unit {
                    LengthUnit::Inch => "INCH",
                    LengthUnit::Foot => "FOOT",
                    LengthUnit::Yard => "YARD",
                    LengthUnit::Mile => "MILE",
                    _ => "MIL",
                };
                let measure_id = next();
                let exponents_id = next();
                let metre_id = next();
                let _ = writeln!(
                    out,
                    "#{length_id} = ( CONVERSION_BASED_UNIT('{name}',#{measure_id}) \
                     LENGTH_UNIT() NAMED_UNIT(#{exponents_id}) );"
                );
                let _ = writeln!(
                    out,
                    "#{measure_id} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({:E}),#{metre_id});",
                    unit.to_metres()
                );
                let _ = writeln!(
                    out,
                    "#{exponents_id} = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);"
                );
                let _ = writeln!(out, "#{metre_id} = {};", si("$"));
            }
            let context_id = next();
            let _ = writeln!(
                out,
                "#{context_id} = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) \
                 GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length_id})) \
                 REPRESENTATION_CONTEXT('','3D') );"
            );
        }

        let _ = writeln!(out, "ENDSEC;");
        let _ = writeln!(out, "END-ISO-10303-21;");
        Ok(out.into_bytes())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A single planar triangular face, spelled the way a CAD exporter would:
    /// three vertices joined by three edges into one closed loop.
    ///
    /// Deliberately a *closed* loop. An earlier version of this fixture used one
    /// edge, which parses fine and then fails `Brep::validate` — correctly, since
    /// a loop that does not return to its start bounds nothing.
    const MINIMAL: &str = "ISO-10303-21;\n\
        HEADER;\n\
        FILE_NAME('bracket.step','2024-01-01T00:00:00',(''),(''),'CAD','','');\n\
        ENDSEC;\n\
        DATA;\n\
        #1 = CARTESIAN_POINT('',(0.0,0.0,0.0));\n\
        #2 = CARTESIAN_POINT('',(10.0,0.0,0.0));\n\
        #3 = CARTESIAN_POINT('',(0.0,10.0,0.0));\n\
        #4 = DIRECTION('',(0.0,0.0,1.0));\n\
        #5 = AXIS2_PLACEMENT_3D('',#1,#4,$);\n\
        #6 = PLANE('',#5);\n\
        #7 = VERTEX_POINT('',#1);\n\
        #8 = VERTEX_POINT('',#2);\n\
        #9 = VERTEX_POINT('',#3);\n\
        #10 = VECTOR('',#4,1.0);\n\
        #11 = LINE('',#1,#10);\n\
        #12 = LINE('',#2,#10);\n\
        #13 = LINE('',#3,#10);\n\
        #14 = EDGE_CURVE('',#7,#8,#11,.T.);\n\
        #15 = EDGE_CURVE('',#8,#9,#12,.T.);\n\
        #16 = EDGE_CURVE('',#9,#7,#13,.T.);\n\
        #17 = ORIENTED_EDGE('',*,*,#14,.T.);\n\
        #18 = ORIENTED_EDGE('',*,*,#15,.T.);\n\
        #19 = ORIENTED_EDGE('',*,*,#16,.T.);\n\
        #20 = EDGE_LOOP('',(#17,#18,#19));\n\
        #21 = FACE_OUTER_BOUND('',#20,.T.);\n\
        #22 = ADVANCED_FACE('',(#21),#6,.T.);\n\
        #23 = CLOSED_SHELL('',(#22));\n\
        #24 = SI_UNIT(.MILLI.,.METRE.);\n\
        ENDSEC;\n\
        END-ISO-10303-21;\n";

    #[test]
    fn entities_parse_with_their_arguments() {
        let file = parse(MINIMAL).unwrap();
        assert_eq!(file.entities.len(), 24);

        let point = file.get(2).unwrap();
        assert_eq!(point.kind, "CARTESIAN_POINT");
        assert_eq!(file.point(2), Some(Vec3::new(10.0, 0.0, 0.0)));

        let edge = file.get(14).unwrap();
        assert_eq!(edge.kind, "EDGE_CURVE");
        assert_eq!(edge.arg(1).and_then(Arg::as_ref), Some(7));
        assert_eq!(edge.arg(4), Some(&Arg::Enum("T".into())));
    }

    #[test]
    fn omitted_and_derived_arguments_are_distinguished() {
        let file = parse(MINIMAL).unwrap();
        let placement = file.get(5).unwrap();
        assert_eq!(placement.arg(3), Some(&Arg::Null));

        let oriented = file.get(17).unwrap();
        assert_eq!(oriented.arg(1), Some(&Arg::Derived));
    }

    #[test]
    fn the_declared_unit_is_recovered() {
        assert_eq!(
            parse(MINIMAL).unwrap().length_unit(),
            LengthUnit::Millimetre
        );

        let metres = MINIMAL.replace("SI_UNIT(.MILLI.,.METRE.)", "SI_UNIT($,.METRE.)");
        assert_eq!(parse(&metres).unwrap().length_unit(), LengthUnit::Metre);

        let inches = MINIMAL.replace(
            "#24 = SI_UNIT(.MILLI.,.METRE.);",
            "#24 = CONVERSION_BASED_UNIT('inch',#25);",
        );
        assert_eq!(parse(&inches).unwrap().length_unit(), LengthUnit::Inch);
    }

    #[test]
    fn a_file_with_no_unit_is_left_unscaled_rather_than_guessed() {
        let none = MINIMAL.replace("#24 = SI_UNIT(.MILLI.,.METRE.);", "");
        let doc = StepImporter
            .read(none.as_bytes(), &ImportContext::default())
            .unwrap();
        assert_eq!(doc.frame.unit, LengthUnit::Unitless);
        assert!(
            doc.provenance.iter().any(|e| e.detail.contains("unscaled")),
            "the omission must be on the record"
        );
    }

    #[test]
    fn analytic_surfaces_are_preserved_as_analytic() {
        let file = parse(MINIMAL).unwrap();
        let brep = read_brep(&file, "test".into());

        assert_eq!(brep.surfaces.len(), 1);
        assert!(matches!(brep.surfaces[0], Surface::Plane { .. }));
        assert_eq!(brep.analytic_face_count(), 1);
        assert_eq!(brep.edges.len(), 3);
        assert_eq!(brep.vertices.len(), 3);
        brep.validate().unwrap();
        assert_eq!(brep.shells.len(), 1);
        assert!(brep.shells[0].closed);
    }

    #[test]
    fn the_header_is_carried_into_metadata() {
        let doc = StepImporter
            .read(MINIMAL.as_bytes(), &ImportContext::default())
            .unwrap();
        assert_eq!(
            doc.metadata.get("file_name").map(String::as_str),
            Some("bracket.step")
        );
    }

    #[test]
    fn a_file_without_the_iso_marker_is_rejected() {
        let err = parse("DATA;\n#1 = CARTESIAN_POINT('',(0.,0.,0.));\n").unwrap_err();
        assert!(err.to_string().contains("ISO-10303-21"), "{err}");
    }

    #[test]
    fn comments_and_escaped_quotes_are_handled() {
        let text = "ISO-10303-21;\nDATA;\n\
                    /* a comment (with parens) */\n\
                    #1 = PRODUCT('O''Brien bracket','',(''),$);\n\
                    ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse(text).unwrap();
        assert_eq!(file.get(1).unwrap().name(), "O'Brien bracket");
    }

    #[test]
    fn a_faceted_brep_becomes_a_mesh() {
        let text = "ISO-10303-21;\nDATA;\n\
            #1 = CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2 = CARTESIAN_POINT('',(1.,0.,0.));\n\
            #3 = CARTESIAN_POINT('',(0.,1.,0.));\n\
            #4 = POLY_LOOP('',(#1,#2,#3));\n\
            #5 = FACE_OUTER_BOUND('',#4,.T.);\n\
            #6 = FACE_SURFACE('',(#5),$,.T.);\n\
            #7 = CLOSED_SHELL('',(#6));\n\
            #8 = FACETED_BREP('part',#7);\n\
            ENDSEC;\nEND-ISO-10303-21;\n";

        let doc = StepImporter
            .read(text.as_bytes(), &ImportContext::default())
            .unwrap();
        assert_eq!(doc.meshes.len(), 1);
        assert_eq!(doc.meshes[0].num_faces(), 1);
        assert!((doc.meshes[0].surface_area() - 0.5).abs() < 1e-12);
    }

    #[test]
    fn a_faceted_round_trip_preserves_the_geometry() {
        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        doc.add_mesh_node(
            iron_geom::primitives::box_mesh::<f64>(Vec3::splat(10.0)),
            None,
        )
        .unwrap();

        let bytes = StepExporter.write(&doc, &ExportContext::default()).unwrap();
        assert!(bytes.starts_with(b"ISO-10303-21;"));

        let back = StepImporter
            .read(&bytes, &ImportContext::default())
            .unwrap();
        assert_eq!(back.meshes[0].num_faces(), 12);
        assert!((back.meshes[0].surface_area() - 600.0).abs() < 1e-6);
        assert_eq!(back.frame.unit, LengthUnit::Millimetre, "the unit survives");
    }

    #[test]
    fn exporting_a_document_with_no_meshes_is_refused_with_a_reason() {
        let doc = Document::<f64>::default();
        let err = StepExporter
            .write(&doc, &ExportContext::default())
            .unwrap_err();
        assert!(err.to_string().contains("no mesh geometry"), "{err}");
    }

    /// Wrap entity lines in a minimal Part 21 file.
    fn wrap(data: &str) -> String {
        format!("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n{data}\nENDSEC;\nEND-ISO-10303-21;\n")
    }

    /// `#1=X(` followed by 200,000 `(` overflowed the stack — an abort, not a
    /// panic — because `parse_list` recursed once per parenthesis. Runs on a
    /// default test-thread stack, so a regression kills the test process.
    #[test]
    fn deeply_nested_lists_are_an_error_not_a_stack_overflow() {
        let text = wrap(&format!("#1=X({}", "(".repeat(200_000)));
        let err = parse(&text).unwrap_err();
        assert!(err.to_string().contains("nest"), "{err}");

        // Realistic nesting is untouched.
        let ok = wrap(&format!("#1=X({}1.0{});", "(".repeat(10), ")".repeat(10)));
        assert!(parse(&ok).is_ok());
    }

    /// N FACETED_BREPs naming one shell of M faces rebuilt N x M faces (a
    /// 208 KB file made 9,003,000 faces). Identical solids now share one mesh.
    #[test]
    fn faceted_breps_sharing_a_shell_build_it_once() {
        let (n, m) = (300usize, 300usize);
        let mut data = String::from(
            "#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
             #3=CARTESIAN_POINT('',(0.,1.,0.));\n#4=POLY_LOOP('',(#1,#2,#3));\n\
             #5=FACE_OUTER_BOUND('',#4,.T.);\n",
        );
        let faces: Vec<String> = (0..m).map(|k| format!("#{}", 100 + k)).collect();
        for k in 0..m {
            data.push_str(&format!("#{}=FACE_SURFACE('',(#5),$,.T.);\n", 100 + k));
        }
        data.push_str(&format!("#1000=CLOSED_SHELL('',({}));\n", faces.join(",")));
        for k in 0..n {
            data.push_str(&format!("#{}=FACETED_BREP('',#1000);\n", 2000 + k));
        }
        let doc = StepImporter
            .read(wrap(&data).as_bytes(), &ImportContext::default())
            .unwrap();
        let total: usize = doc.meshes.iter().map(|m| m.num_faces()).sum();
        assert_eq!(total, m, "work must be bounded by the input, not N x M");
        assert_eq!(doc.meshes.len(), 1);
    }

    /// `#9=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));` — how
    /// exporters really write units — was not seen, so the file read as unitless.
    #[test]
    fn a_complex_instance_unit_is_found() {
        let file = parse(&wrap(
            "#9=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));",
        ))
        .unwrap();
        assert_eq!(file.length_unit(), LengthUnit::Millimetre);
    }

    /// The first SI_UNIT in the file was taken, even when the file's
    /// GLOBAL_UNIT_ASSIGNED_CONTEXT names another as its length unit.
    #[test]
    fn the_unit_is_the_one_the_context_references() {
        let file = parse(&wrap(
            "#1=(NAMED_UNIT(*)SI_UNIT(.CENTI.,.METRE.)LENGTH_UNIT());\n\
             #2=(NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.)LENGTH_UNIT());\n\
             #3=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));\n\
             #4=(GEOMETRIC_REPRESENTATION_CONTEXT(3)\n\
             GLOBAL_UNIT_ASSIGNED_CONTEXT((#2,#3))REPRESENTATION_CONTEXT('a','3D'));",
        ))
        .unwrap();
        assert_eq!(file.length_unit(), LengthUnit::Millimetre);
    }

    /// `contains("METRE")` took SQUARE_METRE for the length unit.
    #[test]
    fn an_area_unit_is_not_a_length_unit() {
        let file = parse(&wrap(
            "#1=SI_UNIT($,.SQUARE_METRE.);\n\
             #2=SI_UNIT(.MILLI.,.METRE.);",
        ))
        .unwrap();
        assert_eq!(file.length_unit(), LengthUnit::Millimetre);

        let only_area = parse(&wrap("#1=SI_UNIT($,.SQUARE_METRE.);")).unwrap();
        assert_eq!(only_area.length_unit(), LengthUnit::Unitless);
    }

    /// The exporter wrote `SI_UNIT($,.METRE.)` for inch, foot and micrometre
    /// documents without converting coordinates, mislabelling them as metres.
    #[test]
    fn every_unit_the_exporter_writes_reads_back_the_same() {
        for unit in [
            LengthUnit::Kilometre,
            LengthUnit::Metre,
            LengthUnit::Centimetre,
            LengthUnit::Millimetre,
            LengthUnit::Micrometre,
            LengthUnit::Nanometre,
            LengthUnit::Inch,
            LengthUnit::Foot,
            LengthUnit::Yard,
            LengthUnit::Mile,
            LengthUnit::Mil,
        ] {
            let mut doc = Document::new(CoordinateFrame::CAD_MM.with_unit(unit));
            doc.add_mesh_node(
                iron_geom::primitives::box_mesh::<f64>(Vec3::splat(10.0)),
                None,
            )
            .unwrap();
            let bytes = StepExporter.write(&doc, &ExportContext::default()).unwrap();
            let back = StepImporter
                .read(&bytes, &ImportContext::default())
                .unwrap();
            assert_eq!(back.frame.unit, unit, "{unit:?}");
            assert!((back.meshes[0].surface_area() - 600.0).abs() < 1e-6);
        }
    }

    /// A name containing `'` was written unescaped, ending the string early and
    /// corrupting the file; a backslash must be doubled as well.
    #[test]
    fn names_with_quotes_and_backslashes_survive_a_round_trip() {
        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        doc.add_mesh_node(
            iron_geom::primitives::box_mesh::<f64>(Vec3::splat(1.0)),
            None,
        )
        .unwrap();
        let context = ExportContext {
            name: Some("O'Brien\\bracket".to_string()),
            ..ExportContext::default()
        };
        let bytes = StepExporter.write(&doc, &context).unwrap();
        let file = parse(&String::from_utf8(bytes).unwrap()).unwrap();
        assert_eq!(
            file.header.get("FILE_NAME").map(String::as_str),
            Some("O'Brien\\bracket")
        );
        let brep = file.of_kind("FACETED_BREP").next().unwrap();
        assert_eq!(brep.name(), "O'Brien\\bracket");
        assert!(
            file.length_unit().is_known(),
            "the rest of the file still parses"
        );
    }

    /// `/* comments */` inside an argument list broke the list; only comments
    /// between statements were skipped.
    #[test]
    fn comments_inside_argument_lists_are_skipped() {
        let file = parse(&wrap(
            "#1=CARTESIAN_POINT(/* name */'',(0.,/* y, with comma) */1.,2.)/* tail */);",
        ))
        .unwrap();
        assert_eq!(file.point(1), Some(Vec3::new(0.0, 1.0, 2.0)));
    }
}
