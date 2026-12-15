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
//! evaluate trimmed NURBS or perform booleans; see [`igc_geom::brep`] for why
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
//! [`Brep`]: igc_geom::Brep

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use igc_core::{CoordinateFrame, IronError, LengthUnit, Location, Result, Vec3};
use igc_geom::brep::{Brep, BrepEdge, Curve, EdgeUse, Face, Loop, Shell, Solid, Surface};
use igc_geom::nurbs::{KnotVector, NurbsCurve, NurbsSurface};
use igc_geom::{Document, GeometryRef, Material, Mesh, Node};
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
    /// `LENGTH_MEASURE(1.5)` — a value with the name of its type, where the type
    /// alone does not say which one it is, as in a `CURVE_STYLE`'s width.
    Typed(String, Box<Arg>),
}

impl Arg {
    pub fn as_ref(&self) -> Option<u64> {
        match self {
            Self::Ref(id) => Some(*id),
            _ => None,
        }
    }

    /// The number, including one a typed value such as `LENGTH_MEASURE(1.5)` holds.
    pub fn as_number(&self) -> Option<f64> {
        match self {
            Self::Number(v) => Some(*v),
            Self::Typed(_, value) => value.as_number(),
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

/// Where a keyword starting at `at` ends: letters, digits and underscores.
fn keyword_end(bytes: &[u8], at: usize) -> usize {
    let mut end = at;
    while end < bytes.len() && (bytes[end].is_ascii_alphanumeric() || bytes[end] == b'_') {
        end += 1;
    }
    end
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
            // A typed value, `LENGTH_MEASURE(1.5)`: a keyword and one parameter in
            // brackets. Read as a token, its `)` would close the list it is in and
            // drop every argument after it.
            b'A'..=b'Z' | b'a'..=b'z'
                if {
                    let end = keyword_end(bytes, cursor);
                    bytes.get(skip_trivia(bytes, end)) == Some(&b'(')
                } =>
            {
                let end = keyword_end(bytes, cursor);
                let name = text[cursor..end].to_string();
                let (mut inner, next) = parse_list(text, skip_trivia(bytes, end), depth + 1)?;
                let value = if inner.len() == 1 {
                    inner.remove(0)
                } else {
                    Arg::List(inner)
                };
                out.push(Arg::Typed(name, Box::new(value)));
                cursor = next;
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
        let mut paint = Paint::read(&file, document.materials.len() as u32);
        let (faceted, duplicates) = read_faceted_breps(&file);
        // Which scene node each coloured mesh got, and the material it is to have.
        let mut coloured: Vec<(usize, u32)> = Vec::new();
        for (solid, mut mesh) in faceted {
            mesh.name = context.object_name();
            mesh.validate()?;
            document.add_mesh_node(mesh, None)?;
            if let Some(colour) = paint.solid.get(&solid).copied() {
                coloured.push((document.scene.nodes.len() - 1, paint.material(colour)));
            }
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

        // A file with a product structure puts each body where its assembly says,
        // and one of several separate products keeps each as a named node; one
        // with neither is a single B-rep at the origin. Faces that no solid of the
        // structure owns are still read, so nothing a file contains is dropped.
        let structure = ProductStructure::scan(&file);
        let covered = match structure.plan() {
            Some(plan) => emit_assembly(&file, &structure, &plan, &mut document, &mut paint)?,
            None => Default::default(),
        };
        let (mut faces, mut shells) = all_faces_and_shells(&file);
        faces.retain(|f| !covered.contains(f));
        shells.retain(|s| {
            file.get(*s)
                .and_then(|e| e.arg(1))
                .is_some_and(|l| l.refs().iter().any(|f| !covered.contains(f)))
        });
        let brep = read_brep_of(
            &file,
            context.object_name(),
            &faces,
            &shells,
            Some(&mut paint),
        );
        let statistics = brep.statistics();
        if statistics.faces > 0 {
            brep.validate()?;
            let id = document.add_brep(brep);
            let mut node = Node::new(context.object_name());
            node.geometry.push(GeometryRef::Brep(id));
            document.scene.add(node, None)?;
        }

        let made = paint.table.len();
        let ids = paint.flush(&mut document);
        for (node, material) in coloured {
            document.scene.nodes[node].material = ids.get(material as usize).copied();
        }
        if made > 0 {
            document.record(
                "import_step",
                format!("{made} colour(s) read from the file's presentation styles"),
            );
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
fn read_faceted_breps(file: &StepFile) -> (Vec<(u64, Mesh<f64>)>, usize) {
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
        out.push((
            solid.id,
            if sizes.iter().all(|s| *s == 3) {
                Mesh::from_triangles(positions, indices)
            } else {
                Mesh::from_polygons(positions, indices, &sizes)
            },
        ));
    }
    (out, duplicates)
}

/// Every `ADVANCED_FACE` and `FACE_SURFACE` of the file, and every shell.
fn all_faces_and_shells(file: &StepFile) -> (Vec<u64>, Vec<u64>) {
    let faces = file
        .entities
        .values()
        .filter(|e| e.kind == "ADVANCED_FACE" || e.kind == "FACE_SURFACE")
        .map(|e| e.id)
        .collect();
    let shells = file
        .entities
        .values()
        .filter(|e| e.kind == "CLOSED_SHELL" || e.kind == "OPEN_SHELL")
        .map(|e| e.id)
        .collect();
    (faces, shells)
}

/// Build a B-rep from the given `ADVANCED_FACE`s and the shells that gather them.
///
/// Vertices, edges, loops and surfaces are created when a face first needs them,
/// so a model made of several bodies does not drag every body's topology into each.
fn read_brep_of(
    file: &StepFile,
    name: String,
    faces: &[u64],
    shells: &[u64],
    paint: Option<&mut Paint>,
) -> Brep<f64> {
    let mut b = BrepBuilder {
        file,
        paint,
        brep: Brep::new().with_name(name),
        vertex_of: BTreeMap::new(),
        edge_of: BTreeMap::new(),
        surface_of: BTreeMap::new(),
        loop_of: BTreeMap::new(),
        face_of: BTreeMap::new(),
    };
    for face in faces {
        b.face(*face);
    }
    for shell_id in shells {
        let Some(entity) = file.get(*shell_id) else {
            continue;
        };
        let closed = entity.kind == "CLOSED_SHELL";
        let in_shell: Vec<u32> = entity
            .arg(1)
            .map(Arg::refs)
            .unwrap_or_default()
            .iter()
            .filter_map(|f| b.face_of.get(f).copied())
            .collect();
        if in_shell.is_empty() {
            continue;
        }
        b.brep.shells.push(Shell {
            faces: in_shell,
            closed,
        });
        if closed {
            b.brep.solids.push(Solid {
                outer_shell: (b.brep.shells.len() - 1) as u32,
                voids: Vec::new(),
            });
        }
    }
    b.brep
}

struct BrepBuilder<'a> {
    file: &'a StepFile,
    paint: Option<&'a mut Paint>,
    brep: Brep<f64>,
    vertex_of: BTreeMap<u64, u32>,
    edge_of: BTreeMap<u64, Option<u32>>,
    surface_of: BTreeMap<u64, Option<u32>>,
    /// Keyed by the `EDGE_LOOP` and whether this use of it runs backwards.
    loop_of: BTreeMap<(u64, bool), Option<u32>>,
    face_of: BTreeMap<u64, u32>,
}

impl BrepBuilder<'_> {
    fn vertex(&mut self, id: u64) -> Option<u32> {
        if let Some(index) = self.vertex_of.get(&id) {
            return Some(*index);
        }
        let entity = self.file.get(id)?;
        let point_id = entity.arg(1).and_then(Arg::as_ref)?;
        let point = self.file.point(point_id)?;
        self.brep.vertices.push(point);
        let index = (self.brep.vertices.len() - 1) as u32;
        self.vertex_of.insert(id, index);
        Some(index)
    }

    /// An `EDGE_CURVE`, with its curve oriented the way the edge runs.
    ///
    /// `same_sense` says whether the edge runs the way its curve is parametrised.
    /// The model has no field for it, so it is built into the curve instead: a
    /// circle that the edge runs against has its axis reversed, so that going from
    /// the start vertex to the end vertex is always counter-clockwise about the
    /// stored axis, and a spline that the edge runs against is reversed.
    fn edge(&mut self, id: u64) -> Option<u32> {
        if let Some(e) = self.edge_of.get(&id) {
            return *e;
        }
        let made = self.make_edge(id);
        self.edge_of.insert(id, made);
        made
    }

    fn make_edge(&mut self, id: u64) -> Option<u32> {
        let file = self.file;
        let entity = file.expect(id, "EDGE_CURVE")?;
        let start_id = entity.arg(1).and_then(Arg::as_ref)?;
        let end_id = entity.arg(2).and_then(Arg::as_ref)?;
        let start = self.vertex(start_id)?;
        let end = self.vertex(end_id)?;
        let same_sense = !matches!(entity.arg(4), Some(Arg::Enum(e)) if e == "F");
        let ends = (
            self.brep.vertices[start as usize],
            self.brep.vertices[end as usize],
        );
        let curve = entity
            .arg(3)
            .and_then(Arg::as_ref)
            .and_then(|c| read_curve(file, c, ends, same_sense, 0));
        let curve_index = curve.map(|c| {
            self.brep.curves.push(c);
            (self.brep.curves.len() - 1) as u32
        });
        let material = match self.paint.as_deref_mut() {
            Some(paint) => paint.edge.get(&id).copied().map(|c| paint.material(c)),
            None => None,
        };
        self.brep.edges.push(BrepEdge {
            start,
            end,
            curve: curve_index,
            material,
        });
        Some((self.brep.edges.len() - 1) as u32)
    }

    /// The loop of an `EDGE_LOOP`, optionally run backwards.
    fn edge_loop(&mut self, id: u64, backwards: bool) -> Option<u32> {
        if let Some(l) = self.loop_of.get(&(id, backwards)) {
            return *l;
        }
        let made = self.make_loop(id, backwards);
        self.loop_of.insert((id, backwards), made);
        made
    }

    fn make_loop(&mut self, id: u64, backwards: bool) -> Option<u32> {
        let file = self.file;
        let entity = file.expect(id, "EDGE_LOOP")?;
        let mut uses = Vec::new();
        for oriented_id in entity.arg(1).map(Arg::refs).unwrap_or_default() {
            let Some(oriented) = file.expect(oriented_id, "ORIENTED_EDGE") else {
                continue;
            };
            let Some(edge_id) = oriented.arg(3).and_then(Arg::as_ref) else {
                continue;
            };
            let Some(edge) = self.edge(edge_id) else {
                continue;
            };
            let reversed = matches!(oriented.arg(4), Some(Arg::Enum(e)) if e == "F");
            uses.push(EdgeUse { edge, reversed });
        }
        if uses.is_empty() {
            return None;
        }
        if backwards {
            uses.reverse();
            for u in &mut uses {
                u.reversed = !u.reversed;
            }
        }
        self.brep.loops.push(Loop { edges: uses });
        Some((self.brep.loops.len() - 1) as u32)
    }

    fn surface(&mut self, id: u64) -> Option<u32> {
        if let Some(s) = self.surface_of.get(&id) {
            return *s;
        }
        let made = read_surface(self.file, id).map(|s| {
            self.brep.surfaces.push(s);
            (self.brep.surfaces.len() - 1) as u32
        });
        self.surface_of.insert(id, made);
        made
    }

    /// An `ADVANCED_FACE` (or `FACE_SURFACE`): `(name, bounds, geometry, same_sense)`.
    ///
    /// Each bound's orientation flag says whether its loop runs counter-clockwise
    /// as seen from outside the face (T) or the other way (F). When every bound
    /// states it, loops are stored in the outside-counter-clockwise direction and
    /// the face is marked `loops_oriented`; otherwise they are left as written and
    /// the tessellator infers which side the face is on.
    fn face(&mut self, id: u64) {
        if self.face_of.contains_key(&id) {
            return;
        }
        let file = self.file;
        let Some(entity) = file.get(id) else { return };
        let Some(surface_id) = entity.arg(2).and_then(Arg::as_ref) else {
            return;
        };
        let Some(surface) = self.surface(surface_id) else {
            return;
        };

        let bounds: Vec<&Entity> = entity
            .arg(1)
            .map(Arg::refs)
            .unwrap_or_default()
            .iter()
            .filter_map(|b| file.get(*b))
            .collect();
        let flag = |bound: &Entity| match bound.arg(2) {
            Some(Arg::Enum(e)) if e == "T" => Some(true),
            Some(Arg::Enum(e)) if e == "F" => Some(false),
            _ => None,
        };
        let oriented = !bounds.is_empty() && bounds.iter().all(|b| flag(b).is_some());

        let mut loops = Vec::new();
        for bound in &bounds {
            let Some(loop_id) = bound.arg(1).and_then(Arg::as_ref) else {
                continue;
            };
            let backwards = oriented && flag(bound) == Some(false);
            let Some(index) = self.edge_loop(loop_id, backwards) else {
                continue;
            };
            // FACE_OUTER_BOUND is the outer loop and must come first; the
            // ordering is what distinguishes a face from its own complement.
            if bound.kind == "FACE_OUTER_BOUND" {
                loops.insert(0, index);
            } else {
                loops.push(index);
            }
        }
        if loops.is_empty() {
            return;
        }

        let material = match self.paint.as_deref_mut() {
            Some(paint) => paint.face.get(&id).copied().map(|c| paint.material(c)),
            None => None,
        };
        self.brep.faces.push(Face {
            surface,
            loops,
            reversed: matches!(entity.arg(3), Some(Arg::Enum(e)) if e == "F"),
            material,
            loops_oriented: oriented,
        });
        self.face_of.insert(id, (self.brep.faces.len() - 1) as u32);
    }
}

/// An origin and the x, y, z directions of a coordinate frame.
type Frame = (Vec3<f64>, Vec3<f64>, Vec3<f64>, Vec3<f64>);

/// The frame of an `AXIS2_PLACEMENT_3D`.
fn axis_frame(file: &StepFile, id: u64) -> Option<Frame> {
    let entity = file.expect(id, "AXIS2_PLACEMENT_3D")?;
    let origin = entity
        .arg(1)
        .and_then(Arg::as_ref)
        .and_then(|r| file.point(r))?;
    let z = entity
        .arg(2)
        .and_then(Arg::as_ref)
        .and_then(|r| file.direction(r))
        .unwrap_or(Vec3::unit_z())
        .normalize_or(Vec3::unit_z());
    let reference = entity
        .arg(3)
        .and_then(Arg::as_ref)
        .and_then(|r| file.direction(r));
    let x = match reference {
        Some(r) => (r - z * r.dot(z)).normalize_or(z.any_perpendicular()),
        None => z.any_perpendicular(),
    };
    let y = z.cross(x);
    Some((origin, x, y, z))
}

/// A curve for an edge running from `ends.0` to `ends.1`, `same_sense` with the
/// curve's own parametrisation or against it. `None` for a curve kind this reader
/// does not know, which leaves the edge as a straight chord.
fn read_curve(
    file: &StepFile,
    id: u64,
    ends: (Vec3<f64>, Vec3<f64>),
    same_sense: bool,
    depth: usize,
) -> Option<Curve<f64>> {
    if depth > 4 {
        return None;
    }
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
            let direction = if same_sense { direction } else { -direction };
            Some(Curve::Line {
                start: origin,
                end: origin + direction,
            })
        }
        "CIRCLE" => {
            let (centre, _x, _y, axis) = entity
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|r| axis_frame(file, r))?;
            let radius = entity.arg(2).and_then(Arg::as_number)?;
            Some(circle_arc(centre, axis, radius, ends, same_sense))
        }
        "ELLIPSE" => {
            let (centre, x, y, _z) = entity
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|r| axis_frame(file, r))?;
            let a = entity.arg(2).and_then(Arg::as_number)?;
            let b = entity.arg(3).and_then(Arg::as_number)?;
            ellipse_arc(centre, x, y, a, b, ends, same_sense).map(Curve::Nurbs)
        }
        // A curve lying on a surface carries its 3-D curve in its second argument.
        "SURFACE_CURVE" | "SEAM_CURVE" | "INTERSECTION_CURVE" | "BOUNDED_SURFACE_CURVE" => {
            let inner = entity.arg(1).and_then(Arg::as_ref)?;
            read_curve(file, inner, ends, same_sense, depth + 1)
        }
        // `TRIMMED_CURVE(name, basis, trim_1, trim_2, sense_agreement, ...)`: the
        // vertices already trim it; the sense agreement composes with the edge's.
        "TRIMMED_CURVE" => {
            let basis = entity.arg(1).and_then(Arg::as_ref)?;
            let agrees = !matches!(entity.arg(4), Some(Arg::Enum(e)) if e == "F");
            read_curve(file, basis, ends, same_sense == agrees, depth + 1)
        }
        _ => {
            let mut c = read_bspline_curve(file, entity)?;
            if !same_sense {
                reverse_curve(&mut c);
            }
            Some(Curve::Nurbs(c))
        }
    }
}

/// A circular arc from `ends.0` to `ends.1`, counter-clockwise about the returned
/// axis, which is the circle's own when the edge runs with it and reversed when it
/// runs against it. `range` is the arc's start and end angle in the frame
/// `Curve::tessellate` uses (`any_perpendicular` of the axis), so the curve
/// tessellates to just the arc. A full circle spans a whole turn.
fn circle_arc(
    centre: Vec3<f64>,
    axis: Vec3<f64>,
    radius: f64,
    ends: (Vec3<f64>, Vec3<f64>),
    same_sense: bool,
) -> Curve<f64> {
    let n = axis.normalize_or(Vec3::unit_z());
    let n = if same_sense { n } else { -n };
    let u = n.any_perpendicular();
    let v = n.cross(u);
    let angle = |p: Vec3<f64>| {
        let d = p - centre;
        d.dot(v).atan2(d.dot(u))
    };
    let a0 = angle(ends.0);
    let full = (ends.1 - ends.0).length() <= 1e-9 * radius.abs().max(1e-12);
    let sweep = if full {
        std::f64::consts::TAU
    } else {
        (angle(ends.1) - a0).rem_euclid(std::f64::consts::TAU)
    };
    Curve::Circle {
        centre,
        axis: n,
        radius,
        range: (a0, a0 + sweep),
    }
}

/// An elliptical arc as a rational quadratic NURBS, from `ends.0` to `ends.1`.
/// The model has no ellipse, and this one is exact.
fn ellipse_arc(
    centre: Vec3<f64>,
    x: Vec3<f64>,
    y: Vec3<f64>,
    a: f64,
    b: f64,
    ends: (Vec3<f64>, Vec3<f64>),
    same_sense: bool,
) -> Option<NurbsCurve<f64>> {
    use std::f64::consts::{FRAC_PI_2, TAU};
    if !(a.is_finite() && b.is_finite()) || a <= 0.0 || b <= 0.0 {
        return None;
    }
    let y = if same_sense { y } else { -y };
    let point = |t: f64, k: f64| centre + (x * (a * t.cos()) + y * (b * t.sin())) * k;
    let angle = |p: Vec3<f64>| {
        let d = p - centre;
        (d.dot(y) / b).atan2(d.dot(x) / a)
    };
    let t0 = angle(ends.0);
    let full = (ends.1 - ends.0).length() <= 1e-9 * a.max(b);
    let sweep = if full {
        TAU
    } else {
        (angle(ends.1) - t0).rem_euclid(TAU)
    };
    let arcs = ((sweep / FRAC_PI_2).ceil() as usize).clamp(1, 4);
    let step = sweep / arcs as f64;
    let w = (step / 2.0).cos();
    let mut points = vec![point(t0, 1.0)];
    let mut weights = vec![1.0];
    for i in 0..arcs {
        let t = t0 + step * i as f64;
        points.push(point(t + step / 2.0, 1.0 / w));
        weights.push(w);
        points.push(point(t + step, 1.0));
        weights.push(1.0);
    }
    // Pin the ends to the vertices so a sampled arc meets its neighbours exactly.
    if !full {
        points[0] = ends.0;
        let last = points.len() - 1;
        points[last] = ends.1;
    }
    let mut knots = vec![0.0; 3];
    for i in 1..arcs {
        knots.extend([i as f64, i as f64]);
    }
    knots.extend(vec![arcs as f64; 3]);
    NurbsCurve::new(2, points, weights, KnotVector { values: knots }).ok()
}

/// Run a curve the other way.
fn reverse_curve(c: &mut NurbsCurve<f64>) {
    c.control_points.reverse();
    c.weights.reverse();
    let (lo, hi) = (
        c.knots.values.first().copied().unwrap_or(0.0),
        c.knots.values.last().copied().unwrap_or(0.0),
    );
    c.knots.values = c.knots.values.iter().rev().map(|k| lo + hi - k).collect();
}

/// The numbers of a list argument.
fn numbers(arg: Option<&Arg>) -> Vec<f64> {
    arg.and_then(Arg::as_list)
        .map(|l| l.iter().filter_map(Arg::as_number).collect())
        .unwrap_or_default()
}

/// The highest spline degree read. CAD systems stay far below it; the cap keeps a
/// declared degree from sizing a knot vector before validation can reject it.
const MAX_SPLINE_DEGREE: usize = 32;

/// Whether `degree` is one a spline with `count` control points can have.
fn degree_fits(degree: usize, count: usize) -> bool {
    (1..=MAX_SPLINE_DEGREE).contains(&degree) && degree < count
}

/// A knot vector from multiplicities and distinct knots, which must expand to
/// exactly `expected` knots. The total is checked before anything is allocated.
fn expand_knots(mults: &[f64], knots: &[f64], expected: usize) -> Option<Vec<f64>> {
    if mults.len() != knots.len() || mults.iter().any(|m| !(0.0..=64.0).contains(m)) {
        return None;
    }
    let total: usize = mults.iter().map(|m| *m as usize).sum();
    if total != expected {
        return None;
    }
    let mut out = Vec::with_capacity(total);
    for (m, k) in mults.iter().zip(knots) {
        out.extend(std::iter::repeat_n(*k, *m as usize));
    }
    Some(out)
}

/// The knots of a B-spline: given, or the uniform one its type name implies.
/// `None` when the degree does not fit the control points.
fn spline_knots(
    sub: &str,
    extra: &[Arg],
    offset: usize,
    count: usize,
    degree: usize,
) -> Option<Vec<f64>> {
    if !degree_fits(degree, count) {
        return None;
    }
    if sub.ends_with("WITH_KNOTS") {
        let mults = numbers(extra.get(offset));
        let knots = numbers(extra.get(offset + 1));
        expand_knots(&mults, &knots, count + degree + 1)
    } else if sub.starts_with("UNIFORM") {
        Some((0..count + degree + 1).map(|i| i as f64).collect())
    } else {
        // Bezier and quasi-uniform splines are clamped and evenly spaced.
        Some(KnotVector::<f64>::clamped_uniform(count, degree).values)
    }
}

/// The part of a B-spline entity named `kind`, with the arguments after its name:
/// the entity's own arguments when it is a simple instance of a type that carries
/// all of them, or the matching part of a complex instance.
fn spline_sub<'a>(e: &'a Entity, kinds: &[&'a str]) -> Option<(&'a str, &'a [Arg])> {
    for k in kinds {
        if let Some(args) = e.part(k) {
            return Some((k, args));
        }
    }
    None
}

const CURVE_SUBS: [&str; 4] = [
    "B_SPLINE_CURVE_WITH_KNOTS",
    "BEZIER_CURVE",
    "QUASI_UNIFORM_CURVE",
    "UNIFORM_CURVE",
];
const SURFACE_SUBS: [&str; 4] = [
    "B_SPLINE_SURFACE_WITH_KNOTS",
    "BEZIER_SURFACE",
    "QUASI_UNIFORM_SURFACE",
    "UNIFORM_SURFACE",
];

/// A `B_SPLINE_CURVE_WITH_KNOTS` (or Bezier, uniform or quasi-uniform spline),
/// rational when the entity is a complex instance that includes
/// `RATIONAL_B_SPLINE_CURVE`.
fn read_bspline_curve(file: &StepFile, e: &Entity) -> Option<NurbsCurve<f64>> {
    let (sub, extra) = spline_sub(e, &CURVE_SUBS)?;
    // Simple: (name, degree, points, form, closed, self_intersect, <knots>).
    // Complex: B_SPLINE_CURVE(degree, points, form, closed, self) plus the subtype
    // part, which carries only its own arguments.
    let (base, extra): (&[Arg], &[Arg]) = if e.parts.is_empty() {
        (e.args.get(1..6)?, e.args.get(6..)?)
    } else {
        (e.part("B_SPLINE_CURVE")?, extra)
    };
    let degree = base.first()?.as_number()? as usize;
    let refs = base.get(1)?.refs();
    if refs.is_empty() || refs.len() > 1_000_000 {
        return None;
    }
    let points: Vec<Vec3<f64>> = refs.iter().map(|r| file.point(*r)).collect::<Option<_>>()?;
    let knots = spline_knots(sub, extra, 0, points.len(), degree)?;
    let weights = match e.part("RATIONAL_B_SPLINE_CURVE") {
        Some(args) => numbers(args.first()),
        None => vec![1.0; points.len()],
    };
    NurbsCurve::new(degree, points, weights, KnotVector::new(knots).ok()?).ok()
}

/// A `B_SPLINE_SURFACE_WITH_KNOTS` (or Bezier, uniform or quasi-uniform patch),
/// rational when the entity is a complex instance that includes
/// `RATIONAL_B_SPLINE_SURFACE`.
fn read_bspline_surface(file: &StepFile, e: &Entity) -> Option<NurbsSurface<f64>> {
    let (sub, extra) = spline_sub(e, &SURFACE_SUBS)?;
    // Simple: (name, u_degree, v_degree, points, form, u_closed, v_closed, self, <knots>).
    let (base, extra): (&[Arg], &[Arg]) = if e.parts.is_empty() {
        (e.args.get(1..8)?, e.args.get(8..)?)
    } else {
        (e.part("B_SPLINE_SURFACE")?, extra)
    };
    let degree_u = base.first()?.as_number()? as usize;
    let degree_v = base.get(1)?.as_number()? as usize;
    let rows = base.get(2)?.as_list()?;
    let count_u = rows.len();
    let count_v = rows.first()?.as_list()?.len();
    if count_u == 0 || count_v == 0 || count_u.saturating_mul(count_v) > 1_000_000 {
        return None;
    }
    let mut points = Vec::with_capacity(count_u * count_v);
    for row in rows {
        let row = row.refs();
        if row.len() != count_v {
            return None;
        }
        for r in row {
            points.push(file.point(r)?);
        }
    }
    // WITH_KNOTS lists `u_multiplicities, v_multiplicities, u_knots, v_knots`.
    if !degree_fits(degree_u, count_u) || !degree_fits(degree_v, count_v) {
        return None;
    }
    let (knots_u, knots_v) = if sub.ends_with("WITH_KNOTS") {
        (
            expand_knots(
                &numbers(extra.first()),
                &numbers(extra.get(2)),
                count_u + degree_u + 1,
            )?,
            expand_knots(
                &numbers(extra.get(1)),
                &numbers(extra.get(3)),
                count_v + degree_v + 1,
            )?,
        )
    } else {
        (
            spline_knots(sub, extra, 0, count_u, degree_u)?,
            spline_knots(sub, extra, 0, count_v, degree_v)?,
        )
    };
    let weights = match e.part("RATIONAL_B_SPLINE_SURFACE") {
        Some(args) => {
            let rows = args.first()?.as_list()?;
            rows.iter()
                .flat_map(|r| numbers(Some(r)))
                .collect::<Vec<_>>()
        }
        None => vec![1.0; points.len()],
    };
    let surface = NurbsSurface {
        degree_u,
        degree_v,
        control_points: points,
        weights,
        count_u,
        count_v,
        knots_u: KnotVector::new(knots_u).ok()?,
        knots_v: KnotVector::new(knots_v).ok()?,
    };
    surface.validate().ok()?;
    Some(surface)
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
        _ => read_bspline_surface(file, entity).map(Surface::Nurbs),
    }
}

// ------------------------------------------------------------------------------------------------
// Assemblies
// ------------------------------------------------------------------------------------------------

/// A rigid placement: a rotation (given by rows) and a translation.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Placement {
    r: [[f64; 3]; 3],
    t: [f64; 3],
}

impl Placement {
    fn identity() -> Self {
        Self {
            r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: [0.0; 3],
        }
    }

    /// The placement that takes the axes of `frame` to the global ones: its columns
    /// are the frame's directions.
    fn from_frame(frame: Frame) -> Self {
        let (o, x, y, z) = frame;
        let col = |v: Vec3<f64>| [v.x(), v.y(), v.z()];
        let (cx, cy, cz) = (col(x), col(y), col(z));
        let r = std::array::from_fn(|i| [cx[i], cy[i], cz[i]]);
        Self { r, t: col(o) }
    }

    /// `self` applied after `inner`.
    fn after(&self, inner: &Self) -> Self {
        let r = std::array::from_fn(|i| {
            std::array::from_fn(|j| (0..3).map(|k| self.r[i][k] * inner.r[k][j]).sum())
        });
        let t = std::array::from_fn(|i| {
            self.t[i] + (0..3).map(|k| self.r[i][k] * inner.t[k]).sum::<f64>()
        });
        Self { r, t }
    }

    /// The inverse, taking the rotation to be orthonormal, as an axis placement's is.
    fn inverse(&self) -> Self {
        let r: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| self.r[j][i]));
        let t = std::array::from_fn(|i| -(0..3).map(|k| r[i][k] * self.t[k]).sum::<f64>());
        Self { r, t }
    }

    fn to_transform(self) -> igc_core::Transform<f64> {
        use igc_core::{Mat3, Mat4};
        let col = |j: usize| Vec3::new(self.r[0][j], self.r[1][j], self.r[2][j]);
        let linear = Mat3::from_columns(col(0), col(1), col(2));
        igc_core::Transform::from_mat4(&Mat4::from_linear_translation(
            linear,
            Vec3::new(self.t[0], self.t[1], self.t[2]),
        ))
    }
}

/// What a node of the product structure is made of.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Part {
    /// A `PRODUCT_DEFINITION`.
    Product(u64),
    /// A shape representation that no product owns, reached through a `MAPPED_ITEM`.
    Shape(u64),
}

#[derive(Debug, Clone)]
struct Child {
    part: Part,
    name: String,
    /// The `NEXT_ASSEMBLY_USAGE_OCCURRENCE` it came from, if it did.
    usage: Option<u64>,
    /// Child coordinates to parent coordinates.
    place: Placement,
}

/// The product structure of a STEP file.
struct ProductStructure<'a> {
    file: &'a StepFile,
    /// Shape representations of each product definition.
    shapes: BTreeMap<u64, Vec<u64>>,
    owner: BTreeMap<u64, u64>,
    /// Representations related without a transformation: the same shape.
    same: BTreeMap<u64, Vec<u64>>,
    usages: BTreeMap<u64, Vec<Child>>,
    used: std::collections::BTreeSet<u64>,
}

/// One node to create: a placed product with the solids it carries itself.
struct PlannedNode {
    name: String,
    place: Placement,
    parent: Option<usize>,
    /// Index into [`Plan::shapes`], when the product carries solids.
    shape: Option<usize>,
}

/// The product tree to create. Each distinct set of solids is listed once, however
/// many nodes place it, so a heavily instanced part costs one entry.
#[derive(Default)]
struct Plan {
    nodes: Vec<PlannedNode>,
    shapes: Vec<Vec<u64>>,
    /// Whether the node or depth cap cut part of the tree off.
    truncated: bool,
    /// Whether a product was found inside itself, and that use skipped.
    cyclic: bool,
}

/// What [`ProductStructure::plan_node`] works out once per part.
#[derive(Default)]
struct PlanMemo {
    parts: BTreeMap<Part, (Option<usize>, std::rc::Rc<[Child]>)>,
    shape_index: BTreeMap<Vec<u64>, usize>,
}

const MAX_ASSEMBLY_NODES: usize = 100_000;
const MAX_ASSEMBLY_DEPTH: usize = 64;

impl<'a> ProductStructure<'a> {
    fn scan(file: &'a StepFile) -> Self {
        let mut s = Self {
            file,
            shapes: BTreeMap::new(),
            owner: BTreeMap::new(),
            same: BTreeMap::new(),
            usages: BTreeMap::new(),
            used: Default::default(),
        };
        for e in file.entities.values() {
            match e.kind.as_str() {
                // SHAPE_DEFINITION_REPRESENTATION(definition, used_representation)
                "SHAPE_DEFINITION_REPRESENTATION" => {
                    let (Some(def), Some(rep)) = (
                        e.arg(0).and_then(Arg::as_ref),
                        e.arg(1).and_then(Arg::as_ref),
                    ) else {
                        continue;
                    };
                    // PRODUCT_DEFINITION_SHAPE(name, description, definition)
                    let pd = file
                        .get(def)
                        .and_then(|d| d.arg(2))
                        .and_then(Arg::as_ref)
                        .filter(|p| file.expect(*p, "PRODUCT_DEFINITION").is_some());
                    if let Some(pd) = pd {
                        s.shapes.entry(pd).or_default().push(rep);
                        s.owner.entry(rep).or_insert(pd);
                    }
                }
                "NEXT_ASSEMBLY_USAGE_OCCURRENCE" => {
                    let (Some(parent), Some(child)) = (
                        e.arg(3).and_then(Arg::as_ref),
                        e.arg(4).and_then(Arg::as_ref),
                    ) else {
                        continue;
                    };
                    s.usages.entry(parent).or_default().push(Child {
                        part: Part::Product(child),
                        name: e.arg(1).and_then(Arg::as_text).unwrap_or("").to_string(),
                        usage: Some(e.id),
                        place: Placement::identity(),
                    });
                    s.used.insert(child);
                }
                _ => {}
            }
        }
        // Representations related by a plain relationship are the same shape.
        for e in file.entities.values() {
            if let Some((a, b, None)) = relationship(e) {
                s.same.entry(a).or_default().push(b);
                s.same.entry(b).or_default().push(a);
            }
        }
        // Where each usage sits in `usages`, so placements are found by lookup.
        let mut usage_at: BTreeMap<u64, (u64, usize)> = BTreeMap::new();
        for (parent, list) in &s.usages {
            for (i, c) in list.iter().enumerate() {
                if let Some(u) = c.usage {
                    usage_at.entry(u).or_insert((*parent, i));
                }
            }
        }
        // Each usage's placement, from the context-dependent representation.
        for e in file.of_kind("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION") {
            let (Some(rel), Some(pds)) = (
                e.arg(0).and_then(Arg::as_ref).and_then(|r| file.get(r)),
                e.arg(1).and_then(Arg::as_ref).and_then(|r| file.get(r)),
            ) else {
                continue;
            };
            let Some(usage) = pds.arg(2).and_then(Arg::as_ref) else {
                continue;
            };
            let Some((rep_1, rep_2, Some(operator))) = relationship(rel) else {
                continue;
            };
            let Some(t12) = item_transform(file, operator) else {
                continue;
            };
            // The transformation takes `rep_1` coordinates to `rep_2` coordinates.
            // Which of them is the component is read from the usage itself.
            let Some(&(parent, index)) = usage_at.get(&usage) else {
                continue;
            };
            let child_reps = match s.usages[&parent][index].part {
                Part::Product(pd) => s.reps_of(pd),
                Part::Shape(_) => Vec::new(),
            };
            let place = if child_reps.contains(&rep_2) && !child_reps.contains(&rep_1) {
                t12.inverse()
            } else {
                t12
            };
            if let Some(c) = s.usages.get_mut(&parent).and_then(|l| l.get_mut(index)) {
                c.place = place;
            }
        }
        s
    }

    /// The representations of a product definition, and those that are the same shape.
    fn reps_of(&self, pd: u64) -> Vec<u64> {
        let mut out: Vec<u64> = Vec::new();
        let mut stack: Vec<u64> = self.shapes.get(&pd).cloned().unwrap_or_default();
        while let Some(r) = stack.pop() {
            if out.contains(&r) || out.len() > 64 {
                continue;
            }
            out.push(r);
            stack.extend(self.same.get(&r).into_iter().flatten().copied());
        }
        out
    }

    fn reps_of_part(&self, part: Part) -> Vec<u64> {
        match part {
            Part::Product(pd) => self.reps_of(pd),
            Part::Shape(rep) => vec![rep],
        }
    }

    /// The solids a representation holds directly.
    fn solids_of(&self, reps: &[u64]) -> Vec<u64> {
        let mut out = Vec::new();
        let mut seen = std::collections::BTreeSet::new();
        for rep in reps {
            let items = self
                .file
                .get(*rep)
                .and_then(|r| r.arg(1))
                .map(Arg::refs)
                .unwrap_or_default();
            for item in items {
                if let Some(e) = self.file.get(item)
                    && matches!(
                        e.kind.as_str(),
                        "MANIFOLD_SOLID_BREP" | "BREP_WITH_VOIDS" | "SHELL_BASED_SURFACE_MODEL"
                    )
                    && seen.insert(item)
                {
                    out.push(item);
                }
            }
        }
        out
    }

    /// The instances a representation makes through `MAPPED_ITEM`s.
    fn mapped_children(&self, reps: &[u64]) -> Vec<Child> {
        let file = self.file;
        let mut out = Vec::new();
        for rep in reps {
            let items = file
                .get(*rep)
                .and_then(|r| r.arg(1))
                .map(Arg::refs)
                .unwrap_or_default();
            for item in items {
                let Some(e) = file.expect(item, "MAPPED_ITEM") else {
                    continue;
                };
                // MAPPED_ITEM(name, mapping_source, mapping_target);
                // REPRESENTATION_MAP(mapping_origin, mapped_representation).
                let Some(map) = e
                    .arg(1)
                    .and_then(Arg::as_ref)
                    .and_then(|m| file.expect(m, "REPRESENTATION_MAP"))
                else {
                    continue;
                };
                let (Some(origin), Some(mapped)) = (
                    map.arg(0)
                        .and_then(Arg::as_ref)
                        .and_then(|o| axis_frame(file, o)),
                    map.arg(1).and_then(Arg::as_ref),
                ) else {
                    continue;
                };
                let Some(target) = e
                    .arg(2)
                    .and_then(Arg::as_ref)
                    .and_then(|t| axis_frame(file, t))
                else {
                    continue;
                };
                let place =
                    Placement::from_frame(target).after(&Placement::from_frame(origin).inverse());
                let part = match self.owner.get(&mapped) {
                    Some(pd) => Part::Product(*pd),
                    None => Part::Shape(mapped),
                };
                out.push(Child {
                    part,
                    name: e.name().to_string(),
                    usage: None,
                    place,
                });
            }
        }
        out
    }

    /// The name of a product definition: its product's.
    fn product_name(&self, pd: u64) -> Option<String> {
        let file = self.file;
        let formation = file.get(pd)?.arg(2)?.as_ref()?;
        let product = file.get(formation)?.arg(2)?.as_ref()?;
        let e = file.expect(product, "PRODUCT")?;
        let name = e
            .arg(1)
            .and_then(Arg::as_text)
            .filter(|n| !n.is_empty())
            .or_else(|| e.arg(0).and_then(Arg::as_text))?;
        Some(name.to_string())
    }

    /// The nodes of the product tree, parents before children. `None` when the file
    /// has no assembly structure, or no solid in it.
    fn plan(&self) -> Option<Plan> {
        let roots: Vec<u64> = self
            .shapes
            .keys()
            .chain(self.usages.keys())
            .copied()
            .filter(|pd| !self.used.contains(pd))
            .collect::<std::collections::BTreeSet<u64>>()
            .into_iter()
            .collect();
        let mut plan = Plan::default();
        let mut memo = PlanMemo::default();
        for root in roots {
            let name = self.product_name(root).unwrap_or_else(|| "assembly".into());
            self.plan_node(
                Part::Product(root),
                name,
                Placement::identity(),
                None,
                &mut Vec::new(),
                &mut plan,
                &mut memo,
            );
        }
        let has_structure = plan.nodes.iter().any(|n| n.parent.is_some());
        let has_solids = plan.nodes.iter().any(|n| n.shape.is_some());
        // Several products with shapes and no assembly over them are parts side by
        // side, each kept as its own named node, as OCCT and F3D keep each label.
        // Only when no solid belongs to two of them, though: products sharing a
        // body would draw it twice where the single B-rep draws it once.
        let separate_parts = || {
            let roots: Vec<usize> = plan
                .nodes
                .iter()
                .filter(|n| n.parent.is_none())
                .filter_map(|n| n.shape)
                .collect();
            let mut solids = std::collections::BTreeSet::new();
            roots.len() > 1
                && roots
                    .iter()
                    .flat_map(|s| &plan.shapes[*s])
                    .all(|solid| solids.insert(*solid))
        };
        ((has_structure || separate_parts()) && has_solids).then_some(plan)
    }

    /// The shape and the children of a part, worked out on its first visit.
    fn part_info(
        &self,
        part: Part,
        memo: &mut PlanMemo,
        shapes: &mut Vec<Vec<u64>>,
    ) -> (Option<usize>, std::rc::Rc<[Child]>) {
        if let Some((shape, children)) = memo.parts.get(&part) {
            return (*shape, children.clone());
        }
        let reps = self.reps_of_part(part);
        let solids = self.solids_of(&reps);
        let shape = (!solids.is_empty()).then(|| match memo.shape_index.get(&solids) {
            Some(i) => *i,
            None => {
                memo.shape_index.insert(solids.clone(), shapes.len());
                shapes.push(solids);
                shapes.len() - 1
            }
        });
        // Usages say where components go; mapped items only when there are none.
        let mut children: Vec<Child> = match part {
            Part::Product(pd) => self.usages.get(&pd).cloned().unwrap_or_default(),
            Part::Shape(_) => Vec::new(),
        };
        if children.is_empty() {
            children = self.mapped_children(&reps);
        }
        let children: std::rc::Rc<[Child]> = children.into();
        memo.parts.insert(part, (shape, children.clone()));
        (shape, children)
    }

    #[allow(clippy::too_many_arguments)]
    fn plan_node(
        &self,
        part: Part,
        name: String,
        place: Placement,
        parent: Option<usize>,
        path: &mut Vec<Part>,
        plan: &mut Plan,
        memo: &mut PlanMemo,
    ) {
        if path.contains(&part) {
            plan.cyclic = true;
            return;
        }
        if path.len() >= MAX_ASSEMBLY_DEPTH || plan.nodes.len() >= MAX_ASSEMBLY_NODES {
            plan.truncated = true;
            return;
        }
        let (shape, children) = self.part_info(part, memo, &mut plan.shapes);
        let index = plan.nodes.len();
        plan.nodes.push(PlannedNode {
            name,
            place,
            parent,
            shape,
        });
        path.push(part);
        for child in children.iter() {
            if plan.nodes.len() >= MAX_ASSEMBLY_NODES {
                plan.truncated = true;
                break;
            }
            let name = match child.part {
                Part::Product(pd) => self
                    .product_name(pd)
                    .filter(|n| !n.is_empty())
                    .unwrap_or(child.name.clone()),
                Part::Shape(_) => child.name.clone(),
            };
            self.plan_node(child.part, name, child.place, Some(index), path, plan, memo);
        }
        path.pop();
    }

    /// The faces and shells under a set of solids.
    fn faces_and_shells(&self, solids: &[u64]) -> (Vec<u64>, Vec<u64>) {
        solid_faces_and_shells(self.file, solids)
    }
}

/// The faces and shells under a set of solids.
fn solid_faces_and_shells(file: &StepFile, solids: &[u64]) -> (Vec<u64>, Vec<u64>) {
    let mut shells: Vec<u64> = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    for s in solids {
        let Some(e) = file.get(*s) else { continue };
        let mut found: Vec<u64> = Vec::new();
        match e.kind.as_str() {
            "MANIFOLD_SOLID_BREP" => found.extend(e.arg(1).and_then(Arg::as_ref)),
            "BREP_WITH_VOIDS" => {
                found.extend(e.arg(1).and_then(Arg::as_ref));
                for v in e.arg(2).map(Arg::refs).unwrap_or_default() {
                    // ORIENTED_CLOSED_SHELL(name, *, closed_shell_element, orientation)
                    match file.get(v) {
                        Some(o) if o.kind == "ORIENTED_CLOSED_SHELL" => {
                            found.extend(o.arg(2).and_then(Arg::as_ref))
                        }
                        _ => found.push(v),
                    }
                }
            }
            _ => found.extend(e.arg(1).map(Arg::refs).unwrap_or_default()),
        }
        shells.extend(found.into_iter().filter(|sh| seen.insert(*sh)));
    }
    let mut faces = Vec::new();
    for sh in &shells {
        if let Some(e) = file.get(*sh) {
            faces.extend(e.arg(1).map(Arg::refs).unwrap_or_default());
        }
    }
    (faces, shells)
}

/// `(rep_1, rep_2, transformation)` of a representation relationship, in either its
/// simple or its complex form.
fn relationship(e: &Entity) -> Option<(u64, u64, Option<u64>)> {
    let transform_part = e.part("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION");
    // REPRESENTATION_RELATIONSHIP(name, description, rep_1, rep_2).
    let base = e
        .part("REPRESENTATION_RELATIONSHIP")
        .or_else(|| {
            e.part("SHAPE_REPRESENTATION_RELATIONSHIP")
                .filter(|a| a.len() >= 4)
        })
        .or_else(|| transform_part.filter(|a| a.len() >= 5))?;
    let a = base.get(2).and_then(Arg::as_ref)?;
    let b = base.get(3).and_then(Arg::as_ref)?;
    let operator = match transform_part {
        // The simple form lists its own arguments after the inherited four.
        Some(args) if args.len() >= 5 => args.get(4).and_then(Arg::as_ref),
        Some(args) => args.first().and_then(Arg::as_ref),
        None => None,
    };
    Some((a, b, operator))
}

/// The transformation of an `ITEM_DEFINED_TRANSFORMATION`: it takes coordinates in
/// the first item's axes to coordinates in the second's.
fn item_transform(file: &StepFile, id: u64) -> Option<Placement> {
    let e = file.expect(id, "ITEM_DEFINED_TRANSFORMATION")?;
    let first = e
        .arg(2)
        .and_then(Arg::as_ref)
        .and_then(|r| axis_frame(file, r))?;
    let second = e
        .arg(3)
        .and_then(Arg::as_ref)
        .and_then(|r| axis_frame(file, r))?;
    Some(Placement::from_frame(second).after(&Placement::from_frame(first).inverse()))
}

/// Create the scene nodes and B-reps of a planned assembly. Returns the face ids
/// that went into a B-rep, so that anything left over can still be added.
fn emit_assembly(
    file: &StepFile,
    structure: &ProductStructure,
    plan: &Plan,
    document: &mut Document<f64>,
    paint: &mut Paint,
) -> Result<std::collections::BTreeSet<u64>> {
    let mut covered = std::collections::BTreeSet::new();
    let mut made: Vec<Option<igc_core::EntityId>> = vec![None; plan.shapes.len()];
    let mut index_of: Vec<usize> = Vec::with_capacity(plan.nodes.len());
    let mut summary = Vec::new();
    for p in &plan.nodes {
        let mut node = Node::new(p.name.clone());
        node.transform = p.place.to_transform();
        if let Some(shape) = p.shape {
            let brep_id = match made[shape] {
                Some(id) => id,
                None => {
                    let (faces, shells) = structure.faces_and_shells(&plan.shapes[shape]);
                    covered.extend(faces.iter().copied());
                    let brep = read_brep_of(file, p.name.clone(), &faces, &shells, Some(paint));
                    brep.validate()?;
                    summary.push(brep.statistics().summary());
                    let id = document.add_brep(brep);
                    made[shape] = Some(id);
                    id
                }
            };
            node.geometry.push(GeometryRef::Brep(brep_id));
        }
        let parent = p.parent.map(|i| index_of[i]);
        index_of.push(document.scene.add(node, parent)?);
    }
    document.record(
        "import_step",
        format!(
            "assembly of {} placed nodes; {}",
            plan.nodes.len(),
            summary.join("; ")
        ),
    );
    if plan.truncated {
        document.record(
            "import_step",
            format!(
                "warning: the assembly tree was cut off at {MAX_ASSEMBLY_NODES} nodes or \
                 {MAX_ASSEMBLY_DEPTH} levels; components past that are not placed"
            ),
        );
    }
    if plan.cyclic {
        document.record(
            "import_step",
            "warning: a product is used inside itself; that use was skipped".to_string(),
        );
    }
    Ok(covered)
}

// ------------------------------------------------------------------------------------------------
// Colours
// ------------------------------------------------------------------------------------------------

/// A colour as a STEP file states it: sRGB, with alpha.
type Rgba = [f32; 4];

/// The colours of a STEP file, worked out per face, and the materials they become.
///
/// A `STYLED_ITEM` (or `OVER_RIDING_STYLED_ITEM`) names an item and the colour it is
/// drawn in, through `PRESENTATION_STYLE_ASSIGNMENT` > `SURFACE_STYLE_USAGE` >
/// `SURFACE_SIDE_STYLE` > `SURFACE_STYLE_FILL_AREA` > `FILL_AREA_STYLE` >
/// `FILL_AREA_STYLE_COLOUR` > a colour. The item can be a face, a shell, a solid, or
/// a whole shape representation, and the most specific one wins: a face's own colour
/// beats its shell's, which beats its solid's, which beats the representation's.
///
/// Curves are coloured separately, by a `CURVE_STYLE` in the same style lists, and
/// the same way down to the edges: an edge's own colour, then its face's, its
/// shell's, its solid's and the representation's. That is what OCCT's XCAF and F3D
/// do with a shape's curve colour.
#[derive(Default)]
struct Paint {
    /// Colour of each `ADVANCED_FACE` / `FACE_SURFACE`.
    face: BTreeMap<u64, Rgba>,
    /// Curve colour of each `EDGE_CURVE`.
    edge: BTreeMap<u64, Rgba>,
    /// Colour of each solid (or the representation holding it), for the solids read
    /// as meshes, which have no faces of their own to carry one.
    solid: BTreeMap<u64, Rgba>,
    /// Where the document's material table starts.
    base: u32,
    /// The materials made so far, and which colour each is.
    table: Vec<Material>,
    made: BTreeMap<[u32; 4], usize>,
}

/// Solids: the items a styled item most often names.
const SOLID_KINDS: [&str; 4] = [
    "MANIFOLD_SOLID_BREP",
    "BREP_WITH_VOIDS",
    "SHELL_BASED_SURFACE_MODEL",
    "FACETED_BREP",
];

/// A colour name STEP allows for `DRAUGHTING_PRE_DEFINED_COLOUR`.
fn named_colour(name: &str) -> Option<[f32; 3]> {
    Some(match name.trim().to_ascii_lowercase().as_str() {
        "red" => [1.0, 0.0, 0.0],
        "green" => [0.0, 1.0, 0.0],
        "blue" => [0.0, 0.0, 1.0],
        "yellow" => [1.0, 1.0, 0.0],
        "magenta" => [1.0, 0.0, 1.0],
        "cyan" => [0.0, 1.0, 1.0],
        "black" => [0.0, 0.0, 0.0],
        "white" => [1.0, 1.0, 1.0],
        _ => return None,
    })
}

/// sRGB to linear, the convention of the document's materials.
fn srgb_to_linear(c: f32) -> f32 {
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

/// The colour a colour entity names.
fn colour_of(file: &StepFile, id: u64) -> Option<[f32; 3]> {
    let e = file.get(id)?;
    if let Some(args) = e.part("COLOUR_RGB") {
        let c = |i: usize| args.get(i).and_then(Arg::as_number);
        let (r, g, b) = (c(1)?, c(2)?, c(3)?);
        if [r, g, b].iter().all(|v| v.is_finite()) {
            return Some([r, g, b].map(|v| v.clamp(0.0, 1.0) as f32));
        }
        return None;
    }
    // DRAUGHTING_PRE_DEFINED_COLOUR(name) and PRE_DEFINED_COLOUR(name).
    let args = e
        .part("DRAUGHTING_PRE_DEFINED_COLOUR")
        .or_else(|| e.part("PRE_DEFINED_COLOUR"))?;
    named_colour(args.first().and_then(Arg::as_text)?)
}

/// The colour and the transparency one `SURFACE_SIDE_STYLE` element contributes.
fn side_style_element(file: &StepFile, id: u64) -> (Option<[f32; 3]>, Option<f64>) {
    let Some(e) = file.get(id) else {
        return (None, None);
    };
    let transparency = |id: u64| {
        file.expect(id, "SURFACE_STYLE_TRANSPARENT")
            .and_then(|t| t.arg(0))
            .and_then(Arg::as_number)
    };
    match e.kind.as_str() {
        // SURFACE_STYLE_FILL_AREA(fill_area) > FILL_AREA_STYLE(name, (colour styles)).
        "SURFACE_STYLE_FILL_AREA" => {
            let colour = e
                .arg(0)
                .and_then(Arg::as_ref)
                .and_then(|f| file.expect(f, "FILL_AREA_STYLE"))
                .and_then(|f| f.arg(1))
                .map(Arg::refs)
                .unwrap_or_default()
                .into_iter()
                .filter_map(|s| file.expect(s, "FILL_AREA_STYLE_COLOUR"))
                .find_map(|c| {
                    c.arg(1)
                        .and_then(Arg::as_ref)
                        .and_then(|c| colour_of(file, c))
                });
            (colour, None)
        }
        "SURFACE_STYLE_TRANSPARENT" => (None, transparency(id)),
        // SURFACE_STYLE_RENDERING(method, colour) and its _WITH_PROPERTIES form, whose
        // last argument lists properties among which may be a transparency.
        "SURFACE_STYLE_RENDERING" | "SURFACE_STYLE_RENDERING_WITH_PROPERTIES" => {
            let colour = e
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|c| colour_of(file, c));
            let t = e
                .arg(2)
                .map(Arg::refs)
                .unwrap_or_default()
                .into_iter()
                .find_map(transparency);
            (colour, t)
        }
        _ => (None, None),
    }
}

/// The colour a `STYLED_ITEM`'s style list gives its item, if any: the first
/// surface colour among its presentation style assignments. A style that applies
/// only to the back side of a surface counts only when no other does.
fn styled_colour(file: &StepFile, styles: &Arg) -> Option<Rgba> {
    let mut back: Option<Rgba> = None;
    for assignment in styles.refs() {
        // PRESENTATION_STYLE_ASSIGNMENT((styles)); BY_CONTEXT adds a context after it.
        let Some(a) = file.get(assignment) else {
            continue;
        };
        for usage in a.arg(0).map(Arg::refs).unwrap_or_default() {
            // SURFACE_STYLE_USAGE(side, style).
            let Some(u) = file.expect(usage, "SURFACE_STYLE_USAGE") else {
                continue;
            };
            let negative = matches!(u.arg(0), Some(Arg::Enum(s)) if s == "NEGATIVE");
            let Some(side) = u
                .arg(1)
                .and_then(Arg::as_ref)
                .and_then(|s| file.expect(s, "SURFACE_SIDE_STYLE"))
            else {
                continue;
            };
            // SURFACE_SIDE_STYLE(name, (elements)).
            let (mut colour, mut transparency) = (None, None);
            for element in side.arg(1).map(Arg::refs).unwrap_or_default() {
                let (c, t) = side_style_element(file, element);
                colour = colour.or(c);
                transparency = transparency.or(t);
            }
            let Some([r, g, b]) = colour else { continue };
            let alpha = transparency.map_or(1.0, |t| (1.0 - t).clamp(0.0, 1.0)) as f32;
            if negative {
                back = back.or(Some([r, g, b, alpha]));
            } else {
                return Some([r, g, b, alpha]);
            }
        }
    }
    back
}

/// The colour a `STYLED_ITEM`'s style list gives the curves of its item, if any:
/// the first `CURVE_STYLE` colour among its presentation style assignments.
fn styled_curve_colour(file: &StepFile, styles: &Arg) -> Option<Rgba> {
    for assignment in styles.refs() {
        let Some(a) = file.get(assignment) else {
            continue;
        };
        for style in a.arg(0).map(Arg::refs).unwrap_or_default() {
            // CURVE_STYLE(name, font, width, colour).
            let colour = file
                .expect(style, "CURVE_STYLE")
                .and_then(|c| c.arg(3))
                .and_then(Arg::as_ref)
                .and_then(|c| colour_of(file, c));
            if let Some([r, g, b]) = colour {
                return Some([r, g, b, 1.0]);
            }
        }
    }
    None
}

/// The `EDGE_CURVE`s bounding a face, through its bounds' `EDGE_LOOP`s.
fn edges_of_face(file: &StepFile, face: u64) -> Vec<u64> {
    let mut edges = Vec::new();
    let bounds = file
        .get(face)
        .and_then(|f| f.arg(1))
        .map(Arg::refs)
        .unwrap_or_default();
    for bound in bounds {
        // FACE_BOUND(name, loop, orientation), or FACE_OUTER_BOUND.
        let Some(edge_loop) = file
            .get(bound)
            .and_then(|b| b.arg(1))
            .and_then(Arg::as_ref)
            .and_then(|l| file.expect(l, "EDGE_LOOP"))
        else {
            continue;
        };
        for oriented in edge_loop.arg(1).map(Arg::refs).unwrap_or_default() {
            // ORIENTED_EDGE(name, *, *, edge, orientation).
            if let Some(edge) = file
                .expect(oriented, "ORIENTED_EDGE")
                .and_then(|o| o.arg(3))
                .and_then(Arg::as_ref)
            {
                edges.push(edge);
            }
        }
    }
    edges
}

/// Keep only the styled item that counts for each item: the last in file order,
/// with an overriding one after the plain ones of its rank.
fn last_style_per_item(styled: &mut Vec<(u8, bool, u64, Rgba)>) {
    // A stable sort keeps file order within a rank, so the last styled item
    // naming a target is the one that counts; the others are dropped here, so
    // that a thousand styles on one large target cost one expansion.
    styled.sort_by_key(|(rank, overriding, ..)| (*rank, *overriding));
    let mut seen = std::collections::BTreeSet::new();
    styled.reverse();
    styled.retain(|(_, _, item, _)| seen.insert(*item));
    styled.reverse();
}

/// The faces under an item that carries geometry: a face, a shell or a solid.
fn faces_under(file: &StepFile, id: u64) -> Vec<u64> {
    let Some(e) = file.get(id) else {
        return Vec::new();
    };
    match e.kind.as_str() {
        "ADVANCED_FACE" | "FACE_SURFACE" => vec![id],
        "CLOSED_SHELL" | "OPEN_SHELL" => e.arg(1).map(Arg::refs).unwrap_or_default(),
        k if SOLID_KINDS.contains(&k) => solid_faces_and_shells(file, &[id]).0,
        _ => Vec::new(),
    }
}

impl Paint {
    /// Read every styled item of the file.
    fn read(file: &StepFile, base: u32) -> Self {
        // (rank, overriding, item, colour): rank 0 for a representation, 1 for a
        // solid, 2 for a shell, 3 for a face. Applied in that order, with an
        // overriding styled item after the plain ones of its rank, so later writes
        // win.
        let mut styled: Vec<(u8, bool, u64, Rgba)> = Vec::new();
        // The same for curve colours, with rank 4 for an edge.
        let mut curves: Vec<(u8, bool, u64, Rgba)> = Vec::new();
        for e in file.entities.values() {
            let overriding = match e.kind.as_str() {
                "STYLED_ITEM" => false,
                "OVER_RIDING_STYLED_ITEM" => true,
                _ => continue,
            };
            // STYLED_ITEM(name, (styles), item).
            let (Some(styles), Some(mut item)) = (e.arg(1), e.arg(2).and_then(Arg::as_ref)) else {
                continue;
            };
            let Some(target) = file.get(item) else {
                continue;
            };
            let rank = match target.kind.as_str() {
                "EDGE_CURVE" => 4,
                // ORIENTED_EDGE(name, *, *, edge, orientation) stands for its edge.
                "ORIENTED_EDGE" => match target.arg(3).and_then(Arg::as_ref) {
                    Some(edge) => {
                        item = edge;
                        4
                    }
                    None => continue,
                },
                "ADVANCED_FACE" | "FACE_SURFACE" => 3,
                "CLOSED_SHELL" | "OPEN_SHELL" => 2,
                k if SOLID_KINDS.contains(&k) => 1,
                k if k.contains("REPRESENTATION") => 0,
                _ => continue,
            };
            if rank < 4
                && let Some(colour) = styled_colour(file, styles)
            {
                styled.push((rank, overriding, item, colour));
            }
            if let Some(colour) = styled_curve_colour(file, styles) {
                curves.push((rank, overriding, item, colour));
            }
        }
        last_style_per_item(&mut styled);
        last_style_per_item(&mut curves);

        let mut paint = Self {
            base,
            ..Self::default()
        };
        // Colours by level first; faces are found from them once, at the end.
        let mut shell: BTreeMap<u64, Rgba> = BTreeMap::new();
        let mut loose: BTreeMap<u64, Rgba> = BTreeMap::new();
        for (rank, _, item, colour) in styled {
            match rank {
                // A representation stands for the solids among its items.
                0 => {
                    let items = file
                        .get(item)
                        .and_then(|r| r.arg(1))
                        .map(Arg::refs)
                        .unwrap_or_default();
                    for item in items {
                        if file
                            .get(item)
                            .is_some_and(|e| SOLID_KINDS.contains(&e.kind.as_str()))
                        {
                            paint.solid.insert(item, colour);
                        } else {
                            // A shell or face listed directly: below everything.
                            loose.insert(item, colour);
                        }
                    }
                }
                1 => {
                    paint.solid.insert(item, colour);
                }
                2 => {
                    shell.insert(item, colour);
                }
                _ => {
                    paint.face.insert(item, colour);
                }
            }
        }
        // The most specific colour wins: a face's own, then its shell's, then its
        // solid's, then a representation's. Each shell and solid is expanded once.
        for (id, colour) in shell.iter().chain(&paint.solid).chain(&loose) {
            for face in faces_under(file, *id) {
                paint.face.entry(face).or_insert(*colour);
            }
        }

        // Curve colours, most specific first, each reaching only the edges nothing
        // more specific has coloured. Within a rank, items go in entity order, so
        // an edge between two faces with different curve colours takes the colour
        // of the face written first.
        curves.sort_by_key(|(rank, _, item, _)| (std::cmp::Reverse(*rank), *item));
        for (rank, _, item, colour) in curves {
            let faces = match rank {
                4 => {
                    paint.edge.entry(item).or_insert(colour);
                    continue;
                }
                // A representation stands for the items it lists.
                0 => file
                    .get(item)
                    .and_then(|r| r.arg(1))
                    .map(Arg::refs)
                    .unwrap_or_default()
                    .into_iter()
                    .flat_map(|i| faces_under(file, i))
                    .collect(),
                _ => faces_under(file, item),
            };
            for face in faces {
                for edge in edges_of_face(file, face) {
                    paint.edge.entry(edge).or_insert(colour);
                }
            }
        }
        paint
    }

    /// The index in the document's material table of the material for a colour.
    fn material(&mut self, colour: Rgba) -> u32 {
        // `+ 0.0` turns -0.0 into 0.0, so the two share one material.
        let colour = colour.map(|c| c + 0.0);
        let key = colour.map(f32::to_bits);
        let index = match self.made.get(&key) {
            Some(i) => *i,
            None => {
                let [r, g, b, a] = colour;
                let byte = |v: f32| (v * 255.0).round() as u8;
                let mut m =
                    Material::named(format!("#{:02X}{:02X}{:02X}", byte(r), byte(g), byte(b)));
                m.base_color = [srgb_to_linear(r), srgb_to_linear(g), srgb_to_linear(b), a];
                self.table.push(m);
                self.made.insert(key, self.table.len() - 1);
                self.table.len() - 1
            }
        };
        self.base + index as u32
    }

    /// Add the materials made to the document, in the order the faces were given
    /// their indices, and return their ids.
    fn flush(&mut self, document: &mut Document<f64>) -> Vec<igc_core::EntityId> {
        debug_assert_eq!(document.materials.len() as u32, self.base);
        self.table
            .drain(..)
            .map(|m| document.add_material(m))
            .collect()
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

    fn read_brep(file: &StepFile, name: String) -> Brep<f64> {
        let (faces, shells) = all_faces_and_shells(file);
        read_brep_of(file, name, &faces, &shells, None)
    }

    fn read_all(text: &str) -> Brep<f64> {
        read_brep(&parse(&wrap(text)).unwrap(), "t".into())
    }

    /// A unit square in the z = 0 plane, as an ADVANCED_FACE on a PLANE, with the
    /// given bound orientation and face sense; the loop is listed counter-clockwise.
    fn square_face(bound: &str, face: &str) -> String {
        format!(
            "#1 = CARTESIAN_POINT('',(0.,0.,0.));\n\
             #2 = CARTESIAN_POINT('',(1.,0.,0.));\n\
             #3 = CARTESIAN_POINT('',(1.,1.,0.));\n\
             #4 = CARTESIAN_POINT('',(0.,1.,0.));\n\
             #5 = DIRECTION('',(0.,0.,1.));\n\
             #6 = AXIS2_PLACEMENT_3D('',#1,#5,$);\n\
             #7 = PLANE('',#6);\n\
             #11 = VERTEX_POINT('',#1);\n\
             #12 = VERTEX_POINT('',#2);\n\
             #13 = VERTEX_POINT('',#3);\n\
             #14 = VERTEX_POINT('',#4);\n\
             #20 = EDGE_CURVE('',#11,#12,#7,.T.);\n\
             #21 = EDGE_CURVE('',#12,#13,#7,.T.);\n\
             #22 = EDGE_CURVE('',#13,#14,#7,.T.);\n\
             #23 = EDGE_CURVE('',#14,#11,#7,.T.);\n\
             #30 = ORIENTED_EDGE('',*,*,#20,.T.);\n\
             #31 = ORIENTED_EDGE('',*,*,#21,.T.);\n\
             #32 = ORIENTED_EDGE('',*,*,#22,.T.);\n\
             #33 = ORIENTED_EDGE('',*,*,#23,.T.);\n\
             #40 = EDGE_LOOP('',(#30,#31,#32,#33));\n\
             #41 = FACE_OUTER_BOUND('',#40,{bound});\n\
             #50 = ADVANCED_FACE('',(#41),#7,{face});\n\
             #60 = CLOSED_SHELL('',(#50));\n"
        )
    }

    #[test]
    fn a_face_bound_that_runs_against_the_face_is_stored_reversed() {
        // T: the loop is kept as written, and the face says so.
        let brep = read_all(&square_face(".T.", ".T."));
        assert!(brep.faces[0].loops_oriented);
        let l = &brep.loops[brep.faces[0].loops[0] as usize];
        assert_eq!(l.edges.len(), 4);
        assert!(l.edges.iter().all(|u| !u.reversed));
        assert_eq!(l.edges[0].edge, 0);

        // F: the loop is stored backwards, last edge first, each use flipped.
        let brep = read_all(&square_face(".F.", ".T."));
        assert!(brep.faces[0].loops_oriented);
        let l = &brep.loops[brep.faces[0].loops[0] as usize];
        assert!(l.edges.iter().all(|u| u.reversed));
        assert_eq!(l.edges[0].edge, 3);
        brep.validate().unwrap();

        // The face's own sense is kept separately.
        let brep = read_all(&square_face(".T.", ".F."));
        assert!(brep.faces[0].reversed);
    }

    #[test]
    fn a_bound_with_no_orientation_leaves_the_loops_to_be_inferred() {
        let text = square_face(".T.", ".T.").replace("#40,.T.)", "#40,$)");
        let brep = read_all(&text);
        assert!(!brep.faces[0].loops_oriented);
        let l = &brep.loops[brep.faces[0].loops[0] as usize];
        assert!(l.edges.iter().all(|u| !u.reversed));
    }

    #[test]
    fn oriented_loops_mesh_to_the_same_face_whichever_way_they_are_written() {
        use igc_geom::TessellationOptions;
        // The same square with its loop written counter-clockwise (T) and clockwise (F),
        // the second reversing every oriented edge and the bound flag.
        let ccw = read_all(&square_face(".T.", ".T."));
        let cw_text = square_face(".F.", ".T.")
            .replace(
                "#30 = ORIENTED_EDGE('',*,*,#20,.T.)",
                "#30 = ORIENTED_EDGE('',*,*,#23,.F.)",
            )
            .replace(
                "#31 = ORIENTED_EDGE('',*,*,#21,.T.)",
                "#31 = ORIENTED_EDGE('',*,*,#22,.F.)",
            )
            .replace(
                "#32 = ORIENTED_EDGE('',*,*,#22,.T.)",
                "#32 = ORIENTED_EDGE('',*,*,#21,.F.)",
            )
            .replace(
                "#33 = ORIENTED_EDGE('',*,*,#23,.T.)",
                "#33 = ORIENTED_EDGE('',*,*,#20,.F.)",
            );
        let cw = read_all(&cw_text);
        let a = ccw.tessellate(&TessellationOptions::default());
        let b = cw.tessellate(&TessellationOptions::default());
        assert!(
            (a.surface_area() - 1.0).abs() < 1e-9,
            "{}",
            a.surface_area()
        );
        assert!(
            (b.surface_area() - 1.0).abs() < 1e-9,
            "{}",
            b.surface_area()
        );
        // Outward is +z for both: a T bound on a plane with normal +z.
        for m in [&a, &b] {
            for f in 0..m.num_faces() {
                assert!(m.face_normal(f).unwrap().z() > 0.99);
            }
        }
    }

    /// A circle of radius 2 about the z axis, with an edge from `a` to `b`.
    fn arc_edge(sense: &str, from: &str, to: &str) -> String {
        format!(
            "#1 = CARTESIAN_POINT('',(0.,0.,0.));\n\
             #2 = DIRECTION('',(0.,0.,1.));\n\
             #3 = AXIS2_PLACEMENT_3D('',#1,#2,$);\n\
             #4 = CIRCLE('',#3,2.);\n\
             #5 = CARTESIAN_POINT('',({from}));\n\
             #6 = CARTESIAN_POINT('',({to}));\n\
             #7 = VERTEX_POINT('',#5);\n\
             #8 = VERTEX_POINT('',#6);\n\
             #9 = EDGE_CURVE('',#7,#8,#4,{sense});\n\
             #10 = ORIENTED_EDGE('',*,*,#9,.T.);\n\
             #11 = EDGE_LOOP('',(#10));\n\
             #12 = FACE_OUTER_BOUND('',#11,.T.);\n\
             #13 = PLANE('',#3);\n\
             #14 = ADVANCED_FACE('',(#12),#13,.T.);\n"
        )
    }

    fn arc_of(brep: &Brep<f64>) -> (Vec3<f64>, (f64, f64)) {
        match &brep.curves[0] {
            Curve::Circle { axis, range, .. } => (*axis, *range),
            other => panic!("not a circle: {other:?}"),
        }
    }

    #[test]
    fn a_circle_edge_covers_just_its_arc() {
        // From (2,0,0) to (0,2,0) counter-clockwise: a quarter turn.
        let brep = read_all(&arc_edge(".T.", "2.,0.,0.", "0.,2.,0."));
        let (axis, (a0, a1)) = arc_of(&brep);
        assert!(axis.z() > 0.99);
        assert!(
            ((a1 - a0) - std::f64::consts::FRAC_PI_2).abs() < 1e-9,
            "{a0} {a1}"
        );
        // And the curve tessellates to that arc, from one vertex to the other.
        let pts = brep.curves[0].tessellate(9);
        assert!((pts[0] - Vec3::new(2.0, 0.0, 0.0)).length() < 1e-9);
        assert!((pts[8] - Vec3::new(0.0, 2.0, 0.0)).length() < 1e-9);
        // The midpoint is on the short side.
        assert!(pts[4].x() > 1.0 && pts[4].y() > 1.0);
    }

    #[test]
    fn same_sense_false_makes_the_arc_run_the_other_way() {
        // The same two vertices, but the edge runs clockwise about the circle's axis:
        // from (2,0,0) to (0,2,0) the long way round, three quarters of a turn.
        let brep = read_all(&arc_edge(".F.", "2.,0.,0.", "0.,2.,0."));
        let (axis, (a0, a1)) = arc_of(&brep);
        assert!(axis.z() < -0.99, "the axis is reversed");
        assert!(
            ((a1 - a0) - 1.5 * std::f64::consts::PI).abs() < 1e-9,
            "{a0} {a1}"
        );
        let pts = brep.curves[0].tessellate(13);
        assert!((pts[0] - Vec3::new(2.0, 0.0, 0.0)).length() < 1e-9);
        assert!((pts[12] - Vec3::new(0.0, 2.0, 0.0)).length() < 1e-9);
        // Clockwise from +x passes through -y.
        assert!(pts.iter().any(|p| p.y() < -1.9));
    }

    #[test]
    fn a_closed_circle_edge_is_a_whole_turn() {
        let brep = read_all(&arc_edge(".T.", "2.,0.,0.", "2.,0.,0."));
        let (_, (a0, a1)) = arc_of(&brep);
        assert!(((a1 - a0) - std::f64::consts::TAU).abs() < 1e-12);
    }

    #[test]
    fn an_ellipse_edge_becomes_an_exact_arc() {
        let text = "#1 = CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2 = DIRECTION('',(0.,0.,1.));\n\
            #3 = DIRECTION('',(1.,0.,0.));\n\
            #4 = AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
            #5 = ELLIPSE('',#4,4.,2.);\n\
            #6 = CARTESIAN_POINT('',(4.,0.,0.));\n\
            #7 = CARTESIAN_POINT('',(0.,2.,0.));\n\
            #8 = VERTEX_POINT('',#6);\n\
            #9 = VERTEX_POINT('',#7);\n\
            #10 = EDGE_CURVE('',#8,#9,#5,.T.);\n\
            #11 = ORIENTED_EDGE('',*,*,#10,.T.);\n\
            #12 = EDGE_LOOP('',(#11));\n\
            #13 = FACE_OUTER_BOUND('',#12,.T.);\n\
            #14 = PLANE('',#4);\n\
            #15 = ADVANCED_FACE('',(#13),#14,.T.);\n";
        let brep = read_all(text);
        let Curve::Nurbs(c) = &brep.curves[0] else {
            panic!("an ellipse is a NURBS: {:?}", brep.curves);
        };
        let pts = c.tessellate(33);
        assert!((pts[0] - Vec3::new(4.0, 0.0, 0.0)).length() < 1e-9);
        assert!((pts[32] - Vec3::new(0.0, 2.0, 0.0)).length() < 1e-9);
        // Every sample is on x^2/16 + y^2/4 = 1.
        for p in &pts {
            let e = p.x() * p.x() / 16.0 + p.y() * p.y() / 4.0;
            assert!((e - 1.0).abs() < 1e-9, "{p:?} {e}");
        }
    }

    #[test]
    fn a_spline_edge_the_edge_runs_against_is_reversed() {
        let text = "#1 = CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2 = CARTESIAN_POINT('',(1.,1.,0.));\n\
            #3 = CARTESIAN_POINT('',(2.,0.,0.));\n\
            #4 = B_SPLINE_CURVE_WITH_KNOTS('',2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);\n\
            #5 = VERTEX_POINT('',#3);\n\
            #6 = VERTEX_POINT('',#1);\n\
            #7 = EDGE_CURVE('',#5,#6,#4,.F.);\n";
        let brep = read_all(&format!("{text}#10 = DIRECTION('',(0.,0.,1.));\n"));
        // No face uses the edge, so build it directly.
        assert!(brep.edges.is_empty());
        let file = parse(&wrap(text)).unwrap();
        let curve =
            read_curve(&file, 4, (Vec3::new(2.0, 0.0, 0.0), Vec3::zero()), false, 0).unwrap();
        let Curve::Nurbs(c) = curve else { panic!() };
        assert_eq!(c.degree, 2);
        let pts = c.tessellate(3);
        assert!(
            (pts[0] - Vec3::new(2.0, 0.0, 0.0)).length() < 1e-9,
            "{pts:?}"
        );
        assert!((pts[2] - Vec3::zero()).length() < 1e-9);
    }

    #[test]
    fn a_b_spline_surface_with_knots_is_read() {
        // A 3 x 2 bilinear-in-v quadratic-in-u patch.
        let text = "#1 = CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2 = CARTESIAN_POINT('',(0.,1.,0.));\n\
            #3 = CARTESIAN_POINT('',(1.,0.,1.));\n\
            #4 = CARTESIAN_POINT('',(1.,1.,1.));\n\
            #5 = CARTESIAN_POINT('',(2.,0.,0.));\n\
            #6 = CARTESIAN_POINT('',(2.,1.,0.));\n\
            #7 = B_SPLINE_SURFACE_WITH_KNOTS('',2,1,((#1,#2),(#3,#4),(#5,#6)),.UNSPECIFIED.,.F.,.F.,.F.,(3,3),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);\n";
        let file = parse(&wrap(text)).unwrap();
        let Some(Surface::Nurbs(s)) = read_surface(&file, 7) else {
            panic!("not read");
        };
        assert_eq!((s.degree_u, s.degree_v, s.count_u, s.count_v), (2, 1, 3, 2));
        assert_eq!(s.control_points.len(), 6);
        assert_eq!(s.knots_u.values, [0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
        assert_eq!(s.knots_v.values, [0.0, 0.0, 1.0, 1.0]);
        assert!(s.weights.iter().all(|w| *w == 1.0));
        // The corners of the net are on the surface; the middle is pulled towards it.
        let p = s.evaluate(1.0, 1.0);
        assert!((p - Vec3::new(2.0, 1.0, 0.0)).length() < 1e-9);
        let m = s.evaluate(0.5, 0.0);
        assert!((m.z() - 0.5).abs() < 1e-9, "{m:?}");
    }

    #[test]
    fn a_rational_b_spline_surface_in_complex_form_has_weights() {
        let text = "#1 = CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2 = CARTESIAN_POINT('',(0.,1.,0.));\n\
            #3 = CARTESIAN_POINT('',(1.,0.,0.));\n\
            #4 = CARTESIAN_POINT('',(1.,1.,0.));\n\
            #7 = ( BOUNDED_SURFACE() B_SPLINE_SURFACE(1,1,((#1,#2),(#3,#4)),.UNSPECIFIED.,.F.,.F.,.F.) \
            B_SPLINE_SURFACE_WITH_KNOTS((2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.) \
            RATIONAL_B_SPLINE_SURFACE(((1.,2.),(3.,4.))) REPRESENTATION_ITEM('') SURFACE() );\n";
        let file = parse(&wrap(text)).unwrap();
        let Some(Surface::Nurbs(s)) = read_surface(&file, 7) else {
            panic!("not read");
        };
        assert_eq!(s.weights, [1.0, 2.0, 3.0, 4.0]);
        assert_eq!((s.count_u, s.count_v), (2, 2));
    }

    #[test]
    fn a_rational_b_spline_curve_in_complex_form_has_weights() {
        let text = "#1 = CARTESIAN_POINT('',(1.,0.,0.));\n\
            #2 = CARTESIAN_POINT('',(1.,1.,0.));\n\
            #3 = CARTESIAN_POINT('',(0.,1.,0.));\n\
            #4 = ( BOUNDED_CURVE() B_SPLINE_CURVE(2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.) \
            B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.UNSPECIFIED.) CURVE() \
            RATIONAL_B_SPLINE_CURVE((1.,0.7071067811865476,1.)) REPRESENTATION_ITEM('') );\n";
        let file = parse(&wrap(text)).unwrap();
        let c = read_bspline_curve(&file, file.get(4).unwrap()).unwrap();
        assert_eq!(c.weights.len(), 3);
        // A quarter circle: every sample is on the unit circle.
        for p in c.tessellate(9) {
            assert!((p.length() - 1.0).abs() < 1e-9, "{p:?}");
        }
    }

    #[test]
    fn a_malformed_spline_is_not_read() {
        // Three points of degree 5, and a surface whose rows disagree in length.
        let text = "#1 = CARTESIAN_POINT('',(0.,0.,0.));\n\
            #2 = B_SPLINE_CURVE_WITH_KNOTS('',5,(#1,#1,#1),.UNSPECIFIED.,.F.,.F.,(6,6),(0.,1.),.UNSPECIFIED.);\n\
            #3 = B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#1),(#1)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);\n\
            #4 = B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#1),(#1,#1)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(1.,0.),(0.,1.),.UNSPECIFIED.);\n";
        let file = parse(&wrap(text)).unwrap();
        assert!(read_bspline_curve(&file, file.get(2).unwrap()).is_none());
        assert!(read_surface(&file, 3).is_none());
        assert!(read_surface(&file, 4).is_none());
    }

    #[test]
    fn a_declared_degree_or_knot_count_cannot_size_an_allocation() {
        // A degree of four billion on the implied-knot types, a huge multiplicity
        // list, and a surface degree past the cap: all refused before allocating.
        let mults = vec!["64"; 200_000].join(",");
        let knots = vec!["0."; 200_000].join(",");
        let text = format!(
            "#1 = CARTESIAN_POINT('',(0.,0.,0.));\n\
             #2 = CARTESIAN_POINT('',(1.,0.,0.));\n\
             #3 = QUASI_UNIFORM_CURVE('',4000000000,(#1,#2),.UNSPECIFIED.,.F.,.F.);\n\
             #4 = UNIFORM_CURVE('',1.E300,(#1,#2),.UNSPECIFIED.,.F.,.F.);\n\
             #5 = B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2),.UNSPECIFIED.,.F.,.F.,({mults}),({knots}),.UNSPECIFIED.);\n\
             #6 = BEZIER_SURFACE('',4000000000,1,((#1,#2),(#1,#2)),.UNSPECIFIED.,.F.,.F.,.F.);\n"
        );
        let file = parse(&wrap(&text)).unwrap();
        for id in [3, 4, 5] {
            assert!(read_bspline_curve(&file, file.get(id).unwrap()).is_none());
        }
        assert!(read_surface(&file, 6).is_none());
    }

    /// An assembly of two copies of a part, placed by two usages.
    fn two_instances() -> String {
        let body = "#100 = CARTESIAN_POINT('',(0.,0.,0.));\n\
            #101 = CARTESIAN_POINT('',(1.,0.,0.));\n\
            #102 = CARTESIAN_POINT('',(1.,1.,0.));\n\
            #103 = CARTESIAN_POINT('',(0.,1.,0.));\n\
            #104 = DIRECTION('',(0.,0.,1.));\n\
            #105 = DIRECTION('',(1.,0.,0.));\n\
            #106 = AXIS2_PLACEMENT_3D('',#100,#104,#105);\n\
            #107 = PLANE('',#106);\n\
            #110 = VERTEX_POINT('',#100);\n\
            #111 = VERTEX_POINT('',#101);\n\
            #112 = VERTEX_POINT('',#102);\n\
            #113 = VERTEX_POINT('',#103);\n\
            #120 = EDGE_CURVE('',#110,#111,#107,.T.);\n\
            #121 = EDGE_CURVE('',#111,#112,#107,.T.);\n\
            #122 = EDGE_CURVE('',#112,#113,#107,.T.);\n\
            #123 = EDGE_CURVE('',#113,#110,#107,.T.);\n\
            #130 = ORIENTED_EDGE('',*,*,#120,.T.);\n\
            #131 = ORIENTED_EDGE('',*,*,#121,.T.);\n\
            #132 = ORIENTED_EDGE('',*,*,#122,.T.);\n\
            #133 = ORIENTED_EDGE('',*,*,#123,.T.);\n\
            #140 = EDGE_LOOP('',(#130,#131,#132,#133));\n\
            #141 = FACE_OUTER_BOUND('',#140,.T.);\n\
            #150 = ADVANCED_FACE('',(#141),#107,.T.);\n\
            #160 = CLOSED_SHELL('',(#150));\n\
            #161 = MANIFOLD_SOLID_BREP('',#160);\n";
        let structure = "#1 = PRODUCT('Top','Top','',());\n\
            #2 = PRODUCT_DEFINITION_FORMATION('','',#1);\n\
            #3 = PRODUCT_DEFINITION('design','',#2,$);\n\
            #4 = PRODUCT('Bolt','Bolt','',());\n\
            #5 = PRODUCT_DEFINITION_FORMATION('','',#4);\n\
            #6 = PRODUCT_DEFINITION('design','',#5,$);\n\
            #10 = PRODUCT_DEFINITION_SHAPE('','',#3);\n\
            #11 = SHAPE_REPRESENTATION('',(#200),#9);\n\
            #12 = SHAPE_DEFINITION_REPRESENTATION(#10,#11);\n\
            #13 = PRODUCT_DEFINITION_SHAPE('','',#6);\n\
            #14 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#200,#161),#9);\n\
            #15 = SHAPE_DEFINITION_REPRESENTATION(#13,#14);\n\
            #9 = GEOMETRIC_REPRESENTATION_CONTEXT(3);\n\
            #200 = AXIS2_PLACEMENT_3D('',#100,#104,#105);\n\
            #210 = CARTESIAN_POINT('',(10.,0.,0.));\n\
            #211 = AXIS2_PLACEMENT_3D('',#210,#104,#105);\n\
            #212 = CARTESIAN_POINT('',(0.,5.,0.));\n\
            #213 = DIRECTION('',(0.,1.,0.));\n\
            #214 = DIRECTION('',(-1.,0.,0.));\n\
            #215 = AXIS2_PLACEMENT_3D('',#212,#104,#213);\n\
            #300 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','left','',#3,#6,$);\n\
            #301 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','right','',#3,#6,$);\n\
            #310 = ITEM_DEFINED_TRANSFORMATION('','',#200,#211);\n\
            #311 = ( REPRESENTATION_RELATIONSHIP('','',#14,#11) \
              REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#310) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
            #312 = PRODUCT_DEFINITION_SHAPE('','',#300);\n\
            #313 = CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#311,#312);\n\
            #320 = ITEM_DEFINED_TRANSFORMATION('','',#200,#215);\n\
            #321 = ( REPRESENTATION_RELATIONSHIP('','',#14,#11) \
              REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#320) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
            #322 = PRODUCT_DEFINITION_SHAPE('','',#301);\n\
            #323 = CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#321,#322);\n";
        wrap(&format!("{body}{structure}"))
    }

    #[test]
    fn two_usages_of_a_part_are_two_placed_nodes_sharing_one_brep() {
        let doc = StepImporter
            .read(two_instances().as_bytes(), &ImportContext::default())
            .unwrap();
        let names: Vec<&str> = doc.scene.nodes.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(names, ["Top", "Bolt", "Bolt"], "{names:?}");
        assert_eq!(doc.breps.len(), 1, "the part is stored once");
        let placed: Vec<_> = doc.scene.nodes[1..]
            .iter()
            .map(|n| n.transform.translation)
            .collect();
        assert!(
            (placed[0] - Vec3::new(10.0, 0.0, 0.0)).length() < 1e-9,
            "{placed:?}"
        );
        assert!(
            (placed[1] - Vec3::new(0.0, 5.0, 0.0)).length() < 1e-9,
            "{placed:?}"
        );
        // The second is also turned a quarter turn: its reference direction is +y,
        // so the part's (1,0,0) lands one unit along +y from its origin (0,5,0).
        let m = doc.scene.nodes[2].transform.to_mat4();
        let p = m.transform_point(Vec3::new(1.0, 0.0, 0.0));
        assert!((p - Vec3::new(0.0, 6.0, 0.0)).length() < 1e-9, "{p:?}");
        // Both nodes refer to the same B-rep.
        assert_eq!(doc.scene.nodes[1].geometry, doc.scene.nodes[2].geometry);
    }

    /// Two products side by side, each with its own square solid, and no
    /// assembly over them. `shared` has both products' representations list the
    /// first solid.
    fn two_separate_products(shared: bool) -> String {
        let first = two_instances();
        let body: String = first
            .split("DATA;\n")
            .nth(1)
            .unwrap()
            .lines()
            .filter(|l| {
                l.split(" = ")
                    .next()
                    .and_then(|id| id.trim_start_matches('#').parse::<u64>().ok())
                    .is_some_and(|id| (100..=161).contains(&id))
            })
            .map(|l| format!("{l}\n"))
            .collect();
        let moved = shift_ids(&body, 500);
        let second_solid = if shared { 161 } else { 661 };
        let structure = format!(
            "#1 = PRODUCT('Left','Left','',());\n\
             #2 = PRODUCT_DEFINITION_FORMATION('','',#1);\n\
             #3 = PRODUCT_DEFINITION('design','',#2,$);\n\
             #4 = PRODUCT('Right','Right','',());\n\
             #5 = PRODUCT_DEFINITION_FORMATION('','',#4);\n\
             #6 = PRODUCT_DEFINITION('design','',#5,$);\n\
             #9 = GEOMETRIC_REPRESENTATION_CONTEXT(3);\n\
             #10 = PRODUCT_DEFINITION_SHAPE('','',#3);\n\
             #11 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#161),#9);\n\
             #12 = SHAPE_DEFINITION_REPRESENTATION(#10,#11);\n\
             #13 = PRODUCT_DEFINITION_SHAPE('','',#6);\n\
             #14 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{second_solid}),#9);\n\
             #15 = SHAPE_DEFINITION_REPRESENTATION(#13,#14);\n"
        );
        wrap(&format!("{body}{moved}{structure}"))
    }

    /// Every `#id` in `text` moved up by `by`.
    fn shift_ids(text: &str, by: u64) -> String {
        let mut out = String::new();
        let mut chars = text.chars().peekable();
        while let Some(c) = chars.next() {
            out.push(c);
            if c == '#' {
                let mut digits = String::new();
                while let Some(d) = chars.peek().filter(|d| d.is_ascii_digit()) {
                    digits.push(*d);
                    chars.next();
                }
                out += &(digits.parse::<u64>().unwrap() + by).to_string();
            }
        }
        out
    }

    #[test]
    fn separate_products_are_separate_named_nodes() {
        let doc = StepImporter
            .read(
                two_separate_products(false).as_bytes(),
                &ImportContext::default(),
            )
            .unwrap();
        let names: Vec<&str> = doc.scene.nodes.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(names, ["Left", "Right"], "{names:?}");
        assert_eq!(doc.breps.len(), 2);
        assert_ne!(doc.scene.nodes[0].geometry, doc.scene.nodes[1].geometry);
        assert!(doc.scene.nodes.iter().all(|n| n.parent.is_none()));
    }

    #[test]
    fn separate_products_sharing_a_solid_stay_one_brep() {
        // Two nodes would draw the shared solid twice.
        let doc = StepImporter
            .read(
                two_separate_products(true).as_bytes(),
                &ImportContext::default(),
            )
            .unwrap();
        assert_eq!(doc.scene.nodes.len(), 1);
        assert_eq!(doc.breps.len(), 1);
        // The shared solid's face once, and the unlisted second body's.
        assert_eq!(doc.breps[0].faces.len(), 2);
    }

    #[test]
    fn a_curve_colour_becomes_a_material_on_the_edges() {
        let text = two_separate_products(false).replace(
            "ENDSEC;\nEND-ISO",
            &format!(
                "{}ENDSEC;\nEND-ISO",
                curve_styled(900, 661, "COLOUR_RGB('',1.,0.,0.)")
            ),
        );
        let doc = StepImporter
            .read(text.as_bytes(), &ImportContext::default())
            .unwrap();
        assert_eq!(doc.materials.len(), 1);
        assert_eq!(doc.materials[0].name, "#FF0000");
        let right = doc.breps.iter().find(|b| b.name == "Right").unwrap();
        let left = doc.breps.iter().find(|b| b.name == "Left").unwrap();
        assert_eq!(right.edges.len(), 4);
        assert!(right.edges.iter().all(|e| e.material == Some(0)));
        assert!(left.edges.iter().all(|e| e.material.is_none()));
        // A curve colour is not a face colour.
        assert!(right.faces.iter().all(|f| f.material.is_none()));
    }

    #[test]
    fn a_product_structure_with_a_cycle_does_not_loop() {
        let text = two_instances().replace(
            "#300 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','left','',#3,#6,$);",
            "#300 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','left','',#3,#6,$);\n\
             #302 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('3','back','',#6,#3,$);",
        );
        let doc = StepImporter
            .read(text.as_bytes(), &ImportContext::default())
            .unwrap();
        assert!(doc.scene.nodes.len() < 50);

        // A part that uses itself under a real root: the use is skipped, the
        // two placed instances remain, and the skip is reported.
        let text = two_instances().replace(
            "#300 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','left','',#3,#6,$);",
            "#300 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','left','',#3,#6,$);\n\
             #302 = NEXT_ASSEMBLY_USAGE_OCCURRENCE('3','self','',#6,#6,$);",
        );
        let doc = StepImporter
            .read(text.as_bytes(), &ImportContext::default())
            .unwrap();
        assert_eq!(doc.scene.nodes.len(), 3);
        assert!(
            doc.provenance
                .iter()
                .any(|e| e.detail.contains("used inside itself"))
        );
    }

    #[test]
    fn a_deeply_shared_assembly_is_capped_and_shares_one_brep() {
        // Forty levels, each using the one below twice: 2^40 placements if
        // expanded. The plan stops at the node cap, says so, and every placed
        // instance refers to the single B-rep of the one part.
        let mut chain = String::new();
        let mut below = 6;
        for level in 0..40u64 {
            let pd = 5000 + level * 10;
            chain.push_str(&format!(
                "#{pd} = PRODUCT_DEFINITION('design','',#5,$);\n\
                 #{a} = NEXT_ASSEMBLY_USAGE_OCCURRENCE('a','a','',#{pd},#{below},$);\n\
                 #{b} = NEXT_ASSEMBLY_USAGE_OCCURRENCE('b','b','',#{pd},#{below},$);\n",
                a = pd + 1,
                b = pd + 2,
            ));
            below = pd;
        }
        let text = two_instances().replace("DATA;\n", &format!("DATA;\n{chain}"));
        assert!(text.contains("#5390 ="), "the chain was not inserted");
        let doc = StepImporter
            .read(text.as_bytes(), &ImportContext::default())
            .unwrap();
        assert!(doc.scene.nodes.len() <= MAX_ASSEMBLY_NODES + 1);
        assert!(doc.scene.nodes.len() > 1000);
        assert!(doc.provenance.iter().any(|e| e.detail.contains("cut off")));
        let mut geometry: Vec<_> = Vec::new();
        for n in &doc.scene.nodes {
            for g in &n.geometry {
                if !geometry.contains(g) {
                    geometry.push(*g);
                }
            }
        }
        assert_eq!(geometry.len(), 1, "{geometry:?}");
    }

    #[test]
    fn placements_compose_and_invert() {
        let a = Placement::from_frame((
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(-1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ));
        let id = a.after(&a.inverse());
        for i in 0..3 {
            for (j, value) in id.r[i].iter().enumerate() {
                assert!((value - if i == j { 1.0 } else { 0.0 }).abs() < 1e-12);
            }
            assert!(id.t[i].abs() < 1e-12);
        }
    }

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

    /// The styling chain giving `item` the colour `colour` (a colour entity's text),
    /// using ids `n..=n + 7`; the styled item is `#(n + 7)`.
    fn styled(n: u64, item: u64, colour: &str, overriding: bool) -> String {
        let kind = if overriding {
            format!(
                "OVER_RIDING_STYLED_ITEM('over',(#{}),#{item},#{item})",
                n + 6
            )
        } else {
            format!("STYLED_ITEM('color',(#{}),#{item})", n + 6)
        };
        format!(
            "#{n} = {colour};\n\
             #{} = FILL_AREA_STYLE_COLOUR('',#{n});\n\
             #{} = FILL_AREA_STYLE('',(#{}));\n\
             #{} = SURFACE_STYLE_FILL_AREA(#{});\n\
             #{} = SURFACE_SIDE_STYLE('',(#{}));\n\
             #{} = SURFACE_STYLE_USAGE(.BOTH.,#{});\n\
             #{} = PRESENTATION_STYLE_ASSIGNMENT((#{}));\n\
             #{} = {kind};\n",
            n + 1,
            n + 2,
            n + 1,
            n + 3,
            n + 2,
            n + 4,
            n + 3,
            n + 5,
            n + 4,
            n + 6,
            n + 5,
            n + 7,
        )
    }

    #[test]
    fn a_face_colour_becomes_a_material_on_the_face_and_its_triangles() {
        use igc_geom::{AttributeData, TessellationOptions};
        let text = wrap(&format!(
            "{}{}",
            square_face(".T.", ".T."),
            styled(70, 50, "COLOUR_RGB('',1.,0.5,0.)", false)
        ));
        let doc = StepImporter
            .read(text.as_bytes(), &ImportContext::default())
            .unwrap();
        assert_eq!(doc.materials.len(), 1);
        let m = &doc.materials[0];
        // sRGB (1, 0.5, 0) is linear (1, 0.2140, 0).
        assert!((m.base_color[0] - 1.0).abs() < 1e-6);
        assert!(
            (m.base_color[1] - 0.21404).abs() < 1e-4,
            "{:?}",
            m.base_color
        );
        assert!(m.base_color[2].abs() < 1e-6 && m.base_color[3] == 1.0);
        assert_eq!(m.name, "#FF8000");
        assert_eq!(doc.breps[0].faces[0].material, Some(0));
        let mesh = doc.breps[0].tessellate(&TessellationOptions::default());
        let AttributeData::Int(v) = &mesh.attributes.get("material").unwrap().data else {
            panic!("not an int attribute");
        };
        assert_eq!(v.len(), mesh.num_faces());
        assert!(v.iter().all(|i| *i == 0));
    }

    #[test]
    fn an_uncoloured_file_has_no_materials() {
        let doc = StepImporter
            .read(MINIMAL.as_bytes(), &ImportContext::default())
            .unwrap();
        assert!(doc.materials.is_empty());
        assert!(doc.breps[0].faces.iter().all(|f| f.material.is_none()));
    }

    #[test]
    fn the_most_specific_colour_wins() {
        // Two faces in one shell in one solid, all inside one representation.
        let mut text = String::from(
            "#1 = ADVANCED_FACE('',(),$,.T.);\n\
             #2 = ADVANCED_FACE('',(),$,.T.);\n\
             #3 = CLOSED_SHELL('',(#1,#2));\n\
             #4 = MANIFOLD_SOLID_BREP('',#3);\n\
             #5 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#4),$);\n",
        );
        text += &styled(10, 5, "DRAUGHTING_PRE_DEFINED_COLOUR('green')", false);
        text += &styled(20, 4, "DRAUGHTING_PRE_DEFINED_COLOUR('red')", false);
        text += &styled(30, 2, "COLOUR_RGB('',0.,0.,1.)", true);
        let file = parse(&wrap(&text)).unwrap();
        let paint = Paint::read(&file, 0);
        // The representation says green, the solid says red, the overriding item
        // on face 2 says blue.
        assert_eq!(paint.face[&1], [1.0, 0.0, 0.0, 1.0]);
        assert_eq!(paint.face[&2], [0.0, 0.0, 1.0, 1.0]);
        assert_eq!(paint.solid[&4], [1.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn a_shell_colour_beats_its_solid_whatever_the_file_order() {
        let mut text = String::from(
            "#1 = ADVANCED_FACE('',(),$,.T.);\n\
             #3 = CLOSED_SHELL('',(#1));\n\
             #4 = MANIFOLD_SOLID_BREP('',#3);\n",
        );
        // The shell's style comes first in the file and the solid's after it.
        text += &styled(10, 3, "COLOUR_RGB('',0.,0.,1.)", false);
        text += &styled(20, 4, "DRAUGHTING_PRE_DEFINED_COLOUR('red')", false);
        let file = parse(&wrap(&text)).unwrap();
        let paint = Paint::read(&file, 0);
        assert_eq!(paint.face[&1], [0.0, 0.0, 1.0, 1.0]);
    }

    #[test]
    fn many_styles_on_one_target_keep_the_last_and_negative_zero_shares_a_material() {
        let mut text = String::from(
            "#1 = ADVANCED_FACE('',(),$,.T.);\n\
             #3 = CLOSED_SHELL('',(#1));\n\
             #4 = MANIFOLD_SOLID_BREP('',#3);\n",
        );
        for i in 0..50u64 {
            text += &styled(100 + i * 10, 4, "COLOUR_RGB('',1.,0.,0.)", false);
        }
        text += &styled(1000, 4, "COLOUR_RGB('',0.,-0.,1.)", false);
        let file = parse(&wrap(&text)).unwrap();
        let mut paint = Paint::read(&file, 0);
        assert_eq!(paint.face[&1], [0.0, 0.0, 1.0, 1.0]);
        let a = paint.material([0.0, -0.0, 1.0, 1.0]);
        let b = paint.material([0.0, 0.0, 1.0, 1.0]);
        assert_eq!(a, b);
    }

    /// A curve style giving `item`'s curves the colour `colour` (a colour entity's
    /// text), using ids `n..=n + 4`; the styled item is `#(n + 4)`.
    fn curve_styled(n: u64, item: u64, colour: &str) -> String {
        format!(
            "#{n} = {colour};\n\
             #{} = DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous');\n\
             #{} = CURVE_STYLE('',#{},POSITIVE_LENGTH_MEASURE(0.1),#{n});\n\
             #{} = PRESENTATION_STYLE_ASSIGNMENT((#{}));\n\
             #{} = STYLED_ITEM('color',(#{}),#{item});\n",
            n + 1,
            n + 2,
            n + 1,
            n + 3,
            n + 2,
            n + 4,
            n + 3,
        )
    }

    /// Three faces in one shell in one solid. Faces 1 and 2 share edge 63.
    const THREE_FACES: &str = "#61 = EDGE_CURVE('',$,$,$,.T.);\n\
         #62 = EDGE_CURVE('',$,$,$,.T.);\n\
         #63 = EDGE_CURVE('',$,$,$,.T.);\n\
         #64 = EDGE_CURVE('',$,$,$,.T.);\n\
         #71 = ORIENTED_EDGE('',*,*,#61,.T.);\n\
         #72 = ORIENTED_EDGE('',*,*,#63,.T.);\n\
         #73 = ORIENTED_EDGE('',*,*,#62,.T.);\n\
         #74 = ORIENTED_EDGE('',*,*,#63,.F.);\n\
         #75 = ORIENTED_EDGE('',*,*,#64,.T.);\n\
         #81 = EDGE_LOOP('',(#71,#72));\n\
         #82 = EDGE_LOOP('',(#73,#74));\n\
         #83 = EDGE_LOOP('',(#75));\n\
         #91 = FACE_OUTER_BOUND('',#81,.T.);\n\
         #92 = FACE_BOUND('',#82,.T.);\n\
         #93 = FACE_OUTER_BOUND('',#83,.T.);\n\
         #1 = ADVANCED_FACE('',(#91),$,.T.);\n\
         #2 = ADVANCED_FACE('',(#92),$,.T.);\n\
         #6 = ADVANCED_FACE('',(#93),$,.T.);\n\
         #3 = CLOSED_SHELL('',(#1,#2,#6));\n\
         #4 = MANIFOLD_SOLID_BREP('',#3);\n";

    #[test]
    fn a_typed_value_keeps_the_arguments_after_it() {
        let file = parse(&wrap(
            "#1 = CURVE_STYLE('',#2,POSITIVE_LENGTH_MEASURE(0.1),#3);\n\
             #4 = X(LENGTH_MEASURE ( 2.5 ),(A(1.),B((#5,#6))),.T.);\n",
        ))
        .unwrap();
        let style = file.get(1).unwrap();
        assert_eq!(style.args.len(), 4);
        assert_eq!(style.arg(2).and_then(Arg::as_number), Some(0.1));
        assert_eq!(style.arg(3).and_then(Arg::as_ref), Some(3));
        let x = file.get(4).unwrap();
        assert_eq!(
            x.arg(0),
            Some(&Arg::Typed(
                "LENGTH_MEASURE".into(),
                Box::new(Arg::Number(2.5))
            ))
        );
        assert_eq!(
            x.arg(1),
            Some(&Arg::List(vec![
                Arg::Typed("A".into(), Box::new(Arg::Number(1.0))),
                Arg::Typed(
                    "B".into(),
                    Box::new(Arg::List(vec![Arg::Ref(5), Arg::Ref(6)]))
                ),
            ]))
        );
        assert_eq!(x.arg(2), Some(&Arg::Enum("T".into())));
    }

    #[test]
    fn the_most_specific_curve_colour_reaches_each_edge() {
        let mut text = String::from(THREE_FACES);
        // Written in the reverse of the order they apply in.
        text += &curve_styled(200, 4, "DRAUGHTING_PRE_DEFINED_COLOUR('red')");
        text += &curve_styled(210, 2, "COLOUR_RGB('',0.,0.,1.)");
        text += &curve_styled(220, 1, "DRAUGHTING_PRE_DEFINED_COLOUR('green')");
        text += &curve_styled(230, 72, "DRAUGHTING_PRE_DEFINED_COLOUR('yellow')");
        let file = parse(&wrap(&text)).unwrap();
        let paint = Paint::read(&file, 0);
        let (red, green, blue) = (
            [1.0, 0.0, 0.0, 1.0],
            [0.0, 1.0, 0.0, 1.0],
            [0.0, 0.0, 1.0, 1.0],
        );
        // Edge 61 is face 1's alone, so green.
        assert_eq!(paint.edge[&61], green);
        // Edge 62 is face 2's alone, so blue.
        assert_eq!(paint.edge[&62], blue);
        // Edge 63 has its own colour, through the oriented edge #72 that uses it.
        assert_eq!(paint.edge[&63], [1.0, 1.0, 0.0, 1.0]);
        // Edge 64 is on face 6, which has no colour, so it takes the solid's.
        assert_eq!(paint.edge[&64], red);
        // Curve styles colour no faces.
        assert!(paint.face.is_empty() && paint.solid.is_empty());

        // Without its own colour, the edge two faces share takes the colour of
        // the face written first, whichever style comes first in the file.
        let text = text.replace("),#72);", "),#999);");
        let paint = Paint::read(&parse(&wrap(&text)).unwrap(), 0);
        assert_eq!(paint.edge[&63], green);
    }

    #[test]
    fn one_style_assignment_can_colour_both_the_faces_and_the_curves() {
        // As OCCT writes a shape colour that applies to both: one assignment
        // holding a surface style usage and a curve style.
        let mut text = String::from(THREE_FACES);
        text += &styled(300, 4, "COLOUR_RGB('',1.,0.,0.)", false);
        text += "#320 = COLOUR_RGB('',0.,0.,1.);\n\
                 #321 = DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous');\n\
                 #322 = CURVE_STYLE('',#321,POSITIVE_LENGTH_MEASURE(0.1),#320);\n";
        let text = text.replace(
            "#306 = PRESENTATION_STYLE_ASSIGNMENT((#305));",
            "#306 = PRESENTATION_STYLE_ASSIGNMENT((#305,#322));",
        );
        let paint = Paint::read(&parse(&wrap(&text)).unwrap(), 0);
        assert_eq!(paint.face[&1], [1.0, 0.0, 0.0, 1.0]);
        assert_eq!(paint.edge[&61], [0.0, 0.0, 1.0, 1.0]);
    }

    #[test]
    fn every_predefined_colour_name_and_a_transparency_are_read() {
        for (name, rgb) in [
            ("red", [1.0, 0.0, 0.0]),
            ("green", [0.0, 1.0, 0.0]),
            ("blue", [0.0, 0.0, 1.0]),
            ("yellow", [1.0, 1.0, 0.0]),
            ("magenta", [1.0, 0.0, 1.0]),
            ("cyan", [0.0, 1.0, 1.0]),
            ("black", [0.0, 0.0, 0.0]),
            ("white", [1.0, 1.0, 1.0]),
        ] {
            assert_eq!(named_colour(name), Some(rgb), "{name}");
        }
        assert_eq!(named_colour("Chartreuse"), None);

        // A rendering style with a transparency property: alpha = 1 - transparency.
        let text = "#1 = COLOUR_RGB('',1.,1.,1.);\n\
            #2 = SURFACE_STYLE_TRANSPARENT(0.75);\n\
            #3 = SURFACE_STYLE_RENDERING_WITH_PROPERTIES(.NORMAL_SHADING.,#1,(#2));\n\
            #4 = SURFACE_SIDE_STYLE('',(#3));\n\
            #5 = SURFACE_STYLE_USAGE(.BOTH.,#4);\n\
            #6 = PRESENTATION_STYLE_ASSIGNMENT((#5));\n";
        let file = parse(&wrap(text)).unwrap();
        let c = styled_colour(&file, &Arg::List(vec![Arg::Ref(6)])).unwrap();
        assert_eq!(c[..3], [1.0, 1.0, 1.0]);
        assert!((c[3] - 0.25).abs() < 1e-6, "{c:?}");

        // A transparency among the side style's own elements counts too.
        let text = "#1 = COLOUR_RGB('',1.,0.,0.);\n\
            #2 = FILL_AREA_STYLE_COLOUR('',#1);\n\
            #3 = FILL_AREA_STYLE('',(#2));\n\
            #4 = SURFACE_STYLE_FILL_AREA(#3);\n\
            #5 = SURFACE_STYLE_TRANSPARENT(0.5);\n\
            #6 = SURFACE_SIDE_STYLE('',(#4,#5));\n\
            #7 = SURFACE_STYLE_USAGE(.BOTH.,#6);\n\
            #8 = PRESENTATION_STYLE_ASSIGNMENT((#7));\n";
        let file = parse(&wrap(text)).unwrap();
        let c = styled_colour(&file, &Arg::List(vec![Arg::Ref(8)])).unwrap();
        assert_eq!(c, [1.0, 0.0, 0.0, 0.5]);
    }

    #[test]
    fn a_back_side_style_is_used_only_when_nothing_else_is() {
        let style = |side: &str, colour: &str| {
            format!(
                "#1 = COLOUR_RGB('',{colour});\n\
                 #2 = FILL_AREA_STYLE_COLOUR('',#1);\n\
                 #3 = FILL_AREA_STYLE('',(#2));\n\
                 #4 = SURFACE_STYLE_FILL_AREA(#3);\n\
                 #5 = SURFACE_SIDE_STYLE('',(#4));\n\
                 #6 = SURFACE_STYLE_USAGE({side},#5);\n"
            )
        };
        let back = parse(&wrap(&format!(
            "{}#7 = PRESENTATION_STYLE_ASSIGNMENT((#6));\n",
            style(".NEGATIVE.", "0.,1.,0.")
        )))
        .unwrap();
        assert_eq!(
            styled_colour(&back, &Arg::List(vec![Arg::Ref(7)])),
            Some([0.0, 1.0, 0.0, 1.0])
        );
        // A front-side style listed after it still wins.
        let both = parse(&wrap(&format!(
            "{}#8 = COLOUR_RGB('',1.,0.,0.);\n\
             #9 = FILL_AREA_STYLE_COLOUR('',#8);\n\
             #10 = FILL_AREA_STYLE('',(#9));\n\
             #11 = SURFACE_STYLE_FILL_AREA(#10);\n\
             #12 = SURFACE_SIDE_STYLE('',(#11));\n\
             #13 = SURFACE_STYLE_USAGE(.POSITIVE.,#12);\n\
             #7 = PRESENTATION_STYLE_ASSIGNMENT((#6,#13));\n",
            style(".NEGATIVE.", "0.,1.,0.")
        )))
        .unwrap();
        assert_eq!(
            styled_colour(&both, &Arg::List(vec![Arg::Ref(7)])),
            Some([1.0, 0.0, 0.0, 1.0])
        );
    }

    #[test]
    fn a_colour_on_a_part_follows_it_into_every_instance() {
        // `two_instances` is a whole file; put the styling inside its data section.
        let trailer = "ENDSEC;\nEND-ISO-10303-21;\n";
        let text = two_instances().replace(trailer, "")
            + &styled(900, 161, "COLOUR_RGB('',0.,1.,0.)", false)
            + trailer;
        let doc = StepImporter
            .read(text.as_bytes(), &ImportContext::default())
            .unwrap();
        assert_eq!(doc.breps.len(), 1);
        assert_eq!(doc.materials.len(), 1);
        assert_eq!(doc.breps[0].faces[0].material, Some(0));
    }

    #[test]
    fn a_coloured_faceted_solid_gives_its_node_a_material() {
        let text = wrap(&format!(
            "#1 = CARTESIAN_POINT('',(0.,0.,0.));\n\
             #2 = CARTESIAN_POINT('',(1.,0.,0.));\n\
             #3 = CARTESIAN_POINT('',(0.,1.,0.));\n\
             #4 = POLY_LOOP('',(#1,#2,#3));\n\
             #5 = FACE_OUTER_BOUND('',#4,.T.);\n\
             #6 = FACE_SURFACE('',(#5),$,.T.);\n\
             #7 = CLOSED_SHELL('',(#6));\n\
             #8 = FACETED_BREP('part',#7);\n{}",
            styled(20, 8, "DRAUGHTING_PRE_DEFINED_COLOUR('cyan')", false)
        ));
        let doc = StepImporter
            .read(text.as_bytes(), &ImportContext::default())
            .unwrap();
        assert_eq!(doc.materials.len(), 1);
        let node = &doc.scene.nodes[0];
        assert_eq!(node.material, Some(doc.materials[0].id));
        assert_eq!(doc.materials[0].name, "#00FFFF");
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
            igc_geom::primitives::box_mesh::<f64>(Vec3::splat(10.0)),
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
                igc_geom::primitives::box_mesh::<f64>(Vec3::splat(10.0)),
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
            igc_geom::primitives::box_mesh::<f64>(Vec3::splat(1.0)),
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
