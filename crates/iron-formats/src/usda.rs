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
//!
//! `UsdPreviewSurface` materials, their texture connections and the bindings
//! (`material:binding` on a mesh or an ancestor, `GeomSubset` per face) are read
//! and written; see [`material`] for what is read and how it matches the binary
//! reader.

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{Axis, CoordinateFrame, IronError, LengthUnit, Location, Result, Vec3};
use iron_geom::attribute::names;
use iron_geom::{AttributeData, Document, Domain, GeometryRef, Mesh};
use std::fmt::Write as _;

mod material;
#[cfg(test)]
mod material_tests;
mod write;

fn is_ident(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_' || b == b':' || b == b'.'
}

/// The index just past the string literal that opens at `i` (`"`, `'`, or the
/// triple-quoted forms). An unterminated string runs to the end of the text.
fn skip_string(b: &[u8], i: usize) -> usize {
    let q = b[i];
    let triple = b.len() >= i + 3 && b[i + 1] == q && b[i + 2] == q;
    let mut j = if triple { i + 3 } else { i + 1 };
    while j < b.len() {
        if b[j] == b'\\' {
            j += 2;
            continue;
        }
        if b[j] == q {
            if !triple {
                return j + 1;
            }
            if b.len() >= j + 3 && b[j + 1] == q && b[j + 2] == q {
                return j + 3;
            }
        }
        j += 1;
    }
    b.len()
}

/// Replace every `#` comment with spaces, leaving string contents alone.
///
/// Same length as the input, so offsets found in the result are valid in the
/// original. Doing this once means no later search can match text inside a
/// comment.
fn blank_comments(text: &str) -> String {
    let b = text.as_bytes();
    let mut out = b.to_vec();
    let mut i = 0;
    while i < b.len() {
        match b[i] {
            b'"' | b'\'' => i = skip_string(b, i),
            b'#' => {
                while i < b.len() && b[i] != b'\n' {
                    out[i] = b' ';
                    i += 1;
                }
            }
            _ => i += 1,
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// The index just past the `)` matching the `(` at `i`, ignoring parentheses
/// inside strings.
fn skip_parens(b: &[u8], i: usize) -> Option<usize> {
    let mut depth = 0usize;
    let mut j = i;
    while j < b.len() {
        match b[j] {
            b'"' | b'\'' => {
                j = skip_string(b, j);
                continue;
            }
            b'(' => depth += 1,
            b')' => {
                depth -= 1;
                if depth == 0 {
                    return Some(j + 1);
                }
            }
            _ => {}
        }
        j += 1;
    }
    None
}

/// The value of attribute `key` in `text`, as the bracketed list after its `=`.
///
/// `key` must be a whole identifier followed by `=`, so `points.timeSamples`
/// and `primvars:points` are not mistaken for `points`.
fn array_after<'a>(text: &'a str, key: &str) -> Option<&'a str> {
    let b = text.as_bytes();
    for (at, _) in text.match_indices(key) {
        if at > 0 && is_ident(b[at - 1]) {
            continue;
        }
        let mut j = at + key.len();
        while j < b.len() && b[j].is_ascii_whitespace() {
            j += 1;
        }
        if b.get(j) != Some(&b'=') {
            continue;
        }
        j += 1;
        while j < b.len() && b[j].is_ascii_whitespace() {
            j += 1;
        }
        if b.get(j) != Some(&b'[') {
            continue;
        }
        let close = text[j..].find(']')?;
        return Some(&text[j + 1..j + close]);
    }
    None
}

fn malformed(mesh: &str, field: &str, token: &str) -> IronError {
    IronError::parse(
        "usda",
        Location::Unknown,
        format!("mesh `{mesh}`: {field} contains `{token}`, which is not part of a valid array"),
    )
}

/// Parse `(1, 2, 3), (4, 5, 6)` into points. Anything that is not a number, or
/// a tuple that is not three numbers, is an error: skipping it would shift
/// every later point and the mesh would silently come out wrong.
fn parse_points(body: &str, mesh: &str) -> Result<Vec<Vec3<f64>>> {
    let mut out = Vec::new();
    let mut inside = false;
    let mut current: Vec<f64> = Vec::new();
    let mut token = String::new();

    let flush = |token: &mut String, current: &mut Vec<f64>| -> Result<()> {
        if !token.is_empty() {
            let v = token
                .parse::<f64>()
                .map_err(|_| malformed(mesh, "points", token))?;
            current.push(v);
            token.clear();
        }
        Ok(())
    };

    for c in body.chars() {
        match c {
            '(' => {
                if inside {
                    return Err(malformed(mesh, "points", "(("));
                }
                inside = true;
                current.clear();
            }
            ')' => {
                if !inside {
                    return Err(malformed(mesh, "points", ")"));
                }
                flush(&mut token, &mut current)?;
                if current.len() != 3 {
                    return Err(malformed(
                        mesh,
                        "points",
                        &format!("a tuple of {} numbers", current.len()),
                    ));
                }
                out.push(Vec3::new(current[0], current[1], current[2]));
                inside = false;
            }
            ',' | ' ' | '\n' | '\r' | '\t' => {
                if inside {
                    flush(&mut token, &mut current)?;
                }
            }
            _ if inside => token.push(c),
            _ => return Err(malformed(mesh, "points", &c.to_string())),
        }
    }
    if inside {
        return Err(malformed(mesh, "points", "an unclosed tuple"));
    }
    Ok(out)
}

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
                    format!(
                        "mesh `{mesh}`: {field} contains {v}, which is not a valid count or index"
                    ),
                )
            })
        })
        .collect()
}

/// Parse a flat comma-separated integer list. An unparseable entry is an
/// error rather than being dropped, which would shift every later index.
fn parse_ints(body: &str, field: &str, mesh: &str) -> Result<Vec<i64>> {
    body.split(|c: char| c == ',' || c.is_whitespace())
        .filter(|s| !s.is_empty())
        .map(|s| s.parse::<i64>().map_err(|_| malformed(mesh, field, s)))
        .collect()
}

/// A `def` block: its type, name, and body as a byte range of the text.
struct Prim {
    kind: String,
    name: String,
    /// Where the `def` keyword starts.
    def_at: usize,
    start: usize,
    end: usize,
}

fn skip_ws(b: &[u8], mut i: usize) -> usize {
    while i < b.len() && b[i].is_ascii_whitespace() {
        i += 1;
    }
    i
}

/// Collect every `def` block in a comment-free `.usda` document, at any depth.
///
/// One linear pass with an explicit stack, so nesting depth costs heap rather
/// than call stack: a recursive reader overflowed on a few thousand nested
/// prims, which is an abort rather than an error. Bodies are byte ranges, not
/// copies. Braces and parentheses inside strings are ignored, and a prim's
/// `( ... )` metadata is skipped so its dictionaries are not taken for the body.
fn prims(text: &str) -> Result<Vec<Prim>> {
    let b = text.as_bytes();
    let mut out: Vec<Prim> = Vec::new();
    // `Some(index)` for a prim's brace, `None` for any other brace.
    let mut stack: Vec<Option<usize>> = Vec::new();
    let unterminated = |what: &str| IronError::parse("usda", Location::Unknown, what.to_string());
    let mut i = 0;

    while i < b.len() {
        match b[i] {
            b'"' | b'\'' => i = skip_string(b, i),
            b'{' => {
                stack.push(None);
                i += 1;
            }
            b'}' => {
                if let Some(Some(index)) = stack.pop() {
                    out[index].end = i;
                }
                i += 1;
            }
            b'd' if b[i..].starts_with(b"def")
                && (i == 0 || !is_ident(b[i - 1]))
                && b.get(i + 3).is_some_and(u8::is_ascii_whitespace) =>
            {
                let mut j = skip_ws(b, i + 3);
                let kind_start = j;
                while j < b.len() && is_ident(b[j]) {
                    j += 1;
                }
                let kind = text[kind_start..j].to_string();
                j = skip_ws(b, j);
                if b.get(j) != Some(&b'"') {
                    i += 3;
                    continue;
                }
                let name_end = skip_string(b, j);
                let name = text[j + 1..name_end.saturating_sub(1).max(j + 1)].to_string();
                j = skip_ws(b, name_end);
                if b.get(j) == Some(&b'(') {
                    j = skip_parens(b, j)
                        .ok_or_else(|| unterminated("a prim's metadata is never closed"))?;
                    j = skip_ws(b, j);
                }
                if b.get(j) == Some(&b'{') {
                    stack.push(Some(out.len()));
                    out.push(Prim {
                        kind,
                        name,
                        def_at: i,
                        start: j + 1,
                        end: usize::MAX,
                    });
                    i = j + 1;
                } else {
                    i = j.max(i + 3);
                }
            }
            _ => i += 1,
        }
    }
    if let Some(open) = out.iter().find(|p| p.end == usize::MAX) {
        return Err(unterminated(&format!(
            "prim `{}` is never closed",
            open.name
        )));
    }
    Ok(out)
}

/// What the stage metadata block declares.
struct StageMeta {
    up_axis: Option<String>,
    metres_per_unit: Option<f64>,
}

/// Read `upAxis` and `metersPerUnit` from the `( ... )` that follows the
/// pragma. `text` has its comments blanked.
fn stage_metadata(text: &str) -> Result<StageMeta> {
    let mut meta = StageMeta {
        up_axis: None,
        metres_per_unit: None,
    };
    let b = text.as_bytes();
    let open = skip_ws(b, 0);
    if b.get(open) != Some(&b'(') {
        return Ok(meta);
    }
    let Some(close) = skip_parens(b, open) else {
        return Err(IronError::parse(
            "usda",
            Location::Unknown,
            "the stage metadata is never closed",
        ));
    };
    let block = &text[open..close];
    // Blank string contents so a key quoted inside `doc = "..."` cannot match.
    let bb = block.as_bytes();
    let mut masked = bb.to_vec();
    let mut i = 0;
    while i < bb.len() {
        if bb[i] == b'"' || bb[i] == b'\'' {
            let end = skip_string(bb, i);
            for m in &mut masked[i + 1..end.saturating_sub(1).max(i + 1)] {
                *m = b' ';
            }
            i = end;
        } else {
            i += 1;
        }
    }
    let masked = String::from_utf8_lossy(&masked).into_owned();

    let value_of = |key: &str| -> Option<String> {
        let mb = masked.as_bytes();
        for (at, _) in masked.match_indices(key) {
            if at > 0 && is_ident(mb[at - 1]) {
                continue;
            }
            let j = skip_ws(mb, at + key.len());
            if mb.get(j) != Some(&b'=') {
                continue;
            }
            let j = skip_ws(mb, j + 1);
            let rest = &block[j..];
            let value = if rest.starts_with(['"', '\'']) {
                let end = skip_string(rest.as_bytes(), 0);
                rest[1..end.saturating_sub(1).max(1)].to_string()
            } else {
                rest.split(|c: char| c.is_whitespace() || c == ')')
                    .next()
                    .unwrap_or("")
                    .to_string()
            };
            return Some(value);
        }
        None
    };

    meta.up_axis = value_of("upAxis");
    if let Some(v) = value_of("metersPerUnit") {
        match v.parse::<f64>() {
            Ok(m) if m.is_finite() && m > 0.0 => meta.metres_per_unit = Some(m),
            _ => {
                return Err(IronError::parse(
                    "usda",
                    Location::Unknown,
                    format!("metersPerUnit `{v}` is not a positive number"),
                ));
            }
        }
    }
    Ok(meta)
}

/// Reads USDA.
pub struct UsdaImporter;

impl Importer for UsdaImporter {
    fn format(&self) -> Format {
        Format::Usda
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        self.read_in(bytes, context, "")
    }
}

impl UsdaImporter {
    /// Reads a layer that lives in directory `dir` of a package (empty for a
    /// lone file): texture paths are resolved against it, so they come out as
    /// member names, as `iron_cad::usd` does for a crate in a package.
    pub(crate) fn read_in(
        &self,
        bytes: &[u8],
        context: &ImportContext,
        dir: &str,
    ) -> Result<Document<f64>> {
        let text = String::from_utf8_lossy(bytes);
        if !text.trim_start().starts_with("#usda") {
            return Err(IronError::parse(
                "usda",
                Location::Line(1),
                "the file does not begin with the `#usda` version pragma",
            ));
        }

        // Comments are blanked once, so nothing below can match inside one.
        let text = blank_comments(&text);

        // Stage metadata: the part that makes USD self-describing. Only the
        // `( ... )` block after the pragma is consulted.
        let after_pragma = text.trim_start().strip_prefix("#usda").unwrap_or(&text);
        let after_pragma = after_pragma.find('\n').map_or("", |i| &after_pragma[i..]);
        let meta = stage_metadata(after_pragma)?;
        let up_z = meta.up_axis.as_deref() == Some("Z");
        let metres_per_unit = meta.metres_per_unit.unwrap_or(1.0);

        // A `metersPerUnit` that matches no known unit (0.1, say) must not be
        // read as metres: that is a tenfold error. The coordinates are scaled
        // into metres instead, and the scaling is recorded.
        let (unit, scale) = match unit_from_metres(metres_per_unit) {
            Some(unit) => (unit, 1.0),
            None => (LengthUnit::Metre, metres_per_unit),
        };
        // A USD stage declares its own up-axis and unit, which is the point of
        // that metadata; a caller's assumption does not override it.
        let declared = if up_z {
            CoordinateFrame::ISAAC_SIM.with_unit(unit)
        } else {
            CoordinateFrame::GLTF.with_unit(unit)
        };
        let frame = if meta.up_axis.is_some() || meta.metres_per_unit.is_some() {
            declared
        } else {
            context.assume_frame.unwrap_or(declared)
        };
        let mut document = Document::new(frame);

        let all = prims(&text)?;
        let tree = material::Tree::new(&text, &all);
        let mut materials = material::Materials::default();
        // What each prim binds, inherited from its parents: `None` when no
        // prim up the chain binds; `Some(None)` when the nearest binding names
        // no prim, which ends the search all the same.
        let mut bound: Vec<Option<Option<usize>>> = vec![None; all.len()];
        let mut unread_subsets = 0usize;
        for (index, prim) in all.iter().enumerate() {
            let own_binding = if matches!(
                prim.kind.as_str(),
                "" | "Xform" | "Scope" | "SkelRoot" | "Mesh"
            ) {
                material::binding_target(&tree.own(index)).map(|target| tree.find(&target))
            } else {
                None
            };
            bound[index] = own_binding.or_else(|| tree.parent(index).and_then(|p| bound[p]));
            if prim.kind != "Mesh" {
                // A group's own binding makes its material, as the crate
                // reader does for the group's node.
                if let Some(Some(target)) = own_binding {
                    materials.resolve(&tree, &mut document, target, dir)?;
                }
                continue;
            }
            let name = prim.name.clone();
            let body = &text[prim.start..prim.end];
            let Some(points) = array_after(body, "points") else {
                continue;
            };
            let mut positions = parse_points(points, &name)?;
            if positions.is_empty() {
                continue;
            }
            if scale != 1.0 {
                for p in &mut positions {
                    *p = Vec3::new(p.x() * scale, p.y() * scale, p.z() * scale);
                }
            }

            let indices: Vec<u32> = match array_after(body, "faceVertexIndices") {
                Some(b) => non_negative(
                    parse_ints(b, "faceVertexIndices", &name)?,
                    "faceVertexIndices",
                    &name,
                )?,
                None => Vec::new(),
            };
            let counts: Vec<u32> = match array_after(body, "faceVertexCounts") {
                Some(b) => non_negative(
                    parse_ints(b, "faceVertexCounts", &name)?,
                    "faceVertexCounts",
                    &name,
                )?,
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

            // Materials: the node's, from this prim or the nearest ancestor
            // that binds one, and per face from `GeomSubset` children.
            let node_material = match bound[index] {
                Some(Some(target)) => Some(materials.resolve(&tree, &mut document, target, dir)?),
                _ => None,
            };
            let faces = mesh.num_faces();
            let mut per_face: Vec<i64> = Vec::new();
            for &child in tree.children(index) {
                if tree.prim(child).kind != "GeomSubset" {
                    continue;
                }
                let own = tree.own(child);
                if let Some(element) = own
                    .iter()
                    .find_map(|s| material::raw_text(s, "elementType"))
                    && element != "face"
                {
                    unread_subsets += 1;
                    continue;
                }
                let Some(target) = material::binding_target(&own).and_then(|t| tree.find(&t))
                else {
                    continue;
                };
                let material = materials.resolve(&tree, &mut document, target, dir)?;
                if per_face.is_empty() {
                    per_face = vec![-1; faces];
                }
                let subset_name = &tree.prim(child).name;
                let listed = own.iter().find_map(|s| array_after(s, "indices"));
                for face in parse_ints(listed.unwrap_or(""), "indices", subset_name)? {
                    if let Some(slot) = usize::try_from(face).ok().and_then(|f| per_face.get_mut(f))
                        && *slot < 0
                    {
                        *slot = material as i64;
                    }
                }
            }
            if per_face.iter().any(|m| *m >= 0) {
                mesh.attributes
                    .set(names::MATERIAL, Domain::Face, AttributeData::Int(per_face));
            }

            mesh.validate()?;
            document.add_mesh_node(mesh, None)?;
            if let Some(material) = node_material
                && let Some(node) = document.scene.nodes.last_mut()
            {
                node.material = Some(document.materials[material].id);
            }
        }

        if document.meshes.is_empty() {
            return Err(IronError::parse(
                "usda",
                Location::Unknown,
                "the stage contains no Mesh prims",
            ));
        }

        if scale != 1.0 {
            document.record(
                "import_usda",
                format!(
                    "metersPerUnit {metres_per_unit} matches no known unit; coordinates scaled by {scale} into metres"
                ),
            );
        }
        document.record(
            "import_usda",
            format!(
                "{} mesh prim(s), {} material(s); stage declares {} up and metersPerUnit {metres_per_unit}",
                document.meshes.len(),
                document.materials.len(),
                if up_z { "Z" } else { "Y" }
            ),
        );
        let mut unread = materials.unread();
        if unread_subsets > 0 {
            unread.push(format!(
                "{unread_subsets} geometry subset(s) that are not of faces"
            ));
        }
        if !unread.is_empty() {
            document.record("import_usda", format!("not read: {}", unread.join("; ")));
        }
        Ok(document)
    }
}

/// The known unit whose metre value matches, if any.
fn unit_from_metres(metres: f64) -> Option<LengthUnit> {
    [
        LengthUnit::Metre,
        LengthUnit::Centimetre,
        LengthUnit::Millimetre,
        LengthUnit::Kilometre,
        LengthUnit::Inch,
        LengthUnit::Foot,
    ]
    .into_iter()
    .find(|c| (c.to_metres() - metres).abs() <= 1e-9 * c.to_metres())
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

        let looks = write::write_materials(&mut out, &converted);

        // `Scene::flatten`, with the material of the node that places each.
        let mut placed = Vec::new();
        for (node_index, node) in converted.scene.nodes.iter().enumerate() {
            let world = converted.scene.world_transform(node_index);
            for geometry in &node.geometry {
                placed.push((*geometry, world, node.material));
            }
        }
        for (index, (geometry, matrix, node_material)) in placed.iter().enumerate() {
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
            write::write_bindings(&mut out, &looks, *node_material, &mesh);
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
        .map(|c| {
            if c.is_alphanumeric() || c == '_' {
                c
            } else {
                '_'
            }
        })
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
        assert!(
            said.contains("-1"),
            "the error should quote what was in the file: {said}"
        );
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

    const MESH_BODY: &str = "point3f[] points = [(0,0,0), (1,0,0), (0,1,0)]\n\
        int[] faceVertexCounts = [3]\n\
        int[] faceVertexIndices = [0, 1, 2]\n";

    /// `prims` recursed once per nested `def`, so 5000 nested prims overflowed
    /// the stack, which aborts the whole host process instead of returning an
    /// error. This runs on the ordinary test-thread stack.
    #[test]
    fn deeply_nested_prims_do_not_overflow_the_stack() {
        let depth = 5000;
        let mut text = String::from("#usda 1.0\n(\n)\n");
        for _ in 0..depth {
            text.push_str("def Xform \"a\" {\n");
        }
        text.push_str(&format!("def Mesh \"deep\" {{\n{MESH_BODY}}}\n"));
        for _ in 0..depth {
            text.push_str("}\n");
        }
        let doc = read(&text).expect("deep nesting is legal and must read");
        assert_eq!(doc.meshes[0].name, "deep");
    }

    /// A prim with `( customData = { ... } )` metadata had that dictionary
    /// taken for its body, so the mesh vanished ("no Mesh prims").
    #[test]
    fn a_prim_with_metadata_keeps_its_real_body() {
        let text = format!(
            "#usda 1.0\n(\n)\ndef Mesh \"m\" (\n    customData = {{ string a = \"b}}\" }}\n)\n{{\n{MESH_BODY}}}\n"
        );
        let doc = read(&text).unwrap();
        assert_eq!(doc.meshes[0].num_faces(), 1);
    }

    /// Braces inside a string or a comment ended a prim early.
    #[test]
    fn braces_in_strings_and_comments_do_not_end_a_prim() {
        let text = format!(
            "#usda 1.0\n(\n)\ndef Mesh \"m\"\n{{\n# a stray }} in a comment\nstring note = \"}}\"\n{MESH_BODY}}}\n"
        );
        assert_eq!(read(&text).unwrap().meshes[0].num_faces(), 1);
    }

    /// `metersPerUnit = 0.1` matched no known unit and silently became metres,
    /// so the model came out ten times too large.
    #[test]
    fn an_unrecognised_meters_per_unit_scales_the_coordinates() {
        let text = format!(
            "#usda 1.0\n(\n    metersPerUnit = 0.1\n)\ndef Mesh \"m\"\n{{\n{MESH_BODY}}}\n"
        );
        let doc = read(&text).unwrap();
        assert_eq!(doc.frame.unit, LengthUnit::Metre);
        // Half a unit squared, in tenths of a metre.
        assert!((doc.meshes[0].surface_area() - 0.005).abs() < 1e-12);
        assert!(doc.provenance.iter().any(|e| e.detail.contains("0.1")));
    }

    /// `upAxis` was recognised only as the exact text `upAxis = "Z"`.
    #[test]
    fn up_axis_tolerates_whitespace() {
        let text = TRIANGLE.replace("upAxis = \"Z\"", "upAxis=\"Z\"");
        assert_eq!(read(&text).unwrap().frame.up, Axis::ZPos);
    }

    /// `contains` searched the whole file, so a comment saying `upAxis = "Z"`
    /// on a Y-up stage turned it Z-up.
    #[test]
    fn up_axis_in_a_comment_or_string_is_ignored() {
        let text = format!(
            "#usda 1.0\n(\n    upAxis = \"Y\"\n    doc = \"upAxis = \\\"Z\\\"\"\n)\n# upAxis = \"Z\"\ndef Mesh \"m\"\n{{\n{MESH_BODY}}}\n"
        );
        assert_eq!(read(&text).unwrap().frame.up, Axis::YPos);
    }

    /// Unparseable tokens in `points` were dropped, shifting every later
    /// point; a malformed array must be refused.
    #[test]
    fn a_malformed_points_array_is_an_error() {
        let text = "#usda 1.0\ndef Mesh \"m\"\n{\n\
            point3f[] points = [(0,0,0), (1,0,oops), (0,1,0)]\n\
            int[] faceVertexCounts = [3]\n\
            int[] faceVertexIndices = [0, 1, 1]\n}\n";
        assert!(read(text).is_err());
        let short = text.replace("(1,0,oops)", "(1,0)");
        assert!(read(&short).is_err());
    }

    /// Unparseable integers were dropped, shifting every later index.
    #[test]
    fn a_malformed_index_array_is_an_error() {
        let text = format!("#usda 1.0\ndef Mesh \"m\"\n{{\n{MESH_BODY}}}\n")
            .replace("[0, 1, 2]", "[0, 1, 2, 3x]");
        assert!(read(&text).is_err());
    }

    /// `array_after` matched the key anywhere, including in a comment, so a
    /// commented-out array shadowed the real one.
    #[test]
    fn a_commented_out_array_does_not_shadow_the_real_one() {
        let text = format!(
            "#usda 1.0\ndef Mesh \"m\"\n{{\n# point3f[] points = [(9,9,9)]\n{MESH_BODY}}}\n"
        );
        let doc = read(&text).unwrap();
        assert_eq!(doc.meshes[0].num_faces(), 1);
        assert!((doc.meshes[0].surface_area() - 0.5).abs() < 1e-12);
    }
}
