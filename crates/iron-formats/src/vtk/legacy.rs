//! The legacy `.vtk` reader: a keyword-driven stream of ASCII or big-endian
//! binary sections.

use super::{
    Array, LINE, POLY_LINE, POLY_VERTEX, POLYGON, Piece, Role, TRIANGLE_STRIP, VERTEX, error,
    to_index,
};
use crate::format::reserve_for;
use iron_core::{IronError, Location, Result};

/// A numeric element type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Ty {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    I64,
    U64,
    F32,
    F64,
}

impl Ty {
    pub(super) fn legacy(name: &str) -> Option<Ty> {
        Some(match name.to_ascii_lowercase().as_str() {
            "char" | "signed_char" | "vtktypeint8" => Ty::I8,
            "unsigned_char" | "vtktypeuint8" => Ty::U8,
            "short" | "vtktypeint16" => Ty::I16,
            "unsigned_short" | "vtktypeuint16" => Ty::U16,
            "int" | "vtktypeint32" => Ty::I32,
            "unsigned_int" | "vtktypeuint32" => Ty::U32,
            "long" | "vtktypeint64" | "long_long" => Ty::I64,
            "unsigned_long" | "vtktypeuint64" | "unsigned_long_long" => Ty::U64,
            "float" | "vtktypefloat32" => Ty::F32,
            "double" | "vtktypefloat64" => Ty::F64,
            _ => return None,
        })
    }

    pub(super) fn size(self) -> usize {
        match self {
            Ty::I8 | Ty::U8 => 1,
            Ty::I16 | Ty::U16 => 2,
            Ty::I32 | Ty::U32 | Ty::F32 => 4,
            Ty::I64 | Ty::U64 | Ty::F64 => 8,
        }
    }

    pub(super) fn is_integer(self) -> bool {
        !matches!(self, Ty::F32 | Ty::F64)
    }

    /// Decode `bytes` (a whole number of elements) to `f64`.
    pub(super) fn decode(self, bytes: &[u8], big_endian: bool) -> Vec<f64> {
        macro_rules! run {
            ($t:ty, $n:expr) => {
                bytes
                    .chunks_exact($n)
                    .map(|c| {
                        let mut a = [0u8; $n];
                        a.copy_from_slice(c);
                        (if big_endian {
                            <$t>::from_be_bytes(a)
                        } else {
                            <$t>::from_le_bytes(a)
                        }) as f64
                    })
                    .collect()
            };
        }
        match self {
            Ty::I8 => bytes.iter().map(|b| f64::from(*b as i8)).collect(),
            Ty::U8 => bytes.iter().map(|b| f64::from(*b)).collect(),
            Ty::I16 => run!(i16, 2),
            Ty::U16 => run!(u16, 2),
            Ty::I32 => run!(i32, 4),
            Ty::U32 => run!(u32, 4),
            Ty::I64 => run!(i64, 8),
            Ty::U64 => run!(u64, 8),
            Ty::F32 => run!(f32, 4),
            Ty::F64 => run!(f64, 8),
        }
    }
}

struct Reader<'a> {
    bytes: &'a [u8],
    pos: usize,
    binary: bool,
}

impl<'a> Reader<'a> {
    fn fail(&self, detail: impl Into<String>) -> IronError {
        error(Location::Byte(self.pos), detail)
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    fn token(&mut self) -> Option<&'a str> {
        self.skip_ws();
        let start = self.pos;
        while self.pos < self.bytes.len() && !self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
        if start == self.pos {
            return None;
        }
        std::str::from_utf8(&self.bytes[start..self.pos]).ok()
    }

    /// The rest of the current line, split into words; consumes the newline.
    fn line_words(&mut self) -> Vec<&'a str> {
        let start = self.pos;
        while self.pos < self.bytes.len() && self.bytes[self.pos] != b'\n' {
            self.pos += 1;
        }
        let line = &self.bytes[start..self.pos];
        if self.pos < self.bytes.len() {
            self.pos += 1;
        }
        std::str::from_utf8(line)
            .unwrap_or("")
            .split_whitespace()
            .collect()
    }

    fn count(&self, word: Option<&&str>, what: &str) -> Result<usize> {
        word.and_then(|w| w.parse::<usize>().ok())
            .ok_or_else(|| self.fail(format!("expected a count for {what}")))
    }

    fn ty(&self, word: Option<&&str>) -> Result<Ty> {
        let name = word.ok_or_else(|| self.fail("a data type is missing"))?;
        Ty::legacy(name).ok_or_else(|| {
            self.fail(format!(
                "the data type `{name}` is not supported (bit and string arrays are not read)"
            ))
        })
    }

    fn values(&mut self, ty: Ty, count: usize) -> Result<Vec<f64>> {
        if self.binary {
            let need = count
                .checked_mul(ty.size())
                .filter(|n| *n <= self.bytes.len() - self.pos)
                .ok_or_else(|| self.fail("the file ends inside a binary data block"))?;
            let out = ty.decode(&self.bytes[self.pos..self.pos + need], true);
            self.pos += need;
            return Ok(out);
        }
        let mut out = Vec::with_capacity(reserve_for(count, (self.bytes.len() - self.pos) / 2));
        for _ in 0..count {
            let token = self
                .token()
                .ok_or_else(|| self.fail("the file ends inside a data block"))?;
            out.push(
                token
                    .parse::<f64>()
                    .map_err(|_| self.fail(format!("`{token}` is not a number")))?,
            );
        }
        Ok(out)
    }
}

/// One of the cell sections, still in its on-disk shape.
struct Cells {
    ends: Vec<f64>,
    conn: Vec<f64>,
}

fn read_cells(r: &mut Reader, words: &[&str], keyword: &str) -> Result<Cells> {
    let n = r.count(words.first(), keyword)?;
    let size = r.count(words.get(1), keyword)?;
    // VTK 5.1 and later: OFFSETS and CONNECTIVITY arrays, `n` offsets (cells + 1).
    let save = r.pos;
    if r.token() == Some("OFFSETS") {
        let ty = {
            let w = r.line_words();
            r.ty(w.first())?
        };
        let offsets = r.values(ty, n)?;
        if r.token() != Some("CONNECTIVITY") {
            return Err(r.fail("OFFSETS is not followed by CONNECTIVITY"));
        }
        let ty = {
            let w = r.line_words();
            r.ty(w.first())?
        };
        let conn = r.values(ty, size)?;
        // The first offset is 0; the remaining ones are the cell ends.
        let ends = offsets.get(1..).unwrap_or(&[]).to_vec();
        return Ok(Cells { ends, conn });
    }
    r.pos = save;
    // The original layout: `count id id id ...` for each cell, `size` ints in all.
    let flat = r.values(Ty::I32, size)?;
    let mut ends = Vec::with_capacity(reserve_for(n, flat.len()));
    let mut conn = Vec::with_capacity(flat.len());
    let mut at = 0usize;
    while at < flat.len() {
        let count =
            to_index(flat[at]).ok_or_else(|| r.fail("a cell has an invalid size"))? as usize;
        let end = at + 1 + count;
        if end > flat.len() {
            return Err(r.fail("a cell runs past the end of its section"));
        }
        conn.extend_from_slice(&flat[at + 1..end]);
        ends.push(conn.len() as f64);
        at = end;
    }
    if ends.len() != n {
        return Err(r.fail(format!(
            "{keyword} declares {n} cells but holds {}",
            ends.len()
        )));
    }
    Ok(Cells { ends, conn })
}

fn array(name: &str, comps: usize, data: Vec<f64>, role: Role, ty: Option<Ty>) -> Array {
    Array {
        name: name.to_string(),
        comps,
        data,
        role,
        integer: ty.is_some_and(Ty::is_integer),
    }
}

/// One attribute section after POINT_DATA / CELL_DATA. Returns whether the
/// keyword was one of them.
fn attribute(
    r: &mut Reader,
    keyword: &str,
    count: usize,
    out: &mut Vec<Array>,
    notes: &mut Vec<String>,
) -> Result<bool> {
    if !matches!(
        keyword,
        "SCALARS"
            | "COLOR_SCALARS"
            | "LOOKUP_TABLE"
            | "VECTORS"
            | "NORMALS"
            | "TENSORS"
            | "TEXTURE_COORDINATES"
            | "FIELD"
    ) {
        return Ok(false);
    }
    let words = r.line_words();
    match keyword {
        "SCALARS" => {
            let name = *words.first().ok_or_else(|| r.fail("SCALARS has no name"))?;
            let ty = r.ty(words.get(1))?;
            let comps = words.get(2).and_then(|w| w.parse().ok()).unwrap_or(1usize);
            if comps == 0 || comps > 1024 {
                return Err(r.fail("SCALARS has an invalid component count"));
            }
            // `LOOKUP_TABLE name` is part of the section, though some writers omit it.
            let save = r.pos;
            if r.token() == Some("LOOKUP_TABLE") {
                r.line_words();
            } else {
                r.pos = save;
            }
            let data = r.values(ty, count.saturating_mul(comps))?;
            out.push(array(name, comps, data, Role::Generic, Some(ty)));
        }
        "COLOR_SCALARS" => {
            let name = *words
                .first()
                .ok_or_else(|| r.fail("COLOR_SCALARS has no name"))?;
            let comps = r.count(words.get(1), "COLOR_SCALARS")?;
            if comps == 0 || comps > 1024 {
                return Err(r.fail("COLOR_SCALARS has an invalid component count"));
            }
            let ty = if r.binary { Ty::U8 } else { Ty::F32 };
            let mut data = r.values(ty, count.saturating_mul(comps))?;
            if r.binary {
                data.iter_mut().for_each(|v| *v /= 255.0);
            }
            out.push(array(name, comps, data, Role::Color, None));
        }
        "LOOKUP_TABLE" => {
            let n = r.count(words.get(1), "LOOKUP_TABLE")?;
            let ty = if r.binary { Ty::U8 } else { Ty::F32 };
            r.values(ty, n.saturating_mul(4))?;
            notes.push("lookup tables ignored".into());
        }
        "VECTORS" | "NORMALS" | "TENSORS" => {
            let name = *words.first().ok_or_else(|| r.fail("array has no name"))?;
            let ty = r.ty(words.get(1))?;
            let comps = if keyword == "TENSORS" { 9 } else { 3 };
            let data = r.values(ty, count.saturating_mul(comps))?;
            let role = if keyword == "NORMALS" {
                Role::Normal
            } else {
                Role::Generic
            };
            out.push(array(name, comps, data, role, None));
        }
        "TEXTURE_COORDINATES" => {
            let name = *words.first().ok_or_else(|| r.fail("array has no name"))?;
            let comps = r.count(words.get(1), "TEXTURE_COORDINATES")?;
            let ty = r.ty(words.get(2))?;
            if comps == 0 || comps > 3 {
                return Err(r.fail("texture coordinates must have 1 to 3 components"));
            }
            let data = r.values(ty, count.saturating_mul(comps))?;
            out.push(array(name, comps, data, Role::Uv, None));
        }
        "FIELD" => {
            let n = r.count(words.get(1), "FIELD")?;
            for _ in 0..n {
                let head = r.token().map(str::to_string);
                let Some(name) = head else {
                    return Err(r.fail("the file ends inside a FIELD"));
                };
                let rest = r.line_words();
                let comps = r.count(rest.first(), "a field array")?;
                let tuples = r.count(rest.get(1), "a field array")?;
                let ty = r.ty(rest.get(2))?;
                if comps == 0 || comps > 1024 {
                    return Err(r.fail("a field array has an invalid component count"));
                }
                let data = r.values(ty, tuples.saturating_mul(comps))?;
                out.push(array(&name, comps, data, Role::Generic, Some(ty)));
            }
        }
        _ => return Ok(false),
    }
    Ok(true)
}

pub(super) fn parse(bytes: &[u8]) -> Result<Piece> {
    if !bytes.starts_with(b"# vtk DataFile") {
        return Err(error(
            Location::Line(1),
            "a legacy VTK file begins with `# vtk DataFile Version x.y`",
        ));
    }
    let mut r = Reader {
        bytes,
        pos: 0,
        binary: false,
    };
    r.line_words();
    r.line_words(); // the title, which may be empty
    let encoding = r.line_words();
    r.binary = match encoding.first().map(|w| w.to_ascii_uppercase()).as_deref() {
        Some("ASCII") => false,
        Some("BINARY") => true,
        _ => {
            return Err(error(
                Location::Line(3),
                "the third line must be ASCII or BINARY",
            ));
        }
    };

    let mut piece = Piece::new();
    let mut groups: Vec<(u8, Cells)> = Vec::new(); // polydata sections, by keyword
    let mut grid_cells: Option<Cells> = None;
    let mut cell_types: Option<Vec<f64>> = None;
    let mut dataset = String::new();
    // Which data block attributes go to, and the tuple count it declares.
    let mut target: Option<(bool, usize)> = None;
    let mut notes = Vec::new();

    while let Some(keyword) = r.token() {
        let key = keyword.to_ascii_uppercase();
        if let Some((is_point, n)) = target
            && !piece.points.is_empty()
        {
            let mut out = Vec::new();
            match attribute(&mut r, &key, n, &mut out, &mut notes) {
                Ok(true) => {
                    if is_point {
                        piece.point_data.extend(out);
                    } else {
                        piece.cell_data.extend(out);
                    }
                    continue;
                }
                Ok(false) => {}
                Err(e) => {
                    // The geometry is already in hand; keep it and say what was lost.
                    notes.push(format!("data after this point was not read: {e}"));
                    break;
                }
            }
            // `attribute` consumed the rest of the line; step back over it for
            // the keywords that follow below.
        }
        match key.as_str() {
            "DATASET" => {
                dataset = r
                    .line_words()
                    .first()
                    .copied()
                    .unwrap_or("")
                    .to_ascii_uppercase();
                if dataset != "POLYDATA" && dataset != "UNSTRUCTURED_GRID" {
                    return Err(r.fail(format!(
                        "DATASET {dataset} is not supported; this reader handles POLYDATA and UNSTRUCTURED_GRID"
                    )));
                }
            }
            "POINTS" => {
                let w = r.line_words();
                let n = r.count(w.first(), "POINTS")?;
                let ty = r.ty(w.get(1))?;
                piece.points = r.values(ty, n.saturating_mul(3))?;
            }
            "VERTICES" | "LINES" | "POLYGONS" | "TRIANGLE_STRIPS" | "CELLS" => {
                let w = r.line_words();
                let cells = read_cells(&mut r, &w, &key)?;
                match key.as_str() {
                    "VERTICES" => groups.push((0, cells)),
                    "LINES" => groups.push((1, cells)),
                    "POLYGONS" => groups.push((2, cells)),
                    "TRIANGLE_STRIPS" => groups.push((3, cells)),
                    _ => grid_cells = Some(cells),
                }
            }
            "CELL_TYPES" => {
                let w = r.line_words();
                let n = r.count(w.first(), "CELL_TYPES")?;
                cell_types = Some(r.values(super::legacy::Ty::I32, n)?);
            }
            "POINT_DATA" | "CELL_DATA" => {
                let w = r.line_words();
                target = Some((key == "POINT_DATA", r.count(w.first(), &key)?));
            }
            "METADATA" => {
                // Free-form lines up to a blank one; the first is the keyword's own.
                r.line_words();
                loop {
                    let line = r.line_words();
                    if line.is_empty() {
                        break;
                    }
                }
            }
            "FIELD" => {
                // A FIELD outside POINT_DATA/CELL_DATA belongs to the dataset;
                // it is read to stay in step, and not kept.
                let mut scratch = Vec::new();
                attribute(&mut r, "FIELD", 0, &mut scratch, &mut notes)?;
                notes.push("dataset-level field data ignored".into());
            }
            other => {
                return Err(r.fail(format!("unrecognised keyword `{other}`")));
            }
        }
    }

    if dataset.is_empty() {
        return Err(error(Location::Unknown, "the file has no DATASET line"));
    }
    if piece.points.is_empty() {
        return Err(error(Location::Unknown, "the file has no POINTS section"));
    }

    if dataset == "POLYDATA" {
        // VTK numbers cells verts, lines, polys, strips whatever order they were written in.
        groups.sort_by_key(|(k, _)| *k);
        for (kind, cells) in &groups {
            let ty: fn(usize, usize) -> u8 = match kind {
                0 => |_, n| if n == 1 { VERTEX } else { POLY_VERTEX },
                1 => |_, n| if n == 2 { LINE } else { POLY_LINE },
                2 => |_, _| POLYGON,
                _ => |_, _| TRIANGLE_STRIP,
            };
            piece.add_cells(&cells.ends, &cells.conn, &ty)?;
        }
    } else if let Some(cells) = grid_cells {
        let Some(types) = cell_types else {
            return Err(error(Location::Unknown, "CELLS has no CELL_TYPES"));
        };
        if types.len() != cells.ends.len() {
            return Err(error(
                Location::Unknown,
                format!(
                    "CELL_TYPES lists {} cells but CELLS holds {}",
                    types.len(),
                    cells.ends.len()
                ),
            ));
        }
        let types: Vec<u8> = types.iter().map(|t| *t as u8).collect();
        piece.add_cells(&cells.ends, &cells.conn, &|i, _| types[i])?;
    }
    piece.notes.extend(notes);
    Ok(piece)
}
