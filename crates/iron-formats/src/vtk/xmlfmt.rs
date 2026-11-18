//! The XML VTK formats: `.vtp` and `.vtu`.

use super::legacy::Ty;
use super::{
    Array, LINE, POLY_LINE, POLY_VERTEX, POLYGON, Piece, Role, TRIANGLE_STRIP, VERTEX, error,
};
use iron_codec::xml::{Document as Xml, Node};
use iron_core::{Location, Result};

/// Decode standard base64. Padding is optional; anything outside the alphabet is an error.
pub(super) fn base64_decode(text: &[u8]) -> Result<Vec<u8>> {
    let mut out = Vec::with_capacity(text.len() / 4 * 3 + 3);
    let (mut acc, mut bits) = (0u32, 0u32);
    for &c in text {
        let v = match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            b'=' => break,
            b' ' | b'\t' | b'\r' | b'\n' => continue,
            _ => return Err(error(Location::Unknown, "invalid base64 character")),
        };
        acc = (acc << 6) | u32::from(v);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((acc >> bits) as u8);
            acc &= (1 << bits) - 1;
        }
    }
    Ok(out)
}

/// Bytes of the binary payload, either raw or base64 with each block encoded on its own.
struct Stream<'a> {
    data: &'a [u8],
    pos: usize,
    base64: bool,
}

impl Stream<'_> {
    fn take(&mut self, n: usize) -> Result<Vec<u8>> {
        let chars = if self.base64 {
            n.div_ceil(3).checked_mul(4)
        } else {
            Some(n)
        };
        let end = chars
            .and_then(|c| self.pos.checked_add(c))
            .filter(|e| *e <= self.data.len())
            .ok_or_else(|| error(Location::Unknown, "binary data ends early"))?;
        let slice = &self.data[self.pos..end];
        self.pos = end;
        if !self.base64 {
            return Ok(slice.to_vec());
        }
        let mut bytes = base64_decode(slice)?;
        if bytes.len() < n {
            return Err(error(Location::Unknown, "base64 block is too short"));
        }
        bytes.truncate(n);
        Ok(bytes)
    }
}

/// How a `.vtu`/`.vtp` file compresses its binary arrays, per block.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Compressor {
    None,
    /// `vtkZLibDataCompressor`: each block is a zlib stream.
    Zlib,
    /// `vtkLZMADataCompressor`: each block is a complete `.xz` stream.
    Lzma,
    /// `vtkLZ4DataCompressor`: each block is a raw LZ4 block.
    Lz4,
}

impl Compressor {
    fn inflate(self, block: &[u8], expect: usize) -> Result<Vec<u8>> {
        let out = match self {
            Self::Zlib => iron_codec::inflate::zlib_decompress(block, expect)
                .map_err(|e| error(Location::Unknown, format!("zlib block failed: {e}")))?,
            Self::Lzma => iron_codec::lzma::xz_decompress(block, expect)
                .map_err(|e| error(Location::Unknown, format!("LZMA block failed: {e}")))?,
            Self::Lz4 => iron_codec::lz4::lz4_block_decompress(block, expect)
                .map_err(|e| error(Location::Unknown, format!("LZ4 block failed: {e}")))?,
            Self::None => block.to_vec(),
        };
        if out.len() != expect {
            return Err(error(
                Location::Unknown,
                format!(
                    "compressed block holds {} bytes, expected {expect}",
                    out.len()
                ),
            ));
        }
        Ok(out)
    }
}

struct Context {
    big_endian: bool,
    header: usize,
    compressor: Compressor,
    appended: Option<(Vec<u8>, bool)>,
}

fn uint(bytes: &[u8]) -> usize {
    let mut v = 0u64;
    for (i, b) in bytes.iter().enumerate() {
        v |= u64::from(*b) << (8 * i);
    }
    usize::try_from(v).unwrap_or(usize::MAX)
}

impl Context {
    fn word(&self, bytes: &[u8]) -> usize {
        if self.big_endian {
            let mut rev = bytes.to_vec();
            rev.reverse();
            uint(&rev)
        } else {
            uint(bytes)
        }
    }

    /// The payload of one array: header, and compressed blocks if any.
    fn read_block(&self, s: &mut Stream) -> Result<Vec<u8>> {
        let hs = self.header;
        // In base64 an uncompressed array is one run (header, then data); a
        // compressed one is the block table as one run and all blocks as a second.
        if self.compressor == Compressor::None {
            let start = s.pos;
            let size = self.word(&s.take(hs)?);
            s.pos = start;
            let mut all = s.take(hs.saturating_add(size))?;
            all.drain(..hs);
            return Ok(all);
        }
        let start = s.pos;
        let first = s.take(3 * hs)?;
        let blocks = self.word(&first[..hs]);
        let block_size = self.word(&first[hs..2 * hs]);
        let last = self.word(&first[2 * hs..]);
        s.pos = start;
        let table_len = blocks
            .checked_add(3)
            .and_then(|n| n.checked_mul(hs))
            .ok_or_else(|| error(Location::Unknown, "compressed block table is too large"))?;
        let table = s.take(table_len)?;
        let mut sizes = Vec::new();
        let mut total = 0usize;
        for b in 0..blocks {
            let at = (3 + b) * hs;
            let n = self.word(&table[at..at + hs]);
            total = total
                .checked_add(n)
                .ok_or_else(|| error(Location::Unknown, "compressed size overflows"))?;
            sizes.push(n);
        }
        let all = s.take(total)?;
        let (mut out, mut at) = (Vec::new(), 0usize);
        for (b, n) in sizes.iter().enumerate() {
            let expect = if b + 1 == blocks && last != 0 {
                last
            } else {
                block_size
            };
            let inflated = self.compressor.inflate(&all[at..at + n], expect)?;
            out.extend_from_slice(&inflated);
            at += n;
        }
        Ok(out)
    }
}

fn ty_of(name: &str) -> Result<Ty> {
    Ok(match name {
        "Int8" => Ty::I8,
        "UInt8" => Ty::U8,
        "Int16" => Ty::I16,
        "UInt16" => Ty::U16,
        "Int32" => Ty::I32,
        "UInt32" => Ty::U32,
        "Int64" => Ty::I64,
        "UInt64" => Ty::U64,
        "Float32" => Ty::F32,
        "Float64" => Ty::F64,
        other => {
            return Err(error(
                Location::Unknown,
                format!("DataArray type `{other}` is not supported"),
            ));
        }
    })
}

fn text_of(node: Node) -> String {
    node.children()
        .filter(|c| c.is_text())
        .filter_map(|c| c.text())
        .collect()
}

/// A decoded DataArray: values, component count, source type.
struct Raw {
    name: String,
    comps: usize,
    data: Vec<f64>,
    ty: Ty,
}

fn read_array(ctx: &Context, node: Node) -> Result<Raw> {
    let ty = ty_of(node.attribute("type").unwrap_or(""))?;
    let comps = match node.attribute("NumberOfComponents") {
        None => 1,
        Some(c) => c
            .trim()
            .parse::<usize>()
            .ok()
            .filter(|c| (1..=1024).contains(c))
            .ok_or_else(|| error(Location::Unknown, "invalid NumberOfComponents"))?,
    };
    let name = node.attribute("Name").unwrap_or("").to_string();
    let bytes = match node.attribute("format").unwrap_or("ascii") {
        "ascii" => {
            let text = text_of(node);
            let mut data = Vec::new();
            for token in text.split_whitespace() {
                data.push(token.parse::<f64>().map_err(|_| {
                    error(
                        Location::Unknown,
                        format!("`{token}` in array `{name}` is not a number"),
                    )
                })?);
            }
            return Ok(Raw {
                name,
                comps,
                data,
                ty,
            });
        }
        "binary" => {
            let text = text_of(node);
            let clean: Vec<u8> = text.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
            let mut s = Stream {
                data: &clean,
                pos: 0,
                base64: true,
            };
            ctx.read_block(&mut s)?
        }
        "appended" => {
            let Some((data, base64)) = &ctx.appended else {
                return Err(error(
                    Location::Unknown,
                    "an array is appended, but the file has no AppendedData",
                ));
            };
            let offset = node
                .attribute("offset")
                .and_then(|o| o.trim().parse::<usize>().ok())
                .filter(|o| *o <= data.len())
                .ok_or_else(|| error(Location::Unknown, "invalid appended-data offset"))?;
            let mut s = Stream {
                data,
                pos: offset,
                base64: *base64,
            };
            ctx.read_block(&mut s)?
        }
        other => {
            return Err(error(
                Location::Unknown,
                format!("DataArray format `{other}` is not supported"),
            ));
        }
    };
    if bytes.len() % ty.size() != 0 {
        return Err(error(
            Location::Unknown,
            format!("array `{name}` is not a whole number of elements"),
        ));
    }
    Ok(Raw {
        name,
        comps,
        data: ty.decode(&bytes, ctx.big_endian),
        ty,
    })
}

fn child<'a, 'b>(node: Node<'a, 'b>, name: &str) -> Option<Node<'a, 'b>> {
    node.children()
        .find(|c| c.is_element() && c.has_tag_name(name))
}

fn arrays<'a, 'b>(node: Node<'a, 'b>) -> impl Iterator<Item = Node<'a, 'b>> {
    node.children()
        .filter(|c| c.is_element() && c.has_tag_name("DataArray"))
}

fn named(ctx: &Context, node: Node, name: &str) -> Result<Option<Raw>> {
    for a in arrays(node) {
        if a.attribute("Name") == Some(name) {
            return read_array(ctx, a).map(Some);
        }
    }
    Ok(None)
}

fn count_attr(piece: Node, name: &str) -> Result<usize> {
    piece
        .attribute(name)
        .and_then(|v| v.trim().parse::<usize>().ok())
        .ok_or_else(|| error(Location::Unknown, format!("Piece has no valid {name}")))
}

fn attributes(ctx: &Context, node: Option<Node>, out: &mut Vec<Array>) -> Result<()> {
    let Some(node) = node else { return Ok(()) };
    let pick = |key: &str| node.attribute(key).map(str::to_string);
    let (normals, tcoords) = (pick("Normals"), pick("TCoords"));
    for a in arrays(node) {
        let raw = read_array(ctx, a)?;
        let lower = raw.name.to_ascii_lowercase();
        let (mut role, mut data) = (Role::Generic, raw.data);
        if raw.comps == 3
            && (normals.as_deref() == Some(raw.name.as_str()) || raw.name == "Normals")
        {
            role = Role::Normal;
        } else if raw.comps == 2
            && (tcoords.as_deref() == Some(raw.name.as_str())
                || raw.name == "TextureCoordinates"
                || raw.name == "TCoords")
        {
            role = Role::Uv;
        } else if raw.ty == Ty::U8
            && (raw.comps == 3 || raw.comps == 4)
            && (lower.contains("color") || lower.contains("rgb"))
        {
            role = Role::Color;
            data.iter_mut().for_each(|v| *v /= 255.0);
        }
        out.push(Array {
            name: raw.name,
            comps: raw.comps,
            data,
            role,
            integer: raw.ty.is_integer(),
        });
    }
    Ok(())
}

fn parse_piece(ctx: &Context, node: Node, grid: bool) -> Result<Piece> {
    let mut piece = Piece::new();
    let n_points = count_attr(node, "NumberOfPoints")?;
    let points = child(node, "Points")
        .and_then(|p| arrays(p).next())
        .map(|a| read_array(ctx, a))
        .transpose()?;
    if let Some(p) = points {
        if p.comps != 3 {
            return Err(error(Location::Unknown, "Points must have 3 components"));
        }
        piece.points = p.data;
    }
    if piece.points.len() != n_points.saturating_mul(3) {
        return Err(error(
            Location::Unknown,
            format!(
                "Piece declares {n_points} points but holds {}",
                piece.points.len() / 3
            ),
        ));
    }

    if grid {
        let n_cells = count_attr(node, "NumberOfCells")?;
        if let Some(cells) = child(node, "Cells") {
            let conn = named(ctx, cells, "connectivity")?;
            let offsets = named(ctx, cells, "offsets")?;
            let types = named(ctx, cells, "types")?;
            if let (Some(conn), Some(offsets), Some(types)) = (conn, offsets, types) {
                if offsets.data.len() != n_cells || types.data.len() != n_cells {
                    return Err(error(
                        Location::Unknown,
                        format!("Piece declares {n_cells} cells but its arrays disagree"),
                    ));
                }
                let types: Vec<u8> = types.data.iter().map(|t| *t as u8).collect();
                piece.add_cells(&offsets.data, &conn.data, &|i, _| types[i])?;
            } else if n_cells > 0 {
                return Err(error(
                    Location::Unknown,
                    "Cells lacks connectivity, offsets or types",
                ));
            }
        } else if n_cells > 0 {
            return Err(error(Location::Unknown, "the Piece has no Cells element"));
        }
        if let Some(cells) = child(node, "Cells")
            && named_exists(cells, "faces")
        {
            piece
                .notes
                .push("polyhedron face streams ignored".to_string());
        }
    } else {
        for (tag, count_name, ty) in [
            ("Verts", "NumberOfVerts", 0u8),
            ("Lines", "NumberOfLines", 1),
            ("Polys", "NumberOfPolys", 2),
            ("Strips", "NumberOfStrips", 3),
        ] {
            let declared = node
                .attribute(count_name)
                .and_then(|v| v.trim().parse::<usize>().ok())
                .unwrap_or(0);
            let Some(group) = child(node, tag) else {
                if declared > 0 {
                    return Err(error(
                        Location::Unknown,
                        format!("Piece declares {declared} cells in {tag}, which is missing"),
                    ));
                }
                continue;
            };
            let conn = named(ctx, group, "connectivity")?;
            let offsets = named(ctx, group, "offsets")?;
            let (Some(conn), Some(offsets)) = (conn, offsets) else {
                return Err(error(
                    Location::Unknown,
                    format!("{tag} lacks connectivity or offsets"),
                ));
            };
            if offsets.data.len() != declared {
                return Err(error(
                    Location::Unknown,
                    format!(
                        "{count_name} is {declared} but {tag} holds {} cells",
                        offsets.data.len()
                    ),
                ));
            }
            let f: fn(usize, usize) -> u8 = match ty {
                0 => |_, n| if n == 1 { VERTEX } else { POLY_VERTEX },
                1 => |_, n| if n == 2 { LINE } else { POLY_LINE },
                2 => |_, _| POLYGON,
                _ => |_, _| TRIANGLE_STRIP,
            };
            piece.add_cells(&offsets.data, &conn.data, &f)?;
        }
    }

    attributes(ctx, child(node, "PointData"), &mut piece.point_data)?;
    attributes(ctx, child(node, "CellData"), &mut piece.cell_data)?;
    if let Some(f) = child(node, "FieldData")
        && arrays(f).next().is_some()
    {
        piece.notes.push("field data ignored".to_string());
    }
    Ok(piece)
}

fn named_exists(node: Node, name: &str) -> bool {
    arrays(node).any(|a| a.attribute("Name") == Some(name))
}

fn find(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack.windows(needle.len()).position(|w| w == needle)
}

pub(super) fn parse(bytes: &[u8]) -> Result<Piece> {
    // The XML part ends where AppendedData begins: raw appended bytes are not XML.
    let split = find(bytes, b"<AppendedData");
    let xml_bytes = &bytes[..split.unwrap_or(bytes.len())];
    let mut text = String::from_utf8_lossy(xml_bytes).into_owned();
    if split.is_some() {
        text.push_str("</VTKFile>");
    }
    let doc = Xml::parse(&text)
        .map_err(|e| error(Location::Unknown, format!("the XML is malformed: {e}")))?;
    let root = doc.root_element();
    if !root.has_tag_name("VTKFile") {
        return Err(error(Location::Unknown, "the root element is not VTKFile"));
    }
    let kind = root.attribute("type").unwrap_or("");
    let grid = match kind {
        "PolyData" => false,
        "UnstructuredGrid" => true,
        other => {
            return Err(error(
                Location::Unknown,
                format!(
                    "VTK XML type `{other}` is not supported; this reader handles PolyData and UnstructuredGrid"
                ),
            ));
        }
    };
    let header = match root.attribute("header_type").unwrap_or("UInt32") {
        "UInt32" => 4,
        "UInt64" => 8,
        other => {
            return Err(error(
                Location::Unknown,
                format!("header_type `{other}` is not supported"),
            ));
        }
    };
    let compressor = match root.attribute("compressor") {
        None | Some("") => Compressor::None,
        Some("vtkZLibDataCompressor") => Compressor::Zlib,
        Some("vtkLZMADataCompressor") => Compressor::Lzma,
        Some("vtkLZ4DataCompressor") => Compressor::Lz4,
        Some(other) => {
            return Err(error(
                Location::Unknown,
                format!("compressor `{other}` is not supported; only zlib, LZMA and LZ4 are"),
            ));
        }
    };
    let big_endian = match root.attribute("byte_order").unwrap_or("LittleEndian") {
        "LittleEndian" => false,
        "BigEndian" => true,
        other => {
            return Err(error(
                Location::Unknown,
                format!("byte_order `{other}` is not recognised"),
            ));
        }
    };

    let mut appended = None;
    if let Some(at) = split {
        let rest = &bytes[at..];
        let tag_end = find(rest, b">")
            .ok_or_else(|| error(Location::Byte(at), "AppendedData tag is not closed"))?;
        let tag = String::from_utf8_lossy(&rest[..tag_end]);
        let base64 = tag.contains("base64");
        let after = &rest[tag_end + 1..];
        let skip = after.iter().take_while(|b| b.is_ascii_whitespace()).count();
        if after.get(skip) != Some(&b'_') {
            return Err(error(
                Location::Byte(at),
                "AppendedData does not begin with `_`",
            ));
        }
        let mut data = &after[skip + 1..];
        if let Some(end) = data.windows(15).rposition(|w| w == b"</AppendedData>") {
            data = &data[..end];
        }
        let data = if base64 {
            data.iter()
                .copied()
                .filter(|b| !b.is_ascii_whitespace())
                .collect()
        } else {
            data.to_vec()
        };
        appended = Some((data, base64));
    }
    let ctx = Context {
        big_endian,
        header,
        compressor,
        appended,
    };

    let dataset = child(root, kind)
        .ok_or_else(|| error(Location::Unknown, format!("the file has no {kind} element")))?;
    let mut merged = Piece::new();
    let mut pieces = 0;
    for piece in dataset
        .children()
        .filter(|c| c.is_element() && c.has_tag_name("Piece"))
    {
        let mut p = parse_piece(&ctx, piece, grid)?;
        p.finish()?;
        merged.merge(p)?;
        pieces += 1;
    }
    if pieces == 0 {
        return Err(error(Location::Unknown, "the file has no Piece"));
    }
    if pieces > 1 {
        merged.notes.push(format!("{pieces} pieces concatenated"));
    }
    Ok(merged)
}
