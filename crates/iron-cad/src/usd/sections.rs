//! The structural sections of a USDC layer: the table of contents and the
//! TOKENS, STRINGS, FIELDS, FIELDSETS, PATHS and SPECS tables.
//!
//! Follows cadmpeg-codec-usd 0.6.12 `usdc/sections.rs` and `layout.rs`
//! (spec sections 9.2 and 9.5). The code was modified: sections are slices
//! of the layer, every table is charged to a [`Budget`] and capped, and the
//! derived indexes the stage needs (the spec of each path, the children of
//! each path) are built here once instead of through text paths.
//!
//! The table of contents names the sections. Together the tables describe
//! every spec of the layer as a path, a spec type, and a run of fields; each
//! field is a token and a value representation.

use super::cursor::{Budget, Cursor, filled, malformed, malformed_at};
use super::framing::{Size, expand};
use super::integers::{self, Width};
use iron_core::Result;

/// A crate version: major, minor, and patch.
pub(crate) type Version = [u8; 3];

/// The version that compresses the structural sections.
const COMPRESSED_STRUCTURE: Version = [0, 4, 0];
/// The version whose path items and specs have no leading padding.
const UNPADDED_RECORDS: Version = [0, 1, 0];
/// The terminator of a field run in FIELDSETS.
pub(crate) const FIELD_RUN_END: u32 = u32::MAX;
/// The bootstrap header's length, and its fields.
const BOOTSTRAP_LEN: usize = 88;
const TOC_OFFSET: usize = 16;
/// A table-of-contents record: a 16-byte name, a start and a size.
const SECTION_LEN: usize = 32;
/// An uncompressed path item: index, element token, bits.
const PATH_ITEM_LEN: usize = 12;
/// Bit of a path item header: the next item is the first child.
const HAS_CHILD: u8 = 1;
/// Bit of a path item header: a sibling follows the subtree.
const HAS_SIBLING: u8 = 1 << 1;
/// Bit of a path item header: the element is a property name.
const IS_PROPERTY: u8 = 1 << 2;
/// The most entries any one table may declare, whatever its bytes allow.
const MAX_TABLE: usize = 1 << 24;

/// Spec types (spec section 9.5).
pub(crate) const SPEC_PRIM: u32 = 6;
pub(crate) const SPEC_VARIANT: u32 = 10;

/// One path of the PATHS section: its parent, and its last element.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct PathNode {
    /// The parent path index; `None` for the absolute root.
    pub(crate) parent: Option<usize>,
    /// The token index of the last element; unused for the root.
    pub(crate) element: usize,
    /// The element is a property name.
    pub(crate) property: bool,
}

/// One spec of the SPECS section.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Spec {
    pub(crate) path: usize,
    pub(crate) field_set: usize,
    pub(crate) kind: u32,
}

/// One field: its name token and its value representation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Field {
    pub(crate) token: usize,
    pub(crate) rep: u64,
}

/// A decoded USDC layer: its tables and the indexes over them.
#[derive(Debug)]
pub(crate) struct Layer<'a> {
    /// The whole layer, for values at file offsets.
    pub(crate) data: &'a [u8],
    pub(crate) version: Version,
    pub(crate) tokens: Vec<String>,
    /// The token index of each string.
    pub(crate) strings: Vec<usize>,
    pub(crate) fields: Vec<Field>,
    /// Field indices in runs, each run ended by [`FIELD_RUN_END`].
    pub(crate) field_sets: Vec<u32>,
    pub(crate) paths: Vec<Option<PathNode>>,
    pub(crate) specs: Vec<Spec>,
    /// The spec at each path, `u32::MAX` for none.
    spec_at: Vec<u32>,
    /// `child_list[child_start[p]..child_start[p + 1]]` are the paths whose
    /// parent is `p`, in path-table order.
    child_start: Vec<u32>,
    child_list: Vec<u32>,
}

fn index(value: u64, what: &str) -> Result<usize> {
    usize::try_from(value).map_err(|_| malformed(format!("corrupt USDC layer: {what}")))
}

fn bad(what: &str) -> iron_core::IronError {
    malformed(format!("corrupt USDC layer: {what}"))
}

/// A count read as `u64` and proven to fit the unread bytes at
/// `min_element_size` bytes an element.
fn count(cur: &mut Cursor<'_>, min_element_size: usize, what: &str) -> Result<usize> {
    let value = cur.u64()?;
    cur.counted(value, min_element_size)
        .ok()
        .filter(|n| *n <= MAX_TABLE)
        .ok_or_else(|| bad(what))
}

/// The table of contents: each section's name and bytes.
fn table_of_contents(data: &[u8]) -> Result<Vec<(String, usize, usize)>> {
    let toc = data
        .get(TOC_OFFSET..TOC_OFFSET + 8)
        .map(|b| i64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]))
        .ok_or_else(|| bad("the bootstrap header is truncated"))?;
    let toc = usize::try_from(toc).map_err(|_| bad("the table offset is negative"))?;
    let mut cur = Cursor::at(data, toc)?;
    let sections = count(&mut cur, SECTION_LEN, "the section count exceeds the table")?;
    let mut out = Vec::new();
    for _ in 0..sections {
        let record = cur.take(SECTION_LEN)?;
        let name: Vec<u8> = record[..16]
            .iter()
            .copied()
            .take_while(|byte| *byte != 0)
            .collect();
        let name = String::from_utf8(name).map_err(|_| bad("a section name is not text"))?;
        let mut rest = Cursor::new(&record[16..]);
        let start = usize::try_from(rest.i64()?).map_err(|_| bad("a section start is negative"))?;
        let size = usize::try_from(rest.i64()?).map_err(|_| bad("a section size is negative"))?;
        let end = start
            .checked_add(size)
            .ok_or_else(|| bad("a section end overflows"))?;
        if end > data.len() {
            return Err(bad("a section is past the end"));
        }
        out.push((name, start, end));
    }
    Ok(out)
}

fn read_tokens(version: Version, section: &[u8], budget: &Budget) -> Result<Vec<String>> {
    let mut cur = Cursor::new(section);
    let declared = cur.u64()?;
    let chars = if version < COMPRESSED_STRUCTURE {
        let size = index(cur.u64()?, "the token bytes exceed the address space")?;
        cur.take(size)?.to_vec()
    } else {
        let uncompressed = index(cur.u64()?, "the token bytes exceed the address space")?;
        let compressed = index(cur.u64()?, "the token bytes exceed the address space")?;
        let compressed = cur.take(compressed)?;
        budget.charge(uncompressed, 1, "the token bytes")?;
        expand(compressed, Size::Exact(uncompressed))?
    };
    // Each token is at least its terminating zero byte.
    let declared = usize::try_from(declared)
        .ok()
        .filter(|n| *n <= chars.len() && *n <= MAX_TABLE)
        .ok_or_else(|| bad("the token count exceeds the token bytes"))?;
    budget.charge(declared, std::mem::size_of::<String>(), "the tokens")?;
    budget.charge(chars.len(), 1, "the tokens")?;
    let mut out = Vec::with_capacity(declared);
    let mut rest = chars.as_slice();
    for _ in 0..declared {
        let end = rest
            .iter()
            .position(|byte| *byte == 0)
            .ok_or_else(|| bad("a token is not terminated"))?;
        out.push(
            String::from_utf8(rest[..end].to_vec())
                .map_err(|_| bad("a token is not UTF-8 text"))?,
        );
        rest = &rest[end + 1..];
    }
    Ok(out)
}

/// A `u64`-counted vector of `u32` values.
fn u32_vector(cur: &mut Cursor<'_>, budget: &Budget, what: &str) -> Result<Vec<u32>> {
    let length = count(cur, 4, what)?;
    budget.charge(length, 4, what)?;
    let mut out = Vec::with_capacity(length);
    for _ in 0..length {
        out.push(cur.u32()?);
    }
    Ok(out)
}

/// A compressed sequence of `u32` values.
fn compressed_u32(cur: &mut Cursor<'_>, count: usize, budget: &Budget) -> Result<Vec<u32>> {
    integers::read(cur, count, Width::Bits32, budget)?
        .into_iter()
        .map(|value| {
            u32::try_from(value.rem_euclid(1 << 32)).map_err(|_| bad("an index is negative"))
        })
        .collect()
}

/// A count of compressed integers: at least two bits each in the coded
/// bytes, which the compressed bytes expand to at most 255 times.
fn compressed_count(cur: &mut Cursor<'_>, what: &str) -> Result<usize> {
    let value = cur.u64()?;
    let reach = cur.remaining().saturating_mul(255 * 4);
    usize::try_from(value)
        .ok()
        .filter(|value| *value <= reach && *value <= MAX_TABLE)
        .ok_or_else(|| bad(what))
}

fn read_fields(version: Version, section: &[u8], budget: &Budget) -> Result<Vec<Field>> {
    let mut cur = Cursor::new(section);
    if version < COMPRESSED_STRUCTURE {
        // Each field is 4 bytes of padding, a token index, and a value
        // representation.
        let length = count(&mut cur, 16, "the field count exceeds the section")?;
        budget.charge(length, 16, "the fields")?;
        let mut out = Vec::with_capacity(length);
        for _ in 0..length {
            cur.take(4)?;
            let token = index(u64::from(cur.u32()?), "a field token")?;
            out.push(Field {
                token,
                rep: cur.u64()?,
            });
        }
        return Ok(out);
    }
    let length = compressed_count(&mut cur, "the field count exceeds the section")?;
    budget.charge(length, 16, "the fields")?;
    let tokens = compressed_u32(&mut cur, length, budget)?;
    let reps_size = index(cur.u64()?, "the field representations")?;
    let reps = cur.take(reps_size)?;
    let size = length
        .checked_mul(8)
        .ok_or_else(|| bad("the field representations overflow"))?;
    let reps = expand(reps, Size::Exact(size))?;
    let mut reps = Cursor::new(&reps);
    let mut out = Vec::with_capacity(length);
    for token in tokens {
        out.push(Field {
            token: index(u64::from(token), "a field token")?,
            rep: reps.u64()?,
        });
    }
    Ok(out)
}

fn read_field_sets(version: Version, section: &[u8], budget: &Budget) -> Result<Vec<u32>> {
    let mut cur = Cursor::new(section);
    if version < COMPRESSED_STRUCTURE {
        return u32_vector(&mut cur, budget, "the field sets");
    }
    let length = compressed_count(&mut cur, "the field-set count exceeds the section")?;
    compressed_u32(&mut cur, length, budget)
}

fn read_specs(version: Version, section: &[u8], budget: &Budget) -> Result<Vec<Spec>> {
    let mut cur = Cursor::new(section);
    if version < COMPRESSED_STRUCTURE {
        let padded = version < UNPADDED_RECORDS;
        let size = if padded { 16 } else { 12 };
        let length = count(&mut cur, size, "the spec count exceeds the section")?;
        budget.charge(length, 24, "the specs")?;
        let mut out = Vec::with_capacity(length);
        for _ in 0..length {
            if padded {
                cur.take(4)?;
            }
            out.push(Spec {
                path: index(u64::from(cur.u32()?), "a spec path")?,
                field_set: index(u64::from(cur.u32()?), "a spec field set")?,
                kind: cur.u32()?,
            });
        }
        return Ok(out);
    }
    let length = compressed_count(&mut cur, "the spec count exceeds the section")?;
    budget.charge(length, 24, "the specs")?;
    let paths = compressed_u32(&mut cur, length, budget)?;
    let sets = compressed_u32(&mut cur, length, budget)?;
    let types = compressed_u32(&mut cur, length, budget)?;
    let mut out = Vec::with_capacity(length);
    for ((path, set), kind) in paths.into_iter().zip(sets).zip(types) {
        out.push(Spec {
            path: index(u64::from(path), "a spec path")?,
            field_set: index(u64::from(set), "a spec field set")?,
            kind,
        });
    }
    Ok(out)
}

/// Sets path `at` to `node`, refusing an index outside the table or a path
/// stated twice.
fn place(paths: &mut [Option<PathNode>], at: usize, node: PathNode) -> Result<()> {
    let slot = paths
        .get_mut(at)
        .ok_or_else(|| bad("a path index exceeds the path table"))?;
    if slot.is_some() {
        return Err(bad("a path index repeats"));
    }
    *slot = Some(node);
    Ok(())
}

fn root_node() -> PathNode {
    PathNode {
        parent: None,
        element: 0,
        property: false,
    }
}

/// The compressed path table of 0.4.0 and later: path indices, element
/// token indices (negative for a property), and jumps.
fn compressed_paths(
    section: &[u8],
    tokens: usize,
    paths: &mut [Option<PathNode>],
    budget: &Budget,
) -> Result<()> {
    let mut cur = Cursor::new(section);
    let encoded = compressed_count(&mut cur, "the encoded path count exceeds the section")?;
    budget.charge(encoded, 20, "the path tables")?;
    let indices = compressed_u32(&mut cur, encoded, budget)?;
    let elements = integers::read(&mut cur, encoded, Width::Bits32, budget)?;
    let jumps = integers::read(&mut cur, encoded, Width::Bits32, budget)?;
    // Pending runs: the item index and the parent path.
    let mut stack: Vec<(usize, Option<usize>)> = vec![(0, None)];
    let mut visited = 0_usize;
    while let Some((start, parent)) = stack.pop() {
        let mut current = start;
        let mut parent = parent;
        loop {
            visited = visited
                .checked_add(1)
                .filter(|visited| *visited <= encoded)
                .ok_or_else(|| bad("the path jumps revisit an item"))?;
            let path_index = indices
                .get(current)
                .copied()
                .ok_or_else(|| bad("a path jump leaves the table"))?;
            let path_index = index(u64::from(path_index), "a path index")?;
            match parent {
                None => place(paths, path_index, root_node())?,
                Some(parent) => {
                    let element = elements
                        .get(current)
                        .copied()
                        .ok_or_else(|| bad("a path jump leaves the table"))?;
                    let token = index(element.unsigned_abs(), "a path element")?;
                    if token >= tokens {
                        return Err(bad("a path element names no token"));
                    }
                    place(
                        paths,
                        path_index,
                        PathNode {
                            parent: Some(parent),
                            element: token,
                            property: element < 0,
                        },
                    )?;
                }
            }
            let jump = jumps
                .get(current)
                .copied()
                .ok_or_else(|| bad("a path jump leaves the table"))?;
            let child = jump > 0 || jump == -1;
            let sibling = jump >= 0;
            if child {
                if sibling {
                    let target = usize::try_from(jump)
                        .ok()
                        .and_then(|jump| current.checked_add(jump))
                        .ok_or_else(|| bad("a path jump overflows"))?;
                    stack.push((target, parent));
                }
                parent = Some(path_index);
            } else if !sibling {
                break;
            }
            current = current
                .checked_add(1)
                .ok_or_else(|| bad("a path item overflows"))?;
        }
    }
    Ok(())
}

fn read_paths(
    data: &[u8],
    version: Version,
    start: usize,
    section: &[u8],
    tokens: usize,
    budget: &Budget,
) -> Result<Vec<Option<PathNode>>> {
    let mut cur = Cursor::new(section);
    // Each path is at least one coded integer of each of the three
    // sequences, or one item header.
    let total = if version < COMPRESSED_STRUCTURE {
        count(
            &mut cur,
            PATH_ITEM_LEN,
            "the path count exceeds the section",
        )?
    } else {
        compressed_count(&mut cur, "the path count exceeds the section")?
    };
    budget.charge(total, std::mem::size_of::<Option<PathNode>>(), "the paths")?;
    let mut out = filled(total, None)?;
    if total == 0 {
        return Ok(out);
    }
    if version < COMPRESSED_STRUCTURE {
        uncompressed_paths(data, start + 8, version, tokens, &mut out)?;
    } else {
        compressed_paths(&section[8..], tokens, &mut out, budget)?;
    }
    Ok(out)
}

/// The path items of versions before 0.4.0: a tree in depth-first order,
/// each item a header, followed by the offset of its sibling when it has
/// both a child and a sibling. Positions are offsets into the whole layer.
fn uncompressed_paths(
    data: &[u8],
    first: usize,
    version: Version,
    tokens: usize,
    paths: &mut [Option<PathNode>],
) -> Result<()> {
    let padded = version < UNPADDED_RECORDS;
    let mut stack: Vec<(usize, Option<usize>)> = vec![(first, None)];
    let mut visited = 0_usize;
    while let Some((position, parent)) = stack.pop() {
        let mut cur = Cursor::at(data, position)?;
        let mut parent = parent;
        loop {
            visited = visited
                .checked_add(1)
                .filter(|visited| *visited <= paths.len())
                .ok_or_else(|| bad("the path tree has more items than paths"))?;
            if padded {
                cur.take(4)?;
            }
            let header = cur.take(PATH_ITEM_LEN)?;
            let mut h = Cursor::new(header);
            let path_index = index(u64::from(h.u32()?), "a path index")?;
            let element = index(u64::from(h.u32()?), "a path element")?;
            let bits = h.u8()?;
            match parent {
                None => place(paths, path_index, root_node())?,
                Some(parent) => {
                    if element >= tokens {
                        return Err(bad("a path element names no token"));
                    }
                    place(
                        paths,
                        path_index,
                        PathNode {
                            parent: Some(parent),
                            element,
                            property: bits & IS_PROPERTY != 0,
                        },
                    )?;
                }
            }
            let child = bits & HAS_CHILD != 0;
            let sibling = bits & HAS_SIBLING != 0;
            if child {
                if sibling {
                    let offset = usize::try_from(cur.i64()?)
                        .map_err(|_| bad("a path sibling offset is negative"))?;
                    stack.push((offset, parent));
                }
                parent = Some(path_index);
            } else if !sibling {
                break;
            }
        }
    }
    Ok(())
}

impl<'a> Layer<'a> {
    /// Reads the bootstrap header, the table of contents and the structural
    /// sections of the USDC layer `data`.
    pub(crate) fn read(data: &'a [u8], budget: &Budget) -> Result<Self> {
        if data.len() < BOOTSTRAP_LEN {
            return Err(bad("the bootstrap header is truncated"));
        }
        if &data[..8] != b"PXR-USDC" {
            return Err(malformed_at(0, "the layer does not begin with PXR-USDC"));
        }
        let version = [data[8], data[9], data[10]];
        let sections = table_of_contents(data)?;
        let section = |name: &str| {
            sections
                .iter()
                .find(|(candidate, _, _)| candidate == name)
                .map(|(_, start, end)| (*start, &data[*start..*end]))
        };
        let tokens = match section("TOKENS") {
            Some((_, bytes)) => read_tokens(version, bytes, budget)?,
            None => Vec::new(),
        };
        let strings = match section("STRINGS") {
            Some((_, bytes)) => {
                let mut cur = Cursor::new(bytes);
                u32_vector(&mut cur, budget, "the strings")?
                    .into_iter()
                    .map(|token| index(u64::from(token), "a string token"))
                    .collect::<Result<Vec<_>>>()?
            }
            None => Vec::new(),
        };
        if strings.iter().any(|token| *token >= tokens.len()) {
            return Err(bad("a string names no token"));
        }
        let fields = match section("FIELDS") {
            Some((_, bytes)) => read_fields(version, bytes, budget)?,
            None => Vec::new(),
        };
        if fields.iter().any(|field| field.token >= tokens.len()) {
            return Err(bad("a field names no token"));
        }
        let field_sets = match section("FIELDSETS") {
            Some((_, bytes)) => read_field_sets(version, bytes, budget)?,
            None => Vec::new(),
        };
        if field_sets
            .iter()
            .any(|field| *field != FIELD_RUN_END && (*field as usize) >= fields.len())
        {
            return Err(bad("a field set names no field"));
        }
        let paths = match section("PATHS") {
            Some((start, bytes)) => read_paths(data, version, start, bytes, tokens.len(), budget)?,
            None => Vec::new(),
        };
        let specs = match section("SPECS") {
            Some((_, bytes)) => read_specs(version, bytes, budget)?,
            None => Vec::new(),
        };
        for spec in &specs {
            if paths.get(spec.path).is_none_or(Option::is_none)
                || spec.field_set >= field_sets.len().max(1)
            {
                return Err(bad("a spec names no path or field set"));
            }
        }
        let mut layer = Layer {
            data,
            version,
            tokens,
            strings,
            fields,
            field_sets,
            paths,
            specs,
            spec_at: Vec::new(),
            child_start: Vec::new(),
            child_list: Vec::new(),
        };
        layer.index(budget)?;
        Ok(layer)
    }

    /// Builds the spec-of-path and children-of-path indexes.
    fn index(&mut self, budget: &Budget) -> Result<()> {
        let n = self.paths.len();
        budget.charge(n, 4 * 3, "the path indexes")?;
        self.spec_at = filled(n, u32::MAX)?;
        for (i, spec) in self.specs.iter().enumerate() {
            let slot = &mut self.spec_at[spec.path];
            if *slot != u32::MAX {
                return Err(bad("two specs name one path"));
            }
            *slot = u32::try_from(i).map_err(|_| bad("too many specs"))?;
        }
        // Children by counting sort on the parent.
        let mut starts: Vec<u32> = filled(n + 1, 0)?;
        for node in self.paths.iter().flatten() {
            if let Some(parent) = node.parent {
                if parent >= n {
                    return Err(bad("a path names a parent outside the table"));
                }
                starts[parent + 1] += 1;
            }
        }
        for i in 0..n {
            starts[i + 1] += starts[i];
        }
        let total = starts[n] as usize;
        let mut list: Vec<u32> = filled(total, 0)?;
        let mut next: Vec<u32> = starts[..n].to_vec();
        for (i, node) in self.paths.iter().enumerate() {
            if let Some(PathNode {
                parent: Some(parent),
                ..
            }) = node
            {
                let slot = &mut next[*parent];
                list[*slot as usize] = u32::try_from(i).map_err(|_| bad("too many paths"))?;
                *slot += 1;
            }
        }
        self.child_start = starts;
        self.child_list = list;
        Ok(())
    }

    /// The spec at path `path`.
    pub(crate) fn spec_at(&self, path: usize) -> Option<usize> {
        match self.spec_at.get(path).copied() {
            Some(u32::MAX) | None => None,
            Some(i) => Some(i as usize),
        }
    }

    /// The paths whose parent is `path`.
    pub(crate) fn children(&self, path: usize) -> impl Iterator<Item = usize> + '_ {
        let range = match (self.child_start.get(path), self.child_start.get(path + 1)) {
            (Some(a), Some(b)) => *a as usize..*b as usize,
            _ => 0..0,
        };
        self.child_list
            .get(range)
            .unwrap_or(&[])
            .iter()
            .map(|c| *c as usize)
    }

    /// The text of token `token`.
    pub(crate) fn token(&self, token: usize) -> Option<&str> {
        self.tokens.get(token).map(String::as_str)
    }

    /// The element token text of path `path`.
    pub(crate) fn element(&self, path: usize) -> &str {
        match self.paths.get(path) {
            Some(Some(PathNode {
                parent: Some(_),
                element,
                ..
            })) => self.token(*element).unwrap_or(""),
            _ => "",
        }
    }

    /// The parent of path `path`.
    pub(crate) fn parent(&self, path: usize) -> Option<usize> {
        self.paths.get(path)?.as_ref()?.parent
    }

    /// Whether path `path` names a property.
    pub(crate) fn is_property(&self, path: usize) -> bool {
        matches!(self.paths.get(path), Some(Some(n)) if n.property)
    }

    /// The fields of spec `spec`: name and representation.
    pub(crate) fn spec_fields(&self, spec: usize) -> impl Iterator<Item = (&str, u64)> + '_ {
        let start = self.specs.get(spec).map_or(usize::MAX, |s| s.field_set);
        self.field_sets
            .iter()
            .skip(start)
            .take_while(|f| **f != FIELD_RUN_END)
            .filter_map(move |f| {
                let field = self.fields.get(*f as usize)?;
                Some((self.token(field.token)?, field.rep))
            })
    }

    /// The representation of field `name` of spec `spec`.
    pub(crate) fn field(&self, spec: usize, name: &str) -> Option<u64> {
        self.spec_fields(spec)
            .find(|(field, _)| *field == name)
            .map(|(_, rep)| rep)
    }
}
