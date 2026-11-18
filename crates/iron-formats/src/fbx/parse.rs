//! The FBX node tree, from either container.
//!
//! An FBX file is a tree of records: a name, a list of typed properties and a
//! list of child records. The binary container stores them with absolute
//! end offsets and a null sentinel after each child list; the ASCII container
//! writes `Name: value, value { children }`, with `*N { a: ... }` for arrays.
//! Both are read into the same [`Tree`], so everything above this module is
//! ignorant of which one the file was.
//!
//! ## Hostile input
//!
//! Every length in the binary container is a claim by the file. Nothing is
//! reserved from a claim: a property count is checked against the bytes the
//! record says it holds, a raw array against the bytes that remain, and a
//! compressed array against what DEFLATE can possibly expand to
//! (about 1032 to 1) and against a total budget for the whole file, before the
//! decompressor is asked for anything. Nesting depth and node count are
//! capped, and nothing recurses past [`MAX_DEPTH`].

use crate::format::reserve_for;
use iron_codec::inflate::zlib_decompress;
use iron_core::{IronError, Location, Result};
use std::borrow::Cow;

/// Deepest record nesting accepted. Real files nest about six levels.
pub(super) const MAX_DEPTH: usize = 64;
/// Most records accepted in one file.
pub(super) const MAX_NODES: usize = 1 << 22;

const BINARY_MAGIC: &[u8] = b"Kaydara FBX Binary";

/// One property value.
#[derive(Debug, Clone, PartialEq)]
pub(super) enum Prop {
    /// `Y`, `C`, `I` and `L`, and ASCII integers.
    Int(i64),
    /// `F` and `D`, and ASCII reals.
    Float(f64),
    Str(String),
    Raw(Vec<u8>),
    /// `i`, `l` and `b` arrays.
    Ints(Vec<i64>),
    /// `f` and `d` arrays.
    Floats(Vec<f64>),
}

impl Prop {
    pub(super) fn as_i64(&self) -> Option<i64> {
        match self {
            Self::Int(v) => Some(*v),
            Self::Float(f) if f.is_finite() && f.fract() == 0.0 && f.abs() < 9.0e18 => {
                Some(*f as i64)
            }
            _ => None,
        }
    }

    pub(super) fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Int(v) => Some(*v as f64),
            Self::Float(f) => Some(*f),
            _ => None,
        }
    }

    pub(super) fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s),
            _ => None,
        }
    }

    /// An array of reals, whichever way it was stored.
    pub(super) fn as_f64s(&self) -> Option<Cow<'_, [f64]>> {
        match self {
            Self::Floats(v) => Some(Cow::Borrowed(v)),
            Self::Ints(v) => Some(Cow::Owned(v.iter().map(|i| *i as f64).collect())),
            _ => None,
        }
    }

    /// An array of integers, whichever way it was stored. A real array is
    /// accepted when every element is whole, which is how an ASCII writer
    /// spells an integer array it was handed floats for.
    pub(super) fn as_i64s(&self) -> Option<Cow<'_, [i64]>> {
        match self {
            Self::Ints(v) => Some(Cow::Borrowed(v)),
            Self::Floats(v) => v
                .iter()
                .map(|f| {
                    (f.is_finite() && f.fract() == 0.0 && f.abs() < 9.0e18).then_some(*f as i64)
                })
                .collect::<Option<Vec<_>>>()
                .map(Cow::Owned),
            _ => None,
        }
    }
}

/// A record: name, properties, children.
#[derive(Debug, Clone, PartialEq, Default)]
pub(super) struct Node {
    pub name: String,
    pub props: Vec<Prop>,
    pub children: Vec<Node>,
}

impl Node {
    pub(super) fn child(&self, name: &str) -> Option<&Node> {
        self.children.iter().find(|c| c.name == name)
    }

    pub(super) fn children_named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Node> {
        self.children.iter().filter(move |c| c.name == name)
    }

    pub(super) fn prop(&self, index: usize) -> Option<&Prop> {
        self.props.get(index)
    }

    /// The first property as text, for the many records that are `Name: "text"`.
    pub(super) fn text(&self) -> Option<&str> {
        self.props.first().and_then(Prop::as_str)
    }
}

/// A parsed file.
#[derive(Debug)]
pub(super) struct Tree {
    /// `7400` for FBX 7.4. 0 when an ASCII file does not say.
    pub version: u32,
    pub binary: bool,
    pub nodes: Vec<Node>,
}

impl Tree {
    pub(super) fn section(&self, name: &str) -> Option<&Node> {
        self.nodes.iter().find(|n| n.name == name)
    }
}

fn byte_error(pos: usize, detail: impl Into<String>) -> IronError {
    IronError::parse("fbx", Location::Byte(pos), detail)
}

/// Read either container.
pub(super) fn parse(bytes: &[u8]) -> Result<Tree> {
    if bytes.starts_with(BINARY_MAGIC) {
        parse_binary(bytes)
    } else {
        parse_ascii(bytes)
    }
}

// ---------------------------------------------------------------------------
// Binary
// ---------------------------------------------------------------------------

/// Parse a binary FBX file.
pub(super) fn parse_binary(bytes: &[u8]) -> Result<Tree> {
    // 21 bytes of magic, 0x1a 0x00, then the version.
    if bytes.len() < 27 || bytes[20] != 0 {
        return Err(byte_error(
            0,
            "the file starts like a binary FBX but its header is cut short",
        ));
    }
    let version = u32::from_le_bytes([bytes[23], bytes[24], bytes[25], bytes[26]]);
    let mut reader = Binary {
        b: bytes,
        pos: 27,
        limit: bytes.len(),
        wide: version >= 7500,
        nodes: 0,
        budget: bytes.len().saturating_mul(64).saturating_add(16 << 20),
    };
    let mut nodes = Vec::new();
    while reader.pos < bytes.len() {
        match reader.record(0, bytes.len())? {
            Some(node) => nodes.push(node),
            None => break,
        }
    }
    Ok(Tree {
        version,
        binary: true,
        nodes,
    })
}

struct Binary<'a> {
    b: &'a [u8],
    pos: usize,
    /// End of the span the current read may not leave.
    limit: usize,
    /// 64-bit offsets and counts, from FBX 7.5.
    wide: bool,
    nodes: usize,
    /// Decompressed bytes still allowed for the whole file.
    budget: usize,
}

impl<'a> Binary<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        if n > self.limit.saturating_sub(self.pos) {
            return Err(byte_error(
                self.pos,
                "the data ends inside a record, so the file is truncated or corrupt",
            ));
        }
        let slice = &self.b[self.pos..self.pos + n];
        self.pos += n;
        Ok(slice)
    }

    fn u8(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }

    fn u32(&mut self) -> Result<u32> {
        let s = self.take(4)?;
        Ok(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
    }

    fn u64(&mut self) -> Result<u64> {
        let s = self.take(8)?;
        let mut a = [0u8; 8];
        a.copy_from_slice(s);
        Ok(u64::from_le_bytes(a))
    }

    fn word(&mut self) -> Result<u64> {
        if self.wide {
            self.u64()
        } else {
            self.u32().map(u64::from)
        }
    }

    /// One record, or `None` for the null sentinel that closes a child list.
    fn record(&mut self, depth: usize, parent_end: usize) -> Result<Option<Node>> {
        if depth > MAX_DEPTH {
            return Err(byte_error(
                self.pos,
                format!("records nest deeper than {MAX_DEPTH} levels"),
            ));
        }
        let header_at = self.pos;
        let end = self.word()?;
        let count = self.word()?;
        let list_len = self.word()?;
        let name_len = usize::from(self.u8()?);
        if end == 0 {
            return Ok(None);
        }
        self.nodes += 1;
        if self.nodes > MAX_NODES {
            return Err(byte_error(
                header_at,
                format!("more than {MAX_NODES} records"),
            ));
        }
        let name = String::from_utf8_lossy(self.take(name_len)?).into_owned();

        let end = usize::try_from(end)
            .ok()
            .filter(|e| *e >= self.pos && *e <= parent_end)
            .ok_or_else(|| {
                byte_error(
                    header_at,
                    format!(
                        "record `{name}` claims to end at byte {end}, outside the {parent_end} bytes it may use: the file is truncated or corrupt"
                    ),
                )
            })?;
        let list_len = usize::try_from(list_len)
            .ok()
            .filter(|l| *l <= end - self.pos)
            .ok_or_else(|| {
                byte_error(
                    header_at,
                    format!("record `{name}` has a property list longer than the record"),
                )
            })?;
        // Every property is at least one byte, so a larger count is a lie.
        let count = usize::try_from(count)
            .ok()
            .filter(|c| *c <= list_len)
            .ok_or_else(|| {
                byte_error(
                    header_at,
                    format!("record `{name}` declares more properties than its list has bytes"),
                )
            })?;

        let props_end = self.pos + list_len;
        self.limit = props_end;
        let mut props = Vec::with_capacity(reserve_for(count, list_len));
        for _ in 0..count {
            props.push(self.property()?);
        }
        self.pos = props_end;

        self.limit = end;
        let sentinel_len = if self.wide { 25 } else { 13 };
        let mut children = Vec::new();
        while end - self.pos >= sentinel_len {
            match self.record(depth + 1, end)? {
                Some(child) => children.push(child),
                None => break,
            }
        }
        self.pos = end;
        self.limit = parent_end;
        Ok(Some(Node {
            name,
            props,
            children,
        }))
    }

    fn property(&mut self) -> Result<Prop> {
        let at = self.pos;
        let tag = self.u8()?;
        Ok(match tag {
            b'Y' => {
                let s = self.take(2)?;
                Prop::Int(i64::from(i16::from_le_bytes([s[0], s[1]])))
            }
            b'C' => Prop::Int(i64::from(self.u8()?)),
            b'I' => Prop::Int(i64::from(self.u32()? as i32)),
            b'L' => Prop::Int(self.u64()? as i64),
            b'F' => Prop::Float(f64::from(f32::from_bits(self.u32()?))),
            b'D' => Prop::Float(f64::from_bits(self.u64()?)),
            b'S' | b'R' => {
                let len = self.u32()? as usize;
                let data = self.take(len)?;
                if tag == b'S' {
                    Prop::Str(String::from_utf8_lossy(data).into_owned())
                } else {
                    Prop::Raw(data.to_vec())
                }
            }
            b'f' | b'd' | b'l' | b'i' | b'b' => self.array(tag)?,
            other => {
                return Err(byte_error(
                    at,
                    format!("unknown property type byte 0x{other:02x}"),
                ));
            }
        })
    }

    fn array(&mut self, tag: u8) -> Result<Prop> {
        let at = self.pos;
        let count = self.u32()? as usize;
        let encoding = self.u32()?;
        let stored = self.u32()? as usize;
        let size = match tag {
            b'b' => 1,
            b'i' | b'f' => 4,
            _ => 8,
        };
        // At most 8 * 2^32 bytes: no overflow on a 64-bit target, and checked
        // below against real data before anything is reserved.
        let byte_len = count.checked_mul(size).ok_or_else(|| {
            byte_error(at, "an array declares more elements than can be addressed")
        })?;

        let data = self.take(stored)?;
        let decoded;
        let raw: &[u8] = match encoding {
            0 => {
                if stored != byte_len {
                    return Err(byte_error(
                        at,
                        format!(
                            "a raw array declares {count} elements ({byte_len} bytes) but stores {stored}"
                        ),
                    ));
                }
                data
            }
            1 => {
                // DEFLATE cannot expand past about 1032:1, so a larger claim is
                // refused before the decompressor is given a limit it would
                // have to reserve for.
                if byte_len > stored.saturating_mul(1100).saturating_add(256) {
                    return Err(byte_error(
                        at,
                        format!(
                            "a compressed array of {stored} bytes declares {byte_len} bytes of data, more than DEFLATE can produce"
                        ),
                    ));
                }
                if byte_len > self.budget {
                    return Err(byte_error(
                        at,
                        "the arrays in this file decompress to more than the allowed total",
                    ));
                }
                self.budget -= byte_len;
                decoded = zlib_decompress(data, byte_len).map_err(|e| {
                    byte_error(at, format!("a compressed array does not inflate: {e}"))
                })?;
                if decoded.len() != byte_len {
                    return Err(byte_error(
                        at,
                        format!(
                            "a compressed array declares {byte_len} bytes but inflates to {}",
                            decoded.len()
                        ),
                    ));
                }
                &decoded
            }
            other => {
                return Err(byte_error(at, format!("unknown array encoding {other}")));
            }
        };

        Ok(match tag {
            b'f' => Prop::Floats(
                raw.as_chunks::<4>()
                    .0
                    .iter()
                    .map(|c| f64::from(f32::from_le_bytes(*c)))
                    .collect(),
            ),
            b'd' => Prop::Floats(
                raw.as_chunks::<8>()
                    .0
                    .iter()
                    .map(|c| f64::from_le_bytes(*c))
                    .collect(),
            ),
            b'i' => Prop::Ints(
                raw.as_chunks::<4>()
                    .0
                    .iter()
                    .map(|c| i64::from(i32::from_le_bytes(*c)))
                    .collect(),
            ),
            b'l' => Prop::Ints(
                raw.as_chunks::<8>()
                    .0
                    .iter()
                    .map(|c| i64::from_le_bytes(*c))
                    .collect(),
            ),
            _ => Prop::Ints(raw.iter().map(|b| i64::from(*b)).collect()),
        })
    }
}

// ---------------------------------------------------------------------------
// ASCII
// ---------------------------------------------------------------------------

/// Parse an ASCII FBX file.
pub(super) fn parse_ascii(bytes: &[u8]) -> Result<Tree> {
    let mut parser = Ascii {
        b: bytes,
        pos: 0,
        line: 1,
        nodes: 0,
    };
    let nodes = parser.nodes(0, true, false)?;
    let version = ascii_version(bytes, &nodes);
    Ok(Tree {
        version,
        binary: false,
        nodes,
    })
}

/// The version, from `FBXVersion` or, failing that, the leading comment
/// `; FBX 7.3.0 project file`.
fn ascii_version(bytes: &[u8], nodes: &[Node]) -> u32 {
    let declared = nodes
        .iter()
        .find(|n| n.name == "FBXHeaderExtension")
        .and_then(|h| h.child("FBXVersion"))
        .and_then(|v| v.props.first())
        .and_then(Prop::as_i64);
    if let Some(v) = declared.and_then(|v| u32::try_from(v).ok()) {
        return v;
    }
    let head = &bytes[..bytes.len().min(256)];
    let head = String::from_utf8_lossy(head);
    let Some(rest) = head
        .find("FBX ")
        .map(|i| &head[i + 4..])
        .filter(|r| r.starts_with(|c: char| c.is_ascii_digit()))
    else {
        return 0;
    };
    let mut parts = rest
        .split(|c: char| !c.is_ascii_digit())
        .map(|p| p.parse::<u32>().unwrap_or(0));
    let major = parts.next().unwrap_or(0);
    let minor = parts.next().unwrap_or(0);
    let patch = parts.next().unwrap_or(0);
    major * 1000 + minor * 100 + patch * 10
}

struct Ascii<'a> {
    b: &'a [u8],
    pos: usize,
    line: usize,
    nodes: usize,
}

fn is_word_byte(c: u8) -> bool {
    !(c.is_ascii_whitespace() || matches!(c, b',' | b'{' | b'}' | b'"' | b':' | b';'))
}

impl<'a> Ascii<'a> {
    fn fail(&self, detail: impl Into<String>) -> IronError {
        IronError::parse("fbx", Location::Line(self.line), detail)
    }

    fn peek(&self) -> Option<u8> {
        self.b.get(self.pos).copied()
    }

    /// Skip whitespace and `;` comments.
    fn skip_ws(&mut self) {
        while let Some(c) = self.peek() {
            match c {
                b'\n' => {
                    self.line += 1;
                    self.pos += 1;
                }
                b';' => {
                    while self.peek().is_some_and(|c| c != b'\n') {
                        self.pos += 1;
                    }
                }
                c if c.is_ascii_whitespace() => self.pos += 1,
                _ => break,
            }
        }
    }

    fn word(&mut self) -> &'a [u8] {
        let bytes = self.b;
        let start = self.pos;
        while self.peek().is_some_and(is_word_byte) {
            self.pos += 1;
        }
        &bytes[start..self.pos]
    }

    /// Whether the word at the cursor is a record name, i.e. followed by `:`.
    fn at_name(&self) -> bool {
        let mut p = self.pos;
        let start = p;
        while self.b.get(p).copied().is_some_and(is_word_byte) {
            p += 1;
        }
        if p == start {
            return false;
        }
        while matches!(self.b.get(p), Some(b' ' | b'\t')) {
            p += 1;
        }
        self.b.get(p) == Some(&b':')
    }

    /// Records until the closing `}` (or the end of the file at the top level).
    fn nodes(&mut self, depth: usize, top: bool, in_array: bool) -> Result<Vec<Node>> {
        if depth > MAX_DEPTH {
            return Err(self.fail(format!("records nest deeper than {MAX_DEPTH} levels")));
        }
        let mut out = Vec::new();
        loop {
            self.skip_ws();
            match self.peek() {
                None if top => break,
                None => return Err(self.fail("the file ends inside a `{` block")),
                Some(b'}') if !top => {
                    self.pos += 1;
                    break;
                }
                Some(_) => {}
            }
            self.nodes += 1;
            if self.nodes > MAX_NODES {
                return Err(self.fail(format!("more than {MAX_NODES} records")));
            }
            out.push(self.node(depth, in_array)?);
        }
        Ok(out)
    }

    fn node(&mut self, depth: usize, in_array: bool) -> Result<Node> {
        let name = String::from_utf8_lossy(self.word()).into_owned();
        if name.is_empty() {
            return Err(self.fail("expected a record name"));
        }
        while matches!(self.peek(), Some(b' ' | b'\t')) {
            self.pos += 1;
        }
        if self.peek() != Some(b':') {
            return Err(self.fail(format!("expected `:` after `{name}`")));
        }
        self.pos += 1;

        let mut node = Node {
            name,
            props: Vec::new(),
            children: Vec::new(),
        };
        if in_array && node.name == "a" {
            node.props.push(self.number_list());
            return Ok(node);
        }

        let mut declared_array = false;
        self.skip_ws();
        if self.starts_value() {
            loop {
                self.skip_ws();
                if self.peek() == Some(b'*') {
                    // `*N`: the array that follows in braces is `N` long. The
                    // count is only a hint, so it is read and not trusted.
                    self.pos += 1;
                    self.word();
                    declared_array = true;
                } else {
                    node.props.push(self.value()?);
                }
                self.skip_ws();
                if self.peek() == Some(b',') {
                    self.pos += 1;
                } else {
                    break;
                }
            }
        }
        self.skip_ws();
        if self.peek() == Some(b'{') {
            self.pos += 1;
            node.children = self.nodes(depth + 1, false, declared_array)?;
        }
        if declared_array {
            // `a:` carries the values; hoist them into the record's own
            // property so the array looks the same as a binary one.
            if let Some(i) = node.children.iter().position(|c| c.name == "a") {
                let a = node.children.remove(i);
                node.props.extend(a.props);
            } else {
                node.props.push(Prop::Ints(Vec::new()));
            }
        }
        Ok(node)
    }

    /// Whether a value (rather than a block, the end of one, or the next
    /// record) begins at the cursor.
    fn starts_value(&self) -> bool {
        match self.peek() {
            None | Some(b'{' | b'}') => false,
            Some(b'"' | b'*') => true,
            Some(_) => !self.at_name(),
        }
    }

    fn value(&mut self) -> Result<Prop> {
        match self.peek() {
            Some(b'"') => {
                self.pos += 1;
                let start = self.pos;
                while let Some(c) = self.peek() {
                    if c == b'"' {
                        break;
                    }
                    if c == b'\n' {
                        self.line += 1;
                    }
                    self.pos += 1;
                }
                if self.peek().is_none() {
                    return Err(self.fail("a string is never closed"));
                }
                let text = String::from_utf8_lossy(&self.b[start..self.pos]).into_owned();
                self.pos += 1;
                Ok(Prop::Str(text))
            }
            _ => {
                let token = self.word();
                if token.is_empty() {
                    return Err(self.fail("expected a value"));
                }
                Ok(match number(token) {
                    Number::Int(i) => Prop::Int(i),
                    Number::Float(f) => Prop::Float(f),
                    // A bare word such as `T` or `Y`.
                    Number::Invalid if !looks_numeric(token) => {
                        Prop::Str(String::from_utf8_lossy(token).into_owned())
                    }
                    Number::Invalid => Prop::Float(0.0),
                })
            }
        }
    }

    /// The comma-separated numbers of an `a:` record, straight into one array.
    fn number_list(&mut self) -> Prop {
        let mut ints: Vec<i64> = Vec::new();
        let mut floats: Vec<f64> = Vec::new();
        let mut real = false;
        loop {
            self.skip_ws();
            let token = self.word();
            if token.is_empty() {
                break;
            }
            // A token that is not a number (`-nan(ind)`) has no value to keep.
            let parsed = match number(token) {
                Number::Invalid => Number::Float(0.0),
                n => n,
            };
            match parsed {
                Number::Int(i) if !real => ints.push(i),
                Number::Int(i) => floats.push(i as f64),
                Number::Float(f) => {
                    if !real {
                        real = true;
                        floats.extend(ints.drain(..).map(|i| i as f64));
                    }
                    floats.push(f);
                }
                Number::Invalid => {}
            }
            self.skip_ws();
            if self.peek() == Some(b',') {
                self.pos += 1;
            } else {
                break;
            }
        }
        if real {
            Prop::Floats(floats)
        } else {
            Prop::Ints(ints)
        }
    }
}

enum Number {
    Int(i64),
    Float(f64),
    Invalid,
}

fn looks_numeric(token: &[u8]) -> bool {
    token
        .first()
        .is_some_and(|c| c.is_ascii_digit() || matches!(c, b'-' | b'+' | b'.'))
}

fn number(token: &[u8]) -> Number {
    let Ok(text) = std::str::from_utf8(token) else {
        return Number::Invalid;
    };
    if !looks_numeric(token) {
        return Number::Invalid;
    }
    if !text.contains(['.', 'e', 'E'])
        && let Ok(i) = text.parse::<i64>()
    {
        return Number::Int(i);
    }
    match text.parse::<f64>() {
        Ok(f) if f.is_finite() => Number::Float(f),
        // `-nan(ind)`, `1.#QNAN`, overflow: no value to keep.
        _ => Number::Invalid,
    }
}
