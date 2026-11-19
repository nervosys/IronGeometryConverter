//! The ACIS entity stream, framed: SAT text and SAB binary become one list of
//! records, each a name and its fields in a common vocabulary.
//!
//! Follows cadmpeg-asm 0.6.12 `sat.rs` (the three header lines, the record
//! framing, the field lexer, the `$N` references and `@N` counted strings),
//! `sab.rs` (the tag table, `lex`, and the record framer), `acis_header.rs`,
//! `asm_header.rs` and `kernel_header.rs` (the binary headers), and
//! cadmpeg-codec-sat 0.6.12 `detect.rs` (telling the encodings apart).
//!
//! Changes from cadmpeg:
//!
//! - cadmpeg types every text field into the binary token set with a grammar
//!   per record head at framing time, converting lengths to centimetres as it
//!   goes. Here both encodings stop at [`Prim`], the fields as written, and
//!   [`super::shape`] reads them against the record's layout, so a field is
//!   typed once, with the stream's own unit applied there.
//! - A stream with no terminator line is refused as truncated, where cadmpeg
//!   reads the records it has. Concatenated streams after the terminator are
//!   not read (cadmpeg rebases and reads them); history partitions are not
//!   read (a binary stream stops at its `delta_state` record, as cadmpeg's
//!   solved-record limit does).
//! - A binary stream's length unit is the header's scale, as the text one is;
//!   cadmpeg takes every binary stream to be in centimetres, which is what the
//!   scale says for ASM and Autodesk streams (10) and is wrong for one that
//!   says otherwise.
//! - Counts and sizes are bounded ([`MAX_RECORDS`], [`MAX_PRIMS`]) and nothing
//!   recurses, so no input can size an allocation or the stack.

/// The most records one stream may hold.
pub const MAX_RECORDS: usize = 4_000_000;
/// The most fields all records together may hold.
pub const MAX_PRIMS: usize = 32_000_000;
/// The deepest subtype nesting a record may have.
pub const MAX_DEPTH: usize = 256;

/// One field of a record, as the encoding wrote it.
#[derive(Debug, Clone, PartialEq)]
pub enum Prim {
    /// An integer (also an enumeration in a binary stream).
    Int(i64),
    /// A real number written with a point or exponent, or any binary double.
    Real(f64),
    /// An entity reference: a record index, `-1` for none.
    Ref(i64),
    /// A string.
    Str(String),
    /// `{`: a subtype scope opens.
    Open,
    /// `}`: it closes.
    Close,
    /// A bare word of a text stream, or an identifier of a binary one.
    Word(String),
    /// A binary logical (also the senses `forward` and `reversed`).
    Bool(bool),
    /// A binary position or vector, which a text stream writes as three reals.
    Triple([f64; 3]),
}

/// One framed record.
#[derive(Debug, Clone)]
pub struct Record {
    /// The whole name, e.g. `cone-surface` or `rgb_color-st-attrib`.
    pub name: String,
    pub prims: Vec<Prim>,
}

impl Record {
    /// The leading name component, which says what the record is.
    pub fn head(&self) -> &str {
        self.name.split('-').next().unwrap_or("")
    }
}

/// The stream's header.
#[derive(Debug, Clone, Default)]
pub struct Header {
    /// The save-format word, `100 * major + minor`.
    pub version: u32,
    pub entity_count: u64,
    pub flags: u64,
    pub product: Option<String>,
    pub product_version: Option<String>,
    pub date: Option<String>,
    /// Millimetres per length unit of the stream.
    pub mm_per_unit: f64,
    /// Whether the stream declared a usable unit.
    pub unit_declared: bool,
    pub resabs: Option<f64>,
    pub resnor: Option<f64>,
    pub binary: bool,
    /// Whether the stream is on the ASM branch (`End-of-ASM-data`).
    pub asm: bool,
}

/// A framed stream.
#[derive(Debug, Clone)]
pub struct Stream {
    pub header: Header,
    pub records: Vec<Record>,
    /// Bytes after the terminator that were not read.
    pub unread: usize,
}

/// What `bytes` looks like, for a refusal that says why.
fn foreign(bytes: &[u8]) -> Option<&'static str> {
    if bytes.starts_with(&[0x1f, 0x8b]) {
        Some("gzip-compressed data")
    } else if bytes.starts_with(b"PK\x03\x04") {
        Some("a zip archive")
    } else if bytes.len() > 2
        && bytes[0] == 0x78
        && matches!(bytes[1], 0x01 | 0x5e | 0x9c | 0xda)
        && (u16::from(bytes[0]) * 256 + u16::from(bytes[1])) % 31 == 0
    {
        Some("zlib-compressed data")
    } else {
        None
    }
}

/// Frame a stream: SAT or SMT text, SAB or SMB binary.
pub fn parse(bytes: &[u8]) -> Result<Stream, String> {
    if bytes.starts_with(b"ASM BinaryFile") || bytes.starts_with(b"ACIS BinaryFile") {
        return parse_binary(bytes);
    }
    let start = text_header_start(bytes);
    if has_text_magic(&bytes[start..]) {
        return parse_text(bytes, start);
    }
    if let Some(what) = foreign(bytes) {
        return Err(format!(
            "this looks like {what}, not an ACIS stream; compressed and encrypted ACIS data is not read"
        ));
    }
    Err("not an ACIS stream: no binary magic and no text header line".into())
}

/// Start of the SAT header after an optional Sun attachment header block:
/// each line starts `X-Sun-`, and a blank line ends the block.
pub fn text_header_start(bytes: &[u8]) -> usize {
    if !bytes.starts_with(b"X-Sun-") {
        return 0;
    }
    let mut offset = 0;
    for line in bytes.split_inclusive(|b| *b == b'\n') {
        let trimmed = line.trim_ascii();
        offset += line.len();
        if trimmed.is_empty() {
            return offset;
        }
        if !trimmed.starts_with(b"X-Sun-") || !trimmed.contains(&b':') {
            return 0;
        }
    }
    0
}

/// Whether `bytes` opens like a text stream: a digit run (the save-format
/// word) of at least three digits, then a space.
fn has_text_magic(bytes: &[u8]) -> bool {
    let digits = bytes.iter().take_while(|b| b.is_ascii_digit()).count();
    digits >= 3 && bytes.get(digits) == Some(&b' ')
}

// ---- text -----------------------------------------------------------------

fn is_ws(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\n' | b'\r')
}

fn is_delim(b: u8) -> bool {
    matches!(b, b'#' | b'{' | b'}')
}

/// The next line of `bytes` from `*pos`, without its newline.
fn line<'a>(bytes: &'a [u8], pos: &mut usize, what: &str) -> Result<&'a [u8], String> {
    let rest = bytes.get(*pos..).unwrap_or(&[]);
    let end = rest
        .iter()
        .position(|b| *b == b'\n')
        .ok_or_else(|| format!("the {what} line is missing"))?;
    *pos += end + 1;
    Ok(&rest[..end])
}

fn fields(line: &[u8]) -> impl Iterator<Item = &[u8]> {
    line.split(|b| is_ws(*b)).filter(|f| !f.is_empty())
}

fn num<T: std::str::FromStr>(field: Option<&[u8]>, what: &str) -> Result<T, String> {
    field
        .and_then(|f| std::str::from_utf8(f).ok())
        .and_then(|f| f.parse().ok())
        .ok_or_else(|| format!("the header line has no valid {what}"))
}

/// A header string, `N text` with a bare count.
fn counted<'a>(line: &'a [u8], pos: &mut usize) -> Option<&'a [u8]> {
    while *pos < line.len() && is_ws(line[*pos]) {
        *pos += 1;
    }
    let start = *pos;
    while *pos < line.len() && line[*pos].is_ascii_digit() {
        *pos += 1;
    }
    let n: usize = std::str::from_utf8(&line[start..*pos]).ok()?.parse().ok()?;
    if !line.get(*pos).is_some_and(|b| is_ws(*b)) {
        return None;
    }
    *pos += 1;
    let end = pos.checked_add(n).filter(|e| *e <= line.len())?;
    let s = &line[*pos..end];
    *pos = end;
    Some(s)
}

/// The first save format whose header has a product line and a units line.
const FIRST_UNITS_LINE: u32 = 200;
/// The first save format on the ASM branch.
const FIRST_ASM: u32 = 10_000;
/// Save formats read: 1.0 up to what exists with room to spare.
const VERSIONS: std::ops::RangeInclusive<u32> = 100..=99_999;

fn parse_text(bytes: &[u8], start: usize) -> Result<Stream, String> {
    let mut pos = start;
    let l1 = line(bytes, &mut pos, "save-format")?;
    let mut f = fields(l1);
    let version: u32 = num(f.next(), "save-format word")?;
    let _records: Option<u64> = num(f.next(), "record count").ok();
    let entity_count: u64 = num(f.next(), "entity count")?;
    let flags: u64 = num(f.next(), "flags word")?;
    if f.next().is_some() {
        return Err("the save-format line has more than four fields".into());
    }
    if !VERSIONS.contains(&version) {
        return Err(format!(
            "save-format version {version} is not one this reader knows (ACIS 1.0 to 999.99)"
        ));
    }
    let mut header = Header {
        version,
        entity_count,
        flags,
        mm_per_unit: 1.0,
        asm: version >= FIRST_ASM,
        ..Header::default()
    };
    if version >= FIRST_UNITS_LINE {
        let l2 = line(bytes, &mut pos, "product")?;
        let mut cur = 0;
        let mut strings = [None, None, None];
        for slot in &mut strings {
            match counted(l2, &mut cur) {
                Some(s) => *slot = Some(String::from_utf8_lossy(s).into_owned()),
                None => break,
            }
        }
        let [a, b, c] = strings;
        header.product = a;
        header.product_version = b;
        header.date = c;
        let l3 = line(bytes, &mut pos, "units")?;
        let mut f = fields(l3);
        let real = |x: Option<&[u8]>| -> Option<f64> {
            x.and_then(|x| std::str::from_utf8(x).ok())
                .and_then(|x| x.parse::<f64>().ok())
                .filter(|v| v.is_finite())
        };
        if let Some(scale) = real(f.next()).filter(|s| *s > 0.0) {
            header.mm_per_unit = scale;
            header.unit_declared = true;
        }
        header.resabs = real(f.next()).filter(|v| *v > 0.0);
        header.resnor = real(f.next()).filter(|v| *v > 0.0);
    }

    let mut rd = Fields { b: bytes, pos };
    let mut records: Vec<Record> = Vec::new();
    let mut prim_total = 0usize;
    let mut terminated = false;
    while let Some(mut name) = rd.next() {
        // A stream saved with sequence numbers writes `-N` before each name.
        if name.len() > 1 && name[0] == b'-' && name[1..].iter().all(u8::is_ascii_digit) {
            match rd.next() {
                Some(n) => name = n,
                None => break,
            }
        }
        if name == b"End-of-ACIS-data" || name == b"End-of-ASM-data" {
            header.asm = name == b"End-of-ASM-data";
            terminated = true;
            break;
        }
        if records.len() >= MAX_RECORDS {
            return Err(format!("more than {MAX_RECORDS} records"));
        }
        let name = String::from_utf8_lossy(name).into_owned();
        let mut prims = Vec::new();
        let mut depth = 0usize;
        loop {
            let Some(field) = rd.next() else {
                return Err(format!(
                    "the stream ends inside record `{name}` before its `#`; the file is truncated"
                ));
            };
            if field == b"#" {
                if depth != 0 {
                    return Err(format!("record `{name}` ends inside a subtype scope"));
                }
                break;
            }
            prim_total += 1;
            if prim_total > MAX_PRIMS {
                return Err(format!("more than {MAX_PRIMS} fields"));
            }
            let prim = rd.prim(field)?;
            match prim {
                Prim::Open => {
                    depth += 1;
                    if depth > MAX_DEPTH {
                        return Err(format!("record `{name}` nests subtypes too deeply"));
                    }
                }
                Prim::Close => {
                    depth = depth
                        .checked_sub(1)
                        .ok_or_else(|| format!("record `{name}` closes a scope it never opened"))?;
                }
                _ => {}
            }
            prims.push(prim);
        }
        records.push(Record { name, prims });
    }
    if !terminated {
        return Err(
            "the stream ends without an End-of-ACIS-data or End-of-ASM-data line; the file is truncated"
                .into(),
        );
    }
    let unread = bytes.len().saturating_sub(rd.pos);
    let unread = if bytes[rd.pos.min(bytes.len())..].iter().all(|b| is_ws(*b)) {
        0
    } else {
        unread
    };
    Ok(Stream {
        header,
        records,
        unread,
    })
}

struct Fields<'a> {
    b: &'a [u8],
    pos: usize,
}

impl<'a> Fields<'a> {
    /// The next field: a run of non-blank bytes, or one of `# { }`.
    fn next(&mut self) -> Option<&'a [u8]> {
        while self.pos < self.b.len() && is_ws(self.b[self.pos]) {
            self.pos += 1;
        }
        if self.pos >= self.b.len() {
            return None;
        }
        let start = self.pos;
        if is_delim(self.b[self.pos]) {
            self.pos += 1;
        } else {
            while self.pos < self.b.len() && !is_ws(self.b[self.pos]) && !is_delim(self.b[self.pos])
            {
                self.pos += 1;
            }
        }
        Some(&self.b[start..self.pos])
    }

    fn prim(&mut self, field: &[u8]) -> Result<Prim, String> {
        let text = || String::from_utf8_lossy(field).into_owned();
        match field[0] {
            b'$' => {
                let n = std::str::from_utf8(&field[1..])
                    .ok()
                    .and_then(|s| s.parse::<i64>().ok())
                    .ok_or("a reference has no valid index")?;
                Ok(Prim::Ref(n))
            }
            b'@' => {
                let n: usize = std::str::from_utf8(&field[1..])
                    .ok()
                    .and_then(|s| s.parse().ok())
                    .ok_or("a string has no valid length")?;
                // One separator byte, then the bytes.
                if !self.b.get(self.pos).is_some_and(|b| is_ws(*b)) {
                    return Err("a counted string has no separator".into());
                }
                let from = self.pos + 1;
                let to = from
                    .checked_add(n)
                    .filter(|t| *t <= self.b.len())
                    .ok_or("a counted string runs past the end of the stream")?;
                self.pos = to;
                Ok(Prim::Str(
                    String::from_utf8_lossy(&self.b[from..to]).into_owned(),
                ))
            }
            b'{' => Ok(Prim::Open),
            b'}' => Ok(Prim::Close),
            _ => {
                let s = std::str::from_utf8(field).unwrap_or("");
                let digits = s.strip_prefix(['+', '-']).unwrap_or(s);
                if !digits.is_empty() && digits.bytes().all(|b| b.is_ascii_digit()) {
                    return Ok(match s.parse::<i64>() {
                        Ok(v) => Prim::Int(v),
                        // Beyond 64 bits: a real, which every use will range-check.
                        Err(_) => Prim::Real(s.parse::<f64>().unwrap_or(0.0)),
                    });
                }
                if let Some(first) = s.bytes().next()
                    && (first.is_ascii_digit() || matches!(first, b'+' | b'-' | b'.'))
                    && let Ok(v) = s.parse::<f64>()
                {
                    return Ok(Prim::Real(v));
                }
                Ok(Prim::Word(text()))
            }
        }
    }
}

// ---- binary ---------------------------------------------------------------

/// The width of integers and references in a binary stream.
#[derive(Clone, Copy, PartialEq)]
enum Width {
    Four,
    Eight,
}

impl Width {
    fn bytes(self) -> usize {
        match self {
            Width::Four => 4,
            Width::Eight => 8,
        }
    }
}

struct Bin<'a> {
    b: &'a [u8],
    width: Width,
}

impl Bin<'_> {
    fn u8(&self, at: usize) -> Option<u8> {
        self.b.get(at).copied()
    }
    fn f64(&self, at: usize) -> Option<f64> {
        let s = self.b.get(at..at.checked_add(8)?)?;
        Some(f64::from_le_bytes(s.try_into().ok()?))
    }
    fn u32(&self, at: usize) -> Option<u32> {
        let s = self.b.get(at..at.checked_add(4)?)?;
        Some(u32::from_le_bytes(s.try_into().ok()?))
    }
    fn u64(&self, at: usize) -> Option<u64> {
        let s = self.b.get(at..at.checked_add(8)?)?;
        Some(u64::from_le_bytes(s.try_into().ok()?))
    }
    fn int(&self, at: usize, width: Width) -> Option<i64> {
        match width {
            Width::Four => {
                let s = self.b.get(at..at.checked_add(4)?)?;
                Some(i64::from(i32::from_le_bytes(s.try_into().ok()?)))
            }
            Width::Eight => {
                let s = self.b.get(at..at.checked_add(8)?)?;
                Some(i64::from_le_bytes(s.try_into().ok()?))
            }
        }
    }
    fn triple(&self, at: usize) -> Option<[f64; 3]> {
        Some([self.f64(at)?, self.f64(at + 8)?, self.f64(at + 16)?])
    }
    fn text(&self, at: usize, len: usize) -> Option<String> {
        let s = self.b.get(at..at.checked_add(len)?)?;
        Some(String::from_utf8_lossy(s).into_owned())
    }
}

/// What one tag lexed to.
enum Lexed {
    Value(Prim),
    /// `0x0d` (the name's last component, or an identifier in a payload).
    Ident(String),
    /// `0x0e` (a name component, or an identifier in a payload).
    SubIdent(String),
    Terminator,
}

/// Read one token at `pos`: it and the offset after it.
fn lex(b: &Bin<'_>, pos: usize) -> Result<(Lexed, usize), String> {
    let tag = b.u8(pos).ok_or("the stream ends inside a record")?;
    let p = pos + 1;
    let trunc = || format!("truncated payload for tag {tag:#04x} at byte {pos}");
    let w = b.width;
    Ok(match tag {
        0x02 => (
            Lexed::Value(Prim::Int(i64::from(b.u8(p).ok_or_else(trunc)?))),
            p + 1,
        ),
        0x03 => {
            let s = b.b.get(p..p + 2).ok_or_else(trunc)?;
            (
                Lexed::Value(Prim::Int(i64::from(i16::from_le_bytes([s[0], s[1]])))),
                p + 2,
            )
        }
        0x04 | 0x15 => (
            Lexed::Value(Prim::Int(b.int(p, w).ok_or_else(trunc)?)),
            p + w.bytes(),
        ),
        0x05 => {
            let s = b.b.get(p..p + 4).ok_or_else(trunc)?;
            let v = f32::from_le_bytes([s[0], s[1], s[2], s[3]]);
            (Lexed::Value(Prim::Real(f64::from(v))), p + 4)
        }
        0x06 => (Lexed::Value(Prim::Real(b.f64(p).ok_or_else(trunc)?)), p + 8),
        0x07 => {
            let len = usize::from(b.u8(p).ok_or_else(trunc)?);
            (
                Lexed::Value(Prim::Str(b.text(p + 1, len).ok_or_else(trunc)?)),
                p + 1 + len,
            )
        }
        0x08 => {
            let s = b.b.get(p..p + 2).ok_or_else(trunc)?;
            let len = usize::from(u16::from_le_bytes([s[0], s[1]]));
            (
                Lexed::Value(Prim::Str(b.text(p + 2, len).ok_or_else(trunc)?)),
                p + 2 + len,
            )
        }
        0x09 | 0x12 => {
            let len = b.int(p, w).ok_or_else(trunc)?;
            let len = usize::try_from(len).map_err(|_| "a negative string length".to_string())?;
            let at = p + w.bytes();
            (
                Lexed::Value(Prim::Str(b.text(at, len).ok_or_else(trunc)?)),
                at + len,
            )
        }
        0x0a => (Lexed::Value(Prim::Bool(true)), p),
        0x0b => (Lexed::Value(Prim::Bool(false)), p),
        0x0c => (
            Lexed::Value(Prim::Ref(b.int(p, w).ok_or_else(trunc)?)),
            p + w.bytes(),
        ),
        0x0d | 0x0e => {
            let len = usize::from(b.u8(p).ok_or_else(trunc)?);
            let s = b.text(p + 1, len).ok_or_else(trunc)?;
            (
                if tag == 0x0d {
                    Lexed::Ident(s)
                } else {
                    Lexed::SubIdent(s)
                },
                p + 1 + len,
            )
        }
        0x0f => (Lexed::Value(Prim::Open), p),
        0x10 => (Lexed::Value(Prim::Close), p),
        0x11 => (Lexed::Terminator, p),
        0x13 | 0x14 => (
            Lexed::Value(Prim::Triple(b.triple(p).ok_or_else(trunc)?)),
            p + 24,
        ),
        0x16 => {
            let (u, v) = (b.f64(p).ok_or_else(trunc)?, b.f64(p + 8).ok_or_else(trunc)?);
            // A parameter pair is two fields.
            return Ok((Lexed::Value(Prim::Triple([u, v, f64::NAN])), p + 16));
        }
        0x17 => (
            Lexed::Value(Prim::Int(b.int(p, Width::Eight).ok_or_else(trunc)?)),
            p + 8,
        ),
        other => return Err(format!("unrecognised tag {other:#04x} at byte {pos}")),
    })
}

/// The offset a tagged string starts at, and the string, in the header.
fn header_string(b: &Bin<'_>, at: usize) -> Option<(String, usize)> {
    if b.u8(at)? != 0x07 {
        return None;
    }
    let len = usize::from(b.u8(at + 1)?);
    Some((b.text(at + 2, len)?, at + 2 + len))
}

fn header_double(b: &Bin<'_>, at: usize) -> Option<(f64, usize)> {
    if b.u8(at)? != 0x06 {
        return None;
    }
    Some((b.f64(at + 1)?, at + 9))
}

fn parse_binary(bytes: &[u8]) -> Result<Stream, String> {
    let asm = bytes.starts_with(b"ASM BinaryFile");
    let eight = asm && bytes.get(14) == Some(&b'8');
    if asm && !matches!(bytes.get(14), Some(b'4' | b'8')) {
        return Err("an ASM binary stream whose width digit is neither 4 nor 8".into());
    }
    let width = if eight { Width::Eight } else { Width::Four };
    let b = Bin { b: bytes, width };
    let (version, entity_count, flags, mut at) = if eight {
        (b.u32(15), b.u64(31), b.u64(39), 47)
    } else {
        (
            b.u32(15),
            b.u32(23).map(u64::from),
            b.u32(27).map(u64::from),
            31,
        )
    };
    let version = version.ok_or("the binary header is truncated")?;
    if !VERSIONS.contains(&version) {
        return Err(format!(
            "save-format version {version} is not one this reader knows (ACIS 1.0 to 999.99)"
        ));
    }
    let mut strings = [None, None, None];
    for slot in &mut strings {
        let (s, next) =
            header_string(&b, at).ok_or("the binary header's product strings do not frame")?;
        *slot = Some(s);
        at = next;
    }
    let mut doubles = [0.0f64; 3];
    for d in &mut doubles {
        let (v, next) =
            header_double(&b, at).ok_or("the binary header's scale and tolerances do not frame")?;
        *d = v;
        at = next;
    }
    let [a, bb, c] = strings;
    let scale = Some(doubles[0]).filter(|s| s.is_finite() && *s > 0.0);
    let header = Header {
        version,
        entity_count: entity_count.unwrap_or(0),
        flags: flags.unwrap_or(0),
        product: a,
        product_version: bb,
        date: c,
        // Streams of every product that writes SAB are in centimetres, and say
        // so with a scale of 10; one without a usable scale is read the same.
        mm_per_unit: scale.unwrap_or(10.0),
        unit_declared: scale.is_some(),
        resabs: Some(doubles[1]).filter(|v| v.is_finite() && *v > 0.0),
        resnor: Some(doubles[2]).filter(|v| v.is_finite() && *v > 0.0),
        binary: true,
        asm,
    };

    let mut records: Vec<Record> = Vec::new();
    let mut prim_total = 0usize;
    let mut pos = at;
    while pos < bytes.len() {
        let mut parts: Vec<String> = Vec::new();
        let mut prims: Vec<Prim> = Vec::new();
        let mut name_done = false;
        let mut depth = 0usize;
        loop {
            if pos >= bytes.len() {
                // The last record of a stream may end at the end of the data
                // without its terminator tag once its name is read.
                if !parts.is_empty() && depth == 0 {
                    break;
                }
                return Err("the stream ends inside a record; the file is truncated".into());
            }
            let (lexed, next) = lex(&b, pos)?;
            pos = next;
            match lexed {
                Lexed::Terminator if depth == 0 => break,
                Lexed::Terminator => return Err("a record ends inside a subtype scope".into()),
                Lexed::SubIdent(s) if !name_done => parts.push(s),
                Lexed::Ident(s) if !name_done => {
                    parts.push(s);
                    name_done = true;
                    // The history partition opens with `delta_state`: the
                    // solved records end here.
                    if parts.len() == 1 && parts[0] == "delta_state" {
                        return Ok(finish_binary(header, records, bytes.len() - pos));
                    }
                }
                Lexed::Ident(s) | Lexed::SubIdent(s) => {
                    prim_total += 1;
                    prims.push(Prim::Word(s));
                }
                Lexed::Value(v) => {
                    name_done = true;
                    match v {
                        Prim::Open => {
                            depth += 1;
                            if depth > MAX_DEPTH {
                                return Err("a record nests subtypes too deeply".into());
                            }
                        }
                        Prim::Close => {
                            depth = depth
                                .checked_sub(1)
                                .ok_or("a record closes a scope it never opened")?;
                        }
                        _ => {}
                    }
                    prim_total += 1;
                    prims.push(v);
                }
            }
            if prim_total > MAX_PRIMS {
                return Err(format!("more than {MAX_PRIMS} fields"));
            }
        }
        if records.len() >= MAX_RECORDS {
            return Err(format!("more than {MAX_RECORDS} records"));
        }
        let name = parts.join("-");
        if name == "End-of-ACIS-data" || name == "End-of-ASM-data" {
            return Ok(finish_binary(
                header,
                records,
                bytes.len().saturating_sub(pos),
            ));
        }
        records.push(Record { name, prims });
    }
    Ok(finish_binary(header, records, 0))
}

fn finish_binary(header: Header, records: Vec<Record>, unread: usize) -> Stream {
    Stream {
        header,
        records,
        unread,
    }
}
