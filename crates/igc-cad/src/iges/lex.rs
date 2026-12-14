//! The IGES fixed-format text file: sections, Global parameters, Directory
//! entries and Parameter Data records.
//!
//! Ported from cadmpeg-codec-iges 0.6.12 (Apache-2.0): `card.rs` and
//! `reader.rs` (80-column cards and the S/G/D/P/T sections), `global.rs`
//! (delimiters and the 26 Global fields), `directory.rs` (the two-card
//! Directory entry and its status number) and `parameter.rs` (Hollerith
//! strings, integers and reals).
//!
//! Changes from cadmpeg:
//!
//! - One small, forgiving data model instead of cadmpeg's typed profile
//!   machinery: a field that cannot be read is an omitted field, and only a
//!   file with no Terminate card or no Global section is refused outright.
//! - Reals carry the **resolution of the digits actually written**
//!   ([`Real::res`]). cadmpeg's `number_uncertainty` takes only the Global
//!   section's declared significance, so a rotation matrix written to nine
//!   digits by a writer that declares six (or the reverse) is judged against
//!   the wrong bound and rejected as not orthonormal. Here the bound comes
//!   from each number's own text.
//! - Binary and compressed-ASCII IGES are refused with a message instead of
//!   decoded.
//! - Every count read from the file is bounded by what the file contains.

/// One IGES token of a Parameter Data record or the Global section.
#[derive(Debug, Clone, PartialEq)]
pub enum Tok {
    /// Nothing between two delimiters.
    Omitted,
    Int(i64),
    Real(Real),
    /// A Hollerith string (`5HSOLID`), as bytes widened to characters.
    Str(String),
    /// Text that is none of the above.
    Bad,
}

/// A real number together with how precisely it was written.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Real {
    pub value: f64,
    /// Half a unit in the last written decimal place. Zero for a number
    /// written with no fractional digits (`25.`), which is taken as exact.
    pub res: f64,
}

/// Parse one numeric token. `None` when the text is not a number.
pub fn parse_number(text: &str) -> Option<Tok> {
    let s = text.trim();
    if s.is_empty() {
        return Some(Tok::Omitted);
    }
    let b = s.as_bytes();
    let mut i = 0;
    let mut negative = false;
    if b[i] == b'+' || b[i] == b'-' {
        negative = b[i] == b'-';
        i += 1;
    }
    let int_start = i;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    let int_digits = &s[int_start..i];
    if i == b.len() {
        // A plain integer.
        if int_digits.is_empty() {
            return None;
        }
        let v: i64 = int_digits.parse().ok()?;
        return Some(Tok::Int(if negative { -v } else { v }));
    }
    let mut frac_digits = "";
    let mut has_point = false;
    if b[i] == b'.' {
        has_point = true;
        i += 1;
        let fs = i;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
        frac_digits = &s[fs..i];
    }
    if int_digits.is_empty() && frac_digits.is_empty() {
        return None;
    }
    let mut exp: i32 = 0;
    let mut has_exp = false;
    if i < b.len() {
        // `E`, `D` (Fortran double), or a bare sign (`1.5+3`).
        let mut j = i;
        if matches!(b[j], b'E' | b'e' | b'D' | b'd') {
            j += 1;
        } else if !(b[j] == b'+' || b[j] == b'-') {
            return None;
        }
        let mut exp_negative = false;
        if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
            exp_negative = b[j] == b'-';
            j += 1;
        }
        let es = j;
        while j < b.len() && b[j].is_ascii_digit() {
            j += 1;
        }
        if j != b.len() || es == j || j - es > 5 {
            return None;
        }
        let e: i32 = s[es..j].parse().ok()?;
        exp = if exp_negative { -e } else { e };
        has_exp = true;
    }
    if !has_point && !has_exp {
        return None;
    }
    let text = format!(
        "{}{}.{}e{}",
        if negative { "-" } else { "" },
        if int_digits.is_empty() {
            "0"
        } else {
            int_digits
        },
        if frac_digits.is_empty() {
            "0"
        } else {
            frac_digits
        },
        exp
    );
    let value: f64 = text.parse().ok()?;
    if !value.is_finite() {
        return None;
    }
    let res = if frac_digits.is_empty() {
        0.0
    } else {
        0.5 * 10f64.powi(exp - frac_digits.len() as i32)
    };
    Some(Tok::Real(Real { value, res }))
}

/// Split `bytes` into fields at `delim`, ending at `rec`, honouring Hollerith
/// strings. Returns the tokens and whether anything unreadable was met.
pub fn lex_fields(bytes: &[u8], delim: u8, rec: u8) -> (Vec<Tok>, bool) {
    let mut toks = Vec::new();
    let mut bad = false;
    let mut i = 0;
    let n = bytes.len();
    loop {
        // Skip blanks before the field.
        let mut j = i;
        while j < n && bytes[j] == b' ' {
            j += 1;
        }
        // Hollerith: digits then H.
        let mut k = j;
        while k < n && bytes[k].is_ascii_digit() && k - j < 9 {
            k += 1;
        }
        let tok;
        if k > j && k < n && bytes[k] == b'H' {
            let len: usize = std::str::from_utf8(&bytes[j..k])
                .ok()
                .and_then(|s| s.parse().ok())
                .unwrap_or(usize::MAX);
            let start = k + 1;
            if len <= n.saturating_sub(start) {
                let s: String = bytes[start..start + len]
                    .iter()
                    .map(|b| *b as char)
                    .collect();
                i = start + len;
                // Only blanks may follow before the delimiter.
                while i < n && bytes[i] == b' ' {
                    i += 1;
                }
                if i < n && bytes[i] != delim && bytes[i] != rec {
                    // The string was shorter than declared: text where a
                    // delimiter belongs.
                    bad = true;
                    toks.push(Tok::Bad);
                    while i < n && bytes[i] != delim && bytes[i] != rec {
                        i += 1;
                    }
                } else {
                    tok = Tok::Str(s);
                    toks.push(tok);
                }
            } else {
                bad = true;
                toks.push(Tok::Bad);
                i = n;
            }
        } else {
            let mut e = j;
            while e < n && bytes[e] != delim && bytes[e] != rec {
                e += 1;
            }
            let text: String = bytes[j..e].iter().map(|b| *b as char).collect();
            match parse_number(&text) {
                Some(t) => toks.push(t),
                None => {
                    bad = true;
                    toks.push(Tok::Bad);
                }
            }
            i = e;
        }
        if i >= n {
            break;
        }
        let c = bytes[i];
        i += 1;
        if c == rec {
            break;
        }
        if i >= n {
            // Delimiter then nothing: a trailing omitted field.
            toks.push(Tok::Omitted);
            break;
        }
    }
    (toks, bad)
}

/// One Parameter Data record: the entity type and its fields after it.
#[derive(Debug, Clone, Default)]
pub struct Record {
    pub kind: i64,
    /// Fields 2 onward: `toks[0]` is the first parameter after the type.
    pub toks: Vec<Tok>,
    /// A field could not be read.
    pub bad: bool,
}

impl Record {
    pub fn tok(&self, i: usize) -> &Tok {
        self.toks.get(i).unwrap_or(&Tok::Omitted)
    }

    /// An integer field; a real with an integral value counts.
    pub fn int(&self, i: usize) -> Option<i64> {
        match self.tok(i) {
            Tok::Int(v) => Some(*v),
            Tok::Real(r) if r.value.fract() == 0.0 && r.value.abs() < 1e15 => Some(r.value as i64),
            _ => None,
        }
    }

    pub fn int_or(&self, i: usize, default: i64) -> i64 {
        self.int(i).unwrap_or(default)
    }

    /// A numeric field. An omitted one is `None`.
    pub fn real(&self, i: usize) -> Option<f64> {
        match self.tok(i) {
            Tok::Int(v) => Some(*v as f64),
            Tok::Real(r) => Some(r.value),
            _ => None,
        }
    }

    pub fn real_or(&self, i: usize, default: f64) -> f64 {
        self.real(i).unwrap_or(default)
    }

    /// The written resolution of a numeric field (zero for an integer).
    pub fn res(&self, i: usize) -> f64 {
        match self.tok(i) {
            Tok::Real(r) => r.res,
            _ => 0.0,
        }
    }

    pub fn text(&self, i: usize) -> Option<&str> {
        match self.tok(i) {
            Tok::Str(s) => Some(s),
            _ => None,
        }
    }

    /// A point of three consecutive numeric fields.
    pub fn point(&self, i: usize) -> Option<[f64; 3]> {
        Some([self.real(i)?, self.real(i + 1)?, self.real(i + 2)?])
    }

    pub fn len(&self) -> usize {
        self.toks.len()
    }

    pub fn is_empty(&self) -> bool {
        self.toks.is_empty()
    }
}

/// The Global section, reduced to what geometry needs.
#[derive(Debug, Clone)]
pub struct Global {
    pub delim: u8,
    pub rec: u8,
    pub product: String,
    pub file_name: String,
    pub system: String,
    pub scale: Option<f64>,
    pub unit_flag: Option<i64>,
    pub unit_name: Option<String>,
    pub resolution: Option<f64>,
    pub max_coordinate: Option<f64>,
    pub version: Option<i64>,
}

impl Default for Global {
    fn default() -> Self {
        Self {
            delim: b',',
            rec: b';',
            product: String::new(),
            file_name: String::new(),
            system: String::new(),
            scale: None,
            unit_flag: None,
            unit_name: None,
            resolution: None,
            max_coordinate: None,
            version: None,
        }
    }
}

/// A delimiter must be a printable character that cannot be part of a number
/// or a Hollerith count.
fn delimiter_ok(c: u8) -> bool {
    c.is_ascii_graphic() && !c.is_ascii_alphanumeric() && !matches!(c, b'+' | b'-' | b'.')
}

impl Global {
    /// Parse the concatenated Global section text.
    pub fn parse(text: &[u8]) -> Result<Global, String> {
        let mut g = Global::default();
        let mut pos = 0usize;
        // Field 1: the parameter delimiter, `1H,` or omitted.
        let n = text.len();
        let starts_h = |at: usize| {
            at + 2 < n && text.get(at) == Some(&b'1') && text.get(at + 1) == Some(&b'H')
        };
        if starts_h(0) {
            let d = text[2];
            if !delimiter_ok(d) {
                return Err("the Global section declares an unusable parameter delimiter".into());
            }
            g.delim = d;
            pos = 3;
        }
        if text.get(pos) == Some(&g.delim) {
            pos += 1;
        } else if pos < n {
            return Err("the Global section's first fields are malformed".into());
        }
        // Field 2: the record delimiter.
        if starts_h(pos) {
            let d = text[pos + 2];
            if !delimiter_ok(d) || d == g.delim {
                return Err("the Global section declares an unusable record delimiter".into());
            }
            g.rec = d;
            pos += 3;
        }
        if text.get(pos) == Some(&g.delim) {
            pos += 1;
        }
        let rest = text.get(pos..).unwrap_or(&[]);
        let (toks, bad) = lex_fields(rest, g.delim, g.rec);
        if bad {
            return Err("a Global field is malformed (a Hollerith string of the wrong length, or text where a number belongs)".into());
        }
        // `toks[0]` is field 3.
        let field = |f: usize| toks.get(f - 3).unwrap_or(&Tok::Omitted);
        let string = |f: usize| match field(f) {
            Tok::Str(s) => s.clone(),
            _ => String::new(),
        };
        let real = |f: usize| match field(f) {
            Tok::Real(r) => Some(r.value),
            Tok::Int(v) => Some(*v as f64),
            _ => None,
        };
        g.product = string(3);
        g.file_name = string(4);
        g.system = string(5);
        g.scale = real(13).filter(|s| *s > 0.0);
        g.unit_flag = match field(14) {
            Tok::Int(v) => Some(*v),
            _ => None,
        };
        g.unit_name = match field(15) {
            Tok::Str(s) => Some(s.clone()),
            _ => None,
        };
        g.resolution = real(19).filter(|s| *s > 0.0);
        g.max_coordinate = real(20).filter(|s| *s > 0.0);
        g.version = match field(23) {
            Tok::Int(v) => Some(*v),
            _ => None,
        };
        Ok(g)
    }

    /// Millimetres per model unit, and what the file called it.
    pub fn unit_mm(&self) -> Option<(f64, String)> {
        let by_name = |name: &str| -> Option<f64> {
            let n = name.trim().to_ascii_uppercase();
            let n = n.trim_start_matches(|c: char| c.is_ascii_digit() || c == '.' || c == ' ');
            Some(match n {
                "IN" | "INCH" | "INCHES" => 25.4,
                "MM" => 1.0,
                "FT" | "FEET" | "FOOT" => 304.8,
                "MI" | "MILE" | "MILES" => 1_609_344.0,
                "M" | "METER" | "METRE" | "METERS" => 1000.0,
                "KM" => 1_000_000.0,
                "MIL" | "MILS" => 0.0254,
                "UM" | "MICRON" | "MICRONS" => 0.001,
                "CM" => 10.0,
                "UIN" | "MICROINCH" => 2.54e-5,
                _ => return None,
            })
        };
        let named = self.unit_name.as_deref();
        let from_flag = match self.unit_flag? {
            1 => Some(25.4),
            2 => Some(1.0),
            3 => named.and_then(by_name),
            4 => Some(304.8),
            5 => Some(1_609_344.0),
            6 => Some(1000.0),
            7 => Some(1_000_000.0),
            8 => Some(0.0254),
            9 => Some(0.001),
            10 => Some(10.0),
            11 => Some(2.54e-5),
            _ => None,
        };
        let mm = from_flag.or_else(|| named.and_then(by_name))?;
        let label = match (self.unit_flag, named) {
            (_, Some(n)) if !n.trim().is_empty() => n.trim().to_string(),
            (Some(f), _) => format!("unit flag {f}"),
            _ => "unknown".into(),
        };
        Some((mm, label))
    }
}

/// The two-card Directory entry of one entity.
#[derive(Debug, Clone, Default)]
pub struct DirEntry {
    pub kind: i64,
    /// Parameter Data sequence number of the first line (1-based).
    pub pdata: i64,
    pub structure: i64,
    pub font: i64,
    pub level: i64,
    pub view: i64,
    /// Pointer to the entity's own 124, or 0.
    pub transform: i64,
    pub label_display: i64,
    /// The status number's four two-digit pairs.
    pub blank: i64,
    pub subordinate: i64,
    pub use_flag: i64,
    pub hierarchy: i64,
    pub weight: i64,
    /// Positive 1-8: a standard colour; negative: minus the DE of a 314.
    pub colour: i64,
    pub lines: i64,
    pub form: i64,
    pub label: String,
}

/// A whole IGES file, as its cards.
#[derive(Debug, Default)]
pub struct IgesFile {
    pub start: String,
    pub global: Global,
    pub entries: Vec<DirEntry>,
    /// The Parameter Data cards' columns 1-64.
    pub pcards: Vec<Vec<u8>>,
    pub terminate: bool,
    /// Cards that belong to no section.
    pub stray: usize,
}

fn field(card: &[u8], from: usize) -> i64 {
    let slice = card.get(from..from + 8).unwrap_or(&[]);
    let s: String = slice.iter().map(|b| *b as char).collect();
    s.trim().parse().unwrap_or(0)
}

fn pair(status: &[u8], at: usize) -> i64 {
    let s: String = status
        .get(at..at + 2)
        .unwrap_or(&[])
        .iter()
        .map(|b| *b as char)
        .collect();
    s.trim().parse().unwrap_or(0)
}

/// Split the file into 80-column cards.
fn cards(bytes: &[u8]) -> Vec<&[u8]> {
    let has_break = bytes.iter().any(|b| *b == b'\n' || *b == b'\r');
    if !has_break {
        return bytes.chunks(80).collect();
    }
    bytes
        .split(|b| *b == b'\n' || *b == b'\r')
        .filter(|l| !l.is_empty())
        .collect()
}

impl IgesFile {
    /// Read the cards of a file. Refuses what is not fixed-format ASCII IGES
    /// or has no Terminate card.
    pub fn parse(bytes: &[u8]) -> Result<IgesFile, String> {
        let mut file = IgesFile::default();
        let mut global_text: Vec<u8> = Vec::new();
        let mut d_cards: Vec<Vec<u8>> = Vec::new();
        let mut seen_global = false;
        let mut any_card = false;
        for line in cards(bytes) {
            if line.len() < 73 {
                if line.iter().any(|b| !b.is_ascii_whitespace()) {
                    file.stray += 1;
                }
                continue;
            }
            any_card = true;
            match line[72] {
                b'S' => {
                    if file.start.len() < 4096 {
                        let t: String = line[..72].iter().map(|b| *b as char).collect();
                        if !file.start.is_empty() {
                            file.start.push('\n');
                        }
                        file.start.push_str(t.trim_end());
                    }
                }
                b'G' => {
                    seen_global = true;
                    global_text.extend_from_slice(&line[..72]);
                }
                b'D' => d_cards.push(line[..72].to_vec()),
                b'P' => file.pcards.push(line[..64].to_vec()),
                b'T' => file.terminate = true,
                b'B' => {
                    return Err("this is binary IGES, which is not read".into());
                }
                b'C' => {
                    return Err("this is compressed ASCII IGES, which is not read".into());
                }
                _ => file.stray += 1,
            }
        }
        if !any_card {
            return Err("no 80-column IGES cards found".into());
        }
        if !file.terminate {
            return Err("The file has no Terminate section, so it is truncated".into());
        }
        if !seen_global {
            return Err("the file has no Global section".into());
        }
        // Trailing blanks on the last card are not part of the section.
        while global_text.last() == Some(&b' ') {
            global_text.pop();
        }
        file.global = Global::parse(&global_text)?;

        let (pairs, rest) = d_cards.as_chunks::<2>();
        let odd_card = !rest.is_empty();
        for pair_of_cards in pairs {
            let (a, b) = (&pair_of_cards[0], &pair_of_cards[1]);
            let status = a.get(64..72).unwrap_or(&[]);
            let label: String = b
                .get(56..64)
                .unwrap_or(&[])
                .iter()
                .map(|c| *c as char)
                .collect();
            file.entries.push(DirEntry {
                kind: field(a, 0),
                pdata: field(a, 8),
                structure: field(a, 16),
                font: field(a, 24),
                level: field(a, 32),
                view: field(a, 40),
                transform: field(a, 48),
                label_display: field(a, 56),
                blank: pair(status, 0),
                subordinate: pair(status, 2),
                use_flag: pair(status, 4),
                hierarchy: pair(status, 6),
                weight: field(b, 8),
                colour: field(b, 16),
                lines: field(b, 24),
                form: field(b, 32),
                label: label.trim().to_string(),
            });
        }
        if odd_card {
            file.stray += 1;
        }
        Ok(file)
    }

    /// The Directory entry a pointer names: odd positive DE sequence numbers.
    pub fn entry(&self, de: i64) -> Option<(usize, &DirEntry)> {
        if de < 1 || de % 2 == 0 {
            return None;
        }
        let idx = ((de - 1) / 2) as usize;
        self.entries.get(idx).map(|e| (idx, e))
    }

    /// The Parameter Data record of entry `idx`.
    pub fn record(&self, idx: usize) -> Option<Record> {
        let e = self.entries.get(idx)?;
        if e.pdata < 1 {
            return None;
        }
        let first = (e.pdata - 1) as usize;
        let count = if e.lines > 0 {
            (e.lines as usize).min(self.pcards.len().saturating_sub(first))
        } else {
            1
        };
        let mut data: Vec<u8> = Vec::new();
        let mut cards_used = 0usize;
        loop {
            let card = self.pcards.get(first + cards_used)?;
            data.extend_from_slice(card);
            cards_used += 1;
            let enough = if e.lines > 0 {
                cards_used >= count
            } else {
                // No declared line count: read until a card ends the record.
                data.iter().rev().find(|b| **b != b' ') == Some(&self.global.rec)
                    || first + cards_used >= self.pcards.len()
            };
            if enough || cards_used >= 512 {
                break;
            }
        }
        let (toks, bad) = lex_fields(&data, self.global.delim, self.global.rec);
        let kind = match toks.first() {
            Some(Tok::Int(v)) => *v,
            _ => e.kind,
        };
        Some(Record {
            kind,
            toks: toks.into_iter().skip(1).collect(),
            bad,
        })
    }
}
