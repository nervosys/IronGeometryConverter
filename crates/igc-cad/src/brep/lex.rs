//! The two encodings of an OpenCASCADE shape file, behind one cursor: text
//! (`CASCADE Topology V1..V3`) and binary (`Open CASCADE Topology V1..V4`).
//!
//! Follows cadmpeg-codec-freecad 0.6.12 `brep.rs`: `TokenCursor` (the text
//! token reader and its `count`, `boolean` and `finite_*` checks),
//! `BinaryCursor` (the little-endian reader, `section_count`, `line`,
//! `expanded_knots`) and the header tests at the top of `parse_text` and
//! `parse_binary_prefix`.
//!
//! Changes from cadmpeg:
//!
//! - One cursor serves both encodings, so the geometry readers in
//!   [`super::parse`] are written once; cadmpeg spells every table out twice.
//! - Text is tokenised as it is read, not split into a token vector first, so
//!   the memory a file needs is its own size and not sixteen bytes a token.
//! - The header may follow the lines FreeCAD and DRAW write before it
//!   (`DBRep_DrawableShape`, blank lines); cadmpeg searches the whole text for
//!   it and refuses a file that has it twice.
//! - A count is checked against the bytes left, so a count in the file can
//!   never size an allocation.

/// The most items any one table may declare.
pub const MAX_TABLE: usize = 1_000_000;

/// A reader over the bytes of a shape file, text or binary.
pub struct Cur<'a> {
    b: &'a [u8],
    pos: usize,
    pub binary: bool,
    pub version: u8,
}

type R<T> = Result<T, String>;

fn truncated(what: &str) -> String {
    format!("truncated {what}")
}

impl<'a> Cur<'a> {
    /// Find the header and start reading after it.
    pub fn open(b: &'a [u8]) -> R<Self> {
        let mut pos = 0usize;
        // The header is within the first few lines.
        for _ in 0..8 {
            let rest = b.get(pos..).unwrap_or(&[]);
            let end = rest.iter().position(|c| *c == b'\n');
            let line = &rest[..end.unwrap_or(rest.len())];
            let text = std::str::from_utf8(line).unwrap_or("").trim();
            let next = pos + end.map_or(rest.len(), |e| e + 1);
            let digit = |tail: &str| {
                tail.as_bytes()
                    .first()
                    .filter(|c| c.is_ascii_digit())
                    .map(|c| c - b'0')
            };
            if let Some(tail) = text.strip_prefix("Open CASCADE Topology V") {
                let version = digit(tail)
                    .filter(|v| (1..=4).contains(v))
                    .ok_or("this is not a supported binary shape version")?;
                return Ok(Cur {
                    b,
                    pos: next,
                    binary: true,
                    version,
                });
            }
            if let Some(tail) = text.strip_prefix("CASCADE Topology V") {
                let version = digit(tail)
                    .filter(|v| (1..=3).contains(v))
                    .ok_or("this is not a supported text shape version")?;
                return Ok(Cur {
                    b,
                    pos: next,
                    binary: false,
                    version,
                });
            }
            if end.is_none() {
                break;
            }
            pos = next;
        }
        Err("this is not an OpenCASCADE shape file (no topology header)".into())
    }

    pub fn remaining(&self) -> usize {
        self.b.len().saturating_sub(self.pos)
    }

    /// Whether `count` items of at least `tokens` text tokens or `bytes`
    /// binary bytes each could still be in the file.
    pub fn fits(&self, count: usize, tokens: usize, bytes: usize) -> bool {
        let each = if self.binary { bytes } else { tokens * 2 };
        count
            .checked_mul(each.max(1))
            .is_some_and(|n| n <= self.remaining().saturating_add(2))
    }

    fn token(&mut self, what: &str) -> R<&'a [u8]> {
        while self.b.get(self.pos).is_some_and(u8::is_ascii_whitespace) {
            self.pos += 1;
        }
        let start = self.pos;
        while self
            .b
            .get(self.pos)
            .is_some_and(|c| !c.is_ascii_whitespace())
        {
            self.pos += 1;
        }
        if start == self.pos {
            return Err(truncated(what));
        }
        Ok(&self.b[start..self.pos])
    }

    /// The next text token without taking it.
    pub fn peek_token(&self) -> Option<&'a [u8]> {
        let mut p = self.pos;
        while self.b.get(p).is_some_and(u8::is_ascii_whitespace) {
            p += 1;
        }
        let s = p;
        while self.b.get(p).is_some_and(|c| !c.is_ascii_whitespace()) {
            p += 1;
        }
        (s != p).then(|| &self.b[s..p])
    }

    /// The next text token, taken.
    pub fn word(&mut self, what: &str) -> R<&'a [u8]> {
        self.token(what)
    }

    fn take(&mut self, n: usize, what: &str) -> R<&'a [u8]> {
        let end = self.pos.checked_add(n).ok_or_else(|| truncated(what))?;
        let s = self.b.get(self.pos..end).ok_or_else(|| truncated(what))?;
        self.pos = end;
        Ok(s)
    }

    pub fn u8(&mut self, what: &str) -> R<u8> {
        Ok(self.take(1, what)?[0])
    }

    fn u16(&mut self, what: &str) -> R<u16> {
        let s = self.take(2, what)?;
        Ok(u16::from_le_bytes([s[0], s[1]]))
    }

    fn i32(&mut self, what: &str) -> R<i32> {
        let s = self.take(4, what)?;
        Ok(i32::from_le_bytes([s[0], s[1], s[2], s[3]]))
    }

    fn f64(&mut self, what: &str) -> R<f64> {
        let s = self.take(8, what)?;
        let mut a = [0u8; 8];
        a.copy_from_slice(s);
        Ok(f64::from_le_bytes(a))
    }

    fn text_int(&mut self, what: &str) -> R<i64> {
        let t = self.token(what)?;
        std::str::from_utf8(t)
            .ok()
            .and_then(|s| s.parse::<i64>().ok())
            .ok_or_else(|| format!("invalid {what}"))
    }

    /// A one-byte discriminant (binary) or an integer token (text).
    pub fn kind(&mut self, what: &str) -> R<u32> {
        if self.binary {
            Ok(u32::from(self.u8(what)?))
        } else {
            u32::try_from(self.text_int(what)?).map_err(|_| format!("invalid {what}"))
        }
    }

    /// A 0 or 1.
    pub fn flag(&mut self, what: &str) -> R<bool> {
        let v = if self.binary {
            i64::from(self.u8(what)?)
        } else {
            self.text_int(what)?
        };
        match v {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(format!("invalid {what}")),
        }
    }

    /// A spline degree: a 16-bit value (binary) or an integer token (text).
    pub fn degree(&mut self, what: &str) -> R<usize> {
        let v = if self.binary {
            i64::from(self.u16(what)?)
        } else {
            self.text_int(what)?
        };
        usize::try_from(v)
            .ok()
            .filter(|d| (1..=64).contains(d))
            .ok_or_else(|| format!("{what} is not between 1 and 64"))
    }

    /// A non-negative integer of at most `max`: a count or a table reference.
    pub fn count(&mut self, what: &str, max: usize) -> R<usize> {
        let v = if self.binary {
            i64::from(self.i32(what)?)
        } else {
            self.text_int(what)?
        };
        usize::try_from(v)
            .ok()
            .filter(|c| *c <= max)
            .ok_or_else(|| format!("{what} is out of range"))
    }

    /// A signed integer (a location power).
    pub fn signed(&mut self, what: &str) -> R<i64> {
        if self.binary {
            Ok(i64::from(self.i32(what)?))
        } else {
            self.text_int(what)
        }
    }

    pub fn real(&mut self, what: &str) -> R<f64> {
        let v = if self.binary {
            self.f64(what)?
        } else {
            let t = self.token(what)?;
            std::str::from_utf8(t)
                .ok()
                .and_then(|s| s.parse::<f64>().ok())
                .ok_or_else(|| format!("invalid {what}"))?
        };
        if v.is_finite() {
            Ok(v)
        } else {
            Err(format!("{what} is not finite"))
        }
    }

    pub fn p2(&mut self, what: &str) -> R<[f64; 2]> {
        Ok([self.real(what)?, self.real(what)?])
    }

    pub fn p3(&mut self, what: &str) -> R<[f64; 3]> {
        Ok([self.real(what)?, self.real(what)?, self.real(what)?])
    }

    /// A single-precision real, skipped: triangulation normals.
    pub fn skip_normals(&mut self, count: usize) -> R<()> {
        if self.binary {
            let n = count.checked_mul(12).ok_or("too many normals")?;
            self.take(n, "triangulation normals")?;
        } else {
            for _ in 0..count.checked_mul(3).ok_or("too many normals")? {
                self.real("triangulation normal")?;
            }
        }
        Ok(())
    }

    /// Skip `count` reals.
    pub fn skip_reals(&mut self, count: usize, what: &str) -> R<()> {
        if self.binary {
            let n = count.checked_mul(8).ok_or("too many values")?;
            self.take(n, what)?;
        } else {
            for _ in 0..count {
                self.real(what)?;
            }
        }
        Ok(())
    }

    /// Skip `count` integers (binary: 32-bit).
    pub fn skip_ints(&mut self, count: usize, what: &str) -> R<()> {
        if self.binary {
            let n = count.checked_mul(4).ok_or("too many values")?;
            self.take(n, what)?;
        } else {
            for _ in 0..count {
                self.text_int(what)?;
            }
        }
        Ok(())
    }

    /// A section header: `Name count`, as tokens (text) or as a line (binary).
    pub fn section(&mut self, name: &str) -> R<usize> {
        let parsed = if self.binary {
            let line = loop {
                let rest = self.b.get(self.pos..).unwrap_or(&[]);
                let end = rest
                    .iter()
                    .position(|c| *c == b'\n')
                    .ok_or_else(|| truncated(name))?;
                let line = std::str::from_utf8(&rest[..end])
                    .map_err(|_| format!("the {name} header is not text"))?;
                self.pos += end + 1;
                if !line.trim().is_empty() {
                    break line;
                }
            };
            let mut w = line.split_ascii_whitespace();
            if w.next() != Some(name) {
                return Err(format!("expected the {name} section, found {line:?}"));
            }
            w.next()
                .filter(|_| w.next().is_none())
                .and_then(|n| n.parse::<usize>().ok())
        } else {
            let t = self.token(name)?;
            if t != name.as_bytes() {
                return Err(format!(
                    "expected the {name} section, found {:?}",
                    String::from_utf8_lossy(&t[..t.len().min(24)])
                ));
            }
            let n = self.token(name)?;
            std::str::from_utf8(n)
                .ok()
                .and_then(|s| s.parse::<usize>().ok())
        };
        parsed
            .filter(|n| *n <= MAX_TABLE)
            .ok_or_else(|| format!("invalid {name} count"))
    }

    /// Whether every byte has been read.
    pub fn at_end(&self) -> bool {
        self.b
            .get(self.pos..)
            .is_none_or(|r| r.iter().all(u8::is_ascii_whitespace))
    }
}
