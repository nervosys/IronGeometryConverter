//! Byte reading and chunk framing of a 3dm archive.
//!
//! Follows cadmpeg-codec-rhino 0.6.12 `chunks.rs` (`chunk_at`, the choice of
//! checksum by typecode and archive version, the width of a short chunk's
//! value), `wire.rs` (the mixed-endian UUID) and `settings.rs` (the finite
//! `point`, `interval`, `bbox` and UTF-16 string readers).
//!
//! Changes from cadmpeg: errors are plain strings, not a framing-error type
//! with offsets and resource limits; no checksum is verified (the trailing
//! CRC of a chunk is cut off and left unread, so a damaged chunk is read as
//! far as its framing allows); and the reader takes no allocation context,
//! each count being bounded by the bytes that remain instead.

use std::ops::Range;

pub type R<T> = Result<T, String>;

/// A class or object id as the archive writes it: `data1` and the two shorts
/// little-endian, then eight bytes.
pub type Uuid = [u8; 16];

/// A UUID from its canonical groups, in the order the archive writes it.
pub const fn uuid(d1: u32, d2: u16, d3: u16, d4: [u8; 8]) -> Uuid {
    let a = d1.to_le_bytes();
    let b = d2.to_le_bytes();
    let c = d3.to_le_bytes();
    [
        a[0], a[1], a[2], a[3], b[0], b[1], c[0], c[1], d4[0], d4[1], d4[2], d4[3], d4[4], d4[5],
        d4[6], d4[7],
    ]
}

pub const SHORT: u32 = 0x8000_0000;
pub const CRC: u32 = 0x8000;
pub const ENDOFFILE: u32 = 0x7fff;
pub const ENDOFTABLE: u32 = 0xffff_ffff;
pub const ANONYMOUS: u32 = 0x4000_8000;
pub const MODEL_ATTRIBUTES: u32 = 0x4000_8002;
pub const CLASS: u32 = 0x0002_7ffa;
pub const CLASS_UUID: u32 = 0x0002_fffb;
pub const CLASS_DATA: u32 = 0x0002_fffc;

pub const TABLE_PROPERTIES: u32 = 0x1000_0014;
pub const TABLE_SETTINGS: u32 = 0x1000_0015;
pub const TABLE_MATERIAL: u32 = 0x1000_0010;
pub const TABLE_LAYER: u32 = 0x1000_0011;
pub const TABLE_OBJECT: u32 = 0x1000_0013;
pub const TABLE_INSTANCE_DEFINITION: u32 = 0x1000_0021;

pub const REC_UNITS: u32 = 0x2000_8031;
pub const REC_MATERIAL: u32 = 0x2000_8040;
pub const REC_LAYER: u32 = 0x2000_8050;
pub const REC_OBJECT: u32 = 0x2000_8070;
pub const REC_INSTANCE_DEFINITION: u32 = 0x2000_8076;
pub const WRITER_VERSION: u32 = 0xa000_0026;

/// The archive version word, which decides how a chunk is framed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ar {
    pub version: u32,
}

impl Ar {
    /// Whether chunk lengths and short values are eight bytes (version 5 on).
    pub fn wide(self) -> bool {
        self.version >= 50
    }
    /// Whether a chunk with the CRC bit ends in a CRC-32.
    pub fn crc(self) -> bool {
        self.version >= 2
    }
}

/// What every geometry reader needs: the bytes, how they are framed, the
/// factor from the file's length unit to millimetres, and the writer's
/// version (some layouts changed with it).
#[derive(Clone, Copy)]
pub struct Env<'a> {
    pub data: &'a [u8],
    pub ar: Ar,
    pub scale: f64,
    pub writer: Option<i64>,
}

/// A bounded cursor over the archive.
#[derive(Clone)]
pub struct Rd<'a> {
    data: &'a [u8],
    pos: usize,
    end: usize,
}

impl<'a> Rd<'a> {
    pub fn new(data: &'a [u8], range: Range<usize>) -> R<Self> {
        if range.start > range.end || range.end > data.len() {
            return Err(format!(
                "range {}..{} lies outside the {} byte archive",
                range.start,
                range.end,
                data.len()
            ));
        }
        Ok(Self {
            data,
            pos: range.start,
            end: range.end,
        })
    }
    pub fn pos(&self) -> usize {
        self.pos
    }
    pub fn end(&self) -> usize {
        self.end
    }
    pub fn remaining(&self) -> usize {
        self.end - self.pos
    }
    pub fn take(&mut self, n: usize) -> R<&'a [u8]> {
        if n > self.remaining() {
            return Err(format!(
                "needs {n} bytes at offset {} but {} remain",
                self.pos,
                self.remaining()
            ));
        }
        let s = &self.data[self.pos..self.pos + n];
        self.pos += n;
        Ok(s)
    }
    pub fn skip(&mut self, n: usize) -> R<()> {
        self.take(n).map(|_| ())
    }
    pub fn array<const N: usize>(&mut self) -> R<[u8; N]> {
        let s = self.take(N)?;
        let mut a = [0u8; N];
        a.copy_from_slice(s);
        Ok(a)
    }
    pub fn u8(&mut self) -> R<u8> {
        Ok(self.array::<1>()?[0])
    }
    pub fn bool(&mut self) -> R<bool> {
        Ok(self.u8()? != 0)
    }
    pub fn u32(&mut self) -> R<u32> {
        Ok(u32::from_le_bytes(self.array()?))
    }
    pub fn i32(&mut self) -> R<i32> {
        Ok(i32::from_le_bytes(self.array()?))
    }
    pub fn i64(&mut self) -> R<i64> {
        Ok(i64::from_le_bytes(self.array()?))
    }
    /// A finite `f64`.
    pub fn f64(&mut self) -> R<f64> {
        let v = f64::from_le_bytes(self.array()?);
        if v.is_finite() {
            Ok(v)
        } else {
            Err(format!("a non-finite number at offset {}", self.pos - 8))
        }
    }
    pub fn uuid(&mut self) -> R<Uuid> {
        self.array()
    }
    pub fn point(&mut self) -> R<[f64; 3]> {
        Ok([self.f64()?, self.f64()?, self.f64()?])
    }
    pub fn interval(&mut self) -> R<[f64; 2]> {
        Ok([self.f64()?, self.f64()?])
    }
    /// Six numbers: a bounding box, which is not used.
    pub fn bbox(&mut self) -> R<()> {
        self.skip(48)
    }
    /// A count of `elem`-byte items the rest of the range must be able to
    /// hold, at most `cap`.
    pub fn count(&mut self, elem: usize, cap: usize) -> R<usize> {
        let at = self.pos;
        let n = self.i32()?;
        let n = usize::try_from(n).map_err(|_| format!("a negative count at offset {at}"))?;
        if n > cap {
            return Err(format!("a count of {n} at offset {at} exceeds {cap}"));
        }
        let need = n
            .checked_mul(elem.max(1))
            .ok_or_else(|| format!("a count of {n} at offset {at} overflows"))?;
        if need > self.remaining() {
            return Err(format!(
                "a count of {n} at offset {at} needs {need} bytes and {} remain",
                self.remaining()
            ));
        }
        Ok(n)
    }
    /// A string: a unit count including the terminating zero, then the
    /// UTF-16 units.
    pub fn utf16(&mut self) -> R<String> {
        let at = self.pos;
        let n = usize::try_from(self.u32()?).map_err(|_| "string length".to_string())?;
        if n > 1 << 20 || n * 2 > self.remaining() {
            return Err(format!("a string of {n} units at offset {at} does not fit"));
        }
        let bytes = self.take(n * 2)?;
        let units: Vec<u16> = bytes
            .chunks_exact(2)
            .map(|c| u16::from_le_bytes([c[0], c[1]]))
            .take_while(|u| *u != 0)
            .collect();
        Ok(String::from_utf16_lossy(&units))
    }
}

/// One chunk: where it starts, its typecode, and either an inline value or a
/// body.
#[derive(Debug, Clone)]
pub struct Chunk {
    pub start: usize,
    pub typecode: u32,
    pub short: bool,
    pub value: i64,
    /// The body without a trailing checksum; empty for a short chunk.
    pub body: Range<usize>,
    /// Where the chunk ends: the next sibling begins here.
    pub next: usize,
}

/// The chunk that begins at `start` inside the bytes up to `end`.
pub fn chunk_at(data: &[u8], start: usize, end: usize, ar: Ar) -> R<Chunk> {
    let mut rd = Rd::new(data, start..end)?;
    let typecode = rd.u32()?;
    let short = typecode & SHORT != 0;
    let value = if ar.wide() {
        rd.i64()?
    } else if !short
        || matches!(
            typecode,
            0x8000_0001 | 0x8000_0002 | 0xa000_0026 | 0x8200_0071
        )
    {
        i64::from(rd.u32()?)
    } else {
        i64::from(rd.i32()?)
    };
    let body_start = rd.pos();
    if short || value < 0 {
        return Ok(Chunk {
            start,
            typecode,
            short: true,
            value,
            body: body_start..body_start,
            next: body_start,
        });
    }
    let len = usize::try_from(value).map_err(|_| format!("chunk length at offset {start}"))?;
    let declared_end = body_start
        .checked_add(len)
        .filter(|e| *e <= end)
        .ok_or_else(|| format!("the chunk at offset {start} runs past its parent"))?;
    let crc = if ar.crc() && typecode & CRC != 0 {
        4
    } else {
        0
    };
    if len < crc {
        return Err(format!(
            "the chunk at offset {start} is too short for its CRC"
        ));
    }
    Ok(Chunk {
        start,
        typecode,
        short: false,
        value,
        body: body_start..declared_end - crc,
        next: declared_end,
    })
}

/// A class wrapper: the class id and where its data lies.
#[derive(Debug, Clone)]
pub struct Class {
    pub id: Uuid,
    pub data: Range<usize>,
}

/// The class wrapper chunk at `start`, and where it ends.
pub fn class_at(data: &[u8], start: usize, end: usize, ar: Ar) -> R<(Class, usize)> {
    let wrap = chunk_at(data, start, end, ar)?;
    if wrap.typecode != CLASS || wrap.short {
        return Err(format!("no class wrapper at offset {start}"));
    }
    let mut pos = wrap.body.start;
    let mut id = None;
    let mut body = None;
    while pos < wrap.body.end && body.is_none() {
        let c = chunk_at(data, pos, wrap.body.end, ar)?;
        match c.typecode {
            CLASS_UUID if !c.short => {
                if c.body.len() < 16 {
                    return Err(format!("the class id at offset {pos} is short"));
                }
                let mut rd = Rd::new(data, c.body.clone())?;
                id = Some(rd.uuid()?);
            }
            CLASS_DATA if !c.short => body = Some(c.body.clone()),
            _ => {}
        }
        pos = c.next;
    }
    match (id, body) {
        (Some(id), Some(data)) => Ok((Class { id, data }, wrap.next)),
        _ => Err(format!("the class wrapper at offset {start} is incomplete")),
    }
}

/// The version byte of a class: major in the high nibble, then minor.
pub fn packed(rd: &mut Rd<'_>) -> R<(u8, u8)> {
    let v = rd.u8()?;
    Ok((v >> 4, v & 15))
}
