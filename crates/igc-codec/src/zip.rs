//! A read-only ZIP archive reader, ported from the reading side of the `zip`
//! crate 9.6.1 (MIT; see `THIRD-PARTY-NOTICES.md`).
//!
//! Files followed:
//!
//! - `read.rs` (central-directory walk, local-header checks, prefix handling
//!   by locating the end-of-central-directory record from the end of the
//!   archive, ZIP64 handling),
//! - `spec.rs` (the end-of-central-directory record, the ZIP64 locator and
//!   record, and the signatures),
//! - `types.rs` (the zip64 extended-information extra field, general-purpose
//!   flag bits),
//! - `cp437.rs` (file names without the UTF-8 flag are IBM code page 437).
//!
//! The writing side ([`ZipWriter`]) follows `write.rs` and `spec.rs`: local
//! headers, the central directory, the ZIP64 extra field and the ZIP64 end
//! records. It omits streaming, `Seek`, data descriptors, comments, extra
//! fields other than ZIP64, timestamps (every entry is dated 1980-01-01 so
//! output is deterministic), permissions, encryption and every method except
//! stored and deflated.
//!
//! What is omitted from reading: every compression method except stored (0) and
//! deflated (8) (an entry with another method reads as
//! [`ZipError::UnsupportedMethod`], the rest of the archive stays usable),
//! encryption (ZipCrypto and AES entries read as [`ZipError::Encrypted`]),
//! multi-disk archives, streaming reads, `Read`/`Seek` traits, timestamps,
//! permissions and the other extra fields.
//!
//! Where it differs from the original: the archive is one borrowed byte
//! slice, the entry count is capped, every offset and size is checked against
//! the slice, [`ZipArchive::read`] takes a size limit, and the inflated length
//! and CRC-32 are always verified. Input is untrusted: malformed archives are
//! a [`ZipError`], never a panic.

use crate::deflate::{Level, deflate};
use crate::inflate::{InflateError, crc32, inflate};
use std::collections::HashSet;
use std::fmt;

/// The most entries an archive may declare.
pub const MAX_ENTRIES: usize = 1_000_000;

const SIG_LOCAL: u32 = 0x0403_4b50;
const SIG_CENTRAL: u32 = 0x0201_4b50;
const SIG_EOCD: u32 = 0x0605_4b50;
const SIG_EOCD64: u32 = 0x0606_4b50;
const SIG_LOCATOR64: u32 = 0x0706_4b50;

const EOCD_LEN: usize = 22;
const LOCATOR64_LEN: usize = 20;
const EOCD64_LEN: usize = 56;
const CENTRAL_LEN: usize = 46;
const LOCAL_LEN: usize = 30;
const MAX_COMMENT: usize = 65_535;

const FLAG_ENCRYPTED: u16 = 1;
const FLAG_STRONG_ENCRYPTION: u16 = 1 << 6;
const FLAG_UTF8: u16 = 1 << 11;

/// Method 0: the data is stored as it is.
pub const METHOD_STORED: u16 = 0;
/// Method 8: the data is raw DEFLATE.
pub const METHOD_DEFLATED: u16 = 8;

/// Why an archive or an entry could not be read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ZipError {
    /// No end-of-central-directory record: not a ZIP archive, or truncated.
    NotAZip,
    /// The archive's structure is inconsistent.
    Invalid(&'static str),
    /// The archive declares more entries than this reader accepts.
    TooManyEntries(u64),
    /// The entry uses a compression method other than stored or deflated.
    UnsupportedMethod {
        /// The entry's name.
        name: String,
        /// The ZIP method number.
        method: u16,
    },
    /// The entry is encrypted.
    Encrypted {
        /// The entry's name.
        name: String,
    },
    /// The entry's declared uncompressed size exceeds the caller's limit.
    TooLarge {
        /// The entry's name.
        name: String,
        /// The declared uncompressed size.
        size: u64,
        /// The limit that was given.
        limit: usize,
    },
    /// The data's length is not what the entry declares.
    SizeMismatch {
        /// The entry's name.
        name: String,
    },
    /// The data's CRC-32 is not the one the entry declares.
    CrcMismatch {
        /// The entry's name.
        name: String,
        /// The CRC-32 the directory declares.
        expected: u32,
        /// The CRC-32 of the data.
        actual: u32,
    },
    /// The entry's DEFLATE stream is malformed.
    Inflate {
        /// The entry's name.
        name: String,
        /// What the decoder reported.
        error: InflateError,
    },
}

impl fmt::Display for ZipError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ZipError::NotAZip => write!(
                f,
                "no zip end-of-central-directory record (not a zip, or truncated)"
            ),
            ZipError::Invalid(what) => write!(f, "invalid zip archive: {what}"),
            ZipError::TooManyEntries(n) => write!(
                f,
                "zip archive declares {n} entries (the limit is {MAX_ENTRIES})"
            ),
            ZipError::UnsupportedMethod { name, method } => {
                write!(f, "unsupported compression method {method} for `{name}`")
            }
            ZipError::Encrypted { name } => write!(f, "`{name}` is encrypted"),
            ZipError::TooLarge { name, size, limit } => write!(
                f,
                "`{name}` is {size} bytes uncompressed, over the limit of {limit}"
            ),
            ZipError::SizeMismatch { name } => write!(
                f,
                "`{name}` does not have the size its directory entry declares"
            ),
            ZipError::CrcMismatch {
                name,
                expected,
                actual,
            } => write!(
                f,
                "`{name}` fails its CRC-32 check (expected {expected:08x}, got {actual:08x})"
            ),
            ZipError::Inflate { name, error } => write!(f, "`{name}`: {error}"),
        }
    }
}

impl std::error::Error for ZipError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            ZipError::Inflate { error, .. } => Some(error),
            _ => None,
        }
    }
}

type Result<T> = std::result::Result<T, ZipError>;

/// One central-directory entry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ZipEntry {
    /// The file name, decoded as UTF-8 (general-purpose bit 11) or CP437.
    pub name: String,
    /// The size of the stored data.
    pub compressed_size: u64,
    /// The size once decompressed, as the directory declares it.
    pub uncompressed_size: u64,
    /// The ZIP compression method number (0 stored, 8 deflated).
    pub method: u16,
    /// The CRC-32 of the uncompressed data, as the directory declares it.
    pub crc32: u32,
    /// The general-purpose bit flags.
    pub flags: u16,
    /// Where the local header starts, from the start of the slice (any prefix
    /// before the archive is already added in).
    local_header_offset: u64,
    /// The file-name length the directory declares; the local header must agree.
    name_len: u16,
}

impl ZipEntry {
    /// Whether the entry is a directory (a name ending in `/`).
    pub fn is_dir(&self) -> bool {
        self.name.ends_with('/')
    }

    /// Whether the entry is encrypted.
    pub fn is_encrypted(&self) -> bool {
        self.flags & (FLAG_ENCRYPTED | FLAG_STRONG_ENCRYPTION) != 0
    }

    /// Where the entry's local header starts in the slice.
    pub fn local_header_offset(&self) -> u64 {
        self.local_header_offset
    }
}

/// A ZIP archive's central directory over a borrowed byte slice.
#[derive(Debug, Clone)]
pub struct ZipArchive<'a> {
    bytes: &'a [u8],
    entries: Vec<ZipEntry>,
}

fn u16_at(b: &[u8], o: usize) -> Option<u16> {
    let s = b.get(o..o.checked_add(2)?)?;
    Some(u16::from_le_bytes([s[0], s[1]]))
}

fn u32_at(b: &[u8], o: usize) -> Option<u32> {
    let s = b.get(o..o.checked_add(4)?)?;
    Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

fn u64_at(b: &[u8], o: usize) -> Option<u64> {
    let s = b.get(o..o.checked_add(8)?)?;
    let mut a = [0u8; 8];
    a.copy_from_slice(s);
    Some(u64::from_le_bytes(a))
}

/// Where the central directory is and how many entries it holds.
struct Directory {
    /// Bytes before the archive proper (a self-extractor stub).
    prefix: u64,
    start: usize,
    size: usize,
    entries: usize,
}

impl<'a> ZipArchive<'a> {
    /// Parses the central directory of the archive in `bytes`. The archive may
    /// have a prefix (a self-extractor stub) and a comment.
    pub fn new(bytes: &'a [u8]) -> Result<Self> {
        let dir = locate_directory(bytes)?;
        let entries = read_directory(bytes, &dir)?;
        Ok(ZipArchive { bytes, entries })
    }

    /// How many entries the archive has.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether the archive has no entries.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// The entries, in central-directory order.
    pub fn entries(&self) -> impl Iterator<Item = &ZipEntry> {
        self.entries.iter()
    }

    /// The entry named exactly `name`. If several share the name, the last
    /// wins, as in the `zip` crate.
    pub fn by_name(&self, name: &str) -> Option<&ZipEntry> {
        self.entries.iter().rev().find(|e| e.name == name)
    }

    /// The entry whose name equals `wanted` ignoring ASCII case and any
    /// leading `/` on either (packages like 3MF are loose about both).
    pub fn by_name_ignore_case(&self, wanted: &str) -> Option<&ZipEntry> {
        let wanted = wanted.trim_start_matches('/');
        self.entries
            .iter()
            .find(|e| e.name.trim_start_matches('/').eq_ignore_ascii_case(wanted))
    }

    /// Decompresses `entry` (which must come from this archive) and verifies
    /// its CRC-32. An entry declaring more than `limit` uncompressed bytes is
    /// refused before any inflating; the data must inflate to exactly the
    /// declared size.
    pub fn read(&self, entry: &ZipEntry, limit: usize) -> Result<Vec<u8>> {
        let name = || entry.name.clone();
        if entry.is_encrypted() {
            return Err(ZipError::Encrypted { name: name() });
        }
        if entry.method != METHOD_STORED && entry.method != METHOD_DEFLATED {
            return Err(ZipError::UnsupportedMethod {
                name: name(),
                method: entry.method,
            });
        }
        let too_large = || ZipError::TooLarge {
            name: name(),
            size: entry.uncompressed_size,
            limit,
        };
        let size = usize::try_from(entry.uncompressed_size).map_err(|_| too_large())?;
        if size > limit {
            return Err(too_large());
        }
        let mismatch = || ZipError::SizeMismatch { name: name() };

        // The local header: its name length and method must agree with the
        // directory's, and the data must lie inside the archive.
        let local = usize::try_from(entry.local_header_offset)
            .map_err(|_| ZipError::Invalid("a local header offset is out of range"))?;
        let header = local
            .checked_add(LOCAL_LEN)
            .and_then(|end| self.bytes.get(local..end))
            .ok_or(ZipError::Invalid("a local header lies outside the archive"))?;
        if u32_at(header, 0) != Some(SIG_LOCAL) {
            return Err(ZipError::Invalid("a local header has the wrong signature"));
        }
        if u16_at(header, 8) != Some(entry.method) {
            return Err(ZipError::Invalid(
                "a local header's method differs from the directory's",
            ));
        }
        let local_name_len = u16_at(header, 26).unwrap_or(0);
        let local_extra_len = u16_at(header, 28).unwrap_or(0);
        if local_name_len != entry.name_len {
            return Err(ZipError::Invalid(
                "a local header's name length differs from the directory's",
            ));
        }
        let data_start =
            local + LOCAL_LEN + usize::from(local_name_len) + usize::from(local_extra_len);
        let compressed = usize::try_from(entry.compressed_size)
            .ok()
            .and_then(|n| data_start.checked_add(n))
            .and_then(|end| self.bytes.get(data_start..end))
            .ok_or(ZipError::Invalid(
                "an entry's data lies outside the archive",
            ))?;

        let out = if entry.method == METHOD_STORED {
            if compressed.len() != size {
                return Err(mismatch());
            }
            compressed.to_vec()
        } else {
            match inflate(compressed, size) {
                Ok(out) => out,
                Err(InflateError::OutputLimitExceeded { .. }) => return Err(mismatch()),
                Err(error) => {
                    return Err(ZipError::Inflate {
                        name: name(),
                        error,
                    });
                }
            }
        };
        if out.len() != size {
            return Err(mismatch());
        }
        let actual = crc32(&out);
        if actual != entry.crc32 {
            return Err(ZipError::CrcMismatch {
                name: name(),
                expected: entry.crc32,
                actual,
            });
        }
        Ok(out)
    }
}

/// Finds the end-of-central-directory record from the end, as `zip` does, and
/// returns the first candidate (nearest the end) that describes a directory
/// lying inside `bytes`.
fn locate_directory(bytes: &[u8]) -> Result<Directory> {
    if bytes.len() < EOCD_LEN {
        return Err(ZipError::NotAZip);
    }
    let last = bytes.len() - EOCD_LEN;
    let first = last.saturating_sub(MAX_COMMENT);
    let mut failure = None;
    for pos in (first..=last).rev() {
        if u32_at(bytes, pos) != Some(SIG_EOCD) {
            continue;
        }
        match directory_from_eocd(bytes, pos) {
            Ok(dir) => return Ok(dir),
            Err(e) => {
                failure.get_or_insert(e);
            }
        }
    }
    Err(failure.unwrap_or(ZipError::NotAZip))
}

fn directory_from_eocd(bytes: &[u8], pos: usize) -> Result<Directory> {
    let bad = ZipError::Invalid("a truncated end-of-central-directory record");
    let rd16 = |o: usize| u16_at(bytes, pos + o).ok_or_else(|| bad.clone());
    let disk = rd16(4)?;
    let dir_disk = rd16(6)?;
    let entries16 = rd16(10)?;
    let size32 = u32_at(bytes, pos + 12).ok_or_else(|| bad.clone())?;
    let offset32 = u32_at(bytes, pos + 16).ok_or_else(|| bad.clone())?;
    let comment_len = usize::from(rd16(20)?);
    if pos + EOCD_LEN + comment_len > bytes.len() {
        return Err(ZipError::Invalid("the archive comment runs past the end"));
    }
    let saturated = entries16 == u16::MAX || size32 == u32::MAX || offset32 == u32::MAX;

    // A ZIP64 locator right before the record means the real values are in the
    // ZIP64 record.
    if pos >= LOCATOR64_LEN && u32_at(bytes, pos - LOCATOR64_LEN) == Some(SIG_LOCATOR64) {
        match directory_from_zip64(bytes, pos - LOCATOR64_LEN) {
            Ok(dir) => return Ok(dir),
            Err(e) if saturated => return Err(e),
            Err(_) => {}
        }
    } else if saturated {
        return Err(ZipError::Invalid(
            "the record needs ZIP64 values but has no ZIP64 locator",
        ));
    }
    if (disk != 0 && disk != u16::MAX) || (dir_disk != 0 && dir_disk != u16::MAX) {
        return Err(ZipError::Invalid("multi-disk archives are not supported"));
    }
    let (size, offset) = (u64::from(size32), u64::from(offset32));
    // The directory sits right before this record; whatever lies before the
    // directory beyond its recorded offset is a prefix.
    let prefix = (pos as u64)
        .checked_sub(size)
        .and_then(|s| s.checked_sub(offset))
        .ok_or(ZipError::Invalid(
            "the central directory lies outside the archive",
        ))?;
    finish_directory(bytes, prefix, offset, size, u64::from(entries16))
}

fn directory_from_zip64(bytes: &[u8], locator: usize) -> Result<Directory> {
    let claimed =
        u64_at(bytes, locator + 8).ok_or(ZipError::Invalid("a truncated ZIP64 locator"))?;
    let disks = u32_at(bytes, locator + 16).unwrap_or(0);
    if disks > 1 {
        return Err(ZipError::Invalid("multi-disk archives are not supported"));
    }
    // The ZIP64 record normally ends where the locator starts; extensible data
    // may push it further back, so scan back a bounded distance for it.
    let mut found = None;
    if let Some(top) = locator.checked_sub(EOCD64_LEN) {
        let low = top.saturating_sub(MAX_COMMENT);
        for p in (low..=top).rev() {
            if u32_at(bytes, p) == Some(SIG_EOCD64) && (p as u64) >= claimed {
                found = Some(p);
                break;
            }
        }
    }
    let p = found.ok_or(ZipError::Invalid(
        "no ZIP64 end-of-central-directory record",
    ))?;
    let rd = |o: usize| u64_at(bytes, p + o).ok_or(ZipError::Invalid("a truncated ZIP64 record"));
    let disk = u32_at(bytes, p + 16).unwrap_or(1);
    let dir_disk = u32_at(bytes, p + 20).unwrap_or(1);
    if disk != 0 || dir_disk != 0 {
        return Err(ZipError::Invalid("multi-disk archives are not supported"));
    }
    let (entries, size, offset) = (rd(32)?, rd(40)?, rd(48)?);
    finish_directory(bytes, p as u64 - claimed, offset, size, entries)
}

fn finish_directory(
    bytes: &[u8],
    prefix: u64,
    offset: u64,
    size: u64,
    entries: u64,
) -> Result<Directory> {
    if entries > MAX_ENTRIES as u64 {
        return Err(ZipError::TooManyEntries(entries));
    }
    let outside = ZipError::Invalid("the central directory lies outside the archive");
    let start = prefix.checked_add(offset).ok_or_else(|| outside.clone())?;
    let end = start.checked_add(size).ok_or_else(|| outside.clone())?;
    if end > bytes.len() as u64 {
        return Err(outside);
    }
    // Every entry needs at least a fixed-size header.
    if entries > size / CENTRAL_LEN as u64 {
        return Err(ZipError::Invalid(
            "the central directory is too small for its entry count",
        ));
    }
    // `end <= bytes.len()`, so all three fit in usize.
    Ok(Directory {
        prefix,
        start: start as usize,
        size: size as usize,
        entries: entries as usize,
    })
}

/// The zip64 extended-information extra field's payload (header id 0x0001).
fn zip64_field(mut extra: &[u8]) -> Option<&[u8]> {
    while extra.len() >= 4 {
        let id = u16_at(extra, 0)?;
        let len = usize::from(u16_at(extra, 2)?);
        let body = extra.get(4..4 + len)?;
        if id == 1 {
            return Some(body);
        }
        extra = &extra[4 + len..];
    }
    None
}

fn read_directory(bytes: &[u8], dir: &Directory) -> Result<Vec<ZipEntry>> {
    let cd = &bytes[dir.start..dir.start + dir.size];
    let mut entries = Vec::with_capacity(dir.entries);
    let mut at = 0usize;
    let short = ZipError::Invalid("a truncated central directory entry");
    for _ in 0..dir.entries {
        let header = cd
            .get(at..)
            .filter(|h| h.len() >= CENTRAL_LEN)
            .ok_or_else(|| short.clone())?;
        if u32_at(header, 0) != Some(SIG_CENTRAL) {
            return Err(ZipError::Invalid(
                "a central directory entry has the wrong signature",
            ));
        }
        let field16 = |o: usize| u16_at(header, o).ok_or_else(|| short.clone());
        let field32 = |o: usize| u32_at(header, o).ok_or_else(|| short.clone());
        let flags = field16(8)?;
        let method = field16(10)?;
        let crc = field32(16)?;
        let mut compressed = u64::from(field32(20)?);
        let mut uncompressed = u64::from(field32(24)?);
        let name_len = field16(28)?;
        let n = usize::from(name_len);
        let e = usize::from(field16(30)?);
        let c = usize::from(field16(32)?);
        let mut offset = u64::from(field32(42)?);
        let total = CENTRAL_LEN + n + e + c;
        let whole = header.get(..total).ok_or_else(|| short.clone())?;
        let raw_name = &whole[CENTRAL_LEN..CENTRAL_LEN + n];
        let extra = &whole[CENTRAL_LEN + n..CENTRAL_LEN + n + e];

        // The zip64 extended-information field holds, in this order, each of
        // uncompressed size, compressed size and offset that the header
        // saturated.
        let want_uncompressed = uncompressed == u64::from(u32::MAX);
        let want_compressed = compressed == u64::from(u32::MAX);
        let want_offset = offset == u64::from(u32::MAX);
        if want_uncompressed || want_compressed || want_offset {
            let mut fields = zip64_field(extra)
                .ok_or(ZipError::Invalid(
                    "a saturated size or offset has no ZIP64 field",
                ))?
                .as_chunks::<8>()
                .0
                .iter()
                .map(|c| u64::from_le_bytes(*c));
            for (wanted, slot) in [
                (want_uncompressed, &mut uncompressed),
                (want_compressed, &mut compressed),
                (want_offset, &mut offset),
            ] {
                if wanted {
                    *slot = fields
                        .next()
                        .ok_or(ZipError::Invalid("the ZIP64 extra field is too short"))?;
                }
            }
        }

        let name = if flags & FLAG_UTF8 != 0 {
            String::from_utf8_lossy(raw_name).into_owned()
        } else {
            from_cp437(raw_name)
        };
        entries.push(ZipEntry {
            name,
            compressed_size: compressed,
            uncompressed_size: uncompressed,
            method,
            crc32: crc,
            flags,
            local_header_offset: offset
                .checked_add(dir.prefix)
                .ok_or(ZipError::Invalid("a local header offset is out of range"))?,
            name_len,
        });
        at += total;
    }
    Ok(entries)
}

/// IBM code page 437 to UTF-8 (`zip`'s `cp437.rs`).
fn from_cp437(raw: &[u8]) -> String {
    raw.iter()
        .map(|&b| {
            if b < 0x80 {
                char::from(b)
            } else {
                CP437_HIGH[usize::from(b - 0x80)]
            }
        })
        .collect()
}

/// The code page's characters for bytes 0x80 to 0xFF.
const CP437_HIGH: [char; 128] = [
    '\u{00c7}', '\u{00fc}', '\u{00e9}', '\u{00e2}', '\u{00e4}', '\u{00e0}', '\u{00e5}', '\u{00e7}',
    '\u{00ea}', '\u{00eb}', '\u{00e8}', '\u{00ef}', '\u{00ee}', '\u{00ec}', '\u{00c4}', '\u{00c5}',
    '\u{00c9}', '\u{00e6}', '\u{00c6}', '\u{00f4}', '\u{00f6}', '\u{00f2}', '\u{00fb}', '\u{00f9}',
    '\u{00ff}', '\u{00d6}', '\u{00dc}', '\u{00a2}', '\u{00a3}', '\u{00a5}', '\u{20a7}', '\u{0192}',
    '\u{00e1}', '\u{00ed}', '\u{00f3}', '\u{00fa}', '\u{00f1}', '\u{00d1}', '\u{00aa}', '\u{00ba}',
    '\u{00bf}', '\u{2310}', '\u{00ac}', '\u{00bd}', '\u{00bc}', '\u{00a1}', '\u{00ab}', '\u{00bb}',
    '\u{2591}', '\u{2592}', '\u{2593}', '\u{2502}', '\u{2524}', '\u{2561}', '\u{2562}', '\u{2556}',
    '\u{2555}', '\u{2563}', '\u{2551}', '\u{2557}', '\u{255d}', '\u{255c}', '\u{255b}', '\u{2510}',
    '\u{2514}', '\u{2534}', '\u{252c}', '\u{251c}', '\u{2500}', '\u{253c}', '\u{255e}', '\u{255f}',
    '\u{255a}', '\u{2554}', '\u{2569}', '\u{2566}', '\u{2560}', '\u{2550}', '\u{256c}', '\u{2567}',
    '\u{2568}', '\u{2564}', '\u{2565}', '\u{2559}', '\u{2558}', '\u{2552}', '\u{2553}', '\u{256b}',
    '\u{256a}', '\u{2518}', '\u{250c}', '\u{2588}', '\u{2584}', '\u{258c}', '\u{2590}', '\u{2580}',
    '\u{03b1}', '\u{00df}', '\u{0393}', '\u{03c0}', '\u{03a3}', '\u{03c3}', '\u{00b5}', '\u{03c4}',
    '\u{03a6}', '\u{0398}', '\u{03a9}', '\u{03b4}', '\u{221e}', '\u{03c6}', '\u{03b5}', '\u{2229}',
    '\u{2261}', '\u{00b1}', '\u{2265}', '\u{2264}', '\u{2320}', '\u{2321}', '\u{00f7}', '\u{2248}',
    '\u{00b0}', '\u{2219}', '\u{00b7}', '\u{221a}', '\u{207f}', '\u{00b2}', '\u{25a0}', '\u{00a0}',
];

/// DOS date for 1980-01-01 (year 0, month 1, day 1); the time is 00:00.
const DOS_DATE: u16 = (1 << 5) | 1;
const VERSION_DEFAULT: u16 = 20;
const VERSION_ZIP64: u16 = 45;
const FIELD_MAX: u64 = 0xFFFF_FFFF;

struct WrittenEntry {
    name: String,
    method: u16,
    flags: u16,
    crc: u32,
    compressed: u64,
    uncompressed: u64,
    offset: u64,
}

/// Builds a ZIP archive in memory. Entries are written as they are added;
/// [`ZipWriter::finish`] appends the central directory.
///
/// Output is deterministic: every entry carries the DOS timestamp
/// 1980-01-01 00:00. Sizes and offsets of 4 GiB or more, and more than 65,535
/// entries, are written with ZIP64 records.
pub struct ZipWriter {
    buf: Vec<u8>,
    entries: Vec<WrittenEntry>,
    names: HashSet<String>,
}

impl Default for ZipWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl ZipWriter {
    /// An archive with no entries.
    pub fn new() -> Self {
        ZipWriter {
            buf: Vec::new(),
            entries: Vec::new(),
            names: HashSet::new(),
        }
    }

    /// Adds an entry named `name` holding `data`, as [`METHOD_STORED`] or
    /// [`METHOD_DEFLATED`] (compressed at [`Level::DEFAULT`]). A name that is
    /// not ASCII sets the UTF-8 flag. A name already added, a name over 65,535
    /// bytes, and any other method are refused. A name ending in `/` is a
    /// directory; give it empty data.
    pub fn add(&mut self, name: &str, data: &[u8], method: u16) -> Result<()> {
        if method != METHOD_STORED && method != METHOD_DEFLATED {
            return Err(ZipError::UnsupportedMethod {
                name: name.to_owned(),
                method,
            });
        }
        if name.len() > usize::from(u16::MAX) {
            return Err(ZipError::Invalid(
                "an entry name is longer than 65,535 bytes",
            ));
        }
        if !self.names.insert(name.to_owned()) {
            return Err(ZipError::Invalid("duplicate entry name"));
        }
        let deflated;
        let body: &[u8] = if method == METHOD_DEFLATED {
            deflated = deflate(data, Level::DEFAULT);
            &deflated
        } else {
            data
        };
        let entry = WrittenEntry {
            name: name.to_owned(),
            method,
            flags: if name.is_ascii() { 0 } else { FLAG_UTF8 },
            crc: crc32(data),
            compressed: body.len() as u64,
            uncompressed: data.len() as u64,
            offset: self.buf.len() as u64,
        };

        // Both sizes go in the local header's ZIP64 field, or neither.
        let zip64 = entry.compressed >= FIELD_MAX || entry.uncompressed >= FIELD_MAX;
        let version = if zip64 {
            VERSION_ZIP64
        } else {
            VERSION_DEFAULT
        };
        let b = &mut self.buf;
        b.extend_from_slice(&SIG_LOCAL.to_le_bytes());
        b.extend_from_slice(&version.to_le_bytes());
        b.extend_from_slice(&entry.flags.to_le_bytes());
        b.extend_from_slice(&entry.method.to_le_bytes());
        b.extend_from_slice(&0u16.to_le_bytes()); // time
        b.extend_from_slice(&DOS_DATE.to_le_bytes());
        b.extend_from_slice(&entry.crc.to_le_bytes());
        if zip64 {
            b.extend_from_slice(&u32::MAX.to_le_bytes());
            b.extend_from_slice(&u32::MAX.to_le_bytes());
        } else {
            b.extend_from_slice(&(entry.compressed as u32).to_le_bytes());
            b.extend_from_slice(&(entry.uncompressed as u32).to_le_bytes());
        }
        b.extend_from_slice(&(name.len() as u16).to_le_bytes());
        b.extend_from_slice(&(if zip64 { 20u16 } else { 0 }).to_le_bytes());
        b.extend_from_slice(name.as_bytes());
        if zip64 {
            b.extend_from_slice(&1u16.to_le_bytes());
            b.extend_from_slice(&16u16.to_le_bytes());
            b.extend_from_slice(&entry.uncompressed.to_le_bytes());
            b.extend_from_slice(&entry.compressed.to_le_bytes());
        }
        b.extend_from_slice(body);
        self.entries.push(entry);
        Ok(())
    }

    /// The finished archive: the entries, the central directory and the
    /// end-of-central-directory record (with the ZIP64 record and locator when
    /// the count, size or offset need them).
    pub fn finish(mut self) -> Vec<u8> {
        let dir_offset = self.buf.len() as u64;
        let mut any_zip64 = false;
        for e in &self.entries {
            // Each field is saturated only if it needs to be, and the ZIP64
            // field then holds exactly those, in this order.
            let mut extra = Vec::new();
            let mut field = |v: u64| -> u32 {
                if v >= FIELD_MAX {
                    extra.extend_from_slice(&v.to_le_bytes());
                    u32::MAX
                } else {
                    v as u32
                }
            };
            let uncompressed = field(e.uncompressed);
            let compressed = field(e.compressed);
            let offset = field(e.offset);
            let zip64 = !extra.is_empty();
            any_zip64 |= zip64;
            let version = if zip64 {
                VERSION_ZIP64
            } else {
                VERSION_DEFAULT
            };
            let extra_len = if zip64 { 4 + extra.len() } else { 0 };

            let b = &mut self.buf;
            b.extend_from_slice(&SIG_CENTRAL.to_le_bytes());
            b.extend_from_slice(&version.to_le_bytes()); // made by
            b.extend_from_slice(&version.to_le_bytes()); // needed
            b.extend_from_slice(&e.flags.to_le_bytes());
            b.extend_from_slice(&e.method.to_le_bytes());
            b.extend_from_slice(&0u16.to_le_bytes());
            b.extend_from_slice(&DOS_DATE.to_le_bytes());
            b.extend_from_slice(&e.crc.to_le_bytes());
            b.extend_from_slice(&compressed.to_le_bytes());
            b.extend_from_slice(&uncompressed.to_le_bytes());
            b.extend_from_slice(&(e.name.len() as u16).to_le_bytes());
            b.extend_from_slice(&(extra_len as u16).to_le_bytes());
            b.extend_from_slice(&0u16.to_le_bytes()); // comment length
            b.extend_from_slice(&0u16.to_le_bytes()); // disk
            b.extend_from_slice(&0u16.to_le_bytes()); // internal attributes
            let external = if e.name.ends_with('/') { 0x10u32 } else { 0 };
            b.extend_from_slice(&external.to_le_bytes());
            b.extend_from_slice(&offset.to_le_bytes());
            b.extend_from_slice(e.name.as_bytes());
            if zip64 {
                b.extend_from_slice(&1u16.to_le_bytes());
                b.extend_from_slice(&(extra.len() as u16).to_le_bytes());
                b.extend_from_slice(&extra);
            }
        }
        let dir_size = self.buf.len() as u64 - dir_offset;
        let count = self.entries.len() as u64;
        let need64 = any_zip64
            || count >= u64::from(u16::MAX)
            || dir_size >= FIELD_MAX
            || dir_offset >= FIELD_MAX;

        let b = &mut self.buf;
        if need64 {
            let record_offset = b.len() as u64;
            b.extend_from_slice(&SIG_EOCD64.to_le_bytes());
            b.extend_from_slice(&((EOCD64_LEN - 12) as u64).to_le_bytes());
            b.extend_from_slice(&VERSION_ZIP64.to_le_bytes());
            b.extend_from_slice(&VERSION_ZIP64.to_le_bytes());
            b.extend_from_slice(&0u32.to_le_bytes()); // this disk
            b.extend_from_slice(&0u32.to_le_bytes()); // directory disk
            b.extend_from_slice(&count.to_le_bytes());
            b.extend_from_slice(&count.to_le_bytes());
            b.extend_from_slice(&dir_size.to_le_bytes());
            b.extend_from_slice(&dir_offset.to_le_bytes());
            b.extend_from_slice(&SIG_LOCATOR64.to_le_bytes());
            b.extend_from_slice(&0u32.to_le_bytes());
            b.extend_from_slice(&record_offset.to_le_bytes());
            b.extend_from_slice(&1u32.to_le_bytes()); // total disks
        }
        let sat16 = |v: u64| if need64 { u16::MAX } else { v as u16 };
        let sat32 = |v: u64| if need64 { u32::MAX } else { v as u32 };
        b.extend_from_slice(&SIG_EOCD.to_le_bytes());
        b.extend_from_slice(&0u16.to_le_bytes());
        b.extend_from_slice(&0u16.to_le_bytes());
        b.extend_from_slice(&sat16(count).to_le_bytes());
        b.extend_from_slice(&sat16(count).to_le_bytes());
        b.extend_from_slice(&sat32(dir_size).to_le_bytes());
        b.extend_from_slice(&sat32(dir_offset).to_le_bytes());
        b.extend_from_slice(&0u16.to_le_bytes());
        self.buf
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Built with Python's zipfile (and, for ZIP64, a hand-written writer that
    // saturates every size and offset); each constant is a complete archive.
    // The deflated body is the fox sentence repeated six times.
    const BODY: &[u8] = b"the quick brown fox jumps over the lazy dog. \
        the quick brown fox jumps over the lazy dog. \
        the quick brown fox jumps over the lazy dog. \
        the quick brown fox jumps over the lazy dog. \
        the quick brown fox jumps over the lazy dog. \
        the quick brown fox jumps over the lazy dog. ";

    const BIG: usize = 1 << 20;

    const BASIC: &[u8] = &[
        0x50, 0x4b, 0x03, 0x04, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x21, 0x50, 0x40,
        0xa6, 0x2d, 0x01, 0x0b, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00,
        0x61, 0x2e, 0x74, 0x78, 0x74, 0x68, 0x65, 0x6c, 0x6c, 0x6f, 0x20, 0x68, 0x65, 0x6c, 0x6c,
        0x6f, 0x50, 0x4b, 0x03, 0x04, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x21, 0x50,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00,
        0x00, 0x64, 0x69, 0x72, 0x2f, 0x50, 0x4b, 0x03, 0x04, 0x14, 0x00, 0x00, 0x00, 0x08, 0x00,
        0x00, 0x00, 0x21, 0x50, 0x66, 0x17, 0x0c, 0xcf, 0x31, 0x00, 0x00, 0x00, 0x0e, 0x01, 0x00,
        0x00, 0x09, 0x00, 0x00, 0x00, 0x64, 0x69, 0x72, 0x2f, 0x62, 0x2e, 0x74, 0x78, 0x74, 0x2b,
        0xc9, 0x48, 0x55, 0x28, 0x2c, 0xcd, 0x4c, 0xce, 0x56, 0x48, 0x2a, 0xca, 0x2f, 0xcf, 0x53,
        0x48, 0xcb, 0xaf, 0x50, 0xc8, 0x2a, 0xcd, 0x2d, 0x28, 0x56, 0xc8, 0x2f, 0x4b, 0x2d, 0x52,
        0x28, 0x01, 0x4a, 0xe7, 0x24, 0x56, 0x55, 0x2a, 0xa4, 0xe4, 0xa7, 0xeb, 0x81, 0x79, 0xc3,
        0x5a, 0x31, 0x00, 0x50, 0x4b, 0x01, 0x02, 0x14, 0x00, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x21, 0x50, 0x40, 0xa6, 0x2d, 0x01, 0x0b, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00,
        0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa4, 0x01,
        0x00, 0x00, 0x00, 0x00, 0x61, 0x2e, 0x74, 0x78, 0x74, 0x50, 0x4b, 0x01, 0x02, 0x14, 0x00,
        0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x21, 0x50, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0xa4, 0x01, 0x2e, 0x00, 0x00, 0x00, 0x64, 0x69, 0x72, 0x2f, 0x50,
        0x4b, 0x01, 0x02, 0x14, 0x00, 0x14, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x21, 0x50,
        0x66, 0x17, 0x0c, 0xcf, 0x31, 0x00, 0x00, 0x00, 0x0e, 0x01, 0x00, 0x00, 0x09, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa4, 0x01, 0x50, 0x00, 0x00, 0x00,
        0x64, 0x69, 0x72, 0x2f, 0x62, 0x2e, 0x74, 0x78, 0x74, 0x50, 0x4b, 0x05, 0x06, 0x00, 0x00,
        0x00, 0x00, 0x03, 0x00, 0x03, 0x00, 0x9c, 0x00, 0x00, 0x00, 0xa8, 0x00, 0x00, 0x00, 0x00,
        0x00,
    ];
    const UTF8: &[u8] = &[
        0x50, 0x4b, 0x03, 0x04, 0x14, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x21, 0x50, 0x5f,
        0x7f, 0xce, 0xca, 0x09, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00,
        0x68, 0xc3, 0xa9, 0x6c, 0x6c, 0x6f, 0x2d, 0xc3, 0xbc, 0x2e, 0x74, 0x78, 0x74, 0x75, 0x74,
        0x66, 0x38, 0x20, 0x6e, 0x61, 0x6d, 0x65, 0x50, 0x4b, 0x01, 0x02, 0x14, 0x00, 0x14, 0x00,
        0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x21, 0x50, 0x5f, 0x7f, 0xce, 0xca, 0x09, 0x00, 0x00,
        0x00, 0x09, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xa4, 0x01, 0x00, 0x00, 0x00, 0x00, 0x68, 0xc3, 0xa9, 0x6c, 0x6c, 0x6f, 0x2d,
        0xc3, 0xbc, 0x2e, 0x74, 0x78, 0x74, 0x50, 0x4b, 0x05, 0x06, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x01, 0x00, 0x3b, 0x00, 0x00, 0x00, 0x34, 0x00, 0x00, 0x00, 0x00, 0x00,
    ];
    const CP437: &[u8] = &[
        0x50, 0x4b, 0x03, 0x04, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x21, 0x50, 0x93,
        0x4f, 0x2c, 0x16, 0x0a, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00,
        0x63, 0x61, 0x66, 0x82, 0x2e, 0x74, 0x78, 0x74, 0x63, 0x70, 0x34, 0x33, 0x37, 0x20, 0x6e,
        0x61, 0x6d, 0x65, 0x50, 0x4b, 0x01, 0x02, 0x14, 0x00, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x21, 0x50, 0x93, 0x4f, 0x2c, 0x16, 0x0a, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00,
        0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa4, 0x01,
        0x00, 0x00, 0x00, 0x00, 0x63, 0x61, 0x66, 0x82, 0x2e, 0x74, 0x78, 0x74, 0x50, 0x4b, 0x05,
        0x06, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x36, 0x00, 0x00, 0x00, 0x30, 0x00,
        0x00, 0x00, 0x00, 0x00,
    ];
    const COMMENT: &[u8] = &[
        0x50, 0x4b, 0x03, 0x04, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x21, 0x50, 0x40,
        0xa6, 0x2d, 0x01, 0x0b, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00,
        0x61, 0x2e, 0x74, 0x78, 0x74, 0x68, 0x65, 0x6c, 0x6c, 0x6f, 0x20, 0x68, 0x65, 0x6c, 0x6c,
        0x6f, 0x50, 0x4b, 0x01, 0x02, 0x14, 0x00, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x21, 0x50, 0x40, 0xa6, 0x2d, 0x01, 0x0b, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x05,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa4, 0x01, 0x00, 0x00,
        0x00, 0x00, 0x61, 0x2e, 0x74, 0x78, 0x74, 0x50, 0x4b, 0x05, 0x06, 0x00, 0x00, 0x00, 0x00,
        0x01, 0x00, 0x01, 0x00, 0x33, 0x00, 0x00, 0x00, 0x2e, 0x00, 0x00, 0x00, 0x1a, 0x00, 0x61,
        0x20, 0x74, 0x72, 0x61, 0x69, 0x6c, 0x69, 0x6e, 0x67, 0x20, 0x61, 0x72, 0x63, 0x68, 0x69,
        0x76, 0x65, 0x20, 0x63, 0x6f, 0x6d, 0x6d, 0x65, 0x6e, 0x74,
    ];
    const ZIP64: &[u8] = &[
        0x50, 0x4b, 0x03, 0x04, 0x2d, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x21, 0x00, 0x66,
        0x17, 0x0c, 0xcf, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x07, 0x00, 0x14, 0x00,
        0x62, 0x69, 0x67, 0x2e, 0x62, 0x69, 0x6e, 0x01, 0x00, 0x10, 0x00, 0x0e, 0x01, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2b, 0xc9, 0x48,
        0x55, 0x28, 0x2c, 0xcd, 0x4c, 0xce, 0x56, 0x48, 0x2a, 0xca, 0x2f, 0xcf, 0x53, 0x48, 0xcb,
        0xaf, 0x50, 0xc8, 0x2a, 0xcd, 0x2d, 0x28, 0x56, 0xc8, 0x2f, 0x4b, 0x2d, 0x52, 0x28, 0x01,
        0x4a, 0xe7, 0x24, 0x56, 0x55, 0x2a, 0xa4, 0xe4, 0xa7, 0xeb, 0x81, 0x79, 0xc3, 0x5a, 0x31,
        0x00, 0x50, 0x4b, 0x03, 0x04, 0x2d, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x21, 0x00,
        0x77, 0x94, 0x1e, 0x01, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x09, 0x00, 0x14,
        0x00, 0x73, 0x6d, 0x61, 0x6c, 0x6c, 0x2e, 0x74, 0x78, 0x74, 0x01, 0x00, 0x10, 0x00, 0x0b,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xab, 0xca, 0x2c, 0x30, 0x33, 0x51, 0x28, 0xce, 0x4d, 0xcc, 0xc9, 0x01, 0x00, 0x50, 0x4b,
        0x01, 0x02, 0x2d, 0x00, 0x2d, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x21, 0x00, 0x66,
        0x17, 0x0c, 0xcf, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x07, 0x00, 0x1c, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0x62,
        0x69, 0x67, 0x2e, 0x62, 0x69, 0x6e, 0x01, 0x00, 0x18, 0x00, 0x0e, 0x01, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x50, 0x4b, 0x01, 0x02, 0x2d, 0x00, 0x2d, 0x00, 0x00, 0x00, 0x08,
        0x00, 0x00, 0x00, 0x21, 0x00, 0x77, 0x94, 0x1e, 0x01, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0x09, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0xff, 0xff, 0xff, 0xff, 0x73, 0x6d, 0x61, 0x6c, 0x6c, 0x2e, 0x74, 0x78, 0x74, 0x01,
        0x00, 0x18, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x6a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x50, 0x4b, 0x06,
        0x06, 0x2c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2d, 0x00, 0x2d, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa4, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xb2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x50, 0x4b, 0x06, 0x07, 0x00, 0x00, 0x00,
        0x00, 0x56, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x50, 0x4b,
        0x05, 0x06, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0xff, 0x00, 0x00,
    ];
    const ZIP64_PREFIXED: &[u8] = &[
        0x4d, 0x5a, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c,
        0x0d, 0x0e, 0x0f, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b,
        0x1c, 0x1d, 0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a,
        0x2b, 0x2c, 0x2d, 0x2e, 0x2f, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39,
        0x3a, 0x3b, 0x3c, 0x3d, 0x3e, 0x3f, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
        0x49, 0x4a, 0x4b, 0x4c, 0x4d, 0x4e, 0x4f, 0x50, 0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57,
        0x58, 0x59, 0x5a, 0x5b, 0x5c, 0x5d, 0x5e, 0x5f, 0x60, 0x61, 0x50, 0x4b, 0x03, 0x04, 0x2d,
        0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x21, 0x00, 0x66, 0x17, 0x0c, 0xcf, 0xff, 0xff,
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x07, 0x00, 0x14, 0x00, 0x62, 0x69, 0x67, 0x2e, 0x62,
        0x69, 0x6e, 0x01, 0x00, 0x10, 0x00, 0x0e, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x31,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2b, 0xc9, 0x48, 0x55, 0x28, 0x2c, 0xcd, 0x4c,
        0xce, 0x56, 0x48, 0x2a, 0xca, 0x2f, 0xcf, 0x53, 0x48, 0xcb, 0xaf, 0x50, 0xc8, 0x2a, 0xcd,
        0x2d, 0x28, 0x56, 0xc8, 0x2f, 0x4b, 0x2d, 0x52, 0x28, 0x01, 0x4a, 0xe7, 0x24, 0x56, 0x55,
        0x2a, 0xa4, 0xe4, 0xa7, 0xeb, 0x81, 0x79, 0xc3, 0x5a, 0x31, 0x00, 0x50, 0x4b, 0x01, 0x02,
        0x2d, 0x00, 0x2d, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x21, 0x00, 0x66, 0x17, 0x0c,
        0xcf, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x07, 0x00, 0x1c, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0x62, 0x69, 0x67,
        0x2e, 0x62, 0x69, 0x6e, 0x01, 0x00, 0x18, 0x00, 0x0e, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x31, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x50, 0x4b, 0x06, 0x06, 0x2c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2d,
        0x00, 0x2d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x51, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x6a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x50, 0x4b,
        0x06, 0x07, 0x00, 0x00, 0x00, 0x00, 0xbb, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x00, 0x00, 0x50, 0x4b, 0x05, 0x06, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x00,
    ];

    fn open(bytes: &[u8]) -> ZipArchive<'_> {
        ZipArchive::new(bytes).expect("archive parses")
    }

    fn read(a: &ZipArchive, name: &str) -> Result<Vec<u8>> {
        a.read(a.by_name(name).expect("entry exists"), BIG)
    }

    #[test]
    fn stored_and_deflated_entries() {
        let a = open(BASIC);
        assert_eq!(a.len(), 3);
        assert!(!a.is_empty());
        let names: Vec<_> = a.entries().map(|e| e.name.as_str()).collect();
        assert_eq!(names, ["a.txt", "dir/", "dir/b.txt"]);
        assert_eq!(a.by_name("a.txt").unwrap().method, METHOD_STORED);
        assert_eq!(a.by_name("dir/b.txt").unwrap().method, METHOD_DEFLATED);
        assert!(a.by_name("dir/").unwrap().is_dir());
        assert_eq!(read(&a, "a.txt").unwrap(), b"hello hello");
        assert_eq!(read(&a, "dir/b.txt").unwrap(), BODY);
        assert_eq!(read(&a, "dir/").unwrap(), b"");
        assert!(a.by_name("A.TXT").is_none());
        assert_eq!(
            a.by_name_ignore_case("/DIR/B.TXT").map(|e| e.name.as_str()),
            Some("dir/b.txt")
        );
    }

    #[test]
    fn utf8_and_cp437_names() {
        let a = open(UTF8);
        let e = a.entries().next().unwrap();
        assert_eq!(e.name, "h\u{e9}llo-\u{fc}.txt");
        assert_ne!(e.flags & FLAG_UTF8, 0);
        assert_eq!(a.read(e, BIG).unwrap(), b"utf8 name");

        let a = open(CP437);
        let e = a.entries().next().unwrap();
        assert_eq!(e.flags & FLAG_UTF8, 0);
        assert_eq!(e.name, "caf\u{e9}.txt");
        assert_eq!(a.read(e, BIG).unwrap(), b"cp437 name");
        assert_eq!(from_cp437(&[0xe1, 0xb0, 0xff]), "\u{df}\u{2591}\u{a0}");
    }

    #[test]
    fn comment_and_prefix() {
        let a = open(COMMENT);
        assert_eq!(read(&a, "a.txt").unwrap(), b"hello hello");

        let mut prefixed = vec![0xAAu8; 100];
        prefixed.extend_from_slice(COMMENT);
        let a = open(&prefixed);
        assert_eq!(a.by_name("a.txt").unwrap().local_header_offset(), 100);
        assert_eq!(read(&a, "a.txt").unwrap(), b"hello hello");

        let mut prefixed = b"PK\x05\x06 not a record".to_vec();
        prefixed.extend_from_slice(BASIC);
        let a = open(&prefixed);
        assert_eq!(read(&a, "dir/b.txt").unwrap(), BODY);
    }

    #[test]
    fn zip64() {
        let a = open(ZIP64);
        assert_eq!(a.len(), 2);
        let big = a.by_name("big.bin").unwrap();
        assert_eq!(big.uncompressed_size, BODY.len() as u64);
        assert_eq!(a.read(big, BIG).unwrap(), BODY);
        assert_eq!(read(&a, "small.txt").unwrap(), b"zip64 small");

        // The same, behind a 100-byte prefix.
        let a = open(ZIP64_PREFIXED);
        assert_eq!(a.by_name("big.bin").unwrap().local_header_offset(), 100);
        assert_eq!(read(&a, "big.bin").unwrap(), BODY);
    }

    #[test]
    fn corrupt_crc_is_detected() {
        let mut bytes = BASIC.to_vec();
        let at = bytes.windows(11).position(|w| w == b"hello hello").unwrap();
        bytes[at] = b'j';
        let a = open(&bytes);
        assert!(matches!(
            read(&a, "a.txt"),
            Err(ZipError::CrcMismatch { .. })
        ));
        // The other entries are unaffected.
        assert_eq!(read(&a, "dir/b.txt").unwrap(), BODY);
    }

    #[test]
    fn limit_is_enforced() {
        let a = open(BASIC);
        let e = a.by_name("dir/b.txt").unwrap();
        assert_eq!(a.read(e, BODY.len()).unwrap(), BODY);
        match a.read(e, BODY.len() - 1) {
            Err(ZipError::TooLarge { size, limit, .. }) => {
                assert_eq!((size, limit), (BODY.len() as u64, BODY.len() - 1));
            }
            other => panic!("{other:?}"),
        }
        assert!(matches!(
            a.read(a.by_name("a.txt").unwrap(), 5),
            Err(ZipError::TooLarge { .. })
        ));
    }

    #[test]
    fn declared_size_smaller_than_the_data_is_an_error() {
        // Shrink the deflated entry's declared uncompressed size in both headers.
        let mut bytes = BASIC.to_vec();
        let declared = (BODY.len() as u32).to_le_bytes();
        let mut patched = 0;
        for at in 0..bytes.len() - 4 {
            if bytes[at..at + 4] == declared {
                bytes[at] -= 1;
                patched += 1;
            }
        }
        assert!(patched >= 2);
        let a = open(&bytes);
        assert!(matches!(
            read(&a, "dir/b.txt"),
            Err(ZipError::SizeMismatch { .. })
        ));
    }

    #[test]
    fn unsupported_method_errors_for_that_entry_only() {
        let mut bytes = BASIC.to_vec();
        for at in 0..bytes.len() - 12 {
            let sig = u32_at(&bytes, at);
            let method_at = match sig {
                Some(SIG_LOCAL) => at + 8,
                Some(SIG_CENTRAL) => at + 10,
                _ => continue,
            };
            if bytes[method_at] == 8 {
                bytes[method_at] = 12;
            }
        }
        let a = open(&bytes);
        assert_eq!(read(&a, "a.txt").unwrap(), b"hello hello");
        let err = read(&a, "dir/b.txt").unwrap_err();
        assert_eq!(
            err,
            ZipError::UnsupportedMethod {
                name: "dir/b.txt".into(),
                method: 12
            }
        );
        assert_eq!(
            err.to_string(),
            "unsupported compression method 12 for `dir/b.txt`"
        );
    }

    #[test]
    fn encrypted_entry_is_refused() {
        let mut bytes = BASIC.to_vec();
        for at in 0..bytes.len() - 10 {
            if u32_at(&bytes, at) == Some(SIG_CENTRAL) {
                bytes[at + 8] |= 1;
            }
        }
        let a = open(&bytes);
        assert!(matches!(read(&a, "a.txt"), Err(ZipError::Encrypted { .. })));
    }

    #[test]
    fn local_header_must_agree_with_the_directory() {
        let mut bytes = BASIC.to_vec();
        let at = bytes
            .windows(4)
            .position(|w| w == SIG_LOCAL.to_le_bytes())
            .unwrap();
        bytes[at + 26] += 1; // name length
        let a = open(&bytes);
        assert!(matches!(read(&a, "a.txt"), Err(ZipError::Invalid(_))));
        assert_eq!(read(&a, "dir/b.txt").unwrap(), BODY);
    }

    #[test]
    fn not_a_zip() {
        assert_eq!(ZipArchive::new(b"").unwrap_err(), ZipError::NotAZip);
        assert_eq!(ZipArchive::new(&[0u8; 100]).unwrap_err(), ZipError::NotAZip);
        // An empty archive is just the 22-byte record.
        let mut empty = vec![0u8; 22];
        empty[..4].copy_from_slice(&SIG_EOCD.to_le_bytes());
        assert!(open(&empty).is_empty());
    }

    #[test]
    fn absurd_entry_counts_are_refused() {
        // An empty-directory record claiming 60,000 entries.
        let mut bytes = vec![0u8; 22];
        bytes[..4].copy_from_slice(&SIG_EOCD.to_le_bytes());
        bytes[10] = 0x60;
        bytes[11] = 0xea;
        assert!(matches!(ZipArchive::new(&bytes), Err(ZipError::Invalid(_))));
        // A ZIP64 record claiming more entries than the cap.
        let mut z = ZIP64.to_vec();
        let at = z
            .windows(4)
            .position(|w| w == SIG_EOCD64.to_le_bytes())
            .unwrap();
        z[at + 32..at + 40].copy_from_slice(&(MAX_ENTRIES as u64 + 1).to_le_bytes());
        assert!(matches!(
            ZipArchive::new(&z),
            Err(ZipError::TooManyEntries(_))
        ));
        z[at + 32..at + 40].copy_from_slice(&u64::MAX.to_le_bytes());
        assert!(ZipArchive::new(&z).is_err());
    }

    #[test]
    fn every_truncation_errors() {
        for archive in [BASIC, UTF8, CP437, COMMENT, ZIP64, ZIP64_PREFIXED] {
            for len in 0..archive.len() {
                assert!(
                    ZipArchive::new(&archive[..len]).is_err(),
                    "a {len}-byte truncation of a {}-byte archive parsed",
                    archive.len()
                );
            }
        }
    }

    fn written(entries: &[(&str, &[u8], u16)]) -> Vec<u8> {
        let mut w = ZipWriter::new();
        for &(n, d, m) in entries {
            w.add(n, d, m).unwrap();
        }
        w.finish()
    }

    #[test]
    fn writer_round_trips() {
        let big = BODY.repeat(50);
        let bytes = written(&[
            ("a.txt", b"hello hello", METHOD_STORED),
            ("dir/", b"", METHOD_STORED),
            ("dir/b.txt", &big, METHOD_DEFLATED),
            ("h\u{e9}llo-\u{fc}.txt", b"utf8 name", METHOD_DEFLATED),
            ("empty", b"", METHOD_DEFLATED),
            ("empty-stored", b"", METHOD_STORED),
        ]);
        let a = open(&bytes);
        assert_eq!(a.len(), 6);
        assert_eq!(read(&a, "a.txt").unwrap(), b"hello hello");
        assert_eq!(a.by_name("a.txt").unwrap().method, METHOD_STORED);
        assert!(a.by_name("dir/").unwrap().is_dir());
        assert_eq!(read(&a, "dir/").unwrap(), b"");
        let e = a.by_name("dir/b.txt").unwrap();
        assert_eq!(e.method, METHOD_DEFLATED);
        assert!(e.compressed_size < e.uncompressed_size / 4);
        assert_eq!(a.read(e, BIG).unwrap(), big);
        let e = a.by_name("h\u{e9}llo-\u{fc}.txt").unwrap();
        assert_ne!(e.flags & FLAG_UTF8, 0);
        assert_eq!(a.read(e, BIG).unwrap(), b"utf8 name");
        assert_eq!(a.by_name("a.txt").unwrap().flags & FLAG_UTF8, 0);
        assert_eq!(read(&a, "empty").unwrap(), b"");
        assert_eq!(read(&a, "empty-stored").unwrap(), b"");
        // Deterministic.
        let one = [("a.txt", &b"hello hello"[..], METHOD_STORED)];
        assert_eq!(written(&one), written(&one));
    }

    #[test]
    fn writer_refuses_bad_adds() {
        let mut w = ZipWriter::default();
        w.add("x", b"1", METHOD_STORED).unwrap();
        assert!(matches!(
            w.add("x", b"2", METHOD_DEFLATED),
            Err(ZipError::Invalid(_))
        ));
        assert!(matches!(
            w.add("y", b"2", 12),
            Err(ZipError::UnsupportedMethod { method: 12, .. })
        ));
        assert!(matches!(
            w.add(&"n".repeat(70_000), b"", METHOD_STORED),
            Err(ZipError::Invalid(_))
        ));
        // The refused adds left no trace.
        let bytes = w.finish();
        assert_eq!(open(&bytes).len(), 1);
        assert_eq!(open(&ZipWriter::new().finish()).len(), 0);
    }

    #[test]
    fn writer_zip64_entry_count() {
        let mut w = ZipWriter::new();
        for i in 0..70_000u32 {
            w.add(&format!("e/{i}"), &i.to_le_bytes(), METHOD_STORED)
                .unwrap();
        }
        let bytes = w.finish();
        assert!(
            bytes
                .windows(4)
                .rposition(|w| w == SIG_EOCD64.to_le_bytes())
                .is_some()
        );
        let a = open(&bytes);
        assert_eq!(a.len(), 70_000);
        for i in [0u32, 1, 65_534, 65_535, 65_536, 69_999] {
            assert_eq!(read(&a, &format!("e/{i}")).unwrap(), i.to_le_bytes());
        }
        // A small archive has no ZIP64 record.
        let small = written(&[("a", b"x", METHOD_STORED)]);
        assert!(!small.windows(4).any(|w| w == SIG_EOCD64.to_le_bytes()));
    }

    fn read_everything(bytes: &[u8]) {
        if let Ok(a) = ZipArchive::new(bytes) {
            for e in a.entries() {
                let _ = a.read(e, 4096);
                let _ = a.by_name(&e.name);
            }
        }
    }

    #[test]
    fn byte_flips_never_panic() {
        let mut state = 0x9e37_79b9u32;
        for archive in [BASIC, UTF8, CP437, COMMENT, ZIP64, ZIP64_PREFIXED] {
            for at in 0..archive.len() {
                for mask in [0x01u8, 0x80, 0xff] {
                    let mut bytes = archive.to_vec();
                    bytes[at] ^= mask;
                    read_everything(&bytes);
                }
                // A pseudo-random byte and a random double flip.
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let mut bytes = archive.to_vec();
                bytes[at] = (state >> 24) as u8;
                let other = (state as usize >> 3) % archive.len();
                bytes[other] ^= (state >> 16) as u8;
                read_everything(&bytes);
            }
        }
    }
}
