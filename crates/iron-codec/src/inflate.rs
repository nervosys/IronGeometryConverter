//! DEFLATE decoding, with the zlib and gzip wrappers. Decode-only.
//!
//! Ported from miniz_oxide 0.9.1 (MIT), `src/inflate/core.rs` (the block
//! structure, the length and distance base/extra tables, the code-length
//! alphabet order and the Huffman validity rules) and `src/inflate/mod.rs`, and
//! from flate2 1.1.11 (MIT), `src/zlib` and `src/gz` (the zlib header checks,
//! the gzip header layout with FEXTRA/FNAME/FCOMMENT/FHCRC, multi-member
//! handling and the trailer checks). CRC-32 and Adler-32 follow the
//! definitions in RFC 1952 and RFC 1950, as miniz_oxide's helpers do.
//!
//! Unlike miniz_oxide's resumable state machine, this is a single-shot decoder
//! over a complete input slice. Huffman codes decode through a single-level
//! lookup table sized to the longest code in use. Every output is bounded by a
//! caller-given limit, and malformed or truncated input is an
//! [`InflateError`], never a panic. The licence notice is in
//! `THIRD-PARTY-NOTICES.md`.

use std::fmt;

/// Why a stream could not be decoded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum InflateError {
    /// The input ended before the stream did.
    UnexpectedEof,
    /// The output would exceed the caller's limit.
    OutputLimitExceeded {
        /// The limit that was given.
        limit: usize,
    },
    /// A block header used the reserved block type 3.
    InvalidBlockType,
    /// A stored block's LEN is not the complement of its NLEN.
    StoredLengthMismatch,
    /// A Huffman code is over-subscribed, incomplete or otherwise invalid.
    InvalidHuffmanCode,
    /// A code-length repeat had nothing to repeat, or ran past the table.
    InvalidCodeLengths,
    /// A dynamic block has no end-of-block code.
    MissingEndOfBlock,
    /// A bit pattern matched no code, or a reserved symbol was used.
    InvalidSymbol,
    /// A match reached back before the start of the output.
    InvalidDistance,
    /// The zlib header is malformed.
    InvalidZlibHeader,
    /// The zlib stream wants a preset dictionary, which is not supported.
    ZlibDictionaryUnsupported,
    /// The gzip header is malformed or uses an unknown method or flag.
    InvalidGzipHeader,
    /// Bytes after the last gzip member are not a member.
    TrailingData,
    /// A stored checksum (Adler-32, CRC-32 or header CRC) disagrees.
    ChecksumMismatch,
    /// The gzip ISIZE field disagrees with the output length.
    SizeMismatch,
}

impl fmt::Display for InflateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnexpectedEof => f.write_str("compressed data ends unexpectedly"),
            Self::OutputLimitExceeded { limit } => {
                write!(f, "decompressed data exceeds the limit of {limit} bytes")
            }
            Self::InvalidBlockType => f.write_str("reserved DEFLATE block type"),
            Self::StoredLengthMismatch => f.write_str("stored block length check failed"),
            Self::InvalidHuffmanCode => f.write_str("invalid Huffman code lengths"),
            Self::InvalidCodeLengths => f.write_str("invalid code-length repeat"),
            Self::MissingEndOfBlock => f.write_str("dynamic block has no end-of-block code"),
            Self::InvalidSymbol => f.write_str("invalid Huffman symbol in data"),
            Self::InvalidDistance => f.write_str("match distance reaches before the output"),
            Self::InvalidZlibHeader => f.write_str("invalid zlib header"),
            Self::ZlibDictionaryUnsupported => {
                f.write_str("zlib preset dictionaries are not supported")
            }
            Self::InvalidGzipHeader => f.write_str("invalid gzip header"),
            Self::TrailingData => f.write_str("unexpected data after the last gzip member"),
            Self::ChecksumMismatch => f.write_str("checksum mismatch"),
            Self::SizeMismatch => f.write_str("gzip size field mismatch"),
        }
    }
}

impl std::error::Error for InflateError {}

type Result<T> = std::result::Result<T, InflateError>;

/// Raw DEFLATE (RFC 1951). Output larger than `limit` bytes is an error.
pub fn inflate(data: &[u8], limit: usize) -> Result<Vec<u8>> {
    inflate_prefix(data, limit).map(|(out, _)| out)
}

/// Like [`inflate`], but also returns how many input bytes the stream used.
pub fn inflate_prefix(data: &[u8], limit: usize) -> Result<(Vec<u8>, usize)> {
    let mut out = Vec::with_capacity(initial_capacity(data.len(), limit));
    let used = inflate_member(data, &mut out, 0, limit)?;
    Ok((out, used))
}

/// zlib (RFC 1950): header check, DEFLATE, Adler-32 verification.
pub fn zlib_decompress(data: &[u8], limit: usize) -> Result<Vec<u8>> {
    let (cmf, flg) = match data {
        [a, b, ..] => (*a, *b),
        _ => return Err(InflateError::UnexpectedEof),
    };
    if cmf & 0x0f != 8 || cmf >> 4 > 7 || ((u32::from(cmf) << 8) | u32::from(flg)) % 31 != 0 {
        return Err(InflateError::InvalidZlibHeader);
    }
    if flg & 0x20 != 0 {
        return Err(InflateError::ZlibDictionaryUnsupported);
    }
    let body = &data[2..];
    let (out, used) = inflate_prefix(body, limit)?;
    let trailer = body
        .get(used..used + 4)
        .ok_or(InflateError::UnexpectedEof)?;
    let want = u32::from_be_bytes([trailer[0], trailer[1], trailer[2], trailer[3]]);
    if want != adler32(&out) {
        return Err(InflateError::ChecksumMismatch);
    }
    Ok(out)
}

const FHCRC: u8 = 2;
const FEXTRA: u8 = 4;
const FNAME: u8 = 8;
const FCOMMENT: u8 = 16;

/// gzip (RFC 1952): header, DEFLATE, CRC-32 and ISIZE verification. All
/// concatenated members are decoded and joined; `limit` bounds the total.
pub fn gzip_decompress(data: &[u8], limit: usize) -> Result<Vec<u8>> {
    let mut out = Vec::with_capacity(initial_capacity(data.len(), limit));
    let mut rest = data;
    loop {
        let header_len = gzip_header_len(rest)?;
        let body = &rest[header_len..];
        let start = out.len();
        let used = inflate_member(body, &mut out, start, limit)?;
        let trailer = body
            .get(used..used + 8)
            .ok_or(InflateError::UnexpectedEof)?;
        let want_crc = u32::from_le_bytes([trailer[0], trailer[1], trailer[2], trailer[3]]);
        let want_len = u32::from_le_bytes([trailer[4], trailer[5], trailer[6], trailer[7]]);
        let member = &out[start..];
        if crc32(member) != want_crc {
            return Err(InflateError::ChecksumMismatch);
        }
        // ISIZE is the length modulo 2^32.
        if member.len() as u64 & 0xffff_ffff != u64::from(want_len) {
            return Err(InflateError::SizeMismatch);
        }
        rest = &body[used + 8..];
        // gzip tools accept zero padding after the last member.
        if rest.iter().all(|&b| b == 0) {
            return Ok(out);
        }
        if rest.len() < 2 || rest[..2] != [0x1f, 0x8b] {
            return Err(InflateError::TrailingData);
        }
    }
}

/// The first `count` bytes a gzip stream decompresses to, or all of them if
/// it holds fewer.
///
/// Decoding stops once `count` bytes are out, so a reader can inspect a
/// header and bound the rest before inflating it. A member decoded in full
/// has its CRC-32 and size verified, as in [`gzip_decompress`]; one cut short
/// at `count` cannot be, and bytes after the stream are not examined.
pub fn gzip_decompress_head(data: &[u8], count: usize) -> Result<Vec<u8>> {
    let mut out = Vec::with_capacity(initial_capacity(data.len(), count));
    let mut rest = data;
    loop {
        let header_len = gzip_header_len(rest)?;
        let body = &rest[header_len..];
        let start = out.len();
        let used = match inflate_member(body, &mut out, start, count) {
            Ok(used) => used,
            Err(InflateError::OutputLimitExceeded { .. }) => return Ok(out),
            Err(e) => return Err(e),
        };
        let trailer = body
            .get(used..used + 8)
            .ok_or(InflateError::UnexpectedEof)?;
        let want_crc = u32::from_le_bytes([trailer[0], trailer[1], trailer[2], trailer[3]]);
        let want_len = u32::from_le_bytes([trailer[4], trailer[5], trailer[6], trailer[7]]);
        let member = &out[start..];
        if crc32(member) != want_crc {
            return Err(InflateError::ChecksumMismatch);
        }
        if member.len() as u64 & 0xffff_ffff != u64::from(want_len) {
            return Err(InflateError::SizeMismatch);
        }
        rest = &body[used + 8..];
        if out.len() == count || rest.len() < 2 || rest[..2] != [0x1f, 0x8b] {
            return Ok(out);
        }
    }
}

/// Length of the gzip header at the start of `data`.
fn gzip_header_len(data: &[u8]) -> Result<usize> {
    let fixed = data.get(..10).ok_or(InflateError::UnexpectedEof)?;
    if fixed[0] != 0x1f || fixed[1] != 0x8b || fixed[2] != 8 {
        return Err(InflateError::InvalidGzipHeader);
    }
    let flags = fixed[3];
    if flags & 0xe0 != 0 {
        return Err(InflateError::InvalidGzipHeader);
    }
    let mut pos = 10usize;
    if flags & FEXTRA != 0 {
        let len = data.get(pos..pos + 2).ok_or(InflateError::UnexpectedEof)?;
        let xlen = usize::from(u16::from_le_bytes([len[0], len[1]]));
        pos += 2;
        if data.len() - pos < xlen {
            return Err(InflateError::UnexpectedEof);
        }
        pos += xlen;
    }
    for flag in [FNAME, FCOMMENT] {
        if flags & flag != 0 {
            let nul = data[pos..]
                .iter()
                .position(|&b| b == 0)
                .ok_or(InflateError::UnexpectedEof)?;
            pos += nul + 1;
        }
    }
    if flags & FHCRC != 0 {
        let stored = data.get(pos..pos + 2).ok_or(InflateError::UnexpectedEof)?;
        let stored = u16::from_le_bytes([stored[0], stored[1]]);
        if u32::from(stored) != crc32(&data[..pos]) & 0xffff {
            return Err(InflateError::ChecksumMismatch);
        }
        pos += 2;
    }
    Ok(pos)
}

fn initial_capacity(input_len: usize, limit: usize) -> usize {
    input_len.saturating_mul(4).min(limit).min(1 << 24)
}

// ---------------------------------------------------------------------------
// Bit reader

/// LSB-first bit reader over a byte slice.
struct Bits<'a> {
    data: &'a [u8],
    pos: usize,
    buf: u64,
    n: u32,
}

impl<'a> Bits<'a> {
    fn new(data: &'a [u8]) -> Self {
        Bits {
            data,
            pos: 0,
            buf: 0,
            n: 0,
        }
    }

    fn refill(&mut self) {
        while self.n <= 56 {
            let Some(&b) = self.data.get(self.pos) else {
                break;
            };
            self.buf |= u64::from(b) << self.n;
            self.pos += 1;
            self.n += 8;
        }
    }

    /// Reads `k` (at most 32) bits.
    fn bits(&mut self, k: u32) -> Result<u32> {
        if self.n < k {
            self.refill();
            if self.n < k {
                return Err(InflateError::UnexpectedEof);
            }
        }
        let v = (self.buf & ((1u64 << k) - 1)) as u32;
        self.buf >>= k;
        self.n -= k;
        Ok(v)
    }

    /// Drops the bits left in the current byte and hands back whole bytes held
    /// in the buffer, so `pos` is the next unread byte.
    fn align(&mut self) {
        self.pos -= (self.n / 8) as usize;
        self.buf = 0;
        self.n = 0;
    }
}

// ---------------------------------------------------------------------------
// Huffman tables

const MAX_CODE_LEN: usize = 15;

/// A single-level decoding table indexed by the next input bits (LSB-first).
/// Entries are `symbol << 4 | length`; length 0 marks an unused pattern.
struct Huffman {
    table: Vec<u16>,
    mask: u64,
}

impl Huffman {
    /// Builds the table for `lengths` (each at most 15). Over-subscribed codes
    /// are rejected; incomplete ones only when `allow_single` is set and the
    /// code is the single one-bit code RFC 1951 allows. No codes at all is
    /// fine (a block without matches has an empty distance code).
    fn new(lengths: &[u8], allow_single: bool) -> Result<Self> {
        let mut count = [0u32; MAX_CODE_LEN + 1];
        for &l in lengths {
            count[usize::from(l)] += 1;
        }
        count[0] = 0;
        let total: u32 = count.iter().sum();
        let max_len = (1..=MAX_CODE_LEN)
            .rev()
            .find(|&l| count[l] != 0)
            .unwrap_or(0);

        let mut left: i32 = 1;
        for &c in &count[1..] {
            left = (left << 1) - c as i32;
            if left < 0 {
                return Err(InflateError::InvalidHuffmanCode);
            }
        }
        if left > 0 && total != 0 && !(allow_single && total == 1 && max_len == 1) {
            return Err(InflateError::InvalidHuffmanCode);
        }

        let mut next = [0u32; MAX_CODE_LEN + 1];
        let mut code = 0u32;
        for l in 1..=MAX_CODE_LEN {
            code = (code + count[l - 1]) << 1;
            next[l] = code;
        }

        let size = 1usize << max_len;
        let mut table = vec![0u16; size];
        for (sym, &l) in lengths.iter().enumerate() {
            if l == 0 {
                continue;
            }
            let l = usize::from(l);
            let code = next[l];
            next[l] += 1;
            let rev = (code.reverse_bits() >> (32 - l)) as usize;
            let entry = ((sym as u16) << 4) | l as u16;
            let mut i = rev;
            while i < size {
                table[i] = entry;
                i += 1 << l;
            }
        }
        Ok(Huffman {
            table,
            mask: (size as u64) - 1,
        })
    }

    fn decode(&self, bits: &mut Bits<'_>) -> Result<usize> {
        bits.refill();
        let entry = self.table[(bits.buf & self.mask) as usize];
        let len = u32::from(entry & 15);
        if len == 0 {
            // A pattern with no code; with no input left this is truncation.
            return Err(if bits.n == 0 {
                InflateError::UnexpectedEof
            } else {
                InflateError::InvalidSymbol
            });
        }
        if len > bits.n {
            return Err(InflateError::UnexpectedEof);
        }
        bits.buf >>= len;
        bits.n -= len;
        Ok(usize::from(entry >> 4))
    }
}

// ---------------------------------------------------------------------------
// Tables from RFC 1951 section 3.2.5

const LENGTH_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131,
    163, 195, 227, 258,
];
const LENGTH_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];
const DIST_BASE: [u16; 30] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
    2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
];
const DIST_EXTRA: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
    13,
];
/// Order in which code-length code lengths are stored.
const CLEN_ORDER: [usize; 19] = [
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
];

fn fixed_tables() -> Result<(Huffman, Huffman)> {
    let mut lit = [0u8; 288];
    lit[..144].fill(8);
    lit[144..256].fill(9);
    lit[256..280].fill(7);
    lit[280..].fill(8);
    Ok((Huffman::new(&lit, false)?, Huffman::new(&[5u8; 32], false)?))
}

fn dynamic_tables(bits: &mut Bits<'_>) -> Result<(Huffman, Huffman)> {
    let hlit = bits.bits(5)? as usize + 257;
    let hdist = bits.bits(5)? as usize + 1;
    let hclen = bits.bits(4)? as usize + 4;
    let mut clen = [0u8; 19];
    for &slot in &CLEN_ORDER[..hclen] {
        clen[slot] = bits.bits(3)? as u8;
    }
    let clen_table = Huffman::new(&clen, false)?;

    let total = hlit + hdist;
    let mut lengths = [0u8; 288 + 32];
    let mut i = 0;
    while i < total {
        let sym = clen_table.decode(bits)?;
        let (value, repeat) = match sym {
            0..=15 => (sym as u8, 1),
            16 => {
                if i == 0 {
                    return Err(InflateError::InvalidCodeLengths);
                }
                (lengths[i - 1], 3 + bits.bits(2)? as usize)
            }
            17 => (0, 3 + bits.bits(3)? as usize),
            _ => (0, 11 + bits.bits(7)? as usize),
        };
        if repeat > total - i {
            return Err(InflateError::InvalidCodeLengths);
        }
        lengths[i..i + repeat].fill(value);
        i += repeat;
    }
    if lengths[256] == 0 {
        return Err(InflateError::MissingEndOfBlock);
    }
    let lit = Huffman::new(&lengths[..hlit], true)?;
    let dist = Huffman::new(&lengths[hlit..total], true)?;
    Ok((lit, dist))
}

// ---------------------------------------------------------------------------
// Block decoding

/// Decodes one DEFLATE stream from `data`, appending to `out`. Matches may not
/// reach before `base`. Returns the input bytes used.
fn inflate_member(data: &[u8], out: &mut Vec<u8>, base: usize, limit: usize) -> Result<usize> {
    let mut bits = Bits::new(data);
    loop {
        let last = bits.bits(1)? == 1;
        match bits.bits(2)? {
            0 => stored_block(&mut bits, out, limit)?,
            1 => {
                let (lit, dist) = fixed_tables()?;
                huffman_block(&mut bits, out, base, limit, &lit, &dist)?;
            }
            2 => {
                let (lit, dist) = dynamic_tables(&mut bits)?;
                huffman_block(&mut bits, out, base, limit, &lit, &dist)?;
            }
            _ => return Err(InflateError::InvalidBlockType),
        }
        if last {
            break;
        }
    }
    bits.align();
    Ok(bits.pos)
}

fn stored_block(bits: &mut Bits<'_>, out: &mut Vec<u8>, limit: usize) -> Result<()> {
    bits.align();
    let header = bits
        .data
        .get(bits.pos..bits.pos + 4)
        .ok_or(InflateError::UnexpectedEof)?;
    let len = u16::from_le_bytes([header[0], header[1]]);
    let nlen = u16::from_le_bytes([header[2], header[3]]);
    if len != !nlen {
        return Err(InflateError::StoredLengthMismatch);
    }
    bits.pos += 4;
    let len = usize::from(len);
    let body = bits
        .data
        .get(bits.pos..bits.pos + len)
        .ok_or(InflateError::UnexpectedEof)?;
    if out.len() + len > limit {
        // Keep what fits, so that `gzip_decompress_head` can stop here.
        out.extend_from_slice(&body[..limit.saturating_sub(out.len())]);
        return Err(InflateError::OutputLimitExceeded { limit });
    }
    out.extend_from_slice(body);
    bits.pos += len;
    Ok(())
}

fn huffman_block(
    bits: &mut Bits<'_>,
    out: &mut Vec<u8>,
    base: usize,
    limit: usize,
    lit: &Huffman,
    dist: &Huffman,
) -> Result<()> {
    loop {
        let sym = lit.decode(bits)?;
        if sym < 256 {
            if out.len() >= limit {
                return Err(InflateError::OutputLimitExceeded { limit });
            }
            out.push(sym as u8);
            continue;
        }
        if sym == 256 {
            return Ok(());
        }
        let li = sym - 257;
        if li >= LENGTH_BASE.len() {
            return Err(InflateError::InvalidSymbol);
        }
        let len = usize::from(LENGTH_BASE[li]) + bits.bits(u32::from(LENGTH_EXTRA[li]))? as usize;
        let di = dist.decode(bits)?;
        if di >= DIST_BASE.len() {
            return Err(InflateError::InvalidSymbol);
        }
        let d = usize::from(DIST_BASE[di]) + bits.bits(u32::from(DIST_EXTRA[di]))? as usize;
        if d > out.len() - base {
            return Err(InflateError::InvalidDistance);
        }
        let from = out.len() - d;
        if out.len() + len > limit {
            // Copy what fits, so that `gzip_decompress_head` can stop here.
            for k in 0..limit.saturating_sub(out.len()) {
                let b = out[from + k];
                out.push(b);
            }
            return Err(InflateError::OutputLimitExceeded { limit });
        }
        if d >= len {
            out.extend_from_within(from..from + len);
        } else {
            // Overlapping copy: the source grows as it is written.
            for k in 0..len {
                let b = out[from + k];
                out.push(b);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Checksums

const fn crc_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 {
                0xedb8_8320 ^ (c >> 1)
            } else {
                c >> 1
            };
            k += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
}

static CRC_TABLE: [u32; 256] = crc_table();

/// CRC-32 (IEEE 802.3), as used by gzip and ZIP.
pub fn crc32(data: &[u8]) -> u32 {
    let mut c = !0u32;
    for &b in data {
        c = CRC_TABLE[((c ^ u32::from(b)) & 0xff) as usize] ^ (c >> 8);
    }
    !c
}

/// Adler-32, as used by zlib.
pub fn adler32(data: &[u8]) -> u32 {
    const MOD: u32 = 65521;
    // Largest chunk whose sums cannot overflow u32 before reduction.
    const CHUNK: usize = 5552;
    let (mut a, mut b) = (1u32, 0u32);
    for chunk in data.chunks(CHUNK) {
        for &x in chunk {
            a += u32::from(x);
            b += a;
        }
        a %= MOD;
        b %= MOD;
    }
    (b << 16) | a
}

#[cfg(test)]
mod tests {
    use super::*;

    const STORED: &str = "011700e8ff68656c6c6f2068656c6c6f2068656c6c6f2068656c6c6f";
    const FIXED: &str = "cb48cdc9c957c8402701";
    const DYNAMIC: &str = "5d555b8ec2300cfccf297280a877eab62920412295b2626fbfc98c1f69a55d2821b6c73363332f4b7ebfeb1edf4b2e798aaffcbec7ed59e7637c3cf6c75c6ecf1c5ff391dbf3332ef5538e89512996bab6589cc5237f8fcf9ef53d594c8abf796fa753bce5facac7fe1767adde13243f7f94357f09a0d4fd353f43bf101f7b2d81b5783c69954932d8475c35d8d2dccfa3ccfb5f586a01923d1ef7ec689234ab28511218e6b28e6de00b6bcffad562002fe1750bd205d0c995240de235009c126a0d90ccde8667765d52c7847fe3ac1ff730e96deacd19c1268ea40a48ec3a9475ea2f015955141291c89e90a7cc077ec948905d37a961f1da3c8fad98f36d37adc3ce53506da584c2e8d88c1e526109d08ee0fc6c5b93d6e5c2772aaaaae51e40a6e0d2905e76eb10833d78a432d281a108524da30182d6634f024ee6269e94976e2fe3731e11f1cd6060816db290ebba0da894103859b3f1d0a8e647b13661e1d144ab5b72e325a9968c0286f4723ee5b62b5ce6eec8e632592a3a415a0f0cc150d20c201b846bde403294a8e63fd61717b6f68761a0ca6e3d4e0bf8e1140e2e116f9b763d15212375f0a16a35dbdf855419dafbb01210776257ae5a734ae87519b9c389d2f7065f5d0a311f6a501660008726859b6858159a891ce95d4985c374421d2e2e0cbd8e34a47839ae6a0f954e77844f93213bed31a811e0343b578bf6bc18ad415d15ecb2ef2db92aa9bf0392ea62ade8c3ba6625f6e21cfac4124b60db74ce86f5266cd18f4c33fe6c2a65ee57c32f6925016f8f0bd7b406422e1ac6fe03";
    const BIG: &str = "7d5d6d8e64c96dfccf53d4011279a7f54eaf5b803403ac56867d7b77bd4c92f1c15ec0964633dd55ef239349062382bffdfefbc7bffffdebcfd7bf7ffff8f9b15ffffaf8f7e7eb8f7ffefaed2ffce35f7ffee3b79ffffdcf8fd7bf7efbebe3ebcfff7cfdfeeb3f3fffdae7b7d6ebe7af1f5fbffbfcddebaf8ffffdeb3f7f7ee47faffa9df5fa9f8f3fbffe76bffefbe3d7bf3efefaf3ff5ebfe5b7bf3f60f5dfffe3e78f8fff3d17f0f3d79ffffaed9ff1fe81d73ffefcf533ce779dbfdef92dfb7e42fdcfe747ebb2efcdfdd73f7efef6e7ffc5efbf7e3e57f2e7ebafcf8fbe9a756f36aff2f9cae71a7efbf9036fe3f987babdbadffcb2e7e2efaffffa23ee5d3c57777f64dd1b7cfe339e8bcb075a37701ee6fb36fa93fbbdacf7353dff5fcfecfdd7ef5fbbf7b6df37570fb85ecefda8783eb8dfc3cf1ffbfd1ff17c6abe94f320d6797af7e1e5938ff38fe7379f87fdeb8ffb1df5fb79f3e7afebcbfa79d74fd61dbe9f53e4bbbd5f9197f1beb67a3ce751d4073cb773aff33f7ffcf1f56afb753dff962f35df56af81e793a25fcd79bce76efb12a3fed0bf994fe47d61cf973c1fb57101447edfb9a77b7177dfbce8cddfbb95edc35be4ae1b58c0f7b2ebb59c67fdeb0fb8aa7c20cf4ace4f3b7f598ffafccfbbb4cf653d7fac97f6eb8fd50b6fdd6f5bf508ceafbcbfae7779c58a7ecdef15f9b5ca6e50c91d94dff73ca16741dd9b792eb92e413f37cec3c807f5b5fecef7df55f875fbb019ce5beea57776cbf37cce2e845572d776bdbbf7479d4b7e3e3a7a537d7de7d7ffc943bd9bf61342c2f37bf474ef8fd6cde503d560d42bfc5c65c78df39ffd2aeee27bbee3bc96e71a9e6758afa21711848afca4f38cf267ef473d7fb9e8aa435661bcbfe7de505eefd9aeb93cf2d5658ce8dd54574671ec791bf1acb4fafb5ca2efcf7db616bcdd7c6112efebc3f34de639703f4a96d6ab37eb8f8f7cb0b272ce3aa90fbebff815e9fa69d4bddda775d6e3f9183c36f391f57aadebbf1f7b3fe0fc3406dc7ad7cf159e4093bf0b6fa0d6692eccf3e2bf5e57ee92e785e432d0efc1a8fa7ec518b4f070899b053ca7e9d9521d77fa80ccc5f36c52bcf7bb31fa42322a3d9f9bcfacefab57e8f9ac8c161917e0b1f487de2f8104860e80bba77081df0d5027c76745595858799ef2f15da1e37d81e764bdbff97c4add7cdf30ddfffdf7bb8b61e1d7c33ca1f1ebedd595dc4b7e7f15bdc7bb54343ba9dfbb5f725fc43bccbf23da7b91ddab389f96eb1f7f13ce155a9027bedf28f15cf5bd16ce1eeb337bedd652b97183b3b8e79beeb79e2cb03ee1b9e0f7c5bfefff7c71fddbbda8daec140ce004ed2788a1f17d05796adf9f801bbbd1f1e6ab797bfd52e040bc913937c567a78eefd4e99c47f8e6363cf3ca342819b8dbeebec13c076e8ce3e4ed7d53b964e464ac07faaccf7bad9c2de6a18cfbe77930e7fe7489552a920fb1b76edefecd642b43f87a6bfd7e724f3d7be59c17775f9e4b7f76dad78ddc4bbe37fc7efbbc56a34395eeb8f34f910f294f77cc9d777e13bde3da2e15563095ef37769f499f0fbcea32bd3cbf96eb40c2c07311efaba7f3082340adcc7cf9b9429fb073f2b58e559fb9b4825fc3fba99e4ce64681fb5f1d67a11293575881eeb991bc0c480daa207b7e003f089ee159fd9942e44bae5bed23a9ab0c3a9df9e03fc7cf497c6ef9d63be75cf6fdede707e5beea5483ad7f363b2c68d942a7ae7cbeac6e18161f6ed0fa3a594878f77793c2799b47ac67fe71bffceb8bf2d8b24a6b7a1fef87f92ca17a32f5078df01513f2bbab22ab7d7d33484e7831827545bfad8879a24b2518cf2e088423b0a084147b71ce9861d96aca4ea9fb3140fa4ffb095e6aa76537f8dcafcea4fa16787c85b901725bdc47771f0fd43653919539c2d9b7cf09f10e6a270c501255df23656dee7c48ab36d79727c6d4e2199e0d1458ef35c5cfcc6190cf5b32f72518ca736ef56cbcafa50dd9c159860c1bc47d58f77ae1e56fce7eba64af07584f6edf7be75a71e98be260abc778422c4f20c812215715643ff56cab22fbd16f2ccbaa7c63bd67de37948f036ea6e1a7e71465f027818f861beee170b64edd9e8595ceb5ee233c0b25cfa1f3ebef2b82a0b33039a2b2a7ea385c0de7fea0c6bd8f0c3e7163c4bdefbd3fe286c444451866b97f5d2f34eb17caf6ef214339b12405f55c2bf78a5b9252dec7952bec938c02901a2ddf4ffa7bf1ec93ccbd9f68f59448f75b60f3ddc5f3b5f3108decdd8b3940e5177d79e766b13078df17d593674d5744aa830f6bc19b03402c7e3f6a2a9fb74255fb59d1f95577617d7de87b673dd91ae249527e71e9704e83463b3bf18d930e9df21023e9924ae8ae8f0c22f46e9f2be1028261134e6439b82e38d8b9fac3f305f6e74dc06bdbf3c681231210840c3ae767f156e07c13dc3924346dc8dff85cce8cb69f883c1b01fd4f70c05aebb9c2da8a9d389e587497d97d9577d1dcf79bd7d650ff53e27d7e54ca0c65fc8fae954fed77b74b878c7a351adf96ac3741d32a5b32e0ad1f5685864ebded091f449472cbc08a3aafbf9f9ea21c12d1f0bcc5c4bd92e25080f839b8decbed2eac2e2483f6e2d954ba6a16e44ec1e71f9feb59e8f439c9cbe2255f86a87d87a73e50b2a2237c13bedbba10048a1c6c105167c8ce9ea005e05742f94faa0181f679fc7d6d8d5c358277be8c8bbb8501efe07698a19d657bd65bd5577d7df0ab02e0e6a5d721d9455fc871f389cd322d6afbce01d35eb5662104002018d05eb8ab89d769dca84935286ea1beb5679d7d7e6cae729fcbd65ccfaaa067c9e52563f64cb51a24cfef33a712f1a8d3f3556d37c332b825b6190f5a96195a1fca102338352b7674bcbf4fa3ba0295e7c0c14ca87950b712138525608d5783528f2bb6db4757aeabbbe65ed8eb205806eb65d8237be80917ce054852d45abe685ebf3a3ca0a82a7fde242fdbf03e9c549185d364764080fa7be921e8aee9b92240af0bc921eabbe1cd7357a56114c9000a387c4294642877bd5558bdebf8dd3545908d2268307af07e41b27ce1d0efd67842cf2b9121bef2ba84a56b5de8000d599e4d95cbd29b1f5b4f1842a82a1b38b751476077d2ce3f4822e2fdd5f17e9eba35b7ddb96c4eba766dc890042171a113b0be5ec5fd53a5ec0bfb8d557d735fbf16ad341f4e39cf4899612bdc6e520cee0d24be5f53b52443dadd862bc1bdde7fd226286e186a4c156ef5e343b0c43c452e387b17a3212f8cf713b900db8fd6eabe61eafeb5c4979d0f99417a7b19f78d6205060b6578c078c6bee45959f3393bca7f9b6ede55ced507b71d6e18fb5a4c48c6e8f77bbb7592c0cb91463d5aee543aa877d3257e6741bdc8cc4d7a6d0885e3dc5eeefe8624c23aae4f48ab7b94460a6c25fa9767e725e0422c964e83698d20ac52404b3ec2456d22c87737561595b8debd4bcf0b8bb3e78e882f5147ca6743d550af067e4b06d69b7b6434843e637588e0ecea8bd37c091b8d8b5235cac7eb536f6e01cf700b5819dcd67d32d5fb2105bedfbc188be60b9f9ebb7a1e19157e03440207ddcdb0efeb22b6c2895221f4825e2021449f43486a7443db7e9b0f7938f4faca1207a8e529c75df7c5b76106d229c0778f0d0f6a610f4108c962f9f27b5310fcd7873b9ce6c1640e6141e16ebf75e7f30184db198e0bcda5d50de32c4b2b379258517bee09c07c06c0e14cd5692f396912bd9f81be516ab02ec86c73d17cfd4eaeacee1308c289651b14789ce77161b4203a6670b81b43f8275bf3fc3026e2398ae12500d6ba66f4ff34a8ce23b482c02ead9e82f27ea83e9608af7dfb77b1d5c194610fec5625d90551a5d5e5c41ac3d670568decb9c80b3e75fed32f8b6618dda5eee402cb8c19af81a0d97189ca51a8b8e9f8cd3092d735809c03ba842f2e2c0dc4f6a6d4c312206b719da8fb7531bab421e222da030bb9f9627542dcce346e8ffbbc105ce6ae76a5b75bf1ce44a4aa299b9548257959ae6f0b7c501ebc637ba1d1ba8ebb8b0e8f2e8b6858e950194916d6df7c732f48cbf6cdbd99bf54055ab73fee46ece39d50af5e6b4b0227439c754e63f74d3b1bc3429348616ba0c3777e707791fa41fba1f9fc7be2d28b1883c23f7b3fa38bfac30acb4882a5a0b105aab5ff436b904e14a8925e883339a9252e4204ab71e00d6f6a4b031a17c260db889c3cc137537458c47be037efe1d220226034dace2d5b45ed7e4e5cedf5003e4448d4a79075a81b56ff7263455f4d1e1c4078d50a2cb25bb8085a965e14f247b5c1952c074e15306a308e35b0cf8ad94194ea6dc4dabcc23a0f80558588e872ae732f134c2aa9f78cd4265ea9db3a35818dcc35359cb94de7e4d946d521013f8d640125ab4e3480303fe16c24eaaebfcf673c0c3dbc547867e6c5507c55fd53bcc35a825612305ade4d16cd916431561b33eff91d7584e69847f2014d6a3b02fde7ac5dc0f613bcbe19596d7de2f54047928acbbbbb9e8a450f1b60fbf3f9817d42a0eb215855270f4b637e7c58830052c81b692ae96f9692f241116b5688be181ade066304aad999d518c16c3f54abb0652b711ba1f0cc4a165e5262dc0490fbab9b0876c2095a48e5c89b4296c2a6e209b990ab418a923140b51b2cd4e9ab198ee87b63408cdd86df6fc9201234ecba9e50fb6ecd9dc755387f11187223508819880b1b65368b28b7c88773aa2b9f28cac9c600f50e3552e907c39c9c464194226e1e4a7c281d5abcc0009e39eba8a8a341396246c6fbdd4887e076ceb905e9922126d01706a77c857b02e8b6363a5fd621075047296fc2342ae904d1b9ced7409a07d45d4d26e05c2914fd6c8667b942f07140d45b31c2d243f4fbc7c77612edc085b84b70e4f060b1896dcd3d016ad015942c4922a84578a220d789c2446855945c351db6f51ad9134491b910eb35a96b484d24bdbb7adc9c3273370e695f83d8a819b60da3d56661ada0f0368589a6682a7ffd7a4901d8ff404cb44538774b5e1a9b44d6d725170550ccd66bea335a8a9d3787c71fa65b4a4593ac2a130f960f357a90995e81d4576659f525d0ca1872944390d098c44c7e00964a14d545687506b3060a877a090e7e247d4cea36d4951810e032a4e89801819c28d10100e067a989f1986c31ecf2225dc126015f0bf7ca43a1615404462a2fe68c72f5ef63098b72c012abe0514da4db2d4fcbe4371b5bb0c21d66f835ac25ac450193f898b2ad9cdc3ea800c3736eda72c007b6b0c83f8c79f32a1816335664ec047299a07cae578fdc6be9d3404f5eca280a758d4033a618f8561d311351b52a23f222b8d5b8bcd824127aaee56dc7af0863f3e402c0bc913f14ee0a8854acd8ad3973057795930830af67d053eb4b531b18173f3e0cc15c55a107634f215de1d316a82201b996429a8aea209460ea34e3e448ded34683660e9e534633f6e6f55ddf4d887d492a50414b289c0a45604ba4c1dc436022003c631a08ae75c5c1f9b82c2f42f64413a59fd36782a4d1f06053e564e6085be8ac54b50e5d9b7e9f400886f592c9d0496ea5dda0bf1c42ef06fc0b12538a1fcded462141967e2ccce903c7d901694cf0e383b017e3426fe13b9a928aca6d52044946ae623f039aa876218efc815e0fb7ed13c239fed066d09c89d04a18bee7c2a47dc82ff2777631e062b2471db22a7705c46a5b530fe932c1e2b922e50c949092132d28f76e42ab2f5e84435746caddd090042d1b45544f448b989245d0c902d2f98a144798d48fcbcf1a89d9bd4f4cdcb15f4e6cd2a420c53a08b5c199ad247540c4b74661385759cfc1dd49751340ca44c1120daabc978bacc5edf41b24811e39e052c54152b0aaa5b5878319b1c2f5f27450c934cc851611141c5fc8a5ca6cdfb2b0f08cf58912b57b0f51ecd6364f068a0dbaa3a7585dcf321b579d4bf2e4d22db251de7f375f51bd1235b8ed1692c619e5db085ad76040f7b7108a7345436b170b776d21560af782667e70b721902df4121b0fa13c2d56031491819043266bd1e551cab5b87bc7cdd38d673cebedbd57b408d6a5739132a585304c3e922ef39af91cc5c3f981eb99b6c9e66014c8de024c5b99216d8cd2e19fd17b118d97f2269a33b64c34796b8be70568a0f2263e9398b82a4446b1f1bda14eaced8c4932d7bd5878e6d166ca1bb6c5e11a7d1be7eebd89894fa5e91c10eb3c2dbdc283173786f1f3ac09a4ba9f25fc162892c6227b298a7dd9179510b7b94160fc2de67c2626255aae1d22d65f25137d0ee2cc191106d0aca651f85c9d376949029e12ca9b7d0f0a9c598ccd2a5d2a1537eeb4ca0cef2140524fe1159ea050a5c3c213692b8b220b02843a27262d1ba7a81909115c85dfa19a6f69d8b6ee1ed227eeed09fd1ebc5b8c1b56249d5a55f95e35c75c1c66bbde550607e8e18529c8d9bd767f4dd54190db42ade09b0d5e27a65a0e80a6039bc570720947fd862d829648a055923811316f3c2b83c0dec052154159217a023f13d24e77e0204cdf4dfb06a3ad1477977d539b6f984c7bd4bf81bb8a413f414b2c8f505a433732cb6ab666ca8066efdae8d74b664f3bacb4b09d8a29ec4401fadb547680cca19110b58ec88f25c11be4d06ef10238bf867a85dc186cd8c10a8c37b7495a90ec8417e9cd70e1e4c507ac05b74e1c25455ed27a46cf4626e0d42254fedd52729150fec5364461184a6eecdc114e84522647cd33a51c03e467b03cdcdcc4244197b55b8d4277129f260be2bab94646714909c4e64b1dc5fd51e64527af7c0b1245f183f9686d8ef9f9a1260226a507fee94001655a8f60e3c2585f79a66e61f04ac256500f1a13e27aba0b0876e052e85555bf425e41072d564b20110610ba450e64dab683581f72903496c09c2561023620a40c1b3a1630632e42751501f7260bef54d407ca7a8e4a6bc0b0176906b4c99624aca078493817647bc7f78b4922a3ed8e1e04e400b5895192e57b23130991b22a66b094eb12a325d9dfc279d4b5a596b1336ed269f512aaa59dc64d852a783a09d9dcfeeb2ca11f689479129af634e3411e05638a60d053c2962d4d7742f6bb16cc702314570349d81ee53ca5a41ab1b70d1410951c3028d56ffad5465a17749130d7cf8d338e651d18f1929ca53a98f24a18f4ad1c5c1eb23e27d94882f5766e3688f0440b0605e910c2070559b18ddafd07120884bb9b1acd8d7dc9c6d997a2cfa6bb2b55a5a64d2c52ff0b244b319e8f2295535b975d9b3a2538408d7f773dda714ca533121f493e69e789b04ef1cc641727101b9fe34433504c45b7e4595bd41f8e8608274c5a3ee4d264c250cc0ae8acae7348ca356d2e062f4d089f40ae5410205c3d85be43aae9030187108bb7f93cf9e3317d7898c5d0a740870db7110f9ee131b766ac75e62f96962c0a3ac0bb738be02adf7ff7bb36c234a2c9a0f29630b728af82655cdd3d5c4cfa8a62ab0c420013d661e52c5165191b9465e12875fe969dbdf4943ca0154b80b3b5870844812a4611a8b0b6dbe82286dc807a8f0bbdf6418eb726b9222e9ead0617e4f681f6d6c805869ed9fd11a86437dd6071a500f725e36b31ff5365ab40c5adcd647a4ec083d30e35d771647d466eff4dd1914c23fb8ee8a9b05eeccf83fc073c82b71609db05ee62b8626c916e79410aba195eaed413d981ec0ea6dbbb50b06e0c35f04fbd241180f487baf84b3ce07da3804e739b9c1dcd3622d7141c14127fa1d9370a0d437dfb98cce824862838a61af56681d2bea2c5e88e5ef6b52716242d21377b3d669ab4b6f0aeb776926bfd3dbf47e2dac60bd704b7b9477b3584c0f6945a552491e2a0058ddf711005cf8a08628083c5c8961ce06f88515b110194d159bf251166a45e4e0f05f72a35604eb2806445f465346be252bbd84091ee9303030239055892b6be49cfa0d3a20d9b84c0ce68e48fe8b83bb644cd2eef5e79c958889b6d928b10a0648b0d7fc7877a9448188b213934c721ab687b918db8d7a7f3b99134517125c4a346fbaf9b8b07b3f5cae2f0de0e66ca21ab3608077a817511d2be780b5df32c24f2347d800a833e80680808e86b8c78995d8272c83d9d6a9e7cd132f7cd8b75a9cc6201f9386b3ff1197e3a55693605f34d1a97a63920f0c616732ad0230ecd68047b620d449081607d9936329736a65941d6ba52713af313dcd497c401b86ffaf343b519d4355813142dd601ac8353fdbb1c25dff2505d1e89629b41673c0551f04529bad2565885cf1063ca10470eabd80d45307a7d632c20ed3c5384d147378070a9a31d0c34672d67a023010f7592ad48982b25196a85d0416911e989b921fcdc20e48800dbecbbcd5542a12a1473811b58d905fa1c07b130da83bc7b6e232064e2a9dec4ad250b4adc0e345f04ea406cb11438d7d5936006e076063036a429afe627fbd4138328fcba05ec53d61dceb030360591cae940151b09d5ef7037d7ba2f2927602e0a4bd5647e1a0aaada11d44c25bcc2ea38413b1b03acab37adb8c67c263029f15c6ac17661513075e0842887ac01714f48a2c81ecc46cd57c88467aa6a94269ba8750637fbdd448104b25b937c75743516aaba2858636fa9c3f2a87f3f0f5b1bc59c2f3f1589fc629fe8501315234a6a5591018bf0f9af37c244a6a1033603cd4f0088934a21486b83155f93631b42b522651916b959632bb01407a13a4bc935ed5addf3102632d80a44b582392b23a2300167a46757d829586a40e4c2b06b64f7f051f272f940e4041b6d33581d064e3a977b312f3ddc172a5071174139a7c4e700323e114c961020430680d4c01563130758d8906fada1aa31994a2ea65f367cf6ad6bd196712a7c21dc3b1ce453f27d16bbd552639e4ae95c7118d9c92a79f8cf0178a8114024d642560251669b1aea1334a672d09f62c7f1629b6cb365d43e4019be74d74f7b27edfab0c9be8464153c7ab481b5a87bd23ef6469b6224ec4a9eb85067924e0289a2f33134f0df51c8d26c2f9b09a3cc3f6b8e32d7ddf1b465f60dcb6ca5be1ff622ada2cb3f4f7441080c26b492fa3e07652cd798ba1599ba8afbb2eac98359a3843a5740ea12a3bc9dfa45f892253fdfec3ba282ff41041b47d4b0694b021995bab7740eb358a39a0442a311ee88c81bc000a6990b39108e15da38c84e3b58d4e806dd8a055a92784e1277e5dc244e92de3f83bf0de8ccb09a7ca94d08364da43a656e43082024c5231216cdd08a820471e35884ee568bd7cb8dbc9f06503ec48f7609af77389f3da8a0d29ac301f53ac5f3c062b128c1a861a93583921826aa65ff9db59f7291f39204707f533b713b2449c299b300c15a92db92bd35d737167563bbcebc5584a7e695bf1ee96a68a2830861584a45782a09711a04a2114b90b2a6f0abdbad1baeea0013e464d05024aefd740e1501d517e134ee1a1cc32a51c1128cfbdbf1dd149f0c1fd45cab06da169615bb5e209684fa142d3b245f0bcff5b7ae99b0436af5c045e85ba2562e7c6c89d34dcd808cdbeb38fda742ea343d6eb46521c640cf641472fc2d237427037f4649ee8b09d4b7122fd83a70663a680c46cd240733ec51aa0156686d4f797ebba1547de4781d2f95687dbae219b6cdc7b9e5c62b6b5aefc254537cdce8cc13fe049080bd2166d09758a6a17c55e1274e912fd9167a1f4b1ece669ffca6910566561b30c19a9346dc45512929feb5bf57f7af6252badd1532609b8ad6459b8d7b4d614873ded5597499856baea80d52e31ecab885c7c16aa0997a4c3f4a0454a50b61192f8e131c5efbe4a226ca295c82068f2fec6381a07bf1a92c5c876eee0c514b7147743e10eb7218d15178cb46391a5bbdab597769747cf60b3202d07007c7d9153f4bec78e018cd402983ca37a92b4c5895b6e3371210819149098b088d89d8915d733568a40ff9b259d53e6da01e071b1312d6184c8c33c2d53c91864518e8074ee4371913c5f3d16d6827144423bb82bda7c2662c911477b3fd2b5f8f71c02b6a38572fa72a8c1e9a5b78badb47ee78f12ecb91acc275f4c1d4175f1af497815e52f4878eb16a2c5b2a301ced49654dbd649ec56a7e9a7aa0b29d1b7230b86dbf07200e952ccbf444e12f98d950410c46c0b6c817f3b07cde014841bb3e7540dbfdb7737a5d6da75e5f3c49473bfd3eaaaea63082ec8b4710a90b42c62a94d4f3003dd697752e130a24ec61ee5cf547606a24f943010b8fba205e7e0511ce99fd6a0708517df6771216203c704c84220e4924348e486d39fea6e32663b41d1bbaf3cc16c9d616650d5dc52dc12c69dc37d99d843006631afd8660bb0dc768831599580e34cd46ae6070274e6513c226d4a39c802b940434851046f9d26925932944ab3d395908c9fed556964e16b978b081511d37b8b2068a7cd92050cc9249d81fb8067bb2b34b208dfb05714ecc14b6b6d965ae6ba1e3cc2283848fc4ac07af524e170da010f207c5caa949acde83d04b90f1f36044c7365b58b70cd325e1cbfa28c389333227eebc49a0c140c77283de69833a6f1b951c2e52edaecd83c33a39abe638d8444a16320692af7bf6913e546b837512c6af749d68cd0a66f0764864931c93948e2a7809a32c4a2920f8e95bdb9966c1ac919e31183c84b887b42f2e8c2a14f48826fa61ecb4a50ec114cc2fe404dc42d5a6b2bc0f340e1140eb0b0ae710925657cbc5600c3a12c9804dd108b1cfbc8fb1859db5215a6296fc5d0232a06fcce6d3db7cda94c435004e8c80fa7c3c9dae08b2ac779431cc9b259c682f492f781a6d48fd606d54209cd6cf8fa2379fbbd3789a4f26d4eb0caf52fce9e03d65aa89d81fc04e22ce8718c22c65a7ed17399b0c30b94af9961b07e21c98ad658af6edb835c68e2eb24a49adbe759e2f1a63a88eb040901a1d1b1a3bd1ed5568f6446d534f283822d121f1589c488f5eede8189db80932f0ce376a9ef957f327a7cc9390337516b5c10906437ed6bc5d3c8cf9402fe4a5e06b7178f2a954f39817f9dcb6b533969f941fdef2db3c45384f410c322add77f37ef2db70f764126d0b0f1b263942be09e46a2927e4fd61b698560639595cc64ded26d22c13b2db04f3b3a1a5a8146de888e8b04cc4f804a85a80d6d09acc673612e016f04574781df8e3c8360fb39318d813a416db80298bd003247cc6f6ecb381d9ea9bec36f14d1568b040b137706fd1290dbdcbabdf283dbd62e8603c05b7b46f2758d380c045d518ad37209bac69b671e6b9835f5025994c356398948bcccd266d57bf55800aecdb962a3f07a7188532d996bd4d166683327fa1faa44f3c5531364f292301123a15d741d9ab0f76001c2b5866fe8d8b953233799af4f3cb42170514c5ec674584ac8d7ac16442a4b1d2c45afca43729929c4b572b023d33878116d34380f74fc8298f6c41a290d0f1793e0ad52de50bc73eb8eda9a043706b1c0265af3835094d47e5146042b119862e3eb844eeb008d6c64e742b8d12ec868a3a9cf3949ab76d42854a00ddfad838044b63067be165b7ea0c6694b577bb78c2796735da16fa5d0be7cb843b9dfcfd1c158008a4eebb0d810307cdc1fc5aa6d6692f8f369e618f54eae37141f4b289ed719b9162f6f73dab016ac190c499794d97c856da3efaf2feb1ab86b45a13a98c18539c2ca86d3135ec4864dc7a4e50d607b30fb0b25e38956fb7e70bea133a4f5de2bce6c64e62e901740bd32721d058733ea17bb9dd90933d3ed299028b50bad3eb1f6f3339714e373272a6e7df46e9ecc3b630382f257cd92688a9bdb7f5f027c78e0a884d18a4c1a81e4e10aac30d28346f3e0424e1804697bb43d4bc7b389ed6e4b366be9896f4d97c1698393732b169baababff58b72b70acf095d56182e6cd6f94a2651bc79acb98b6ab91ae1a9ce0a61f7a7046a59bc650fa5c270b5a401f7d51d37bbf082a62cb55294770580991b9500e6963eac8e9b83c3af76497e35e85cab5de42cf3f957d0d6083b6e8e747861627482bf11b00374565699ef6cd4f7406cfe86783bf882392b63637d6600558ed6c40bc6f841441ca226f199f2dccecbd92d943d3508d54439d35056c604f0866a86e3552936c59604467a815fccdc37fca7863d903188cc5435e909ebf631be2286da0d303286fb15c70da84e91e65172ac7f9a13a92d5b64e3ac35ccb7bd30150bf980cca102ff28a8bcc8ad15a95d4db43e327507c1504240c05c32e34da0da06ca8ce05ad7daaf656bc40244665bf275267f4e01c3471ab1884fda7490146d0eec00ca0f2c3c887a5094c9478f9c4ba6f064c2dc1beb7e2cef552181581091ca31850078a7ad798b317d6ed324d34800df359b61636a75926561cd8e446e8e0bebf9577c9f0408ad0d8147979a1050e4e4a0c12a61a6640880f6183679abfcb9642604647b09c79c94acdcac7d8cbf07fc2379ac7032d1df664f25942e2dcc7988d1a1062727b2c0e53ea32458701b416fa95b4d3c32b0089423c45c766165193329ae6b9603538ed08da2895ed880acb76a07a6bb33f8b0eb9e9d8c36e4a42d8a3fe2dabd64a667e02b3b4fea3b91794458ca9af12441c2f02a8640b9dd2ce5ff20b528cfce21cad1d46dc41ad08d9f59ede643a94ab5d9c759730e314db953d4cb7d02146db000e1ed74ccd593547d241075a931851611a0c00a091cea354e35de4842dfb57668cf898ef62dc2c89ff51419bd980dcd76d57579cf2339c8232f9d6b143cd9f05d8e5ec317458cd0dcbec548cedc24a28cf801e7d6b7bf02bdea43f8106bdbaa693ef7d36dd68a0b9585bb44b52470429dac99d8fb9b550a1387cdb342d10a02cdfa592952fea03f1fcedd5f426a4eb9d83061c3c3f3f603cefc2461ad2cca34a725871d939c5d69f0d357929875ca4fb865ad77c2ea4f4028491aa032cbb059f43729ad2ab060d1931c7c8e45673b96e45658721d31d1ba4d15740c3e81a4cb5d68a087c151af6799b1b47368af335ab7cc59280e4aa3a848b0183f5f2a1cbb7b9140853b7bd27455dacb9714cc577936ee846da0cbf6ade902446b30214edb03d189a72b6f9330edea3ac46b3a1daaad0dcdb98e748bb04473df34caa0be5c537436209965747d849c0e9c9b3f7ffdb7b3187fc8ce2606a2ef5b14a43ba84eba2ea7fea7dc2f6633c9266a2ead45ea93fbde747459c4e5742beb6c0bf012e8b32110d7b0e94cda3c700ef938d029c010852fe43097578b0eb7685139cc9366265204d969be26eefd060e2ff9d6052223fecd4dc5397ba2f68132449c84c29aeb4036876297f94864bb3372f26cfbe4648f78661c63f541332980ee0dc3898f910898bec176ab874e8e0445f1e3d6f98c8b2985388c928e774f20b9471490b5efc9c900e48a319be83b774d88b4e5f326488f84dd9fa26d688f6b8c98510ed0c3bca42aef40018d5b0dc667b916f9dc0494337a3b34631e5c4881148ae09298d4f2d62133045461c6230d6680baa16877152aa0ff96ede6b41d60212312fb0dad5c2e4c01a61e4871880c93e993497410cd230b953dd52a0cb44e5951310186a11690612cc23e131aae8c2476cd1275c4805fcad600feb6c1c3bd1f8cf30f09bf325b3fc63f0bf103b984223cf9828854bc60be1b92ac4e48e8e90d9a45e7e8f2ef525f74d2d8f0f97663f6ffb6f1e613530ef4c0fcac3e478114feabc5d0711cc87c69b019b57230203cc1375d011254b23334da5502e5e5b2d10ebdb8c8ceed78f6dc460474d1783ac3e49c1f1cb5b40c16d80a07637e736345141f2525757be8639de0b24967c7812ec64db42213aeff3bb9ece165732d3a035896603d5e1c390af82ab8e4d4a71e1ec0f525b77abf8266f5b24f7667bd2adc3f528aed2076f1bd1285344dc324cf5e7d5bd43bd2ee8af88e2fabc3af36c0687800e7644d3527056b3ff90810389381f4cab4709ba8a28af0f55667a448dd3899d18304c93dd834d0fd82cf0102586d35047cafd52a06a64b144b6860bd59ae0f0c6ceee9b5ae17d9006bae28920e02b3c88f81aa7402cd62f8251838aaa2782f0769e7739314c83339a822208009a86b6748392d83a760c444453a9211f188cf9be33655c4c380cda7e412917993b32c2ee6b2b05213eeeddfc3948df1decb3c9a28789e5827550d2a33f49f82eed22fdfe50b4da1257fc1d0489f4f7d5ae0039c132af143187fb31529199ac03ec0965e63d4990a50a104ce10670a295da588fc7c2d5bd08eaa40139afcd7e6bb3c541a77c9ce2acdafbc4c6f4426c0e463287efb3422399a7a3ae65c67a98c6ed70974b5d23f2395faf7c44a1efe8559cb38b540ba2ea6e8221ac99271e283dc692e6f9a91513d5419090bd98a83325723e0cd9e6797853c52ca00802133779f156e3396788116ee84e58206e055c779e4d44017cf32013ee90b91e265fa9d4794f550c35e3265e0c881517b54d44c380444bfad07ecf540b2cf3168490f864fccaae1d875cf344451c1ba18c221fa8cd0e7eba9f37d9823b0148b148a68108f4b7d576090bc14ab417e763a06411ff2068cae44ee4be551146c8b3e5fbce9d506a368ffb83eb0c969f72b05e4ec5a4e27d59776fb1180c43e41eee52a6ca0ddb3eb0060b11d01b5eb2db6f948a4bf6af304a3b4a7cb92c8a41b7b3dcb2b5d0ee904128aa691c79f92e06147455f4a73cb178cb2c3af1c1b554d86c9b25f25592da64af6f06b3dcd5d4d5db7ee938fa4bf7c9b49cdb8528e2424f92f5edf461e6464844d8e6ad28a49ccee083dd107ba8904c62448639633288e3403ad107dec0cea0609052c62573a5d876419a6253c44711fc16663e1941987fd07d7e051af9a86bf217d66082ba0e2ac971dc699b85ee52d5ff80a5b575b20282aa8b6c6baad140fe75b75a5bc485cf6d8543205baa6fe4fd337614ae9a473af7ee952cac540dbb04189a062c37c09089c8a51041329d8cb0e078b060065bc781d98505131a1bd00eab6c7bc6a11b891b92417c7672600e9d26a3583f908a42638cebce49364adb5332521ae26d23e197fb5e530e0a716f986af603956b3c038c4c17a45a27300fa9f730542060a61968d937306594b000103d71cfd2a52c7a72ae304e79f67713655958b1bee9e05d350f9b457113af127ed6749198df6c68876089d489401b22145ef3749696f930102760ef165f1646eb4051e70e1e4ab972271853825ae234cc5684b6d634a36c20f15da01dc1101b5ea493c47bda71336d36c3449f1fdcda86b19ec46a0746b26c20878e8cf35c1bb3a9f0d470c7c409a0cb4a56b583d923cef74058e55911aa3bf650d2181dc5e31a2660288bf90a0e10178430a6e7689961b423f57876f1fd64ab28b0a6423f85616c1e5ab1bf695f92ae3d703e346c46199eaee36b97fb87b1c8b57610cce13a5b126859e9cc009e7bc314448ac5e03f9df9c8b204433317193281ad2346c73724fe77b640b47d872a4b453d3d4a28695f7880649aa257f8ee8ccb0ea09a4a18900734f240f635cd02652265b19bc4dc408b52cc41d24f897d984241beefea644f49f311e7e5ca8c18ebbbb11249c6fd9cdbd37c52bd39eb0f034ca07de5a94bbefe46eab8f85c628f7991c38fab00f63842b62241a67164f7b8d456af6022b7a073555f9fd27a32d9642b6acf7ea761949e9b4670e5ddf81c363df0ef52f06110a7fc27835f97eeb3f49c5b0e5bc54cb2ea966af86d151a5915660f882113f53e783f478738d86c8bca261320bf663d9afa49bcd46483ea1980fb962781a697810a2d48596379bbf591a9e3af2580f0a7d86998d641e4f3c28fc37c7d4b216b3665550ac01c5b1de0ac9eafacb0fe74a3ae47c28188a6798ec1dc09749851aa50eda51e388cadd1c522755b4d223f0e0075d9ff9f8c486a70426dc14f199b08c91db9da85fd9088dc548807e10cd43b72a0eb71833c99978df6a3aa01f46f247b85a198a28469112ca2954bd5039a9faf56e04b7d81d2efd1b3cf753b3049536c0c39265688cdc961025b99aea367c1b11f0cf14310aa5204c2d84744cad27f12a3b201d232bb1b1641d8a05cf0c785fefd62d0fe9e6d4d36114315a3672e24385247b03fa316960fdc819946dde3e8a3df65ac4a5ce2e40ee73a938027c869279c4a02d8227353438651921d80aa94c89952776e570f4b7a40ec2d613bb2c79e90af075b8c8a068606e32e9a214a72d7a63993b77d8859067980e2e0584fbd8213008a974cf2dc6088856c3fe6a2970551c00931190be5abce1dc9fde5808ea554ea085b2e3171c24bdddf998d08eb6699108821226dd23230aa5e1e52446bf2e6befe9a1453eec3768e099385324e7870d2dfb256501ad983bef6647681997c48bb06ff0462c8a5ce77188e7cb0d136595ecfe600e38cba5217c68610c2f1fb565bcc35371f475c2e9e25a590eeaed6d5681de28f8406d5d6f80cac64b83555c4ae2596b8da2b9be9038b35215dff2f36c51e8ae93a3fafe2758993b93a2d16e0b6904bfc3c1fe43790a64616b1db3071490c255e9f2451528335faa9a39f54cdabb35eb9f3b1f8985ec87d469ba049ca237dd779686f4f0b08eb24f28350288f476a71d31c355ac9b9ec19709c7549261fa87a58207118c7fb9108d7e6267c6be1b76484caa2b138e5ba20e11872c030d35ec621faf0b3920d80bfa5293af72984b4d52e92265d0f35971df8c3962bb1d56bf6f697a9acae3d5cc37d2534c4630148e36b9c6926aed134ce8f515951e859c58a8eb983838359045b078c9401288d50db524a3997f409760dbb849937e622a48329a69135ba0566de2fd05c89a9ea93f4d453f0021b2c7113d55ecbba6f4ea20cafc5888a10bbc2c9d7a03b26c0e46f2c42d70bc2e83dbc1a1946af988d134f87a405001ec499376e3f94c2f6edd374c1728fdf3664e23b311af6d378d42acfaed629c4873549bc3968ae231fb2f52836f44f33fc7946673b699672c418336052d1721a9d7ec45e334f5a490a5726f32ebd284949178eae93b041a2aee5f56c509dbccd169c64052994c954100933b96c02ded5ae85b4d87575bd84cb2f581a9b1ba37bcfc0ced66c6498cc3ad96e09a0b4b0a95e3557f87c63106b53d86df1c3926c7dcc66cc8c03096cd6915e24f7a37e3fc891867127347145785bb090018c609d26cdbbd0a9dbc255305051285f745880e9351abf721a60680b5092cc7e265d8b029b0136448bb092a363c3fe6e05b674a3181aacb7b184b49f504f6abd3a3396545a5c9366c8a7d3bdb5970c86f9764e9551bf22b3314b91603e08b71307d44cb985d4519b5c63556d3e794c5a836da17dff3055ebb1968bb69955c5129fd231d8b547d162cd06804726b0972391d07912a1ffb1335217b29db52ab6593c3c6350f1a95736a19c2425f5fe764bd01dac24ca5570795db93f938715c370e50fc0e029315980666fa030d1532d0c57c806e85c3b92fd91194903fbe681c8448d87d5c85e676ce5b44cfe2cfec9aca4d7fecb7369157289b18a8e4234d3484d83807dae337cc13b277aea0135962939a191ae56bbdc7c31b38ea6bca1550796460deeb4c93eb16890564bb8fd5856889439906641fa8cb0d963351963ab13284c31531754a159a2090baecf35b6b52697abeda38ebea2163efaa01a03705518a7a2de0f8c199e58561d63ece8f1145fc92605b6ad1367d0b5d06035c75af2bc245c8f422d8e52d3693825ff61f85c0f4c5933b991904fd718a08ebc0d9a2b4fc951f7ba32a3a72a77e7df0c21782071d89876196f2cda7cfa962c265e2dd8e3e17930b4d400e48e0e62fc106d7747ea41ba8e5686575402f0d2ad75c4e0134f602866640636cd8dc056e062220475a106fa7a177820e4bcc5377b293390b76c7c16320eeb380d6c11048ecdda02ddf874076c8eebe00853a9066092a8aa5bb0f3d1cb1bbc6e91fee5a697c48681260db7aaa5afb3cd5956e0067cdbdc46198e460613d778b6614583276df5b8c1824f2b604c2de041b1abe006d52747e7771ee202b006a6c98d4c860dbb793cd8ff190fb8cd8cf78b46f671741f6b163696cbf5c4d7ee2050c8bc3eb655f8d7ff03";
    const RUN: &str = "edc13101000000c2a0aceb5fc21a1e4001000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000af06";
    const ZLIB: &str = "78da5d555b8ec2300cfccf297280a877eab62920412295b2626fbfc98c1f69a55d2821b6c73363332f4b7ebfeb1edf4b2e798aaffcbec7ed59e7637c3cf6c75c6ecf1c5ff391dbf3332ef5538e89512996bab6589cc5237f8fcf9ef53d594c8abf796fa753bce5facac7fe1767adde13243f7f94357f09a0d4fd353f43bf101f7b2d81b5783c69954932d8475c35d8d2dccfa3ccfb5f586a01923d1ef7ec689234ab28511218e6b28e6de00b6bcffad562002fe1750bd205d0c995240de235009c126a0d90ccde8667765d52c7847fe3ac1ff730e96deacd19c1268ea40a48ec3a9475ea2f015955141291c89e90a7cc077ec948905d37a961f1da3c8fad98f36d37adc3ce53506da584c2e8d88c1e526109d08ee0fc6c5b93d6e5c2772aaaaae51e40a6e0d2905e76eb10833d78a432d281a108524da30182d6634f024ee6269e94976e2fe3731e11f1cd6060816db290ebba0da894103859b3f1d0a8e647b13661e1d144ab5b72e325a9968c0286f4723ee5b62b5ce6eec8e632592a3a415a0f0cc150d20c201b846bde403294a8e63fd61717b6f68761a0ca6e3d4e0bf8e1140e2e116f9b763d15212375f0a16a35dbdf855419dafbb01210776257ae5a734ae87519b9c389d2f7065f5d0a311f6a501660008726859b6858159a891ce95d4985c374421d2e2e0cbd8e34a47839ae6a0f954e77844f93213bed31a811e0343b578bf6bc18ad415d15ecb2ef2db92aa9bf0392ea62ade8c3ba6625f6e21cfac4124b60db74ce86f5266cd18f4c33fe6c2a65ee57c32f6925016f8f0bd7b406422e1ac6fe038515db0e";
    const GZIP: &str = "1f8b08000000000002ff5d555b8ec2300cfccf297280a877eab62920412295b2626fbfc98c1f69a55d2821b6c73363332f4b7ebfeb1edf4b2e798aaffcbec7ed59e7637c3cf6c75c6ecf1c5ff391dbf3332ef5538e89512996bab6589cc5237f8fcf9ef53d594c8abf796fa753bce5facac7fe1767adde13243f7f94357f09a0d4fd353f43bf101f7b2d81b5783c69954932d8475c35d8d2dccfa3ccfb5f586a01923d1ef7ec689234ab28511218e6b28e6de00b6bcffad562002fe1750bd205d0c995240de235009c126a0d90ccde8667765d52c7847fe3ac1ff730e96deacd19c1268ea40a48ec3a9475ea2f015955141291c89e90a7cc077ec948905d37a961f1da3c8fad98f36d37adc3ce53506da584c2e8d88c1e526109d08ee0fc6c5b93d6e5c2772aaaaae51e40a6e0d2905e76eb10833d78a432d281a108524da30182d6634f024ee6269e94976e2fe3731e11f1cd6060816db290ebba0da894103859b3f1d0a8e647b13661e1d144ab5b72e325a9968c0286f4723ee5b62b5ce6eec8e632592a3a415a0f0cc150d20c201b846bde403294a8e63fd61717b6f68761a0ca6e3d4e0bf8e1140e2e116f9b763d15212375f0a16a35dbdf855419dafbb01210776257ae5a734ae87519b9c389d2f7065f5d0a311f6a501660008726859b6858159a891ce95d4985c374421d2e2e0cbd8e34a47839ae6a0f954e77844f93213bed31a811e0343b578bf6bc18ad415d15ecb2ef2db92aa9bf0392ea62ade8c3ba6625f6e21cfac4124b60db74ce86f5266cd18f4c33fe6c2a65ee57c32f6925016f8f0bd7b406422e1ac6fe03d675cb96d0070000";
    const GZIP2: &str = "1f8b08000000000002ff4bcb2c2a2e51c84dcd4d4a2dd2510000deff0a620e0000001f8b08000000000002ff2b4e4dcecf4b51c84dcd4d4a2d02002474fa9f0d000000";
    const GZIP_FIELDS: &str = "1f8b081e0000000000030400616201026e616d652e747874006120636f6d6d656e7400ebaccb48cdc9c957c8402701e3513d8d17000000";
    const MULTI: &str = "5c53598ec3200cfdf7297c00c49d98c4b4911290081db5b79fe08d743e9a1207fb6d909685ceb3363c172a14f1a0f38979afa9df97bd6da93c76c22375bad63b2ef5557a94ae80a5ae572fd7b0d3bbbf1ad97ff09e80bfd4ae6ac407d5837afb6032f43120ccfa56567a0b8152db9176181b706bb5806049391a4ad409feca5b9db68afbd94a6a1f586a61260dfb93269ba0628d2543328754d6bb0cfee0f25caf8131796daf195405b3d32d4105f213989c19ea02c4cc21634e9eb984c1897feed9288f36d516873837d8c3d151c083670e658de3013cd542112382b8a7e699f3201fa593cdae5931bcdfc44bd9c1a6dfbed3150e9fc0b25508a331b8b93d62850f6039caf395f315ed8c8bbf59a896d63c033c09663462afa89d14c117b3d31c19c4188447c5fb0100c3134d4a4eef0d7e25af6aff5d9fef2ba2e7e6768095b6c7225ed77c63c5987f000000ffff5d536dae83300cfbdf53e40055efd4b1b021412b95ee69bbfd239f05a469eb4aec388e69b0e1fe863c4db8efb5c1e333cfd842a96dcb6bd2bf114a7d22ec131694e30beb86bdfda0ce911922e4f2a43ac245782c25b75f52c8d26a89f087ade337c1963bb625afa3697f23c1c3bcd6dce128ea9f86d1fb11253d4f7a0e2cd925dc79c3529ef8359a43a1f69feaa774e2394e85412d01b70cc625b3240600d3043e4a8ba03fc64c542299a983cd93a8e7f1b9992aac346b3f6496d78a82bbb8aba53e9c193a144a47e756953cf2e97bac82eb93f490b5b006f6d057c14f1998863bc6241e59ad52f165bca856158e0fd4470732bd9c138f87adee30eb6aa1771b4e9060de46e0a4f9bd4594784959386dd716667eb3da53026d937a6f54b7687919d19bb1b7e4484e9c5881751e6ac66cea96e45168f89cae19187975fd4aab0452ad77fc7ef8ae5921bba1d87f";

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    const WORDS: [&str; 20] = [
        "mesh",
        "vertex",
        "normal",
        "triangle",
        "index",
        "material",
        "texture",
        "scene",
        "node",
        "buffer",
        "accessor",
        "the",
        "of",
        "and",
        "iron",
        "geometry",
        "converter",
        "binary",
        "float",
        "count",
    ];

    /// Deterministic text; the vectors were compressed from the same generator.
    fn text(n: usize) -> Vec<u8> {
        let mut s: u64 = 12345;
        let mut out = Vec::new();
        while out.len() < n {
            s = (s * 1103515245 + 12345) & 0x7fff_ffff;
            out.extend_from_slice(WORDS[((s >> 8) % 20) as usize].as_bytes());
            out.extend_from_slice(
                [" ", " ", " ", ", ", ". ", "\n"][((s >> 16) % 6) as usize].as_bytes(),
            );
        }
        out.truncate(n);
        out
    }

    const HELLO: &[u8] = b"hello hello hello hello";
    const LIMIT: usize = 1 << 20;

    #[test]
    fn checksums() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(b""), 0);
        assert_eq!(adler32(b"Wikipedia"), 0x11E6_0398);
        assert_eq!(adler32(b""), 1);
        // Long input crosses the reduction chunk boundary.
        let ones = vec![0xffu8; 100_000];
        let (mut a, mut b) = (1u64, 0u64);
        for &x in &ones {
            a = (a + u64::from(x)) % 65521;
            b = (b + a) % 65521;
        }
        assert_eq!(adler32(&ones) as u64, (b << 16) | a);
    }

    #[test]
    fn stored_block() {
        let (out, used) = inflate_prefix(&hex(STORED), LIMIT).unwrap();
        assert_eq!(out, HELLO);
        assert_eq!(used, hex(STORED).len());
    }

    #[test]
    fn fixed_huffman() {
        assert_eq!(inflate(&hex(FIXED), LIMIT).unwrap(), HELLO);
    }

    #[test]
    fn dynamic_huffman() {
        assert_eq!(inflate(&hex(DYNAMIC), LIMIT).unwrap(), text(2000));
    }

    #[test]
    fn multiple_blocks() {
        assert_eq!(inflate(&hex(MULTI), LIMIT).unwrap(), text(2000));
    }

    #[test]
    fn prefix_reports_used_bytes() {
        let mut data = hex(DYNAMIC);
        let n = data.len();
        data.extend_from_slice(b"trailing bytes");
        let (out, used) = inflate_prefix(&data, LIMIT).unwrap();
        assert_eq!(out, text(2000));
        assert_eq!(used, n);
    }

    #[test]
    fn long_distance_one_run() {
        let out = inflate(&hex(RUN), LIMIT).unwrap();
        assert_eq!(out.len(), 100_000);
        assert!(out.iter().all(|&b| b == b'a'));
    }

    #[test]
    fn large_text_round_trip() {
        let out = inflate(&hex(BIG), LIMIT).unwrap();
        assert_eq!(out.len(), 65536);
        assert_eq!(out, text(65536));
    }

    #[test]
    fn gzip_head_stops_at_the_count() {
        let full = gzip_decompress(&hex(GZIP2), usize::MAX).unwrap();
        for count in 0..=full.len() + 3 {
            let head = gzip_decompress_head(&hex(GZIP2), count).unwrap();
            assert_eq!(head, full[..count.min(full.len())], "count {count}");
        }
        let run = inflate(&hex(RUN), usize::MAX).unwrap();
        let mut gz = vec![0x1f, 0x8b, 8, 0, 0, 0, 0, 0, 0, 255];
        gz.extend_from_slice(&hex(RUN));
        gz.extend_from_slice(&crc32(&run).to_le_bytes());
        gz.extend_from_slice(&(run.len() as u32).to_le_bytes());
        for count in [0, 1, 2, 257, 258, 259, 50_000, run.len()] {
            assert_eq!(gzip_decompress_head(&gz, count).unwrap(), run[..count]);
        }
        let mut damaged = hex(GZIP);
        let n = damaged.len();
        damaged[n - 8] ^= 1;
        assert!(gzip_decompress_head(&damaged, usize::MAX).is_err());
    }

    #[test]
    fn limit_is_enforced() {
        let limit_err = |limit| InflateError::OutputLimitExceeded { limit };
        assert_eq!(inflate(&hex(RUN), 99_999), Err(limit_err(99_999)));
        assert_eq!(inflate(&hex(RUN), 100_000).unwrap().len(), 100_000);
        assert_eq!(inflate(&hex(STORED), 5), Err(limit_err(5)));
        assert_eq!(inflate(&hex(FIXED), 10), Err(limit_err(10)));
        assert_eq!(inflate(&hex(DYNAMIC), 1999), Err(limit_err(1999)));
        assert_eq!(inflate(&hex(RUN), 0), Err(limit_err(0)));
        assert_eq!(zlib_decompress(&hex(ZLIB), 1999), Err(limit_err(1999)));
        assert_eq!(gzip_decompress(&hex(GZIP), 1999), Err(limit_err(1999)));
        // The gzip limit covers all members together.
        assert!(gzip_decompress(&hex(GZIP2), 27).is_ok());
        assert_eq!(gzip_decompress(&hex(GZIP2), 26), Err(limit_err(26)));
    }

    #[test]
    fn zlib_round_trip() {
        assert_eq!(zlib_decompress(&hex(ZLIB), LIMIT).unwrap(), text(2000));
    }

    #[test]
    fn zlib_rejects_bad_headers_and_checksum() {
        let good = hex(ZLIB);
        let mut bad = good.clone();
        bad[0] = 0x79; // method 9
        assert_eq!(
            zlib_decompress(&bad, LIMIT),
            Err(InflateError::InvalidZlibHeader)
        );
        let mut bad = good.clone();
        bad[1] ^= 1; // FCHECK
        assert_eq!(
            zlib_decompress(&bad, LIMIT),
            Err(InflateError::InvalidZlibHeader)
        );
        // FDICT set with a valid FCHECK.
        let cmf = good[0];
        let mut flg = 0x20u8;
        while (u32::from(cmf) * 256 + u32::from(flg)) % 31 != 0 {
            flg += 1;
        }
        assert_eq!(
            zlib_decompress(&[cmf, flg, 0, 0, 0, 0], LIMIT),
            Err(InflateError::ZlibDictionaryUnsupported)
        );
        let mut bad = good.clone();
        *bad.last_mut().unwrap() ^= 1;
        assert_eq!(
            zlib_decompress(&bad, LIMIT),
            Err(InflateError::ChecksumMismatch)
        );
        assert_eq!(
            zlib_decompress(&[], LIMIT),
            Err(InflateError::UnexpectedEof)
        );
    }

    #[test]
    fn gzip_round_trip() {
        assert_eq!(gzip_decompress(&hex(GZIP), LIMIT).unwrap(), text(2000));
    }

    #[test]
    fn gzip_two_members() {
        assert_eq!(
            gzip_decompress(&hex(GZIP2), LIMIT).unwrap(),
            b"first member, second member"
        );
        // Zero padding after the last member is tolerated; other junk is not.
        let mut padded = hex(GZIP2);
        padded.extend_from_slice(&[0; 7]);
        assert!(gzip_decompress(&padded, LIMIT).is_ok());
        padded.push(1);
        assert_eq!(
            gzip_decompress(&padded, LIMIT),
            Err(InflateError::TrailingData)
        );
    }

    #[test]
    fn gzip_optional_header_fields() {
        assert_eq!(gzip_decompress(&hex(GZIP_FIELDS), LIMIT).unwrap(), HELLO);
        // Corrupt a header byte covered by FHCRC (inside FNAME).
        let mut bad = hex(GZIP_FIELDS);
        bad[18] ^= 0x20;
        assert_eq!(
            gzip_decompress(&bad, LIMIT),
            Err(InflateError::ChecksumMismatch)
        );
    }

    #[test]
    fn gzip_rejects_bad_trailer_and_header() {
        let good = hex(GZIP);
        let n = good.len();
        let mut bad = good.clone();
        bad[n - 8] ^= 1; // CRC
        assert_eq!(
            gzip_decompress(&bad, LIMIT),
            Err(InflateError::ChecksumMismatch)
        );
        let mut bad = good.clone();
        bad[n - 1] ^= 1; // ISIZE
        assert_eq!(
            gzip_decompress(&bad, LIMIT),
            Err(InflateError::SizeMismatch)
        );
        let mut bad = good.clone();
        bad[0] = 0;
        assert_eq!(
            gzip_decompress(&bad, LIMIT),
            Err(InflateError::InvalidGzipHeader)
        );
        let mut bad = good.clone();
        bad[3] = 0x80; // reserved flag
        assert_eq!(
            gzip_decompress(&bad, LIMIT),
            Err(InflateError::InvalidGzipHeader)
        );
    }

    #[test]
    fn structural_errors() {
        // Reserved block type 3, final bit set.
        assert_eq!(
            inflate(&[0b111], LIMIT),
            Err(InflateError::InvalidBlockType)
        );
        // Stored block with LEN/NLEN mismatch.
        assert_eq!(
            inflate(&[0x01, 0x01, 0x00, 0x01, 0x00, 0x41], LIMIT),
            Err(InflateError::StoredLengthMismatch)
        );
        // Fixed block whose first match reaches before the output: length
        // symbol 257 (7-bit 0000001) then distance code 0.
        let mut w = BitWriter::default();
        w.put(1, 1);
        w.put(1, 2);
        w.put_rev(0b0000001, 7);
        w.put_rev(0, 5);
        assert_eq!(
            inflate(&w.finish(), LIMIT),
            Err(InflateError::InvalidDistance)
        );
        // Dynamic header with an over-subscribed code-length code.
        let mut w = BitWriter::default();
        w.put(1, 1);
        w.put(2, 2);
        w.put(0, 5); // hlit 257
        w.put(0, 5); // hdist 1
        w.put(15, 4); // hclen 19
        for _ in 0..19 {
            w.put(1, 3); // nineteen 1-bit codes
        }
        assert_eq!(
            inflate(&w.finish(), LIMIT),
            Err(InflateError::InvalidHuffmanCode)
        );
    }

    #[derive(Default)]
    struct BitWriter {
        bytes: Vec<u8>,
        n: u32,
    }

    impl BitWriter {
        fn put(&mut self, value: u32, count: u32) {
            for i in 0..count {
                if self.n.is_multiple_of(8) {
                    self.bytes.push(0);
                }
                let bit = ((value >> i) & 1) as u8;
                *self.bytes.last_mut().unwrap() |= bit << (self.n % 8);
                self.n += 1;
            }
        }
        /// Huffman codes are written most significant bit first.
        fn put_rev(&mut self, code: u32, len: u32) {
            for i in (0..len).rev() {
                self.put((code >> i) & 1, 1);
            }
        }
        fn finish(self) -> Vec<u8> {
            self.bytes
        }
    }

    #[test]
    fn every_truncation_errors() {
        for stream in [STORED, FIXED, DYNAMIC, MULTI] {
            let data = hex(stream);
            for cut in 0..data.len() {
                assert!(
                    inflate(&data[..cut], LIMIT).is_err(),
                    "truncation to {cut} of {} decoded",
                    data.len()
                );
            }
        }
        for (wrapped, f) in [
            (
                hex(ZLIB),
                zlib_decompress as fn(&[u8], usize) -> Result<Vec<u8>>,
            ),
            (hex(GZIP), gzip_decompress),
            (hex(GZIP2), gzip_decompress),
            (hex(GZIP_FIELDS), gzip_decompress),
        ] {
            for cut in 0..wrapped.len() {
                match f(&wrapped[..cut], LIMIT) {
                    Err(_) => {}
                    // Cutting between members leaves a complete first member.
                    Ok(out) => assert_eq!(out, b"first member, ", "cut {cut}"),
                }
            }
        }
    }

    #[test]
    fn byte_flips_never_panic() {
        let streams = [hex(FIXED), hex(DYNAMIC), hex(MULTI)];
        let mut state = 0x1234_5678u32;
        for data in &streams {
            for round in 0..2000 {
                let mut copy = data.clone();
                state = state.wrapping_mul(1664525).wrapping_add(1013904223);
                let flips = 1 + (round % 3);
                for _ in 0..flips {
                    state = state.wrapping_mul(1664525).wrapping_add(1013904223);
                    let at = (state >> 8) as usize % copy.len();
                    copy[at] ^= 1 << (state & 7);
                }
                // Any result is fine, as long as it is a result.
                let _ = inflate(&copy, 1 << 16);
                let _ = zlib_decompress(&copy, 1 << 16);
                let _ = gzip_decompress(&copy, 1 << 16);
            }
        }
    }

    #[test]
    fn garbage_never_panics() {
        let mut state = 99u32;
        for len in 0..200usize {
            let data: Vec<u8> = (0..len)
                .map(|_| {
                    state = state.wrapping_mul(1664525).wrapping_add(1013904223);
                    (state >> 16) as u8
                })
                .collect();
            let _ = inflate(&data, 1 << 16);
        }
    }

    #[test]
    fn error_display() {
        let e = InflateError::OutputLimitExceeded { limit: 7 };
        assert!(e.to_string().contains('7'));
        let _: &dyn std::error::Error = &e;
    }
}
