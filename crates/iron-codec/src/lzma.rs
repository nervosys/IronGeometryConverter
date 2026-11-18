//! LZMA, LZMA2 and `.xz` decoding. Decode-only.
//!
//! Ported from lzma-rs 0.3.0 (MIT), `src/decode`: `lzma.rs` (the probability
//! model, the literal/match/rep state machine and the distance decoding),
//! `rangecoder.rs` (the range decoder, bit trees and the length decoder),
//! `lzma2.rs` (the chunk control bytes and their reset rules), `lzbuffer.rs`
//! (the sliding-window semantics, here simply the output vector) and `xz.rs`
//! (stream header, block header, index and footer layout, and the block
//! checks). The `.xz` container details also follow the file-format
//! specification, which lzma-rs follows: variable-length integers, the block
//! padding rule, the index records and the footer's backward size. CRC-32
//! comes from [`crate::inflate::crc32`]; CRC-64 is the ECMA-182 polynomial
//! (reflected, as `.xz` uses it).
//!
//! What is omitted: the encoder, the streaming `Read`/`Write` front ends and
//! the raw-decoder options, the SHA-256 check (refused as unsupported), and
//! filters other than LZMA2 (delta and the BCJ branch filters are refused as
//! unsupported). Unlike lzma-rs, which keeps a circular dictionary buffer,
//! this is a single-shot decoder over a complete input slice that appends to
//! one output vector, so the output is the dictionary and no dictionary
//! buffer is ever allocated from a header's say-so; the header's dictionary
//! size only bounds how far a match may reach back. Output is bounded by a
//! caller-given limit, and malformed or truncated input is an [`LzmaError`],
//! never a panic. The licence notice is in `THIRD-PARTY-NOTICES.md`.

use crate::inflate::crc32;
use std::fmt;

/// Why a stream could not be decoded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LzmaError {
    /// The input ended before the stream did.
    UnexpectedEof,
    /// The output would exceed the caller's limit.
    OutputLimitExceeded {
        /// The limit that was given.
        limit: usize,
    },
    /// The stream is malformed.
    Corrupt(&'static str),
    /// The stream is valid but uses something this decoder does not handle.
    Unsupported(&'static str),
    /// A stored checksum disagrees with the data.
    ChecksumMismatch(&'static str),
}

impl fmt::Display for LzmaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnexpectedEof => f.write_str("compressed data ends unexpectedly"),
            Self::OutputLimitExceeded { limit } => {
                write!(f, "decompressed data exceeds the limit of {limit} bytes")
            }
            Self::Corrupt(what) => write!(f, "corrupt LZMA data: {what}"),
            Self::Unsupported(what) => write!(f, "unsupported: {what}"),
            Self::ChecksumMismatch(what) => write!(f, "{what} checksum mismatch"),
        }
    }
}

impl std::error::Error for LzmaError {}

type Result<T> = std::result::Result<T, LzmaError>;

/// Decompress a `.xz` file: one or more streams, each with LZMA2 blocks.
///
/// The CRC-32 and CRC-64 block checks are verified, "no check" is accepted,
/// and SHA-256 (or any other check type) is refused. The index and footer are
/// validated against the blocks that were read.
pub fn xz_decompress(data: &[u8], limit: usize) -> Result<Vec<u8>> {
    let mut out = Vec::new();
    let mut pos = 0usize;
    loop {
        pos = xz_stream(data, pos, &mut out, limit)?;
        // Stream padding: zero bytes, a multiple of four in all.
        let pad = data[pos..].iter().take_while(|&&b| b == 0).count();
        if !pad.is_multiple_of(4) {
            return Err(LzmaError::Corrupt(
                "stream padding is not a multiple of four",
            ));
        }
        pos += pad;
        if pos == data.len() {
            return Ok(out);
        }
    }
}

/// Decompress a legacy `.lzma` ("LZMA alone") file: a 13-byte header (the
/// properties byte, the dictionary size and the uncompressed size, which may
/// be unknown) followed by the range-coded data. Without a known size the data
/// must end with the end marker. Bytes after the data are ignored.
pub fn lzma_decompress(data: &[u8], limit: usize) -> Result<Vec<u8>> {
    if data.len() < 13 {
        return Err(LzmaError::UnexpectedEof);
    }
    let (lc, lp, pb) = split_props(data[0])?;
    let dict_size = u32::from_le_bytes([data[1], data[2], data[3], data[4]]).max(0x1000);
    let size = u64::from_le_bytes([
        data[5], data[6], data[7], data[8], data[9], data[10], data[11], data[12],
    ]);
    let known = size != u64::MAX;
    if known && size > limit as u64 {
        return Err(LzmaError::OutputLimitExceeded { limit });
    }
    let mut rc = RangeDecoder::new(&data[13..])?;
    let mut model = Model::new(lc, lp, pb);
    let mut out = Vec::new();
    let window = Window {
        start: 0,
        dict_size: u64::from(dict_size),
        limit,
    };
    let stop = if known {
        Stop::After(size as usize)
    } else {
        Stop::Marker
    };
    let marker = model.decode(&mut rc, &mut out, &window, stop)?;
    if known {
        if marker {
            return Err(LzmaError::Corrupt("end marker before the declared size"));
        }
    } else if rc.code != 0 {
        return Err(LzmaError::Corrupt("range coder not finished at end marker"));
    }
    Ok(out)
}

/// Decompress a raw LZMA2 stream (as stored inside `.xz`, `.7z` or VTK data):
/// chunks up to the end byte, with the given dictionary size from the
/// container's properties. Bytes after the end byte are ignored.
pub fn lzma2_decompress(data: &[u8], dict_size: u32, limit: usize) -> Result<Vec<u8>> {
    let mut out = Vec::new();
    lzma2_decode(data, u64::from(dict_size.max(0x1000)), &mut out, limit)?;
    Ok(out)
}

// ---------------------------------------------------------------------------
// Range decoder

struct RangeDecoder<'a> {
    data: &'a [u8],
    pos: usize,
    range: u32,
    code: u32,
    /// Set when the decoder wanted a byte past the end of the input (it reads
    /// zeros from then on, and the caller checks the flag every symbol).
    overrun: bool,
}

impl<'a> RangeDecoder<'a> {
    fn new(data: &'a [u8]) -> Result<Self> {
        if data.len() < 5 {
            return Err(LzmaError::UnexpectedEof);
        }
        if data[0] != 0 {
            return Err(LzmaError::Corrupt(
                "range coder must start with a zero byte",
            ));
        }
        Ok(Self {
            data,
            pos: 5,
            range: 0xFFFF_FFFF,
            code: u32::from_be_bytes([data[1], data[2], data[3], data[4]]),
            overrun: false,
        })
    }

    fn next_byte(&mut self) -> u8 {
        match self.data.get(self.pos) {
            Some(&b) => {
                self.pos += 1;
                b
            }
            None => {
                self.overrun = true;
                0
            }
        }
    }

    fn normalize(&mut self) {
        if self.range < 0x0100_0000 {
            self.range <<= 8;
            self.code = (self.code << 8) | u32::from(self.next_byte());
        }
    }

    fn bit(&mut self, prob: &mut u16) -> u32 {
        let bound = (self.range >> 11) * u32::from(*prob);
        if self.code < bound {
            *prob += (0x800 - *prob) >> 5;
            self.range = bound;
            self.normalize();
            0
        } else {
            *prob -= *prob >> 5;
            self.code -= bound;
            self.range -= bound;
            self.normalize();
            1
        }
    }

    /// `count` equiprobable bits, most significant first.
    fn direct(&mut self, count: u32) -> u32 {
        let mut result = 0u32;
        for _ in 0..count {
            self.range >>= 1;
            let bit = u32::from(self.code >= self.range);
            if bit == 1 {
                self.code -= self.range;
            }
            result = (result << 1) | bit;
            self.normalize();
        }
        result
    }

    /// A bit tree of `bits` levels, most significant bit first. `probs` holds
    /// `1 << bits` entries.
    fn tree(&mut self, probs: &mut [u16], bits: u32) -> u32 {
        let mut m = 1usize;
        for _ in 0..bits {
            m = (m << 1) | self.bit(&mut probs[m]) as usize;
        }
        (m - (1 << bits)) as u32
    }

    /// A bit tree read least significant bit first.
    fn reverse_tree(&mut self, probs: &mut [u16], bits: u32) -> u32 {
        let mut m = 1usize;
        let mut result = 0u32;
        for i in 0..bits {
            let bit = self.bit(&mut probs[m]);
            m = (m << 1) | bit as usize;
            result |= bit << i;
        }
        result
    }
}

// ---------------------------------------------------------------------------
// Probability model and symbol decoder

const PROB_INIT: u16 = 0x400;

struct LenModel {
    choice: u16,
    choice2: u16,
    low: [[u16; 8]; 16],
    mid: [[u16; 8]; 16],
    high: [u16; 256],
}

impl LenModel {
    fn new() -> Self {
        Self {
            choice: PROB_INIT,
            choice2: PROB_INIT,
            low: [[PROB_INIT; 8]; 16],
            mid: [[PROB_INIT; 8]; 16],
            high: [PROB_INIT; 256],
        }
    }

    /// A match length minus two, 0..=271.
    fn decode(&mut self, rc: &mut RangeDecoder<'_>, pos_state: usize) -> usize {
        if rc.bit(&mut self.choice) == 0 {
            rc.tree(&mut self.low[pos_state], 3) as usize
        } else if rc.bit(&mut self.choice2) == 0 {
            rc.tree(&mut self.mid[pos_state], 3) as usize + 8
        } else {
            rc.tree(&mut self.high, 8) as usize + 16
        }
    }
}

struct Model {
    lc: u32,
    lp: u32,
    pb: u32,
    literal: Vec<u16>,
    is_match: [u16; 192],
    is_rep: [u16; 12],
    is_rep_g0: [u16; 12],
    is_rep_g1: [u16; 12],
    is_rep_g2: [u16; 12],
    is_rep_0long: [u16; 192],
    pos_slot: [[u16; 64]; 4],
    pos_special: [u16; 115],
    align: [u16; 16],
    len: LenModel,
    rep_len: LenModel,
    state: usize,
    rep: [u32; 4],
}

/// Where the output may reach and how far back a match may look.
struct Window {
    /// Output position of the last dictionary reset.
    start: usize,
    dict_size: u64,
    limit: usize,
}

enum Stop {
    /// Decode exactly this many bytes.
    After(usize),
    /// Decode until the end marker.
    Marker,
}

fn split_props(byte: u8) -> Result<(u32, u32, u32)> {
    if byte >= 225 {
        return Err(LzmaError::Corrupt("invalid lc/lp/pb properties"));
    }
    let b = u32::from(byte);
    Ok((b % 9, (b / 9) % 5, b / 45))
}

impl Model {
    fn new(lc: u32, lp: u32, pb: u32) -> Self {
        Self {
            lc,
            lp,
            pb,
            literal: vec![PROB_INIT; 0x300usize << (lc + lp)],
            is_match: [PROB_INIT; 192],
            is_rep: [PROB_INIT; 12],
            is_rep_g0: [PROB_INIT; 12],
            is_rep_g1: [PROB_INIT; 12],
            is_rep_g2: [PROB_INIT; 12],
            is_rep_0long: [PROB_INIT; 192],
            pos_slot: [[PROB_INIT; 64]; 4],
            pos_special: [PROB_INIT; 115],
            align: [PROB_INIT; 16],
            len: LenModel::new(),
            rep_len: LenModel::new(),
            state: 0,
            rep: [0; 4],
        }
    }

    /// Decode symbols appending to `out`. Returns whether the end marker was
    /// read (`Stop::After` also stops, with `false`, on reaching its count).
    fn decode(
        &mut self,
        rc: &mut RangeDecoder<'_>,
        out: &mut Vec<u8>,
        window: &Window,
        stop: Stop,
    ) -> Result<bool> {
        let over = LzmaError::OutputLimitExceeded {
            limit: window.limit,
        };
        let target = match stop {
            Stop::After(n) => match out.len().checked_add(n) {
                Some(t) if t <= window.limit => Some(t),
                _ => return Err(over),
            },
            Stop::Marker => None,
        };
        let pb_mask = (1usize << self.pb) - 1;
        let lp_mask = (1usize << self.lp) - 1;
        loop {
            if rc.overrun {
                return Err(LzmaError::UnexpectedEof);
            }
            if let Some(t) = target
                && out.len() >= t
            {
                return Ok(false);
            }
            let pos = out.len() - window.start;
            let pos_state = pos & pb_mask;
            let state = self.state;

            if rc.bit(&mut self.is_match[(state << 4) + pos_state]) == 0 {
                if out.len() >= window.limit {
                    return Err(over);
                }
                let prev = if pos > 0 { out[out.len() - 1] } else { 0 };
                let lit_state = ((pos & lp_mask) << self.lc) + (usize::from(prev) >> (8 - self.lc));
                let probs = &mut self.literal[lit_state * 0x300..(lit_state + 1) * 0x300];
                let mut symbol = 1usize;
                if state >= 7 {
                    let back = self.rep[0] as usize;
                    if back >= pos {
                        return Err(LzmaError::Corrupt("match reaches before the dictionary"));
                    }
                    let mut match_byte = usize::from(out[out.len() - 1 - back]);
                    while symbol < 0x100 {
                        let match_bit = (match_byte >> 7) & 1;
                        match_byte <<= 1;
                        let bit = rc.bit(&mut probs[((1 + match_bit) << 8) + symbol]) as usize;
                        symbol = (symbol << 1) | bit;
                        if match_bit != bit {
                            break;
                        }
                    }
                }
                while symbol < 0x100 {
                    symbol = (symbol << 1) | rc.bit(&mut probs[symbol]) as usize;
                }
                out.push((symbol - 0x100) as u8);
                self.state = if state < 4 {
                    0
                } else if state < 10 {
                    state - 3
                } else {
                    state - 6
                };
                continue;
            }

            let len;
            if rc.bit(&mut self.is_rep[state]) == 1 {
                if rc.bit(&mut self.is_rep_g0[state]) == 0 {
                    if rc.bit(&mut self.is_rep_0long[(state << 4) + pos_state]) == 0 {
                        // Short rep: one byte from rep0.
                        self.state = if state < 7 { 9 } else { 11 };
                        self.copy_match(out, window, target, 1)?;
                        continue;
                    }
                } else {
                    let idx = if rc.bit(&mut self.is_rep_g1[state]) == 0 {
                        1
                    } else if rc.bit(&mut self.is_rep_g2[state]) == 0 {
                        2
                    } else {
                        3
                    };
                    let dist = self.rep[idx];
                    for i in (0..idx).rev() {
                        self.rep[i + 1] = self.rep[i];
                    }
                    self.rep[0] = dist;
                }
                len = self.rep_len.decode(rc, pos_state) + 2;
                self.state = if state < 7 { 8 } else { 11 };
            } else {
                self.rep[3] = self.rep[2];
                self.rep[2] = self.rep[1];
                self.rep[1] = self.rep[0];
                let l = self.len.decode(rc, pos_state);
                len = l + 2;
                self.state = if state < 7 { 7 } else { 10 };
                let dist = self.decode_distance(rc, l);
                self.rep[0] = dist;
                if dist == 0xFFFF_FFFF {
                    return if rc.overrun {
                        Err(LzmaError::UnexpectedEof)
                    } else {
                        Ok(true)
                    };
                }
            }
            self.copy_match(out, window, target, len)?;
        }
    }

    /// Copy `len` bytes from `rep[0] + 1` back.
    fn copy_match(
        &self,
        out: &mut Vec<u8>,
        window: &Window,
        target: Option<usize>,
        len: usize,
    ) -> Result<()> {
        let dist = u64::from(self.rep[0]) + 1;
        let avail = (out.len() - window.start) as u64;
        if dist > avail || dist > window.dict_size {
            return Err(LzmaError::Corrupt("match reaches before the dictionary"));
        }
        let end = out
            .len()
            .checked_add(len)
            .filter(|&e| e <= window.limit)
            .ok_or(LzmaError::OutputLimitExceeded {
                limit: window.limit,
            })?;
        if target.is_some_and(|t| end > t) {
            return Err(LzmaError::Corrupt("match runs past the end of its chunk"));
        }
        let dist = dist as usize;
        let from = out.len() - dist;
        if dist >= len {
            out.extend_from_within(from..from + len);
        } else {
            for i in 0..len {
                let b = out[from + i];
                out.push(b);
            }
        }
        Ok(())
    }

    /// The zero-based distance of a new match whose length minus two is `len`.
    fn decode_distance(&mut self, rc: &mut RangeDecoder<'_>, len: usize) -> u32 {
        let len_state = len.min(3);
        let slot = rc.tree(&mut self.pos_slot[len_state], 6);
        if slot < 4 {
            return slot;
        }
        let direct_bits = (slot >> 1) - 1;
        let base = (2 | (slot & 1)) << direct_bits;
        if slot < 14 {
            let offset = (base - slot) as usize;
            base + rc.reverse_tree(&mut self.pos_special[offset..], direct_bits)
        } else {
            let high = rc.direct(direct_bits - 4) << 4;
            base + high + rc.reverse_tree(&mut self.align, 4)
        }
    }
}

// ---------------------------------------------------------------------------
// LZMA2

/// Decode LZMA2 chunks from `data`, appending to `out`; returns the number of
/// input bytes used, including the end byte.
fn lzma2_decode(data: &[u8], dict_size: u64, out: &mut Vec<u8>, limit: usize) -> Result<usize> {
    let mut window = Window {
        start: out.len(),
        dict_size,
        limit,
    };
    let mut model: Option<Model> = None;
    let mut need_dict_reset = true;
    let mut need_props = true;
    let mut pos = 0usize;
    let take = |pos: &mut usize, n: usize| -> Result<&[u8]> {
        let end = pos.checked_add(n).ok_or(LzmaError::UnexpectedEof)?;
        let s = data.get(*pos..end).ok_or(LzmaError::UnexpectedEof)?;
        *pos = end;
        Ok(s)
    };
    loop {
        let control = take(&mut pos, 1)?[0];
        if control == 0 {
            return Ok(pos);
        }
        if control == 1 || control >= 0xE0 {
            window.start = out.len();
            need_dict_reset = false;
            need_props = true;
        } else if need_dict_reset {
            return Err(LzmaError::Corrupt("LZMA2 chunk before a dictionary reset"));
        }
        if control < 0x80 {
            if control > 2 {
                return Err(LzmaError::Corrupt("invalid LZMA2 control byte"));
            }
            let size = take(&mut pos, 2)?;
            let size = usize::from(u16::from_be_bytes([size[0], size[1]])) + 1;
            let bytes = take(&mut pos, size)?;
            if out.len() + size > limit {
                return Err(LzmaError::OutputLimitExceeded { limit });
            }
            out.extend_from_slice(bytes);
            continue;
        }
        let head = take(&mut pos, 4)?;
        let unpacked = ((usize::from(control & 0x1F) << 16)
            | usize::from(u16::from_be_bytes([head[0], head[1]])))
            + 1;
        let packed = usize::from(u16::from_be_bytes([head[2], head[3]])) + 1;
        if control >= 0xC0 {
            let (lc, lp, pb) = split_props(take(&mut pos, 1)?[0])?;
            if lc + lp > 4 {
                return Err(LzmaError::Corrupt("LZMA2 requires lc + lp <= 4"));
            }
            model = Some(Model::new(lc, lp, pb));
            need_props = false;
        } else if need_props {
            return Err(LzmaError::Corrupt("LZMA2 chunk without properties"));
        } else if control >= 0xA0
            && let Some(m) = &model
        {
            model = Some(Model::new(m.lc, m.lp, m.pb));
        }
        let Some(m) = model.as_mut() else {
            return Err(LzmaError::Corrupt("LZMA2 chunk without properties"));
        };
        let chunk = take(&mut pos, packed)?;
        let mut rc = RangeDecoder::new(chunk)?;
        if m.decode(&mut rc, out, &window, Stop::After(unpacked))? {
            return Err(LzmaError::Corrupt("end marker inside an LZMA2 chunk"));
        }
        if rc.overrun {
            return Err(LzmaError::UnexpectedEof);
        }
        if rc.pos != chunk.len() {
            return Err(LzmaError::Corrupt("LZMA2 chunk size mismatch"));
        }
    }
}

// ---------------------------------------------------------------------------
// .xz container

const XZ_MAGIC: [u8; 6] = [0xFD, b'7', b'z', b'X', b'Z', 0];

#[derive(Clone, Copy)]
enum Check {
    None,
    Crc32,
    Crc64,
}

impl Check {
    fn size(self) -> usize {
        match self {
            Self::None => 0,
            Self::Crc32 => 4,
            Self::Crc64 => 8,
        }
    }
}

fn le32(b: &[u8]) -> u32 {
    u32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

/// A variable-length integer: seven bits per byte, low group first, at most
/// nine bytes, and no redundant trailing zero group.
fn read_vli(data: &[u8], pos: &mut usize) -> Result<u64> {
    let mut value = 0u64;
    for i in 0..9 {
        let b = *data.get(*pos).ok_or(LzmaError::UnexpectedEof)?;
        *pos += 1;
        value |= u64::from(b & 0x7F) << (7 * i);
        if b & 0x80 == 0 {
            if b == 0 && i > 0 {
                return Err(LzmaError::Corrupt("non-minimal variable-length integer"));
            }
            return Ok(value);
        }
    }
    Err(LzmaError::Corrupt("variable-length integer is too long"))
}

fn dict_size_from_props(byte: u8) -> Result<u64> {
    match byte {
        40 => Ok(0xFFFF_FFFF),
        0..=39 => Ok((2 | u64::from(byte & 1)) << (byte / 2 + 11)),
        _ => Err(LzmaError::Corrupt("invalid LZMA2 dictionary size")),
    }
}

/// Decode one stream starting at `start`; returns the offset after it.
fn xz_stream(data: &[u8], start: usize, out: &mut Vec<u8>, limit: usize) -> Result<usize> {
    let header = data
        .get(start..start + 12)
        .ok_or(LzmaError::UnexpectedEof)?;
    if header[..6] != XZ_MAGIC {
        return Err(LzmaError::Corrupt("not an xz stream"));
    }
    let flags = [header[6], header[7]];
    if flags[0] != 0 || flags[1] & 0xF0 != 0 {
        return Err(LzmaError::Corrupt("reserved stream flags set"));
    }
    if crc32(&flags) != le32(&header[8..12]) {
        return Err(LzmaError::ChecksumMismatch("stream header"));
    }
    let check = match flags[1] {
        0 => Check::None,
        1 => Check::Crc32,
        4 => Check::Crc64,
        10 => return Err(LzmaError::Unsupported("SHA-256 check")),
        _ => return Err(LzmaError::Unsupported("unsupported check type")),
    };

    let mut pos = start + 12;
    let mut records: Vec<(u64, u64)> = Vec::new();
    while *data.get(pos).ok_or(LzmaError::UnexpectedEof)? != 0 {
        pos = xz_block(data, pos, check, out, limit, &mut records)?;
    }

    // Index.
    let index_start = pos;
    pos += 1;
    if read_vli(data, &mut pos)? != records.len() as u64 {
        return Err(LzmaError::Corrupt(
            "index record count disagrees with the blocks",
        ));
    }
    for &(unpadded, uncompressed) in &records {
        if read_vli(data, &mut pos)? != unpadded || read_vli(data, &mut pos)? != uncompressed {
            return Err(LzmaError::Corrupt("index record disagrees with its block"));
        }
    }
    while !(pos - index_start).is_multiple_of(4) {
        if data.get(pos) != Some(&0) {
            return Err(LzmaError::Corrupt("index padding must be zero"));
        }
        pos += 1;
    }
    let stored = data.get(pos..pos + 4).ok_or(LzmaError::UnexpectedEof)?;
    if crc32(&data[index_start..pos]) != le32(stored) {
        return Err(LzmaError::ChecksumMismatch("index"));
    }
    pos += 4;
    let index_size = (pos - index_start) as u64;

    // Footer.
    let footer = data.get(pos..pos + 12).ok_or(LzmaError::UnexpectedEof)?;
    if crc32(&footer[4..10]) != le32(&footer[..4]) {
        return Err(LzmaError::ChecksumMismatch("stream footer"));
    }
    if (u64::from(le32(&footer[4..8])) + 1) * 4 != index_size {
        return Err(LzmaError::Corrupt("footer's index size disagrees"));
    }
    if footer[8..10] != flags {
        return Err(LzmaError::Corrupt("footer flags differ from the header's"));
    }
    if &footer[10..12] != b"YZ" {
        return Err(LzmaError::Corrupt("bad footer magic"));
    }
    Ok(pos + 12)
}

/// Decode the block starting at `pos`; returns the offset after its check.
fn xz_block(
    data: &[u8],
    pos: usize,
    check: Check,
    out: &mut Vec<u8>,
    limit: usize,
    records: &mut Vec<(u64, u64)>,
) -> Result<usize> {
    let head_size = (usize::from(data[pos]) + 1) * 4;
    let head = data
        .get(pos..pos + head_size)
        .ok_or(LzmaError::UnexpectedEof)?;
    if crc32(&head[..head_size - 4]) != le32(&head[head_size - 4..]) {
        return Err(LzmaError::ChecksumMismatch("block header"));
    }
    let body = &head[..head_size - 4];
    let flags = body[1];
    if flags & 0x3C != 0 {
        return Err(LzmaError::Corrupt("reserved block flags set"));
    }
    if flags & 3 != 0 {
        return Err(LzmaError::Unsupported(
            "filter chain (only LZMA2 is handled)",
        ));
    }
    let mut q = 2usize;
    let packed_size = if flags & 0x40 != 0 {
        Some(read_vli(body, &mut q)?)
    } else {
        None
    };
    let unpacked_size = if flags & 0x80 != 0 {
        Some(read_vli(body, &mut q)?)
    } else {
        None
    };
    if read_vli(body, &mut q)? != 0x21 {
        return Err(LzmaError::Unsupported("filter (only LZMA2 is handled)"));
    }
    if read_vli(body, &mut q)? != 1 {
        return Err(LzmaError::Corrupt(
            "LZMA2 filter properties must be one byte",
        ));
    }
    let props = *body.get(q).ok_or(LzmaError::UnexpectedEof)?;
    q += 1;
    if body[q..].iter().any(|&b| b != 0) {
        return Err(LzmaError::Corrupt("block header padding must be zero"));
    }
    let dict_size = dict_size_from_props(props)?;

    let data_start = pos + head_size;
    let out_start = out.len();
    let used = lzma2_decode(&data[data_start..], dict_size, out, limit)?;
    let produced = (out.len() - out_start) as u64;
    if packed_size.is_some_and(|s| s != used as u64) {
        return Err(LzmaError::Corrupt("block compressed size disagrees"));
    }
    if unpacked_size.is_some_and(|s| s != produced) {
        return Err(LzmaError::Corrupt("block uncompressed size disagrees"));
    }

    let mut at = data_start + used;
    let padded = (at - pos).div_ceil(4) * 4;
    while at - pos < padded {
        if data.get(at) != Some(&0) {
            return Err(LzmaError::Corrupt("block padding must be zero"));
        }
        at += 1;
    }
    let stored = data
        .get(at..at + check.size())
        .ok_or(LzmaError::UnexpectedEof)?;
    let block = &out[out_start..];
    match check {
        Check::None => {}
        Check::Crc32 => {
            if crc32(block) != le32(stored) {
                return Err(LzmaError::ChecksumMismatch("block CRC-32"));
            }
        }
        Check::Crc64 => {
            let mut want = [0u8; 8];
            want.copy_from_slice(stored);
            if crc64(block) != u64::from_le_bytes(want) {
                return Err(LzmaError::ChecksumMismatch("block CRC-64"));
            }
        }
    }
    records.push(((head_size + used + check.size()) as u64, produced));
    Ok(at + check.size())
}

const CRC64_TABLE: [u64; 256] = {
    let mut table = [0u64; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u64;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 == 1 {
                (c >> 1) ^ 0xC96C_5795_D787_0F42
            } else {
                c >> 1
            };
            k += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
};

/// CRC-64/XZ: the ECMA-182 polynomial, reflected, all-ones initial value and
/// final xor.
fn crc64(data: &[u8]) -> u64 {
    let mut c = !0u64;
    for &b in data {
        c = CRC64_TABLE[((c ^ u64::from(b)) & 0xFF) as usize] ^ (c >> 8);
    }
    !c
}

#[cfg(test)]
mod tests;
