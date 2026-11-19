//! USD's chunked LZ4 framing over `iron_codec::lz4`.
//!
//! Follows cadmpeg-codec-usd 0.6.12 `usdc/compression.rs` (spec section 9.3).
//! The code was modified: the LZ4 block decoder is `iron-codec`'s, not a copy
//! of cadmpeg's. That decoder needs the exact size of a block's output, which
//! USD does not store (a reader gives the decoder a buffer and takes what
//! comes out), so [`block_len`] first walks the block's sequences to count
//! the bytes they yield, stopping at the caller's limit. The limit is what
//! bounds a decompression bomb: no block is expanded past it, whatever its
//! match lengths claim.
//!
//! Framing: a first byte of 0 means the rest is one block; otherwise it is
//! the number of chunks, each an `i32` length and a block.

use super::cursor::{Cursor, malformed};
use iron_core::{IronError, Result};

/// The most bytes one chunk of the framing yields (spec section 9.3).
const MAX_CHUNK_OUTPUT: usize = 0x7E00_0000;

fn corrupt(what: &str) -> IronError {
    malformed(format!("corrupt LZ4 block: {what}"))
}

/// An extended length: the nibble, plus the following bytes while they are
/// 255, plus the first below 255.
fn extended(data: &[u8], pos: &mut usize, nibble: usize) -> Result<usize> {
    let mut length = nibble;
    if nibble == 15 {
        loop {
            let byte = *data
                .get(*pos)
                .ok_or_else(|| corrupt("a length is cut off"))?;
            *pos += 1;
            length = length
                .checked_add(usize::from(byte))
                .ok_or_else(|| corrupt("a length overflows"))?;
            if byte != u8::MAX {
                break;
            }
        }
    }
    Ok(length)
}

/// The number of bytes `block` decodes to, refusing a block that would yield
/// more than `limit` or that is not well formed.
pub(crate) fn block_len(block: &[u8], limit: usize) -> Result<usize> {
    let mut pos = 0usize;
    let mut out = 0usize;
    while pos < block.len() {
        let token = block[pos];
        pos += 1;
        let literals = extended(block, &mut pos, usize::from(token >> 4))?;
        pos = pos
            .checked_add(literals)
            .filter(|end| *end <= block.len())
            .ok_or_else(|| corrupt("the literals run past the block"))?;
        out = out
            .checked_add(literals)
            .filter(|out| *out <= limit)
            .ok_or_else(|| corrupt("the output exceeds its limit"))?;
        if pos == block.len() {
            break;
        }
        let offset = block
            .get(pos..pos + 2)
            .map(|b| usize::from(u16::from_le_bytes([b[0], b[1]])))
            .ok_or_else(|| corrupt("an offset is cut off"))?;
        pos += 2;
        let length = extended(block, &mut pos, usize::from(token & 0x0F))?
            .checked_add(4)
            .ok_or_else(|| corrupt("a match length overflows"))?;
        if offset == 0 || offset > out {
            return Err(corrupt("a match refers before the block"));
        }
        out = out
            .checked_add(length)
            .filter(|out| *out <= limit)
            .ok_or_else(|| corrupt("the output exceeds its limit"))?;
    }
    Ok(out)
}

/// Decodes one block onto the end of `out`, which may grow by `limit`.
fn block_into(block: &[u8], out: &mut Vec<u8>, limit: usize) -> Result<()> {
    let size = block_len(block, limit)?;
    if size == 0 {
        return Ok(());
    }
    let bytes =
        iron_codec::lz4::lz4_block_decompress(block, size).map_err(|e| corrupt(&e.to_string()))?;
    out.try_reserve(bytes.len())
        .map_err(|_| corrupt("the output cannot be allocated"))?;
    out.extend_from_slice(&bytes);
    Ok(())
}

/// What a caller knows of an expansion's size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Size {
    /// The output is exactly this many bytes.
    Exact(usize),
    /// The output is at most this many bytes.
    AtMost(usize),
}

/// Expands the chunked framing in `input`.
pub(crate) fn expand(input: &[u8], size: Size) -> Result<Vec<u8>> {
    let (Size::Exact(limit) | Size::AtMost(limit)) = size;
    let mut out = Vec::new();
    let mut cur = Cursor::new(input);
    let chunks = cur.u8()?;
    if chunks == 0 {
        let rest = cur.take(cur.remaining())?;
        block_into(rest, &mut out, limit)?;
    } else {
        for _ in 0..chunks {
            let length =
                usize::try_from(cur.i32()?).map_err(|_| corrupt("a chunk size is negative"))?;
            let chunk = cur.take(length)?;
            let room = limit - out.len();
            block_into(chunk, &mut out, room.min(MAX_CHUNK_OUTPUT))?;
        }
    }
    if let Size::Exact(n) = size
        && out.len() != n
    {
        return Err(malformed(format!(
            "an LZ4 expansion yields {} bytes, not the declared {n}",
            out.len()
        )));
    }
    Ok(out)
}
