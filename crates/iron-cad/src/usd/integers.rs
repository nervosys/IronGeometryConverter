//! The integer coding of compressed integer sequences.
//!
//! Follows cadmpeg-codec-usd 0.6.12 `usdc/integers.rs` (spec section 9.4).
//! The code was modified: it reads from a [`Cursor`] over a slice, charges
//! the output to the read's [`Budget`] before allocating it, and checks the
//! count against what the compressed bytes can expand to.
//!
//! A sequence is coded as the differences between consecutive integers: the
//! most common difference, a 2-bit code per integer, and the integers that
//! are not the common difference in 1, 2, or 4 bytes (8-bit, 16-bit, or
//! 32-bit for 32-bit integers; 16-bit, 32-bit, or 64-bit for 64-bit
//! integers). The coded bytes are LZ4 compressed.

use super::cursor::{Budget, Cursor, filled, malformed};
use super::framing::{Size, expand};
use iron_core::{IronError, Result};

/// The width of the integers of a sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Width {
    Bits32,
    Bits64,
}

impl Width {
    pub(crate) const fn bytes(self) -> usize {
        match self {
            Self::Bits32 => 4,
            Self::Bits64 => 8,
        }
    }
}

fn overflow() -> IronError {
    malformed("a compressed integer sequence overflows its width")
}

/// `previous + delta` in the two's-complement arithmetic of `width`: the
/// coder takes differences modulo 2^32 or 2^64.
fn modular(previous: i64, delta: i64, width: Width) -> Option<i64> {
    let (modulus, half): (i128, i128) = match width {
        Width::Bits32 => (1 << 32, 1 << 31),
        Width::Bits64 => (1 << 64, 1 << 63),
    };
    let sum = i128::from(previous) + i128::from(delta);
    i64::try_from((sum + half).rem_euclid(modulus) - half).ok()
}

/// The largest coded size of `count` integers.
pub(crate) fn coded_size(count: usize, width: Width) -> Option<usize> {
    if count == 0 {
        return Some(0);
    }
    let codes = count.checked_mul(2)?.checked_add(7)? / 8;
    width
        .bytes()
        .checked_add(codes)?
        .checked_add(count.checked_mul(width.bytes())?)
}

/// Decodes `count` coded integers from `coded`, as signed values.
pub(crate) fn decode(
    coded: &[u8],
    count: usize,
    width: Width,
    budget: &Budget,
) -> Result<Vec<i64>> {
    if count == 0 {
        return Ok(Vec::new());
    }
    let mut cur = Cursor::new(coded);
    let common = match width {
        Width::Bits32 => i64::from(cur.i32()?),
        Width::Bits64 => cur.i64()?,
    };
    let codes_length = count
        .checked_mul(2)
        .and_then(|bits| bits.checked_add(7))
        .ok_or_else(overflow)?
        / 8;
    // The codes bound the count by the coded bytes.
    let codes = cur.take(codes_length)?;
    budget.charge(count, 8, "a compressed integer sequence")?;
    let mut out = filled(count, 0_i64)?;
    let mut previous = 0_i64;
    for (index, slot) in out.iter_mut().enumerate() {
        let code = (codes[index / 4] >> (2 * (index % 4))) & 3;
        let delta = match (code, width) {
            (0, _) => common,
            (1, Width::Bits32) => i64::from(cur.u8()?.cast_signed()),
            (2, Width::Bits32) | (1, Width::Bits64) => i64::from(cur.i16()?),
            (3, Width::Bits32) | (2, Width::Bits64) => i64::from(cur.i32()?),
            _ => cur.i64()?,
        };
        previous = modular(previous, delta, width).ok_or_else(overflow)?;
        *slot = previous;
    }
    Ok(out)
}

/// Reads a compressed integer sequence of `count` integers at the cursor: its
/// compressed size, then its LZ4-compressed coded bytes.
pub(crate) fn read(
    cur: &mut Cursor<'_>,
    count: usize,
    width: Width,
    budget: &Budget,
) -> Result<Vec<i64>> {
    let size = usize::try_from(cur.u64()?)
        .map_err(|_| malformed("a compressed integer size exceeds the address space"))?;
    let compressed = cur.take(size)?;
    if count == 0 {
        return Ok(Vec::new());
    }
    // Each integer takes two bits of the coded bytes, and the framing expands
    // a byte of input to at most 255.
    let reach = compressed.len().saturating_mul(255);
    if count / 4 > reach {
        return Err(malformed("a compressed integer count exceeds its bytes"));
    }
    let limit = coded_size(count, width).ok_or_else(overflow)?.min(reach);
    let coded = expand(compressed, Size::AtMost(limit))?;
    decode(&coded, count, width, budget)
}
