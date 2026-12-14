//! LZ4 block decoding. Decode-only.
//!
//! Written from the LZ4 block format specification (`lz4_Block_format.md`,
//! the lz4 project's documentation), not ported from any implementation, so
//! no third-party notice is owed. A block is a series of sequences: a token
//! (high nibble literal length, low nibble match length minus four, each
//! extended by 255-valued bytes when the nibble is 15), the literals, and, for
//! every sequence but the last, a two-byte little-endian offset and the match.
//! The last sequence holds literals only.
//!
//! This is the raw block format, with no frame header and no size field, so
//! the caller supplies the exact uncompressed size (VTK's `.vtu`/`.vtp`
//! `vtkLZ4DataCompressor` blocks record it in their block table). The
//! encoder's end-of-block restrictions (the last five bytes are literals, the
//! last match starts at least twelve bytes before the end) bind encoders, not
//! decoders, and are not enforced. Malformed or truncated input is an
//! [`Lz4Error`], never a panic, and the output never exceeds the given size.

use std::fmt;

/// Why a block could not be decoded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Lz4Error {
    /// The input ended inside a sequence, or before the last sequence.
    UnexpectedEof,
    /// A match offset of zero, or one reaching before the start of the output.
    InvalidOffset,
    /// The block would decode to more than the stated size.
    OutputOverrun,
    /// The block ended having decoded fewer bytes than the stated size.
    SizeMismatch {
        /// The size that was expected.
        expected: usize,
        /// The size the block decoded to.
        actual: usize,
    },
}

impl fmt::Display for Lz4Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnexpectedEof => f.write_str("LZ4 block ends unexpectedly"),
            Self::InvalidOffset => f.write_str("LZ4 match offset is invalid"),
            Self::OutputOverrun => f.write_str("LZ4 block decodes to more than its stated size"),
            Self::SizeMismatch { expected, actual } => write!(
                f,
                "LZ4 block decoded to {actual} bytes, expected {expected}"
            ),
        }
    }
}

impl std::error::Error for Lz4Error {}

/// A length nibble extended by 255-valued continuation bytes.
fn extended_length(data: &[u8], pos: &mut usize, nibble: usize) -> Result<usize, Lz4Error> {
    let mut len = nibble;
    if nibble == 15 {
        loop {
            let b = *data.get(*pos).ok_or(Lz4Error::UnexpectedEof)?;
            *pos += 1;
            len = len
                .checked_add(usize::from(b))
                .ok_or(Lz4Error::OutputOverrun)?;
            if b != 255 {
                break;
            }
        }
    }
    Ok(len)
}

/// Decompress one LZ4 block that must decode to exactly `uncompressed_size`
/// bytes.
pub fn lz4_block_decompress(data: &[u8], uncompressed_size: usize) -> Result<Vec<u8>, Lz4Error> {
    // LZ4 cannot expand more than 255 to 1, so a lying size allocates no more
    // than the input could produce.
    let mut out = Vec::with_capacity(uncompressed_size.min(data.len().saturating_mul(255)));
    let mut pos = 0usize;
    loop {
        let token = *data.get(pos).ok_or(Lz4Error::UnexpectedEof)?;
        pos += 1;

        let literals = extended_length(data, &mut pos, usize::from(token >> 4))?;
        let end = pos.checked_add(literals).ok_or(Lz4Error::UnexpectedEof)?;
        let bytes = data.get(pos..end).ok_or(Lz4Error::UnexpectedEof)?;
        if literals > uncompressed_size - out.len() {
            return Err(Lz4Error::OutputOverrun);
        }
        out.extend_from_slice(bytes);
        pos = end;

        if pos == data.len() {
            // The last sequence has literals only.
            return if out.len() == uncompressed_size {
                Ok(out)
            } else {
                Err(Lz4Error::SizeMismatch {
                    expected: uncompressed_size,
                    actual: out.len(),
                })
            };
        }

        let offset = data.get(pos..pos + 2).ok_or(Lz4Error::UnexpectedEof)?;
        let offset = usize::from(u16::from_le_bytes([offset[0], offset[1]]));
        pos += 2;
        if offset == 0 || offset > out.len() {
            return Err(Lz4Error::InvalidOffset);
        }
        let len = extended_length(data, &mut pos, usize::from(token & 15))?
            .checked_add(4)
            .ok_or(Lz4Error::OutputOverrun)?;
        if len > uncompressed_size - out.len() {
            return Err(Lz4Error::OutputOverrun);
        }
        let from = out.len() - offset;
        if offset >= len {
            out.extend_from_within(from..from + len);
        } else {
            // Overlapping: the match repeats its own output.
            for i in 0..len {
                let b = out[from + i];
                out.push(b);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn literals_only_block() {
        // Token: 5 literals, no match.
        let block = [0x50, b'h', b'e', b'l', b'l', b'o'];
        assert_eq!(lz4_block_decompress(&block, 5).unwrap(), b"hello");
        // Empty output is a single zero token.
        assert_eq!(lz4_block_decompress(&[0], 0).unwrap(), b"");
    }

    #[test]
    fn long_literal_run_uses_extension_bytes() {
        // 15 + 255 + 10 = 280 literals.
        let mut block = vec![0xF0, 255, 10];
        block.extend((0..280).map(|i| (i % 251) as u8));
        let out = lz4_block_decompress(&block, 280).unwrap();
        assert_eq!(out.len(), 280);
        assert_eq!(out[279], (279 % 251) as u8);
    }

    #[test]
    fn overlapping_match_repeats_the_output() {
        // "ab" then a match of offset 2, length 4+2 = 6, then 5 last literals.
        let mut block = vec![0x22, b'a', b'b', 2, 0];
        block.push(0x50);
        block.extend_from_slice(b"cdefg");
        assert_eq!(
            lz4_block_decompress(&block, 13).unwrap(),
            b"abababab"
                .iter()
                .chain(b"cdefg")
                .copied()
                .collect::<Vec<u8>>()
        );
    }

    #[test]
    fn offset_one_runs_a_byte() {
        // "x", match offset 1 length 4+11 = 15 via extension (nibble 15, +0),
        // last literals "end!!".
        let mut block = vec![0x1F, b'x', 1, 0, 0];
        block.push(0x50);
        block.extend_from_slice(b"end!!");
        let out = lz4_block_decompress(&block, 1 + 19 + 5).unwrap();
        assert_eq!(&out[..20], &[b'x'; 20][..]);
        assert_eq!(&out[20..], b"end!!");
    }

    #[test]
    fn the_last_sequence_must_be_literals_only() {
        // A match with nothing after it.
        let block = [0x10, b'a', 1, 0];
        assert_eq!(
            lz4_block_decompress(&block, 5).unwrap_err(),
            Lz4Error::UnexpectedEof
        );
    }

    #[test]
    fn size_must_be_exact() {
        let block = [0x30, 1, 2, 3];
        assert_eq!(
            lz4_block_decompress(&block, 4).unwrap_err(),
            Lz4Error::SizeMismatch {
                expected: 4,
                actual: 3
            }
        );
        assert_eq!(
            lz4_block_decompress(&block, 2).unwrap_err(),
            Lz4Error::OutputOverrun
        );
        // A match that runs past the stated size.
        let block = [0x12, b'a', b'b', 2, 0, 0x00];
        assert!(lz4_block_decompress(&block, 4).is_err());
    }

    #[test]
    fn bad_offsets_are_refused() {
        assert_eq!(
            lz4_block_decompress(&[0x10, b'a', 0, 0, 0], 9).unwrap_err(),
            Lz4Error::InvalidOffset
        );
        assert_eq!(
            lz4_block_decompress(&[0x10, b'a', 2, 0, 0], 9).unwrap_err(),
            Lz4Error::InvalidOffset
        );
    }

    #[test]
    fn a_lying_size_does_not_allocate() {
        let block = [0x30, 1, 2, 3];
        assert!(lz4_block_decompress(&block, usize::MAX).is_err());
        // Huge extension chain: counts overflow safely.
        let mut block = vec![0xF0];
        block.extend(std::iter::repeat_n(255u8, 1000));
        assert!(lz4_block_decompress(&block, 100).is_err());
    }

    #[test]
    fn truncations_and_flips_never_panic() {
        let mut block = vec![0x22, b'a', b'b', 2, 0, 0x50];
        block.extend_from_slice(b"cdefg");
        let good = lz4_block_decompress(&block, 13).unwrap();
        assert_eq!(good.len(), 13);
        for n in 0..block.len() {
            let _ = lz4_block_decompress(&block[..n], 13);
        }
        for i in 0..block.len() {
            for mask in [0x01u8, 0x10, 0x80, 0xFF] {
                let mut bad = block.clone();
                bad[i] ^= mask;
                for size in [0, 5, 13, 14, 1000] {
                    let _ = lz4_block_decompress(&bad, size);
                }
            }
        }
    }
}
