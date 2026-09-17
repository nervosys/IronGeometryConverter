//! The storage codec, which decodes bytes that came out of a file.
//!
//! Coverage said this was untouched: `codec.rs`, `chunk.rs` and `tile.rs` all
//! sat at **0%** under every reader target, and `container.rs` at 8.5%. The
//! reason is that a mutated IGX archive almost never gets past its manifest, so
//! nothing downstream of the header ever runs — and downstream of the header is
//! where the compressed payload is.
//!
//! That payload is as attacker-controlled as any header field. It arrives
//! through `IgxReader`, and these three entry points are what turn it back into
//! geometry:
//!
//! - `Compression::decode`, which for LZ4 takes the uncompressed size from a
//!   prefix *in the data*. Measured before writing this: decode time is flat
//!   from a 1 MB claim to a 4 GB one (30µs to 58µs), so it does not eagerly
//!   commit what the prefix claims. That is worth knowing rather than assuming,
//!   because the same shape — a size read from the input driving an allocation
//!   — is exactly findings 1 and 8.
//! - `decode_positions`, including the quantised encoding, whose bounding box
//!   travels with the chunk and is therefore also from the file. A degenerate
//!   or inverted box is the interesting input.
//! - `decode_indices`, which produces indices that later address a vertex
//!   array.
//!
//! As everywhere else here: an `Err` is a fine answer. Only failing to return
//! is a finding.

#![no_main]

use arbitrary::Arbitrary;
use iron_core::Aabb3;
use iron_store::codec::{Compression, IndexWidth, PositionEncoding};
use libfuzzer_sys::fuzz_target;

#[derive(Arbitrary, Debug, Clone, Copy)]
enum Op {
    DecompressNone,
    DecompressLz4,
    PositionsF64,
    PositionsF32,
    /// The box comes from the chunk, so it comes from the file. Six arbitrary
    /// `f64`s, which includes NaN, infinities, and a box whose minimum exceeds
    /// its maximum — all things a hostile archive can say.
    PositionsQuantized([f64; 6]),
    IndicesU16,
    IndicesU32,
}

fuzz_target!(|input: (Op, &[u8])| {
    let (op, data) = input;

    match op {
        Op::DecompressNone => {
            let _ = Compression::None.decode(data);
        }
        Op::DecompressLz4 => {
            let _ = Compression::Lz4.decode(data);
        }
        Op::PositionsF64 => {
            let _ = iron_store::codec::decode_positions(data, PositionEncoding::F64);
        }
        Op::PositionsF32 => {
            let _ = iron_store::codec::decode_positions(data, PositionEncoding::F32);
        }
        Op::PositionsQuantized(b) => {
            let bounds = Aabb3::new(
                iron_core::Vec3::new(b[0], b[1], b[2]),
                iron_core::Vec3::new(b[3], b[4], b[5]),
            );
            let _ = iron_store::codec::decode_positions(
                data,
                PositionEncoding::Quantized16 { bounds },
            );
        }
        Op::IndicesU16 => {
            let _ = iron_store::codec::decode_indices(data, IndexWidth::U16);
        }
        Op::IndicesU32 => {
            let _ = iron_store::codec::decode_indices(data, IndexWidth::U32);
        }
    }
});
