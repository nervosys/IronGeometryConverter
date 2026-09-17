//! How buffers become bytes.
//!
//! Three separable decisions, kept separable: how numbers are laid out, whether
//! they are quantised, and whether the result is compressed. Each is recorded in
//! the chunk's descriptor, so a reader never has to guess and a writer can
//! change its mind without breaking old files.

use iron_autodiff::Scalar;
use iron_core::{Aabb3, IronError, Result, Vec3};
use serde::{Deserialize, Serialize};

/// Whether and how a chunk's bytes are compressed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Compression {
    #[default]
    None,
    /// LZ4, chosen over a stronger codec because geometry chunks are read far
    /// more often than written and LZ4 decompresses at memory bandwidth. A
    /// format whose decode is slower than the disk it came from makes streaming
    /// worse, not better.
    Lz4,
}

/// The largest a single compressed block may claim to expand to.
///
/// Blocks here are chunks and tiles, not whole models — the point of the
/// container is that a model too large to hold is read a tile at a time. A tile
/// defaults to 8,192 faces, whose positions come to roughly 600 KB, so 256 MiB
/// is some four hundred times the largest block this engine writes.
///
/// It is a backstop against a hostile archive, not a tuning parameter. A
/// legitimate block that hits it means the writer changed, and that is worth a
/// failing test rather than a silently raised limit.
const MAX_DECOMPRESSED: usize = 256 * 1024 * 1024;

impl Compression {
    pub fn encode(self, bytes: &[u8]) -> Vec<u8> {
        match self {
            Self::None => bytes.to_vec(),
            Self::Lz4 => lz4_flex::compress_prepend_size(bytes),
        }
    }

    pub fn decode(self, bytes: &[u8]) -> Result<Vec<u8>> {
        match self {
            Self::None => Ok(bytes.to_vec()),
            Self::Lz4 => {
                // The uncompressed length is a four-byte prefix *inside the
                // data*, and `decompress_size_prepended` hands it straight to
                // `Vec::with_capacity`. That is the same shape as the parser
                // bombs in `format::reserve_for`: a size the file asserts about
                // itself, driving an allocation.
                //
                // Measured: an eight-byte archive payload requested
                // `malloc(3318351419)` — 3.3 GB. It was not obvious by
                // inspection, because on Windows the reservation is lazily
                // committed and so returns in microseconds; a hand probe timing
                // the call saw nothing. The fuzzer's allocator did.
                //
                // Bounded by an absolute ceiling rather than a compression
                // ratio. LZ4's worst-case expansion is far larger than the 255:1
                // often quoted — a short match sequence can copy tens of
                // kilobytes — so a ratio cheap enough to be safe would reject
                // legitimate data. An absolute cap needs no such argument.
                if bytes.len() >= 4 {
                    let declared =
                        u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]) as usize;
                    if declared > MAX_DECOMPRESSED {
                        return Err(IronError::internal(format!(
                            "compressed block declares {declared} bytes uncompressed, \
                             above the {MAX_DECOMPRESSED}-byte limit for one block"
                        )));
                    }
                }
                lz4_flex::decompress_size_prepended(bytes)
                    .map_err(|e| IronError::internal(format!("lz4 decode failed: {e}")))
            }
        }
    }

    /// Compress only if it actually helps.
    ///
    /// Already-compact data — quantised positions, packed normals — frequently
    /// grows under LZ4. Checking costs one compression pass on write and saves
    /// both space and a pointless decompression on every read.
    pub fn best_of(bytes: &[u8]) -> (Self, Vec<u8>) {
        let compressed = Self::Lz4.encode(bytes);
        if compressed.len() < bytes.len() {
            (Self::Lz4, compressed)
        } else {
            (Self::None, bytes.to_vec())
        }
    }
}

/// How position values are represented in a chunk.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PositionEncoding {
    /// Full double precision. The only encoding that survives a round trip
    /// exactly, and the default for anything that will be edited further.
    F64,
    /// Single precision. Adequate for rendering; not for CAD, where a part
    /// modelled far from the origin loses more precision than its tolerance
    /// allows.
    F32,
    /// Sixteen bits per axis, spread across a bounding box.
    ///
    /// The box travels with the chunk, so the mapping is invertible to within
    /// one quantum — `extent / 65535` per axis, which for a chunk of a large
    /// model is far finer than for the model as a whole. That is the reason
    /// quantisation is applied per chunk and not globally.
    ///
    /// **Not differentiable.** Rounding to a grid has a derivative of zero
    /// almost everywhere and is undefined on the boundaries, so a gradient taken
    /// through quantised positions is zero, not small. Quantised chunks are for
    /// storage and display of finished geometry; an optimisation reads
    /// [`PositionEncoding::F64`].
    Quantized16 { bounds: Aabb3<f64> },
}

impl PositionEncoding {
    pub fn name(self) -> &'static str {
        match self {
            Self::F64 => "f64",
            Self::F32 => "f32",
            Self::Quantized16 { .. } => "quantized16",
        }
    }

    /// Bytes per position.
    pub fn stride(self) -> usize {
        match self {
            Self::F64 => 24,
            Self::F32 => 12,
            Self::Quantized16 { .. } => 6,
        }
    }

    pub fn is_lossless(self) -> bool {
        matches!(self, Self::F64)
    }

    /// The largest error this encoding can introduce, in model units.
    ///
    /// Reported so a caller can compare it against the document's tolerance and
    /// decide, rather than discovering after the fact that a storage choice
    /// coarsened the model past what its own tolerance permits.
    pub fn max_error(self, bounds: &Aabb3<f64>) -> f64 {
        match self {
            Self::F64 => 0.0,
            Self::F32 => {
                // Relative, so it grows with distance from the origin.
                let magnitude = bounds
                    .max
                    .abs()
                    .max(bounds.min.abs())
                    .max_component();
                magnitude * f32::EPSILON as f64
            }
            Self::Quantized16 { bounds } => {
                bounds.extents().max_component() / u16::MAX as f64 * 0.5
            }
        }
    }
}

/// Encode positions.
pub fn encode_positions<S: Scalar>(positions: &[Vec3<S>], encoding: PositionEncoding) -> Vec<u8> {
    let mut out = Vec::with_capacity(positions.len() * encoding.stride());
    match encoding {
        PositionEncoding::F64 => {
            for p in positions {
                for c in 0..3 {
                    out.extend_from_slice(&p.c[c].value().to_le_bytes());
                }
            }
        }
        PositionEncoding::F32 => {
            for p in positions {
                for c in 0..3 {
                    out.extend_from_slice(&(p.c[c].value() as f32).to_le_bytes());
                }
            }
        }
        PositionEncoding::Quantized16 { bounds } => {
            let extents = bounds.extents();
            for p in positions {
                for c in 0..3 {
                    let span = extents.c[c];
                    let t = if span > 0.0 {
                        (p.c[c].value() - bounds.min.c[c]) / span
                    } else {
                        0.0
                    };
                    let q = (t.clamp(0.0, 1.0) * u16::MAX as f64).round() as u16;
                    out.extend_from_slice(&q.to_le_bytes());
                }
            }
        }
    }
    out
}

/// Decode positions written by [`encode_positions`].
pub fn decode_positions(bytes: &[u8], encoding: PositionEncoding) -> Result<Vec<Vec3<f64>>> {
    let stride = encoding.stride();
    if bytes.len() % stride != 0 {
        return Err(IronError::invalid_geometry(format!(
            "{} bytes is not a whole number of {} positions",
            bytes.len(),
            encoding.name()
        )));
    }

    let count = bytes.len() / stride;
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let chunk = &bytes[i * stride..(i + 1) * stride];
        let p = match encoding {
            PositionEncoding::F64 => Vec3::new(
                read_f64(chunk, 0),
                read_f64(chunk, 8),
                read_f64(chunk, 16),
            ),
            PositionEncoding::F32 => Vec3::new(
                read_f32(chunk, 0) as f64,
                read_f32(chunk, 4) as f64,
                read_f32(chunk, 8) as f64,
            ),
            PositionEncoding::Quantized16 { bounds } => {
                let extents = bounds.extents();
                let mut p = Vec3::zero();
                for c in 0..3 {
                    let q = u16::from_le_bytes([chunk[c * 2], chunk[c * 2 + 1]]);
                    let t = q as f64 / u16::MAX as f64;
                    p.c[c] = bounds.min.c[c] + t * extents.c[c];
                }
                p
            }
        };
        out.push(p);
    }
    Ok(out)
}

/// How wide the index values in a chunk are.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IndexWidth {
    U16,
    U32,
}

impl IndexWidth {
    /// The narrowest width that can address `vertex_count` vertices.
    ///
    /// Halving the index buffer matters more than it sounds: for a triangle mesh
    /// the indices are comparable in size to the positions, and most *chunks*
    /// are small even when the model is not — which is another reason chunking
    /// and encoding are decided together.
    pub fn for_count(vertex_count: usize) -> Self {
        if vertex_count <= u16::MAX as usize + 1 {
            Self::U16
        } else {
            Self::U32
        }
    }

    pub fn stride(self) -> usize {
        match self {
            Self::U16 => 2,
            Self::U32 => 4,
        }
    }
}

pub fn encode_indices(indices: &[u32], width: IndexWidth) -> Vec<u8> {
    let mut out = Vec::with_capacity(indices.len() * width.stride());
    match width {
        IndexWidth::U16 => {
            for i in indices {
                out.extend_from_slice(&(*i as u16).to_le_bytes());
            }
        }
        IndexWidth::U32 => {
            for i in indices {
                out.extend_from_slice(&i.to_le_bytes());
            }
        }
    }
    out
}

pub fn decode_indices(bytes: &[u8], width: IndexWidth) -> Result<Vec<u32>> {
    let stride = width.stride();
    if bytes.len() % stride != 0 {
        return Err(IronError::invalid_geometry(format!(
            "{} bytes is not a whole number of indices",
            bytes.len()
        )));
    }
    Ok(bytes
        .chunks_exact(stride)
        .map(|c| match width {
            IndexWidth::U16 => u16::from_le_bytes([c[0], c[1]]) as u32,
            IndexWidth::U32 => u32::from_le_bytes([c[0], c[1], c[2], c[3]]),
        })
        .collect())
}

fn read_f64(bytes: &[u8], at: usize) -> f64 {
    let mut b = [0u8; 8];
    b.copy_from_slice(&bytes[at..at + 8]);
    f64::from_le_bytes(b)
}

fn read_f32(bytes: &[u8], at: usize) -> f32 {
    let mut b = [0u8; 4];
    b.copy_from_slice(&bytes[at..at + 4]);
    f32::from_le_bytes(b)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An LZ4 block carries its uncompressed length in a four-byte prefix, and
    /// `decompress_size_prepended` passes that straight to `Vec::with_capacity`.
    /// A hostile archive therefore names the allocation.
    ///
    /// Measured by the `store_decode` fuzz target, from an **eight-byte** input:
    ///
    /// ```text
    /// ERROR: libFuzzer: out-of-memory (malloc(3318351419))
    /// ```
    ///
    /// 3.3 GB. Worth recording how it was missed: a hand-written probe timed
    /// this call against claims from 1 MB to 4 GB and saw 30µs to 58µs — flat —
    /// and concluded there was no allocation. There was. Windows reserves the
    /// pages without committing them, so the clock says nothing; only an
    /// allocator that counts the request sees it.
    #[test]
    fn a_block_claiming_more_than_the_limit_is_refused_before_allocating() {
        let mut bomb = 0xC5CA_063Bu32.to_le_bytes().to_vec();
        bomb.extend_from_slice(&[0x3b; 4]);

        let error = Compression::Lz4
            .decode(&bomb)
            .expect_err("an 8-byte block claiming 3.3 GB was accepted");
        let said = format!("{error}");
        assert!(said.contains("above the"), "{said}");
    }

    /// The limit must not reject what the engine itself writes, or it would be
    /// trading a denial of service for a broken container.
    #[test]
    fn an_ordinary_block_still_round_trips() {
        let payload: Vec<u8> = (0..100_000u32).map(|i| (i % 251) as u8).collect();
        let encoded = Compression::Lz4.encode(&payload);
        assert!(encoded.len() < payload.len(), "the sample should compress");
        assert_eq!(Compression::Lz4.decode(&encoded).unwrap(), payload);
    }

    /// A block right at the ceiling is allowed; one byte past it is not. Pinned
    /// because an off-by-one here is the difference between a backstop and a
    /// surprise.
    #[test]
    fn the_limit_is_a_ceiling_not_a_fence() {
        let at = (MAX_DECOMPRESSED as u32).to_le_bytes().to_vec();
        let over = (MAX_DECOMPRESSED as u32 + 1).to_le_bytes().to_vec();

        // Both are malformed streams, so both fail — but for different reasons,
        // and the reason is the whole point.
        let at_error = format!("{}", Compression::Lz4.decode(&at).unwrap_err());
        let over_error = format!("{}", Compression::Lz4.decode(&over).unwrap_err());

        assert!(!at_error.contains("above the"), "{at_error}");
        assert!(over_error.contains("above the"), "{over_error}");
    }

    fn sample() -> Vec<Vec3<f64>> {
        vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.5, -2.25, 3.125),
            Vec3::new(-10.0, 10.0, 0.5),
        ]
    }

    #[test]
    fn double_precision_round_trips_exactly() {
        let points = sample();
        let bytes = encode_positions(&points, PositionEncoding::F64);
        let back = decode_positions(&bytes, PositionEncoding::F64).unwrap();
        assert_eq!(back, points, "f64 storage must be bit-exact");
        assert!(PositionEncoding::F64.is_lossless());
    }

    #[test]
    fn quantization_stays_within_its_declared_error() {
        let points = sample();
        let bounds = Aabb3::from_points(points.iter().copied());
        let encoding = PositionEncoding::Quantized16 { bounds };

        let bytes = encode_positions(&points, encoding);
        assert_eq!(bytes.len(), points.len() * 6, "6 bytes per position");

        let back = decode_positions(&bytes, encoding).unwrap();
        let bound = encoding.max_error(&bounds);
        for (a, b) in points.iter().zip(&back) {
            let error = (*a - *b).abs().max_component();
            assert!(error <= bound, "error {error} exceeds the stated bound {bound}");
        }
    }

    #[test]
    fn a_flat_axis_quantizes_without_dividing_by_zero() {
        // A planar sketch has zero extent on one axis.
        let points = vec![Vec3::new(0.0, 0.0, 5.0), Vec3::new(1.0, 1.0, 5.0)];
        let bounds = Aabb3::from_points(points.iter().copied());
        let encoding = PositionEncoding::Quantized16 { bounds };
        let back = decode_positions(&encode_positions(&points, encoding), encoding).unwrap();
        assert!(back.iter().all(|p| p.is_finite()));
        assert!(back.iter().all(|p| (p.z() - 5.0).abs() < 1e-12));
    }

    #[test]
    fn a_chunks_quantization_is_finer_than_the_whole_models_would_be() {
        // The reason quantisation is per chunk: the same 16 bits spread over a
        // smaller box resolves proportionally more finely.
        let model = Aabb3::from_points([Vec3::<f64>::zero(), Vec3::splat(1000.0)]);
        let chunk = Aabb3::from_points([Vec3::<f64>::zero(), Vec3::splat(1.0)]);

        let coarse = PositionEncoding::Quantized16 { bounds: model }.max_error(&model);
        let fine = PositionEncoding::Quantized16 { bounds: chunk }.max_error(&chunk);
        assert!(fine * 1000.0 <= coarse * 1.001, "{fine} vs {coarse}");
    }

    #[test]
    fn index_width_is_chosen_to_fit_and_round_trips() {
        assert_eq!(IndexWidth::for_count(100), IndexWidth::U16);
        assert_eq!(IndexWidth::for_count(65536), IndexWidth::U16);
        assert_eq!(IndexWidth::for_count(65537), IndexWidth::U32);

        let indices = vec![0u32, 1, 65535, 7];
        let bytes = encode_indices(&indices, IndexWidth::U16);
        assert_eq!(bytes.len(), 8);
        assert_eq!(decode_indices(&bytes, IndexWidth::U16).unwrap(), indices);

        let wide = vec![0u32, 70_000, 4_000_000];
        let bytes = encode_indices(&wide, IndexWidth::U32);
        assert_eq!(decode_indices(&bytes, IndexWidth::U32).unwrap(), wide);
    }

    #[test]
    fn a_truncated_buffer_is_reported_rather_than_silently_shortened() {
        let bytes = vec![0u8; 13];
        assert!(decode_positions(&bytes, PositionEncoding::F32).is_err());
        assert!(decode_indices(&[0u8; 3], IndexWidth::U16).is_err());
    }

    #[test]
    fn compression_round_trips_and_is_skipped_when_it_would_not_help() {
        let compressible = vec![7u8; 4096];
        let (kind, bytes) = Compression::best_of(&compressible);
        assert_eq!(kind, Compression::Lz4);
        assert!(bytes.len() < compressible.len());
        assert_eq!(kind.decode(&bytes).unwrap(), compressible);

        // Incompressible input: pseudo-random bytes from a simple LCG.
        let mut state = 0x2545_F491_4F6C_DD1Du64;
        let noise: Vec<u8> = (0..4096)
            .map(|_| {
                state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                (state >> 33) as u8
            })
            .collect();
        let (kind, bytes) = Compression::best_of(&noise);
        assert_eq!(kind, Compression::None, "must not pay to make data bigger");
        assert_eq!(bytes, noise);
    }

    #[test]
    fn f32_error_grows_with_distance_from_the_origin() {
        // The reason CAD cannot store single precision: a part 10 km from the
        // origin loses more precision than its own tolerance.
        let near = Aabb3::from_points([Vec3::<f64>::zero(), Vec3::splat(1.0)]);
        let far = Aabb3::from_points([
            Vec3::<f64>::splat(10_000.0),
            Vec3::splat(10_001.0),
        ]);
        assert!(PositionEncoding::F32.max_error(&far) > PositionEncoding::F32.max_error(&near) * 1000.0);
        assert_eq!(PositionEncoding::F64.max_error(&far), 0.0);
    }
}
