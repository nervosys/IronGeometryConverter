//! The `.igx` container: a tiled model on disk, readable a tile at a time.
//!
//! ## Layout
//!
//! ```text
//! magic     8 bytes   "IRONGEOM"
//! version   4 bytes   little-endian u32
//! manifest  8 bytes   little-endian u64 length, then that many bytes of JSON
//! payload   ...       tile buffers, concatenated, addressed by the manifest
//! ```
//!
//! ## Why a manifest at the front and not a footer
//!
//! So that the file is useful before it has finished arriving. A reader that has
//! the first few kilobytes knows the model's bounds, its unit, how many tiles
//! there are and where each one sits in space — enough to decide which tiles to
//! fetch and in what order. A footer-indexed format has to be seekable, which
//! rules out reading one over a stream.
//!
//! The manifest is JSON rather than a packed binary header for a reason specific
//! to this engine's purpose: an agent inspecting an unfamiliar archive can read
//! it, and so can a person debugging a pipeline at three in the morning. It is a
//! few kilobytes against a payload measured in gigabytes.
//!
//! ## What "streaming" means here concretely
//!
//! [`IgxReader::read_tile`] decodes exactly one tile's buffers. Peak memory is
//! one tile, not one model, so a 200 GB scan can be processed on a laptop as
//! long as whatever consumes the tiles is itself incremental.

use crate::chunk::{ChunkId, ChunkStore};
use crate::codec::{
    Compression, IndexWidth, PositionEncoding, decode_indices, decode_positions, encode_indices,
    encode_positions,
};
use crate::tile::{Tile, TileSet};
use iron_core::{Aabb3, CoordinateFrame, IronError, Result, Vec3};
use iron_geom::Mesh;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs::File;
use std::io::{BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

/// The eight bytes that identify the format.
pub const MAGIC: &[u8; 8] = b"IRONGEOM";

/// The container version this build writes and can read.
pub const VERSION: u32 = 1;

/// Magic (8) + version (4) + manifest length (8), before the manifest itself.
const HEADER_LEN: u64 = 8 + 4 + 8;

/// Where one buffer lives in the payload, and how to decode it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BufferRef {
    /// Content hash of the *decoded* bytes.
    ///
    /// Of the decoded form rather than the stored form, so that the same buffer
    /// deduplicates whether or not a particular writer chose to compress it.
    pub id: ChunkId,
    pub offset: u64,
    /// Length as stored, after compression.
    pub length: u64,
    /// Length after decoding, for a reader that wants to allocate once.
    pub decoded_length: u64,
    pub compression: Compression,
}

/// One tile's entry in the manifest.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TileEntry {
    pub path: Vec<u8>,
    pub bounds: Aabb3<f64>,
    pub vertex_count: u64,
    pub face_count: u64,
    pub positions: BufferRef,
    pub position_encoding: PositionEncoding,
    pub indices: BufferRef,
    pub index_width: IndexWidth,
    /// Per-face corner counts, present only for tiles that are not pure
    /// triangles.
    pub face_sizes: Option<BufferRef>,
}

/// Everything a reader needs before touching the payload.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Manifest {
    pub version: u32,
    /// The units and axes every coordinate in the payload is expressed in.
    pub frame: CoordinateFrame,
    pub bounds: Aabb3<f64>,
    pub total_vertices: u64,
    pub total_faces: u64,
    pub tiles: Vec<TileEntry>,
    pub metadata: BTreeMap<String, String>,
}

impl Manifest {
    /// Tiles whose bounds intersect a query box, without reading any payload.
    pub fn tiles_intersecting(&self, query: &Aabb3<f64>) -> Vec<usize> {
        self.tiles
            .iter()
            .enumerate()
            .filter(|(_, t)| t.bounds.intersects(query))
            .map(|(i, _)| i)
            .collect()
    }

    /// Bytes that would have to be fetched to satisfy a query.
    ///
    /// Answerable from the header alone, which is what lets a client decide
    /// whether a request is worth making before making it.
    pub fn bytes_for(&self, tiles: &[usize]) -> u64 {
        tiles
            .iter()
            .filter_map(|i| self.tiles.get(*i))
            .map(|t| {
                t.positions.length
                    + t.indices.length
                    + t.face_sizes.as_ref().map_or(0, |f| f.length)
            })
            .sum()
    }
}

/// Options controlling how an archive is written.
#[derive(Debug, Clone, Copy)]
pub struct WriteOptions {
    /// How positions are stored. Defaults to lossless.
    pub position_encoding: Option<PositionEncoding>,
    /// Whether to compress buffers where it helps.
    pub compress: bool,
}

impl Default for WriteOptions {
    fn default() -> Self {
        Self {
            position_encoding: None,
            compress: true,
        }
    }
}

impl WriteOptions {
    /// Quantise each tile's positions to 16 bits within that tile's own bounds.
    ///
    /// Per tile, not per model — see [`PositionEncoding::Quantized16`] for why
    /// that is what makes the precision acceptable. Lossy, and refused for any
    /// pipeline that will differentiate through the result.
    pub fn quantized() -> Self {
        Self {
            // The per-tile bounds are not known until the tile is reached, so
            // this is a marker that is filled in per tile during the write.
            position_encoding: Some(PositionEncoding::Quantized16 {
                bounds: Aabb3::empty(),
            }),
            compress: true,
        }
    }
}

/// Writes a `.igx` archive.
pub struct IgxWriter {
    path: PathBuf,
    frame: CoordinateFrame,
    metadata: BTreeMap<String, String>,
    options: WriteOptions,
}

impl IgxWriter {
    pub fn new(path: impl Into<PathBuf>, frame: CoordinateFrame) -> Self {
        Self {
            path: path.into(),
            frame,
            metadata: BTreeMap::new(),
            options: WriteOptions::default(),
        }
    }

    pub fn with_options(mut self, options: WriteOptions) -> Self {
        self.options = options;
        self
    }

    pub fn with_metadata(mut self, key: impl Into<String>, value: impl Into<String>) -> Self {
        self.metadata.insert(key.into(), value.into());
        self
    }

    /// Write a tile set, optionally also publishing each buffer to a chunk
    /// store.
    ///
    /// The store is separate from the archive so an archive can be written for
    /// transport while the same buffers populate a local cache — with no second
    /// encode, since both take the same bytes.
    pub fn write(
        &self,
        tiles: &TileSet<f64>,
        store: Option<&dyn ChunkStore>,
    ) -> Result<Manifest> {
        // Encode everything first so the manifest can carry real offsets, which
        // is what lets it sit at the front of the file.
        let mut payload: Vec<u8> = Vec::new();
        let mut entries = Vec::with_capacity(tiles.len());

        for tile in &tiles.tiles {
            entries.push(self.encode_tile(tile, &mut payload, store)?);
        }

        let manifest = Manifest {
            version: VERSION,
            frame: self.frame,
            bounds: tiles.bounds,
            total_vertices: tiles.total_vertices() as u64,
            total_faces: tiles.total_faces() as u64,
            tiles: entries,
            metadata: self.metadata.clone(),
        };

        let json = serde_json::to_vec(&manifest)
            .map_err(|e| IronError::Json(format!("encoding manifest: {e}")))?;

        let file = File::create(&self.path)
            .map_err(|e| IronError::io("creating archive", &self.path, e))?;
        let mut out = BufWriter::new(file);
        let write = |out: &mut BufWriter<File>, bytes: &[u8]| -> Result<()> {
            out.write_all(bytes)
                .map_err(|e| IronError::io("writing archive", &self.path, e))
        };

        write(&mut out, MAGIC)?;
        write(&mut out, &VERSION.to_le_bytes())?;
        write(&mut out, &(json.len() as u64).to_le_bytes())?;
        write(&mut out, &json)?;
        write(&mut out, &payload)?;
        out.flush()
            .map_err(|e| IronError::io("flushing archive", &self.path, e))?;

        Ok(manifest)
    }

    fn encode_tile(
        &self,
        tile: &Tile<f64>,
        payload: &mut Vec<u8>,
        store: Option<&dyn ChunkStore>,
    ) -> Result<TileEntry> {
        let encoding = match self.options.position_encoding {
            // Fill in this tile's own bounds, which is the whole point of
            // quantising per tile.
            Some(PositionEncoding::Quantized16 { .. }) => PositionEncoding::Quantized16 {
                bounds: tile.bounds,
            },
            Some(other) => other,
            None => PositionEncoding::F64,
        };
        let width = IndexWidth::for_count(tile.mesh.num_vertices());

        let positions = self.append(
            payload,
            &encode_positions(&tile.mesh.positions, encoding),
            store,
        )?;
        let indices = self.append(payload, &encode_indices(&tile.mesh.indices, width), store)?;

        let face_sizes = if tile.mesh.is_triangulated() {
            None
        } else {
            let sizes: Vec<u32> = (0..tile.mesh.num_faces())
                .map(|f| tile.mesh.face(f).len() as u32)
                .collect();
            Some(self.append(payload, &encode_indices(&sizes, IndexWidth::U32), store)?)
        };

        Ok(TileEntry {
            path: tile.path.clone(),
            bounds: tile.bounds,
            vertex_count: tile.mesh.num_vertices() as u64,
            face_count: tile.mesh.num_faces() as u64,
            positions,
            position_encoding: encoding,
            indices,
            index_width: width,
            face_sizes,
        })
    }

    fn append(
        &self,
        payload: &mut Vec<u8>,
        decoded: &[u8],
        store: Option<&dyn ChunkStore>,
    ) -> Result<BufferRef> {
        let id = ChunkId::of(decoded);
        if let Some(store) = store {
            store.put(decoded)?;
        }

        let (compression, stored) = if self.options.compress {
            Compression::best_of(decoded)
        } else {
            (Compression::None, decoded.to_vec())
        };

        let offset = payload.len() as u64;
        payload.extend_from_slice(&stored);
        Ok(BufferRef {
            id,
            offset,
            length: stored.len() as u64,
            decoded_length: decoded.len() as u64,
            compression,
        })
    }
}

/// Reads a `.igx` archive, one tile at a time.
#[derive(Debug)]
pub struct IgxReader {
    file: File,
    path: PathBuf,
    manifest: Manifest,
    payload_start: u64,
}

impl IgxReader {
    /// Open an archive and read its manifest.
    ///
    /// Reads only the header, whatever the file's size.
    pub fn open(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref().to_path_buf();
        let mut file =
            File::open(&path).map_err(|e| IronError::io("opening archive", &path, e))?;

        let mut magic = [0u8; 8];
        file.read_exact(&mut magic)
            .map_err(|e| IronError::io("reading archive header", &path, e))?;
        if &magic != MAGIC {
            return Err(IronError::UnknownFormat {
                path: path.clone(),
                detail: "does not begin with the IRONGEOM magic bytes".into(),
            });
        }

        let mut buf4 = [0u8; 4];
        file.read_exact(&mut buf4)
            .map_err(|e| IronError::io("reading archive version", &path, e))?;
        let version = u32::from_le_bytes(buf4);
        if version > VERSION {
            return Err(IronError::Unsupported {
                format: format!("igx version {version}"),
                direction: "reading",
            });
        }

        let mut buf8 = [0u8; 8];
        file.read_exact(&mut buf8)
            .map_err(|e| IronError::io("reading manifest length", &path, e))?;
        let manifest_len = u64::from_le_bytes(buf8);

        // The same defect `format::reserve_for` exists for, in the one reader
        // that is not behind it: this length is eight attacker-controlled bytes
        // from the file, and `vec![0; n]` aborts rather than returning an error
        // when it cannot allocate. A twenty-six byte archive asked for 4.2
        // exabytes and took the process with it — found by the fuzz target in
        // `fuzz/`, not by reading, which is the argument for having one.
        //
        // The bound is the same idea: a manifest cannot be longer than the
        // bytes actually left in the file. It does not need to be tight, only
        // finite and derived from the input rather than from the file's
        // assertion about itself.
        let available = file
            .metadata()
            .map(|m| m.len().saturating_sub(HEADER_LEN))
            .unwrap_or(0);
        if manifest_len > available {
            return Err(IronError::parse(
                "igx",
                iron_core::Location::Byte(HEADER_LEN as usize),
                format!(
                    "manifest declares {manifest_len} bytes but only {available} remain in the file"
                ),
            ));
        }

        let mut json = vec![0u8; manifest_len as usize];
        file.read_exact(&mut json)
            .map_err(|e| IronError::io("reading manifest", &path, e))?;
        let manifest: Manifest = serde_json::from_slice(&json)
            .map_err(|e| IronError::Json(format!("decoding manifest: {e}")))?;

        let payload_start = HEADER_LEN + manifest_len;
        Ok(Self {
            file,
            path,
            manifest,
            payload_start,
        })
    }

    pub fn manifest(&self) -> &Manifest {
        &self.manifest
    }

    pub fn tile_count(&self) -> usize {
        self.manifest.tiles.len()
    }

    /// Read and decode one tile.
    pub fn read_tile(&mut self, index: usize) -> Result<Tile<f64>> {
        let entry = self
            .manifest
            .tiles
            .get(index)
            .ok_or_else(|| IronError::not_found("tile", index))?
            .clone();

        let positions = decode_positions(
            &self.read_buffer(&entry.positions)?,
            entry.position_encoding,
        )?;
        let indices = decode_indices(&self.read_buffer(&entry.indices)?, entry.index_width)?;

        let mut mesh = match &entry.face_sizes {
            None => Mesh::from_triangles(positions, indices),
            Some(reference) => {
                let sizes = decode_indices(&self.read_buffer(reference)?, IndexWidth::U32)?;
                Mesh::from_polygons(positions, indices, &sizes)
            }
        };
        mesh.name = format!("tile-{index}");

        // Cheap and worth it: a tile whose indices point past its own vertices
        // would otherwise panic in whatever consumes it, attributing the fault
        // to the consumer rather than to the file.
        mesh.validate()?;

        Ok(Tile {
            path: entry.path,
            bounds: entry.bounds,
            mesh,
        })
    }

    /// Read every tile lazily, in archive order.
    ///
    /// Peak memory is one tile. The iterator yields `Result` per tile so a
    /// single corrupt tile does not abort a long scan — the caller decides
    /// whether to skip it or stop.
    pub fn tiles(&mut self) -> impl Iterator<Item = Result<Tile<f64>>> + '_ {
        (0..self.tile_count()).map(|i| self.read_tile(i))
    }

    /// Read only the tiles intersecting a query box.
    pub fn read_region(&mut self, query: &Aabb3<f64>) -> Result<Vec<Tile<f64>>> {
        self.manifest
            .tiles_intersecting(query)
            .into_iter()
            .map(|i| self.read_tile(i))
            .collect()
    }

    /// Reassemble the whole model. Loads everything; prefer the streaming forms
    /// for anything large.
    pub fn read_all(&mut self) -> Result<Mesh<f64>> {
        let mut out = Mesh::new();
        for index in 0..self.tile_count() {
            out.append(&self.read_tile(index)?.mesh);
        }
        Ok(out)
    }

    fn read_buffer(&mut self, reference: &BufferRef) -> Result<Vec<u8>> {
        self.file
            .seek(SeekFrom::Start(self.payload_start + reference.offset))
            .map_err(|e| IronError::io("seeking in archive", &self.path, e))?;

        let mut stored = vec![0u8; reference.length as usize];
        self.file
            .read_exact(&mut stored)
            .map_err(|e| IronError::io("reading buffer", &self.path, e))?;

        let decoded = reference.compression.decode(&stored)?;
        if decoded.len() as u64 != reference.decoded_length {
            return Err(IronError::CorruptChunk {
                id: reference.id.short(),
                detail: format!(
                    "decoded to {} bytes, manifest says {}",
                    decoded.len(),
                    reference.decoded_length
                ),
            });
        }
        Ok(decoded)
    }

    /// Re-hash every buffer against the manifest.
    ///
    /// The archive-integrity pass: reads everything and reports the first
    /// buffer whose contents no longer match the name recorded for them.
    pub fn verify(&mut self) -> Result<()> {
        for index in 0..self.tile_count() {
            let entry = self.manifest.tiles[index].clone();
            for reference in [Some(&entry.positions), Some(&entry.indices), entry.face_sizes.as_ref()]
                .into_iter()
                .flatten()
            {
                let bytes = self.read_buffer(reference)?;
                let actual = ChunkId::of(&bytes);
                if actual != reference.id {
                    return Err(IronError::CorruptChunk {
                        id: reference.id.short(),
                        detail: format!("in tile {index}, contents hash to {}", actual.short()),
                    });
                }
            }
        }
        Ok(())
    }
}

/// Bounds covering a whole model, for a query that wants everything.
pub fn everywhere() -> Aabb3<f64> {
    Aabb3::new(
        Vec3::splat(f64::NEG_INFINITY),
        Vec3::splat(f64::INFINITY),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chunk::MemoryStore;
    use crate::tile;
    use iron_geom::primitives;

    fn temp_path(name: &str) -> PathBuf {
        std::env::temp_dir().join(format!("irongeom-{}-{}.igx", name, std::process::id()))
    }

    /// The manifest length is eight bytes read straight from the file, and
    /// `vec![0; n]` does not return an error when it cannot allocate — it calls
    /// `abort`, which `catch_unwind` cannot intercept, so the guard in
    /// `iron-ffi` that keeps a panic from crossing into C does not help. A host
    /// opening an untrusted archive simply vanished.
    ///
    /// This is the same defect `format::reserve_for` fixed in the text parsers,
    /// in the one reader that lives in `iron-store` and so was not behind it.
    ///
    /// The input is verbatim from `fuzz/fuzz_targets/read_detected.rs`, which
    /// found it in under three minutes. Measured before the fix:
    ///
    /// ```text
    /// AddressSanitizer: requested allocation size 0x3b00000000000000
    /// ```
    ///
    /// — 4.2 exabytes, from twenty-six bytes on disk.
    #[test]
    fn a_manifest_longer_than_the_file_is_refused_not_allocated() {
        let bomb: [u8; 26] = [
            73, 82, 79, 78, 71, 69, 79, 77, // IRONGEOM
            0, 0, 0, 0, // version 0
            0, 0, 0, 0, 0, 0, 0, 59, // manifest length: 0x3b00000000000000
            79, 78, 71, 69, 79, 77, // trailing bytes, six of them
        ];
        let path = temp_path("manifest-bomb");
        std::fs::write(&path, bomb).unwrap();

        let result = IgxReader::open(&path);
        let _ = std::fs::remove_file(&path);

        let error = result.err().expect("a 26-byte archive claiming 4.2 exabytes was accepted");
        let said = format!("{error}");
        assert!(said.contains("manifest declares"), "{said}");
        // Six bytes follow the twenty-byte header, and the message should say
        // so rather than only that something was wrong.
        assert!(said.contains('6'), "{said}");
    }

    fn sample_tiles() -> TileSet<f64> {
        let mesh = primitives::sphere_mesh::<f64>(2.0, 32, 16);
        tile::partition(&mesh, 64, 8).unwrap()
    }

    #[test]
    fn an_archive_round_trips_exactly() {
        let path = temp_path("roundtrip");
        let tiles = sample_tiles();

        IgxWriter::new(&path, CoordinateFrame::CAD_MM)
            .write(&tiles, None)
            .unwrap();

        let mut reader = IgxReader::open(&path).unwrap();
        assert_eq!(reader.manifest().frame, CoordinateFrame::CAD_MM);
        assert_eq!(reader.tile_count(), tiles.len());

        let back = reader.read_all().unwrap();
        let original = tiles.reassemble();
        assert_eq!(back.num_faces(), original.num_faces());
        assert_eq!(
            back.positions, original.positions,
            "lossless storage must be bit-exact"
        );
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn the_manifest_answers_spatial_questions_without_reading_the_payload() {
        let path = temp_path("query");
        let tiles = sample_tiles();
        IgxWriter::new(&path, CoordinateFrame::GLTF)
            .write(&tiles, None)
            .unwrap();

        let mut reader = IgxReader::open(&path).unwrap();
        // The +x cap of a sphere of radius 2.
        let region = Aabb3::new(Vec3::new(1.5, -2.5, -2.5), Vec3::new(2.5, 2.5, 2.5));

        let selected = reader.manifest().tiles_intersecting(&region);
        assert!(!selected.is_empty());
        assert!(selected.len() < reader.tile_count());

        let bytes = reader.manifest().bytes_for(&selected);
        let everything = reader
            .manifest()
            .bytes_for(&(0..reader.tile_count()).collect::<Vec<_>>());
        assert!(bytes < everything, "a partial query must cost less");

        let got = reader.read_region(&region).unwrap();
        assert_eq!(got.len(), selected.len());
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn tiles_stream_one_at_a_time() {
        let path = temp_path("stream");
        let tiles = sample_tiles();
        IgxWriter::new(&path, CoordinateFrame::GLTF)
            .write(&tiles, None)
            .unwrap();

        let mut reader = IgxReader::open(&path).unwrap();
        let expected = reader.manifest().total_faces;

        // Accumulate a statistic without ever holding the whole model.
        let mut faces = 0u64;
        let mut area = 0.0;
        for tile in reader.tiles() {
            let tile = tile.unwrap();
            faces += tile.mesh.num_faces() as u64;
            area += tile.mesh.surface_area();
        }
        assert_eq!(faces, expected);
        assert!(area > 0.0);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn quantized_storage_is_smaller_and_within_its_error_bound() {
        let lossless = temp_path("lossless");
        let lossy = temp_path("lossy");
        let tiles = sample_tiles();

        IgxWriter::new(&lossless, CoordinateFrame::GLTF)
            .write(&tiles, None)
            .unwrap();
        IgxWriter::new(&lossy, CoordinateFrame::GLTF)
            .with_options(WriteOptions::quantized())
            .write(&tiles, None)
            .unwrap();

        let big = std::fs::metadata(&lossless).unwrap().len();
        let small = std::fs::metadata(&lossy).unwrap().len();
        assert!(small < big, "{small} should be under {big}");

        let mut reader = IgxReader::open(&lossy).unwrap();
        let tile = reader.read_tile(0).unwrap();
        let source = &tiles.tiles[0];
        let bound = reader.manifest().tiles[0]
            .position_encoding
            .max_error(&source.bounds);
        for (a, b) in source.mesh.positions.iter().zip(&tile.mesh.positions) {
            assert!((*a - *b).abs().max_component() <= bound);
        }
        let _ = std::fs::remove_file(&lossless);
        let _ = std::fs::remove_file(&lossy);
    }

    #[test]
    fn a_written_archive_verifies() {
        let path = temp_path("verify");
        IgxWriter::new(&path, CoordinateFrame::GLTF)
            .write(&sample_tiles(), None)
            .unwrap();
        IgxReader::open(&path).unwrap().verify().unwrap();
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn a_corrupted_payload_is_detected() {
        let path = temp_path("corrupt");
        IgxWriter::new(&path, CoordinateFrame::GLTF)
            .with_options(WriteOptions {
                compress: false,
                ..Default::default()
            })
            .write(&sample_tiles(), None)
            .unwrap();

        // Flip a byte deep in the payload.
        let mut bytes = std::fs::read(&path).unwrap();
        let target = bytes.len() - 32;
        bytes[target] ^= 0xFF;
        std::fs::write(&path, &bytes).unwrap();

        let err = IgxReader::open(&path).unwrap().verify().unwrap_err();
        assert_eq!(err.kind(), "corrupt_chunk");
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn a_file_that_is_not_an_archive_is_rejected_by_name() {
        let path = temp_path("bogus");
        std::fs::write(&path, b"this is an OBJ file, honestly").unwrap();
        let err = IgxReader::open(&path).unwrap_err();
        assert_eq!(err.kind(), "unknown_format");
        assert!(err.to_string().contains("magic"), "{err}");
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn writing_also_populates_a_chunk_store_when_asked() {
        let path = temp_path("store");
        let store = MemoryStore::new();
        let tiles = sample_tiles();

        let manifest = IgxWriter::new(&path, CoordinateFrame::GLTF)
            .write(&tiles, Some(&store))
            .unwrap();

        assert!(store.len().unwrap() > 0);
        // Every buffer the manifest names is retrievable from the store by the
        // same id, which is what makes archive and cache interchangeable.
        for entry in &manifest.tiles {
            assert!(store.contains(entry.positions.id).unwrap());
            assert!(store.get_verified(entry.indices.id).unwrap().is_some());
        }
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn quad_tiles_keep_their_face_sizes() {
        let path = temp_path("quads");
        let quads = primitives::box_quads::<f64>(Vec3::splat(1.0));
        let tiles = tile::partition(&quads, 2, 4).unwrap();

        IgxWriter::new(&path, CoordinateFrame::GLTF)
            .write(&tiles, None)
            .unwrap();

        let mut reader = IgxReader::open(&path).unwrap();
        let back = reader.read_all().unwrap();
        assert!(!back.is_triangulated(), "quads must survive the round trip");
        assert_eq!(back.num_faces(), 6);
        let _ = std::fs::remove_file(&path);
    }
}
