// Every unsafe block in IronGeometryConverter lives in `iron-ffi`, where the C ABI
// requires it. This makes that confinement a compiler guarantee rather than an
// observation that holds until someone adds a block here.
#![forbid(unsafe_code)]

//! # iron-store
//!
//! Where geometry lives when it is too large to hold, and how it moves.
//!
//! ## The three ideas
//!
//! - [`chunk`] — buffers are named by the hash of their contents, which gives
//!   deduplication, integrity checking and safe caching without any of them
//!   being a feature anyone had to build.
//! - [`tile`] — a model is split into *self-contained* pieces, so one piece can
//!   be used with nothing else resident. Splitting a vertex buffer into blocks
//!   would not achieve that; splitting by position does.
//! - [`container`] — the `.igx` archive puts the index at the front, so a reader
//!   knows what a model contains, and where each part of it is in space, before
//!   fetching any of it.
//!
//! Together these are what let the engine sit in front of a 200 GB scan and a
//! 4 KB bracket with the same API.
//!
//! ## Example
//!
//! ```no_run
//! use iron_core::{Aabb3, CoordinateFrame, Vec3};
//! use iron_geom::primitives;
//! use iron_store::{IgxReader, IgxWriter, tile};
//!
//! let mesh = primitives::sphere_mesh::<f64>(1.0, 64, 32);
//! let tiles = tile::partition(&mesh, 512, 8)?;
//! IgxWriter::new("sphere.igx", CoordinateFrame::GLTF).write(&tiles, None)?;
//!
//! // Later, elsewhere: fetch only the part of the model that is wanted.
//! let mut reader = IgxReader::open("sphere.igx")?;
//! let cap = Aabb3::new(Vec3::new(0.5, -1.0, -1.0), Vec3::splat(1.0));
//! let nearby = reader.read_region(&cap)?;
//! assert!(nearby.len() < reader.tile_count());
//! # Ok::<(), iron_core::IronError>(())
//! ```

pub mod chunk;
pub mod codec;
pub mod container;
pub mod tile;

pub use chunk::{ChunkId, ChunkStore, FsStore, MemoryStore};
pub use codec::{Compression, IndexWidth, PositionEncoding};
pub use container::{IgxReader, IgxWriter, Manifest, TileEntry, WriteOptions};
pub use tile::{Tile, TileSet, partition};
