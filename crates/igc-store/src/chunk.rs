//! Content-addressed chunks.
//!
//! ## Why content addressing
//!
//! Three properties fall out of naming a block of bytes by its own hash, and all
//! three are things this engine needs anyway.
//!
//! **Deduplication is automatic.** An assembly with a thousand identical bolts
//! stores one vertex buffer. A version history of a model that changed one face
//! stores one changed chunk, not a second copy of the model. Neither needs a
//! diffing algorithm — the hashes simply collide.
//!
//! **Integrity is checkable for free.** A chunk read back either hashes to its
//! own name or it does not. Silent bit-rot in a 200 GB scan archive is otherwise
//! undetectable until something downstream produces a wrong answer.
//!
//! **Caching is trivially correct.** A chunk is immutable, so there is no
//! invalidation problem: a cached chunk can never be stale, and two processes
//! can share a store with no coordination.
//!
//! The cost is that editing is copy-on-write, which for geometry — where edits
//! rewrite whole buffers anyway — costs nothing that was not already being paid.

use igc_core::{IronError, Result};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fmt;
use std::path::{Path, PathBuf};

/// The BLAKE3 hash of a chunk's contents, which is also its name.
///
/// BLAKE3 rather than SHA-256 because it is several times faster on the large
/// buffers this stores, and hashing is on the critical path of every write.
/// 256 bits because a collision must be impossible in practice: two different
/// vertex buffers sharing a name would silently substitute one model for
/// another.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(transparent)]
pub struct ChunkId(pub [u8; 32]);

impl ChunkId {
    /// The name a block of bytes has.
    pub fn of(bytes: &[u8]) -> Self {
        Self(*blake3::hash(bytes).as_bytes())
    }

    pub fn to_hex(self) -> String {
        self.0.iter().map(|b| format!("{b:02x}")).collect()
    }

    pub fn from_hex(s: &str) -> Result<Self> {
        if s.len() != 64 {
            return Err(IronError::invalid_parameter(
                "chunk id",
                format!("expected 64 hex characters, got {}", s.len()),
            ));
        }
        let mut out = [0u8; 32];
        for (i, byte) in out.iter_mut().enumerate() {
            *byte = u8::from_str_radix(&s[i * 2..i * 2 + 2], 16).map_err(|_| {
                IronError::invalid_parameter("chunk id", "contains a non-hex character")
            })?;
        }
        Ok(Self(out))
    }

    /// The first bytes, for logs and directory sharding.
    pub fn short(self) -> String {
        self.to_hex()[..12].to_string()
    }
}

impl fmt::Display for ChunkId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.to_hex())
    }
}

/// Somewhere chunks can be put and got.
///
/// Object-safe, so a document can hold a `Box<dyn ChunkStore>` and be backed by
/// memory in a test, the filesystem in a session, and — with no change above —
/// an object store or a content-addressed cache in a pipeline.
pub trait ChunkStore: Send + Sync {
    /// Store `bytes` and return its name. Storing the same bytes twice is a
    /// no-op that returns the same name.
    fn put(&self, bytes: &[u8]) -> Result<ChunkId>;

    /// Retrieve a chunk, or `None` if this store does not have it.
    fn get(&self, id: ChunkId) -> Result<Option<Vec<u8>>>;

    fn contains(&self, id: ChunkId) -> Result<bool> {
        Ok(self.get(id)?.is_some())
    }

    /// Retrieve and verify that the contents still hash to the name.
    ///
    /// The separate, more expensive method rather than the default, because
    /// re-hashing every read would double the cost of streaming a large model
    /// and the integrity check is most useful at defined points — on import,
    /// on archive, on a suspicion — rather than continuously.
    fn get_verified(&self, id: ChunkId) -> Result<Option<Vec<u8>>> {
        let Some(bytes) = self.get(id)? else {
            return Ok(None);
        };
        let actual = ChunkId::of(&bytes);
        if actual != id {
            return Err(IronError::CorruptChunk {
                id: id.short(),
                detail: format!("contents hash to {} instead", actual.short()),
            });
        }
        Ok(Some(bytes))
    }

    /// How many chunks are held, if the store can say cheaply.
    ///
    /// `None` rather than zero for a store that cannot answer without a scan —
    /// an object store, say. "I do not know" and "nothing" are different
    /// answers, and conflating them would make an emptiness check silently
    /// wrong for exactly the stores large enough to care.
    fn len(&self) -> Option<usize> {
        None
    }

    /// Whether the store is known to be empty.
    ///
    /// `None` when the store cannot say cheaply, for the reason above.
    fn is_empty(&self) -> Option<bool> {
        Some(self.len()? == 0)
    }
}

/// An in-memory store.
///
/// Interior mutability so that `put` takes `&self`: a store is shared by every
/// reader and writer of a document, and requiring `&mut` would force a lock
/// around the whole document rather than around the map.
#[derive(Debug, Default)]
pub struct MemoryStore {
    chunks: std::sync::RwLock<HashMap<ChunkId, Vec<u8>>>,
}

impl MemoryStore {
    pub fn new() -> Self {
        Self::default()
    }

    /// Total bytes held, counting each distinct chunk once.
    pub fn bytes(&self) -> usize {
        self.chunks
            .read()
            .map(|c| c.values().map(Vec::len).sum())
            .unwrap_or(0)
    }
}

impl ChunkStore for MemoryStore {
    fn put(&self, bytes: &[u8]) -> Result<ChunkId> {
        let id = ChunkId::of(bytes);
        let mut chunks = self
            .chunks
            .write()
            .map_err(|_| IronError::internal("chunk store lock was poisoned"))?;
        chunks.entry(id).or_insert_with(|| bytes.to_vec());
        Ok(id)
    }

    fn get(&self, id: ChunkId) -> Result<Option<Vec<u8>>> {
        let chunks = self
            .chunks
            .read()
            .map_err(|_| IronError::internal("chunk store lock was poisoned"))?;
        Ok(chunks.get(&id).cloned())
    }

    fn len(&self) -> Option<usize> {
        self.chunks.read().ok().map(|c| c.len())
    }
}

/// A store backed by a directory of files named by hash.
///
/// Chunks are sharded into subdirectories by the first byte of their name.
/// Without that, a large model puts hundreds of thousands of files in one
/// directory, which several filesystems handle by degrading to linear scans —
/// turning every chunk read into a directory walk.
#[derive(Debug, Clone)]
pub struct FsStore {
    root: PathBuf,
}

impl FsStore {
    /// Open or create a store at `root`.
    pub fn open(root: impl Into<PathBuf>) -> Result<Self> {
        let root = root.into();
        std::fs::create_dir_all(&root)
            .map_err(|e| IronError::io("creating chunk store", &root, e))?;
        Ok(Self { root })
    }

    fn path_for(&self, id: ChunkId) -> PathBuf {
        let hex = id.to_hex();
        self.root.join(&hex[..2]).join(&hex[2..])
    }

    pub fn root(&self) -> &Path {
        &self.root
    }
}

impl ChunkStore for FsStore {
    fn put(&self, bytes: &[u8]) -> Result<ChunkId> {
        let id = ChunkId::of(bytes);
        let path = self.path_for(id);
        if path.exists() {
            // Immutable by construction: identical name means identical
            // contents, so rewriting would only risk tearing a file another
            // process is reading.
            return Ok(id);
        }
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)
                .map_err(|e| IronError::io("creating chunk directory", parent, e))?;
        }

        // Write to a temporary name and rename into place, so a reader never
        // observes a partially written chunk — which would fail verification and
        // be indistinguishable from corruption.
        let temp = path.with_extension("partial");
        std::fs::write(&temp, bytes).map_err(|e| IronError::io("writing chunk", &temp, e))?;
        std::fs::rename(&temp, &path).map_err(|e| IronError::io("committing chunk", &path, e))?;
        Ok(id)
    }

    fn get(&self, id: ChunkId) -> Result<Option<Vec<u8>>> {
        let path = self.path_for(id);
        match std::fs::read(&path) {
            Ok(bytes) => Ok(Some(bytes)),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(IronError::io("reading chunk", &path, e)),
        }
    }

    fn contains(&self, id: ChunkId) -> Result<bool> {
        Ok(self.path_for(id).exists())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn exercise(store: &dyn ChunkStore) {
        let a = store.put(b"positions").unwrap();
        let b = store.put(b"indices").unwrap();
        assert_ne!(a, b);

        assert_eq!(store.get(a).unwrap().as_deref(), Some(&b"positions"[..]));
        assert!(store.contains(b).unwrap());
        assert!(!store.contains(ChunkId::of(b"absent")).unwrap());
        assert_eq!(store.get(ChunkId::of(b"absent")).unwrap(), None);
    }

    #[test]
    fn a_memory_store_round_trips() {
        exercise(&MemoryStore::new());
    }

    #[test]
    fn a_filesystem_store_round_trips() {
        let dir = std::env::temp_dir().join(format!("irongeom-fs-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let store = FsStore::open(&dir).unwrap();
        exercise(&store);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn identical_content_is_stored_once() {
        let store = MemoryStore::new();
        let a = store.put(b"a million vertices").unwrap();
        let b = store.put(b"a million vertices").unwrap();

        assert_eq!(a, b, "the same bytes must have the same name");
        assert_eq!(store.len(), Some(1), "and be stored once");
        assert_eq!(store.bytes(), b"a million vertices".len());
    }

    #[test]
    fn corruption_is_detected_on_a_verified_read() {
        // Simulate bit-rot by putting bytes under a name that is not theirs.
        struct Liar;
        impl ChunkStore for Liar {
            fn put(&self, _: &[u8]) -> Result<ChunkId> {
                unreachable!()
            }
            fn get(&self, _: ChunkId) -> Result<Option<Vec<u8>>> {
                Ok(Some(b"rotted".to_vec()))
            }
        }

        let claimed = ChunkId::of(b"original");
        // An unverified read hands the bad bytes straight back...
        assert_eq!(Liar.get(claimed).unwrap().as_deref(), Some(&b"rotted"[..]));
        // ...and a verified one refuses.
        let err = Liar.get_verified(claimed).unwrap_err();
        assert_eq!(err.kind(), "corrupt_chunk");
        assert!(err.to_string().contains(&claimed.short()), "{err}");
    }

    #[test]
    fn a_verified_read_of_intact_data_succeeds() {
        let store = MemoryStore::new();
        let id = store.put(b"intact").unwrap();
        assert_eq!(
            store.get_verified(id).unwrap().as_deref(),
            Some(&b"intact"[..])
        );
    }

    #[test]
    fn ids_round_trip_through_hex() {
        let id = ChunkId::of(b"anything");
        assert_eq!(ChunkId::from_hex(&id.to_hex()).unwrap(), id);
        assert_eq!(id.short().len(), 12);

        assert!(ChunkId::from_hex("too short").is_err());
        assert!(ChunkId::from_hex(&"z".repeat(64)).is_err());
    }

    #[test]
    fn a_filesystem_store_shards_by_prefix() {
        let dir = std::env::temp_dir().join(format!("irongeom-shard-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let store = FsStore::open(&dir).unwrap();
        let id = store.put(b"sharded").unwrap();

        let expected = dir.join(&id.to_hex()[..2]);
        assert!(
            expected.is_dir(),
            "chunks must not all land in one directory"
        );
        // And no temporary file is left behind.
        assert!(store.get(id).unwrap().is_some());
        let leftovers: Vec<_> = std::fs::read_dir(&expected)
            .unwrap()
            .filter_map(|e| e.ok())
            .filter(|e| e.path().extension().is_some_and(|x| x == "partial"))
            .collect();
        assert!(leftovers.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
