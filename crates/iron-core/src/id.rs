//! Entity identity.

use serde::{Deserialize, Serialize};
use std::fmt;
use std::sync::atomic::{AtomicU64, Ordering};

/// A handle to something inside a document.
///
/// ## Why a counter and not a UUID
///
/// Identity here is *document-local*, and saying so in the type is more honest
/// than minting a 128-bit value that looks globally unique but is regenerated
/// every time a file is re-imported anyway.
///
/// Two practical consequences follow, and both matter more than global
/// uniqueness:
///
/// - **Serialised documents diff.** Re-exporting an unchanged model produces a
///   byte-identical file, so a content hash is a real change detector and a
///   version-control diff shows only what was edited. With random ids every
///   export is a full rewrite.
/// - **Agent runs are reproducible.** An agent that performs the same actions on
///   the same input gets the same ids, so a failing action sequence can be
///   replayed and shrunk. That is the foundation the conformance harness in
///   `iron-ontology` stands on.
///
/// Cross-document identity is carried separately, by content hash, in
/// `iron-store`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(transparent)]
pub struct EntityId(pub u64);

/// Ids start at 1 so that zero can mean "absent" in the C ABI and in compact
/// binary encodings, without a separate presence flag.
const FIRST_ID: u64 = 1;

impl EntityId {
    /// The reserved id meaning "no entity".
    pub const NONE: Self = EntityId(0);

    pub const fn new(raw: u64) -> Self {
        Self(raw)
    }

    pub const fn raw(self) -> u64 {
        self.0
    }

    pub const fn is_none(self) -> bool {
        self.0 == 0
    }
}

impl fmt::Display for EntityId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.is_none() {
            write!(f, "#none")
        } else {
            write!(f, "#{}", self.0)
        }
    }
}

/// Hands out ids within one document.
///
/// Kept as an explicit object owned by the document, rather than a global
/// counter, so that two documents open at once do not interleave their id
/// sequences — which would reintroduce exactly the non-reproducibility the
/// counter exists to avoid.
#[derive(Debug, Serialize, Deserialize)]
pub struct IdAllocator {
    next: AtomicU64,
}

impl IdAllocator {
    pub fn new() -> Self {
        Self {
            next: AtomicU64::new(FIRST_ID),
        }
    }

    /// Resume allocation above the highest id already present.
    ///
    /// Used after loading a document, so that ids in the file are never reissued
    /// to new entities.
    pub fn resuming_after(highest: EntityId) -> Self {
        Self {
            next: AtomicU64::new(highest.raw() + 1),
        }
    }

    pub fn allocate(&self) -> EntityId {
        EntityId(self.next.fetch_add(1, Ordering::Relaxed))
    }

    /// The id that will be issued next, without issuing it.
    pub fn peek(&self) -> EntityId {
        EntityId(self.next.load(Ordering::Relaxed))
    }

    /// Ensure future ids exceed `id`.
    pub fn observe(&self, id: EntityId) {
        self.next.fetch_max(id.raw() + 1, Ordering::Relaxed);
    }
}

impl Default for IdAllocator {
    fn default() -> Self {
        Self::new()
    }
}

impl Clone for IdAllocator {
    fn clone(&self) -> Self {
        Self {
            next: AtomicU64::new(self.next.load(Ordering::Relaxed)),
        }
    }
}

/// Two allocators are equal when they would issue the same next id.
///
/// Hand-written because `AtomicU64` has no `PartialEq`. It exists so that a
/// document can derive `PartialEq` and a round trip through a file can be
/// checked for exact equality — including that loading restored the id counter,
/// which is what stops a reloaded document from reissuing ids it already used.
impl PartialEq for IdAllocator {
    fn eq(&self, other: &Self) -> bool {
        self.peek() == other.peek()
    }
}

impl Eq for IdAllocator {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_are_dense_and_start_at_one() {
        let a = IdAllocator::new();
        assert_eq!(a.allocate(), EntityId(1));
        assert_eq!(a.allocate(), EntityId(2));
        assert_eq!(a.peek(), EntityId(3));
    }

    #[test]
    fn zero_is_reserved_for_absence() {
        assert!(EntityId::NONE.is_none());
        assert!(!IdAllocator::new().allocate().is_none());
        assert_eq!(EntityId::NONE.to_string(), "#none");
    }

    #[test]
    fn two_allocators_produce_identical_sequences() {
        // The reproducibility property agent replay depends on.
        let a = IdAllocator::new();
        let b = IdAllocator::new();
        for _ in 0..10 {
            assert_eq!(a.allocate(), b.allocate());
        }
    }

    #[test]
    fn resuming_never_reissues_a_loaded_id() {
        let a = IdAllocator::resuming_after(EntityId(42));
        assert_eq!(a.allocate(), EntityId(43));
    }

    #[test]
    fn observing_a_higher_id_moves_the_counter_but_a_lower_one_does_not() {
        let a = IdAllocator::new();
        a.observe(EntityId(100));
        assert_eq!(a.allocate(), EntityId(101));
        a.observe(EntityId(5));
        assert_eq!(a.allocate(), EntityId(102));
    }
}
