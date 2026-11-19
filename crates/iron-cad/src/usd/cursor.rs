//! A bounds-checked cursor over the bytes of a crate, and the limits that
//! every count read from a file is held to.
//!
//! Replaces cadmpeg-codec-usd 0.6.12's `View` (cadmpeg-core `decode`), which
//! this crate does not have. The code was modified: a cursor is a slice and a
//! position, every read is checked, and a count is proven to fit the unread
//! bytes before anything is allocated for it.

use iron_core::{IronError, Location, Result};
use std::cell::Cell;

/// An error in the crate being read.
pub(crate) fn malformed(what: impl Into<String>) -> IronError {
    IronError::parse("usdc", Location::Unknown, what)
}

/// An error at byte `at` of the crate being read.
pub(crate) fn malformed_at(at: usize, what: impl Into<String>) -> IronError {
    IronError::parse("usdc", Location::Byte(at), what)
}

/// The most bytes a read may hold in memory at once: the arrays and tables it
/// builds, summed. A hostile count (or a few thousand copies of a large
/// array) meets this long before it meets the allocator.
pub(crate) const MAX_RETAINED_BYTES: u64 = 1 << 30;

/// Counts the memory a read retains and refuses past its limit.
///
/// Charged *before* the allocation it pays for, so a lying count costs a
/// comparison.
#[derive(Debug)]
pub(crate) struct Budget {
    used: Cell<u64>,
    limit: u64,
}

impl Budget {
    pub(crate) fn new() -> Self {
        Self::with_limit(MAX_RETAINED_BYTES)
    }

    pub(crate) fn with_limit(limit: u64) -> Self {
        Self {
            used: Cell::new(0),
            limit,
        }
    }

    /// Charges `count` items of `size` bytes.
    pub(crate) fn charge(&self, count: usize, size: usize, what: &str) -> Result<()> {
        let bytes = (count as u64)
            .checked_mul(size as u64)
            .ok_or_else(|| malformed(format!("{what}: a size overflows")))?;
        let used = self
            .used
            .get()
            .checked_add(bytes)
            .filter(|used| *used <= self.limit)
            .ok_or_else(|| {
                malformed(format!(
                    "{what}: the layer needs more than the {} MiB a read may hold",
                    self.limit >> 20
                ))
            })?;
        self.used.set(used);
        Ok(())
    }
}

/// A vector of `count` copies of `fill`, or an error when the memory cannot
/// be had.
pub(crate) fn filled<T: Clone>(count: usize, fill: T) -> Result<Vec<T>> {
    let mut out = Vec::new();
    out.try_reserve_exact(count)
        .map_err(|_| malformed("a table is too large to allocate"))?;
    out.resize(count, fill);
    Ok(out)
}

/// A position in a slice, with checked reads.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Cursor<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Cursor<'a> {
    pub(crate) fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    /// A cursor at `pos` of `data`.
    pub(crate) fn at(data: &'a [u8], pos: usize) -> Result<Self> {
        if pos > data.len() {
            return Err(malformed_at(pos, "an offset is past the end"));
        }
        Ok(Self { data, pos })
    }

    pub(crate) fn pos(&self) -> usize {
        self.pos
    }

    pub(crate) fn remaining(&self) -> usize {
        self.data.len() - self.pos
    }

    pub(crate) fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self
            .pos
            .checked_add(n)
            .filter(|end| *end <= self.data.len())
            .ok_or_else(|| malformed_at(self.pos, "the data ends inside a record"))?;
        let out = &self.data[self.pos..end];
        self.pos = end;
        Ok(out)
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N]> {
        let bytes = self.take(N)?;
        let mut out = [0u8; N];
        out.copy_from_slice(bytes);
        Ok(out)
    }

    pub(crate) fn u8(&mut self) -> Result<u8> {
        Ok(self.array::<1>()?[0])
    }

    pub(crate) fn u16(&mut self) -> Result<u16> {
        Ok(u16::from_le_bytes(self.array()?))
    }

    pub(crate) fn i16(&mut self) -> Result<i16> {
        Ok(i16::from_le_bytes(self.array()?))
    }

    pub(crate) fn u32(&mut self) -> Result<u32> {
        Ok(u32::from_le_bytes(self.array()?))
    }

    pub(crate) fn i32(&mut self) -> Result<i32> {
        Ok(i32::from_le_bytes(self.array()?))
    }

    pub(crate) fn u64(&mut self) -> Result<u64> {
        Ok(u64::from_le_bytes(self.array()?))
    }

    pub(crate) fn i64(&mut self) -> Result<i64> {
        Ok(i64::from_le_bytes(self.array()?))
    }

    pub(crate) fn f32(&mut self) -> Result<f32> {
        Ok(f32::from_le_bytes(self.array()?))
    }

    pub(crate) fn f64(&mut self) -> Result<f64> {
        Ok(f64::from_le_bytes(self.array()?))
    }

    /// A count of elements of at least `min_size` bytes each, proven to fit
    /// the unread bytes.
    pub(crate) fn counted(&self, count: u64, min_size: usize) -> Result<usize> {
        usize::try_from(count)
            .ok()
            .filter(|count| {
                count
                    .checked_mul(min_size)
                    .is_some_and(|bytes| bytes <= self.remaining())
            })
            .ok_or_else(|| malformed_at(self.pos, "a count exceeds the data that follows it"))
    }

    /// Reads a `u64` count of elements of at least `min_size` bytes.
    pub(crate) fn count(&mut self, min_size: usize) -> Result<usize> {
        let value = self.u64()?;
        self.counted(value, min_size)
    }
}
