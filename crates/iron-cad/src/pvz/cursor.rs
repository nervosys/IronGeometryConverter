//! Checked reads over a byte slice, the faults a read can raise, and the
//! limits and budgets every count read from a file is held to.
//!
//! Replaces cadmpeg-codec-pvz 0.6.12's use of `View`, `DecodeContext`,
//! `CodecError` and `WorkBudget` (cadmpeg-core `decode`), which this crate
//! does not have, and `read.rs` (`at`, `record`, `f32x3`: field access in a
//! fixed-size record). The code was modified: a cursor is a slice and a
//! position, every read is checked, and a count is proven to fit the unread
//! bytes before anything is allocated for it. cadmpeg's `ResourceLimit` error,
//! which no recovery may swallow, is [`Fault::Limit`].

use iron_core::{IronError, Location};
use std::cell::Cell;

/// What went wrong while reading.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Fault {
    /// The data is not what the format says. A reader may recover from this
    /// (skip the stream, keep the rest).
    Bad(String),
    /// A limit was reached. Nothing recovers from this: the file asks for
    /// more than a read may spend.
    Limit(String),
}

impl Fault {
    pub(crate) fn message(&self) -> &str {
        match self {
            Fault::Bad(m) | Fault::Limit(m) => m,
        }
    }

    pub(crate) fn is_limit(&self) -> bool {
        matches!(self, Fault::Limit(_))
    }

    pub(crate) fn into_error(self) -> IronError {
        IronError::parse("pvz", Location::Unknown, self.message().to_owned())
    }
}

impl std::fmt::Display for Fault {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.message())
    }
}

pub(crate) type Res<T> = Result<T, Fault>;

/// A malformed-data fault.
pub(crate) fn bad(what: impl Into<String>) -> Fault {
    Fault::Bad(what.into())
}

/// A limit fault.
pub(crate) fn limit(what: impl Into<String>) -> Fault {
    Fault::Limit(what.into())
}

/// The ceilings of one read. [`Default`] is what [`super::read`] uses; the
/// tests lower them to prove each one holds without allocating gigabytes.
#[derive(Debug, Clone)]
pub struct Limits {
    /// The most bytes one ZIP member may inflate to.
    pub member_bytes: usize,
    /// The most bytes all ZIP members and GZIP payloads of one read may
    /// inflate to, together.
    pub inflated_bytes: usize,
    /// The most elements of structure streams.
    pub pvs_elements: usize,
    /// The deepest nesting of structure elements.
    pub depth: usize,
    /// The deepest nesting of the occurrence tree, in definitions.
    pub tree_depth: usize,
    /// The most records of one exact stream (faces, loops, coedges, edges,
    /// pcurves and the records it does not read).
    pub exact_records: usize,
    /// The most occurrences a package expands to.
    pub occurrences: usize,
    /// The most bytes of tables and arrays a read may build.
    pub retained_bytes: u64,
    /// The most entries of one ZIP package the reader looks at.
    pub members: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            member_bytes: 1 << 30,
            inflated_bytes: 3 << 30,
            pvs_elements: 1 << 22,
            depth: 64,
            tree_depth: 64,
            exact_records: 1 << 20,
            occurrences: 100_000,
            retained_bytes: 1 << 30,
            members: 1 << 20,
        }
    }
}

/// What a read has spent, against its [`Limits`].
#[derive(Debug)]
pub(crate) struct Budget {
    pub(crate) limits: Limits,
    inflated: Cell<usize>,
    elements: Cell<usize>,
    entities: Cell<usize>,
    retained: Cell<u64>,
}

impl Budget {
    pub(crate) fn new(limits: Limits) -> Self {
        Budget {
            limits,
            inflated: Cell::new(0),
            elements: Cell::new(0),
            entities: Cell::new(0),
            retained: Cell::new(0),
        }
    }

    /// The most bytes a further inflation may produce.
    pub(crate) fn inflate_room(&self, cap: usize) -> usize {
        self.limits
            .inflated_bytes
            .saturating_sub(self.inflated.get())
            .min(cap)
    }

    /// Records `n` inflated bytes.
    pub(crate) fn inflated(&self, n: usize, what: &str) -> Res<()> {
        let total = self
            .inflated
            .get()
            .checked_add(n)
            .filter(|t| *t <= self.limits.inflated_bytes)
            .ok_or_else(|| {
                limit(format!(
                    "{what}: the package inflates to more than {} MiB",
                    self.limits.inflated_bytes >> 20
                ))
            })?;
        self.inflated.set(total);
        Ok(())
    }

    /// Charges `n` elements of a structure stream.
    pub(crate) fn element(&self, n: usize) -> Res<()> {
        let total = self
            .elements
            .get()
            .checked_add(n)
            .filter(|t| *t <= self.limits.pvs_elements)
            .ok_or_else(|| {
                limit(format!(
                    "the structure streams hold more than {} elements",
                    self.limits.pvs_elements
                ))
            })?;
        self.elements.set(total);
        Ok(())
    }

    /// Charges `n` records of exact streams.
    pub(crate) fn entity(&self, n: usize) -> Res<()> {
        let total = self
            .entities
            .get()
            .checked_add(n)
            .filter(|t| *t <= self.limits.exact_records)
            .ok_or_else(|| {
                limit(format!(
                    "the exact streams hold more than {} records",
                    self.limits.exact_records
                ))
            })?;
        self.entities.set(total);
        Ok(())
    }

    /// Charges `count` items of `size` bytes, before they are allocated.
    pub(crate) fn charge(&self, count: usize, size: usize, what: &str) -> Res<()> {
        let bytes = (count as u64)
            .checked_mul(size as u64)
            .ok_or_else(|| limit(format!("{what}: a size overflows")))?;
        let used = self
            .retained
            .get()
            .checked_add(bytes)
            .filter(|used| *used <= self.limits.retained_bytes)
            .ok_or_else(|| {
                limit(format!(
                    "{what}: needs more than the {} MiB a read may hold",
                    self.limits.retained_bytes >> 20
                ))
            })?;
        self.retained.set(used);
        Ok(())
    }
}

/// A vector of `count` copies of `fill`, charged to `budget` first.
pub(crate) fn filled<T: Clone>(budget: &Budget, count: usize, fill: T, what: &str) -> Res<Vec<T>> {
    budget.charge(count, std::mem::size_of::<T>().max(1), what)?;
    let mut out = Vec::new();
    out.try_reserve_exact(count)
        .map_err(|_| limit(format!("{what}: too large to allocate")))?;
    out.resize(count, fill);
    Ok(out)
}

/// A work allowance for searches whose cost grows faster than their input.
#[derive(Debug)]
pub(crate) struct Work {
    left: Cell<usize>,
    exhausted: Cell<bool>,
}

impl Work {
    pub(crate) fn new(units: usize) -> Self {
        Work {
            left: Cell::new(units),
            exhausted: Cell::new(false),
        }
    }

    /// Spends one unit; `false` once the allowance is gone.
    pub(crate) fn charge(&self) -> bool {
        self.charge_by(1)
    }

    /// Spends `units`; `false` (and nothing spent) when they are not left.
    pub(crate) fn charge_by(&self, units: usize) -> bool {
        match self.left.get().checked_sub(units) {
            Some(left) => {
                self.left.set(left);
                true
            }
            None => {
                self.exhausted.set(true);
                false
            }
        }
    }

    /// Whether a charge was ever refused.
    pub(crate) fn exhausted(&self) -> bool {
        self.exhausted.get()
    }
}

/// A position in a slice, with checked reads.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Cursor<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Cursor<'a> {
    pub(crate) fn new(data: &'a [u8]) -> Self {
        Cursor { data, pos: 0 }
    }

    /// The bytes read so far.
    pub(crate) fn position(&self) -> usize {
        self.pos
    }

    pub(crate) fn remaining(&self) -> usize {
        self.data.len().saturating_sub(self.pos)
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.remaining() == 0
    }

    /// The next `n` bytes.
    pub(crate) fn take(&mut self, n: usize) -> Res<&'a [u8]> {
        let end = self
            .pos
            .checked_add(n)
            .filter(|end| *end <= self.data.len())
            .ok_or_else(|| {
                bad(format!(
                    "the data ends inside a record (offset {})",
                    self.pos
                ))
            })?;
        let out = self.data.get(self.pos..end).unwrap_or_default();
        self.pos = end;
        Ok(out)
    }

    fn array<const N: usize>(&mut self) -> Res<[u8; N]> {
        let bytes = self.take(N)?;
        let mut out = [0u8; N];
        out.copy_from_slice(bytes);
        Ok(out)
    }

    pub(crate) fn u8(&mut self) -> Res<u8> {
        Ok(self.array::<1>()?[0])
    }

    pub(crate) fn u16(&mut self) -> Res<u16> {
        Ok(u16::from_le_bytes(self.array()?))
    }

    pub(crate) fn u32(&mut self) -> Res<u32> {
        Ok(u32::from_le_bytes(self.array()?))
    }

    pub(crate) fn i32(&mut self) -> Res<i32> {
        Ok(i32::from_le_bytes(self.array()?))
    }

    pub(crate) fn f32(&mut self) -> Res<f32> {
        Ok(f32::from_le_bytes(self.array()?))
    }

    pub(crate) fn f64(&mut self) -> Res<f64> {
        Ok(f64::from_le_bytes(self.array()?))
    }

    /// Three little-endian `f32`s.
    pub(crate) fn f32x3(&mut self) -> Res<[f32; 3]> {
        Ok([self.f32()?, self.f32()?, self.f32()?])
    }

    /// A count of elements of at least `min_size` bytes each, proven to fit
    /// the unread bytes.
    pub(crate) fn counted(&self, count: u64, min_size: usize) -> Option<usize> {
        usize::try_from(count).ok().filter(|count| {
            count
                .checked_mul(min_size.max(1))
                .is_some_and(|bytes| bytes <= self.remaining())
        })
    }
}

/// A `u32` as an index, saturating where `usize` is narrower.
pub(crate) fn index_from_u32(value: u32) -> usize {
    usize::try_from(value).unwrap_or(usize::MAX)
}

/// A `u64` as an index, if it fits.
pub(crate) fn index_from_u64(value: u64) -> Option<usize> {
    usize::try_from(value).ok()
}

/// The little-endian `u32` at `offset` of `data`.
pub(crate) fn u32_at(data: &[u8], offset: usize) -> Res<u32> {
    let tail = data.get(offset..).ok_or_else(|| {
        bad(format!(
            "a field at offset {offset} lies outside its record"
        ))
    })?;
    Cursor::new(tail).u32()
}
