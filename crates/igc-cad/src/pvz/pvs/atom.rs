//! ULEB128 values (spec 2.2), string atoms (2.3), and the string pool (3.5).
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `pvs/atom.rs`. The code was modified: a
//! `Cursor` takes the place of cadmpeg's `View`, and the pool's entry count is
//! proven to fit the payload and charged to the read's budget before it is
//! allocated.

use crate::pvz::cursor::{Budget, Cursor, Res, bad, filled, index_from_u64};
use std::rc::Rc;

/// Payload bits one ULEB128 byte carries.
const ULEB_GROUP_BITS: u32 = 7;
/// Bit 7 of a ULEB128 byte: another byte follows.
const ULEB_CONTINUE: u8 = 0x80;
/// Bits of a ULEB128 value the reader holds.
const ULEB_VALUE_BITS: u32 = 64;
/// Smallest string-pool entry: a zero length.
const MIN_POOL_ENTRY_LEN: usize = 1;

/// Reads one ULEB128 value.
pub(crate) fn uleb128(view: &mut Cursor<'_>) -> Res<u64> {
    let start = view.position();
    let mut value = 0_u64;
    let mut shift = 0_u32;
    loop {
        let byte = view.u8()?;
        let group = u64::from(byte & !ULEB_CONTINUE);
        let shifted = group
            .checked_shl(shift)
            .filter(|shifted| shift < ULEB_VALUE_BITS && shifted.checked_shr(shift) == Some(group));
        let Some(shifted) = shifted else {
            return Err(bad(format!(
                "ULEB128 value at offset {start} exceeds 64 bits"
            )));
        };
        value |= shifted;
        if byte & ULEB_CONTINUE == 0 {
            return Ok(value);
        }
        shift += ULEB_GROUP_BITS;
    }
}

/// Reads one ULEB128 value that counts or indexes in memory.
pub(crate) fn uleb_index(view: &mut Cursor<'_>) -> Res<usize> {
    let start = view.position();
    let value = uleb128(view)?;
    index_from_u64(value).ok_or_else(|| {
        bad(format!(
            "ULEB128 value {value} at offset {start} exceeds the address width"
        ))
    })
}

/// Reads `len` bytes of UTF-8 text.
fn utf8(view: &mut Cursor<'_>, len: usize) -> Res<Rc<str>> {
    let start = view.position();
    let bytes = view.take(len)?;
    std::str::from_utf8(bytes)
        .map(Rc::from)
        .map_err(|_| bad(format!("string at offset {start} is not valid UTF-8")))
}

/// The shared strings of one PVS member, in stored order. A reference to an
/// entry shares the entry; it does not copy it.
#[derive(Debug, Default)]
pub(crate) struct StringPool {
    entries: Vec<Rc<str>>,
}

impl StringPool {
    /// Reads the string-pool payload: a count, then that many length-prefixed
    /// strings that fill the payload exactly.
    pub(crate) fn read(budget: &Budget, payload: &[u8]) -> Res<Self> {
        let mut payload = Cursor::new(payload);
        let declared = uleb128(&mut payload)?;
        let count = payload
            .counted(declared, MIN_POOL_ENTRY_LEN)
            .ok_or_else(|| {
                bad(format!(
                    "string pool declares {declared} entries in {} bytes",
                    payload.remaining()
                ))
            })?;
        let mut entries = filled(budget, count, Rc::from(""), "the string pool")?;
        for entry in &mut entries {
            let len = uleb_index(&mut payload)?;
            *entry = utf8(&mut payload, len)?;
        }
        if !payload.is_empty() {
            return Err(bad(format!(
                "string pool leaves {} bytes after its last entry",
                payload.remaining()
            )));
        }
        Ok(Self { entries })
    }

    /// Reads one string atom, resolving a reference against this pool.
    pub(crate) fn atom(&self, view: &mut Cursor<'_>) -> Res<Rc<str>> {
        let start = view.position();
        let code = uleb128(view)?;
        if code % 2 == 0 {
            let len = index_from_u64(code / 2).ok_or_else(|| {
                bad(format!(
                    "inline atom at offset {start} is longer than the address width"
                ))
            })?;
            return utf8(view, len);
        }
        index_from_u64(code / 2)
            .and_then(|index| self.entries.get(index))
            .cloned()
            .ok_or_else(|| {
                bad(format!(
                    "atom at offset {start} names string-pool entry {} of {}",
                    code / 2,
                    self.entries.len()
                ))
            })
    }
}
