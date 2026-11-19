//! One GZIP member ([RFC 1952](https://www.rfc-editor.org/rfc/rfc1952)): the
//! encoding of every PVS stream payload (spec 3.3) and every OL stream
//! payload (4.2).
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `gzip.rs`. The code was modified: the
//! header, DEFLATE body and trailer (CRC-32 and size) are read by
//! `iron_codec::inflate::gzip_decompress`, bounded by what the read has left
//! of its inflation budget, where cadmpeg reads the header here and expands
//! the body through its shared DEFLATE expander. A payload that is several
//! members, or a member followed by zero padding, is read as gzip tools read
//! it; cadmpeg refuses both.

use super::cursor::{Budget, Fault, Res, limit};
use iron_codec::inflate::{InflateError, gzip_decompress};

/// The most bytes one stream payload may inflate to.
const STREAM_CAP: usize = 1 << 30;

/// Expands the GZIP payload `stored`, charging what it produces to `budget`.
pub(crate) fn expand(stored: &[u8], budget: &Budget, what: &str) -> Res<Vec<u8>> {
    let room = budget.inflate_room(STREAM_CAP);
    match gzip_decompress(stored, room) {
        Ok(plain) => {
            budget.inflated(plain.len(), what)?;
            Ok(plain)
        }
        Err(InflateError::OutputLimitExceeded { limit: at }) => Err(limit(format!(
            "{what} inflates to more than {} MiB",
            at >> 20
        ))),
        Err(error) => Err(Fault::Bad(format!("{what}: {error}"))),
    }
}
