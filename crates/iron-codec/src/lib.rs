//! Container and text codecs the format readers need, ported in-house.
//!
//! The project ports what is useful from third-party libraries rather than
//! importing them (see `docs/PORTING.md`). This crate holds the general-purpose
//! pieces several readers share:
//!
//! - [`inflate`]: DEFLATE (RFC 1951), with the zlib (RFC 1950) and gzip
//!   (RFC 1952) wrappers. 3MF and ZIP entries, SPZ, FBX arrays, VTK XML
//!   appended data and PNG-free texture paths use it.
//! - [`deflate`]: the matching compressor (levels 0 to 10), with zlib and gzip
//!   wrappers. The ZIP writer and the exporters use it.
//! - [`zip`]: reading and writing ZIP archives (stored and deflated entries).
//!   3MF and the CAD containers use it.
//! - [`lzma`]: LZMA, LZMA2 and `.xz` decoding (decode-only). VTK XML's LZMA
//!   compressor uses it.
//! - [`lz4`]: the LZ4 block format (decode-only). VTK XML's LZ4 compressor
//!   uses it.
//! - [`xml`]: a read-only XML parser into a borrowed tree. 3MF, COLLADA and
//!   VTK XML use it.
//!
//! Every decoder here takes untrusted input: sizes are bounded by caller-given
//! limits, and malformed input is an error, never a panic.

#![forbid(unsafe_code)]

pub mod deflate;
pub mod inflate;
pub mod lz4;
pub mod lzma;
pub mod xml;
pub mod zip;
