//! Creo View packages (`.pvz`, and the `.pvs` and `.ol` members they hold)
//! read into an `iron_geom::Document`: the product tree as scene nodes in
//! millimetres, each with the exact B-rep or the display mesh of its
//! geometry member.
//!
//! This is a port of cadmpeg-codec-pvz 0.6.12 (Apache-2.0,
//! https://github.com/cadmpeg/cadmpeg) onto the engine's own types, with the
//! ZIP, XML and DEFLATE readers of `iron-codec` in place of cadmpeg's. Each
//! module's documentation names the cadmpeg files it follows and what it
//! changes, as Apache-2.0 section 4(b) asks. Not ported: cadmpeg's
//! inspection and fuzzing entry points, its loss and dialect registries (the
//! document's provenance lists what was not read instead), the recovery of a
//! package's members from their local headers when the ZIP central directory
//! is unreadable, and the pcurves of the exact geometry (the iron B-rep has
//! none; they only decide the topology).
//!
//! # What is read
//!
//! - The structure member (`.pvs`, binary `PV-PVS0301` to `PV-PVS0305` or
//!   the XML form): definitions, their geometry members, their child
//!   occurrences with placements, and their properties.
//! - Each geometry member (`.ol`, `DIV-OL08BL` and `DIV-OL09BL`): the
//!   appearances, the surface tessellation (vertices, normals, triangle
//!   fans, strips and lists), and the exact B-rep stream (surfaces, loops,
//!   coedges, edge curves and pcurves, from which face sides, loop
//!   directions, vertices and shells are derived).
//!
//! # Limits
//!
//! Counts are checked against the bytes that follow them, every table is
//! charged to a budget before it is allocated, every ZIP member and GZIP
//! stream is inflated against the budget of the whole read, nesting and
//! occurrences are bounded, and the searches that derive topology have a work
//! limit. A file that exceeds a limit is an error, not a panic. [`Limits`]
//! holds the ceilings; [`read_with_limits`] lowers them.
//!
//! # Modules
//!
//! - [`cursor`]: checked reads, the limits and the budget.
//! - [`layout`]: field offsets and tags.
//! - [`gzip`]: GZIP streams.
//! - [`package`]: the ZIP package.
//! - [`pvs`]: the structure member.
//! - [`ol`]: geometry members.
//! - [`brep`]: the exact B-rep stream.
//! - [`build`]: the document.

mod brep;
mod build;
mod cursor;
mod gzip;
mod layout;
mod ol;
mod package;
mod pvs;

#[cfg(test)]
mod testkit;
#[cfg(test)]
mod tests;

pub use cursor::Limits;
use iron_core::Result;
use iron_geom::Document;

/// Reads a `.pvz` package, or a bare structure member, into a document.
/// `name` is the file's name, for the provenance.
pub fn read(bytes: &[u8], name: &str) -> Result<Document<f64>> {
    read_with_limits(bytes, name, Limits::default())
}

/// [`read`] under `limits` rather than the defaults.
pub fn read_with_limits(bytes: &[u8], name: &str, limits: Limits) -> Result<Document<f64>> {
    let budget = cursor::Budget::new(limits);
    build::read(bytes, name, &budget).map_err(cursor::Fault::into_error)
}
