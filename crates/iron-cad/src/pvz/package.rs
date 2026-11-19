//! The `.pvz` ZIP package: member roles and the one structure member.
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `package.rs` (the member roles by name
//! extension, one `.pvs` structure member, the `.ol` geometry members) and
//! `detect.rs` (a package is recognised by its structure member). The code was
//! modified: the archive is `iron_codec::zip::ZipArchive`, every member is read
//! under the read's size limits, and cadmpeg's recovery of members from local
//! headers when the central directory is unreadable is not ported (such a
//! package is refused).

use super::cursor::{Budget, Fault, Res, bad, limit};
use iron_codec::zip::{ZipArchive, ZipError};
use std::collections::BTreeSet;

/// Member-name extension of the structure member.
pub(crate) const STRUCTURE_EXTENSION: &str = ".pvs";
/// Member-name extension of a geometry member.
const GEOMETRY_EXTENSION: &str = ".ol";

/// The package role a member name selects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum MemberRole {
    /// The `.pvs` structure member.
    Structure,
    /// An `.ol` geometry member.
    Geometry,
    /// Any other member.
    Other,
}

impl MemberRole {
    /// The role of the member called `name`. The extension comparison ignores
    /// ASCII case.
    pub(crate) fn of(name: &str) -> Self {
        if has_extension(name, STRUCTURE_EXTENSION) {
            Self::Structure
        } else if has_extension(name, GEOMETRY_EXTENSION) {
            Self::Geometry
        } else {
            Self::Other
        }
    }
}

/// Whether `name` has a nonempty stem followed by `extension`.
fn has_extension(name: &str, extension: &str) -> bool {
    name.len()
        .checked_sub(extension.len())
        .filter(|stem| *stem > 0)
        .and_then(|stem| name.get(stem..))
        .is_some_and(|tail| tail.eq_ignore_ascii_case(extension))
}

/// An admitted package: the archive and its member partition.
pub(crate) struct Package<'a> {
    zip: ZipArchive<'a>,
    names: BTreeSet<String>,
    structure: String,
    geometry: Vec<String>,
}

impl<'a> Package<'a> {
    /// Opens the archive and locates its one structure member.
    pub(crate) fn open(bytes: &'a [u8], budget: &Budget) -> Res<Self> {
        let zip = ZipArchive::new(bytes).map_err(|e| bad(format!("not a ZIP package: {e}")))?;
        if zip.len() > budget.limits.members {
            return Err(limit(format!(
                "the package has {} members, more than the {} a read looks at",
                zip.len(),
                budget.limits.members
            )));
        }
        let mut structures = Vec::new();
        let mut geometry = Vec::new();
        let mut names = BTreeSet::new();
        for entry in zip.entries() {
            if entry.is_dir() {
                continue;
            }
            names.insert(entry.name.clone());
            match MemberRole::of(&entry.name) {
                MemberRole::Structure => structures.push(entry.name.clone()),
                MemberRole::Geometry => geometry.push(entry.name.clone()),
                MemberRole::Other => {}
            }
        }
        let mut structures = structures.into_iter();
        let Some(structure) = structures.next() else {
            return Err(bad(
                "not a .pvz package: the archive has no .pvs structure member",
            ));
        };
        if let Some(second) = structures.next() {
            return Err(bad(format!(
                ".pvz package has more than one .pvs structure member: {structure} and {second}"
            )));
        }
        Ok(Package {
            zip,
            names,
            structure,
            geometry,
        })
    }

    /// Name of the structure member.
    pub(crate) fn structure_name(&self) -> &str {
        &self.structure
    }

    /// Names of the geometry members, in archive order.
    pub(crate) fn geometry_names(&self) -> &[String] {
        &self.geometry
    }

    /// Whether the archive holds a member named exactly `name`.
    pub(crate) fn contains(&self, name: &str) -> bool {
        self.names.contains(name)
    }

    /// Reads one member by its exact archive name.
    pub(crate) fn member(&self, name: &str, budget: &Budget) -> Res<Vec<u8>> {
        let entry = self
            .zip
            .by_name(name)
            .ok_or_else(|| bad(format!("the package has no member `{name}`")))?;
        let declared = usize::try_from(entry.uncompressed_size).unwrap_or(usize::MAX);
        let room = budget.inflate_room(budget.limits.member_bytes);
        if declared > room {
            return Err(limit(format!(
                "member `{name}` declares {declared} bytes, more than the {room} left to inflate"
            )));
        }
        budget.inflated(declared, name)?;
        self.zip.read(entry, room).map_err(|error| match error {
            ZipError::TooLarge { .. } => limit(format!("member `{name}`: {error}")),
            other => Fault::Bad(format!("member `{name}`: {other}")),
        })
    }
}
