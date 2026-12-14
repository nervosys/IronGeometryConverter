//! `.ol` geometry members (spec 4): the header, the stream directory, the
//! preamble block, and the streams the decoder reads.
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `ol.rs` and `ol/{tlv, attributes,
//! surface, edges}.rs`. The code was modified: `Cursor`, `Fault` and `Budget`
//! take the place of cadmpeg's `View`, `CodecError` and `DecodeContext`; the
//! container is opened once and serves both the display streams and the exact
//! stream; the residue is reported as plain notes for the document's
//! provenance rather than as loss codes.

mod attributes;
mod edges;
mod surface;
mod tlv;

use super::cursor::{Budget, Cursor, Res, bad, filled, index_from_u32, u32_at};
use super::gzip;
use super::layout::{ol_directory_entry as entry, ol_header, ol_preamble_block as preamble, token};
pub(crate) use attributes::AppearanceTable;
use std::collections::BTreeMap;
pub(crate) use surface::Mesh;

/// Leading member bytes that carry the geometry-member signature.
const SIGNATURE_LEN: usize = 10;
/// Directory bytes before the entries: the `entry_count` field.
const DIRECTORY_COUNT_LEN: u64 = 4;

/// Geometry-member generation named by the member's leading signature.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Generation {
    /// Signature `DIV-OL08BL`.
    Ol08,
    /// Signature `DIV-OL09BL`.
    Ol09,
}

impl Generation {
    pub(crate) const ALL: [Self; 2] = [Self::Ol08, Self::Ol09];

    /// The ASCII signature at the start of the member.
    pub(crate) const fn signature(self) -> &'static str {
        match self {
            Self::Ol08 => "DIV-OL08BL",
            Self::Ol09 => "DIV-OL09BL",
        }
    }
}

/// The generation whose signature opens `member`, if any.
pub(crate) fn generation(member: &[u8]) -> Option<Generation> {
    let leading = member.get(..SIGNATURE_LEN)?;
    Generation::ALL
        .into_iter()
        .find(|generation| generation.signature().as_bytes() == leading)
}

/// The stored streams of one member, in directory order.
pub(crate) struct Container<'a> {
    /// Whether the 19-byte preamble block precedes the first stream (4.3).
    preamble: bool,
    streams: Vec<(u32, &'a [u8])>,
}

impl<'a> Container<'a> {
    /// Reads the header, the directory, and the preamble block (4.1-4.3).
    pub(crate) fn open(budget: &Budget, member: &'a [u8]) -> Res<Self> {
        if generation(member).is_none() {
            return Err(bad("geometry member opens with no known DIV-OL signature"));
        }
        let mut view = Cursor::new(member);
        let header = view.take(ol_header::LEN)?;
        let version = u32_at(header, ol_header::VERSION)?;
        if version != ol_header::VERSION_VALUE {
            return Err(bad(format!(
                "geometry member states version {version}, not {}",
                ol_header::VERSION_VALUE
            )));
        }
        let directory_length = u32_at(header, ol_header::DIRECTORY_LENGTH)?;
        let declared = u32_at(header, ol_header::ENTRY_COUNT)?;
        let entry_len = entry::LEN as u64;
        if Some(u64::from(directory_length))
            != u64::from(declared)
                .checked_mul(entry_len)
                .and_then(|len| len.checked_add(DIRECTORY_COUNT_LEN))
        {
            return Err(bad(format!(
                "geometry directory length {directory_length} does not fit {declared} entries"
            )));
        }
        let count = view
            .counted(u64::from(declared), entry::LEN)
            .ok_or_else(|| {
                bad(format!(
                    "geometry member declares {declared} directory entries in {} bytes",
                    view.remaining()
                ))
            })?;
        let mut entries = filled(budget, count, (0_u32, 0_usize), "the geometry directory")?;
        for slot in &mut entries {
            let id = view.u32()?;
            let offset = index_from_u32(view.u32()?);
            *slot = (id, offset);
        }
        let Some(&(sentinel, end)) = entries.last() else {
            return Err(bad("geometry directory has no end sentinel"));
        };
        let length = member.len();
        if sentinel != token::STREAM_END_SENTINEL || end != length {
            return Err(bad(format!(
                "geometry directory ends with stream {sentinel:#010x} at offset {end}, not the \
                 end sentinel at the member length {length}"
            )));
        }
        let directory_end = view.position();
        let first = entries.first().map_or(end, |(_, offset)| *offset);
        let has_preamble = first.checked_sub(directory_end) == Some(preamble::LEN);
        if has_preamble {
            let block = view.take(preamble::LEN)?;
            let tag = u32_at(block, 0)?;
            let reserved = block
                .get(preamble::RESERVED..preamble::RESERVED + preamble::RESERVED_VALUE.len())
                .ok_or_else(|| bad("the preamble block is short"))?;
            if tag != preamble::TAG_VALUE || reserved != preamble::RESERVED_VALUE {
                return Err(bad(format!(
                    "geometry preamble block at offset {directory_end} has tag {tag:#010x}"
                )));
            }
        } else if first != directory_end {
            return Err(bad(format!(
                "first geometry stream starts at offset {first}, not at the directory end \
                 {directory_end}"
            )));
        }
        let mut streams = Vec::with_capacity(entries.len());
        let sentinel_index = entries.len() - 1;
        for (index, pair) in entries.windows(2).enumerate() {
            let ((id, start), (next_id, stop)) = (pair[0], pair[1]);
            if index + 1 < sentinel_index && next_id <= id {
                return Err(bad(format!(
                    "geometry directory lists stream {next_id:#010x} after {id:#010x}"
                )));
            }
            let payload = (start <= stop)
                .then(|| member.get(start..stop))
                .flatten()
                .ok_or_else(|| {
                    bad(format!(
                        "geometry stream {id:#010x} spans offsets {start}..{stop}"
                    ))
                })?;
            streams.push((id, payload));
        }
        Ok(Self {
            preamble: has_preamble,
            streams,
        })
    }

    /// The stored payload of stream `id`.
    fn stream(&self, id: u32) -> Option<&'a [u8]> {
        self.streams
            .iter()
            .find(|(stream, _)| *stream == id)
            .map(|(_, payload)| *payload)
    }

    /// Whether the member carries an exact-geometry stream.
    pub(crate) fn has_exact(&self) -> bool {
        self.streams.iter().any(|(id, _)| is_exact(*id))
    }
}

/// The exact-geometry stream of one member (8.1), expanded.
pub(crate) struct ExactStream {
    /// `0x01000003` (`f32` scalars) or `0x01000004` (`f64` scalars).
    pub(crate) stream_id: u32,
    /// The expanded TLV records of the stream, from its stream index record
    /// to its end.
    pub(crate) payload: Vec<u8>,
}

/// Expands the exact-geometry stream of the member, if it has one.
pub(crate) fn exact_stream(budget: &Budget, container: &Container<'_>) -> Res<Option<ExactStream>> {
    let mut exact = container.streams.iter().filter(|(id, _)| is_exact(*id));
    let Some(&(stream_id, stored)) = exact.next() else {
        return Ok(None);
    };
    if exact.next().is_some() {
        return Err(bad(
            "geometry member carries more than one exact-geometry stream",
        ));
    }
    Ok(Some(ExactStream {
        stream_id,
        payload: gzip::expand(stored, budget, "the exact-geometry stream")?,
    }))
}

fn is_exact(id: u32) -> bool {
    id == token::STREAM_EXACT_F32 || id == token::STREAM_EXACT_F64
}

/// The decoded display content of one geometry member.
#[derive(Debug)]
pub(crate) struct MemberGeometry {
    pub(crate) appearances: AppearanceTable,
    /// Surface tessellation, one mesh per appearance and vertex layout.
    pub(crate) meshes: Vec<Mesh>,
    pub(crate) residue: MemberResidue,
}

/// Decodes the attribute, surface tessellation, and edge tessellation
/// streams of one member. A failed stream is recorded in the residue; only a
/// limit refusal is an error.
pub(crate) fn decode(budget: &Budget, container: &Container<'_>) -> Res<MemberGeometry> {
    let mut residue = MemberResidue {
        preambles: usize::from(container.preamble),
        ..MemberResidue::default()
    };
    for (id, _) in &container.streams {
        let known = [
            token::STREAM_ATTRIBUTES,
            token::STREAM_SURFACE_TESSELLATION,
            token::STREAM_EDGE_TESSELLATION,
        ]
        .contains(id)
            || is_exact(*id);
        if !known && *id != token::STREAM_END_SENTINEL {
            residue.unknown_streams.push(*id);
        }
    }
    let appearances = match container.stream(token::STREAM_ATTRIBUTES) {
        Some(stored) => read_stream(
            budget,
            stored,
            &mut residue,
            "attribute",
            |stream, local| attributes::read(Cursor::new(stream), token::STREAM_ATTRIBUTES, local),
        )?
        .unwrap_or_default(),
        None => {
            residue
                .failed_streams
                .push("the attribute stream is absent".to_owned());
            AppearanceTable::default()
        }
    };
    let meshes = match container.stream(token::STREAM_SURFACE_TESSELLATION) {
        Some(stored) => read_stream(
            budget,
            stored,
            &mut residue,
            "surface tessellation",
            |stream, local| {
                surface::read(
                    budget,
                    Cursor::new(stream),
                    token::STREAM_SURFACE_TESSELLATION,
                    &appearances,
                    local,
                )
            },
        )?
        .unwrap_or_default(),
        None => Vec::new(),
    };
    if let Some(stored) = container.stream(token::STREAM_EDGE_TESSELLATION) {
        read_stream(
            budget,
            stored,
            &mut residue,
            "edge tessellation",
            |stream, local| {
                edges::read(Cursor::new(stream), token::STREAM_EDGE_TESSELLATION, local)
            },
        )?;
    }
    Ok(MemberGeometry {
        appearances,
        meshes,
        residue,
    })
}

/// Expands and reads one stream. A limit refusal stays fatal; any other
/// failure is recorded, and only a stream that reads whole adds its residue.
fn read_stream<T>(
    budget: &Budget,
    stored: &[u8],
    residue: &mut MemberResidue,
    label: &str,
    read: impl FnOnce(&[u8], &mut MemberResidue) -> Res<T>,
) -> Res<Option<T>> {
    let mut local = MemberResidue::default();
    let expanded = gzip::expand(stored, budget, label);
    match expanded.and_then(|stream| read(&stream, &mut local)) {
        Ok(value) => {
            residue.merge(&local);
            Ok(Some(value))
        }
        Err(error) if error.is_limit() => Err(error),
        Err(error) => {
            residue
                .failed_streams
                .push(format!("the {label} stream was not decoded: {error}"));
            Ok(None)
        }
    }
}

/// Records of one stream that the decoder does not transfer, by tag.
#[derive(Debug, Default)]
pub(crate) struct StreamTally(BTreeMap<u32, usize>);

impl StreamTally {
    /// Counts one record of `tag`.
    pub(crate) fn count(&mut self, tag: u32) {
        *self.0.entry(tag).or_default() += 1;
    }

    fn absorb(&mut self, other: &Self) {
        for (tag, count) in &other.0 {
            *self.0.entry(*tag).or_default() += count;
        }
    }

    fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    fn describe(&self) -> String {
        self.0
            .iter()
            .map(|(tag, count)| format!("{tag:#x} x{count}"))
            .collect::<Vec<_>>()
            .join(", ")
    }
}

/// Geometry-member content the model does not carry, counted for notes.
#[derive(Debug, Default)]
pub(crate) struct MemberResidue {
    pub(crate) attribute_records: StreamTally,
    pub(crate) surface_records: StreamTally,
    pub(crate) edge_records: StreamTally,
    pub(crate) appearance_orphan_values: usize,
    pub(crate) appearance_redefinitions: usize,
    pub(crate) appearance_unresolved: usize,
    pub(crate) appearance_tails: usize,
    pub(crate) patch_headers: usize,
    pub(crate) texture_vertices: usize,
    pub(crate) edge_index_tables: usize,
    edge_polylines: usize,
    edge_points: usize,
    edge_segments: usize,
    preambles: usize,
    unknown_streams: Vec<u32>,
    /// Streams that were not decoded, with the reason.
    failed_streams: Vec<String>,
}

impl MemberResidue {
    /// Adds the counts of `other`.
    fn merge(&mut self, other: &Self) {
        self.attribute_records.absorb(&other.attribute_records);
        self.surface_records.absorb(&other.surface_records);
        self.edge_records.absorb(&other.edge_records);
        self.appearance_orphan_values += other.appearance_orphan_values;
        self.appearance_redefinitions += other.appearance_redefinitions;
        self.appearance_unresolved += other.appearance_unresolved;
        self.appearance_tails += other.appearance_tails;
        self.patch_headers += other.patch_headers;
        self.texture_vertices += other.texture_vertices;
        self.edge_index_tables += other.edge_index_tables;
        self.edge_polylines += other.edge_polylines;
        self.edge_points += other.edge_points;
        self.edge_segments += other.edge_segments;
        self.preambles += other.preambles;
    }
}

/// The residue of every geometry member of a package, for package-level
/// notes.
#[derive(Debug, Default)]
pub(crate) struct PackageResidue {
    total: MemberResidue,
    members: usize,
    /// `(member, reason)` for each stream that was not decoded.
    failures: Vec<(String, String)>,
    /// Members with unknown stream identities.
    unknown_streams: Vec<(String, Vec<u32>)>,
}

impl PackageResidue {
    /// Adds the residue of member `name`.
    pub(crate) fn absorb(&mut self, name: &str, residue: &MemberResidue) {
        self.members += 1;
        self.total.merge(residue);
        for reason in &residue.failed_streams {
            self.failures.push((name.to_owned(), reason.clone()));
        }
        if !residue.unknown_streams.is_empty() {
            self.unknown_streams
                .push((name.to_owned(), residue.unknown_streams.clone()));
        }
    }

    /// One note per kind of geometry-member content the model does not
    /// carry.
    pub(crate) fn notes(&self) -> Vec<String> {
        let total = &self.total;
        let mut notes = Vec::new();
        for (member, reason) in &self.failures {
            notes.push(format!("geometry member {member:?}: {reason}"));
        }
        for (member, ids) in &self.unknown_streams {
            let ids = ids
                .iter()
                .map(|id| format!("{id:#010x}"))
                .collect::<Vec<_>>()
                .join(", ");
            notes.push(format!(
                "geometry member {member:?} carries streams of undefined identity {ids}"
            ));
        }
        if !total.attribute_records.is_empty() {
            notes.push(format!(
                "attribute-stream records outside the appearance records were not transferred: \
                 {} (feature identifiers, layers, and per-face attributes)",
                total.attribute_records.describe()
            ));
        }
        let appearance_defects = total.appearance_orphan_values
            + total.appearance_redefinitions
            + total.appearance_unresolved;
        if appearance_defects > 0 {
            notes.push(format!(
                "{} appearance values without a following reference, {} repeated definitions \
                 of one base index, and {} patch appearances with no defined appearance were \
                 not transferred",
                total.appearance_orphan_values,
                total.appearance_redefinitions,
                total.appearance_unresolved
            ));
        }
        if total.appearance_tails > 0 {
            notes.push(format!(
                "{} appearance references carry a 17-byte tail whose meaning is an open item; \
                 the tails were not transferred",
                total.appearance_tails
            ));
        }
        if total.patch_headers > 0 {
            notes.push(format!(
                "{} tessellation patch headers carry face_ref, flag, and refs fields whose \
                 meaning is an open item; the fields were not transferred",
                total.patch_headers
            ));
        }
        if !total.surface_records.is_empty() {
            notes.push(format!(
                "surface-tessellation records outside the patch, vertex, and triangle records \
                 were not transferred: {}",
                total.surface_records.describe()
            ));
        }
        if total.texture_vertices > 0 {
            notes.push(format!(
                "{} tessellation vertices carry texture coordinates; the texture binding is an \
                 open item, so the coordinates were not transferred",
                total.texture_vertices
            ));
        }
        if total.edge_polylines > 0 || total.edge_index_tables > 0 || !total.edge_records.is_empty()
        {
            notes.push(format!(
                "edge tessellation was decoded but not transferred: {} edge polylines with {} \
                 points and {} segments, {} edge index tables, and other records {}; the \
                 document carries no edge display polylines",
                total.edge_polylines,
                total.edge_points,
                total.edge_segments,
                total.edge_index_tables,
                if total.edge_records.is_empty() {
                    "none".to_owned()
                } else {
                    total.edge_records.describe()
                }
            ));
        }
        if total.preambles > 0 {
            notes.push(format!(
                "{} of {} geometry members carry the 19-byte preamble block whose fields are an \
                 open item; the block was not transferred",
                total.preambles, self.members
            ));
        }
        notes
    }
}
