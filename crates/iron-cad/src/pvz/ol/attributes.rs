//! The attribute stream (spec 5): appearance values, appearance references,
//! and the appearance table a tessellation patch indexes.
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `ol/attributes.rs`. The code was
//! modified: `Cursor` and `Fault` for `View` and `CodecError`; the 56-byte
//! values record is read field by field in its stored order.

use super::MemberResidue;
use super::tlv::{self, Record};
use crate::pvz::cursor::{Cursor, Res, bad, index_from_u32};
use crate::pvz::layout::{appearance_values, token};
use std::collections::BTreeMap;
use std::collections::btree_map::Entry;

/// Tag of the texture reference that can stand between appearance values and
/// their appearance reference (5.3).
const TEXTURE_REFERENCE: u32 = 6;
/// Bytes of the `tail` of an appearance reference (5.2).
const REFERENCE_TAIL_LEN: usize = 17;

/// The colour and shading values of one appearance (5.1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct AppearanceValues {
    pub(crate) base: [f32; 3],
    pub(crate) diffuse: [f32; 3],
    pub(crate) specular: [f32; 3],
    pub(crate) shininess: f32,
    pub(crate) emissive: [f32; 3],
    pub(crate) opacity: f32,
}

/// One defined appearance: its values and the name of its defining
/// reference.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Appearance {
    pub(crate) name: String,
    pub(crate) values: AppearanceValues,
}

/// The appearance table of one member (5.3).
#[derive(Debug, Default)]
pub(crate) struct AppearanceTable {
    /// `base_index` of each tag-7 record, in stored order.
    entries: Vec<u32>,
    /// The appearance defined for each `base_index`.
    pub(crate) defined: BTreeMap<u32, Appearance>,
}

impl AppearanceTable {
    /// The `base_index` whose appearance table entry `index` names, when the
    /// entry exists and its appearance is defined.
    pub(crate) fn resolve(&self, index: u32) -> Option<u32> {
        self.entries
            .get(index_from_u32(index))
            .copied()
            .filter(|base| self.defined.contains_key(base))
    }
}

/// Reads the attribute stream.
pub(crate) fn read(
    mut stream: Cursor<'_>,
    stream_id: u32,
    residue: &mut MemberResidue,
) -> Res<AppearanceTable> {
    tlv::stream_index(&mut stream, stream_id)?;
    let mut table = AppearanceTable::default();
    let mut pending: Option<AppearanceValues> = None;
    while let Some(record) = tlv::next(&mut stream)? {
        let values = pending.take();
        match record.tag {
            tag if tag == u32::from(token::ATTR_APPEARANCE_VALUES)
                && record.payload.len() == appearance_values::LEN =>
            {
                if values.is_some() {
                    residue.appearance_orphan_values += 1;
                }
                pending = Some(read_values(record.payload)?);
            }
            tag if tag == u32::from(token::ATTR_APPEARANCE_REFERENCE) => {
                table_reference(&mut table, record, values, residue)?;
            }
            TEXTURE_REFERENCE => {
                pending = values;
                residue.attribute_records.count(record.tag);
            }
            _ if record.is_terminator() => {
                if values.is_some() {
                    residue.appearance_orphan_values += 1;
                }
            }
            tag => {
                if values.is_some() {
                    residue.appearance_orphan_values += 1;
                }
                residue.attribute_records.count(tag);
            }
        }
    }
    if pending.is_some() {
        residue.appearance_orphan_values += 1;
    }
    Ok(table)
}

fn table_reference(
    table: &mut AppearanceTable,
    record: Record<'_>,
    values: Option<AppearanceValues>,
    residue: &mut MemberResidue,
) -> Res<()> {
    let mut payload = Cursor::new(record.payload);
    let name_len = index_from_u32(payload.u32()?);
    let name_bytes = payload.take(name_len)?;
    let base_index = payload.u32()?;
    if payload.remaining() != REFERENCE_TAIL_LEN {
        return Err(bad(format!(
            "an appearance reference has a {}-byte tail",
            payload.remaining()
        )));
    }
    residue.appearance_tails += 1;
    table.entries.push(base_index);
    let Some(values) = values else {
        return Ok(());
    };
    let name_end = name_bytes
        .iter()
        .position(|byte| *byte == 0)
        .unwrap_or(name_bytes.len());
    let name = String::from_utf8_lossy(name_bytes.get(..name_end).unwrap_or_default()).into_owned();
    match table.defined.entry(base_index) {
        Entry::Occupied(_) => residue.appearance_redefinitions += 1,
        Entry::Vacant(slot) => {
            slot.insert(Appearance { name, values });
        }
    }
    Ok(())
}

fn read_values(payload: &[u8]) -> Res<AppearanceValues> {
    let mut view = Cursor::new(payload);
    Ok(AppearanceValues {
        base: view.f32x3()?,
        diffuse: view.f32x3()?,
        specular: view.f32x3()?,
        shininess: view.f32()?,
        emissive: view.f32x3()?,
        opacity: view.f32()?,
    })
}
