//! The element grammar of every expanded PVS stream (spec 3.4).
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `pvs/element.rs`. The code was modified:
//! an element's payload is a slice, and the element count and nesting depth
//! are held to the read's [`Budget`] (cadmpeg's `DecodeContext` limits).

use crate::pvz::cursor::{Budget, Cursor, Res, bad, limit};
use crate::pvz::layout::token;

/// Bit 7 of a descriptor: a child list follows the payload.
const CHILD_LIST: u8 = 0x80;

/// One element: its family, descriptor, optional type, payload, and child
/// list.
#[derive(Debug)]
pub(crate) struct Element<'a> {
    pub(crate) family: u8,
    pub(crate) descriptor: u8,
    /// The type field, when the descriptor selects one.
    pub(crate) kind: Option<u16>,
    pub(crate) payload: &'a [u8],
    /// The child list, when the descriptor selects one.
    pub(crate) children: Option<Vec<Element<'a>>>,
}

impl<'a> Element<'a> {
    /// Reads the one element that fills `stream` exactly.
    pub(crate) fn read_stream(budget: &Budget, stream: &'a [u8]) -> Res<Self> {
        let mut view = Cursor::new(stream);
        let element = read_element(budget, &mut view, 0)?
            .ok_or_else(|| bad("PVS stream holds a child-list terminator, not an element"))?;
        if !view.is_empty() {
            return Err(bad(format!(
                "PVS stream leaves {} bytes after its root element",
                view.remaining()
            )));
        }
        Ok(element)
    }

    /// The child list, empty for a descriptor without one.
    pub(crate) fn children(&self) -> &[Element<'a>] {
        self.children.as_deref().unwrap_or_default()
    }

    /// Whether the element is `family` with `descriptor` and type `kind`.
    pub(crate) fn is(&self, family: u8, descriptor: u8, kind: Option<u16>) -> bool {
        self.family == family && self.descriptor == descriptor && self.kind == kind
    }
}

/// The optional parts one descriptor selects.
struct Descriptor {
    length_width: usize,
    type_width: usize,
    children: bool,
}

/// The parts of a defined descriptor value.
fn descriptor(value: u8) -> Option<Descriptor> {
    let (length_width, type_width) = match value {
        token::DESC_U8_LENGTH | token::DESC_U8_LENGTH_CHILDREN => (1, 0),
        token::DESC_U16_LENGTH => (2, 0),
        token::DESC_U8_LENGTH_U8_TYPE | token::DESC_U8_LENGTH_U8_TYPE_CHILDREN => (1, 1),
        token::DESC_U8_LENGTH_U16_TYPE => (1, 2),
        token::DESC_CHILDREN => (0, 0),
        _ => return None,
    };
    Some(Descriptor {
        length_width,
        type_width,
        children: value & CHILD_LIST != 0,
    })
}

/// Reads one element, or `None` at the `00 00` that closes a child list.
fn read_element<'a>(
    budget: &Budget,
    view: &mut Cursor<'a>,
    depth: usize,
) -> Res<Option<Element<'a>>> {
    let start = view.position();
    let family = view.u8()?;
    let descriptor_byte = view.u8()?;
    if family == 0 && descriptor_byte == 0 {
        return Ok(None);
    }
    budget.element(1)?;
    let parts = descriptor(descriptor_byte).ok_or_else(|| {
        bad(format!(
            "PVS element at offset {start} has undefined descriptor {descriptor_byte:#04x}"
        ))
    })?;
    let length = match parts.length_width {
        0 => 0,
        1 => usize::from(view.u8()?),
        _ => usize::from(view.u16()?),
    };
    let kind = match parts.type_width {
        0 => None,
        1 => Some(u16::from(view.u8()?)),
        _ => Some(view.u16()?),
    };
    let payload = view.take(length)?;
    let children = if parts.children {
        if depth >= budget.limits.depth {
            return Err(limit(format!(
                "PVS elements nest deeper than {}",
                budget.limits.depth
            )));
        }
        let mut children = Vec::new();
        while let Some(child) = read_element(budget, view, depth + 1)? {
            children.push(child);
        }
        Some(children)
    } else {
        None
    };
    Ok(Some(Element {
        family,
        descriptor: descriptor_byte,
        kind,
        payload,
        children,
    }))
}
