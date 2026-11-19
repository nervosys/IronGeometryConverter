//! Value representations: a field's 64-bit rep, and what it unpacks to.
//!
//! Follows cadmpeg-codec-usd 0.6.12 `usdc/value.rs` (spec sections 9.6 and
//! 9.7). The code was modified: cadmpeg unpacks every field of every spec
//! into the value syntax of its text grammar; this unpacks one value on
//! demand into a [`Datum`] of flat numbers, text or path indices, charges
//! what it builds to the read's [`Budget`], and reads a time-sampled value as
//! its first sample plus the sample count. Dictionaries, splines, array
//! edits and the list operations of tokens, strings and integers are not
//! read (they are named in [`Datum::Unread`]); nothing the scene needs is in
//! them.
//!
//! A representation holds flag bits (array, inlined, compressed, array edit),
//! a type byte, and a payload that is the value itself or the layer offset of
//! its bytes.

use super::cursor::{Budget, Cursor, filled, malformed, malformed_at};
use super::integers::{self, Width};
use super::sections::{Layer, Version};
use iron_core::Result;

/// Representation bit: the value is an array.
const ARRAY_BIT: u64 = 1 << 63;
/// Representation bit: the payload holds the value.
const INLINED_BIT: u64 = 1 << 62;
/// Representation bit: the array is compressed.
const COMPRESSED_BIT: u64 = 1 << 61;
/// Representation bit: the value is an array edit.
const ARRAY_EDIT_BIT: u64 = 1 << 60;
/// Position of the type byte.
const TYPE_SHIFT: u32 = 48;
/// The payload bits.
const PAYLOAD_MASK: u64 = (1 << 48) - 1;
/// Representation bits 56 to 59, which no field uses.
const UNUSED_BITS: u64 = 0xF << 56;
/// The low 32 bits of a payload, which hold an inlined value.
const INLINE_MASK: u64 = 0xFFFF_FFFF;
/// Arrays shorter than this are stored uncompressed under the compressed bit.
const MIN_COMPRESSED_ARRAY: usize = 16;
/// The legacy `config` variability, read as `uniform`.
const LEGACY_CONFIG_VARIABILITY: u32 = 2;
/// Nesting of values inside values (boxed values, time samples).
const MAX_DEPTH: usize = 8;

const RANK_REMOVED: Version = [0, 5, 0];
const COMPRESSED_INTEGERS: Version = [0, 5, 0];
const COMPRESSED_REALS: Version = [0, 6, 0];
const WIDE_ARRAY_SIZE: Version = [0, 7, 0];
const PAYLOAD_OFFSET: Version = [0, 8, 0];

/// List-operation header bits (spec section 9.7).
const LIST_EXPLICIT: u8 = 1;
const LIST_EXPLICIT_ITEMS: u8 = 1 << 1;
const LIST_ADDED: u8 = 1 << 2;
const LIST_DELETED: u8 = 1 << 3;
const LIST_ORDERED: u8 = 1 << 4;
const LIST_PREPENDED: u8 = 1 << 5;
const LIST_APPENDED: u8 = 1 << 6;

/// The binary form of one value component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Component {
    Bool,
    U8,
    I32,
    U32,
    I64,
    U64,
    F16,
    F32,
    F64,
    /// A string index.
    String,
    /// A token index.
    Token,
    /// An asset path: a token index when inlined, a string index in an array.
    Asset,
}

impl Component {
    const fn size(self) -> usize {
        match self {
            Self::Bool | Self::U8 => 1,
            Self::F16 => 2,
            Self::I32 | Self::U32 | Self::F32 | Self::String | Self::Token | Self::Asset => 4,
            Self::I64 | Self::U64 | Self::F64 => 8,
        }
    }

    const fn width(self) -> Width {
        match self {
            Self::I64 | Self::U64 => Width::Bits64,
            _ => Width::Bits32,
        }
    }

    const fn is_real(self) -> bool {
        matches!(self, Self::F16 | Self::F32 | Self::F64)
    }

    const fn is_integer(self) -> bool {
        matches!(
            self,
            Self::U8 | Self::I32 | Self::U32 | Self::I64 | Self::U64
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Shape {
    Scalar,
    Vector(usize),
    /// Stored `(i, j, k, real)`; read as `(real, i, j, k)`.
    Quaternion,
    Matrix(usize),
}

impl Shape {
    const fn components(self) -> usize {
        match self {
            Self::Scalar => 1,
            Self::Vector(count) => count,
            Self::Quaternion => 4,
            Self::Matrix(rows) => rows * rows,
        }
    }
}

/// A value type of the type table that holds numbers, flags or text.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Kind {
    component: Component,
    shape: Shape,
}

const fn kind(component: Component, shape: Shape) -> Kind {
    Kind { component, shape }
}

/// The value type of type number `ty`, when it is a plain value.
fn value_kind(ty: u8) -> Option<Kind> {
    use Component as C;
    use Shape::{Matrix, Quaternion, Scalar, Vector};
    Some(match ty {
        1 => kind(C::Bool, Scalar),
        2 => kind(C::U8, Scalar),
        3 => kind(C::I32, Scalar),
        4 => kind(C::U32, Scalar),
        5 => kind(C::I64, Scalar),
        6 => kind(C::U64, Scalar),
        7 => kind(C::F16, Scalar),
        8 => kind(C::F32, Scalar),
        9 => kind(C::F64, Scalar),
        10 => kind(C::String, Scalar),
        11 => kind(C::Token, Scalar),
        12 => kind(C::Asset, Scalar),
        13 => kind(C::F64, Matrix(2)),
        14 => kind(C::F64, Matrix(3)),
        15 => kind(C::F64, Matrix(4)),
        16 => kind(C::F64, Quaternion),
        17 => kind(C::F32, Quaternion),
        18 => kind(C::F16, Quaternion),
        19 => kind(C::F64, Vector(2)),
        20 => kind(C::F32, Vector(2)),
        21 => kind(C::F16, Vector(2)),
        22 => kind(C::I32, Vector(2)),
        23 => kind(C::F64, Vector(3)),
        24 => kind(C::F32, Vector(3)),
        25 => kind(C::F16, Vector(3)),
        26 => kind(C::I32, Vector(3)),
        27 => kind(C::F64, Vector(4)),
        28 => kind(C::F32, Vector(4)),
        29 => kind(C::F16, Vector(4)),
        30 => kind(C::I32, Vector(4)),
        56 => kind(C::F64, Scalar),
        57 => kind(C::String, Scalar),
        _ => return None,
    })
}

/// One operation of a list operation.
#[derive(Debug, Clone, PartialEq, Default)]
pub(crate) struct ListOp<T> {
    /// The explicit list, when the operation states one.
    pub(crate) explicit: Option<Vec<T>>,
    pub(crate) deleted: Vec<T>,
    pub(crate) added: Vec<T>,
    pub(crate) prepended: Vec<T>,
    pub(crate) appended: Vec<T>,
}

impl<T: Clone + PartialEq> ListOp<T> {
    /// The list that results from applying this operation to `list`.
    pub(crate) fn apply(&self, list: Vec<T>) -> Vec<T> {
        if let Some(explicit) = &self.explicit {
            return explicit.clone();
        }
        let mut out = list;
        out.retain(|item| !self.deleted.contains(item));
        for item in &self.added {
            if !out.contains(item) {
                out.push(item.clone());
            }
        }
        for item in self.prepended.iter().rev() {
            out.retain(|x| x != item);
            out.insert(0, item.clone());
        }
        for item in &self.appended {
            out.retain(|x| x != item);
            out.push(item.clone());
        }
        out
    }
}

/// A reference or payload to a prim of a layer.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Reference {
    /// The asset path; empty for a reference within the layer.
    pub(crate) asset: String,
    /// The path index of the target prim, when the reference names one.
    pub(crate) prim: Option<usize>,
}

/// A decoded field value.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Datum {
    Bool(Vec<bool>),
    /// Integers, scalar or array, vector components flat.
    Int(Vec<i64>),
    /// Reals, scalar or array, vector and matrix components flat, a
    /// quaternion as `(real, i, j, k)`.
    Real(Vec<f64>),
    /// Strings, tokens and asset paths, scalar or array.
    Text(Vec<String>),
    /// A list operation over path indices.
    Paths(ListOp<usize>),
    /// A list operation over references or payloads.
    References(ListOp<Reference>),
    Specifier(u32),
    Variability(u32),
    /// Variant selections: set and variant name.
    Selections(Vec<(String, String)>),
    /// Time samples: how many, and the earliest sample.
    Samples {
        count: usize,
        first: Option<Box<Datum>>,
    },
    /// A value block: the attribute has no value.
    Block,
    /// A value of a type this reader does not decode, named for the note.
    Unread(&'static str),
}

impl Datum {
    pub(crate) fn reals(&self) -> Option<&[f64]> {
        match self {
            Self::Real(v) => Some(v),
            _ => None,
        }
    }

    /// Numbers of either kind as reals.
    pub(crate) fn numbers(&self) -> Option<Vec<f64>> {
        match self {
            Self::Real(v) => Some(v.clone()),
            Self::Int(v) => Some(v.iter().map(|i| *i as f64).collect()),
            Self::Bool(v) => Some(v.iter().map(|b| f64::from(u8::from(*b))).collect()),
            _ => None,
        }
    }

    pub(crate) fn texts(&self) -> Option<&[String]> {
        match self {
            Self::Text(v) => Some(v),
            _ => None,
        }
    }

    pub(crate) fn text(&self) -> Option<&str> {
        self.texts()?.first().map(String::as_str)
    }
}

/// The binary16 value `bits` as binary64.
pub(crate) fn half(bits: u16) -> f64 {
    let sign = if bits & 0x8000 == 0 { 1.0 } else { -1.0 };
    let exponent = (bits >> 10) & 0x1F;
    let mantissa = f64::from(bits & 0x3FF);
    let magnitude = match exponent {
        0 => mantissa * 2.0_f64.powi(-24),
        0x1F if mantissa == 0.0 => f64::INFINITY,
        0x1F => f64::NAN,
        _ => (mantissa + 1024.0) * 2.0_f64.powi(i32::from(exponent) - 25),
    };
    sign * magnitude
}

/// Reads representations of one layer.
pub(crate) struct Values<'s, 'a> {
    layer: &'s Layer<'a>,
    budget: &'s Budget,
}

impl<'s, 'a> Values<'s, 'a> {
    pub(crate) fn new(layer: &'s Layer<'a>, budget: &'s Budget) -> Self {
        Self { layer, budget }
    }

    fn version(&self) -> Version {
        self.layer.version
    }

    fn token(&self, index: u64) -> Result<String> {
        usize::try_from(index)
            .ok()
            .and_then(|i| self.layer.tokens.get(i))
            .cloned()
            .ok_or_else(|| malformed("corrupt USDC value: a token index exceeds the token table"))
    }

    fn string(&self, index: u64) -> Result<String> {
        let token = usize::try_from(index)
            .ok()
            .and_then(|i| self.layer.strings.get(i))
            .copied()
            .ok_or_else(|| {
                malformed("corrupt USDC value: a string index exceeds the string table")
            })?;
        self.token(token as u64)
    }

    /// The path index `index`, when it names a path of the layer.
    fn path(&self, index: u64) -> Option<usize> {
        let i = usize::try_from(index).ok()?;
        matches!(self.layer.paths.get(i), Some(Some(_))).then_some(i)
    }

    /// A cursor at the layer offset `offset`.
    fn at(&self, offset: u64) -> Result<Cursor<'a>> {
        let offset = usize::try_from(offset)
            .map_err(|_| malformed("corrupt USDC value: a value offset is out of range"))?;
        Cursor::at(self.layer.data, offset)
    }

    fn charge(&self, elements: usize, size: usize) -> Result<()> {
        self.budget.charge(elements, size, "a value")
    }

    /// One element of text of `component`, from a stored index.
    fn text_of(&self, component: Component, index: u32) -> Result<String> {
        match component {
            Component::Token => self.token(u64::from(index)),
            _ => self.string(u64::from(index)),
        }
    }

    /// `count` elements of `kind` at the cursor, flattened.
    fn elements(&self, cur: &mut Cursor<'_>, count: u64, kind: Kind) -> Result<Datum> {
        let width = kind.shape.components();
        let size = kind
            .component
            .size()
            .checked_mul(width)
            .ok_or_else(|| malformed("corrupt USDC value: an element size overflows"))?;
        let count = cur.counted(count, size)?;
        let total = count
            .checked_mul(width)
            .ok_or_else(|| malformed("corrupt USDC value: an array size overflows"))?;
        let c = kind.component;
        self.charge(total, 8)?;
        let mut datum = if c.is_real() {
            let mut out = filled(total, 0.0_f64)?;
            for slot in &mut out {
                *slot = match c {
                    Component::F16 => half(cur.u16()?),
                    Component::F32 => f64::from(cur.f32()?),
                    _ => cur.f64()?,
                };
            }
            Datum::Real(out)
        } else if c.is_integer() {
            let mut out = filled(total, 0_i64)?;
            for slot in &mut out {
                *slot = match c {
                    Component::U8 => i64::from(cur.u8()?),
                    Component::I32 => i64::from(cur.i32()?),
                    Component::U32 => i64::from(cur.u32()?),
                    Component::I64 => cur.i64()?,
                    _ => cur.u64()? as i64,
                };
            }
            Datum::Int(out)
        } else if c == Component::Bool {
            let mut out = filled(total, false)?;
            for slot in &mut out {
                *slot = cur.u8()? != 0;
            }
            Datum::Bool(out)
        } else {
            let mut out = Vec::with_capacity(total);
            for _ in 0..total {
                out.push(self.text_of(c, cur.u32()?)?);
            }
            Datum::Text(out)
        };
        // A quaternion is stored imaginary part first.
        if kind.shape == Shape::Quaternion
            && let Datum::Real(values) = &mut datum
        {
            values.chunks_mut(4).for_each(|chunk| chunk.rotate_right(1));
        }
        Ok(datum)
    }

    /// A component held in the low 32 bits of a payload.
    fn inline_component(&self, bits: u32, component: Component) -> Result<Datum> {
        let bytes = bits.to_le_bytes();
        Ok(match component {
            Component::Bool => Datum::Bool(vec![bytes[0] != 0]),
            Component::U8 => Datum::Int(vec![i64::from(bytes[0])]),
            Component::I32 | Component::I64 => Datum::Int(vec![i64::from(bits.cast_signed())]),
            Component::U32 | Component::U64 => Datum::Int(vec![i64::from(bits)]),
            Component::F16 => Datum::Real(vec![half((bits & 0xFFFF) as u16)]),
            Component::F32 | Component::F64 => Datum::Real(vec![f64::from(f32::from_bits(bits))]),
            Component::String => Datum::Text(vec![self.string(u64::from(bits))?]),
            Component::Token | Component::Asset => Datum::Text(vec![self.token(u64::from(bits))?]),
        })
    }

    /// A scalar of `kind`, inlined or at its offset.
    fn scalar(&self, rep: u64, kind: Kind) -> Result<Datum> {
        let payload = rep & PAYLOAD_MASK;
        let low = (payload & INLINE_MASK) as u32;
        let always_inlined = kind.shape == Shape::Scalar
            && (kind.component.size() <= 4 || kind.component == Component::Asset);
        if always_inlined {
            return self.inline_component(low, kind.component);
        }
        if rep & INLINED_BIT != 0 {
            let small = low.to_le_bytes().map(u8::cast_signed);
            let integral = matches!(kind.component, Component::I32 | Component::I64);
            let small_value = |value: i8| (integral, f64::from(value));
            let pack = |values: Vec<(bool, f64)>| {
                if integral {
                    Datum::Int(values.into_iter().map(|(_, v)| v as i64).collect())
                } else {
                    Datum::Real(values.into_iter().map(|(_, v)| v).collect())
                }
            };
            return Ok(match kind.shape {
                Shape::Scalar => self.inline_component(low, kind.component)?,
                Shape::Vector(count) => pack(
                    small
                        .iter()
                        .take(count)
                        .map(|value| small_value(*value))
                        .collect(),
                ),
                Shape::Matrix(rows) => {
                    let mut components = Vec::with_capacity(rows * rows);
                    for row in 0..rows {
                        for column in 0..rows {
                            components.push(if row == column {
                                small
                                    .get(row)
                                    .map_or((integral, 1.0), |value| small_value(*value))
                            } else {
                                (integral, 0.0)
                            });
                        }
                    }
                    pack(components)
                }
                Shape::Quaternion => {
                    return Err(malformed("corrupt USDC value: a quaternion is inlined"));
                }
            });
        }
        let mut cur = self.at(payload)?;
        self.elements(&mut cur, 1, kind)
    }

    /// The element count of an array.
    fn array_size(&self, cur: &mut Cursor<'_>) -> Result<u64> {
        Ok(if self.version() < WIDE_ARRAY_SIZE {
            u64::from(cur.u32()?)
        } else {
            cur.u64()?
        })
    }

    /// An empty array of the class of `kind`.
    fn empty(kind: Kind) -> Datum {
        let c = kind.component;
        if c.is_real() {
            Datum::Real(Vec::new())
        } else if c.is_integer() {
            Datum::Int(Vec::new())
        } else if c == Component::Bool {
            Datum::Bool(Vec::new())
        } else {
            Datum::Text(Vec::new())
        }
    }

    fn array(&self, rep: u64, kind: Kind) -> Result<Datum> {
        let payload = rep & PAYLOAD_MASK;
        if payload == 0 {
            return Ok(Self::empty(kind));
        }
        let mut cur = self.at(payload)?;
        if self.version() < RANK_REMOVED {
            cur.u32()?;
        }
        let count = self.array_size(&mut cur)?;
        let compressed = rep & COMPRESSED_BIT != 0;
        let scalar = kind.shape == Shape::Scalar;
        let integers = kind.component.is_integer()
            && kind.component != Component::U8
            && scalar
            && kind.component != Component::Bool;
        let reals = kind.component.is_real() && scalar;
        let compressed_integers = compressed && integers && self.version() >= COMPRESSED_INTEGERS;
        let compressed_reals = compressed && reals && self.version() >= COMPRESSED_REALS;
        if !(compressed_integers || compressed_reals)
            || usize::try_from(count).is_ok_and(|count| count < MIN_COMPRESSED_ARRAY)
        {
            return self.elements(&mut cur, count, kind);
        }
        // A compressed sequence codes each element in at least two bits,
        // which the LZ4 framing expands at most 255 times per input byte.
        let count = usize::try_from(count)
            .ok()
            .filter(|count| {
                cur.remaining()
                    .checked_mul(255)
                    .is_none_or(|reach| *count / 4 <= reach)
            })
            .ok_or_else(|| malformed("corrupt USDC value: a compressed array exceeds the layer"))?;
        if compressed_integers {
            let values = integers::read(&mut cur, count, kind.component.width(), self.budget)?;
            return Ok(Datum::Int(match kind.component {
                Component::U32 => values.into_iter().map(|v| v.rem_euclid(1 << 32)).collect(),
                _ => values,
            }));
        }
        match cur.u8()? {
            b'i' => {
                let values = integers::read(&mut cur, count, Width::Bits32, self.budget)?;
                self.charge(count, 8)?;
                Ok(Datum::Real(values.into_iter().map(|v| v as f64).collect()))
            }
            b't' => {
                let table_size = u64::from(cur.u32()?);
                let table = match self.elements(&mut cur, table_size, kind)? {
                    Datum::Real(values) => values,
                    _ => return Err(malformed("corrupt USDC value: a real table holds integers")),
                };
                let indices = integers::read(&mut cur, count, Width::Bits32, self.budget)?;
                self.charge(count, 8)?;
                indices
                    .into_iter()
                    .map(|index| {
                        usize::try_from(index)
                            .ok()
                            .and_then(|index| table.get(index))
                            .copied()
                            .ok_or_else(|| {
                                malformed("corrupt USDC value: a table index exceeds the table")
                            })
                    })
                    .collect::<Result<Vec<f64>>>()
                    .map(Datum::Real)
            }
            _ => Err(malformed(
                "corrupt USDC value: a compressed real array has no known code",
            )),
        }
    }

    fn u32_vector(&self, cur: &mut Cursor<'_>) -> Result<Vec<u32>> {
        let count = cur.count(4)?;
        self.charge(count, 4)?;
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            out.push(cur.u32()?);
        }
        Ok(out)
    }

    /// A value stated as a relative offset to its representation.
    fn boxed(&self, cur: &mut Cursor<'a>, depth: usize) -> Result<Datum> {
        let target = self.relative(cur)?;
        let rep = self.at(target as u64)?.u64()?;
        self.unpack_at(rep, depth + 1)
    }

    /// The layer offset a relative offset at the cursor names.
    fn relative(&self, cur: &mut Cursor<'_>) -> Result<usize> {
        let start = cur.pos();
        let offset = cur.i64()?;
        i64::try_from(start)
            .ok()
            .and_then(|start| start.checked_add(offset))
            .and_then(|target| usize::try_from(target).ok())
            .ok_or_else(|| malformed_at(start, "a value offset is out of range"))
    }

    fn reference(&self, cur: &mut Cursor<'_>, payload: bool) -> Result<Reference> {
        let asset = self.string(u64::from(cur.u32()?))?;
        let prim = self.path(u64::from(cur.u32()?));
        if !payload || self.version() >= PAYLOAD_OFFSET {
            // The layer offset and scale.
            cur.f64()?;
            cur.f64()?;
        }
        if !payload {
            // Custom data: a count, then a key and an offset each.
            let entries = cur.count(12)?;
            cur.take(entries * 12)?;
        }
        Ok(Reference { asset, prim })
    }

    fn path_list_op(&self, cur: &mut Cursor<'_>) -> Result<ListOp<usize>> {
        self.list_op(cur, |this, cur| {
            Ok(this.path(u64::from(cur.u32()?)).unwrap_or(usize::MAX))
        })
        .map(|mut op| {
            // An index naming no path names nothing.
            for list in [
                &mut op.deleted,
                &mut op.added,
                &mut op.prepended,
                &mut op.appended,
            ] {
                list.retain(|p| *p != usize::MAX);
            }
            if let Some(e) = &mut op.explicit {
                e.retain(|p| *p != usize::MAX);
            }
            op
        })
    }

    fn list_op<T>(
        &self,
        cur: &mut Cursor<'_>,
        item: impl Fn(&Self, &mut Cursor<'_>) -> Result<T>,
    ) -> Result<ListOp<T>> {
        let header = cur.u8()?;
        let read = |cur: &mut Cursor<'_>| -> Result<Vec<T>> {
            let count = cur.count(4)?;
            self.charge(count, 16)?;
            let mut items = Vec::with_capacity(count.min(1 << 16));
            for _ in 0..count {
                items.push(item(self, cur)?);
            }
            Ok(items)
        };
        let mut op = ListOp {
            explicit: None,
            deleted: Vec::new(),
            added: Vec::new(),
            prepended: Vec::new(),
            appended: Vec::new(),
        };
        let mut explicit = None;
        if header & LIST_EXPLICIT_ITEMS != 0 {
            explicit = Some(read(cur)?);
        }
        if header & LIST_ADDED != 0 {
            op.added = read(cur)?;
        }
        if header & LIST_PREPENDED != 0 {
            op.prepended = read(cur)?;
        }
        if header & LIST_APPENDED != 0 {
            op.appended = read(cur)?;
        }
        if header & LIST_DELETED != 0 {
            op.deleted = read(cur)?;
        }
        if header & LIST_ORDERED != 0 {
            read(cur)?;
        }
        if header & LIST_EXPLICIT != 0 {
            op.explicit = Some(explicit.unwrap_or_default());
        }
        Ok(op)
    }

    fn time_samples(&self, cur: &mut Cursor<'a>, depth: usize) -> Result<Datum> {
        // The times' representation, where the first offset points, is
        // followed by the offset of the sample representations.
        let at = self.relative(cur)?;
        let mut cur = self.at(at as u64)?;
        let rep = cur.u64()?;
        let times = match self.unpack_at(rep, depth + 1)? {
            Datum::Real(times) => times,
            _ => {
                return Err(malformed(
                    "corrupt USDC value: the sample times are not doubles",
                ));
            }
        };
        let target = self.relative(&mut cur)?;
        let mut cur = self.at(target as u64)?;
        let count = cur.count(8)?;
        if count != times.len() {
            return Err(malformed(
                "corrupt USDC value: the sample times and values differ in count",
            ));
        }
        // Only the earliest sample is read: the rest is animation.
        let earliest = times
            .iter()
            .enumerate()
            .filter(|(_, t)| !t.is_nan())
            .min_by(|a, b| a.1.total_cmp(b.1))
            .map(|(i, _)| i);
        let first = match earliest {
            Some(i) => {
                let mut at = Cursor::at(self.layer.data, cur.pos() + i * 8)?;
                let rep = at.u64()?;
                Some(Box::new(self.unpack_at(rep, depth + 1)?))
            }
            None => None,
        };
        Ok(Datum::Samples { count, first })
    }

    /// Reads the value representation `rep`.
    pub(crate) fn unpack(&self, rep: u64) -> Result<Datum> {
        self.unpack_at(rep, 0)
    }

    fn unpack_at(&self, rep: u64, depth: usize) -> Result<Datum> {
        if depth > MAX_DEPTH {
            return Err(malformed("corrupt USDC value: values nest too deeply"));
        }
        if rep & UNUSED_BITS != 0 {
            return Err(malformed(
                "corrupt USDC value: a value representation sets bits 56 to 59",
            ));
        }
        let ty = ((rep >> TYPE_SHIFT) & 0xFF) as u8;
        let payload = rep & PAYLOAD_MASK;
        let low = (payload & INLINE_MASK) as u32;
        if rep & ARRAY_EDIT_BIT != 0 {
            return Ok(Datum::Unread("array edit"));
        }
        if let Some(kind) = value_kind(ty) {
            return if rep & ARRAY_BIT != 0 {
                self.array(rep, kind)
            } else {
                self.scalar(rep, kind)
            };
        }
        let inlined = rep & INLINED_BIT != 0;
        Ok(match ty {
            31 => Datum::Unread("dictionary"),
            34 => Datum::Paths(self.path_list_op(&mut self.at(payload)?)?),
            35 | 55 => Datum::References(self.list_op(&mut self.at(payload)?, |this, cur| {
                this.reference(cur, ty == 55)
            })?),
            32 | 33 | 36..=39 => Datum::Unread("token, string or integer list operation"),
            40 => {
                let mut cur = self.at(payload)?;
                let items = self.u32_vector(&mut cur)?;
                Datum::Int(items.into_iter().map(i64::from).collect())
            }
            41 => {
                let mut cur = self.at(payload)?;
                let items = self.u32_vector(&mut cur)?;
                Datum::Text(
                    items
                        .into_iter()
                        .map(|i| self.token(u64::from(i)))
                        .collect::<Result<_>>()?,
                )
            }
            42 => Datum::Specifier(low),
            43 => Datum::Unread("permission"),
            44 if low == LEGACY_CONFIG_VARIABILITY => Datum::Variability(1),
            44 => Datum::Variability(low),
            45 => {
                let mut cur = self.at(payload)?;
                let count = cur.count(8)?;
                let mut pairs = Vec::with_capacity(count.min(1 << 16));
                for _ in 0..count {
                    let set = self.string(u64::from(cur.u32()?))?;
                    let variant = self.string(u64::from(cur.u32()?))?;
                    pairs.push((set, variant));
                }
                Datum::Selections(pairs)
            }
            46 => self.time_samples(&mut self.at(payload)?, depth)?,
            47 => Datum::References({
                let mut cur = self.at(payload)?;
                let reference = self.reference(&mut cur, true)?;
                ListOp {
                    explicit: None,
                    deleted: Vec::new(),
                    added: Vec::new(),
                    prepended: vec![reference],
                    appended: Vec::new(),
                }
            }),
            48 => {
                let mut cur = self.at(payload)?;
                let count = cur.count(8)?;
                self.charge(count, 8)?;
                let mut out = filled(count, 0.0)?;
                for slot in &mut out {
                    *slot = cur.f64()?;
                }
                Datum::Real(out)
            }
            49 => Datum::Unread("layer offsets"),
            50 => {
                let mut cur = self.at(payload)?;
                let items = self.u32_vector(&mut cur)?;
                Datum::Text(
                    items
                        .into_iter()
                        .map(|i| self.string(u64::from(i)))
                        .collect::<Result<_>>()?,
                )
            }
            51 => Datum::Block,
            52 | 53 if !inlined => self.boxed(&mut self.at(payload)?, depth)?,
            58 => Datum::Unread("relocates"),
            60 => Datum::Block,
            54 => Datum::Unread("unregistered list operation"),
            59 => Datum::Unread("spline"),
            61 => Datum::Unread("duration"),
            _ => Datum::Unread("unknown value type"),
        })
    }
}
