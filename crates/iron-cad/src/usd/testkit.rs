//! A minimal USDC writer, for tests.
//!
//! Makes the crates the reader's tests read: a tree of paths with specs, each
//! spec a list of named values, in any crate version from 0.1.0 (plain
//! tables, 32-bit array counts) to 0.9.0 (compressed tables, compressed
//! integer and real arrays). It writes only what the tests need and checks
//! nothing: a test that wants a hostile crate corrupts these bytes. It
//! depends on nothing but `std`, so `iron-formats`' `usd_port` test includes
//! it by path to give cadmpeg and the port the same bytes.
//!
//! The LZ4 compressor is greedy and finds matches of at least four bytes in
//! the previous 64 KiB; the integer coder is the one the reader decodes.
#![allow(dead_code)]

use std::collections::HashMap;

// ---- LZ4 -------------------------------------------------------------------

fn push_length(out: &mut Vec<u8>, mut extra: usize) {
    while extra >= 255 {
        out.push(255);
        extra -= 255;
    }
    out.push(extra as u8);
}

/// One sequence: `literals`, then a match of `length` (>= 4) at `offset`, or
/// no match for the last sequence.
fn sequence(out: &mut Vec<u8>, literals: &[u8], m: Option<(usize, usize)>) {
    let lit = literals.len();
    let ml = m.map_or(0, |(_, len)| len - 4);
    let token = ((lit.min(15) as u8) << 4) | if m.is_some() { ml.min(15) as u8 } else { 0 };
    out.push(token);
    if lit >= 15 {
        push_length(out, lit - 15);
    }
    out.extend_from_slice(literals);
    if let Some((offset, _)) = m {
        out.extend_from_slice(&(offset as u16).to_le_bytes());
        if ml >= 15 {
            push_length(out, ml - 15);
        }
    }
}

/// An LZ4 block holding only literals.
pub fn lz4_literals(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    sequence(&mut out, data, None);
    out
}

/// An LZ4 block, with matches found greedily.
pub fn lz4_block(data: &[u8]) -> Vec<u8> {
    let n = data.len();
    let mut out = Vec::new();
    let mut table: HashMap<[u8; 4], usize> = HashMap::new();
    let (mut anchor, mut i) = (0usize, 0usize);
    while i + 12 <= n {
        let key = [data[i], data[i + 1], data[i + 2], data[i + 3]];
        let found = table.insert(key, i);
        if let Some(cand) = found.filter(|c| i - c <= 65535) {
            let mut len = 4;
            while i + len < n - 5 && data[cand + len] == data[i + len] {
                len += 1;
            }
            sequence(&mut out, &data[anchor..i], Some((i - cand, len)));
            i += len;
            anchor = i;
        } else {
            i += 1;
        }
    }
    sequence(&mut out, &data[anchor..], None);
    out
}

/// USD's framing of one block: a zero byte, then the block.
pub fn frame(block: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8];
    out.extend_from_slice(block);
    out
}

/// USD's framing of several chunks.
pub fn frame_chunks(blocks: &[Vec<u8>]) -> Vec<u8> {
    let mut out = vec![blocks.len() as u8];
    for b in blocks {
        out.extend_from_slice(&(b.len() as i32).to_le_bytes());
        out.extend_from_slice(b);
    }
    out
}

/// Compresses `data` and frames it.
pub fn compress(data: &[u8]) -> Vec<u8> {
    frame(&lz4_block(data))
}

// ---- integers --------------------------------------------------------------

/// The coded bytes of an integer sequence, before compression.
pub fn encode_ints(values: &[i64], wide: bool) -> Vec<u8> {
    let delta = |prev: i64, v: i64| -> i64 {
        if wide {
            v.wrapping_sub(prev)
        } else {
            i64::from((v as i32).wrapping_sub(prev as i32))
        }
    };
    let mut deltas = Vec::new();
    let mut prev = 0i64;
    for v in values {
        deltas.push(delta(prev, *v));
        prev = *v;
    }
    let mut counts: HashMap<i64, usize> = HashMap::new();
    for d in &deltas {
        *counts.entry(*d).or_default() += 1;
    }
    let common = deltas
        .iter()
        .copied()
        .max_by_key(|d| (counts[d], std::cmp::Reverse(*d)))
        .unwrap_or(0);
    let mut out = Vec::new();
    if wide {
        out.extend_from_slice(&common.to_le_bytes());
    } else {
        out.extend_from_slice(&(common as i32).to_le_bytes());
    }
    let mut codes = vec![0u8; (values.len() * 2).div_ceil(8)];
    let mut body = Vec::new();
    for (i, d) in deltas.iter().enumerate() {
        let code = if *d == common {
            0
        } else if wide {
            if i16::try_from(*d).is_ok() {
                body.extend_from_slice(&(*d as i16).to_le_bytes());
                1
            } else if i32::try_from(*d).is_ok() {
                body.extend_from_slice(&(*d as i32).to_le_bytes());
                2
            } else {
                body.extend_from_slice(&d.to_le_bytes());
                3
            }
        } else if i8::try_from(*d).is_ok() {
            body.push(*d as i8 as u8);
            1
        } else if i16::try_from(*d).is_ok() {
            body.extend_from_slice(&(*d as i16).to_le_bytes());
            2
        } else {
            body.extend_from_slice(&(*d as i32).to_le_bytes());
            3
        };
        codes[i / 4] |= code << (2 * (i % 4));
    }
    out.extend_from_slice(&codes);
    out.extend_from_slice(&body);
    out
}

/// A compressed integer sequence as the crate stores it: a size, then the
/// framed LZ4 of the coded bytes.
pub fn compressed_ints(values: &[i64], wide: bool) -> Vec<u8> {
    let framed = compress(&encode_ints(values, wide));
    let mut out = (framed.len() as u64).to_le_bytes().to_vec();
    out.extend_from_slice(&framed);
    out
}

// ---- values ----------------------------------------------------------------

/// A value to store in a field.
#[derive(Debug, Clone)]
pub enum Val {
    Bool(bool),
    Int(i32),
    Float(f32),
    /// A double stored at an offset.
    Double(f64),
    /// A double stored in the representation (it must be a float exactly).
    DoubleInline(f32),
    Token(String),
    Str(String),
    Asset(String),
    Float3(f32, f32, f32),
    Double3(f64, f64, f64),
    /// A 4x4 matrix in USD's row-major order.
    Matrix4d([f64; 16]),
    /// A quaternion as (real, i, j, k).
    Quatf(f32, f32, f32, f32),
    Ints(Vec<i32>),
    /// `int[]` compressed when the version allows and there are 16 or more.
    IntsCompressed(Vec<i32>),
    Floats(Vec<f32>),
    FloatsCompressed(Vec<f32>),
    Float2s(Vec<[f32; 2]>),
    Float3s(Vec<[f32; 3]>),
    Doubles(Vec<f64>),
    Tokens(Vec<String>),
    /// A `TokenVector` (`primChildren`, `properties`).
    TokenVec(Vec<String>),
    Specifier(u32),
    Variability(u32),
    /// An explicit list operation over paths.
    PathOp(Vec<usize>),
    /// A prepended list operation over references: asset, prim path.
    RefOp(Vec<(String, Option<usize>)>),
    Selections(Vec<(String, String)>),
    /// Time samples: time and value.
    Samples(Vec<(f64, Val)>),
    Block,
    /// Any representation.
    Raw(u64),
}

const ARRAY: u64 = 1 << 63;
const INLINED: u64 = 1 << 62;
const COMPRESSED: u64 = 1 << 61;

/// One path of the tree.
#[derive(Debug, Clone)]
struct PNode {
    parent: Option<usize>,
    element: String,
    property: bool,
}

/// A crate under construction. Path 0 is the pseudo-root.
#[derive(Debug, Clone)]
pub struct Crate {
    pub version: [u8; 3],
    tokens: Vec<String>,
    token_ix: HashMap<String, u32>,
    strings: Vec<u32>,
    string_ix: HashMap<String, u32>,
    fields: Vec<(u32, u64)>,
    field_sets: Vec<u32>,
    nodes: Vec<PNode>,
    /// path, field set start, spec type
    specs: Vec<(usize, u32, u32)>,
    data: Vec<u8>,
    /// Offsets in `data` of path indices, which `finish` renumbers into
    /// the depth-first order the file stores them in.
    path_refs: Vec<usize>,
}

pub const SPEC_ATTRIBUTE: u32 = 1;
pub const SPEC_PRIM: u32 = 6;
pub const SPEC_PSEUDO_ROOT: u32 = 7;
pub const SPEC_RELATIONSHIP: u32 = 8;
pub const SPEC_VARIANT: u32 = 10;
pub const SPEC_VARIANT_SET: u32 = 11;

const BOOTSTRAP: usize = 88;

impl Crate {
    /// A crate of version 0.8.0.
    pub fn new() -> Self {
        Self::versioned([0, 8, 0])
    }

    pub fn versioned(version: [u8; 3]) -> Self {
        let mut c = Self {
            version,
            tokens: Vec::new(),
            token_ix: HashMap::new(),
            strings: Vec::new(),
            string_ix: HashMap::new(),
            fields: Vec::new(),
            field_sets: Vec::new(),
            nodes: vec![PNode {
                parent: None,
                element: String::new(),
                property: false,
            }],
            specs: Vec::new(),
            data: vec![0u8; BOOTSTRAP],
            path_refs: Vec::new(),
        };
        // Offsets are layer offsets; the bootstrap header holds the first 88.
        c.data.truncate(BOOTSTRAP);
        c
    }

    fn compressed_structure(&self) -> bool {
        self.version >= [0, 4, 0]
    }

    pub fn token(&mut self, s: &str) -> u32 {
        if let Some(i) = self.token_ix.get(s) {
            return *i;
        }
        let i = self.tokens.len() as u32;
        self.tokens.push(s.to_owned());
        self.token_ix.insert(s.to_owned(), i);
        i
    }

    fn string(&mut self, s: &str) -> u32 {
        if let Some(i) = self.string_ix.get(s) {
            return *i;
        }
        let t = self.token(s);
        let i = self.strings.len() as u32;
        self.strings.push(t);
        self.string_ix.insert(s.to_owned(), i);
        i
    }

    /// A new path under `parent`.
    pub fn path(&mut self, parent: usize, element: &str, property: bool) -> usize {
        self.token(element);
        self.nodes.push(PNode {
            parent: Some(parent),
            element: element.to_owned(),
            property,
        });
        self.nodes.len() - 1
    }

    fn here(&self) -> u64 {
        self.data.len() as u64
    }

    fn put_u64(&mut self, v: u64) {
        self.data.extend_from_slice(&v.to_le_bytes());
    }

    fn array_header(&mut self, count: usize) {
        if self.version < [0, 5, 0] {
            self.data.extend_from_slice(&1u32.to_le_bytes());
        }
        if self.version < [0, 7, 0] {
            self.data.extend_from_slice(&(count as u32).to_le_bytes());
        } else {
            self.put_u64(count as u64);
        }
    }

    /// Writes `v` and returns its representation.
    pub fn rep(&mut self, v: &Val) -> u64 {
        let ty = |t: u64| t << 48;
        match v {
            Val::Bool(b) => ty(1) | INLINED | u64::from(*b),
            Val::Int(i) => ty(3) | INLINED | u64::from(*i as u32),
            Val::Float(f) => ty(8) | INLINED | u64::from(f.to_bits()),
            Val::Double(d) => {
                let at = self.here();
                self.data.extend_from_slice(&d.to_le_bytes());
                ty(9) | at
            }
            Val::DoubleInline(f) => ty(9) | INLINED | u64::from(f.to_bits()),
            Val::Token(s) => {
                let t = self.token(s);
                ty(11) | INLINED | u64::from(t)
            }
            Val::Str(s) => {
                let i = self.string(s);
                ty(10) | INLINED | u64::from(i)
            }
            Val::Asset(s) => {
                let t = self.token(s);
                ty(12) | INLINED | u64::from(t)
            }
            Val::Float3(x, y, z) => {
                let at = self.here();
                for f in [x, y, z] {
                    self.data.extend_from_slice(&f.to_le_bytes());
                }
                ty(24) | at
            }
            Val::Double3(x, y, z) => {
                let at = self.here();
                for f in [x, y, z] {
                    self.data.extend_from_slice(&f.to_le_bytes());
                }
                ty(23) | at
            }
            Val::Matrix4d(m) => {
                let at = self.here();
                for f in m {
                    self.data.extend_from_slice(&f.to_le_bytes());
                }
                ty(15) | at
            }
            Val::Quatf(w, x, y, z) => {
                let at = self.here();
                for f in [x, y, z, w] {
                    self.data.extend_from_slice(&f.to_le_bytes());
                }
                ty(17) | at
            }
            Val::Ints(values) | Val::IntsCompressed(values) => {
                let at = self.here();
                self.array_header(values.len());
                let compress = matches!(v, Val::IntsCompressed(_))
                    && self.version >= [0, 5, 0]
                    && values.len() >= 16;
                if compress {
                    let wide: Vec<i64> = values.iter().map(|x| i64::from(*x)).collect();
                    let bytes = compressed_ints(&wide, false);
                    self.data.extend_from_slice(&bytes);
                } else {
                    for x in values {
                        self.data.extend_from_slice(&x.to_le_bytes());
                    }
                }
                ty(3) | ARRAY | if compress { COMPRESSED } else { 0 } | at
            }
            Val::Floats(values) | Val::FloatsCompressed(values) => {
                let at = self.here();
                self.array_header(values.len());
                let compress = matches!(v, Val::FloatsCompressed(_))
                    && self.version >= [0, 6, 0]
                    && values.len() >= 16;
                if compress {
                    if values.iter().all(|f| f.fract() == 0.0 && f.abs() < 1e9) {
                        self.data.push(b'i');
                        let ints: Vec<i64> = values.iter().map(|f| *f as i64).collect();
                        self.data.extend_from_slice(&compressed_ints(&ints, false));
                    } else {
                        let mut table: Vec<f32> = Vec::new();
                        let mut idx = Vec::new();
                        for f in values {
                            let at = table.iter().position(|t| t.to_bits() == f.to_bits());
                            idx.push(at.unwrap_or_else(|| {
                                table.push(*f);
                                table.len() - 1
                            }) as i64);
                        }
                        self.data.push(b't');
                        self.data
                            .extend_from_slice(&(table.len() as u32).to_le_bytes());
                        for f in &table {
                            self.data.extend_from_slice(&f.to_le_bytes());
                        }
                        self.data.extend_from_slice(&compressed_ints(&idx, false));
                    }
                } else {
                    for f in values {
                        self.data.extend_from_slice(&f.to_le_bytes());
                    }
                }
                ty(8) | ARRAY | if compress { COMPRESSED } else { 0 } | at
            }
            Val::Float2s(values) => {
                let at = self.here();
                self.array_header(values.len());
                for p in values {
                    for f in p {
                        self.data.extend_from_slice(&f.to_le_bytes());
                    }
                }
                ty(20) | ARRAY | at
            }
            Val::Float3s(values) => {
                let at = self.here();
                self.array_header(values.len());
                for p in values {
                    for f in p {
                        self.data.extend_from_slice(&f.to_le_bytes());
                    }
                }
                ty(24) | ARRAY | at
            }
            Val::Doubles(values) => {
                let at = self.here();
                self.array_header(values.len());
                for f in values {
                    self.data.extend_from_slice(&f.to_le_bytes());
                }
                ty(9) | ARRAY | at
            }
            Val::Tokens(values) => {
                let ids: Vec<u32> = values.iter().map(|s| self.token(s)).collect();
                let at = self.here();
                self.array_header(ids.len());
                for i in ids {
                    self.data.extend_from_slice(&i.to_le_bytes());
                }
                ty(11) | ARRAY | at
            }
            Val::TokenVec(values) => {
                let ids: Vec<u32> = values.iter().map(|s| self.token(s)).collect();
                let at = self.here();
                self.put_u64(ids.len() as u64);
                for i in ids {
                    self.data.extend_from_slice(&i.to_le_bytes());
                }
                ty(41) | at
            }
            Val::Specifier(s) => ty(42) | INLINED | u64::from(*s),
            Val::Variability(s) => ty(44) | INLINED | u64::from(*s),
            Val::PathOp(paths) => {
                let at = self.here();
                self.data.push(0b11);
                self.put_u64(paths.len() as u64);
                for p in paths {
                    self.path_refs.push(self.data.len());
                    self.data.extend_from_slice(&(*p as u32).to_le_bytes());
                }
                ty(34) | at
            }
            Val::RefOp(refs) => {
                let items: Vec<(u32, u32)> = refs
                    .iter()
                    .map(|(asset, path)| (self.string(asset), path.map_or(u32::MAX, |p| p as u32)))
                    .collect();
                let at = self.here();
                // Prepended items only.
                self.data.push(0b10_0000);
                self.put_u64(items.len() as u64);
                for (asset, path) in items {
                    self.data.extend_from_slice(&asset.to_le_bytes());
                    if path != u32::MAX {
                        self.path_refs.push(self.data.len());
                    }
                    self.data.extend_from_slice(&path.to_le_bytes());
                    self.data.extend_from_slice(&0f64.to_le_bytes());
                    self.data.extend_from_slice(&1f64.to_le_bytes());
                    self.put_u64(0);
                }
                ty(35) | at
            }
            Val::Selections(pairs) => {
                let ids: Vec<(u32, u32)> = pairs
                    .iter()
                    .map(|(a, b)| (self.string(a), self.string(b)))
                    .collect();
                let at = self.here();
                self.put_u64(ids.len() as u64);
                for (a, b) in ids {
                    self.data.extend_from_slice(&a.to_le_bytes());
                    self.data.extend_from_slice(&b.to_le_bytes());
                }
                ty(45) | at
            }
            Val::Samples(samples) => {
                let reps: Vec<u64> = samples.iter().map(|(_, v)| self.rep(v)).collect();
                let at = self.here();
                let n = samples.len() as i64;
                // The offset to the times' representation, the times, then the
                // representation, the offset to the samples, the samples.
                self.data.extend_from_slice(&(8 + 8 + 8 * n).to_le_bytes());
                self.put_u64(n as u64);
                for (t, _) in samples {
                    self.data.extend_from_slice(&t.to_le_bytes());
                }
                self.put_u64(ty(9) | ARRAY | (at + 8));
                self.data.extend_from_slice(&8i64.to_le_bytes());
                self.put_u64(n as u64);
                for r in reps {
                    self.put_u64(r);
                }
                ty(46) | at
            }
            Val::Block => ty(51) | INLINED,
            Val::Raw(r) => *r,
        }
    }

    /// Adds a spec at `path` with the named values.
    pub fn spec(&mut self, path: usize, kind: u32, fields: &[(&str, Val)]) {
        let mut ids = Vec::new();
        for (name, value) in fields {
            let rep = self.rep(value);
            let token = self.token(name);
            self.fields.push((token, rep));
            ids.push((self.fields.len() - 1) as u32);
        }
        let start = self.field_sets.len() as u32;
        self.field_sets.extend(ids);
        self.field_sets.push(u32::MAX);
        self.specs.push((path, start, kind));
    }

    /// The pseudo-root, with stage metadata.
    pub fn root(&mut self, fields: &[(&str, Val)]) {
        self.spec(0, SPEC_PSEUDO_ROOT, fields);
    }

    /// A `def` prim under `parent` (0 for a root prim).
    pub fn prim(
        &mut self,
        parent: usize,
        name: &str,
        type_name: Option<&str>,
        fields: &[(&str, Val)],
    ) -> usize {
        let path = self.path(parent, name, false);
        let mut all: Vec<(&str, Val)> = vec![("specifier", Val::Specifier(0))];
        if let Some(t) = type_name {
            all.push(("typeName", Val::Token(t.to_owned())));
        }
        all.extend(fields.iter().map(|(n, v)| (*n, v.clone())));
        self.spec(path, SPEC_PRIM, &all);
        path
    }

    /// A prim with an explicit specifier (0 def, 1 over, 2 class).
    pub fn prim_as(
        &mut self,
        parent: usize,
        name: &str,
        specifier: u32,
        type_name: Option<&str>,
        fields: &[(&str, Val)],
    ) -> usize {
        let path = self.path(parent, name, false);
        let mut all: Vec<(&str, Val)> = vec![("specifier", Val::Specifier(specifier))];
        if let Some(t) = type_name {
            all.push(("typeName", Val::Token(t.to_owned())));
        }
        all.extend(fields.iter().map(|(n, v)| (*n, v.clone())));
        self.spec(path, SPEC_PRIM, &all);
        path
    }

    /// An attribute of `prim` with a type and a default value.
    pub fn attr(&mut self, prim: usize, name: &str, type_name: &str, value: Val) -> usize {
        self.attr_with(prim, name, type_name, &[("default", value)])
    }

    /// An attribute with more fields (`interpolation`, `timeSamples`, ...).
    pub fn attr_with(
        &mut self,
        prim: usize,
        name: &str,
        type_name: &str,
        fields: &[(&str, Val)],
    ) -> usize {
        let path = self.path(prim, name, true);
        let mut all: Vec<(&str, Val)> = vec![("typeName", Val::Token(type_name.to_owned()))];
        all.extend(fields.iter().map(|(n, v)| (*n, v.clone())));
        self.spec(path, SPEC_ATTRIBUTE, &all);
        path
    }

    /// An attribute connected to `targets`.
    pub fn connect(
        &mut self,
        prim: usize,
        name: &str,
        type_name: &str,
        targets: &[usize],
    ) -> usize {
        self.attr_with(
            prim,
            name,
            type_name,
            &[("connectionPaths", Val::PathOp(targets.to_vec()))],
        )
    }

    /// A relationship of `prim` to `targets`.
    pub fn rel(&mut self, prim: usize, name: &str, targets: &[usize]) -> usize {
        let path = self.path(prim, name, true);
        self.spec(
            path,
            SPEC_RELATIONSHIP,
            &[("targetPaths", Val::PathOp(targets.to_vec()))],
        );
        path
    }

    /// A variant `{set=name}` of `prim`, with its own fields.
    pub fn variant(&mut self, prim: usize, set: &str, name: &str, fields: &[(&str, Val)]) -> usize {
        let set_path = self.path(prim, &format!("{{{set}=}}"), false);
        self.spec(set_path, SPEC_VARIANT_SET, &[]);
        let path = self.path(prim, &format!("{{{set}={name}}}"), false);
        self.spec(path, SPEC_VARIANT, fields);
        path
    }

    // ---- the file --------------------------------------------------------

    /// Path indices in depth-first order, with the original path of each.
    fn order(&self) -> Vec<usize> {
        let mut kids: Vec<Vec<usize>> = vec![Vec::new(); self.nodes.len()];
        for (i, n) in self.nodes.iter().enumerate() {
            if let Some(p) = n.parent {
                kids[p].push(i);
            }
        }
        let mut out = Vec::new();
        let mut stack = vec![0usize];
        while let Some(p) = stack.pop() {
            out.push(p);
            for k in kids[p].iter().rev() {
                stack.push(*k);
            }
        }
        out
    }

    fn u64_vec(values: &[u64]) -> Vec<u8> {
        let mut out = (values.len() as u64).to_le_bytes().to_vec();
        for v in values {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out
    }

    /// The bytes of the crate.
    pub fn finish(mut self) -> Vec<u8> {
        let version = self.version;
        let compressed = self.compressed_structure();
        let order = self.order();
        // Path indices are the depth-first positions; remap the specs.
        let mut index_of = vec![0u32; self.nodes.len()];
        for (pos, p) in order.iter().enumerate() {
            index_of[*p] = pos as u32;
        }
        let mut kids: Vec<Vec<usize>> = vec![Vec::new(); self.nodes.len()];
        for (i, n) in self.nodes.iter().enumerate() {
            if let Some(p) = n.parent {
                kids[p].push(i);
            }
        }
        let mut next_sibling: Vec<bool> = vec![false; self.nodes.len()];
        for list in &kids {
            for w in list.windows(2) {
                next_sibling[w[0]] = true;
            }
        }
        let subtree = {
            let mut size = vec![1usize; self.nodes.len()];
            for p in order.iter().rev() {
                if let Some(par) = self.nodes[*p].parent {
                    size[par] += size[*p];
                }
            }
            size
        };

        let mut sections: Vec<(&str, Vec<u8>)> = Vec::new();

        // TOKENS
        let mut chars = Vec::new();
        for t in &self.tokens {
            chars.extend_from_slice(t.as_bytes());
            chars.push(0);
        }
        let mut tokens = (self.tokens.len() as u64).to_le_bytes().to_vec();
        if compressed {
            let framed = compress(&chars);
            tokens.extend_from_slice(&(chars.len() as u64).to_le_bytes());
            tokens.extend_from_slice(&(framed.len() as u64).to_le_bytes());
            tokens.extend_from_slice(&framed);
        } else {
            tokens.extend_from_slice(&(chars.len() as u64).to_le_bytes());
            tokens.extend_from_slice(&chars);
        }
        sections.push(("TOKENS", tokens));

        // STRINGS
        let mut strings = (self.strings.len() as u64).to_le_bytes().to_vec();
        for s in &self.strings {
            strings.extend_from_slice(&s.to_le_bytes());
        }
        sections.push(("STRINGS", strings));

        // FIELDS
        let mut fields = Vec::new();
        if compressed {
            fields.extend_from_slice(&(self.fields.len() as u64).to_le_bytes());
            let toks: Vec<i64> = self.fields.iter().map(|(t, _)| i64::from(*t)).collect();
            fields.extend_from_slice(&compressed_ints(&toks, false));
            let mut reps = Vec::new();
            for (_, r) in &self.fields {
                reps.extend_from_slice(&r.to_le_bytes());
            }
            let framed = compress(&reps);
            fields.extend_from_slice(&(framed.len() as u64).to_le_bytes());
            fields.extend_from_slice(&framed);
        } else {
            fields.extend_from_slice(&(self.fields.len() as u64).to_le_bytes());
            for (t, r) in &self.fields {
                fields.extend_from_slice(&[0u8; 4]);
                fields.extend_from_slice(&t.to_le_bytes());
                fields.extend_from_slice(&r.to_le_bytes());
            }
        }
        sections.push(("FIELDS", fields));

        // FIELDSETS
        let mut sets = Vec::new();
        if compressed {
            sets.extend_from_slice(&(self.field_sets.len() as u64).to_le_bytes());
            let v: Vec<i64> = self.field_sets.iter().map(|x| i64::from(*x)).collect();
            sets.extend_from_slice(&compressed_ints(&v, false));
        } else {
            sets.extend_from_slice(&(self.field_sets.len() as u64).to_le_bytes());
            for f in &self.field_sets {
                sets.extend_from_slice(&f.to_le_bytes());
            }
        }
        sections.push(("FIELDSETS", sets));

        // PATHS
        let mut paths = (self.nodes.len() as u64).to_le_bytes().to_vec();
        if compressed {
            paths.extend_from_slice(&(self.nodes.len() as u64).to_le_bytes());
            let mut idx = Vec::new();
            let mut elem = Vec::new();
            let mut jump = Vec::new();
            for (pos, p) in order.iter().enumerate() {
                let n = &self.nodes[*p];
                idx.push(pos as i64);
                let e = if n.parent.is_none() {
                    0
                } else {
                    let t = i64::from(self.token_ix[&n.element]);
                    if n.property { -t } else { t }
                };
                elem.push(e);
                let child = !kids[*p].is_empty();
                let sibling = next_sibling[*p];
                jump.push(match (child, sibling) {
                    (true, true) => subtree[*p] as i64,
                    (true, false) => -1,
                    (false, true) => 0,
                    (false, false) => -2,
                });
            }
            paths.extend_from_slice(&compressed_ints(&idx, false));
            paths.extend_from_slice(&compressed_ints(&elem, false));
            paths.extend_from_slice(&compressed_ints(&jump, false));
        } else {
            // Items are written in depth-first order; a sibling offset is an
            // offset into the layer, so it needs the section's own start,
            // known only below. Items have a fixed size, so it is computed
            // from the position the section will have.
            paths.truncate(8);
            let padded = version < [0, 1, 0];
            let item = if padded { 16 } else { 12 };
            // Offset of each item from the section's start: 8 for the count,
            // then item sizes plus 8 for each sibling offset.
            let mut at = vec![0usize; order.len()];
            let mut cursor = 8usize;
            for (pos, p) in order.iter().enumerate() {
                at[pos] = cursor;
                cursor += item;
                if !kids[*p].is_empty() && next_sibling[*p] {
                    cursor += 8;
                }
            }
            // Section start: after the bootstrap, the values and the earlier
            // sections; computed once the earlier sections are known.
            let earlier: usize = sections.iter().map(|(_, b)| b.len()).sum();
            let start = self.data.len() + earlier;
            for (pos, p) in order.iter().enumerate() {
                let n = &self.nodes[*p];
                if padded {
                    paths.extend_from_slice(&[0u8; 4]);
                }
                paths.extend_from_slice(&(pos as u32).to_le_bytes());
                let element = if n.parent.is_none() {
                    0
                } else {
                    self.token_ix[&n.element]
                };
                paths.extend_from_slice(&element.to_le_bytes());
                let child = !kids[*p].is_empty();
                let sibling = next_sibling[*p];
                let mut bits = 0u8;
                if child {
                    bits |= 1;
                }
                if sibling {
                    bits |= 2;
                }
                if n.property {
                    bits |= 4;
                }
                paths.push(bits);
                paths.extend_from_slice(&[0u8; 3]);
                if child && sibling {
                    let target = pos + subtree[*p];
                    let off = (start + at[target]) as i64;
                    paths.extend_from_slice(&off.to_le_bytes());
                }
            }
        }
        sections.push(("PATHS", paths));

        // SPECS
        let mut specs = (self.specs.len() as u64).to_le_bytes().to_vec();
        if compressed {
            let p: Vec<i64> = self
                .specs
                .iter()
                .map(|s| i64::from(index_of[s.0]))
                .collect();
            let f: Vec<i64> = self.specs.iter().map(|s| i64::from(s.1)).collect();
            let t: Vec<i64> = self.specs.iter().map(|s| i64::from(s.2)).collect();
            specs.extend_from_slice(&compressed_ints(&p, false));
            specs.extend_from_slice(&compressed_ints(&f, false));
            specs.extend_from_slice(&compressed_ints(&t, false));
        } else {
            for s in &self.specs {
                if version < [0, 1, 0] {
                    specs.extend_from_slice(&[0u8; 4]);
                }
                specs.extend_from_slice(&index_of[s.0].to_le_bytes());
                specs.extend_from_slice(&s.1.to_le_bytes());
                specs.extend_from_slice(&s.2.to_le_bytes());
            }
        }
        sections.push(("SPECS", specs));

        // The file: bootstrap, values, sections, table of contents.
        let mut file = std::mem::take(&mut self.data);
        for at in &self.path_refs {
            let old = u32::from_le_bytes(file[*at..*at + 4].try_into().unwrap()) as usize;
            let new = index_of.get(old).copied().unwrap_or(u32::MAX);
            file[*at..*at + 4].copy_from_slice(&new.to_le_bytes());
        }
        file[..8].copy_from_slice(b"PXR-USDC");
        file[8..11].copy_from_slice(&version);
        let mut toc = Vec::new();
        let mut entries = Vec::new();
        for (name, bytes) in &sections {
            let start = file.len();
            file.extend_from_slice(bytes);
            entries.push((*name, start, bytes.len()));
        }
        let toc_at = file.len();
        toc.extend_from_slice(&(entries.len() as u64).to_le_bytes());
        for (name, start, size) in entries {
            let mut n = [0u8; 16];
            n[..name.len()].copy_from_slice(name.as_bytes());
            toc.extend_from_slice(&n);
            toc.extend_from_slice(&(start as i64).to_le_bytes());
            toc.extend_from_slice(&(size as i64).to_le_bytes());
        }
        file.extend_from_slice(&toc);
        file[16..24].copy_from_slice(&(toc_at as i64).to_le_bytes());
        file
    }
}

impl Default for Crate {
    fn default() -> Self {
        Self::new()
    }
}

// ---- a ZIP for packages ----------------------------------------------------

fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for b in data {
        crc ^= u32::from(*b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

/// A USDZ package: stored members, each data run 64-byte aligned.
pub fn usdz(members: &[(&str, &[u8])]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut central = Vec::new();
    for (name, data) in members {
        let offset = out.len() as u32;
        let unpadded = out.len() + 30 + name.len();
        let mut pad = (64 - unpadded % 64) % 64;
        if pad > 0 && pad < 4 {
            pad += 64;
        }
        let crc = crc32(data);
        out.extend_from_slice(b"PK\x03\x04");
        out.extend_from_slice(&10u16.to_le_bytes());
        out.extend_from_slice(&[0, 0, 0, 0, 0, 0, 0, 0]);
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&(data.len() as u32).to_le_bytes());
        out.extend_from_slice(&(data.len() as u32).to_le_bytes());
        out.extend_from_slice(&(name.len() as u16).to_le_bytes());
        out.extend_from_slice(&(pad as u16).to_le_bytes());
        out.extend_from_slice(name.as_bytes());
        if pad > 0 {
            out.extend_from_slice(&0x1986u16.to_le_bytes());
            out.extend_from_slice(&((pad - 4) as u16).to_le_bytes());
            out.resize(out.len() + pad - 4, 0);
        }
        out.extend_from_slice(data);
        central.extend_from_slice(b"PK\x01\x02");
        central.extend_from_slice(&10u16.to_le_bytes());
        central.extend_from_slice(&10u16.to_le_bytes());
        central.extend_from_slice(&[0, 0, 0, 0, 0, 0, 0, 0]);
        central.extend_from_slice(&crc.to_le_bytes());
        central.extend_from_slice(&(data.len() as u32).to_le_bytes());
        central.extend_from_slice(&(data.len() as u32).to_le_bytes());
        central.extend_from_slice(&(name.len() as u16).to_le_bytes());
        central.extend_from_slice(&[0u8; 12]);
        central.extend_from_slice(&offset.to_le_bytes());
        central.extend_from_slice(name.as_bytes());
    }
    let start = out.len() as u32;
    out.extend_from_slice(&central);
    out.extend_from_slice(b"PK\x05\x06");
    out.extend_from_slice(&[0, 0, 0, 0]);
    out.extend_from_slice(&(members.len() as u16).to_le_bytes());
    out.extend_from_slice(&(members.len() as u16).to_le_bytes());
    out.extend_from_slice(&(central.len() as u32).to_le_bytes());
    out.extend_from_slice(&start.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out
}

// ---- ready-made crates -----------------------------------------------------

/// A scene: stage metadata and one prim under the root.
pub struct Scene {
    pub c: Crate,
}

impl Scene {
    pub fn new(root: &[(&str, Val)]) -> Self {
        let mut c = Crate::new();
        c.root(root);
        Self { c }
    }

    /// A `Mesh` under `parent` with points, counts and indices.
    pub fn mesh(
        &mut self,
        parent: usize,
        name: &str,
        points: &[[f32; 3]],
        counts: &[i32],
        indices: &[i32],
    ) -> usize {
        let m = self.c.prim(parent, name, Some("Mesh"), &[]);
        self.c
            .attr(m, "points", "point3f[]", Val::Float3s(points.to_vec()));
        self.c
            .attr(m, "faceVertexCounts", "int[]", Val::Ints(counts.to_vec()));
        self.c
            .attr(m, "faceVertexIndices", "int[]", Val::Ints(indices.to_vec()));
        m
    }
}

/// A unit square's corners, for tests that need some points.
pub const SQUARE: [[f32; 3]; 4] = [
    [0.0, 0.0, 0.0],
    [1.0, 0.0, 0.0],
    [1.0, 1.0, 0.0],
    [0.0, 1.0, 0.0],
];

/// A small crate with one mesh of two triangles under an `Xform`.
pub fn two_triangles() -> Vec<u8> {
    let mut s = Scene::new(&[
        ("upAxis", Val::Token("Z".into())),
        ("metersPerUnit", Val::DoubleInline(0.5)),
    ]);
    let x = s.c.prim(0, "World", Some("Xform"), &[]);
    s.mesh(x, "Quad", &SQUARE, &[3, 3], &[0, 1, 2, 0, 2, 3]);
    s.c.finish()
}
