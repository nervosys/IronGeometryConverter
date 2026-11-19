//! A minimal 3dm writer, for tests.
//!
//! Makes the archives the reader's tests read: the header, the tables, the
//! chunk framing of any version from 2 to 90, and the payloads of the classes
//! the reader knows (curves, surfaces, B-reps, extrusions, meshes, instance
//! definitions and references, layers, materials). It writes only what the
//! tests need and checks nothing: a test that wants a hostile archive corrupts
//! these bytes. It depends on nothing but `std`, so `iron-formats`'
//! `rhino_port` test includes it by path to give cadmpeg and the port the
//! same bytes. cadmpeg ships no 3dm files and its encoder cannot write the
//! shapes below, so these bytes are the fixtures.
//!
//! The solids are built the way Rhino writes them: a face's loops run
//! counter-clockwise about its surface's own normal, an edge is shared by
//! the trims of both faces that meet there, and a whole cylinder or sphere
//! is a surface of revolution with a seam (and a singular trim at a pole).
#![allow(dead_code)]

pub type Uuid = [u8; 16];

/// A UUID from its canonical groups, in the order the archive writes it.
pub const fn guid(d1: u32, d2: u16, d3: u16, d4: [u8; 8]) -> Uuid {
    let a = d1.to_le_bytes();
    let b = d2.to_le_bytes();
    let c = d3.to_le_bytes();
    [
        a[0], a[1], a[2], a[3], b[0], b[1], c[0], c[1], d4[0], d4[1], d4[2], d4[3], d4[4], d4[5],
        d4[6], d4[7],
    ]
}

const TAIL: [u8; 8] = [0xbf, 0xe5, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0];
pub const LINE: Uuid = guid(0x4ed7_d4db, 0xe947, 0x11d3, TAIL);
pub const ARC: Uuid = guid(
    0xcf33_be2a,
    0x09b4,
    0x11d4,
    [0xbf, 0xfb, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const POLYLINE: Uuid = guid(0x4ed7_d4e6, 0xe947, 0x11d3, TAIL);
pub const POLYCURVE: Uuid = guid(0x4ed7_d4e0, 0xe947, 0x11d3, TAIL);
pub const NURBS_CURVE: Uuid = guid(0x4ed7_d4dd, 0xe947, 0x11d3, TAIL);
pub const NURBS_SURFACE: Uuid = guid(0x4ed7_d4de, 0xe947, 0x11d3, TAIL);
pub const PLANE_SURFACE: Uuid = guid(0x4ed7_d4df, 0xe947, 0x11d3, TAIL);
pub const REV_SURFACE: Uuid = guid(
    0xa162_20d3,
    0x163b,
    0x11d4,
    [0x80, 0x00, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const SUM_SURFACE: Uuid = guid(
    0xc4cd_5359,
    0x446d,
    0x4690,
    [0x9f, 0xf5, 0x29, 0x05, 0x97, 0x32, 0x47, 0x2b],
);
pub const BREP: Uuid = guid(
    0x60b5_dbc5,
    0xe660,
    0x11d3,
    [0xbf, 0xe4, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const MESH: Uuid = guid(0x4ed7_d4e4, 0xe947, 0x11d3, TAIL);
pub const EXTRUSION: Uuid = guid(
    0x36f5_3175,
    0x72b8,
    0x4d47,
    [0xbf, 0x1f, 0xb4, 0xe6, 0xfc, 0x24, 0xf4, 0xb9],
);
pub const LAYER: Uuid = guid(
    0x9580_9813,
    0xe985,
    0x11d3,
    [0xbf, 0xe5, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const MATERIAL: Uuid = guid(
    0x60b5_dbbc,
    0xe660,
    0x11d3,
    [0xbf, 0xe4, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);
pub const IDEF: Uuid = guid(
    0x26f8_bff6,
    0x2618,
    0x417f,
    [0xa1, 0x58, 0x15, 0x3d, 0x64, 0xa9, 0x49, 0x89],
);
pub const IREF: Uuid = guid(
    0xf9cf_b638,
    0xb9d4,
    0x4340,
    [0x87, 0xe3, 0xc5, 0x6e, 0x78, 0x65, 0xd9, 0x6a],
);
/// A class the reader does not draw (a point).
pub const POINT: Uuid = guid(
    0xc310_1a1d,
    0xf157,
    0x11d3,
    [0xbf, 0xe7, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);

/// A UUID for an object, a layer or a definition, from a small number.
pub fn id(n: u8) -> Uuid {
    let mut u = [0u8; 16];
    u[0] = 0xd0;
    u[1] = n;
    u[15] = 0x7e;
    u
}

pub const TAU: f64 = std::f64::consts::TAU;

// ---- checksums -------------------------------------------------------------

pub fn crc32(data: &[u8]) -> u32 {
    let mut c = 0xffff_ffffu32;
    for &b in data {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xedb8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

pub fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for &x in data {
        a = (a + u32::from(x)) % 65521;
        b = (b + a) % 65521;
    }
    (b << 16) | a
}

/// A zlib stream of stored blocks.
pub fn zlib_stored(data: &[u8]) -> Vec<u8> {
    let mut out = vec![0x78, 0x01];
    if data.is_empty() {
        out.extend([1, 0, 0, 0xff, 0xff]);
    }
    let mut blocks = data.chunks(65535).peekable();
    while let Some(b) = blocks.next() {
        out.push(u8::from(blocks.peek().is_none()));
        out.extend((b.len() as u16).to_le_bytes());
        out.extend((!(b.len() as u16)).to_le_bytes());
        out.extend(b);
    }
    out.extend(adler32(data).to_be_bytes());
    out
}

// ---- a byte writer ---------------------------------------------------------

#[derive(Default, Clone)]
pub struct W(pub Vec<u8>);

impl W {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn u8(mut self, v: u8) -> Self {
        self.0.push(v);
        self
    }
    pub fn i32(mut self, v: i32) -> Self {
        self.0.extend(v.to_le_bytes());
        self
    }
    pub fn u32(mut self, v: u32) -> Self {
        self.0.extend(v.to_le_bytes());
        self
    }
    pub fn f64(mut self, v: f64) -> Self {
        self.0.extend(v.to_le_bytes());
        self
    }
    pub fn pt(self, p: [f64; 3]) -> Self {
        self.f64(p[0]).f64(p[1]).f64(p[2])
    }
    pub fn iv(self, a: f64, b: f64) -> Self {
        self.f64(a).f64(b)
    }
    pub fn uuid(mut self, u: Uuid) -> Self {
        self.0.extend(u);
        self
    }
    pub fn zeros(mut self, n: usize) -> Self {
        self.0.extend(std::iter::repeat_n(0u8, n));
        self
    }
    pub fn bytes(mut self, b: &[u8]) -> Self {
        self.0.extend(b);
        self
    }
    /// A string: a unit count including the terminating zero, then UTF-16.
    pub fn s16(self, s: &str) -> Self {
        let units: Vec<u16> = s.encode_utf16().chain([0]).collect();
        let mut w = self.u32(units.len() as u32);
        for u in units {
            w.0.extend(u.to_le_bytes());
        }
        w
    }
    pub fn done(self) -> Vec<u8> {
        self.0
    }
}

// ---- chunks ----------------------------------------------------------------

/// A part of a chunk body: bytes it writes itself, or a child chunk.
pub enum P {
    D(Vec<u8>),
    C(Vec<u8>),
}

pub const ANONYMOUS: u32 = 0x4000_8000;
pub const MODEL_ATTRIBUTES: u32 = 0x4000_8002;

/// The chunk framing of one archive version.
#[derive(Clone, Copy)]
pub struct Fmt {
    pub version: u32,
}

impl Fmt {
    pub fn wide(self) -> bool {
        self.version >= 50
    }
    pub fn crc(self) -> bool {
        self.version >= 2
    }
    /// A long chunk, with its checksum when its typecode has one.
    pub fn long(self, typecode: u32, body: &[u8]) -> Vec<u8> {
        self.long_crc(typecode, body, crc32(body))
    }
    /// A long chunk of direct bytes and child chunks: its checksum covers
    /// the direct bytes alone.
    pub fn mixed(self, typecode: u32, parts: &[P]) -> Vec<u8> {
        let (mut body, mut direct) = (Vec::new(), Vec::new());
        for p in parts {
            match p {
                P::D(b) => {
                    body.extend(b);
                    direct.extend(b);
                }
                P::C(b) => body.extend(b),
            }
        }
        self.long_crc(typecode, &body, crc32(&direct))
    }
    /// A class wrapper whose data is direct bytes and child chunks.
    pub fn class_parts(self, id: Uuid, parts: &[P]) -> Vec<u8> {
        let mut body = self.long(0x0002_fffb, &id);
        body.extend(self.mixed(0x0002_fffc, parts));
        body.extend(self.short(0x8002_7fff, 0));
        self.long(0x0002_7ffa, &body)
    }
    /// A long chunk with the given checksum value.
    pub fn long_crc(self, typecode: u32, body: &[u8], sum: u32) -> Vec<u8> {
        let crc = self.crc() && typecode & 0x8000 != 0;
        let len = body.len() + if crc { 4 } else { 0 };
        let mut out = typecode.to_le_bytes().to_vec();
        if self.wide() {
            out.extend((len as i64).to_le_bytes());
        } else {
            out.extend((len as u32).to_le_bytes());
        }
        out.extend(body);
        if crc {
            out.extend(sum.to_le_bytes());
        }
        out
    }
    /// A long chunk made of other chunks: its checksum covers only the
    /// bytes it writes itself, which are none, so it is zero.
    pub fn container(self, typecode: u32, body: &[u8]) -> Vec<u8> {
        let mut out = self.long(typecode, body);
        if self.crc() && typecode & 0x8000 != 0 {
            let n = out.len();
            out[n - 4..].copy_from_slice(&0u32.to_le_bytes());
        }
        out
    }
    /// A short chunk with its value inline.
    pub fn short(self, typecode: u32, value: i64) -> Vec<u8> {
        let mut out = typecode.to_le_bytes().to_vec();
        if self.wide() {
            out.extend(value.to_le_bytes());
        } else {
            out.extend((value as i32).to_le_bytes());
        }
        out
    }
    pub fn anon(self, body: &[u8]) -> Vec<u8> {
        self.long(ANONYMOUS, body)
    }
    /// A class wrapper: the id, then the data.
    pub fn class(self, id: Uuid, data: &[u8]) -> Vec<u8> {
        let mut body = self.long(0x0002_fffb, &id);
        body.extend(self.long(0x0002_fffc, data));
        body.extend(self.short(0x8002_7fff, 0));
        self.long(0x0002_7ffa, &body)
    }
    /// A table of records, ended.
    pub fn table(self, typecode: u32, records: &[Vec<u8>]) -> Vec<u8> {
        let mut body: Vec<u8> = records.concat();
        body.extend(self.short(0xffff_ffff, 0));
        self.long(typecode, &body)
    }
}

// ---- curves ----------------------------------------------------------------

/// The data of a line.
pub fn line_data(a: [f64; 3], b: [f64; 3]) -> Vec<u8> {
    W::new().u8(0x10).pt(a).pt(b).iv(0.0, 1.0).i32(3).done()
}

/// A line in a parameter plane (two-dimensional).
pub fn line2(f: Fmt, a: [f64; 3], b: [f64; 3]) -> Vec<u8> {
    f.class(
        LINE,
        &W::new().u8(0x10).pt(a).pt(b).iv(0.0, 1.0).i32(2).done(),
    )
}

pub fn line(f: Fmt, a: [f64; 3], b: [f64; 3]) -> Vec<u8> {
    f.class(LINE, &line_data(a, b))
}

pub fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn unit(a: [f64; 3]) -> [f64; 3] {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    [a[0] / l, a[1] / l, a[2] / l]
}

/// A circular arc in the plane through `origin` spanned by `x` and `y` (unit
/// vectors), from angle `a0` to `a1`.
pub fn arc(
    f: Fmt,
    origin: [f64; 3],
    x: [f64; 3],
    y: [f64; 3],
    r: f64,
    a0: f64,
    a1: f64,
) -> Vec<u8> {
    let z = cross(x, y);
    let d = W::new()
        .u8(0x10)
        .pt(origin)
        .pt(x)
        .pt(y)
        .pt(z)
        .zeros(32)
        .f64(r)
        .zeros(72)
        .iv(a0, a1)
        .iv(a0, a1)
        .i32(3)
        .done();
    f.class(ARC, &d)
}

pub fn polyline(f: Fmt, pts: &[[f64; 3]]) -> Vec<u8> {
    let mut w = W::new().u8(0x10).i32(pts.len() as i32);
    for p in pts {
        w = w.pt(*p);
    }
    w = w.i32(pts.len() as i32);
    for i in 0..pts.len() {
        w = w.f64(i as f64);
    }
    f.class(POLYLINE, &w.i32(3).done())
}

/// A polycurve of the given wrapped children, with parameters `0..=n`.
pub fn polycurve(f: Fmt, children: &[Vec<u8>]) -> Vec<u8> {
    let n = children.len();
    let mut w = W::new()
        .u8(0x10)
        .i32(n as i32)
        .i32(0)
        .i32(0)
        .zeros(48)
        .i32(n as i32 + 1);
    for i in 0..=n {
        w = w.f64(i as f64);
    }
    for c in children {
        w = w.bytes(c);
    }
    f.class(POLYCURVE, &w.done())
}

/// A clamped uniform knot vector of `order + cv` knots on `0..=1`.
pub fn clamped(order: usize, cv: usize) -> Vec<f64> {
    let spans = cv - order + 1;
    let mut k = vec![0.0; order];
    for i in 1..spans {
        k.push(i as f64 / spans as f64);
    }
    k.extend(std::iter::repeat_n(1.0, order));
    k
}

/// The stored knots (without the first and last).
fn stored(full: &[f64]) -> &[f64] {
    &full[1..full.len() - 1]
}

pub fn nurbs_curve_data(order: usize, pts: &[[f64; 3]], w: Option<&[f64]>) -> Vec<u8> {
    let cv = pts.len();
    let full = clamped(order, cv);
    let rational = i32::from(w.is_some());
    let mut b = W::new()
        .u8(0x10)
        .i32(3)
        .i32(rational)
        .i32(order as i32)
        .i32(cv as i32)
        .i32(0)
        .i32(0)
        .zeros(48)
        .i32(stored(&full).len() as i32);
    for k in stored(&full) {
        b = b.f64(*k);
    }
    b = b.i32(cv as i32);
    for (i, p) in pts.iter().enumerate() {
        match w {
            Some(w) => {
                b = b
                    .f64(p[0] * w[i])
                    .f64(p[1] * w[i])
                    .f64(p[2] * w[i])
                    .f64(w[i])
            }
            None => b = b.pt(*p),
        }
    }
    b.done()
}

pub fn nurbs_curve(f: Fmt, order: usize, pts: &[[f64; 3]]) -> Vec<u8> {
    f.class(NURBS_CURVE, &nurbs_curve_data(order, pts, None))
}

// ---- surfaces --------------------------------------------------------------

/// A plane through `origin` with unit axes `x`, `y`.
pub fn plane(f: Fmt, origin: [f64; 3], x: [f64; 3], y: [f64; 3]) -> Vec<u8> {
    let z = cross(x, y);
    let d = W::new()
        .u8(0x10)
        .pt(origin)
        .pt(x)
        .pt(y)
        .pt(z)
        .zeros(32)
        .iv(-1.0e3, 1.0e3)
        .iv(-1.0e3, 1.0e3)
        .done();
    f.class(PLANE_SURFACE, &d)
}

/// A NURBS surface with poles in u-major order (`i * vc + j`).
pub fn nurbs_surface(
    f: Fmt,
    uo: usize,
    vo: usize,
    uc: usize,
    vc: usize,
    pts: &[[f64; 3]],
) -> Vec<u8> {
    let (ku, kv) = (clamped(uo, uc), clamped(vo, vc));
    let mut b = W::new()
        .u8(0x10)
        .i32(3)
        .i32(0)
        .i32(uo as i32)
        .i32(vo as i32)
        .i32(uc as i32)
        .i32(vc as i32)
        .i32(0)
        .i32(0)
        .zeros(48)
        .i32(stored(&ku).len() as i32);
    for k in stored(&ku) {
        b = b.f64(*k);
    }
    b = b.i32(stored(&kv).len() as i32);
    for k in stored(&kv) {
        b = b.f64(*k);
    }
    b = b.i32(pts.len() as i32);
    for p in pts {
        b = b.pt(*p);
    }
    f.class(NURBS_SURFACE, &b.done())
}

/// A surface of revolution: the wrapped `profile` turned about the axis
/// `from` to `to` through `angle`.
pub fn revolution(
    f: Fmt,
    from: [f64; 3],
    to: [f64; 3],
    angle: (f64, f64),
    profile: &[u8],
) -> Vec<u8> {
    let d = W::new()
        .u8(0x10)
        .pt(from)
        .pt(to)
        .iv(angle.0, angle.1)
        .zeros(48)
        .i32(0)
        .u8(1)
        .bytes(profile)
        .done();
    f.class(REV_SURFACE, &d)
}

/// A surface of sum `a(u) + b(v) + base`, from two wrapped curves.
pub fn sum_surface(f: Fmt, base: [f64; 3], a: &[u8], b: &[u8]) -> Vec<u8> {
    let d = W::new()
        .u8(0x10)
        .pt(base)
        .zeros(48)
        .bytes(a)
        .bytes(b)
        .done();
    f.class(SUM_SURFACE, &d)
}

// ---- B-reps ----------------------------------------------------------------

/// An edge: its curve, the proxy sense and domain, and its end vertices.
pub struct EdgeSpec {
    pub curve: i32,
    pub reversed: bool,
    pub domain: (f64, f64),
    pub v: (i32, i32),
}

/// A trim: its edge (or -1 at a pole), whether it runs against the edge,
/// and its kind (1 boundary, 2 mated, 3 seam, 4 singular).
pub struct TrimSpec {
    pub edge: i32,
    pub reversed: bool,
    pub kind: i32,
}

/// A loop (1 outer, 2 inner) of trims, and a face: loops, surface, `bRev`,
/// and an optional colour.
pub struct FaceSpec {
    pub loops: Vec<usize>,
    pub surface: i32,
    pub reversed: bool,
    pub colour: Option<[u8; 4]>,
}

#[derive(Default)]
pub struct BrepSpec {
    /// Wrapped classes.
    pub c3: Vec<Vec<u8>>,
    pub surfaces: Vec<Vec<u8>>,
    pub vertices: Vec<[f64; 3]>,
    pub edges: Vec<EdgeSpec>,
    pub trims: Vec<TrimSpec>,
    pub loops: Vec<(Vec<usize>, i32)>,
    pub faces: Vec<FaceSpec>,
    /// The render mesh the file kept for each face (a wrapped mesh).
    pub render: Vec<Option<Vec<u8>>>,
    /// Parameter-space curves of the trims (wrapped classes), optional.
    pub c2: Vec<Vec<u8>>,
    /// Per trim: its parameter curve index (-1 for none) and end vertices.
    pub trim_extra: Vec<(i32, (i32, i32))>,
}

fn indexes(w: W, v: &[i32]) -> W {
    let mut w = w.i32(v.len() as i32);
    for i in v {
        w = w.i32(*i);
    }
    w
}

/// A wrapped `ON_Brep` from its records. `current` is whether the archive's
/// writer stamp makes the edge and trim domains part of the layout.
pub fn brep(f: Fmt, writer: i64, s: &BrepSpec) -> Vec<u8> {
    let current = f.version >= 3 && writer >= 200_206_180;
    let array = |body: Vec<u8>| f.anon(&body);
    let children = |items: &[Vec<u8>]| {
        let mut parts = vec![P::D(W::new().u8(0x10).i32(items.len() as i32).done())];
        for c in items {
            if c.is_empty() {
                parts.push(P::D(W::new().i32(0).done()));
            } else {
                parts.push(P::D(W::new().i32(1).done()));
                parts.push(P::C(c.clone()));
            }
        }
        f.mixed(ANONYMOUS, &parts)
    };
    // Who refers to whom: the edges at each vertex, the trims of each edge,
    // the loop of each trim and the face of each loop.
    let mut verts = W::new().u8(0x10).i32(s.vertices.len() as i32);
    for (i, p) in s.vertices.iter().enumerate() {
        let at: Vec<i32> = s
            .edges
            .iter()
            .enumerate()
            .filter(|(_, e)| e.v.0 == i as i32 || e.v.1 == i as i32)
            .map(|(k, _)| k as i32)
            .collect();
        verts = indexes(verts.i32(i as i32).pt(*p), &at).f64(0.0);
    }
    let mut edges = W::new().u8(0x10).i32(s.edges.len() as i32);
    for (i, e) in s.edges.iter().enumerate() {
        let of: Vec<i32> = s
            .trims
            .iter()
            .enumerate()
            .filter(|(_, t)| t.edge == i as i32)
            .map(|(k, _)| k as i32)
            .collect();
        edges = edges
            .i32(i as i32)
            .i32(e.curve)
            .i32(i32::from(e.reversed))
            .iv(e.domain.0, e.domain.1)
            .i32(e.v.0)
            .i32(e.v.1);
        edges = indexes(edges, &of).f64(0.0);
        if current {
            edges = edges.iv(e.domain.0, e.domain.1);
        }
    }
    let mut trims = W::new().u8(0x10).i32(s.trims.len() as i32);
    for (i, t) in s.trims.iter().enumerate() {
        let (c2, v) = s.trim_extra.get(i).copied().unwrap_or((-1, (-1, -1)));
        let owner = s
            .loops
            .iter()
            .position(|(l, _)| l.contains(&i))
            .map_or(-1, |l| l as i32);
        trims = trims
            .i32(i as i32)
            .i32(c2)
            .iv(0.0, 1.0)
            .i32(t.edge)
            .i32(v.0)
            .i32(v.1)
            .i32(i32::from(t.reversed))
            .i32(t.kind)
            .i32(0)
            .i32(owner)
            .f64(0.0)
            .f64(0.0);
        trims = if current {
            trims.iv(0.0, 1.0).u8(0).zeros(31)
        } else {
            trims.zeros(48)
        };
        trims = trims.f64(0.0).f64(0.0);
    }
    let mut loops = W::new().u8(0x10).i32(s.loops.len() as i32);
    for (i, (t, kind)) in s.loops.iter().enumerate() {
        let t: Vec<i32> = t.iter().map(|x| *x as i32).collect();
        let face = s
            .faces
            .iter()
            .position(|f| f.loops.contains(&i))
            .map_or(-1, |f| f as i32);
        loops = indexes(loops.i32(i as i32), &t).i32(*kind).i32(face);
    }
    let colours = s.faces.iter().any(|f| f.colour.is_some());
    let minor = if colours { 2 } else { 0 };
    let mut faces = W::new().u8(0x10 | minor).i32(s.faces.len() as i32);
    for (i, fc) in s.faces.iter().enumerate() {
        let l: Vec<i32> = fc.loops.iter().map(|x| *x as i32).collect();
        faces = indexes(faces.i32(i as i32), &l)
            .i32(fc.surface)
            .i32(i32::from(fc.reversed))
            .i32(-1);
    }
    if colours {
        for _ in &s.faces {
            faces = faces.uuid([0; 16]);
        }
        faces = faces.u8(1);
        for fc in &s.faces {
            faces = faces.bytes(&fc.colour.unwrap_or([0; 4]));
        }
    }
    let mut render = Vec::new();
    for i in 0..s.faces.len() {
        match s.render.get(i).and_then(|m| m.as_ref()) {
            Some(m) => {
                render.push(P::D(vec![1]));
                render.push(P::C(m.clone()));
            }
            None => render.push(P::D(vec![0])),
        }
    }
    let parts = [
        P::D(vec![0x31]),
        P::C(children(&s.c2)),
        P::C(children(&s.c3)),
        P::C(children(&s.surfaces)),
        P::C(array(verts.done())),
        P::C(array(edges.done())),
        P::C(array(trims.done())),
        P::C(array(loops.done())),
        P::C(array(faces.done())),
        P::D(vec![0; 48]),
        P::C(f.mixed(ANONYMOUS, &render)),
        P::C(array(W::new().done())),
    ];
    f.class_parts(BREP, &parts)
}

/// A solid from polygons (rings of vertex indices, counter-clockwise seen
/// from outside), each on its own plane.
pub fn polyhedron(f: Fmt, writer: i64, verts: &[[f64; 3]], rings: &[Vec<usize>]) -> Vec<u8> {
    polyhedron_with(f, writer, verts, rings, &[])
}

/// As [`polyhedron`], with a colour for some faces.
pub fn polyhedron_with(
    f: Fmt,
    writer: i64,
    verts: &[[f64; 3]],
    rings: &[Vec<usize>],
    colours: &[Option<[u8; 4]>],
) -> Vec<u8> {
    brep(f, writer, &polyhedron_spec(f, verts, rings, colours))
}

/// The records of [`polyhedron_with`], for a test to damage before writing.
pub fn polyhedron_spec(
    f: Fmt,
    verts: &[[f64; 3]],
    rings: &[Vec<usize>],
    colours: &[Option<[u8; 4]>],
) -> BrepSpec {
    let mut s = BrepSpec {
        vertices: verts.to_vec(),
        ..BrepSpec::default()
    };
    let mut edge_of: std::collections::HashMap<(usize, usize), usize> = Default::default();
    for (fi, ring) in rings.iter().enumerate() {
        // The normal of the ring, from its first corner.
        let (p0, p1) = (verts[ring[0]], verts[ring[1]]);
        let mut n = [0.0; 3];
        for i in 0..ring.len() {
            let (a, b) = (verts[ring[i]], verts[ring[(i + 1) % ring.len()]]);
            let c = cross(a, b);
            for k in 0..3 {
                n[k] += c[k];
            }
        }
        let n = unit(n);
        let x = unit(sub(p1, p0));
        let y = unit(cross(n, x));
        s.surfaces.push(plane(f, p0, x, y));
        let mut trims = Vec::new();
        for i in 0..ring.len() {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            let key = (a.min(b), a.max(b));
            let e = *edge_of.entry(key).or_insert_with(|| {
                s.c3.push(line(f, verts[key.0], verts[key.1]));
                s.edges.push(EdgeSpec {
                    curve: (s.c3.len() - 1) as i32,
                    reversed: false,
                    domain: (0.0, 1.0),
                    v: (key.0 as i32, key.1 as i32),
                });
                s.edges.len() - 1
            });
            {
                let uv = |p: [f64; 3]| {
                    let d = sub(p, p0);
                    [
                        d[0] * x[0] + d[1] * x[1] + d[2] * x[2],
                        d[0] * y[0] + d[1] * y[1] + d[2] * y[2],
                        0.0,
                    ]
                };
                s.c2.push(line2(f, uv(verts[a]), uv(verts[b])));
                s.trim_extra
                    .push((s.c2.len() as i32 - 1, (a as i32, b as i32)));
            }
            s.trims.push(TrimSpec {
                edge: e as i32,
                reversed: a > b,
                kind: 2,
            });
            trims.push(s.trims.len() - 1);
        }
        s.loops.push((trims, 1));
        s.faces.push(FaceSpec {
            loops: vec![s.loops.len() - 1],
            surface: fi as i32,
            reversed: false,
            colour: colours.get(fi).copied().flatten(),
        });
    }
    s
}

/// An axis-aligned box from the origin.
pub fn box_brep(f: Fmt, writer: i64, size: [f64; 3]) -> Vec<u8> {
    box_brep_at(f, writer, [0.0; 3], size, &[])
}

pub fn box_brep_at(
    f: Fmt,
    writer: i64,
    o: [f64; 3],
    size: [f64; 3],
    colours: &[Option<[u8; 4]>],
) -> Vec<u8> {
    brep(f, writer, &box_spec(f, o, size, colours))
}

pub fn box_spec(f: Fmt, o: [f64; 3], size: [f64; 3], colours: &[Option<[u8; 4]>]) -> BrepSpec {
    let (x, y, z) = (size[0], size[1], size[2]);
    let v: Vec<[f64; 3]> = [
        [0.0, 0.0, 0.0],
        [x, 0.0, 0.0],
        [x, y, 0.0],
        [0.0, y, 0.0],
        [0.0, 0.0, z],
        [x, 0.0, z],
        [x, y, z],
        [0.0, y, z],
    ]
    .iter()
    .map(|p| [p[0] + o[0], p[1] + o[1], p[2] + o[2]])
    .collect();
    let rings = vec![
        vec![0, 3, 2, 1],
        vec![4, 5, 6, 7],
        vec![0, 1, 5, 4],
        vec![1, 2, 6, 5],
        vec![2, 3, 7, 6],
        vec![3, 0, 4, 7],
    ];
    polyhedron_spec(f, &v, &rings, colours)
}

/// A cylinder of radius `r` and height `h` about the z axis: a surface of
/// revolution with a seam, and two plane caps with circular edges.
pub fn cylinder_brep(f: Fmt, writer: i64, r: f64, h: f64) -> Vec<u8> {
    let (ex, ey) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    let mut s = BrepSpec {
        vertices: vec![[r, 0.0, 0.0], [r, 0.0, h]],
        ..BrepSpec::default()
    };
    s.c3.push(arc(f, [0.0, 0.0, 0.0], ex, ey, r, 0.0, TAU));
    s.c3.push(arc(f, [0.0, 0.0, h], ex, ey, r, 0.0, TAU));
    s.c3.push(line(f, [r, 0.0, 0.0], [r, 0.0, h]));
    s.surfaces.push(revolution(
        f,
        [0.0; 3],
        [0.0, 0.0, 1.0],
        (0.0, TAU),
        &line(f, [r, 0.0, 0.0], [r, 0.0, h]),
    ));
    // The bottom cap faces down: x along x, y along -y.
    s.surfaces.push(plane(f, [0.0; 3], ex, [0.0, -1.0, 0.0]));
    s.surfaces.push(plane(f, [0.0, 0.0, h], ex, ey));
    s.edges.push(EdgeSpec {
        curve: 0,
        reversed: false,
        domain: (0.0, TAU),
        v: (0, 0),
    });
    s.edges.push(EdgeSpec {
        curve: 1,
        reversed: false,
        domain: (0.0, TAU),
        v: (1, 1),
    });
    s.edges.push(EdgeSpec {
        curve: 2,
        reversed: false,
        domain: (0.0, 1.0),
        v: (0, 1),
    });
    let t = |edge, reversed, kind| TrimSpec {
        edge,
        reversed,
        kind,
    };
    s.trims.push(t(0, false, 2)); // 0: bottom edge of the side
    s.trims.push(t(2, false, 3)); // 1: seam up
    s.trims.push(t(1, true, 2)); // 2: top edge of the side, against its run
    s.trims.push(t(2, true, 3)); // 3: seam down
    s.trims.push(t(0, true, 2)); // 4: bottom cap, clockwise seen from above
    s.trims.push(t(1, false, 2)); // 5: top cap
    s.loops.push((vec![0, 1, 2, 3], 1));
    s.loops.push((vec![4], 1));
    s.loops.push((vec![5], 1));
    {
        let p = TAU;
        let circle = arc(f, [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], r, 0.0, TAU);
        s.c2 = vec![
            line2(f, [0.0, 0.0, 0.0], [p, 0.0, 0.0]),
            line2(f, [p, 0.0, 0.0], [p, 1.0, 0.0]),
            line2(f, [p, 1.0, 0.0], [0.0, 1.0, 0.0]),
            line2(f, [0.0, 1.0, 0.0], [0.0, 0.0, 0.0]),
            circle.clone(),
            circle,
        ];
        s.trim_extra = vec![
            (0, (0, 0)),
            (1, (0, 1)),
            (2, (1, 1)),
            (3, (1, 0)),
            (4, (0, 0)),
            (5, (1, 1)),
        ];
    }
    for (i, l) in [0usize, 1, 2].into_iter().enumerate() {
        s.faces.push(FaceSpec {
            loops: vec![l],
            surface: i as i32,
            reversed: false,
            colour: None,
        });
    }
    brep(f, writer, &s)
}

/// A sphere of radius `r` about the origin: a surface of revolution of a
/// semicircle, whose loop is the seam twice with a singular trim at each pole.
pub fn sphere_brep(f: Fmt, writer: i64, r: f64) -> Vec<u8> {
    let h = std::f64::consts::FRAC_PI_2;
    let meridian = arc(f, [0.0; 3], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], r, -h, h);
    let mut s = BrepSpec {
        vertices: vec![[0.0, 0.0, -r], [0.0, 0.0, r]],
        ..BrepSpec::default()
    };
    s.c3.push(meridian.clone());
    s.surfaces.push(revolution(
        f,
        [0.0; 3],
        [0.0, 0.0, 1.0],
        (0.0, TAU),
        &meridian,
    ));
    s.edges.push(EdgeSpec {
        curve: 0,
        reversed: false,
        domain: (-h, h),
        v: (0, 1),
    });
    let t = |edge, reversed, kind| TrimSpec {
        edge,
        reversed,
        kind,
    };
    s.trims.push(t(-1, false, 4));
    s.trims.push(t(0, false, 3));
    s.trims.push(t(-1, false, 4));
    s.trims.push(t(0, true, 3));
    s.loops.push((vec![0, 1, 2, 3], 1));
    {
        let (p, h) = (TAU, std::f64::consts::FRAC_PI_2);
        s.c2 = vec![
            line2(f, [0.0, -h, 0.0], [p, -h, 0.0]),
            line2(f, [p, -h, 0.0], [p, h, 0.0]),
            line2(f, [p, h, 0.0], [0.0, h, 0.0]),
            line2(f, [0.0, h, 0.0], [0.0, -h, 0.0]),
        ];
        s.trim_extra = vec![(0, (0, 0)), (1, (0, 1)), (2, (1, 1)), (3, (1, 0))];
    }
    s.faces.push(FaceSpec {
        loops: vec![0],
        surface: 0,
        reversed: false,
        colour: None,
    });
    brep(f, writer, &s)
}

/// One face: the part `x` in `w/4..3w/4` of a quadratic Bezier patch
/// `z = k x^2` over `0..w` by `0..d`. The edge curves are whole parabolas and
/// the edges cut them to the face by their proxy domains.
pub fn parabola_face_brep(f: Fmt, writer: i64, w: f64, d: f64, k: f64) -> Vec<u8> {
    let pole = |i: usize, y: f64| {
        let x = [0.0, w / 2.0, w][i];
        let z = [0.0, 0.0, k * w * w][i];
        [x, y, z]
    };
    let mut pts = Vec::new();
    for i in 0..3 {
        for y in [0.0, d] {
            pts.push(pole(i, y));
        }
    }
    let at = |t: f64, y: f64| [w * t, y, k * w * w * t * t];
    let (t0, t1) = (0.25, 0.75);
    let mut s = BrepSpec {
        vertices: vec![at(t0, 0.0), at(t1, 0.0), at(t1, d), at(t0, d)],
        ..BrepSpec::default()
    };
    s.surfaces.push(nurbs_surface(f, 3, 2, 3, 2, &pts));
    s.c3.push(nurbs_curve(
        f,
        3,
        &[pole(0, 0.0), pole(1, 0.0), pole(2, 0.0)],
    ));
    s.c3.push(nurbs_curve(f, 3, &[pole(0, d), pole(1, d), pole(2, d)]));
    s.c3.push(line(f, at(t1, 0.0), at(t1, d)));
    s.c3.push(line(f, at(t0, d), at(t0, 0.0)));
    s.edges.push(EdgeSpec {
        curve: 0,
        reversed: false,
        domain: (t0, t1),
        v: (0, 1),
    });
    s.edges.push(EdgeSpec {
        curve: 2,
        reversed: false,
        domain: (0.0, 1.0),
        v: (1, 2),
    });
    s.edges.push(EdgeSpec {
        curve: 1,
        reversed: true,
        domain: (t0, t1),
        v: (2, 3),
    });
    s.edges.push(EdgeSpec {
        curve: 3,
        reversed: false,
        domain: (0.0, 1.0),
        v: (3, 0),
    });
    for e in 0..4 {
        s.trims.push(TrimSpec {
            edge: e,
            reversed: false,
            kind: 1,
        });
    }
    s.loops.push((vec![0, 1, 2, 3], 1));
    s.c2 = vec![
        line2(f, [t0, 0.0, 0.0], [t1, 0.0, 0.0]),
        line2(f, [t1, 0.0, 0.0], [t1, 1.0, 0.0]),
        line2(f, [t1, 1.0, 0.0], [t0, 1.0, 0.0]),
        line2(f, [t0, 1.0, 0.0], [t0, 0.0, 0.0]),
    ];
    s.trim_extra = vec![(0, (0, 1)), (1, (1, 2)), (2, (2, 3)), (3, (3, 0))];
    s.faces.push(FaceSpec {
        loops: vec![0],
        surface: 0,
        reversed: false,
        colour: None,
    });
    brep(f, writer, &s)
}

// ---- extrusions ------------------------------------------------------------

/// An extrusion of a wrapped profile in the xy plane along z from 0 to
/// `length`, capped.
pub fn extrusion(f: Fmt, profile: &[u8], length: f64) -> Vec<u8> {
    let body = W::new()
        .i32(1)
        .i32(2)
        .bytes(profile)
        .pt([0.0, 0.0, 0.0])
        .pt([0.0, 0.0, length])
        .iv(0.0, 1.0)
        .pt([0.0, 1.0, 0.0])
        .u8(0)
        .u8(0)
        .pt([0.0, 0.0, 1.0])
        .pt([0.0, 0.0, 1.0])
        .iv(0.0, length)
        .u8(0)
        .i32(1)
        .u8(1)
        .u8(1)
        .done();
    f.class(EXTRUSION, &f.anon(&body))
}

/// A closed rectangle `w` by `h` in the xy plane, as a polyline.
pub fn rect_profile(f: Fmt, w: f64, h: f64) -> Vec<u8> {
    polyline(
        f,
        &[
            [0.0, 0.0, 0.0],
            [w, 0.0, 0.0],
            [w, h, 0.0],
            [0.0, h, 0.0],
            [0.0, 0.0, 0.0],
        ],
    )
}

pub fn circle_profile(f: Fmt, r: f64) -> Vec<u8> {
    arc(f, [0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], r, 0.0, TAU)
}

// ---- meshes ----------------------------------------------------------------

fn f32s(v: &[[f32; 3]]) -> Vec<u8> {
    v.iter().flatten().flat_map(|c| c.to_le_bytes()).collect()
}

/// A mesh of quads (a triangle repeats its last corner). With `compressed`,
/// the major-3 layout whose channels are zlib streams in anonymous chunks.
pub fn mesh(
    f: Fmt,
    compressed: bool,
    verts: &[[f32; 3]],
    faces: &[[u32; 4]],
    normals: Option<&[[f32; 3]]>,
    colours: Option<&[[u8; 4]]>,
) -> Vec<u8> {
    let mut w = W::new()
        .u8(if compressed { 0x31 } else { 0x11 })
        .i32(verts.len() as i32)
        .i32(faces.len() as i32)
        .zeros(64 + 16 + 64 + 4)
        .zeros(5)
        .i32(4);
    for q in faces {
        for i in q {
            w = w.u32(*i);
        }
    }
    let pos = f32s(verts);
    let nrm = normals.map(f32s).unwrap_or_default();
    let col: Vec<u8> = colours.map(|c| c.concat()).unwrap_or_default();
    if compressed {
        for data in [&pos, &nrm, &Vec::new(), &Vec::new(), &col] {
            if data.is_empty() {
                w = w.u32(0);
                continue;
            }
            w = w
                .u32(data.len() as u32)
                .u32(crc32(data))
                .u8(1)
                .bytes(&f.anon(&zlib_stored(data)));
        }
    } else {
        w = w.i32(verts.len() as i32).bytes(&pos);
        w = match normals {
            Some(_) => w.i32(verts.len() as i32).bytes(&nrm),
            None => w.i32(0),
        };
        w = w.i32(0).i32(0);
        w = match colours {
            Some(_) => w.i32(verts.len() as i32).bytes(&col),
            None => w.i32(0),
        };
    }
    f.class(MESH, &w.done())
}

/// The unit cube's eight corners and six quads, facing outward.
pub fn cube_mesh(f: Fmt, compressed: bool, size: f32) -> Vec<u8> {
    let s = size;
    let v = [
        [0.0, 0.0, 0.0],
        [s, 0.0, 0.0],
        [s, s, 0.0],
        [0.0, s, 0.0],
        [0.0, 0.0, s],
        [s, 0.0, s],
        [s, s, s],
        [0.0, s, s],
    ];
    let q = [
        [0, 3, 2, 1],
        [4, 5, 6, 7],
        [0, 1, 5, 4],
        [1, 2, 6, 5],
        [2, 3, 7, 6],
        [3, 0, 4, 7],
    ];
    mesh(f, compressed, &v, &q, None, None)
}

// ---- tables ----------------------------------------------------------------

/// Object attributes, as the tagged (version 2) layout.
#[derive(Clone)]
pub struct Attr {
    pub id: Uuid,
    pub layer: i32,
    pub name: String,
    pub material: Option<i32>,
    pub colour: Option<[u8; 4]>,
    pub colour_source: u8,
    pub material_source: u8,
    pub mode: u8,
    pub visible: bool,
}

impl Attr {
    pub fn new(n: u8) -> Self {
        Self {
            id: id(n),
            layer: 0,
            name: String::new(),
            material: None,
            colour: None,
            colour_source: 0,
            material_source: 0,
            mode: 0,
            visible: true,
        }
    }
    pub fn layer(mut self, l: i32) -> Self {
        self.layer = l;
        self
    }
    pub fn named(mut self, n: &str) -> Self {
        self.name = n.into();
        self
    }
    pub fn colour(mut self, c: [u8; 3]) -> Self {
        self.colour = Some([c[0], c[1], c[2], 255]);
        self.colour_source = 1;
        self
    }
    pub fn material(mut self, i: i32) -> Self {
        self.material = Some(i);
        self.material_source = 1;
        self
    }
    pub fn member(mut self) -> Self {
        self.mode = 3;
        self
    }
    pub fn hidden(mut self) -> Self {
        self.visible = false;
        self
    }
    fn data(&self) -> Vec<u8> {
        let mut w = W::new().u8(0x20).uuid(self.id).i32(self.layer);
        if !self.name.is_empty() {
            w = w.u8(1).s16(&self.name);
        }
        if let Some(m) = self.material {
            w = w.u8(4).i32(m);
        }
        if let Some(c) = self.colour {
            w = w.u8(6).bytes(&c);
        }
        if !self.visible {
            w = w.u8(11).u8(0);
        }
        if self.mode != 0 {
            w = w.u8(12).u8(self.mode);
        }
        if self.colour_source != 0 {
            w = w.u8(13).u8(self.colour_source);
        }
        if self.material_source != 0 {
            w = w.u8(16).u8(self.material_source);
        }
        w.u8(0).done()
    }
}

/// An object record: a wrapped class and its attributes.
pub fn object(f: Fmt, class: &[u8], attr: Option<&Attr>) -> Vec<u8> {
    let mut body = f.short(0x8200_0071, 1);
    body.extend(class);
    if let Some(a) = attr {
        body.extend(f.long(0x0200_8072, &a.data()));
    }
    body.extend(f.short(0x8200_007f, 0));
    f.container(0x2000_8070, &body)
}

/// A layer record. `parent` is the id of a parent layer.
pub fn layer(
    f: Fmt,
    index: i32,
    name: &str,
    colour: [u8; 3],
    visible: bool,
    me: Option<u8>,
    parent: Option<u8>,
) -> Vec<u8> {
    let minor = if parent.is_some() { 6 } else { 5 };
    let mut w = W::new()
        .u8(0x10 | minor)
        .i32(if visible { 0 } else { 1 })
        .i32(index)
        .i32(0)
        .i32(-1)
        .i32(-1)
        .bytes(&[colour[0], colour[1], colour[2], 0])
        .zeros(2 + 2 + 8 + 8)
        .s16(name)
        .u8(u8::from(visible))
        .i32(0)
        .zeros(12)
        .u8(0)
        .uuid(me.map(id).unwrap_or([0; 16]));
    if let Some(p) = parent {
        w = w.uuid(id(p)).u8(1);
    }
    f.container(0x2000_8050, &f.class(LAYER, &w.done()))
}

/// A material record (the framed layout of version 5 and later).
pub fn material(f: Fmt, index: i32, name: &str, diffuse: [u8; 3], transparency: f64) -> Vec<u8> {
    let component = W::new()
        .i32(1)
        .i32(0)
        .u32(4 | 8)
        .i32(index)
        .s16(name)
        .done();
    let body = W::new()
        .i32(1)
        .i32(0)
        .bytes(&f.anon(&component))
        .uuid([0; 16])
        .bytes(&[10, 10, 10, 255])
        .bytes(&[diffuse[0], diffuse[1], diffuse[2], 255])
        .zeros(16)
        .f64(1.0)
        .f64(0.0)
        .f64(0.0)
        .f64(transparency)
        .done();
    f.container(0x2000_8040, &f.class(MATERIAL, &f.anon(&body)))
}

/// An instance definition record whose members are the objects with the
/// given ids. `v6` picks the layout that opens with an anonymous chunk, the
/// other the one of version 5.
pub fn idef(f: Fmt, v6: bool, me: u8, name: &str, members: &[u8]) -> Vec<u8> {
    let data = if v6 {
        let comp = W::new()
            .i32(1)
            .i32(0)
            .u32(1 | 8)
            .uuid(id(me))
            .s16(name)
            .done();
        let mut w = W::new()
            .i32(1)
            .i32(0)
            .bytes(&f.anon(&comp))
            .u32(1)
            .bytes(&f.anon(&W::new().i32(0).done()))
            .s16("")
            .s16("")
            .s16("")
            .zeros(48)
            .u8(1)
            .i32(members.len() as i32);
        for m in members {
            w = w.uuid(id(*m));
        }
        f.anon(&w.done())
    } else {
        let mut w = W::new().u8(0x16).uuid(id(me)).i32(members.len() as i32);
        for m in members {
            w = w.uuid(id(*m));
        }
        w.s16(name).done()
    };
    f.container(0x2000_8076, &f.class(IDEF, &data))
}

/// An instance reference: the definition, and a row-major transform.
pub fn iref(f: Fmt, def: u8, m: [[f64; 4]; 4]) -> Vec<u8> {
    let mut w = W::new().u8(0x10).uuid(id(def));
    for row in m {
        for v in row {
            w = w.f64(v);
        }
    }
    f.class(IREF, &w.zeros(48).done())
}

pub fn translation(x: f64, y: f64, z: f64) -> [[f64; 4]; 4] {
    [
        [1.0, 0.0, 0.0, x],
        [0.0, 1.0, 0.0, y],
        [0.0, 0.0, 1.0, z],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// Everything an archive holds.
#[derive(Clone)]
pub struct Archive {
    pub version: u32,
    pub writer: i64,
    /// The unit code, and the metres per unit of a custom unit.
    pub unit: Option<(i32, f64)>,
    pub layers: Vec<Vec<u8>>,
    pub materials: Vec<Vec<u8>>,
    pub idefs: Vec<Vec<u8>>,
    pub objects: Vec<Vec<u8>>,
}

impl Archive {
    pub fn new(version: u32) -> Self {
        Self {
            version,
            writer: 200_900_000,
            unit: Some((2, 0.0)),
            layers: Vec::new(),
            materials: Vec::new(),
            idefs: Vec::new(),
            objects: Vec::new(),
        }
    }
    pub fn fmt(&self) -> Fmt {
        Fmt {
            version: self.version,
        }
    }
    pub fn bytes(&self) -> Vec<u8> {
        let f = self.fmt();
        let mut out = b"3D Geometry File Format ".to_vec();
        out.extend(format!("{:>8}", self.version).bytes());
        out.extend(f.table(0x1000_0014, &[f.short(0xa000_0026, self.writer)]));
        if let Some((code, custom)) = self.unit {
            let w = W::new()
                .i32(102)
                .i32(code)
                .f64(0.001)
                .f64(0.01)
                .f64(0.01)
                .i32(0)
                .i32(0)
                .f64(custom)
                .s16("")
                .done();
            out.extend(f.table(0x1000_0015, &[f.long(0x2000_8031, &w)]));
        }
        out.extend(f.table(0x1000_0010, &self.materials));
        out.extend(f.table(0x1000_0011, &self.layers));
        out.extend(f.table(0x1000_0021, &self.idefs));
        out.extend(f.table(0x1000_0013, &self.objects));
        out.extend(f.long(0x7fff, &[0; 8]));
        out
    }
}

/// An archive of version 70 holding one wrapped object.
pub fn single(class: &[u8]) -> Vec<u8> {
    let mut a = Archive::new(70);
    let f = a.fmt();
    a.objects.push(object(f, class, None));
    a.bytes()
}
