//! A DEFLATE compressor (RFC 1951) with the zlib (RFC 1950) and gzip
//! (RFC 1952) wrappers, ported from `miniz_oxide` 0.9.1 (MIT; see
//! `THIRD-PARTY-NOTICES.md`).
//!
//! Files followed:
//!
//! - `deflate/core.rs`: the per-level probe counts (`NUM_PROBES`) and the way
//!   they become the two chain-search budgets, the 15-bit three-byte hash and
//!   its chains, `find_match` (the grouped chain walk, the two-byte pre-check,
//!   the "far and small" rejection of length-3 matches 8 KiB or more away),
//!   the lazy-matching state machine of `compress_normal` (greedy for levels
//!   0 to 3, lazy otherwise, no look-ahead for matches of 128 or more), the
//!   Huffman builder (`calculate_minimum_redundancy`, `enforce_max_code_size`,
//!   canonical code assignment) and the dynamic-block header packing
//!   (`start_dynamic_block`, the run-length coding of code lengths),
//! - `deflate/zlib.rs`: the zlib header's level hint.
//!
//! What is omitted: the streaming and callback machinery (this is a
//! single-shot slice-to-`Vec` API; the whole input is the dictionary, so there
//! is no ring buffer or flush state), `compress_fast` (level 1 goes through
//! the same greedy chain search with miniz's level-1 probe counts), the
//! strategies (filtered, Huffman-only, RLE, fixed), the raw-block heuristics
//! based on buffer fullness, `deflate/stored.rs` (stored blocks are written
//! directly), and the C API.
//!
//! Where it differs from the original: each block is written as whichever of
//! stored, static or dynamic is smallest (miniz decides by simpler rules);
//! blocks end after a fixed number of symbols; chain positions are stored
//! offset by one so a match at position 0 can be found; frequencies are `u32`.
//! The output is valid DEFLATE but not byte-identical to miniz's.

use crate::inflate::{adler32, crc32};

/// A compression level, 0 to 10 as in miniz (and zlib, 0 to 9, plus 10).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Level(u8);

impl Level {
    /// Level 0: stored blocks only.
    pub const NONE: Level = Level(0);
    /// Level 1: greedy, one chain probe.
    pub const FAST: Level = Level(1);
    /// Level 6: lazy matching with a moderate chain budget.
    pub const DEFAULT: Level = Level(6);
    /// Level 9: lazy matching with a large chain budget.
    pub const BEST: Level = Level(9);

    /// A level from `n`, clamped to 0..=10.
    pub const fn new(n: u8) -> Level {
        Level(if n > 10 { 10 } else { n })
    }

    /// The numeric level, 0..=10.
    pub const fn get(self) -> u8 {
        self.0
    }
}

impl Default for Level {
    fn default() -> Self {
        Level::DEFAULT
    }
}

/// Raw DEFLATE (RFC 1951) of `data`.
pub fn deflate(data: &[u8], level: Level) -> Vec<u8> {
    let mut w = BitWriter::new();
    if level.0 == 0 {
        write_stored(&mut w, data, true);
    } else {
        compress(&mut w, data, level);
    }
    w.finish()
}

/// zlib (RFC 1950) of `data`: a two-byte header, the DEFLATE stream and the
/// Adler-32 of `data`.
pub fn zlib_compress(data: &[u8], level: Level) -> Vec<u8> {
    // The FLEVEL hint, as miniz's `zlib.rs` picks it.
    let flevel: u8 = match level.0 {
        0 | 1 => 0,
        2..=5 => 1,
        6 => 2,
        _ => 3,
    };
    let cmf = 0x78u8;
    let mut flg = flevel << 6;
    let check = (u16::from(cmf) * 256 + u16::from(flg)) % 31;
    if check != 0 {
        flg += (31 - check) as u8;
    }
    let mut out = vec![cmf, flg];
    out.extend_from_slice(&deflate(data, level));
    out.extend_from_slice(&adler32(data).to_be_bytes());
    out
}

/// gzip (RFC 1952) of `data` with a minimal header (no name, modification
/// time 0, OS 255 "unknown"), then the CRC-32 and the length modulo 2^32.
pub fn gzip_compress(data: &[u8], level: Level) -> Vec<u8> {
    let xfl = match level.0 {
        0 | 1 => 4,
        9 | 10 => 2,
        _ => 0,
    };
    let mut out = vec![0x1f, 0x8b, 8, 0, 0, 0, 0, 0, xfl, 255];
    out.extend_from_slice(&deflate(data, level));
    out.extend_from_slice(&crc32(data).to_le_bytes());
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out
}

// ---------------------------------------------------------------------------
// Bit output

struct BitWriter {
    out: Vec<u8>,
    buf: u64,
    n: u32,
}

impl BitWriter {
    fn new() -> Self {
        BitWriter {
            out: Vec::new(),
            buf: 0,
            n: 0,
        }
    }

    /// Writes the low `len` (at most 16) bits of `bits`, least significant
    /// first.
    fn put(&mut self, bits: u32, len: u32) {
        self.buf |= u64::from(bits) << self.n;
        self.n += len;
        while self.n >= 8 {
            self.out.push(self.buf as u8);
            self.buf >>= 8;
            self.n -= 8;
        }
    }

    fn bit_len(&self) -> usize {
        self.out.len() * 8 + self.n as usize
    }

    fn align(&mut self) {
        if self.n > 0 {
            self.put(0, 8 - self.n);
        }
    }

    fn finish(mut self) -> Vec<u8> {
        self.align();
        self.out
    }
}

/// Stored blocks (type 00) of at most 65,535 bytes each. With `last`, the final
/// block carries BFINAL; an empty input still produces one (empty) block.
fn write_stored(w: &mut BitWriter, data: &[u8], last: bool) {
    let mut chunks = data.chunks(0xFFFF).peekable();
    if chunks.peek().is_none() {
        write_stored_block(w, &[], last);
        return;
    }
    while let Some(chunk) = chunks.next() {
        write_stored_block(w, chunk, last && chunks.peek().is_none());
    }
}

fn write_stored_block(w: &mut BitWriter, chunk: &[u8], final_block: bool) {
    w.put(u32::from(final_block), 3);
    w.align();
    let len = chunk.len() as u16;
    w.out.extend_from_slice(&len.to_le_bytes());
    w.out.extend_from_slice(&(!len).to_le_bytes());
    w.out.extend_from_slice(chunk);
}

// ---------------------------------------------------------------------------
// Tables

const MIN_MATCH: usize = 3;
const MAX_MATCH: usize = 258;
const WINDOW: usize = 32 * 1024;
const WINDOW_MASK: usize = WINDOW - 1;
const HASH_BITS: u32 = 15;
const HASH_SIZE: usize = 1 << HASH_BITS;
const HASH_SHIFT: u32 = HASH_BITS.div_ceil(3);

/// The most symbols a block holds before it is written.
const BLOCK_SYMBOLS: usize = 60_000;

/// miniz's `NUM_PROBES`: chain-search effort per level.
const NUM_PROBES: [u32; 11] = [0, 1, 6, 32, 16, 32, 128, 256, 512, 768, 1500];

const LEN_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131,
    163, 195, 227, 258,
];
const LEN_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];

/// Length code index (0..29) for each match length 0..=258.
const LEN_CODE: [u8; MAX_MATCH + 1] = {
    let mut t = [0u8; MAX_MATCH + 1];
    let mut len = MIN_MATCH;
    while len <= MAX_MATCH {
        let mut c = 28;
        while LEN_BASE[c] as usize > len {
            c -= 1;
        }
        // 258 is its own code (28); 227 + 31 would otherwise also reach it.
        t[len] = c as u8;
        len += 1;
    }
    t
};

/// Distance code and its extra bits for `dist` 1..=32768.
fn dist_code(dist: usize) -> (usize, u32, u32) {
    let x = (dist - 1) as u32;
    if x < 4 {
        (x as usize, 0, 0)
    } else {
        let nb = 31 - x.leading_zeros();
        let code = (2 * nb + ((x >> (nb - 1)) & 1)) as usize;
        let bits = nb - 1;
        (code, bits, x & ((1 << bits) - 1))
    }
}

const CODE_LENGTH_ORDER: [usize; 19] = [
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
];

// ---------------------------------------------------------------------------
// Huffman codes

#[derive(Clone, Copy)]
struct SymFreq {
    key: u32,
    index: u16,
}

/// miniz's `calculate_minimum_redundancy`: on entry the keys are frequencies
/// sorted ascending; on exit they are code lengths (Moffat and Katajainen's
/// in-place algorithm).
fn minimum_redundancy(symbols: &mut [SymFreq]) {
    match symbols.len() {
        0 => {}
        1 => symbols[0].key = 1,
        n => {
            symbols[0].key += symbols[1].key;
            let mut root = 0;
            let mut leaf = 2;
            for next in 1..n - 1 {
                if leaf >= n || symbols[root].key < symbols[leaf].key {
                    symbols[next].key = symbols[root].key;
                    symbols[root].key = next as u32;
                    root += 1;
                } else {
                    symbols[next].key = symbols[leaf].key;
                    leaf += 1;
                }
                if leaf >= n || (root < next && symbols[root].key < symbols[leaf].key) {
                    symbols[next].key += symbols[root].key;
                    symbols[root].key = next as u32;
                    root += 1;
                } else {
                    symbols[next].key += symbols[leaf].key;
                    leaf += 1;
                }
            }
            symbols[n - 2].key = 0;
            for next in (0..n - 2).rev() {
                symbols[next].key = symbols[symbols[next].key as usize].key + 1;
            }
            let mut avbl = 1u32;
            let mut used = 0u32;
            let mut depth = 0u32;
            let mut root = (n - 2) as i64;
            let mut next = (n - 1) as i64;
            while avbl > 0 {
                while root >= 0 && symbols[root as usize].key == depth {
                    used += 1;
                    root -= 1;
                }
                while avbl > used {
                    symbols[next as usize].key = depth;
                    next -= 1;
                    avbl -= 1;
                }
                avbl = 2 * used;
                depth += 1;
                used = 0;
            }
        }
    }
}

/// miniz's `enforce_max_code_size`: folds code lengths above `max` into `max`
/// and repairs the Kraft sum.
fn enforce_max_code_size(num_codes: &mut [i32], list_len: usize, max: usize) {
    if list_len <= 1 {
        return;
    }
    let over: i32 = num_codes[max + 1..].iter().sum();
    num_codes[max] += over;
    let total = num_codes[1..=max]
        .iter()
        .rev()
        .enumerate()
        .fold(0u32, |t, (i, &x)| t + ((x as u32) << i));
    for _ in (1u32 << max)..total {
        num_codes[max] -= 1;
        for i in (1..max).rev() {
            if num_codes[i] != 0 {
                num_codes[i] -= 1;
                num_codes[i + 1] += 2;
                break;
            }
        }
    }
}

/// Code lengths (at most `limit`) for the symbol counts in `counts`.
fn code_sizes(counts: &[u32], limit: usize) -> Vec<u8> {
    let mut sizes = vec![0u8; counts.len()];
    let mut symbols: Vec<SymFreq> = counts
        .iter()
        .enumerate()
        .filter(|&(_, &c)| c != 0)
        .map(|(i, &c)| SymFreq {
            key: c,
            index: i as u16,
        })
        .collect();
    // A stable sort by frequency, like miniz's radix sort over index order.
    symbols.sort_by_key(|s| s.key);
    minimum_redundancy(&mut symbols);

    // Depths cannot exceed the symbol count (at most 288).
    let mut num_codes = [0i32; 320];
    for s in &symbols {
        num_codes[s.key as usize] += 1;
    }
    enforce_max_code_size(&mut num_codes, symbols.len(), limit);

    let mut last = symbols.len();
    for (len, &n) in num_codes.iter().enumerate().take(limit + 1).skip(1) {
        let first = last - n as usize;
        for s in &symbols[first..last] {
            sizes[usize::from(s.index)] = len as u8;
        }
        last = first;
    }
    sizes
}

/// Canonical Huffman codes for `sizes`, already bit-reversed for output.
fn canonical_codes(sizes: &[u8]) -> Vec<u16> {
    let mut count = [0u32; 17];
    for &s in sizes {
        count[usize::from(s)] += 1;
    }
    count[0] = 0;
    let mut next = [0u32; 17];
    let mut code = 0u32;
    for len in 1..=15 {
        code = (code + count[len - 1]) << 1;
        next[len] = code;
    }
    sizes
        .iter()
        .map(|&s| {
            if s == 0 {
                return 0;
            }
            let c = next[usize::from(s)];
            next[usize::from(s)] += 1;
            (c as u16).reverse_bits() >> (16 - u32::from(s))
        })
        .collect()
}

fn static_sizes() -> (Vec<u8>, Vec<u8>) {
    let mut lit = vec![8u8; 288];
    lit[144..256].fill(9);
    lit[256..280].fill(7);
    (lit, vec![5u8; 30])
}

/// The dynamic block's header: how the two code-length tables are sent.
struct DynamicHeader {
    num_lit: usize,
    num_dist: usize,
    /// The run-length coded lengths: symbols 0..=18, each 16/17/18 followed by
    /// its extra-bits value.
    packed: Vec<u8>,
    cl_sizes: Vec<u8>,
    cl_codes: Vec<u16>,
    num_cl: usize,
}

impl DynamicHeader {
    fn new(lit_sizes: &[u8], dist_sizes: &[u8]) -> Self {
        let num_lit = 286
            - lit_sizes[257..286]
                .iter()
                .rev()
                .take_while(|&&x| x == 0)
                .count();
        let num_dist = 30
            - dist_sizes[1..30]
                .iter()
                .rev()
                .take_while(|&&x| x == 0)
                .count();
        let mut all = Vec::with_capacity(num_lit + num_dist);
        all.extend_from_slice(&lit_sizes[..num_lit]);
        all.extend_from_slice(&dist_sizes[..num_dist]);

        let mut packed = Vec::new();
        let mut counts = [0u32; 19];
        let mut z_count = 0u32;
        let mut repeat = 0u32;
        let mut prev = 0xFFu8;

        let flush_repeat =
            |repeat: &mut u32, prev: u8, packed: &mut Vec<u8>, counts: &mut [u32; 19]| {
                if *repeat != 0 {
                    if *repeat < 3 {
                        counts[usize::from(prev)] += *repeat;
                        for _ in 0..*repeat {
                            packed.push(prev);
                        }
                    } else {
                        counts[16] += 1;
                        packed.extend_from_slice(&[16, (*repeat - 3) as u8]);
                    }
                    *repeat = 0;
                }
            };
        let flush_zeros = |z: &mut u32, packed: &mut Vec<u8>, counts: &mut [u32; 19]| {
            if *z != 0 {
                if *z < 3 {
                    counts[0] += *z;
                    for _ in 0..*z {
                        packed.push(0);
                    }
                } else if *z <= 10 {
                    counts[17] += 1;
                    packed.extend_from_slice(&[17, (*z - 3) as u8]);
                } else {
                    counts[18] += 1;
                    packed.extend_from_slice(&[18, (*z - 11) as u8]);
                }
                *z = 0;
            }
        };

        for &size in &all {
            if size == 0 {
                flush_repeat(&mut repeat, prev, &mut packed, &mut counts);
                z_count += 1;
                if z_count == 138 {
                    flush_zeros(&mut z_count, &mut packed, &mut counts);
                }
            } else {
                flush_zeros(&mut z_count, &mut packed, &mut counts);
                if size != prev {
                    flush_repeat(&mut repeat, prev, &mut packed, &mut counts);
                    counts[usize::from(size)] += 1;
                    packed.push(size);
                } else {
                    repeat += 1;
                    if repeat == 6 {
                        flush_repeat(&mut repeat, prev, &mut packed, &mut counts);
                    }
                }
            }
            prev = size;
        }
        if repeat != 0 {
            flush_repeat(&mut repeat, prev, &mut packed, &mut counts);
        } else {
            flush_zeros(&mut z_count, &mut packed, &mut counts);
        }

        let cl_sizes = code_sizes(&counts, 7);
        let cl_codes = canonical_codes(&cl_sizes);
        let num_cl = (19
            - CODE_LENGTH_ORDER
                .iter()
                .rev()
                .take_while(|&&s| cl_sizes[s] == 0)
                .count())
        .max(4);
        DynamicHeader {
            num_lit,
            num_dist,
            packed,
            cl_sizes,
            cl_codes,
            num_cl,
        }
    }

    /// Bits the header takes after the three block-type bits.
    fn bits(&self) -> usize {
        let mut bits = 5 + 5 + 4 + 3 * self.num_cl;
        let mut i = 0;
        while i < self.packed.len() {
            let code = usize::from(self.packed[i]);
            i += 1;
            bits += usize::from(self.cl_sizes[code]);
            if code >= 16 {
                bits += [2, 3, 7][code - 16];
                i += 1;
            }
        }
        bits
    }

    fn write(&self, w: &mut BitWriter) {
        w.put((self.num_lit - 257) as u32, 5);
        w.put((self.num_dist - 1) as u32, 5);
        w.put((self.num_cl - 4) as u32, 4);
        for &s in &CODE_LENGTH_ORDER[..self.num_cl] {
            w.put(u32::from(self.cl_sizes[s]), 3);
        }
        let mut i = 0;
        while i < self.packed.len() {
            let code = usize::from(self.packed[i]);
            i += 1;
            w.put(
                u32::from(self.cl_codes[code]),
                u32::from(self.cl_sizes[code]),
            );
            if code >= 16 {
                w.put(u32::from(self.packed[i]), [2, 3, 7][code - 16]);
                i += 1;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// LZ77

/// One symbol: a literal (`dist == 0`, `value` the byte) or a match.
#[derive(Clone, Copy)]
struct Symbol {
    value: u16,
    dist: u16,
}

/// Hash chains over the input. Positions are stored plus one so that 0 can
/// mean "none"; `next` is indexed by position modulo the window.
struct Chains {
    head: Vec<usize>,
    next: Vec<usize>,
}

fn hash3(d: &[u8], p: usize) -> usize {
    ((usize::from(d[p]) << (2 * HASH_SHIFT))
        ^ (usize::from(d[p + 1]) << HASH_SHIFT)
        ^ usize::from(d[p + 2]))
        & (HASH_SIZE - 1)
}

impl Chains {
    fn insert(&mut self, d: &[u8], p: usize) {
        let h = hash3(d, p);
        self.next[p & WINDOW_MASK] = self.head[h];
        self.head[h] = p + 1;
    }
}

/// miniz's `find_match`: the longest match for `data[pos..]` longer than
/// `match_len` within `max_dist`, or the arguments back. `probes` are the two
/// budgets for a current match shorter than 32 and for a longer one; the budget
/// is spent once per group of three chain hops.
#[allow(clippy::too_many_arguments)]
fn find_match(
    data: &[u8],
    chains: &Chains,
    pos: usize,
    max_dist: usize,
    max_match_len: usize,
    probes: [u32; 2],
    mut match_dist: usize,
    mut match_len: usize,
) -> (usize, usize) {
    let max_match_len = max_match_len.min(MAX_MATCH);
    match_len = match_len.max(1);
    if max_match_len <= match_len {
        return (match_dist, match_len);
    }
    let mut left = if match_len < 32 { probes[0] } else { probes[1] };
    let mut cur = chains.head[hash3(data, pos)];
    // The last byte of the current match and the byte after it.
    let mut c01 = (data[pos + match_len - 1], data[pos + match_len]);
    loop {
        left = left.saturating_sub(1);
        if left == 0 {
            return (match_dist, match_len);
        }
        let mut candidate = None;
        for _ in 0..3 {
            if cur == 0 {
                return (match_dist, match_len);
            }
            let p = cur - 1;
            if p >= pos || pos - p > max_dist {
                return (match_dist, match_len);
            }
            // Chain entries only ever point backwards; anything else is a
            // slot reused by a newer position.
            let following = chains.next[p & WINDOW_MASK];
            cur = if following != 0 && following > p {
                0
            } else {
                following
            };
            if data[p + match_len - 1] == c01.0 && data[p + match_len] == c01.1 {
                candidate = Some(p);
                break;
            }
        }
        let Some(p) = candidate else { continue };
        if data[p] != data[pos] || data[p + 1] != data[pos + 1] {
            continue;
        }
        let mut len = 2;
        while len < max_match_len && data[p + len] == data[pos + len] {
            len += 1;
        }
        if len > match_len {
            match_dist = pos - p;
            match_len = len;
            if len >= max_match_len {
                return (match_dist, match_len);
            }
            c01 = (data[pos + match_len - 1], data[pos + match_len]);
        }
    }
}

fn compress(w: &mut BitWriter, data: &[u8], level: Level) {
    let n = data.len();
    let probe_budget = NUM_PROBES[usize::from(level.0)];
    // `probes_from_flags` in miniz.
    let probes = [
        1 + probe_budget.div_ceil(3),
        1 + (probe_budget >> 2).div_ceil(3),
    ];
    let greedy = level.0 <= 3;

    let mut chains = Chains {
        head: vec![0; HASH_SIZE],
        next: vec![0; WINDOW],
    };
    let mut syms: Vec<Symbol> = Vec::new();
    let mut block_start = 0usize;
    let mut block_bytes = 0usize;
    let mut inserted = 0usize;

    let mut i = 0usize;
    let (mut saved_len, mut saved_dist, mut saved_lit) = (0usize, 0usize, 0u8);

    while i < n {
        // Everything before `i` must be searchable.
        while inserted < i {
            if inserted + MIN_MATCH <= n {
                chains.insert(data, inserted);
            }
            inserted += 1;
        }
        let max_len = (n - i).min(MAX_MATCH);
        let mut cur_dist = 0;
        let mut cur_len = if saved_len != 0 {
            saved_len
        } else {
            MIN_MATCH - 1
        };
        if max_len >= MIN_MATCH {
            (cur_dist, cur_len) = find_match(
                data,
                &chains,
                i,
                i.min(WINDOW),
                max_len,
                probes,
                cur_dist,
                cur_len,
            );
        }
        if cur_len == MIN_MATCH && cur_dist >= 8 * 1024 {
            cur_dist = 0;
            cur_len = 0;
        }

        let mut advance = 1;
        let record =
            |syms: &mut Vec<Symbol>, bytes: &mut usize, len: usize, dist: usize, lit: u8| {
                if dist == 0 {
                    syms.push(Symbol {
                        value: u16::from(lit),
                        dist: 0,
                    });
                    *bytes += 1;
                } else {
                    syms.push(Symbol {
                        value: len as u16,
                        dist: dist as u16,
                    });
                    *bytes += len;
                }
            };
        if saved_len != 0 {
            if cur_len > saved_len {
                record(&mut syms, &mut block_bytes, 1, 0, saved_lit);
                if cur_len >= 128 {
                    record(&mut syms, &mut block_bytes, cur_len, cur_dist, 0);
                    saved_len = 0;
                    advance = cur_len;
                } else {
                    saved_lit = data[i];
                    saved_dist = cur_dist;
                    saved_len = cur_len;
                }
            } else {
                record(&mut syms, &mut block_bytes, saved_len, saved_dist, 0);
                advance = saved_len - 1;
                saved_len = 0;
            }
        } else if cur_dist == 0 {
            record(&mut syms, &mut block_bytes, 1, 0, data[i]);
        } else if greedy || cur_len >= 128 {
            record(&mut syms, &mut block_bytes, cur_len, cur_dist, 0);
            advance = cur_len;
        } else {
            saved_lit = data[i];
            saved_dist = cur_dist;
            saved_len = cur_len;
        }
        i += advance;

        if syms.len() >= BLOCK_SYMBOLS {
            let raw = &data[block_start..block_start + block_bytes];
            write_block(w, &syms, raw, false);
            block_start += block_bytes;
            block_bytes = 0;
            syms.clear();
        }
    }
    let raw = &data[block_start..block_start + block_bytes];
    debug_assert_eq!(block_start + block_bytes, n);
    write_block(w, &syms, raw, true);
}

// ---------------------------------------------------------------------------
// Blocks

/// Writes `syms` (which encode `raw`) as the smallest of a stored, a static
/// and a dynamic block.
fn write_block(w: &mut BitWriter, syms: &[Symbol], raw: &[u8], last: bool) {
    let mut lit_counts = vec![0u32; 286];
    let mut dist_counts = vec![0u32; 30];
    let mut extra_bits = 0usize;
    for s in syms {
        if s.dist == 0 {
            lit_counts[usize::from(s.value)] += 1;
        } else {
            let lc = usize::from(LEN_CODE[usize::from(s.value)]);
            lit_counts[257 + lc] += 1;
            extra_bits += usize::from(LEN_EXTRA[lc]);
            let (dc, db, _) = dist_code(usize::from(s.dist));
            dist_counts[dc] += 1;
            extra_bits += db as usize;
        }
    }
    lit_counts[256] = 1;

    let cost = |lit: &[u8], dist: &[u8]| -> usize {
        let l: usize = lit_counts
            .iter()
            .zip(lit)
            .map(|(&c, &s)| c as usize * usize::from(s))
            .sum();
        let d: usize = dist_counts
            .iter()
            .zip(dist)
            .map(|(&c, &s)| c as usize * usize::from(s))
            .sum();
        l + d + extra_bits
    };

    let (static_lit, static_dist) = static_sizes();
    let static_bits = 3 + cost(&static_lit, &static_dist);

    let dyn_lit = code_sizes(&lit_counts, 15);
    let dyn_dist = code_sizes(&dist_counts, 15);
    let header = DynamicHeader::new(&dyn_lit, &dyn_dist);
    let dynamic_bits = 3 + header.bits() + cost(&dyn_lit, &dyn_dist);

    // Stored: each chunk costs its three bits, padding, four length bytes and
    // the data.
    let chunks = raw.len().div_ceil(0xFFFF).max(1);
    let first_pad = (8 - (w.bit_len() + 3) % 8) % 8;
    let stored_bits = chunks * 35 + first_pad + (chunks - 1) * 5 + raw.len() * 8;

    if stored_bits < static_bits.min(dynamic_bits) {
        write_stored(w, raw, last);
        return;
    }
    w.put(u32::from(last), 1);
    let (lit_sizes, dist_sizes) = if dynamic_bits < static_bits {
        w.put(2, 2);
        header.write(w);
        (dyn_lit, dyn_dist)
    } else {
        w.put(1, 2);
        (static_lit, static_dist)
    };
    let lit_codes = canonical_codes(&lit_sizes);
    let dist_codes = canonical_codes(&dist_sizes);
    for s in syms {
        if s.dist == 0 {
            let c = usize::from(s.value);
            w.put(u32::from(lit_codes[c]), u32::from(lit_sizes[c]));
        } else {
            let lc = usize::from(LEN_CODE[usize::from(s.value)]);
            let sym = 257 + lc;
            w.put(u32::from(lit_codes[sym]), u32::from(lit_sizes[sym]));
            let extra = LEN_EXTRA[lc];
            if extra > 0 {
                w.put(u32::from(s.value - LEN_BASE[lc]), u32::from(extra));
            }
            let (dc, db, dv) = dist_code(usize::from(s.dist));
            w.put(u32::from(dist_codes[dc]), u32::from(dist_sizes[dc]));
            if db > 0 {
                w.put(dv, db);
            }
        }
    }
    w.put(u32::from(lit_codes[256]), u32::from(lit_sizes[256]));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inflate::{gzip_decompress, inflate, zlib_decompress};

    const LIMIT: usize = 64 << 20;

    fn lcg_bytes(len: usize, seed: u32) -> Vec<u8> {
        let mut s = seed;
        (0..len)
            .map(|_| {
                s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (s >> 24) as u8
            })
            .collect()
    }

    fn text(len: usize) -> Vec<u8> {
        let words = [
            "mesh", "vertex", "triangle", "normal", "texture", "the", "quick", "brown", "fox",
            "material", "node", "scene", "index", "buffer", "accessor", "of", "and",
        ];
        let mut s = 12345u32;
        let mut out = Vec::with_capacity(len + 16);
        while out.len() < len {
            s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            out.extend_from_slice(words[(s >> 24) as usize % words.len()].as_bytes());
            out.push(if (s >> 16) & 7 == 0 { b'\n' } else { b' ' });
        }
        out.truncate(len);
        out
    }

    fn mixed(len: usize) -> Vec<u8> {
        let mut out = Vec::with_capacity(len);
        let mut part = 0;
        while out.len() < len {
            let chunk = 40_000.min(len - out.len());
            match part % 4 {
                0 => out.extend(text(chunk)),
                1 => out.extend(lcg_bytes(chunk, part as u32 + 7)),
                2 => out.extend(std::iter::repeat_n((part % 251) as u8, chunk)),
                _ => out.extend((0..chunk).map(|i| (i % 97) as u8)),
            }
            part += 1;
        }
        out
    }

    fn inputs() -> Vec<(&'static str, Vec<u8>)> {
        vec![
            ("empty", Vec::new()),
            ("one byte", vec![0x42]),
            ("two bytes", vec![1, 1]),
            ("text", text(50_000)),
            ("random", lcg_bytes(20_000, 99)),
            ("runs", vec![7u8; 100_000]),
            ("mixed 1 MiB", mixed(1 << 20)),
        ]
    }

    fn check_all(label: &str, level: Level, data: &[u8]) {
        let raw = deflate(data, level);
        assert_eq!(inflate(&raw, LIMIT).unwrap(), data, "{label} L{}", level.0);
        let z = zlib_compress(data, level);
        assert_eq!(zlib_decompress(&z, LIMIT).unwrap(), data, "{label} zlib");
        let g = gzip_compress(data, level);
        assert_eq!(gzip_decompress(&g, LIMIT).unwrap(), data, "{label} gzip");
    }

    #[test]
    fn round_trips_at_every_level() {
        for (label, data) in inputs() {
            // The slow levels on the large input are covered at fewer points to
            // keep unoptimised runs short.
            for n in 0..=10u8 {
                check_all(label, Level::new(n), &data);
            }
        }
    }

    #[test]
    fn stored_blocks_span_the_65535_limit() {
        let data = lcg_bytes(70_000, 5);
        for n in [0u8, 1, 6] {
            let out = deflate(&data, Level::new(n));
            assert_eq!(inflate(&out, LIMIT).unwrap(), data);
            // Incompressible data comes out as stored blocks: two of them.
            assert!(out.len() > data.len() && out.len() <= data.len() + 16);
        }
        // Exactly 65,535 and 65,536 bytes.
        for len in [65_534, 65_535, 65_536, 131_070, 131_071] {
            let data = lcg_bytes(len, len as u32);
            assert_eq!(inflate(&deflate(&data, Level::NONE), LIMIT).unwrap(), data);
            assert_eq!(
                inflate(&deflate(&data, Level::DEFAULT), LIMIT).unwrap(),
                data
            );
        }
    }

    #[test]
    fn repetitive_text_compresses_well() {
        let data = b"the quick brown fox jumps over the lazy dog. ".repeat(2000);
        let out = deflate(&data, Level::DEFAULT);
        assert!(
            out.len() * 10 < data.len(),
            "{} of {}",
            out.len(),
            data.len()
        );
        assert_eq!(inflate(&out, LIMIT).unwrap(), data);
        // More effort never loses to less on text.
        let t = text(200_000);
        let fast = deflate(&t, Level::FAST).len();
        let best = deflate(&t, Level::BEST).len();
        assert!(best <= fast, "{best} > {fast}");
        assert!(best * 2 < t.len());
    }

    #[test]
    fn levels_and_wrappers() {
        assert_eq!(Level::new(200).get(), 10);
        assert_eq!(Level::default(), Level::DEFAULT);
        let z = zlib_compress(b"hello", Level::DEFAULT);
        assert_eq!(&z[..2], &[0x78, 0x9c]);
        let z = zlib_compress(b"hello", Level::FAST);
        assert_eq!(&z[..2], &[0x78, 0x01]);
        let z = zlib_compress(b"hello", Level::BEST);
        assert_eq!(&z[..2], &[0x78, 0xda]);
        let g = gzip_compress(b"hello", Level::DEFAULT);
        assert_eq!(&g[..4], &[0x1f, 0x8b, 8, 0]);
        // Empty input is a single tiny block.
        assert_eq!(deflate(b"", Level::DEFAULT), [0x03, 0x00]);
        assert_eq!(inflate(&deflate(b"", Level::NONE), LIMIT).unwrap(), b"");
    }

    #[test]
    fn far_matches_and_window_edges() {
        // A repeat exactly one window apart, and one just beyond it.
        for gap in [WINDOW - 1, WINDOW, WINDOW + 1] {
            let mut data = lcg_bytes(gap, 3);
            data.extend_from_slice(&data.clone()[..1000]);
            check_all("gap", Level::BEST, &data);
        }
    }

    #[test]
    fn skewed_alphabets_hit_the_length_limit() {
        // Fibonacci-like frequencies force deep Huffman trees.
        let mut data = Vec::new();
        let (mut a, mut b) = (1usize, 1usize);
        for sym in 0..22u8 {
            data.extend(std::iter::repeat_n(sym, a));
            (a, b) = (b, a + b);
            if data.len() > 40_000 {
                break;
            }
        }
        check_all("fib", Level::DEFAULT, &data);
    }
}
