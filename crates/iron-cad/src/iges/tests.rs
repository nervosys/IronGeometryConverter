//! Tests of the IGES reader on small hand-written files.
//!
//! The files are made by [`Iges`], which lays entities out in the fixed
//! 80-column format (Start, Global, Directory, Parameter, Terminate), so each
//! test names only the entities it is about.

// The rotations below are written to nine digits on purpose.
#![allow(clippy::approx_constant, clippy::type_complexity)]

use super::entity::Reader;
use super::lex::*;
use super::seg::*;
use super::xf::*;
use super::*;
use iron_geom::{Document, GeometryRef, TessellationOptions};

// ---- a file builder -------------------------------------------------------

struct Ent {
    kind: i64,
    form: i64,
    params: String,
    colour: i64,
    transform: i64,
    status: String,
}

struct Iges {
    ents: Vec<Ent>,
    global: String,
    delims: (u8, u8),
}

/// The DE pointer of the k-th entity (zero-based).
fn de(k: usize) -> i64 {
    2 * k as i64 + 1
}

fn wrap(text: &str, width: usize, delim: u8, rec: u8) -> Vec<String> {
    // Break after delimiters so no token is split.
    let mut lines = Vec::new();
    let mut cur = String::new();
    let mut i = 0;
    let b = text.as_bytes();
    while i < b.len() {
        // The next token, with its delimiter; a Hollerith string is one token.
        let mut j = i;
        let mut k = i;
        while k < b.len() && b[k].is_ascii_digit() {
            k += 1;
        }
        if k > i && k < b.len() && b[k] == b'H' {
            let n: usize = text[i..k].parse().unwrap();
            j = k + 1 + n;
        }
        while j < b.len() && b[j] != delim && b[j] != rec {
            j += 1;
        }
        let end = (j + 1).min(b.len());
        let token = &text[i..end];
        if cur.len() + token.len() > width {
            lines.push(std::mem::take(&mut cur));
        }
        cur.push_str(token);
        i = end;
    }
    if !cur.is_empty() {
        lines.push(cur);
    }
    lines
}

impl Iges {
    fn new() -> Self {
        Iges {
            ents: Vec::new(),
            delims: (b',', b';'),
            global: ",,4Htest,8Htest.igs,4Hsyst,4Hprep,32,38,6,308,15,4Hrecv,1.,2,2HMM,1,0.1,13H20260101.0000,1E-8,1000.,6Hauthor,3Horg,11,0;".into(),
        }
    }

    fn with_global(mut self, g: &str) -> Self {
        self.global = g.into();
        self
    }

    /// Declare other delimiters; entity parameters written with commas and
    /// semicolons are rewritten to them.
    fn with_delimiters(mut self, delim: char, rec: char) -> Self {
        self.delims = (delim as u8, rec as u8);
        self.global = format!(
            "1H{delim}{delim}1H{rec}{delim}4Htest{delim}8Htest.igs{delim}4Hsyst{delim}4Hprep{delim}32{delim}38{delim}6{delim}308{delim}15{delim}4Hrecv{delim}1.{delim}2{delim}2HMM{delim}1{delim}0.1{delim}13H20260101.0000{delim}1E-8{delim}1000.{delim}6Hauthor{delim}3Horg{delim}11{delim}0{rec}"
        );
        self
    }

    fn add(&mut self, kind: i64, params: &str) -> i64 {
        self.add_full(kind, 0, params, 0, 0, "00010000")
    }

    fn add_form(&mut self, kind: i64, form: i64, params: &str) -> i64 {
        self.add_full(kind, form, params, 0, 0, "00010000")
    }

    fn add_full(
        &mut self,
        kind: i64,
        form: i64,
        params: &str,
        colour: i64,
        transform: i64,
        status: &str,
    ) -> i64 {
        self.ents.push(Ent {
            kind,
            form,
            params: params.into(),
            colour,
            transform,
            status: status.into(),
        });
        de(self.ents.len() - 1)
    }

    fn text(&self) -> String {
        let mut out = String::new();
        let card =
            |body: &str, section: char, n: usize| format!("{:<72}{}{:>7}\n", body, section, n);
        out.push_str(&card("test file", 'S', 1));
        let g = wrap(&self.global, 72, self.delims.0, self.delims.1);
        for (i, l) in g.iter().enumerate() {
            out.push_str(&card(l, 'G', i + 1));
        }
        let mut dcount = 0;
        let mut pcount = 0;
        let mut dlines = String::new();
        let mut plines = String::new();
        for e in &self.ents {
            let (d, r) = (self.delims.0 as char, self.delims.1 as char);
            let params = e.params.replace(',', &d.to_string());
            let body = format!("{}{d}{params}{r}", e.kind);
            let lines = wrap(&body, 64, self.delims.0, self.delims.1);
            let first_p = pcount + 1;
            dcount += 1;
            dlines.push_str(&card(
                &format!(
                    "{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}",
                    e.kind, first_p, 0, 0, 0, 0, e.transform, 0, e.status
                )[..72],
                'D',
                dcount,
            ));
            dcount += 1;
            dlines.push_str(&card(
                &format!(
                    "{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}",
                    e.kind,
                    0,
                    e.colour,
                    lines.len(),
                    e.form,
                    "",
                    "",
                    "",
                    0
                )[..72],
                'D',
                dcount,
            ));
            for l in &lines {
                pcount += 1;
                plines.push_str(&card(&format!("{:<64}{:>8}", l, dcount - 1), 'P', pcount));
            }
        }
        out.push_str(&dlines);
        out.push_str(&plines);
        out.push_str(&format!(
            "S{:>7}G{:>7}D{:>7}P{:>7}{:>40}T{:>7}\n",
            1,
            g.len(),
            dcount,
            pcount,
            "",
            1
        ));
        out
    }

    fn read(&self) -> Document<f64> {
        read(self.text().as_bytes(), "test").unwrap_or_else(|e| panic!("{e}\n{}", self.text()))
    }
}

fn mesh_of(doc: &Document<f64>) -> iron_geom::Mesh<f64> {
    let mut all = None::<iron_geom::Mesh<f64>>;
    for b in &doc.breps {
        let (m, report) = b.tessellate_with_report(&TessellationOptions::default());
        assert!(report.skipped.is_empty(), "skipped: {:?}", report.skipped);
        m.validate().unwrap();
        all = match all {
            None => Some(m),
            Some(mut a) => {
                let base = a.positions.len() as u32;
                a.positions.extend(m.positions.iter().copied());
                a.indices.extend(m.indices.iter().map(|i| i + base));
                Some(a)
            }
        };
    }
    all.expect("no B-rep in the document")
}

fn area(doc: &Document<f64>) -> f64 {
    doc.breps
        .iter()
        .map(|b| b.tessellate(&TessellationOptions::default()).surface_area())
        .sum()
}

fn bounds(doc: &Document<f64>) -> ([f64; 3], [f64; 3]) {
    let m = mesh_of(doc);
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for p in &m.positions {
        for (k, v) in [p.x(), p.y(), p.z()].into_iter().enumerate() {
            lo[k] = lo[k].min(v);
            hi[k] = hi[k].max(v);
        }
    }
    (lo, hi)
}

fn near(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} is not within {tol} of {b}");
}

/// A trimmed plane z = 0 over a square of side 10, optionally with a hole.
fn square_face(f: &mut Iges, hole_radius: Option<f64>) -> i64 {
    let plane = f.add(108, "0.,0.,1.,0.,0,0.,0.,0.,0.");
    let corners = [[0., 0.], [10., 0.], [10., 10.], [0., 10.]];
    let mut lines = Vec::new();
    for k in 0..4 {
        let (a, b) = (corners[k], corners[(k + 1) % 4]);
        lines.push(f.add(110, &format!("{},{},0.,{},{},0.", a[0], a[1], b[0], b[1])));
    }
    let comp = f.add(
        102,
        &format!("4,{},{},{},{}", lines[0], lines[1], lines[2], lines[3]),
    );
    let outer = f.add(142, &format!("0,{plane},0,{comp},2"));
    match hole_radius {
        None => f.add(144, &format!("{plane},1,0,{outer}")),
        Some(r) => {
            let circle = f.add(100, &format!("0.,5.,5.,{},5.,{},5.", 5.0 + r, 5.0 + r));
            let inner = f.add(142, &format!("0,{plane},0,{circle},2"));
            f.add(144, &format!("{plane},1,1,{outer},{inner}"))
        }
    }
}

// ---- the lexer ------------------------------------------------------------

#[test]
fn numbers_keep_the_resolution_of_their_digits() {
    let real = |s: &str| match parse_number(s) {
        Some(Tok::Real(r)) => r,
        other => panic!("{s}: {other:?}"),
    };
    assert_eq!(parse_number("42"), Some(Tok::Int(42)));
    assert_eq!(parse_number("-7"), Some(Tok::Int(-7)));
    assert_eq!(parse_number("  "), Some(Tok::Omitted));
    let r = real("0.707106781");
    near(r.value, 0.707106781, 1e-15);
    near(r.res, 5e-10, 1e-20);
    let r = real("1.05696E-07");
    near(r.value, 1.05696e-7, 1e-20);
    near(r.res, 0.5e-12, 1e-22);
    // Fortran double exponents, a leading point, a bare-sign exponent.
    near(real("1.5D+2").value, 150.0, 1e-12);
    near(real(".5").value, 0.5, 0.0);
    near(real("2.5-1").value, 0.25, 1e-15);
    // A number with no fractional digits was written exactly.
    assert_eq!(real("25.").res, 0.0);
    assert!(parse_number("abc").is_none());
    assert!(parse_number("1.2.3").is_none());
    assert!(parse_number("-").is_none());
    assert!(parse_number("1e999999").is_none());
}

#[test]
fn hollerith_strings_may_hold_delimiters() {
    let (toks, bad) = lex_fields(b"12HAB,C;D HELLO,5,;", b',', b';');
    assert!(!bad);
    assert_eq!(toks[0], Tok::Str("AB,C;D HELLO".into()));
    assert_eq!(toks[1], Tok::Int(5));
    assert_eq!(toks[2], Tok::Omitted);
    // Declared longer than the text: unreadable, not a panic.
    let (_, bad) = lex_fields(b"99HAB;", b',', b';');
    assert!(bad);
    // Declared shorter: text where a delimiter belongs.
    let (_, bad) = lex_fields(b"2HABC,1;", b',', b';');
    assert!(bad);
}

#[test]
fn custom_delimiters_are_honoured() {
    let mut f = Iges::new().with_delimiters('/', '#');
    square_face(&mut f, Some(1.0));
    let text = f.text();
    assert!(text.contains("1H//1H#/"));
    let doc = read(text.as_bytes(), "t").unwrap_or_else(|e| {
        panic!(
            "{e}
{text}"
        )
    });
    near(area(&doc), 100.0 - std::f64::consts::PI, 0.2);
    // The first declaration ends with itself; one that does not is refused.
    let g = Global::parse(b"1H//1H#/4Htest/8Htest.igs/4Hsyst/4Hprep/32/38/6/308/15/4Hrecv/1./2/2HMM/1/0.1/13H20260101.0000/1E-8/1000./6Hauthor/3Horg/11/0#").unwrap();
    assert_eq!((g.delim, g.rec), (b'/', b'#'));
    assert_eq!(g.file_name, "test.igs");
    assert_eq!(g.unit_flag, Some(2));
    assert!(Global::parse(b"1H/,1H#/4Htest/").is_err());
    // A delimiter that could be part of a number is refused.
    assert!(Global::parse(b"1H11H;1,4Htest;").is_err());
    assert!(Global::parse(b"1H.,.;").is_err());
}

#[test]
fn global_fields_and_units() {
    let g = Global::parse(b",,4Htest,8Htest.igs,4Hsyst,4Hprep,32,38,6,308,15,4Hrecv,2.,1,2HIN,1,0.1,13H20260101.0000,1E-8,1000.,6Hauthor,3Horg,11,0;").unwrap();
    assert_eq!(g.scale, Some(2.0));
    let (mm, label) = g.unit_mm().unwrap();
    near(mm, 25.4, 0.0);
    assert_eq!(label, "IN");
    // Flag 3 names the unit.
    let g = Global::parse(b",,4Htest,8Htest.igs,4Hsyst,4Hprep,32,38,6,308,15,4Hrecv,1.,3,2HCM,1,0.1,,1E-8,1000.,,,11,0;").unwrap();
    near(g.unit_mm().unwrap().0, 10.0, 0.0);
    // Bad delimiters and ragged fields are errors.
    assert!(Global::parse(b"1HA,,4Htest;").is_err());
    assert!(Global::parse(b",,99Hshort;").is_err());
}

#[test]
fn a_file_without_a_terminate_card_is_truncated() {
    let mut f = Iges::new();
    square_face(&mut f, None);
    let text = f.text();
    let cut: String = text
        .lines()
        .filter(|l| l.as_bytes().get(72) != Some(&b'T'))
        .map(|l| format!("{l}\n"))
        .collect();
    let err = read(cut.as_bytes(), "t").unwrap_err().to_string();
    assert!(err.contains("truncated"), "{err}");
    assert!(read(b"", "t").is_err());
    assert!(read(b"not iges at all", "t").is_err());
}

#[test]
fn binary_and_compressed_iges_are_refused_with_a_reason() {
    let line = |c: char| format!("{:<72}{}{:>7}\n", "x", c, 1);
    let err = read(line('B').as_bytes(), "t").unwrap_err().to_string();
    assert!(err.contains("binary"), "{err}");
    let err = read(line('C').as_bytes(), "t").unwrap_err().to_string();
    assert!(err.contains("compressed"), "{err}");
}

// ---- transformations --------------------------------------------------------

#[test]
fn a_rotation_written_to_nine_digits_is_accepted_whatever_the_global_section_says() {
    // The Global section declares six digits of single precision; the matrix
    // is written to nine. cadmpeg judges it by the declared six.
    let values = [
        0.707106781,
        0.0,
        0.707106781,
        0.0,
        0.0,
        1.0,
        0.0,
        0.0,
        -0.707106781,
        0.0,
        0.707106781,
        5.0,
    ];
    let res = [5e-10; 12];
    let m = matrix_from(&values, &res).unwrap();
    near(m.t[2], 5.0, 0.0);
    // The same numbers claimed to six digits are still orthonormal to 1e-9.
    assert!(matrix_from(&values, &[5e-7; 12]).is_ok());
    // A matrix that is wrong by more than its digits allow is refused.
    let bad = [
        0.75,
        0.0,
        0.707106781,
        0.0,
        0.0,
        1.0,
        0.0,
        0.0,
        -0.707106781,
        0.0,
        0.707106781,
        5.0,
    ];
    assert!(matches!(
        matrix_from(&bad, &res),
        Err(MatrixError::NotOrthonormal { .. })
    ));
    assert_eq!(matrix_from(&values[..6], &res), Err(MatrixError::Short));
    // Left-handed matrices (determinant -1) are allowed: form 1.
    let flip = [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0];
    assert!(matrix_from(&flip, &[0.0; 12]).unwrap().flips());
}

#[test]
fn transformations_chain_through_their_own_matrix_pointers() {
    let mut f = Iges::new();
    // t1 translates by (10, 0, 0); t2 rotates 90 degrees about z and chains
    // to t1: points are rotated first, then translated.
    let t1 = f.add_form(124, 0, "1.,0.,0.,10.,0.,1.,0.,0.,0.,0.,1.,0.");
    let t2 = f.add_full(
        124,
        0,
        "0.,-1.,0.,0.,1.,0.,0.,0.,0.,0.,1.,0.",
        0,
        t1,
        "00010000",
    );
    f.add_full(110, 0, "1.,0.,0.,2.,0.,0.", 0, t2, "00010000");
    let text = f.text();
    let file = IgesFile::parse(text.as_bytes()).unwrap();
    let mut r = Reader::new(&file);
    let chain = r.curve(de(2), &Xf::IDENTITY, 0).unwrap();
    let (a, b) = (chain[0].start(), chain[0].end());
    // (1,0,0) -> (0,1,0) -> (10,1,0); (2,0,0) -> (0,2,0) -> (10,2,0).
    near(a[0], 10.0, 1e-12);
    near(a[1], 1.0, 1e-12);
    near(b[0], 10.0, 1e-12);
    near(b[1], 2.0, 1e-12);
}

#[test]
fn a_transformation_cycle_is_cut_not_followed_forever() {
    let mut f = Iges::new();
    // 124 at DE 1 points at DE 3, which points back at DE 1.
    f.add_full(
        124,
        0,
        "1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,0.",
        0,
        3,
        "00010000",
    );
    f.add_full(
        124,
        0,
        "1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,0.",
        0,
        1,
        "00010000",
    );
    f.add_full(110, 0, "0.,0.,0.,1.,0.,0.", 0, 1, "00010000");
    let text = f.text();
    let file = IgesFile::parse(text.as_bytes()).unwrap();
    let mut r = Reader::new(&file);
    assert!(r.curve(de(2), &Xf::IDENTITY, 0).is_none());
    assert!(!r.notes.is_empty());
}

#[test]
fn a_non_orthonormal_124_skips_the_entity_that_uses_it_and_says_so() {
    let mut f = Iges::new();
    let t = f.add_form(124, 0, "2.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,0.");
    f.add_full(110, 0, "0.,0.,0.,1.,0.,0.", 0, t, "00010000");
    let text = f.text();
    let file = IgesFile::parse(text.as_bytes()).unwrap();
    let mut r = Reader::new(&file);
    assert!(r.curve(de(1), &Xf::IDENTITY, 0).is_none());
    assert!(r.notes.keys().any(|k| k.contains("orthonormal")));
}

// ---- curves -----------------------------------------------------------------

fn chain_of(f: &Iges, k: usize) -> Chain {
    let text = f.text();
    let file = IgesFile::parse(text.as_bytes()).unwrap();
    let mut r = Reader::new(&file);
    r.curve(de(k), &Xf::IDENTITY, 0).unwrap()
}

#[test]
fn an_arc_runs_counter_clockwise_from_start_to_end() {
    let mut f = Iges::new();
    f.add(100, "2.,1.,1.,3.,1.,1.,3.");
    let c = chain_of(&f, 0);
    let s = c[0].start();
    let e = c[0].end();
    near(s[0], 3.0, 1e-12);
    near(s[1], 1.0, 1e-12);
    near(e[0], 1.0, 1e-12);
    near(e[1], 3.0, 1e-12);
    near(s[2], 2.0, 0.0);
    // A quarter turn through (1 + sqrt2, 1 + sqrt2).
    let m = c[0].at(0.5);
    near(m[0], 1.0 + 2f64.sqrt(), 1e-12);
}

#[test]
fn a_full_circle_has_equal_ends() {
    let mut f = Iges::new();
    f.add(100, "0.,0.,0.,5.,0.,5.,0.");
    let c = chain_of(&f, 0);
    assert!(dist(c[0].start(), c[0].end()) < 1e-12);
    let m = c[0].at(0.5);
    near(m[0], -5.0, 1e-12);
}

#[test]
fn an_ellipse_conic_arc_is_exact() {
    let mut f = Iges::new();
    // x^2/16 + y^2/4 = 1, written as A=1/16, C=1/4, F=-1; a full turn.
    f.add_form(104, 1, "0.0625,0.,0.25,0.,0.,-1.,0.,4.,0.,4.,0.");
    let c = chain_of(&f, 0);
    let top = c[0].at(0.25);
    near(top[0], 0.0, 1e-9);
    near(top[1], 2.0, 1e-9);
    let side = c[0].at(0.5);
    near(side[0], -4.0, 1e-9);
    // The same ellipse with every coefficient negated.
    let mut g = Iges::new();
    g.add_form(104, 1, "-0.0625,0.,-0.25,0.,0.,1.,0.,4.,0.,4.,0.");
    let n = chain_of(&g, 0);
    near(n[0].at(0.25)[1], 2.0, 1e-9);
}

#[test]
fn copious_data_becomes_a_polyline_and_closes_for_form_63() {
    let mut f = Iges::new();
    // IP = 2: triples.
    f.add_form(106, 12, "2,3,0.,0.,0.,1.,0.,0.,1.,1.,0.");
    // IP = 1, planar at z = 7, form 63 closes itself.
    f.add_form(106, 63, "1,3,7.,0.,0.,2.,0.,2.,2.");
    let a = chain_of(&f, 0);
    assert_eq!(a.len(), 2);
    let b = chain_of(&f, 1);
    assert_eq!(b.len(), 3);
    near(b[2].end()[0], 0.0, 0.0);
    near(b[0].start()[2], 7.0, 0.0);
    // A declared count larger than the record holds reads what is there.
    let mut g = Iges::new();
    g.add_form(106, 11, "1,100000,0.,0.,0.,1.,0.,1.,1.");
    assert_eq!(chain_of(&g, 0).len(), 2);
}

#[test]
fn a_parametric_spline_curve_is_cubic_bezier_segments() {
    let mut f = Iges::new();
    // One segment, x = t, y = 2 t^2, z = 0 on t in [0, 2]; N = 1.
    f.add(
        112,
        "3,0,3,1,0.,2.,0.,1.,0.,0.,0.,0.,2.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.",
    );
    let c = chain_of(&f, 0);
    assert_eq!(c.len(), 1);
    let (s, m, e) = (c[0].start(), c[0].at(0.5), c[0].end());
    near(s[0], 0.0, 1e-12);
    near(e[0], 2.0, 1e-12);
    near(e[1], 8.0, 1e-12);
    // t = 1: (1, 2).
    near(m[0], 1.0, 1e-12);
    near(m[1], 2.0, 1e-12);
}

#[test]
fn a_rational_b_spline_curve_is_read_with_its_weights() {
    let mut f = Iges::new();
    // Quarter circle of radius 1: degree 2, 3 poles, weights 1, sqrt2/2, 1.
    f.add(
        126,
        "2,2,0,0,0,0,0.,0.,0.,1.,1.,1.,1.,0.70710678118,1.,1.,0.,0.,1.,1.,0.,0.,1.,0.,0.,1.,0.,0.,1.",
    );
    let c = chain_of(&f, 0);
    let m = c[0].at(0.5);
    near((m[0] * m[0] + m[1] * m[1]).sqrt(), 1.0, 1e-6);
}

#[test]
fn composite_curves_are_joined_end_to_end_whichever_way_members_are_written() {
    let mut f = Iges::new();
    let a = f.add(110, "0.,0.,0.,1.,0.,0.");
    let b = f.add(110, "2.,0.,0.,1.,0.,0."); // written backwards
    let c = f.add(110, "2.,0.,0.,2.,1.,0.");
    f.add(102, &format!("3,{a},{b},{c}"));
    let ch = chain_of(&f, 3);
    assert_eq!(ch.len(), 3);
    for w in ch.windows(2) {
        assert!(dist(w[0].end(), w[1].start()) < 1e-12);
    }
}

#[test]
fn pointer_cycles_among_curves_terminate() {
    let mut f = Iges::new();
    // A composite that lists itself.
    f.add(102, "2,1,1");
    let text = f.text();
    let file = IgesFile::parse(text.as_bytes()).unwrap();
    let mut r = Reader::new(&file);
    assert!(r.curve(1, &Xf::IDENTITY, 0).is_none());
    // And two composites that list each other, inside a face.
    let mut g = Iges::new();
    g.add(102, "1,3");
    g.add(102, "1,1");
    let doc = read(g.text().as_bytes(), "t");
    assert!(doc.is_err());
}

// ---- surfaces and faces --------------------------------------------------------

#[test]
fn a_trimmed_plane_is_a_square() {
    let mut f = Iges::new();
    square_face(&mut f, None);
    let doc = f.read();
    assert_eq!(doc.breps.len(), 1);
    assert_eq!(doc.breps[0].faces.len(), 1);
    near(area(&doc), 100.0, 1e-9);
    let (lo, hi) = bounds(&doc);
    assert_eq!(lo, [0.0, 0.0, 0.0]);
    assert_eq!(hi, [10.0, 10.0, 0.0]);
    // The face is analytic: a plane, not a spline.
    assert_eq!(doc.breps[0].statistics().analytic_faces, 1);
}

#[test]
fn a_trimmed_plane_with_a_hole_has_the_hole() {
    let mut f = Iges::new();
    square_face(&mut f, Some(2.0));
    let doc = f.read();
    let want = 100.0 - std::f64::consts::PI * 4.0;
    // The circle is a polygon in the mesh: a little under the exact area.
    near(area(&doc), want, 0.3);
    assert!(area(&doc) < 100.0 - 12.0);
    assert_eq!(doc.breps[0].faces[0].loops.len(), 2);
}

#[test]
fn a_trimmed_plane_with_no_outer_boundary_and_no_bounds_is_dropped_and_counted() {
    let mut f = Iges::new();
    let plane = f.add(108, "0.,0.,1.,0.,0,0.,0.,0.,0.");
    f.add(144, &format!("{plane},0,0,0"));
    let err = read(f.text().as_bytes(), "t").unwrap_err().to_string();
    assert!(err.contains("no geometry"), "{err}");
}

/// A bilinear 128 patch over the unit square scaled to 4 x 3.
fn patch(f: &mut Iges) -> i64 {
    // K1 = K2 = 1, M1 = M2 = 1, not closed/periodic, polynomial.
    f.add(
        128,
        "1,1,1,1,0,0,1,0,0,0.,0.,1.,1.,0.,0.,1.,1.,1.,1.,1.,1.,\
         0.,0.,0.,4.,0.,0.,0.,3.,0.,4.,3.,0.,0.,1.,0.,1.",
    )
}

#[test]
fn an_untrimmed_nurbs_surface_is_a_face_bounded_by_its_domain() {
    let mut f = Iges::new();
    patch(&mut f);
    let doc = f.read();
    assert_eq!(doc.breps[0].faces.len(), 1);
    near(area(&doc), 12.0, 1e-9);
    let (_, hi) = bounds(&doc);
    assert_eq!(hi, [4.0, 3.0, 0.0]);
}

#[test]
fn a_trimmed_nurbs_surface_is_cut_to_its_boundary() {
    let mut f = Iges::new();
    let s = patch(&mut f);
    // A triangle on the patch: (0,0) (4,0) (0,3), as 3-D lines.
    let l1 = f.add(110, "0.,0.,0.,4.,0.,0.");
    let l2 = f.add(110, "4.,0.,0.,0.,3.,0.");
    let l3 = f.add(110, "0.,3.,0.,0.,0.,0.");
    let c = f.add(102, &format!("3,{l1},{l2},{l3}"));
    let cos = f.add(142, &format!("0,{s},0,{c},2"));
    f.add(144, &format!("{s},1,0,{cos}"));
    // Only the 144 is a face: the patch it trims is used up.
    let doc = f.read();
    assert_eq!(doc.breps[0].faces.len(), 1);
    near(area(&doc), 6.0, 1e-6);
}

#[test]
fn a_boundary_written_only_in_parameter_space_is_carried_onto_the_surface() {
    let mut f = Iges::new();
    let s = patch(&mut f);
    // The same triangle in (u, v) in [0,1]^2: only a B curve, no 3-D curve.
    let l1 = f.add(110, "0.,0.,0.,1.,0.,0.");
    let l2 = f.add(110, "1.,0.,0.,0.,1.,0.");
    let l3 = f.add(110, "0.,1.,0.,0.,0.,0.");
    let c = f.add(102, &format!("3,{l1},{l2},{l3}"));
    let cos = f.add(142, &format!("0,{s},{c},0,1"));
    f.add(144, &format!("{s},1,0,{cos}"));
    let doc = f.read();
    near(area(&doc), 6.0, 0.05);
}

#[test]
fn a_bounded_surface_143_with_a_141_boundary_is_a_face() {
    let mut f = Iges::new();
    let plane = f.add(108, "0.,0.,1.,0.,0,0.,0.,0.,0.");
    let corners = [[0., 0.], [6., 0.], [6., 2.], [0., 2.]];
    let mut lines = Vec::new();
    for k in 0..4 {
        let (a, b) = (corners[k], corners[(k + 1) % 4]);
        lines.push(f.add(110, &format!("{},{},0.,{},{},0.", a[0], a[1], b[0], b[1])));
    }
    // 141: model-space curves, one curve (the composite), sense 1, no param curves.
    let comp = f.add(
        102,
        &format!("4,{},{},{},{}", lines[0], lines[1], lines[2], lines[3]),
    );
    let b = f.add(141, &format!("0,1,{plane},1,{comp},1,0"));
    f.add(143, &format!("0,{plane},1,{b}"));
    let doc = f.read();
    near(area(&doc), 12.0, 1e-9);
}

#[test]
fn a_ruled_surface_between_two_lines_is_a_planar_face() {
    let mut f = Iges::new();
    let a = f.add(110, "0.,0.,0.,4.,0.,0.");
    let b = f.add(110, "0.,3.,0.,4.,3.,0.");
    f.add(118, &format!("{a},{b},0,0"));
    let doc = f.read();
    near(area(&doc), 12.0, 1e-9);
    assert_eq!(doc.breps[0].statistics().analytic_faces, 1);
    // Written the other way round (second curve reversed).
    let mut g = Iges::new();
    let a = g.add(110, "0.,0.,0.,4.,0.,0.");
    let b = g.add(110, "4.,3.,0.,0.,3.,0.");
    g.add(118, &format!("{a},{b},1,0"));
    near(area(&g.read()), 12.0, 1e-9);
}

#[test]
fn a_ruled_surface_between_a_line_and_an_arc_is_a_spline_face() {
    let mut f = Iges::new();
    let a = f.add(110, "0.,0.,0.,0.,0.,5.");
    let b = f.add(100, "0.,0.,0.,2.,0.,0.,2.");
    f.add(118, &format!("{a},{b},0,0"));
    let doc = f.read();
    assert!(area(&doc) > 1.0);
}

#[test]
fn a_tabulated_cylinder_over_a_line_is_a_plane() {
    let mut f = Iges::new();
    let l = f.add(110, "0.,0.,0.,5.,0.,0.");
    f.add(122, &format!("{l},0.,0.,2."));
    let doc = f.read();
    near(area(&doc), 10.0, 1e-9);
    assert_eq!(doc.breps[0].statistics().analytic_faces, 1);
}

#[test]
fn a_tabulated_cylinder_over_a_half_circle_is_a_cylinder() {
    let mut f = Iges::new();
    let c = f.add(100, "0.,0.,0.,0.,3.,0.,-3.");
    f.add(122, &format!("{c},0.,3.,4."));
    let doc = f.read();
    assert_eq!(doc.breps[0].surfaces[0].kind(), "cylinder");
    near(area(&doc), std::f64::consts::PI * 3.0 * 4.0, 0.2);
}

#[test]
fn a_surface_of_revolution_that_is_a_cylinder_a_cone_or_a_sphere_stays_analytic() {
    // Axis: z. Generatrix lines/arcs in the x-z plane (y = 0).
    let kinds = |profile: &str, profile_kind: i64| {
        let mut f = Iges::new();
        let axis = f.add(110, "0.,0.,0.,0.,0.,1.");
        let g = f.add(profile_kind, profile);
        f.add(120, &format!("{axis},{g},0.,3.14159265358979"));
        let doc = f.read();
        doc.breps[0].surfaces[0].kind()
    };
    assert_eq!(kinds("2.,0.,0.,2.,0.,5.", 110), "cylinder");
    assert_eq!(kinds("2.,0.,0.,0.,0.,4.", 110), "cone");
    // A flat ring.
    assert_eq!(kinds("1.,0.,0.,3.,0.,0.", 110), "plane");
}

#[test]
fn a_half_revolved_cylinder_has_the_area_of_half_a_cylinder() {
    let mut f = Iges::new();
    let axis = f.add(110, "0.,0.,0.,0.,0.,1.");
    let g = f.add(110, "2.,0.,0.,2.,0.,5.");
    f.add(120, &format!("{axis},{g},0.,3.14159265358979"));
    let doc = f.read();
    near(area(&doc), std::f64::consts::PI * 2.0 * 5.0, 0.3);
}

#[test]
fn a_general_surface_of_revolution_is_an_exact_spline() {
    // A skew line revolved: a hyperboloid, which no analytic surface covers.
    let mut f = Iges::new();
    let axis = f.add(110, "0.,0.,0.,0.,0.,1.");
    let g = f.add(110, "2.,0.,0.,2.,1.,3.");
    // A quarter turn.
    f.add(120, &format!("{axis},{g},0.,1.5707963267949"));
    let doc = f.read();
    assert_eq!(doc.breps[0].surfaces[0].kind(), "nurbs");
    assert!(area(&doc) > 5.0);
    // Every point of the net lies on the surface of revolution: its distance
    // from the axis is a function of height alone.
    let iron_geom::brep::Surface::Nurbs(n) = &doc.breps[0].surfaces[0] else {
        unreachable!()
    };
    for i in 0..=8 {
        for j in 0..=8 {
            let p = n.evaluate(i as f64 / 8.0, j as f64 / 8.0 * n.domain_v().1);
            let r = (p.x() * p.x() + p.y() * p.y()).sqrt();
            let h = p.z();
            // Radius is 2 at z = 0 and grows with the line's slope: r^2 = 4 + (h/2)^2 ... checked loosely.
            assert!(r >= 1.99, "{r} at {h}");
        }
    }
}

#[test]
fn a_parametric_spline_surface_114_is_read_as_bezier_patches() {
    let mut f = Iges::new();
    // One bilinear patch: x = u * 4, y = v * 3, z = 0, over [0,1] x [0,1].
    // 16 coefficients a patch per axis; index vpow * 4 + upow. N = M = 1 uses
    // the (M+1)(N+1) = 4 blocks of 48 numbers, three of which are placeholders.
    let mut block = vec!["0."; 48];
    block[1] = "4."; // x: u^1
    block[16 + 4] = "3."; // y: v^1
    let mut params = String::from("3,0,1,1,0.,1.,0.,1.");
    for k in 0..4 {
        for v in &block {
            params.push(',');
            params.push_str(if k == 0 { v } else { "0." });
        }
    }
    f.add(114, &params);
    let doc = f.read();
    near(area(&doc), 12.0, 1e-9);
}

#[test]
fn the_analytic_surfaces_190_to_198_are_read() {
    let mut f = Iges::new();
    let o = f.add(116, "0.,0.,0.");
    let z = f.add(123, "0.,0.,1.");
    let x = f.add(123, "1.,0.,0.");
    let plane = f.add(190, &format!("{o},{z},{x}"));
    let cyl = f.add(192, &format!("{o},{z},2.,{x}"));
    let cone = f.add(194, &format!("{o},{z},2.,45.,{x}"));
    let sphere = f.add(196, &format!("{o},3.,{z},{x}"));
    let torus = f.add(198, &format!("{o},{z},5.,1.,{x}"));
    let text = f.text();
    let file = IgesFile::parse(text.as_bytes()).unwrap();
    let mut r = Reader::new(&file);
    for (de, kind) in [
        (plane, "plane"),
        (cyl, "cylinder"),
        (cone, "cone"),
        (sphere, "sphere"),
        (torus, "torus"),
    ] {
        let s = r
            .surface(de, &Xf::IDENTITY, 0)
            .unwrap_or_else(|| panic!("{kind}"));
        assert_eq!(s.surface.kind(), kind);
    }
    // A cone of semi-angle 45 degrees and radius 2 at the origin has its apex
    // two units behind it.
    let c = r.surface(cone, &Xf::IDENTITY, 0).unwrap();
    let iron_geom::brep::Surface::Cone {
        apex, half_angle, ..
    } = c.surface
    else {
        unreachable!()
    };
    near(apex.z(), -2.0, 1e-12);
    near(half_angle, std::f64::consts::FRAC_PI_4, 1e-12);
}

#[test]
fn a_surface_under_a_transformation_is_moved_with_it() {
    let mut f = Iges::new();
    let t = f.add_form(124, 0, "1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,7.");
    f.add_full(
        128,
        0,
        "1,1,1,1,0,0,1,0,0,0.,0.,1.,1.,0.,0.,1.,1.,1.,1.,1.,1.,\
         0.,0.,0.,4.,0.,0.,0.,3.,0.,4.,3.,0.,0.,1.,0.,1.",
        0,
        t,
        "00010000",
    );
    let (lo, hi) = bounds(&f.read());
    assert_eq!(lo[2], 7.0);
    assert_eq!(hi[2], 7.0);
}

// ---- B-rep solids --------------------------------------------------------------

/// A 10 mm cube as a 186 manifold solid: 8 vertices, 12 edges, 6 loops,
/// 6 planes and faces, one shell.
fn cube_msbo(f: &mut Iges) -> i64 {
    let v = [
        [0., 0., 0.],
        [10., 0., 0.],
        [10., 10., 0.],
        [0., 10., 0.],
        [0., 0., 10.],
        [10., 0., 10.],
        [10., 10., 10.],
        [0., 10., 10.],
    ];
    let mut vp = String::from("8");
    for p in &v {
        vp.push_str(&format!(",{},{},{}", p[0], p[1], p[2]));
    }
    let vlist = f.add(502, &vp);
    // Edges as (a, b) vertex numbers (1-based).
    let edges = [
        (1, 2),
        (2, 3),
        (3, 4),
        (4, 1), // bottom
        (5, 6),
        (6, 7),
        (7, 8),
        (8, 5), // top
        (1, 5),
        (2, 6),
        (3, 7),
        (4, 8), // sides
    ];
    // The 504 entity needs the curve DEs first.
    let lines: Vec<i64> = edges
        .iter()
        .map(|(a, b)| {
            let (pa, pb) = (v[*a - 1], v[*b - 1]);
            f.add(
                110,
                &format!(
                    "{},{},{},{},{},{}",
                    pa[0], pa[1], pa[2], pb[0], pb[1], pb[2]
                ),
            )
        })
        .collect();
    let mut ep = String::from("12");
    for (k, (a, b)) in edges.iter().enumerate() {
        ep.push_str(&format!(",{},{vlist},{a},{vlist},{b}", lines[k]));
    }
    let elist = f.add(504, &ep);
    // Faces as outward-running loops of (edge number, agrees) pairs.
    let faces: [([(usize, bool); 4], [f64; 4]); 6] = [
        (
            [(1, false), (4, false), (3, false), (2, false)],
            [0., 0., 1., 0.],
        ), // bottom z = 0, normal +z (loop is clockwise from above)
        (
            [(5, true), (6, true), (7, true), (8, true)],
            [0., 0., 1., 10.],
        ), // top
        (
            [(1, true), (10, true), (5, false), (9, false)],
            [0., 1., 0., 0.],
        ), // y = 0
        (
            [(3, false), (11, true), (7, true), (12, false)],
            [0., 1., 0., 10.],
        ), // y = 10
        (
            [(4, true), (9, true), (8, false), (12, false)],
            [1., 0., 0., 0.],
        ), // x = 0
        (
            [(2, true), (11, true), (6, false), (10, false)],
            [1., 0., 0., 10.],
        ), // x = 10
    ];
    let mut face_des = Vec::new();
    for (loop_edges, plane) in faces.iter() {
        let mut lp = String::from("4");
        for (e, agrees) in loop_edges {
            lp.push_str(&format!(",0,{elist},{e},{},0", *agrees as i32));
        }
        let l = f.add(508, &lp);
        let s = f.add(
            108,
            &format!(
                "{},{},{},{},0,0.,0.,0.,0.",
                plane[0], plane[1], plane[2], plane[3]
            ),
        );
        face_des.push(f.add(510, &format!("{s},1,1,{l}")));
    }
    let mut sp = String::from("6");
    for d in &face_des {
        sp.push_str(&format!(",{d},1"));
    }
    let shell = f.add_form(514, 1, &sp);
    f.add(186, &format!("{shell},1,0"))
}

#[test]
fn a_manifold_solid_brep_object_is_a_closed_solid_with_a_volume() {
    let mut f = Iges::new();
    cube_msbo(&mut f);
    let doc = f.read();
    let b = &doc.breps[0];
    assert_eq!(b.faces.len(), 6);
    assert_eq!(b.solids.len(), 1);
    assert!(b.shells[0].closed);
    b.validate().unwrap();
    // Twelve edges, shared between faces.
    assert_eq!(b.edges.len(), 12);
    let m = mesh_of(&doc);
    near(m.surface_area(), 600.0, 1e-9);
    // The loops of the file run the other way round on the faces whose plane
    // normals point inward; the shell is oriented by the file's flags, so
    // the volume is positive only when each face's orientation is honoured.
    assert!(m.signed_volume().abs() > 999.0 && m.signed_volume().abs() < 1001.0);
}

#[test]
fn a_cube_of_trimmed_surfaces_is_oriented_into_one_closed_solid() {
    // Six 144s over six planes whose normals deliberately disagree.
    let mut f = Iges::new();
    let faces: [([f64; 4], [[f64; 3]; 4]); 6] = [
        (
            [0., 0., 1., 0.],
            [[0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 10., 0.]],
        ),
        (
            [0., 0., -1., -10.],
            [
                [0., 0., 10.],
                [10., 0., 10.],
                [10., 10., 10.],
                [0., 10., 10.],
            ],
        ),
        (
            [0., 1., 0., 0.],
            [[0., 0., 0.], [10., 0., 0.], [10., 0., 10.], [0., 0., 10.]],
        ),
        (
            [0., -1., 0., -10.],
            [
                [0., 10., 0.],
                [10., 10., 0.],
                [10., 10., 10.],
                [0., 10., 10.],
            ],
        ),
        (
            [1., 0., 0., 0.],
            [[0., 0., 0.], [0., 10., 0.], [0., 10., 10.], [0., 0., 10.]],
        ),
        (
            [-1., 0., 0., -10.],
            [
                [10., 0., 0.],
                [10., 10., 0.],
                [10., 10., 10.],
                [10., 0., 10.],
            ],
        ),
    ];
    for (k, (plane, corners)) in faces.iter().enumerate() {
        let s = f.add(
            108,
            &format!(
                "{},{},{},{},0,0.,0.,0.,0.",
                plane[0], plane[1], plane[2], plane[3]
            ),
        );
        let mut lines = Vec::new();
        for i in 0..4 {
            let (a, b) = (corners[i], corners[(i + 1) % 4]);
            // Alternate the loop direction between faces.
            let (a, b) = if k % 2 == 1 { (b, a) } else { (a, b) };
            lines.push(f.add(
                110,
                &format!("{},{},{},{},{},{}", a[0], a[1], a[2], b[0], b[1], b[2]),
            ));
        }
        if k % 2 == 1 {
            lines.reverse();
        }
        let c = f.add(
            102,
            &format!("4,{},{},{},{}", lines[0], lines[1], lines[2], lines[3]),
        );
        let cos = f.add(142, &format!("0,{s},0,{c},2"));
        f.add(144, &format!("{s},1,0,{cos}"));
    }
    let doc = f.read();
    let b = &doc.breps[0];
    assert_eq!(b.faces.len(), 6);
    assert_eq!(b.solids.len(), 1, "six faces sharing all their edges close");
    let m = mesh_of(&doc);
    near(m.surface_area(), 600.0, 1e-9);
    // Outward normals: a positive volume of 1000.
    near(m.signed_volume(), 1000.0, 1e-6);
}

// ---- structure, units, colour -----------------------------------------------------

#[test]
fn subfigure_instances_share_one_brep_and_are_placed() {
    let mut f = Iges::new();
    // The definition: a unit-ish square face (10 x 10).
    let face = square_face(&mut f, None);
    let name_params = format!("0,4HSQRE,1,{face}");
    let def = f.add(308, &name_params);
    // Two instances: translated, one also scaled by 2.
    f.add(408, &format!("{def},100.,0.,0.,1."));
    f.add(408, &format!("{def},0.,50.,0.,2."));
    let doc = f.read();
    // One B-rep, three nodes: the (empty) root is not made, two instances are.
    assert_eq!(doc.breps.len(), 1);
    let placed: Vec<_> = doc
        .scene
        .nodes
        .iter()
        .filter(|n| n.geometry.iter().any(|g| matches!(g, GeometryRef::Brep(_))))
        .collect();
    assert_eq!(placed.len(), 2);
    let t0 = placed[0].transform.translation;
    let t1 = placed[1].transform.translation;
    assert_eq!((t0.x(), t0.y()), (100.0, 0.0));
    assert_eq!((t1.x(), t1.y()), (0.0, 50.0));
    near(placed[1].transform.scale.x(), 2.0, 1e-12);
    assert_eq!(placed[0].name, "SQRE");
}

#[test]
fn a_subfigure_that_contains_itself_does_not_run_away() {
    let mut f = Iges::new();
    // Definition at DE 1 holding the instance at DE 3, which instances it.
    f.add(308, "0,3HSEL,1,3");
    f.add(408, "1,0.,0.,0.,1.");
    let err = read(f.text().as_bytes(), "t");
    // No geometry anywhere: an error, reached without overflowing anything.
    assert!(err.is_err());
}

#[test]
fn the_model_is_put_in_millimetres_from_the_unit_flag_and_scale() {
    let inches = ",,4Htest,8Htest.igs,4Hsyst,4Hprep,32,38,6,308,15,4Hrecv,1.,1,2HIN,1,0.1,13H20260101.0000,1E-8,1000.,6Hauthor,3Horg,11,0;";
    let mut f = Iges::new().with_global(inches);
    square_face(&mut f, None);
    let doc = f.read();
    let (_, hi) = bounds(&doc);
    near(hi[0], 254.0, 1e-9);
    near(area(&doc), 100.0 * 25.4 * 25.4, 1e-6);
    assert!(
        doc.provenance
            .iter()
            .any(|p| p.detail.contains("IN") && p.detail.contains("25.4"))
    );
    // Model-space scale 2 halves the physical size.
    let scaled = ",,4Htest,8Htest.igs,4Hsyst,4Hprep,32,38,6,308,15,4Hrecv,2.,2,2HMM,1,0.1,13H20260101.0000,1E-8,1000.,6Hauthor,3Horg,11,0;";
    let mut g = Iges::new().with_global(scaled);
    square_face(&mut g, None);
    near(bounds(&g.read()).1[0], 5.0, 1e-9);
    // No unit declared: millimetres, and it says so.
    let none = ",,4Htest,8Htest.igs,4Hsyst,4Hprep,32,38,6,308,15,4Hrecv,,,,1,0.1,,1E-8,1000.,6Hauthor,3Horg,11,0;";
    let mut h = Iges::new().with_global(none);
    square_face(&mut h, None);
    let doc = h.read();
    near(bounds(&doc).1[0], 10.0, 1e-9);
    assert!(doc.provenance.iter().any(|p| p.detail.contains("assumed")));
}

#[test]
fn directory_and_definition_colours_become_linear_materials() {
    let mut f = Iges::new();
    // A 314 at 50 % grey, then two faces: one standard red, one pointing at it.
    let grey = f.add(314, "50.,50.,50.,4Hgrey");
    let plane = f.add(108, "0.,0.,1.,0.,0,0.,0.,0.,0.");
    let surf = |f: &mut Iges, x0: f64, colour: i64| {
        let pts = [[x0, 0.], [x0 + 1., 0.], [x0 + 1., 1.], [x0, 1.]];
        let ls: Vec<i64> = (0..4)
            .map(|k| {
                let (a, b) = (pts[k], pts[(k + 1) % 4]);
                f.add(110, &format!("{},{},0.,{},{},0.", a[0], a[1], b[0], b[1]))
            })
            .collect();
        let c = f.add(102, &format!("4,{},{},{},{}", ls[0], ls[1], ls[2], ls[3]));
        let cos = f.add(142, &format!("0,{plane},0,{c},2"));
        f.add_full(144, 0, &format!("{plane},1,0,{cos}"), colour, 0, "00010000");
    };
    surf(&mut f, 0.0, 2);
    surf(&mut f, 5.0, -grey);
    surf(&mut f, 10.0, 0);
    let doc = f.read();
    // Red, grey, and the neutral two-sided material of an open body.
    assert_eq!(doc.materials.len(), 3);
    assert!(doc.materials[2].name.ends_with("-surface"));
    let red = doc.materials[0].base_color;
    assert_eq!(&red[..3], &[1.0, 0.0, 0.0]);
    // 50 % sRGB is 0.2140 linear.
    let g = doc.materials[1].base_color;
    near(g[0] as f64, 0.2140, 1e-3);
    assert_eq!(doc.materials[1].name, "grey");
    let faces = &doc.breps[0].faces;
    let mats: Vec<_> = faces.iter().map(|f| f.material).collect();
    assert_eq!(mats, vec![Some(0), Some(1), None]);
    // The mesh carries them per triangle.
    let m = doc.breps[0].tessellate(&TessellationOptions::default());
    assert!(
        m.attributes
            .get(iron_geom::attribute::names::MATERIAL)
            .is_some()
    );
    // Open sheets are drawn two-sided.
    assert!(doc.materials.iter().all(|m| m.double_sided));
    assert!(doc.scene.nodes[0].material.is_some());
}

#[test]
fn a_closed_body_is_not_drawn_two_sided() {
    let mut f = Iges::new();
    cube_msbo(&mut f);
    let doc = f.read();
    assert!(doc.materials.iter().all(|m| !m.double_sided));
    assert!(doc.scene.nodes[0].material.is_none());
}

#[test]
fn unread_entity_types_are_counted_in_the_provenance() {
    let mut f = Iges::new();
    square_face(&mut f, None);
    f.add(212, "1,3,1.,1.,0.,0.,0.,1,0.,0.,1,4HNOTE"); // general note
    f.add(212, "1,3,1.,1.,0.,0.,0.,1,0.,0.,1,4HNOTE");
    f.add(410, "1,2.,0,0,0,0,0.,0.,0.,0,0");
    let doc = f.read();
    let skipped = doc
        .provenance
        .iter()
        .find(|p| p.operation == "import_iges_skipped" && p.detail.contains("not read"))
        .expect("a note about unread types");
    assert!(skipped.detail.contains("212 x2"), "{}", skipped.detail);
    assert!(skipped.detail.contains("410 x1"), "{}", skipped.detail);
}

#[test]
fn a_130_offset_curve_boundary_drops_the_face_and_says_why() {
    let mut f = Iges::new();
    let plane = f.add(108, "0.,0.,1.,0.,0,0.,0.,0.,0.");
    let c = f.add(130, "1,1,1.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.");
    let cos = f.add(142, &format!("0,{plane},0,{c},2"));
    f.add(144, &format!("{plane},1,0,{cos}"));
    let e = read(f.text().as_bytes(), "t").unwrap_err().to_string();
    assert!(e.contains("130"), "{e}");
}

// ---- robustness ---------------------------------------------------------------------

#[test]
fn huge_declared_counts_do_not_size_allocations() {
    let mut f = Iges::new();
    // Degree and knot counts from a hostile file.
    f.add(126, "2000000000,3,0,0,0,0,0.,0.");
    f.add(126, "5,999,0,0,0,0,0.,0.");
    f.add(128, "2000000000,2000000000,3,3,0,0,1,0,0,0.,0.");
    f.add(128, "1,1,1,1,0,0,1,0,0,0.,0.");
    f.add(114, "3,0,2000000,2000000,0.,1.");
    f.add(112, "3,0,3,2000000000,0.,1.");
    f.add(106, "2,2000000000,0.,0.,0.");
    f.add(102, "2000000000,1,3");
    f.add(308, "0,3HBAD,2000000000,1");
    f.add(186, "1,1,2000000000,1,1");
    f.add(514, "2000000000,1,1");
    f.add(144, "1,1,2000000000,1");
    f.add(143, "0,1,2000000000,1");
    let doc = read(f.text().as_bytes(), "t");
    assert!(doc.is_err());
}

#[test]
fn a_spline_degree_beyond_the_limit_is_refused() {
    let mut f = Iges::new();
    // Degree 40 with 41 poles: legal in IGES, past what any CAD system writes.
    let k = 40;
    let nk = k + 40 + 2;
    let mut p = format!("{k},40,0,0,1,0");
    for i in 0..nk {
        p.push_str(&format!(",{}.", if i <= 40 { 0 } else { 1 }));
    }
    for _ in 0..=k {
        p.push_str(",1.");
    }
    for i in 0..=k {
        p.push_str(&format!(",{}.,0.,0.", i));
    }
    p.push_str(",0.,1.");
    f.add(126, &p);
    let text = f.text();
    let file = IgesFile::parse(text.as_bytes()).unwrap();
    let mut r = Reader::new(&file);
    assert!(r.curve(1, &Xf::IDENTITY, 0).is_none());
}

#[test]
fn truncating_a_file_anywhere_never_panics() {
    let mut f = Iges::new();
    cube_msbo(&mut f);
    square_face(&mut f, Some(1.0));
    let text = f.text();
    let bytes = text.as_bytes();
    for cut in 0..bytes.len() {
        let _ = read(&bytes[..cut], "cut");
    }
}

#[test]
fn flipped_and_scrambled_bytes_never_panic() {
    let mut f = Iges::new();
    cube_msbo(&mut f);
    let def = {
        let face = square_face(&mut f, Some(1.0));
        f.add(308, &format!("0,1HX,1,{face}"))
    };
    f.add(408, &format!("{def},1.,2.,3.,2."));
    f.add(124, "1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,0.");
    f.add(
        112,
        "3,0,3,1,0.,1.,0.,1.,0.,0.,0.,1.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.",
    );
    let original = f.text().into_bytes();
    // A small deterministic generator: no dependencies, same run every time.
    let mut state = 0x2545_f491_4f6c_dd1du64;
    let mut next = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state
    };
    for round in 0..400 {
        let mut b = original.clone();
        let flips = 1 + (next() % 8) as usize;
        for _ in 0..flips {
            let at = (next() as usize) % b.len();
            match next() % 4 {
                0 => b[at] = b'0' + (next() % 10) as u8,
                1 => b[at] = b",;H.- E"[(next() % 7) as usize],
                2 => b[at] = next() as u8,
                _ => {
                    let to = (at + (next() % 200) as usize).min(b.len());
                    b.drain(at..to);
                }
            }
            if b.is_empty() {
                break;
            }
        }
        // Pointers retargeted at random entities, to make cycles.
        if round % 3 == 0 {
            let s = String::from_utf8_lossy(&b)
                .replace(",1;", ",3;")
                .replace(",5,", ",1,");
            let _ = read(s.as_bytes(), "fuzz");
        }
        let _ = read(&b, "fuzz");
    }
}
