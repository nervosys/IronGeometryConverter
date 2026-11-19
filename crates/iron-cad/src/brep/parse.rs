//! Reading the tables of a shape file: locations, 2-D curves (skipped), 3-D
//! curves, polygons and triangulations (skipped), surfaces and the TShapes.
//!
//! Follows cadmpeg-codec-freecad 0.6.12 `brep.rs`: `parse_text`,
//! `parse_binary_prefix`, `parse_locations`, `parse_curve`, `parse_surface`,
//! `parse_analytic_surface`, `parse_nurbs_curve`, `parse_nurbs_surface`,
//! `parse_bezier_*`, `parse_knots`, `normalize_periodic_knots`,
//! `normalize_periodic_surface`, `parse_tshapes`, `parse_tshape_geometry`,
//! `parse_edge_representation`, `parse_binary_tshape`,
//! `parse_binary_edge_representation`, `parse_polygons3d`,
//! `parse_polygons_on_triangulations` and `parse_triangulations`.
//!
//! Changes from cadmpeg: see [`super::shape`] and [`super::lex`]. In
//! addition:
//!
//! - A table that holds more than the bytes left can hold is refused before
//!   anything is allocated for it; geometry nests to [`MAX_DEPTH`] and no
//!   deeper.
//! - A B-spline is built as `iron_geom`'s NURBS, with the checks it makes;
//!   cadmpeg builds its own NURBS type. A periodic B-spline is unrolled the
//!   way cadmpeg does it (the first poles and the periodic knots repeated)
//!   and kept marked periodic so an edge on it can wrap its seam.
//! - A location must be a similarity (a rotation or reflection, a uniform
//!   scale and a translation), which is all OpenCASCADE's `gp_Trsf` can be;
//!   cadmpeg checks that it can be inverted.
//! - An edge's parameter curves, polygons and triangulations are counted but
//!   not kept.

use super::lex::{Cur, MAX_TABLE};
use super::shape::*;
use crate::common::xf::*;
use iron_geom::nurbs::{KnotVector, NurbsCurve, NurbsSurface};

type R<T> = Result<T, String>;

/// How deeply trimmed and offset geometry may nest.
pub const MAX_DEPTH: usize = 64;
/// The most knots one spline may expand to.
const MAX_KNOTS: usize = 2_000_000;
/// The most poles one spline surface may have.
const MAX_SURFACE_POLES: usize = 2_000_000;

/// Read a whole shape file.
pub fn read(bytes: &[u8]) -> R<Tables> {
    let mut c = Cur::open(bytes)?;
    let n = c.section("Locations")?;
    let locations = read_locations(&mut c, n)?;
    let n = c.section("Curve2ds")?;
    for _ in 0..n {
        skip_curve2d(&mut c, 0)?;
    }
    let curve2ds = n;
    let n = c.section("Curves")?;
    let mut curves = Vec::new();
    for _ in 0..n {
        if c.remaining() == 0 {
            return Err("truncated Curves table".into());
        }
        curves.push(read_curve(&mut c, 0)?);
    }
    let n = c.section("Polygon3D")?;
    for _ in 0..n {
        let nodes = c.count("polygon node count", MAX_TABLE)?;
        let params = c.flag("polygon parameter flag")?;
        c.real("polygon deflection")?;
        if !c.fits(nodes, 3, 24) {
            return Err("a polygon holds more nodes than the file has bytes".into());
        }
        c.skip_reals(nodes * 3, "polygon node")?;
        if params {
            c.skip_reals(nodes, "polygon parameter")?;
        }
    }
    let polygons3d = n;
    let n = c.section("PolygonOnTriangulations")?;
    for _ in 0..n {
        let nodes = c.count("polygon node count", MAX_TABLE)?;
        if !c.fits(nodes, 1, 4) {
            return Err("a polygon holds more nodes than the file has bytes".into());
        }
        if c.binary {
            c.skip_ints(nodes, "polygon node index")?;
            c.real("polygon deflection")?;
            if c.flag("polygon parameter flag")? {
                c.skip_reals(nodes, "polygon parameter")?;
            }
        } else {
            c.skip_ints(nodes, "polygon node index")?;
            if c.word("polygon parameter marker")? != b"p" {
                return Err("a polygon on a triangulation has no parameter marker".into());
            }
            c.real("polygon deflection")?;
            if c.flag("polygon parameter flag")? {
                c.skip_reals(nodes, "polygon parameter")?;
            }
        }
    }
    let polygons_on_triangulations = n;
    let n = c.section("Surfaces")?;
    let mut surfaces = Vec::new();
    for _ in 0..n {
        if c.remaining() == 0 {
            return Err("truncated Surfaces table".into());
        }
        surfaces.push(read_surface(&mut c, 0)?);
    }
    let n = c.section("Triangulations")?;
    for _ in 0..n {
        let nodes = c.count("triangulation node count", MAX_TABLE)?;
        let tris = c.count("triangulation triangle count", MAX_TABLE)?;
        let uv = c.flag("triangulation UV flag")?;
        let normals = if (c.binary && c.version >= 4) || (!c.binary && c.version >= 3) {
            c.flag("triangulation normal flag")?
        } else {
            false
        };
        c.real("triangulation deflection")?;
        if !c.fits(nodes, 3, 24) || !c.fits(tris, 3, 12) {
            return Err("a triangulation holds more than the file has bytes".into());
        }
        c.skip_reals(nodes * 3, "triangulation node")?;
        if uv {
            c.skip_reals(nodes * 2, "triangulation UV node")?;
        }
        c.skip_ints(tris * 3, "triangulation triangle")?;
        if normals {
            c.skip_normals(nodes)?;
        }
    }
    let triangulations = n;
    let counts = Counts {
        curves: curves.len(),
        curve2ds,
        surfaces: surfaces.len(),
        locations: locations.len(),
        polygons3d,
        polygons_on_triangulations,
        triangulations,
    };
    let n = c.section("TShapes")?;
    let (tshapes, roots) = read_tshapes(&mut c, n, &counts)?;
    Ok(Tables {
        binary: c.binary,
        version: c.version,
        locations,
        curves,
        surfaces,
        tshapes,
        roots,
        skipped: Skipped {
            curve2ds,
            polygons3d,
            polygons_on_triangulations,
            triangulations,
        },
    })
}

struct Counts {
    curves: usize,
    curve2ds: usize,
    surfaces: usize,
    locations: usize,
    polygons3d: usize,
    polygons_on_triangulations: usize,
    triangulations: usize,
}

// ---- locations --------------------------------------------------------------

fn finite_xf(x: &Xf) -> bool {
    x.r.iter().all(|r| finite(*r)) && finite(x.t)
}

/// A similarity: the columns of the linear part are orthogonal and of one
/// length, which is not zero.
fn is_similarity(x: &Xf) -> bool {
    let col = |j: usize| [x.r[0][j], x.r[1][j], x.r[2][j]];
    let (a, b, c) = (col(0), col(1), col(2));
    let l = len(a);
    l > 1e-12
        && l.is_finite()
        && (len(b) - l).abs() <= 1e-6 * l
        && (len(c) - l).abs() <= 1e-6 * l
        && dot(a, b).abs() <= 1e-6 * l * l
        && dot(a, c).abs() <= 1e-6 * l * l
        && dot(b, c).abs() <= 1e-6 * l * l
}

/// The inverse of a similarity.
pub fn inverse(x: &Xf) -> Option<Xf> {
    let s2 = x.determinant().abs().cbrt().powi(2);
    if !(s2 > 0.0 && s2.is_finite()) {
        return None;
    }
    // The inverse of s*Q is Q^T / s = (s*Q)^T / s^2.
    let mut r = [[0.0; 3]; 3];
    for (i, row) in r.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = x.r[j][i] / s2;
        }
    }
    let inv = Xf { r, t: [0.0; 3] };
    let t = scl(inv.vector(x.t), -1.0);
    let out = Xf { r, t };
    finite_xf(&out).then_some(out)
}

/// `x` composed with itself `power` times; a negative power is the inverse's.
fn power(x: &Xf, power: i64) -> Option<Xf> {
    let mut base = if power < 0 { inverse(x)? } else { *x };
    let mut e = power.unsigned_abs();
    let mut out = Xf::IDENTITY;
    while e > 0 {
        if e & 1 == 1 {
            out = out.after(&base);
            if !finite_xf(&out) {
                return None;
            }
        }
        e >>= 1;
        if e > 0 {
            base = base.after(&base);
            if !finite_xf(&base) {
                return None;
            }
        }
    }
    Some(out)
}

fn read_locations(c: &mut Cur, n: usize) -> R<Vec<Xf>> {
    if !c.fits(n, 1, 1) {
        return Err("the Locations table is longer than the file".into());
    }
    let mut out: Vec<Xf> = Vec::new();
    for i in 0..n {
        let kind = c.kind("location type")?;
        let xf = match kind {
            1 => {
                let mut rows = [[0.0; 4]; 3];
                for row in &mut rows {
                    for v in row.iter_mut() {
                        *v = c.real("location value")?;
                    }
                }
                let xf = Xf {
                    r: [
                        [rows[0][0], rows[0][1], rows[0][2]],
                        [rows[1][0], rows[1][1], rows[1][2]],
                        [rows[2][0], rows[2][1], rows[2][2]],
                    ],
                    t: [rows[0][3], rows[1][3], rows[2][3]],
                };
                if !is_similarity(&xf) {
                    return Err(format!(
                        "location {} is not a rotation, scale and translation",
                        i + 1
                    ));
                }
                xf
            }
            2 => {
                let mut total = Xf::IDENTITY;
                let mut factors = 0usize;
                loop {
                    let idx = c.count("location factor", out.len())?;
                    if idx == 0 {
                        break;
                    }
                    factors += 1;
                    if factors > MAX_TABLE {
                        return Err("a location has too many factors".into());
                    }
                    let p = c.signed("location power")?;
                    let base = out
                        .get(idx - 1)
                        .ok_or("a location names a location not yet read")?;
                    let powered = power(base, p).ok_or("a location power is not finite")?;
                    total = powered.after(&total);
                    if !finite_xf(&total) {
                        return Err("a location is not finite".into());
                    }
                }
                total
            }
            other => return Err(format!("invalid location type {other}")),
        };
        out.push(xf);
    }
    Ok(out)
}

// ---- 2-D curves, read to be skipped ------------------------------------------

fn skip_curve2d(c: &mut Cur, depth: usize) -> R<()> {
    if depth > MAX_DEPTH {
        return Err("2-D curves nest too deep".into());
    }
    match c.kind("2-D curve type")? {
        1 => c.skip_reals(4, "2-D line")?,
        2 | 4 => c.skip_reals(7, "2-D conic")?,
        3 | 5 => c.skip_reals(8, "2-D conic")?,
        6 => {
            let rational = c.flag("2-D Bezier rational flag")?;
            let degree = c.degree("2-D Bezier degree")?;
            c.skip_reals(
                (degree + 1) * if rational { 3 } else { 2 },
                "2-D Bezier pole",
            )?;
        }
        7 => {
            let rational = c.flag("2-D B-spline rational flag")?;
            c.flag("2-D B-spline periodic flag")?;
            c.degree("2-D B-spline degree")?;
            let poles = c.count("2-D B-spline pole count", MAX_TABLE)?;
            let knots = c.count("2-D B-spline knot count", MAX_TABLE)?;
            if !c.fits(poles, 2, 16) || !c.fits(knots, 2, 12) {
                return Err("a 2-D curve holds more than the file has bytes".into());
            }
            c.skip_reals(poles * if rational { 3 } else { 2 }, "2-D B-spline pole")?;
            for _ in 0..knots {
                c.real("2-D B-spline knot")?;
                c.count("2-D B-spline multiplicity", MAX_TABLE)?;
            }
        }
        8 => {
            c.skip_reals(2, "2-D trim")?;
            skip_curve2d(c, depth + 1)?;
        }
        9 => {
            c.skip_reals(1, "2-D offset")?;
            skip_curve2d(c, depth + 1)?;
        }
        other => return Err(format!("unknown 2-D curve type {other}")),
    }
    Ok(())
}

// ---- splines -------------------------------------------------------------------

/// Knots with their multiplicities expanded.
fn read_knots(c: &mut Cur, count: usize, degree: usize, what: &str) -> R<Vec<f64>> {
    if !c.fits(count, 2, 12) {
        return Err(format!("{what} knots exceed the file"));
    }
    let mut out = Vec::new();
    for _ in 0..count {
        let k = c.real(what)?;
        let m = c.count(what, degree + 1)?;
        if out.len() + m > MAX_KNOTS {
            return Err(format!("{what} knots expand past {MAX_KNOTS}"));
        }
        out.extend(std::iter::repeat_n(k, m));
    }
    Ok(out)
}

/// Unroll a periodic knot vector: the knots around the seam are repeated at
/// both ends, which the first `padding` poles then follow.
fn unroll_periodic(knots: &[f64], degree: usize) -> R<(Vec<f64>, usize)> {
    let (first, last) = match (knots.first(), knots.last()) {
        (Some(f), Some(l)) => (*f, *l),
        _ => return Err("a periodic B-spline has no knots".into()),
    };
    let m_first = knots.iter().take_while(|k| **k == first).count();
    let m_last = knots.iter().rev().take_while(|k| **k == last).count();
    if m_first == 0 || m_first > degree || m_last != m_first || first >= last {
        return Err("a periodic B-spline has invalid end knots".into());
    }
    let padding = degree + 1 - m_first;
    let before_last = knots.len() - m_first;
    let before = before_last
        .checked_sub(padding)
        .and_then(|s| knots.get(s..before_last))
        .ok_or("a periodic B-spline has too few knots")?;
    let after = knots
        .get(m_first..m_first + padding)
        .ok_or("a periodic B-spline has too few knots")?;
    let mut out = Vec::with_capacity(knots.len() + 2 * padding);
    out.extend(before.iter().map(|k| first - (last - k)));
    out.extend_from_slice(knots);
    out.extend(after.iter().map(|k| last + (k - first)));
    Ok((out, padding))
}

fn clamped_bezier(degree: usize) -> Vec<f64> {
    let mut k = vec![0.0; degree + 1];
    k.extend(vec![1.0; degree + 1]);
    k
}

fn nurbs_curve(
    degree: usize,
    pts: Vec<P3>,
    weights: Option<Vec<f64>>,
    knots: Vec<f64>,
) -> R<NurbsCurve<f64>> {
    let w = weights.unwrap_or_else(|| vec![1.0; pts.len()]);
    NurbsCurve::new(
        degree,
        pts.into_iter().map(vec3).collect(),
        w,
        KnotVector::new(knots).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())
}

fn read_poles3(
    c: &mut Cur,
    count: usize,
    rational: bool,
    what: &str,
) -> R<(Vec<P3>, Option<Vec<f64>>)> {
    if !c.fits(count, 3, 24) {
        return Err(format!("{what} poles exceed the file"));
    }
    let mut pts = Vec::new();
    let mut w = rational.then(Vec::new);
    for _ in 0..count {
        pts.push(c.p3(what)?);
        if let Some(w) = &mut w {
            w.push(c.real(what)?);
        }
    }
    Ok((pts, w))
}

fn read_bezier_curve(c: &mut Cur) -> R<Curve> {
    let rational = c.flag("Bezier rational flag")?;
    let degree = c.degree("Bezier degree")?;
    let (pts, w) = read_poles3(c, degree + 1, rational, "Bezier pole")?;
    Ok(Curve::Nurbs {
        curve: nurbs_curve(degree, pts, w, clamped_bezier(degree))?,
        periodic: false,
    })
}

fn read_bspline_curve(c: &mut Cur) -> R<Curve> {
    let rational = c.flag("B-spline rational flag")?;
    let periodic = c.flag("B-spline periodic flag")?;
    let degree = c.degree("B-spline degree")?;
    let poles = c.count("B-spline pole count", MAX_TABLE)?;
    let knots = c.count("B-spline knot count", MAX_TABLE)?;
    let (mut pts, mut w) = read_poles3(c, poles, rational, "B-spline pole")?;
    let mut k = read_knots(c, knots, degree, "B-spline knot")?;
    if periodic {
        let (unrolled, padding) = unroll_periodic(&k, degree)?;
        k = unrolled;
        let head: Vec<P3> = pts.iter().take(padding).copied().collect();
        if head.len() != padding {
            return Err("a periodic B-spline has too few poles".into());
        }
        pts.extend(head);
        if let Some(w) = &mut w {
            let head: Vec<f64> = w.iter().take(padding).copied().collect();
            w.extend(head);
        }
    }
    Ok(Curve::Nurbs {
        curve: nurbs_curve(degree, pts, w, k)?,
        periodic,
    })
}

fn nurbs_surface(
    degrees: [usize; 2],
    counts: [usize; 2],
    pts: Vec<P3>,
    weights: Option<Vec<f64>>,
    knots: [Vec<f64>; 2],
) -> R<NurbsSurface<f64>> {
    let [ku, kv] = knots;
    let w = weights.unwrap_or_else(|| vec![1.0; pts.len()]);
    let s = NurbsSurface {
        degree_u: degrees[0],
        degree_v: degrees[1],
        control_points: pts.into_iter().map(vec3).collect(),
        weights: w,
        count_u: counts[0],
        count_v: counts[1],
        knots_u: KnotVector::new(ku).map_err(|e| e.to_string())?,
        knots_v: KnotVector::new(kv).map_err(|e| e.to_string())?,
    };
    s.validate().map_err(|e| e.to_string())?;
    if s.weights.iter().any(|w| w.is_nan() || *w <= 0.0) {
        return Err("a spline surface has a weight that is not positive".into());
    }
    Ok(s)
}

fn read_bezier_surface(c: &mut Cur) -> R<Surf> {
    let ur = c.flag("Bezier u rational flag")?;
    let vr = c.flag("Bezier v rational flag")?;
    let du = c.degree("Bezier u degree")?;
    let dv = c.degree("Bezier v degree")?;
    let (nu, nv) = (du + 1, dv + 1);
    let (pts, w) = read_poles3(c, nu * nv, ur || vr, "Bezier surface pole")?;
    Ok(Surf::Nurbs {
        surface: nurbs_surface(
            [du, dv],
            [nu, nv],
            pts,
            w,
            [clamped_bezier(du), clamped_bezier(dv)],
        )?,
    })
}

fn read_bspline_surface(c: &mut Cur) -> R<Surf> {
    let ur = c.flag("B-spline u rational flag")?;
    let vr = c.flag("B-spline v rational flag")?;
    let up = c.flag("B-spline u periodic flag")?;
    let vp = c.flag("B-spline v periodic flag")?;
    let du = c.degree("B-spline u degree")?;
    let dv = c.degree("B-spline v degree")?;
    let nu = c.count("B-spline u pole count", MAX_TABLE)?;
    let nv = c.count("B-spline v pole count", MAX_TABLE)?;
    let nku = c.count("B-spline u knot count", MAX_TABLE)?;
    let nkv = c.count("B-spline v knot count", MAX_TABLE)?;
    let total = nu
        .checked_mul(nv)
        .filter(|n| *n <= MAX_SURFACE_POLES)
        .ok_or("a spline surface has too many poles")?;
    if nu == 0 || nv == 0 {
        return Err("a spline surface has no poles".into());
    }
    let (pts, w) = read_poles3(c, total, ur || vr, "B-spline surface pole")?;
    let mut ku = read_knots(c, nku, du, "B-spline u knot")?;
    let mut kv = read_knots(c, nkv, dv, "B-spline v knot")?;
    let (mut pu, mut pv) = (0, 0);
    if up {
        let (k, p) = unroll_periodic(&ku, du)?;
        ku = k;
        pu = p;
    }
    if vp {
        let (k, p) = unroll_periodic(&kv, dv)?;
        kv = k;
        pv = p;
    }
    let (new_u, new_v) = (nu + pu, nv + pv);
    if new_u
        .checked_mul(new_v)
        .is_none_or(|n| n > MAX_SURFACE_POLES)
    {
        return Err("a periodic spline surface has too many poles".into());
    }
    let (pts, w) = if pu != 0 || pv != 0 {
        let mut np = Vec::with_capacity(new_u * new_v);
        let mut nw = w.as_ref().map(|_| Vec::with_capacity(new_u * new_v));
        for u in 0..new_u {
            for v in 0..new_v {
                let src = (u % nu) * nv + v % nv;
                np.push(*pts.get(src).ok_or("a spline surface pole is missing")?);
                if let (Some(nw), Some(w)) = (&mut nw, &w) {
                    nw.push(*w.get(src).ok_or("a spline surface weight is missing")?);
                }
            }
        }
        (np, nw)
    } else {
        (pts, w)
    };
    Ok(Surf::Nurbs {
        surface: nurbs_surface([du, dv], [new_u, new_v], pts, w, [ku, kv])?,
    })
}

// ---- 3-D curves ---------------------------------------------------------------

fn read_curve(c: &mut Cur, depth: usize) -> R<Curve> {
    if depth > MAX_DEPTH {
        return Err("3-D curves nest too deep".into());
    }
    Ok(match c.kind("3-D curve type")? {
        1 => Curve::Line {
            o: c.p3("line origin")?,
            d: c.p3("line direction")?,
        },
        2 => {
            let (o, z, x) = (c.p3("origin")?, c.p3("axis")?, c.p3("x direction")?);
            c.p3("y direction")?;
            Curve::Circle {
                c: o,
                z,
                x,
                r: c.real("circle radius")?,
            }
        }
        3 => {
            let (o, z, x) = (c.p3("origin")?, c.p3("axis")?, c.p3("x direction")?);
            c.p3("y direction")?;
            Curve::Ellipse {
                c: o,
                z,
                x,
                a: c.real("ellipse major radius")?,
                b: c.real("ellipse minor radius")?,
            }
        }
        4 => {
            let (o, z, x) = (c.p3("origin")?, c.p3("axis")?, c.p3("x direction")?);
            c.p3("y direction")?;
            Curve::Parabola {
                v: o,
                z,
                x,
                f: c.real("parabola focal distance")?,
            }
        }
        5 => {
            let (o, z, x) = (c.p3("origin")?, c.p3("axis")?, c.p3("x direction")?);
            c.p3("y direction")?;
            Curve::Hyperbola {
                c: o,
                z,
                x,
                a: c.real("hyperbola major radius")?,
                b: c.real("hyperbola minor radius")?,
            }
        }
        6 => read_bezier_curve(c)?,
        7 => read_bspline_curve(c)?,
        8 => {
            let (f, l) = (c.real("trim start")?, c.real("trim end")?);
            Curve::Trimmed {
                range: (f, l),
                basis: Box::new(read_curve(c, depth + 1)?),
            }
        }
        9 => {
            let dist = c.real("offset distance")?;
            let dir = c.p3("offset direction")?;
            Curve::Offset {
                dist,
                dir,
                basis: Box::new(read_curve(c, depth + 1)?),
            }
        }
        other => return Err(format!("unknown 3-D curve type {other}")),
    })
}

// ---- surfaces ------------------------------------------------------------------

fn read_surface(c: &mut Cur, depth: usize) -> R<Surf> {
    if depth > MAX_DEPTH {
        return Err("surfaces nest too deep".into());
    }
    let kind = c.kind("surface type")?;
    Ok(match kind {
        1..=5 => {
            let (o, z, x, y) = (
                c.p3("surface origin")?,
                c.p3("surface axis")?,
                c.p3("surface x direction")?,
                c.p3("surface y direction")?,
            );
            // Left-handed: the y direction is against axis x x-direction.
            let left = dot(cross(z, x), y) < 0.0;
            match kind {
                1 => Surf::Plane { o, z, x, left },
                2 => Surf::Cylinder {
                    o,
                    z,
                    x,
                    r: c.real("cylinder radius")?,
                    left,
                },
                3 => Surf::Cone {
                    o,
                    z,
                    x,
                    r: c.real("cone radius")?,
                    angle: c.real("cone half angle")?,
                    left,
                },
                4 => Surf::Sphere {
                    c: o,
                    z,
                    x,
                    r: c.real("sphere radius")?,
                    left,
                },
                _ => Surf::Torus {
                    c: o,
                    z,
                    x,
                    big: c.real("torus major radius")?,
                    small: c.real("torus minor radius")?,
                    left,
                },
            }
        }
        6 => {
            let dir = c.p3("extrusion direction")?;
            if len(dir) == 0.0 {
                return Err("an extrusion has no direction".into());
            }
            Surf::Extrusion {
                dir,
                basis: read_curve(c, depth + 1)?,
            }
        }
        7 => {
            let o = c.p3("revolution axis origin")?;
            let axis = c.p3("revolution axis direction")?;
            if len(axis) == 0.0 {
                return Err("a revolution has no axis".into());
            }
            Surf::Revolution {
                o,
                axis,
                basis: read_curve(c, depth + 1)?,
            }
        }
        8 => read_bezier_surface(c)?,
        9 => read_bspline_surface(c)?,
        10 => {
            c.skip_reals(4, "trimmed surface range")?;
            Surf::Trimmed {
                basis: Box::new(read_surface(c, depth + 1)?),
            }
        }
        11 => {
            let dist = c.real("offset distance")?;
            Surf::Offset {
                dist,
                basis: Box::new(read_surface(c, depth + 1)?),
            }
        }
        other => return Err(format!("unknown surface type {other}")),
    })
}

// ---- the shape graph -----------------------------------------------------------

fn kind_of_text(t: &[u8]) -> R<Kind> {
    Ok(match t {
        b"Ve" => Kind::Vertex,
        b"Ed" => Kind::Edge,
        b"Wi" => Kind::Wire,
        b"Fa" => Kind::Face,
        b"Sh" => Kind::Shell,
        b"So" => Kind::Solid,
        b"CS" => Kind::CompSolid,
        b"Co" => Kind::Compound,
        _ => return Err("an invalid shape kind".into()),
    })
}

fn kind_of_byte(b: u32) -> R<Kind> {
    Ok(match b {
        0 => Kind::Compound,
        1 => Kind::CompSolid,
        2 => Kind::Solid,
        3 => Kind::Shell,
        4 => Kind::Face,
        5 => Kind::Wire,
        6 => Kind::Edge,
        7 => Kind::Vertex,
        _ => return Err("an invalid shape kind".into()),
    })
}

fn orient_of(v: u32) -> R<Orient> {
    Ok(match v {
        0 => Orient::Forward,
        1 => Orient::Reversed,
        2 => Orient::Internal,
        3 => Orient::External,
        _ => return Err("an invalid orientation".into()),
    })
}

/// A table reference in `0..=max` (`1..=max` when `zero` is false).
fn reference(c: &mut Cur, what: &str, max: usize, zero: bool) -> R<usize> {
    let v = c.count(what, max)?;
    if v == 0 && !zero {
        return Err(format!("{what} is zero"));
    }
    Ok(v)
}

fn read_tshapes(c: &mut Cur, n: usize, k: &Counts) -> R<(Vec<TShape>, Vec<Use>)> {
    if !c.fits(n, 1, 1) {
        return Err("the TShapes table is longer than the file".into());
    }
    let mut shapes: Vec<TShape> = Vec::new();
    for index in 0..n {
        let kind = if c.binary {
            let v = c.kind("shape kind")?;
            kind_of_byte(v)?
        } else {
            let t = c.word("shape kind")?;
            kind_of_text(t)?
        };
        let geom = match kind {
            Kind::Vertex => read_vertex(c, k)?,
            Kind::Edge => read_edge(c, k)?,
            Kind::Face => read_face(c, k)?,
            _ => Geom::None,
        };
        // Seven flags: a token of 0 and 1 (text) or seven bytes (binary).
        if c.binary {
            for _ in 0..7 {
                c.flag("shape flag")?;
            }
        } else {
            let t = c.word("shape flags")?;
            if t.len() != 7 || !t.iter().all(|b| matches!(b, b'0' | b'1')) {
                return Err("invalid shape flags".into());
            }
        }
        let mut children = Vec::new();
        loop {
            if c.binary {
                let o = c.u8("child orientation")?;
                if o == b'*' {
                    break;
                }
                let reverse = c.count("child index", n)?;
                if reverse == 0 {
                    return Err("a child index is zero".into());
                }
                let shape = n - reverse;
                if shape >= index {
                    return Err(format!(
                        "shape {} names a child that is not before it",
                        index + 1
                    ));
                }
                let loc = reference(c, "child location", k.locations, true)?;
                children.push(Use {
                    shape,
                    orient: orient_of(u32::from(o))?,
                    loc,
                });
            } else {
                if c.peek_token() == Some(b"*") {
                    c.word("child terminator")?;
                    break;
                }
                children.push(read_text_use(c, n, k, Some(index))?);
            }
            if children.len() > MAX_TABLE {
                return Err("a shape has too many children".into());
            }
        }
        shapes.push(TShape {
            kind,
            geom,
            children,
        });
    }
    let mut roots = Vec::new();
    if c.binary {
        match c.remaining() {
            0 => {}
            9 => {
                // What OpenCASCADE writes: the root as a child use is written,
                // an orientation byte, a reverse index and a location.
                let o = c.u8("root orientation")?;
                let reverse = c.count("root shape", n)?;
                let loc = reference(c, "root location", k.locations, true)?;
                if reverse == 0 {
                    return Err("the root shape is out of range".into());
                }
                roots.push(Use {
                    shape: n - reverse,
                    orient: orient_of(u32::from(o))?,
                    loc,
                });
            }
            12 => {
                let shape = c.signed("root shape")?;
                let loc = c.signed("root location")?;
                let orient = c.signed("root orientation")?;
                if !(shape == -1 && loc == -1 && orient == -1) {
                    let shape = usize::try_from(shape)
                        .ok()
                        .filter(|s| (1..=n).contains(s))
                        .ok_or("the root shape is out of range")?;
                    let loc = usize::try_from(loc)
                        .ok()
                        .filter(|l| *l <= k.locations)
                        .ok_or("the root location is out of range")?;
                    roots.push(Use {
                        shape: shape - 1,
                        orient: orient_of(
                            u32::try_from(orient).map_err(|_| "an invalid orientation")?,
                        )?,
                        loc,
                    });
                }
            }
            _ => return Err("the binary root record has an invalid length".into()),
        }
    } else {
        loop {
            match c.peek_token() {
                None => break,
                Some(b"*") => {
                    c.word("root terminator")?;
                    break;
                }
                Some(_) => {
                    roots.push(read_text_use(c, n, k, None)?);
                    if roots.len() > MAX_TABLE {
                        return Err("too many root shapes".into());
                    }
                }
            }
        }
        if !c.at_end() {
            return Err("there is text after the root shape".into());
        }
    }
    Ok((shapes, roots))
}

/// `+3 0`: an orientation, a reverse shape index and a location.
fn read_text_use(c: &mut Cur, n: usize, k: &Counts, before: Option<usize>) -> R<Use> {
    let t = c.word("shape use")?;
    let (orient, digits) = match t.split_first() {
        Some((b'+', rest)) => (Orient::Forward, rest),
        Some((b'-', rest)) => (Orient::Reversed, rest),
        Some((b'i', rest)) => (Orient::Internal, rest),
        Some((b'e', rest)) => (Orient::External, rest),
        _ => return Err("an invalid shape use".into()),
    };
    let encoded = std::str::from_utf8(digits)
        .ok()
        .and_then(|s| s.parse::<usize>().ok())
        .filter(|e| (1..=n).contains(e))
        .ok_or("a shape use is out of range")?;
    let shape = n - encoded;
    if before.is_some_and(|i| shape >= i) {
        return Err("a shape names a child that is not before it".into());
    }
    let loc = reference(c, "shape use location", k.locations, true)?;
    Ok(Use { shape, orient, loc })
}

fn read_vertex(c: &mut Cur, k: &Counts) -> R<Geom> {
    c.real("vertex tolerance")?;
    let p = c.p3("vertex point")?;
    let mut reps = 0usize;
    loop {
        // Text writes the parameter first and then the kind, binary the other
        // way round.
        let (kind, param) = if c.binary {
            let kind = c.kind("vertex representation kind")?;
            if kind == 0 {
                break;
            }
            (kind, c.real("vertex parameter")?)
        } else {
            let param = c.real("vertex parameter")?;
            (c.kind("vertex representation kind")?, param)
        };
        let _ = param;
        match kind {
            0 => break,
            1 => {
                reference(c, "vertex curve", k.curves, false)?;
                reference(c, "vertex location", k.locations, true)?;
            }
            2 => {
                reference(c, "vertex parameter curve", k.curve2ds, false)?;
                reference(c, "vertex surface", k.surfaces, false)?;
                reference(c, "vertex location", k.locations, true)?;
            }
            3 => {
                c.real("vertex second parameter")?;
                reference(c, "vertex surface", k.surfaces, false)?;
                reference(c, "vertex location", k.locations, true)?;
            }
            other => return Err(format!("invalid vertex representation kind {other}")),
        }
        reps += 1;
        if reps > MAX_TABLE {
            return Err("a vertex has too many representations".into());
        }
    }
    Ok(Geom::Vertex { p })
}

fn read_edge(c: &mut Cur, k: &Counts) -> R<Geom> {
    c.real("edge tolerance")?;
    c.flag("edge same-parameter flag")?;
    c.flag("edge same-range flag")?;
    let degenerated = c.flag("edge degenerated flag")?;
    let mut curves = Vec::new();
    let (mut pcurves, mut polygons, mut reps) = (0usize, 0usize, 0usize);
    loop {
        let kind = c.kind("edge representation kind")?;
        if kind == 0 {
            break;
        }
        reps += 1;
        if reps > MAX_TABLE {
            return Err("an edge has too many representations".into());
        }
        match kind {
            1 => {
                let curve = reference(c, "edge curve", k.curves, false)?;
                let loc = reference(c, "edge curve location", k.locations, true)?;
                let range = [c.real("edge curve start")?, c.real("edge curve end")?];
                curves.push(CurveRep { curve, loc, range });
            }
            2 | 3 => {
                reference(c, "edge parameter curve", k.curve2ds, false)?;
                if kind == 3 {
                    if c.binary {
                        reference(c, "edge second parameter curve", k.curve2ds, false)?;
                        c.u8("edge continuity")?;
                    } else {
                        // The second index may be written with the continuity
                        // glued to it.
                        let t = c.word("edge second parameter curve")?;
                        let split = t
                            .iter()
                            .position(|b| !b.is_ascii_digit())
                            .unwrap_or(t.len());
                        let idx = std::str::from_utf8(&t[..split])
                            .ok()
                            .and_then(|s| s.parse::<usize>().ok())
                            .filter(|i| (1..=k.curve2ds).contains(i))
                            .ok_or("an edge's second parameter curve is out of range")?;
                        let _ = idx;
                        if split == t.len() {
                            c.word("edge continuity")?;
                        }
                    }
                }
                reference(c, "edge surface", k.surfaces, false)?;
                reference(c, "edge surface location", k.locations, true)?;
                c.skip_reals(2, "edge parameter range")?;
                let uv = if c.binary {
                    matches!(c.version, 2 | 3)
                } else {
                    c.version == 2
                };
                if uv {
                    c.skip_reals(4, "edge parameter endpoints")?;
                }
                pcurves += 1;
            }
            4 => {
                if c.binary {
                    c.u8("edge continuity")?;
                } else {
                    c.word("edge continuity")?;
                }
                reference(c, "edge regularity surface", k.surfaces, false)?;
                reference(c, "edge regularity location", k.locations, true)?;
                reference(c, "edge second regularity surface", k.surfaces, false)?;
                reference(c, "edge second regularity location", k.locations, true)?;
            }
            5 => {
                reference(c, "edge polygon", k.polygons3d, false)?;
                reference(c, "edge polygon location", k.locations, true)?;
                polygons += 1;
            }
            6 | 7 => {
                reference(
                    c,
                    "edge polygon on triangulation",
                    k.polygons_on_triangulations,
                    false,
                )?;
                if kind == 7 {
                    reference(
                        c,
                        "edge second polygon on triangulation",
                        k.polygons_on_triangulations,
                        false,
                    )?;
                }
                reference(c, "edge triangulation", k.triangulations, false)?;
                reference(c, "edge triangulation location", k.locations, true)?;
                polygons += 1;
            }
            other => return Err(format!("invalid edge representation kind {other}")),
        }
    }
    Ok(Geom::Edge {
        degenerated,
        curves,
        pcurves,
        polygons,
    })
}

fn read_face(c: &mut Cur, k: &Counts) -> R<Geom> {
    let natural = c.flag("face natural-restriction flag")?;
    c.real("face tolerance")?;
    let surface = reference(c, "face surface", k.surfaces, true)?;
    let loc = reference(c, "face location", k.locations, true)?;
    // A triangulation follows behind a marker: the token `2` in text, a byte
    // that is 0, 1 or 2 in binary.
    if c.binary {
        match c.u8("face triangulation marker")? {
            0 | 1 => {}
            2 => {
                reference(c, "face triangulation", k.triangulations, false)?;
            }
            _ => return Err("an invalid face triangulation marker".into()),
        }
    } else if c.peek_token() == Some(b"2") {
        c.word("face triangulation marker")?;
        reference(c, "face triangulation", k.triangulations, false)?;
    }
    Ok(Geom::Face {
        natural,
        surface,
        loc,
    })
}
