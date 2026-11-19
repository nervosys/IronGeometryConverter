//! Tests of the shape reader: shape files written by hand (a cube, in both
//! encodings), the geometry conversions, and hostile input.

use super::shape::{Curve, Surf};
use super::*;
use crate::common::xf::*;
use iron_geom::TessellationOptions;

// ---- a writer for both encodings --------------------------------------------------

struct Em {
    binary: bool,
    out: Vec<u8>,
}

impl Em {
    fn new(binary: bool) -> Self {
        Em {
            binary,
            out: Vec::new(),
        }
    }

    fn raw(&mut self, s: &str) {
        self.out.extend_from_slice(s.as_bytes());
    }

    fn header(&mut self) {
        if self.binary {
            self.raw("Open CASCADE Topology V3\n");
        } else {
            self.raw("CASCADE Topology V1, (c) Matra-Datavision\n");
        }
    }

    fn section(&mut self, name: &str, n: usize) {
        self.raw(&format!("{name} {n}\n"));
    }

    /// A count, reference or signed integer.
    fn i(&mut self, v: i64) {
        if self.binary {
            self.out.extend_from_slice(&(v as i32).to_le_bytes());
        } else {
            self.raw(&format!("{v} "));
        }
    }

    /// A kind or a flag.
    fn k(&mut self, v: u8) {
        if self.binary {
            self.out.push(v);
        } else {
            self.raw(&format!("{v} "));
        }
    }

    fn r(&mut self, v: f64) {
        if self.binary {
            self.out.extend_from_slice(&v.to_le_bytes());
        } else {
            self.raw(&format!("{v:?} "));
        }
    }

    fn rs(&mut self, v: &[f64]) {
        for x in v {
            self.r(*x);
        }
        if !self.binary {
            self.raw("\n");
        }
    }

    fn flags(&mut self) {
        if self.binary {
            self.out.extend_from_slice(&[0, 1, 0, 1, 0, 0, 0]);
        } else {
            self.raw("\n0101000\n");
        }
    }

    /// A child use: orientation (0 forward, 1 reversed), reverse index, location.
    fn child(&mut self, o: u8, enc: usize, loc: usize) {
        if self.binary {
            self.out.push(o);
            self.out.extend_from_slice(&(enc as i32).to_le_bytes());
            self.out.extend_from_slice(&(loc as i32).to_le_bytes());
        } else {
            let sign = if o == 0 { '+' } else { '-' };
            self.raw(&format!("{sign}{enc} {loc} "));
        }
    }

    fn end_children(&mut self) {
        if self.binary {
            self.out.push(b'*');
        } else {
            self.raw("*\n");
        }
    }

    fn kind_name(&mut self, text: &str, byte: u8) {
        if self.binary {
            self.out.push(byte);
        } else {
            self.raw(&format!("{text}\n"));
        }
    }
}

/// How the cube is written.
#[derive(Clone, Copy)]
pub(crate) struct Cube {
    pub(crate) binary: bool,
    /// Planes with flipped normals under reversed faces: the same cube.
    pub(crate) flipped: bool,
    /// The shell used reversed: a cube inside out.
    pub(crate) inside_out: bool,
    /// A translation applied by the root's location (text only).
    pub(crate) shift: Option<f64>,
}

const FACES: [([usize; 4], [f64; 3]); 6] = [
    ([0, 2, 3, 1], [0.0, 0.0, -1.0]),
    ([4, 5, 7, 6], [0.0, 0.0, 1.0]),
    ([0, 1, 5, 4], [0.0, -1.0, 0.0]),
    ([2, 6, 7, 3], [0.0, 1.0, 0.0]),
    ([0, 4, 6, 2], [-1.0, 0.0, 0.0]),
    ([1, 3, 7, 5], [1.0, 0.0, 0.0]),
];

fn vertex(i: usize) -> [f64; 3] {
    [(i & 1) as f64, ((i >> 1) & 1) as f64, ((i >> 2) & 1) as f64]
}

pub(crate) fn cube(spec: Cube) -> Vec<u8> {
    let mut e = Em::new(spec.binary);
    e.header();
    let shift = spec.shift.filter(|_| !spec.binary);
    e.section("Locations", usize::from(shift.is_some()));
    if let Some(s) = shift {
        e.k(1);
        e.rs(&[1.0, 0.0, 0.0, s, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
    }
    e.section("Curve2ds", 0);
    // The edges: each vertex pair that differs in one bit, from low to high.
    let mut edges: Vec<(usize, usize)> = Vec::new();
    for a in 0..8usize {
        for bit in 0..3 {
            let b = a | (1 << bit);
            if b != a {
                edges.push((a, b));
            }
        }
    }
    assert_eq!(edges.len(), 12);
    e.section("Curves", 12);
    for (a, b) in &edges {
        let (p, q) = (vertex(*a), vertex(*b));
        e.k(1);
        e.rs(&[p[0], p[1], p[2], q[0] - p[0], q[1] - p[1], q[2] - p[2]]);
    }
    e.section("Polygon3D", 0);
    e.section("PolygonOnTriangulations", 0);
    e.section("Surfaces", 6);
    for (_, n) in &FACES {
        let n = if spec.flipped {
            [-n[0], -n[1], -n[2]]
        } else {
            *n
        };
        let x = unit(perp(n)).unwrap();
        let y = cross(n, x);
        e.k(1);
        e.rs(&[
            0.0, 0.0, 0.0, n[0], n[1], n[2], x[0], x[1], x[2], y[0], y[1], y[2],
        ]);
    }
    e.section("Triangulations", 0);
    // 8 vertices, 12 edges, 6 wires, 6 faces, a shell, a solid.
    e.section("TShapes", 8 + 12 + 6 + 6 + 2);
    for v in 0..8 {
        e.kind_name("Ve", 7);
        e.r(1e-7);
        e.rs(&vertex(v));
        e.k(0);
        if !e.binary {
            e.k(0);
        }
        e.flags();
        e.end_children();
    }
    let total = 8 + 12 + 6 + 6 + 2;
    let enc = |shape: usize| total - shape;
    for (i, (a, b)) in edges.iter().enumerate() {
        e.kind_name("Ed", 6);
        e.r(1e-7);
        // Same-parameter, same-range, and not degenerated.
        e.k(1);
        e.k(1);
        e.k(0);
        e.k(1);
        e.i(i as i64 + 1);
        e.i(0);
        e.r(0.0);
        e.r(1.0);
        e.k(0);
        e.flags();
        e.child(0, enc(*a), 0);
        e.child(1, enc(*b), 0);
        e.end_children();
    }
    let edge_of = |a: usize, b: usize| -> (usize, bool) {
        let (lo, hi) = (a.min(b), a.max(b));
        let i = edges.iter().position(|e| *e == (lo, hi)).unwrap();
        (8 + i, a > b)
    };
    for (verts, _) in &FACES {
        e.kind_name("Wi", 5);
        e.flags();
        // Flipped planes want the loop the other way round.
        let order: Vec<usize> = if spec.flipped {
            verts.iter().rev().copied().collect()
        } else {
            verts.to_vec()
        };
        for k in 0..4 {
            let (shape, rev) = edge_of(order[k], order[(k + 1) % 4]);
            e.child(u8::from(rev), enc(shape), 0);
        }
        e.end_children();
    }
    for f in 0..6 {
        e.kind_name("Fa", 4);
        e.k(0);
        e.r(1e-7);
        e.i(f as i64 + 1);
        e.i(0);
        if e.binary {
            e.k(0);
        }
        e.flags();
        e.child(0, enc(20 + f), 0);
        e.end_children();
    }
    e.kind_name("Sh", 3);
    e.flags();
    for f in 0..6 {
        // Flipped planes: the face is reversed to keep the cube's outside.
        e.child(u8::from(spec.flipped), enc(26 + f), 0);
    }
    e.end_children();
    e.kind_name("So", 2);
    e.flags();
    e.child(u8::from(spec.inside_out), enc(32), 0);
    e.end_children();
    // The root: the solid.
    let loc = usize::from(shift.is_some());
    if e.binary {
        e.child(0, enc(33), loc);
        // Only the 9 bytes of the root record follow the shapes.
        let n = e.out.len();
        debug_assert!(n > 9);
    } else {
        e.raw(&format!("+{} {}\n", enc(33), loc));
    }
    e.out
}

pub(crate) fn plain(binary: bool) -> Cube {
    Cube {
        binary,
        flipped: false,
        inside_out: false,
        shift: None,
    }
}

struct Measured {
    area: f64,
    volume: f64,
    lo: [f64; 3],
    hi: [f64; 3],
}

fn measure(parts: &[Part]) -> Measured {
    let mut m = Measured {
        area: 0.0,
        volume: 0.0,
        lo: [f64::MAX; 3],
        hi: [f64::MIN; 3],
    };
    for p in parts {
        let mesh = p.brep.tessellate(&TessellationOptions::default());
        m.area += mesh.surface_area();
        m.volume += mesh.signed_volume();
        for v in &mesh.positions {
            for (k, c) in [v.x(), v.y(), v.z()].into_iter().enumerate() {
                m.lo[k] = m.lo[k].min(c);
                m.hi[k] = m.hi[k].max(c);
            }
        }
    }
    m
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

// ---- the cube --------------------------------------------------------------------------

#[test]
fn a_text_cube_is_a_unit_solid() {
    let d = decode(&cube(plain(false))).unwrap();
    assert!(!d.binary);
    assert_eq!(d.parts.len(), 1);
    assert_eq!((d.solids, d.faces), (1, 6));
    let b = &d.parts[0].brep;
    assert_eq!((b.faces.len(), b.edges.len(), b.vertices.len()), (6, 12, 8));
    assert_eq!(b.solids.len(), 1);
    assert!(b.shells[0].closed);
    let m = measure(&d.parts);
    assert!(close(m.area, 6.0), "area {}", m.area);
    assert!(close(m.volume, 1.0), "volume {}", m.volume);
}

#[test]
fn a_binary_cube_is_the_same_cube() {
    let d = decode(&cube(plain(true))).unwrap();
    assert!(d.binary);
    assert_eq!(d.version, 3);
    let m = measure(&d.parts);
    assert!(
        close(m.area, 6.0) && close(m.volume, 1.0),
        "{} {}",
        m.area,
        m.volume
    );
}

#[test]
fn reversed_faces_on_flipped_planes_are_the_same_cube() {
    for binary in [false, true] {
        let d = decode(&cube(Cube {
            flipped: true,
            ..plain(binary)
        }))
        .unwrap();
        let m = measure(&d.parts);
        assert!(
            close(m.area, 6.0) && close(m.volume, 1.0),
            "{} {}",
            m.area,
            m.volume
        );
    }
}

#[test]
fn a_cube_inside_out_is_turned_back() {
    let d = decode(&cube(Cube {
        inside_out: true,
        ..plain(false)
    }))
    .unwrap();
    let m = measure(&d.parts);
    assert!(close(m.volume, 1.0), "volume {}", m.volume);
    assert!(d.notes.keys().any(|k| k.contains("inside out")));
}

#[test]
fn the_roots_location_places_the_shape() {
    let d = decode(&cube(Cube {
        shift: Some(10.0),
        ..plain(false)
    }))
    .unwrap();
    let m = measure(&d.parts);
    assert!(
        close(m.lo[0], 10.0) && close(m.hi[0], 11.0),
        "{:?} {:?}",
        m.lo,
        m.hi
    );
    assert!(close(m.volume, 1.0));
}

#[test]
fn the_document_has_the_cube_as_one_node() {
    let doc = read(&cube(plain(false)), "cube").unwrap();
    assert_eq!(doc.breps.len(), 1);
    assert_eq!(doc.scene.nodes.len(), 1);
    assert_eq!(
        doc.metadata.get("cad_format").map(String::as_str),
        Some("brep")
    );
    assert!(doc.provenance.iter().any(|p| p.operation == "import_brep"));
    assert_eq!(doc.breps[0].name, "cube");
}

#[test]
fn face_numbers_follow_the_shape() {
    let d = decode(&cube(plain(false))).unwrap();
    let mut idx = d.parts[0].face_index.clone();
    idx.sort_unstable();
    assert_eq!(idx, vec![1, 2, 3, 4, 5, 6]);
}

// ---- headers -----------------------------------------------------------------------------

#[test]
fn headers_are_found_after_other_lines() {
    let mut bytes = b"DBRep_DrawableShape\n\n".to_vec();
    bytes.extend(cube(plain(false)));
    assert!(decode(&bytes).is_ok());
    for bad in [
        &b""[..],
        b"hello\n",
        b"CASCADE Topology V9\n",
        b"Open CASCADE Topology V0\n",
        b"Open CASCADE Topology V5\n",
    ] {
        assert!(decode(bad).is_err());
    }
}

// ---- hostile input -----------------------------------------------------------------------

#[test]
fn every_prefix_of_a_cube_is_refused_without_panic() {
    for binary in [false, true] {
        let full = cube(plain(binary));
        for n in 0..full.len() {
            // Never a panic; a prefix that happens to be complete is allowed.
            let _ = decode(&full[..n]);
        }
        assert!(decode(&full[..full.len() / 2]).is_err());
    }
}

#[test]
fn mutated_cubes_never_panic() {
    let mut state = 0x9E37_79B9_7F4A_7C15u64;
    let mut next = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state
    };
    for binary in [false, true] {
        let full = cube(plain(binary));
        for _ in 0..4000 {
            let mut b = full.clone();
            for _ in 0..1 + next() % 4 {
                let at = (next() % b.len() as u64) as usize;
                b[at] = (next() & 0xff) as u8;
            }
            let _ = decode(&b);
        }
    }
}

#[test]
fn counts_larger_than_the_file_are_refused() {
    for text in [
        "CASCADE Topology V1\nLocations 999999999999\n",
        "CASCADE Topology V1\nLocations 1000000\n",
        "CASCADE Topology V1\nLocations 0\nCurve2ds 0\nCurves 0\nPolygon3D 0\nPolygonOnTriangulations 0\nSurfaces 0\nTriangulations 0\nTShapes 1000000\n",
        "CASCADE Topology V1\nLocations 0\nCurve2ds 0\nCurves 1\n7 0 1000000 1000000 0 0\n",
    ] {
        assert!(decode(text.as_bytes()).is_err(), "{text}");
    }
}

#[test]
fn deeply_nested_curves_are_refused() {
    let mut text = String::from("CASCADE Topology V1\nLocations 0\nCurve2ds 0\nCurves 1\n");
    for _ in 0..500 {
        text.push_str("8 0 1\n");
    }
    text.push_str("1 0 0 0 1 0 0\n");
    assert!(decode(text.as_bytes()).is_err());
}

#[test]
fn a_location_that_is_not_a_similarity_is_refused() {
    let text = "CASCADE Topology V1\nLocations 1\n1\n1 0 0 0 0 5 0 0 0 0 1 0\n";
    assert!(decode(text.as_bytes()).is_err());
}

// ---- geometry -----------------------------------------------------------------------------------

fn surf(s: Surf) -> geom::Made {
    geom::surface(&s, &Xf::IDENTITY, &[]).unwrap()
}

#[test]
fn a_cone_has_its_apex_where_the_radius_is_zero() {
    let m = surf(Surf::Cone {
        o: [0.0; 3],
        z: [0.0, 0.0, 1.0],
        x: [1.0, 0.0, 0.0],
        r: 2.0,
        angle: std::f64::consts::FRAC_PI_4,
        left: false,
    });
    match m.surface {
        iron_geom::brep::Surface::Cone {
            apex,
            axis,
            half_angle,
        } => {
            assert!(close(apex.z(), -2.0), "{apex:?}");
            assert!(close(axis.z(), 1.0));
            assert!(close(half_angle, std::f64::consts::FRAC_PI_4));
        }
        other => panic!("{other:?}"),
    }
    assert!(!m.flip);
}

#[test]
fn a_left_handed_frame_flips_the_normal() {
    let m = surf(Surf::Plane {
        o: [0.0; 3],
        z: [0.0, 0.0, 1.0],
        x: [1.0, 0.0, 0.0],
        left: true,
    });
    assert!(m.flip);
}

#[test]
fn an_offset_sphere_has_a_larger_radius() {
    let m = surf(Surf::Offset {
        dist: 0.5,
        basis: Box::new(Surf::Sphere {
            c: [1.0, 2.0, 3.0],
            z: [0.0, 0.0, 1.0],
            x: [1.0, 0.0, 0.0],
            r: 2.0,
            left: false,
        }),
    });
    match m.surface {
        iron_geom::brep::Surface::Sphere { radius, .. } => assert!(close(radius, 2.5)),
        other => panic!("{other:?}"),
    }
}

#[test]
fn an_extruded_circle_is_a_cylinder() {
    let circle = Curve::Circle {
        c: [0.0; 3],
        z: [0.0, 0.0, 1.0],
        x: [1.0, 0.0, 0.0],
        r: 3.0,
    };
    let m = geom::surface(
        &Surf::Extrusion {
            dir: [0.0, 0.0, 2.0],
            basis: circle,
        },
        &Xf::IDENTITY,
        &[],
    )
    .unwrap();
    match m.surface {
        iron_geom::brep::Surface::Cylinder { radius, axis, .. } => {
            assert!(close(radius, 3.0) && close(axis.z().abs(), 1.0));
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_revolved_slanted_line_is_a_cone() {
    let line = Curve::Line {
        o: [1.0, 0.0, 0.0],
        d: [1.0, 0.0, 1.0],
    };
    let m = geom::surface(
        &Surf::Revolution {
            o: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            basis: line,
        },
        &Xf::IDENTITY,
        &[[2.0, 0.0, 1.0], [3.0, 0.0, 2.0]],
    )
    .unwrap();
    match m.surface {
        iron_geom::brep::Surface::Cone {
            apex, half_angle, ..
        } => {
            // The line meets the axis at (0, 0, -1).
            assert!(close(apex.z(), -1.0) && close(apex.x(), 0.0), "{apex:?}");
            assert!(
                close(half_angle, std::f64::consts::FRAC_PI_4),
                "{half_angle}"
            );
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_revolved_circle_is_a_torus_or_a_sphere() {
    let on_axis = Curve::Circle {
        c: [0.0, 0.0, 0.0],
        z: [0.0, 1.0, 0.0],
        x: [1.0, 0.0, 0.0],
        r: 1.5,
    };
    let m = geom::surface(
        &Surf::Revolution {
            o: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            basis: on_axis,
        },
        &Xf::IDENTITY,
        &[],
    )
    .unwrap();
    assert!(matches!(m.surface, iron_geom::brep::Surface::Sphere { .. }));
    let off_axis = Curve::Circle {
        c: [4.0, 0.0, 0.0],
        z: [0.0, 1.0, 0.0],
        x: [1.0, 0.0, 0.0],
        r: 1.0,
    };
    let m = geom::surface(
        &Surf::Revolution {
            o: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            basis: off_axis,
        },
        &Xf::IDENTITY,
        &[],
    )
    .unwrap();
    match m.surface {
        iron_geom::brep::Surface::Torus {
            major_radius,
            minor_radius,
            ..
        } => assert!(close(major_radius, 4.0) && close(minor_radius, 1.0)),
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_parabola_segment_is_exact() {
    let c = Curve::Parabola {
        v: [0.0; 3],
        z: [0.0, 0.0, 1.0],
        x: [1.0, 0.0, 0.0],
        f: 1.0,
    };
    let seg = geom::segment(&c, -2.0, 4.0).unwrap();
    for f in [0.0, 0.25, 0.5, 1.0] {
        let p = seg.at(f);
        let t = -2.0 + 6.0 * f;
        assert!(close(p[0], t * t / 4.0) && close(p[1], t), "{p:?} at {t}");
    }
}

#[test]
fn a_trimmed_spline_keeps_its_points() {
    use iron_core::Vec3;
    use iron_geom::nurbs::{KnotVector, NurbsCurve};
    let pts: Vec<Vec3<f64>> = (0..6)
        .map(|i| Vec3::new(i as f64, ((i * i) % 5) as f64, (i % 2) as f64))
        .collect();
    let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0];
    let n = NurbsCurve::new(3, pts, vec![1.0; 6], KnotVector::new(knots).unwrap()).unwrap();
    let c = Curve::Nurbs {
        curve: n.clone(),
        periodic: false,
    };
    let seg = geom::segment(&c, 0.7, 2.4).unwrap();
    for f in [0.0, 0.3, 0.6, 1.0] {
        let t = 0.7 + (2.4 - 0.7) * f;
        let want = n.evaluate(t);
        let got = seg.at(f);
        assert!(
            (got[0] - want.x()).abs() < 1e-9
                && (got[1] - want.y()).abs() < 1e-9
                && (got[2] - want.z()).abs() < 1e-9,
            "{got:?} {want:?} at {t}"
        );
    }
}

#[test]
fn a_circle_segment_is_an_arc_of_the_circle() {
    let c = Curve::Circle {
        c: [1.0, 1.0, 0.0],
        z: [0.0, 0.0, 1.0],
        x: [1.0, 0.0, 0.0],
        r: 2.0,
    };
    let seg = geom::segment(&c, 0.0, std::f64::consts::FRAC_PI_2).unwrap();
    let (a, b) = (seg.start(), seg.end());
    assert!(close(a[0], 3.0) && close(a[1], 1.0));
    assert!(close(b[0], 1.0) && close(b[1], 3.0));
}

#[test]
fn placing_a_brep_moves_its_geometry() {
    let mut d = decode(&cube(plain(false))).unwrap();
    let rot = Xf {
        r: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        t: [5.0, 0.0, 0.0],
    };
    place::transform_brep(&mut d.parts[0].brep, &rot).unwrap();
    let m = measure(&d.parts);
    assert!(
        close(m.lo[0], 4.0) && close(m.hi[0], 5.0),
        "{:?} {:?}",
        m.lo,
        m.hi
    );
    assert!(close(m.volume, 1.0) && close(m.area, 6.0));
    // A mirror keeps the cube a cube with the right sign.
    let mirror = Xf {
        r: [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: [0.0; 3],
    };
    let mut d = decode(&cube(plain(false))).unwrap();
    place::transform_brep(&mut d.parts[0].brep, &mirror).unwrap();
    let m = measure(&d.parts);
    assert!(close(m.volume, 1.0), "{}", m.volume);
    let shear = Xf {
        r: [[1.0, 0.5, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: [0.0; 3],
    };
    assert!(place::transform_brep(&mut d.parts[0].brep, &shear).is_err());
}

// ---- a whole sphere, as OpenCASCADE writes one ----------------------------------------------

/// A unit sphere: one face on a spherical surface, bounded by one wire of the
/// seam (used forwards and then backwards) and the two degenerate edges of
/// the poles.
fn sphere_solid(binary: bool) -> Vec<u8> {
    let half_pi = std::f64::consts::FRAC_PI_2;
    let mut e = Em::new(binary);
    e.header();
    e.section("Locations", 0);
    e.section("Curve2ds", 0);
    e.section("Curves", 1);
    e.k(2);
    e.rs(&[
        0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0,
    ]);
    e.section("Polygon3D", 0);
    e.section("PolygonOnTriangulations", 0);
    e.section("Surfaces", 1);
    e.k(4);
    e.rs(&[
        0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0,
    ]);
    e.section("Triangulations", 0);
    let n = 9usize;
    e.section("TShapes", n);
    let enc = |shape: usize| n - shape;
    for z in [-1.0, 1.0] {
        e.kind_name("Ve", 7);
        e.r(1e-7);
        e.rs(&[0.0, 0.0, z]);
        e.k(0);
        if !binary {
            e.k(0);
        }
        e.flags();
        e.end_children();
    }
    // The seam: south pole to north pole.
    e.kind_name("Ed", 6);
    e.r(1e-7);
    e.k(1);
    e.k(1);
    e.k(0);
    e.k(1);
    e.i(1);
    e.i(0);
    e.r(-half_pi);
    e.r(half_pi);
    e.k(0);
    e.flags();
    e.child(0, enc(0), 0);
    e.child(1, enc(1), 0);
    e.end_children();
    // The poles, degenerate.
    for v in [0usize, 1] {
        e.kind_name("Ed", 6);
        e.r(1e-7);
        e.k(1);
        e.k(1);
        e.k(1);
        e.k(0);
        e.flags();
        e.child(0, enc(v), 0);
        e.child(1, enc(v), 0);
        e.end_children();
    }
    e.kind_name("Wi", 5);
    e.flags();
    e.child(0, enc(2), 0);
    e.child(0, enc(4), 0);
    e.child(1, enc(2), 0);
    e.child(0, enc(3), 0);
    e.end_children();
    e.kind_name("Fa", 4);
    e.k(0);
    e.r(1e-7);
    e.i(1);
    e.i(0);
    if binary {
        e.k(0);
    }
    e.flags();
    e.child(0, enc(5), 0);
    e.end_children();
    e.kind_name("Sh", 3);
    e.flags();
    e.child(0, enc(6), 0);
    e.end_children();
    e.kind_name("So", 2);
    e.flags();
    e.child(0, enc(7), 0);
    e.end_children();
    if binary {
        e.child(0, enc(8), 0);
    } else {
        e.raw(&format!("+{} 0\n", enc(8)));
    }
    e.out
}

#[test]
fn a_whole_sphere_with_a_seam_and_poles_is_a_solid() {
    for binary in [false, true] {
        let d = decode(&sphere_solid(binary)).unwrap();
        let b = &d.parts[0].brep;
        // Cut along an equator into two hemispheres, both the one TopExp face.
        assert_eq!(b.faces.len(), 2, "binary {binary}");
        assert_eq!(d.parts[0].face_index, vec![1, 1]);
        assert_eq!(d.faces, 1);
        let (mesh, report) = b.tessellate_with_report(&TessellationOptions::default());
        assert!(report.skipped.is_empty(), "{:?}", report.skipped);
        let (area, volume) = (mesh.surface_area(), mesh.signed_volume());
        let (a, v) = (4.0 * std::f64::consts::PI, 4.0 / 3.0 * std::f64::consts::PI);
        assert!((area / a - 1.0).abs() < 0.02, "area {area} against {a}");
        assert!(
            (volume / v - 1.0).abs() < 0.03,
            "volume {volume} against {v}"
        );
    }
}

/// A torus (major radius 3, minor radius 1) as OpenCASCADE writes one: a
/// single vertex, a seam round the tube and a seam round the axis, each used
/// forwards and backwards by the one wire.
fn torus_solid(binary: bool) -> Vec<u8> {
    let tau = std::f64::consts::TAU;
    let mut e = Em::new(binary);
    e.header();
    e.section("Locations", 0);
    e.section("Curve2ds", 0);
    e.section("Curves", 2);
    // Round the tube, at u = 0: centre (3, 0, 0) in the xz plane.
    e.k(2);
    e.rs(&[
        3.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0,
    ]);
    // Round the axis, at v = 0: the circle of radius 4.
    e.k(2);
    e.rs(&[
        0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 4.0,
    ]);
    e.section("Polygon3D", 0);
    e.section("PolygonOnTriangulations", 0);
    e.section("Surfaces", 1);
    e.k(5);
    e.rs(&[
        0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 3.0, 1.0,
    ]);
    e.section("Triangulations", 0);
    let n = 7usize;
    e.section("TShapes", n);
    let enc = |shape: usize| n - shape;
    e.kind_name("Ve", 7);
    e.r(1e-7);
    e.rs(&[4.0, 0.0, 0.0]);
    e.k(0);
    if !binary {
        e.k(0);
    }
    e.flags();
    e.end_children();
    for curve in [1i64, 2] {
        e.kind_name("Ed", 6);
        e.r(1e-7);
        e.k(1);
        e.k(1);
        e.k(0);
        e.k(1);
        e.i(curve);
        e.i(0);
        e.r(0.0);
        e.r(tau);
        e.k(0);
        e.flags();
        e.child(0, enc(0), 0);
        e.child(1, enc(0), 0);
        e.end_children();
    }
    e.kind_name("Wi", 5);
    e.flags();
    e.child(0, enc(1), 0);
    e.child(0, enc(2), 0);
    e.child(1, enc(1), 0);
    e.child(1, enc(2), 0);
    e.end_children();
    e.kind_name("Fa", 4);
    e.k(0);
    e.r(1e-7);
    e.i(1);
    e.i(0);
    if binary {
        e.k(0);
    }
    e.flags();
    e.child(0, enc(3), 0);
    e.end_children();
    e.kind_name("Sh", 3);
    e.flags();
    e.child(0, enc(4), 0);
    e.end_children();
    e.kind_name("So", 2);
    e.flags();
    e.child(0, enc(5), 0);
    e.end_children();
    if binary {
        e.child(0, enc(6), 0);
    } else {
        e.raw(&format!("+{} 0\n", enc(6)));
    }
    e.out
}

#[test]
fn a_whole_torus_with_two_seams_is_a_solid() {
    for binary in [false, true] {
        let d = decode(&torus_solid(binary)).unwrap();
        let b = &d.parts[0].brep;
        assert_eq!(b.faces.len(), 4, "binary {binary}");
        assert!(d.parts[0].face_index.iter().all(|i| *i == 1));
        let (mesh, report) = b.tessellate_with_report(&TessellationOptions::default());
        assert!(report.skipped.is_empty(), "{:?}", report.skipped);
        let pi2 = std::f64::consts::PI.powi(2);
        let (area, volume) = (mesh.surface_area(), mesh.signed_volume());
        assert!((area / (4.0 * pi2 * 3.0) - 1.0).abs() < 0.03, "area {area}");
        assert!(
            (volume / (2.0 * pi2 * 3.0) - 1.0).abs() < 0.05,
            "volume {volume}"
        );
    }
}
