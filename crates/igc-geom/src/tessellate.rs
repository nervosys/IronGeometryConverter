//! Trimmed tessellation of a [`Brep`]: faces meshed inside their boundary loops.
//!
//! ## What this does
//!
//! Every face of a B-rep is a bounded region of a surface. A face on a plane,
//! cylinder, cone, sphere, torus or NURBS patch is meshed in that surface's
//! `(u, v)` parameter domain:
//!
//! 1. the face's loops are sampled in 3-D (each edge once, so the two faces
//!    that share it see bit-identical points and the vertices weld),
//! 2. the samples are mapped into `(u, v)`, unwrapped continuously around
//!    periodic seams, with sphere poles and cone apexes treated as the
//!    degenerate boundary lines they are,
//! 3. the loops are assembled into regions — an outer boundary and holes, or a
//!    strip between two loops that each wrap once round a periodic surface,
//! 4. the region is triangulated by ear clipping with hole bridging, interior
//!    points are added where the surface curves in both directions, and the
//!    result is made Delaunay by edge flips measured on the *surface* (3-D
//!    angles), constrained so no boundary edge is ever flipped away.
//!
//! The output is one indexed mesh with positions welded across faces and an
//! analytic per-corner normal from the surface, so a fillet shades smoothly and
//! a sharp edge between two faces stays sharp.
//!
//! ## Tolerances
//!
//! [`TessellationOptions`] holds a chord tolerance, given as a fraction of the
//! model's bounding-box diagonal so the same number is sensible for a watch
//! gear and a ship hull, and an angle tolerance. A circle of radius `r` is
//! split into arcs of at most `min(angle, 2 * acos(1 - chord / r))`.
//!
//! ## What the B-rep does not carry, and what is assumed instead
//!
//! The container this crate defines is lossy about a few things STEP states,
//! and the tessellator has to live with it:
//!
//! - **Edge sense.** An `EDGE_CURVE`'s `same_sense` flag is not stored, so a
//!   circular arc from `start` to `end` is taken to run counter-clockwise about
//!   the circle's axis. That is what every kernel that normalises its edges
//!   writes (OpenCASCADE always does); a file that uses the other sense
//!   produces the complementary arc.
//! - **Bound orientation.** `FACE_BOUND`'s orientation flag is not stored. For
//!   planes, cylinders, cones and tori the region is determined from the loop
//!   geometry alone (outer loops enclose, nested loops are holes). A sphere
//!   face bounded by a single circle has two possible sides, so its loop
//!   direction is propagated from the neighbouring faces across shared edges,
//!   which in a closed shell fixes it uniquely; with no neighbour to ask the
//!   smaller side is used.
//! - **Cones.** STEP's `CONICAL_SURFACE` places its axis at a base circle, not
//!   at the apex, so the stored "apex" is only right for kernels that write the
//!   apex. The apex is refitted from the face's own boundary points, which is
//!   correct in both cases.
//! - **Parameter origins.** The reference direction of a cylinder, cone, sphere
//!   or torus is not stored. It is only a choice of where the seam lies, so the
//!   tessellator picks its own.
//!
//! ## Not covered
//!
//! Faces that wrap a periodic surface in the *other* direction (a torus loop
//! going round the tube), closed or periodic NURBS surfaces (detected from the
//! surface itself), NURBS faces whose loops do not lie on the surface, invalid
//! NURBS data, holes that cannot be joined to their boundary, and a lone wrapped
//! loop on a cylinder (an unbounded region) are reported as skipped rather than
//! meshed wrongly. A skipped NURBS face is drawn whole instead, and its report
//! entry says so.
//!
//! ## Bounded work
//!
//! Each face has a work allowance (`FACE_WORK`) spent by ear clipping, hole
//! bridging, point location, boundary clearance tests and NURBS evaluation, and the
//! whole model has `WORK_BUDGET`. Interior sampling is capped (`MAX_STEINER`) by
//! widening its spacing. Past an allowance a face is meshed more coarsely when that
//! is still valid (fewer interior points) and skipped with a report entry when it is
//! not; a skipped face's partial output is rolled back.

use crate::attribute::{AttributeData, Domain, names};
use crate::brep::{Brep, Curve, Surface};
use crate::mesh::Mesh;
use crate::nurbs::{KnotVector, NurbsSurface};
use igc_autodiff::Scalar;
use igc_core::Vec3;
use std::cell::Cell;
use std::collections::{HashMap, HashSet};
use std::f64::consts::{PI, TAU};
use std::rc::Rc;

type P3 = [f64; 3];
type P2 = [f64; 2];

// ------------------------------------------------------------------------------------------------
// Public API
// ------------------------------------------------------------------------------------------------

/// How finely [`Brep::tessellate`] samples curved geometry.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TessellationOptions {
    /// Largest allowed distance between a chord and its arc, as a fraction of
    /// the model's bounding-box diagonal.
    pub chord_tolerance: f64,
    /// Largest angle, in radians, one segment of an arc or one triangle edge on
    /// a curved surface may subtend.
    pub angle_tolerance: f64,
    /// An absolute chord tolerance in model units, overriding the relative one.
    pub absolute_chord: Option<f64>,
}

impl Default for TessellationOptions {
    fn default() -> Self {
        Self {
            chord_tolerance: 1e-3,
            angle_tolerance: 0.2,
            absolute_chord: None,
        }
    }
}

impl TessellationOptions {
    /// Options equivalent to "this many samples per half circle", the knob the
    /// untrimmed tessellator exposed: `samples = 16` gives 32 segments a circle.
    pub fn from_samples(samples: usize) -> Self {
        let samples = samples.max(2) as f64;
        Self {
            angle_tolerance: (PI / samples).clamp(0.01, 1.0),
            ..Self::default()
        }
    }
}

/// What a tessellation did and did not manage.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TessellationReport {
    pub faces: usize,
    pub meshed: usize,
    /// `(face index, reason)` for every face that produced nothing.
    pub skipped: Vec<(usize, String)>,
    /// The absolute chord tolerance used, in model units.
    pub chord: f64,
    /// The angle tolerance used, in radians.
    pub angle: f64,
}

impl<S: Scalar> Brep<S> {
    /// Tessellate every face inside its trim loops. See [`crate::tessellate`].
    pub fn tessellate(&self, options: &TessellationOptions) -> Mesh<S> {
        self.tessellate_with_report(options).0
    }

    /// [`Brep::tessellate`], also reporting the faces that could not be meshed.
    pub fn tessellate_with_report(
        &self,
        options: &TessellationOptions,
    ) -> (Mesh<S>, TessellationReport) {
        let data = Model::from_brep(self);
        let (builder, report) = data.run(options);
        let mut mesh = Mesh::from_triangles(
            builder
                .pos
                .iter()
                .map(|p| Vec3::<S>::from_f64(Vec3::new(p[0], p[1], p[2])))
                .collect(),
            builder.idx,
        )
        .with_name(self.name.clone());
        let normals: Vec<Vec3<S>> = builder
            .nrm
            .iter()
            .map(|n| Vec3::<S>::from_f64(Vec3::new(n[0], n[1], n[2])))
            .collect();
        if !normals.is_empty() {
            mesh.attributes
                .set(names::NORMAL, Domain::Corner, AttributeData::Vec3(normals));
        }
        // Faces a source coloured carry that to their triangles, the convention a
        // 3MF or glTF mesh uses: a per-face index into the document's materials,
        // `-1` for a face with none.
        if self.faces.iter().any(|f| f.material.is_some()) {
            let per_triangle: Vec<i64> = builder
                .tri_face
                .iter()
                .map(|f| {
                    self.faces
                        .get(*f as usize)
                        .and_then(|f| f.material)
                        .map_or(-1, i64::from)
                })
                .collect();
            if !per_triangle.is_empty() {
                mesh.attributes.set(
                    names::MATERIAL,
                    Domain::Face,
                    AttributeData::Int(per_triangle),
                );
            }
        }
        (mesh, report)
    }
}

// ------------------------------------------------------------------------------------------------
// Small vector helpers on plain arrays
// ------------------------------------------------------------------------------------------------

fn sub(a: P3, b: P3) -> P3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: P3, b: P3) -> P3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scl(a: P3, s: f64) -> P3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: P3, b: P3) -> P3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn len(a: P3) -> f64 {
    dot(a, a).sqrt()
}
fn unit(a: P3) -> P3 {
    let l = len(a);
    if l > 1e-300 {
        scl(a, 1.0 / l)
    } else {
        [0.0, 0.0, 1.0]
    }
}
fn any_perp(n: P3) -> P3 {
    let axis = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    unit(cross(n, axis))
}
fn dist(a: P3, b: P3) -> f64 {
    len(sub(a, b))
}
fn orient(a: P2, b: P2, c: P2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}
fn wrap_near(u: f64, prev: f64, period: f64) -> f64 {
    u + period * ((prev - u) / period).round()
}

/// Even-odd point-in-polygon.
fn point_in_polygon(poly: &[P2], p: P2) -> bool {
    let mut inside = false;
    let n = poly.len();
    let mut j = n.wrapping_sub(1);
    for i in 0..n {
        let (a, b) = (poly[i], poly[j]);
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x = (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0];
            if p[0] < x {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn signed_area(poly: &[P2]) -> f64 {
    let n = poly.len();
    let mut a = 0.0;
    for i in 0..n {
        let (p, q) = (poly[i], poly[(i + 1) % n]);
        a += p[0] * q[1] - q[0] * p[1];
    }
    0.5 * a
}

/// Angular step for a feature of radius `r`.
fn theta_for(r: f64, angle: f64, chord: f64) -> f64 {
    let mut t = angle;
    if r > 0.0 && chord < r {
        t = t.min(2.0 * (1.0 - chord / r).acos());
    }
    t.max(0.01)
}

// ------------------------------------------------------------------------------------------------
// The model in plain f64
// ------------------------------------------------------------------------------------------------

enum CurveF {
    Line,
    Circle {
        c: P3,
        axis: P3,
        r: f64,
    },
    /// A NURBS curve sampled to a polyline, `closed` when it returns to its start.
    Poly(Vec<P3>),
    /// A curve that failed validation; every edge on it is unusable.
    Invalid(String),
}

enum SurfDef {
    Plane {
        o: P3,
        n: P3,
    },
    Cylinder {
        o: P3,
        a: P3,
        r: f64,
    },
    Cone {
        apex: P3,
        a: P3,
        half: f64,
    },
    Sphere {
        c: P3,
        r: f64,
    },
    Torus {
        c: P3,
        a: P3,
        big: f64,
        small: f64,
    },
    Nurbs(NurbsSurface<f64>),
    /// A surface that failed validation; every face on it is skipped.
    Invalid(String),
}

struct Model {
    verts: Vec<P3>,
    edges: Vec<(usize, usize, Option<usize>)>,
    curves: Vec<CurveF>,
    surfaces: Vec<SurfDef>,
    loops: Vec<Vec<(usize, bool)>>,
    /// Surface, loops, reversed, loops oriented by the source.
    faces: Vec<(usize, Vec<usize>, bool, bool)>,
}

fn p3<S: Scalar>(v: Vec3<S>) -> P3 {
    let v = v.to_f64();
    [v.x(), v.y(), v.z()]
}

/// Largest NURBS degree evaluated. Real CAD data is cubic or quintic; the cap
/// only has to stop a hostile degree from making de Boor's algorithm quadratic in it.
const MAX_NURBS_DEGREE: usize = 32;
/// Largest control net evaluated. A surface evaluation costs one pass over the
/// whole net, so this bounds the cost of every sample and projection.
const MAX_NURBS_CONTROL: usize = 40_000;

/// Whether a knot vector is safe to hand to `KnotVector::domain` and `span`: right
/// length, finite, non-decreasing, and a domain of positive width.
fn check_knots(knots: &[f64], degree: usize, count: usize) -> Result<(), String> {
    if degree == 0 || degree > MAX_NURBS_DEGREE {
        return Err(format!(
            "NURBS degree {degree} is outside 1..={MAX_NURBS_DEGREE}"
        ));
    }
    if count <= degree {
        return Err(format!(
            "a degree-{degree} NURBS needs more than {degree} control points, found {count}"
        ));
    }
    if knots.len() != count + degree + 1 {
        return Err(format!(
            "{count} control points of degree {degree} need {} knots, found {}",
            count + degree + 1,
            knots.len()
        ));
    }
    if knots.iter().any(|k| !k.is_finite()) || knots.windows(2).any(|w| w[1] < w[0]) {
        return Err("NURBS knots must be finite and non-decreasing".into());
    }
    if knots[count] <= knots[degree] {
        return Err("NURBS knot vector has an empty parameter domain".into());
    }
    Ok(())
}

fn check_points(points: &[P3], weights: &[f64]) -> Result<(), String> {
    if weights.len() != points.len() {
        return Err(format!(
            "{} control points but {} weights",
            points.len(),
            weights.len()
        ));
    }
    if weights.iter().any(|w| !w.is_finite() || *w <= 0.0)
        || points.iter().any(|p| p.iter().any(|c| !c.is_finite()))
    {
        return Err("NURBS control points must be finite and weights positive".into());
    }
    Ok(())
}

/// Validate a NURBS curve and sample it to a polyline; never panics.
fn sample_nurbs_curve<S: Scalar>(n: &crate::nurbs::NurbsCurve<S>) -> CurveF {
    let pts: Vec<P3> = n.control_points.iter().map(|p| p3(*p)).collect();
    let w: Vec<f64> = n.weights.iter().map(|w| w.value()).collect();
    let k: Vec<f64> = n.knots.values.iter().map(|k| k.value()).collect();
    let checked = if pts.len() > MAX_NURBS_CONTROL {
        Err(format!(
            "a NURBS curve with {} control points is too large",
            pts.len()
        ))
    } else {
        check_knots(&k, n.degree, pts.len()).and_then(|_| check_points(&pts, &w))
    };
    if let Err(e) = checked {
        return CurveF::Invalid(e);
    }
    let curve = crate::nurbs::NurbsCurve {
        degree: n.degree,
        control_points: pts.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect(),
        weights: w,
        knots: KnotVector { values: k },
    };
    let samples = (pts.len() * 8).clamp(64, 2048);
    CurveF::Poly(curve.tessellate(samples).into_iter().map(p3).collect())
}

/// Validate a NURBS surface; never panics.
fn convert_nurbs_surface<S: Scalar>(n: &NurbsSurface<S>) -> SurfDef {
    let Some(total) = n.count_u.checked_mul(n.count_v) else {
        return SurfDef::Invalid("NURBS control net size overflows".into());
    };
    if total == 0 || total > MAX_NURBS_CONTROL {
        return SurfDef::Invalid(format!("a NURBS net of {total} control points is unusable"));
    }
    if n.control_points.len() != total {
        return SurfDef::Invalid(format!(
            "a {}x{} control net needs {total} points, found {}",
            n.count_u,
            n.count_v,
            n.control_points.len()
        ));
    }
    let pts: Vec<P3> = n.control_points.iter().map(|p| p3(*p)).collect();
    let w: Vec<f64> = n.weights.iter().map(|w| w.value()).collect();
    let ku: Vec<f64> = n.knots_u.values.iter().map(|k| k.value()).collect();
    let kv: Vec<f64> = n.knots_v.values.iter().map(|k| k.value()).collect();
    let checked = check_knots(&ku, n.degree_u, n.count_u)
        .and_then(|_| check_knots(&kv, n.degree_v, n.count_v))
        .and_then(|_| check_points(&pts, &w));
    if let Err(e) = checked {
        return SurfDef::Invalid(e);
    }
    SurfDef::Nurbs(NurbsSurface {
        degree_u: n.degree_u,
        degree_v: n.degree_v,
        control_points: pts.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect(),
        weights: w,
        count_u: n.count_u,
        count_v: n.count_v,
        knots_u: KnotVector { values: ku },
        knots_v: KnotVector { values: kv },
    })
}

impl Model {
    fn from_brep<S: Scalar>(b: &Brep<S>) -> Self {
        let curves = b
            .curves
            .iter()
            .map(|c| match c {
                Curve::Line { .. } => CurveF::Line,
                Curve::Circle {
                    centre,
                    axis,
                    radius,
                    ..
                } => CurveF::Circle {
                    c: p3(*centre),
                    axis: unit(p3(*axis)),
                    r: radius.value().abs(),
                },
                Curve::Nurbs(n) => sample_nurbs_curve(n),
            })
            .collect();
        let surfaces = b
            .surfaces
            .iter()
            .map(|s| match s {
                Surface::Plane { origin, normal } => SurfDef::Plane {
                    o: p3(*origin),
                    n: unit(p3(*normal)),
                },
                Surface::Cylinder {
                    origin,
                    axis,
                    radius,
                } => SurfDef::Cylinder {
                    o: p3(*origin),
                    a: unit(p3(*axis)),
                    r: radius.value().abs(),
                },
                Surface::Cone {
                    apex,
                    axis,
                    half_angle,
                } => SurfDef::Cone {
                    apex: p3(*apex),
                    a: unit(p3(*axis)),
                    half: half_angle.value().abs(),
                },
                Surface::Sphere { centre, radius } => SurfDef::Sphere {
                    c: p3(*centre),
                    r: radius.value().abs(),
                },
                Surface::Torus {
                    centre,
                    axis,
                    major_radius,
                    minor_radius,
                } => SurfDef::Torus {
                    c: p3(*centre),
                    a: unit(p3(*axis)),
                    big: major_radius.value().abs(),
                    small: minor_radius.value().abs(),
                },
                Surface::Nurbs(n) => convert_nurbs_surface(n),
            })
            .collect();
        Self {
            verts: b.vertices.iter().map(|v| p3(*v)).collect(),
            edges: b
                .edges
                .iter()
                .map(|e| {
                    (
                        e.start as usize,
                        e.end as usize,
                        e.curve.map(|c| c as usize),
                    )
                })
                .collect(),
            curves,
            surfaces,
            loops: b
                .loops
                .iter()
                .map(|l| {
                    l.edges
                        .iter()
                        .map(|u| (u.edge as usize, u.reversed))
                        .collect()
                })
                .collect(),
            faces: b
                .faces
                .iter()
                .map(|f| {
                    (
                        f.surface as usize,
                        f.loops.iter().map(|l| *l as usize).collect(),
                        f.reversed,
                        f.loops_oriented,
                    )
                })
                .collect(),
        }
    }
}

// ------------------------------------------------------------------------------------------------
// Surface geometry
// ------------------------------------------------------------------------------------------------

#[derive(Clone, Copy)]
struct Frame {
    o: P3,
    e1: P3,
    e2: P3,
    a: P3,
}

impl Frame {
    fn new(o: P3, a: P3) -> Self {
        let a = unit(a);
        let e1 = any_perp(a);
        let e2 = cross(a, e1);
        Self { o, e1, e2, a }
    }
    fn radial(&self, u: f64) -> P3 {
        add(scl(self.e1, u.cos()), scl(self.e2, u.sin()))
    }
}

/// Elementary steps one face may spend in its super-linear loops (ear clipping,
/// bridging, point location, NURBS evaluation). A face that runs out is skipped and
/// reported, or meshed more coarsely, rather than left to spin.
const FACE_WORK: u64 = 60_000_000;
/// Total steps all faces together may spend before the rest are skipped.
const WORK_BUDGET: u64 = 3_000_000_000;
/// Most boundary vertices (all loops together) one face may have.
const MAX_RING: usize = 200_000;
/// Most interior points one face may be given.
const MAX_STEINER: usize = 60_000;

/// A shared allowance of elementary steps for the whole tessellation. Every
/// super-linear loop spends from it, so a hostile model degrades into skipped
/// faces rather than into a hang.
type Budget = Rc<Cell<u64>>;

/// Spend `n` steps; false (and the budget zeroed) when there are not that many left.
fn spend(budget: &Cell<u64>, n: u64) -> bool {
    let left = budget.get();
    if left < n {
        budget.set(0);
        false
    } else {
        budget.set(left - n);
        true
    }
}

struct NurbsGeo {
    s: NurbsSurface<f64>,
    grid: Vec<(f64, f64, P3)>,
    dom: (f64, f64, f64, f64),
    /// Cost of one evaluation, in budget steps: a pass over the whole net.
    cost: u64,
    budget: Budget,
    /// Set when an evaluation was refused for want of budget.
    starved: Cell<bool>,
    closed_u: bool,
    closed_v: bool,
    /// Size of the surface, from its sample grid.
    size: f64,
    /// Projections whose result was farther from the point than the surface's tolerance.
    off_surface: Cell<usize>,
}

impl NurbsGeo {
    fn new(s: NurbsSurface<f64>, budget: Budget) -> Self {
        let (u0, u1) = s.domain_u();
        let (v0, v1) = s.domain_v();
        let cost = (s.count_u * s.count_v) as u64 + 64;
        let mut g = Self {
            s,
            grid: Vec::new(),
            dom: (u0, u1, v0, v1),
            cost,
            budget,
            starved: Cell::new(false),
            closed_u: false,
            closed_v: false,
            size: 0.0,
            off_surface: Cell::new(0),
        };
        let n = 16;
        let mut grid = Vec::with_capacity((n + 1) * (n + 1));
        for i in 0..=n {
            for j in 0..=n {
                let u = u0 + (u1 - u0) * i as f64 / n as f64;
                let v = v0 + (v1 - v0) * j as f64 / n as f64;
                grid.push((u, v, g.ev(u, v)));
            }
        }
        // A surface whose opposite edges coincide wraps round on itself (a cylinder or
        // sphere written as one patch). Its seam would need the periodic handling
        // the analytic surfaces get, so it is detected rather than meshed wrongly.
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for (_, _, p) in &grid {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let size = len(sub(hi, lo)).max(1e-300);
        g.size = size;
        let tol = 1e-6 * size;
        let at = |i: usize, j: usize| grid[i * (n + 1) + j].2;
        g.closed_u = (0..=n).all(|j| dist(at(0, j), at(n, j)) <= tol);
        g.closed_v = (0..=n).all(|i| dist(at(i, 0), at(i, n)) <= tol);
        g.grid = grid;
        g
    }

    fn ev(&self, u: f64, v: f64) -> P3 {
        if !spend(&self.budget, self.cost) {
            self.starved.set(true);
            return [0.0; 3];
        }
        nev(&self.s, u, v)
    }

    /// Unit normal `d/du x d/dv`; costs four evaluations.
    fn normal(&self, u: f64, v: f64) -> P3 {
        if !spend(&self.budget, 4 * self.cost) {
            self.starved.set(true);
            return [0.0, 0.0, 1.0];
        }
        self.s
            .normal(u, v)
            .map(|n| unit([n.x(), n.y(), n.z()]))
            .unwrap_or([0.0, 0.0, 1.0])
    }

    fn project(&self, p: P3) -> (f64, f64) {
        let (u0, u1, v0, v1) = self.dom;
        let mut best = (self.grid[0].0, self.grid[0].1);
        let mut bd = f64::MAX;
        for (u, v, q) in &self.grid {
            let d = dist(*q, p);
            if d < bd {
                bd = d;
                best = (*u, *v);
            }
        }
        let (mut u, mut v) = best;
        let hu = (u1 - u0).max(1e-12) * 1e-6;
        let hv = (v1 - v0).max(1e-12) * 1e-6;
        for _ in 0..12 {
            if self.starved.get() {
                break;
            }
            let s = self.ev(u, v);
            let r = sub(s, p);
            let su = scl(
                sub(self.ev((u + hu).min(u1), v), self.ev((u - hu).max(u0), v)),
                1.0 / (((u + hu).min(u1) - (u - hu).max(u0)).max(1e-300)),
            );
            let sv = scl(
                sub(self.ev(u, (v + hv).min(v1)), self.ev(u, (v - hv).max(v0))),
                1.0 / (((v + hv).min(v1) - (v - hv).max(v0)).max(1e-300)),
            );
            let (a, b, c) = (dot(su, su), dot(su, sv), dot(sv, sv));
            let (g1, g2) = (dot(su, r), dot(sv, r));
            let det = a * c - b * b;
            if det.abs() < 1e-300 {
                break;
            }
            let du = -(c * g1 - b * g2) / det;
            let dv = -(a * g2 - b * g1) / det;
            u = (u + du).clamp(u0, u1);
            v = (v + dv).clamp(v0, v1);
            if du.abs() < 1e-13 * (u1 - u0).max(1.0) && dv.abs() < 1e-13 * (v1 - v0).max(1.0) {
                break;
            }
        }
        // A point that is not on the surface (a loop crossing the seam of a closed
        // patch, or simply a bad trimming curve) has no meaningful (u, v).
        if !self.starved.get() && dist(self.ev(u, v), p) > 1e-3 * self.size {
            self.off_surface.set(self.off_surface.get() + 1);
        }
        (u, v)
    }
}

fn nev(s: &NurbsSurface<f64>, u: f64, v: f64) -> P3 {
    let p = s.evaluate(u, v);
    [p.x(), p.y(), p.z()]
}

enum Geo {
    Plane(Frame),
    Cylinder(Frame, f64),
    /// `Frame.o` is the apex and `Frame.a` points from it into the face.
    Cone(Frame, f64),
    Sphere(Frame, f64),
    Torus(Frame, f64, f64),
    Nurbs(Box<NurbsGeo>),
}

impl Geo {
    fn period_u(&self) -> Option<f64> {
        match self {
            Geo::Cylinder(..) | Geo::Cone(..) | Geo::Sphere(..) | Geo::Torus(..) => Some(TAU),
            _ => None,
        }
    }
    fn period_v(&self) -> Option<f64> {
        matches!(self, Geo::Torus(..)).then_some(TAU)
    }
    /// The v value of the degenerate boundary at the low and high end, if any.
    fn pole_low(&self) -> Option<f64> {
        match self {
            Geo::Sphere(..) => Some(-PI / 2.0),
            Geo::Cone(..) => Some(0.0),
            _ => None,
        }
    }
    fn pole_high(&self) -> Option<f64> {
        matches!(self, Geo::Sphere(..)).then_some(PI / 2.0)
    }
    fn pole_pos(&self, high: bool) -> P3 {
        match self {
            Geo::Sphere(f, r) => add(f.o, scl(f.a, if high { *r } else { -*r })),
            Geo::Cone(f, _) => f.o,
            _ => [0.0; 3],
        }
    }
    /// Whether `p` is a pole: `+1` north, `-1` south, `0` a cone apex.
    fn pole(&self, p: P3, scale: f64) -> Option<i8> {
        match self {
            Geo::Sphere(f, r) => {
                let z = dot(sub(p, f.o), f.a);
                if z >= r - 1e-9 * scale {
                    Some(1)
                } else if z <= -r + 1e-9 * scale {
                    Some(-1)
                } else {
                    None
                }
            }
            Geo::Cone(f, _) => (dist(p, f.o) < 1e-9 * scale).then_some(0),
            _ => None,
        }
    }

    fn eval(&self, u: f64, v: f64) -> P3 {
        match self {
            Geo::Plane(f) => add(f.o, add(scl(f.e1, u), scl(f.e2, v))),
            Geo::Cylinder(f, r) => add(add(f.o, scl(f.a, v)), scl(f.radial(u), *r)),
            Geo::Cone(f, t) => add(add(f.o, scl(f.a, v)), scl(f.radial(u), v * t)),
            Geo::Sphere(f, r) => {
                if v >= PI / 2.0 - 1e-12 {
                    self.pole_pos(true)
                } else if v <= -PI / 2.0 + 1e-12 {
                    self.pole_pos(false)
                } else {
                    add(
                        f.o,
                        scl(add(scl(f.radial(u), v.cos()), scl(f.a, v.sin())), *r),
                    )
                }
            }
            Geo::Torus(f, big, small) => {
                let rho = big + small * v.cos();
                add(add(f.o, scl(f.radial(u), rho)), scl(f.a, small * v.sin()))
            }
            Geo::Nurbs(n) => n.ev(u, v),
        }
    }

    /// Parameters of `p`, with `u` and `v` reduced to `(-pi, pi]` where periodic.
    fn to_uv(&self, p: P3) -> (f64, f64) {
        match self {
            Geo::Plane(f) => {
                let d = sub(p, f.o);
                (dot(d, f.e1), dot(d, f.e2))
            }
            Geo::Cylinder(f, _) | Geo::Cone(f, _) => {
                let d = sub(p, f.o);
                (dot(d, f.e2).atan2(dot(d, f.e1)), dot(d, f.a))
            }
            Geo::Sphere(f, r) => {
                let d = sub(p, f.o);
                let z = (dot(d, f.a) / r.max(1e-300)).clamp(-1.0, 1.0);
                (dot(d, f.e2).atan2(dot(d, f.e1)), z.asin())
            }
            Geo::Torus(f, big, _) => {
                let d = sub(p, f.o);
                let (x, y, z) = (dot(d, f.e1), dot(d, f.e2), dot(d, f.a));
                let rho = x.hypot(y);
                (y.atan2(x), z.atan2(rho - big))
            }
            Geo::Nurbs(n) => n.project(p),
        }
    }

    /// The unit surface normal `d/du x d/dv` at a point of the surface.
    fn normal_at(&self, p: P3, uv: P2) -> P3 {
        match self {
            Geo::Plane(f) => f.a,
            Geo::Cylinder(f, _) => {
                let d = sub(p, f.o);
                unit(sub(d, scl(f.a, dot(d, f.a))))
            }
            Geo::Cone(f, t) => {
                let d = sub(p, f.o);
                let rad = sub(d, scl(f.a, dot(d, f.a)));
                let r = if len(rad) > 1e-12 * (1.0 + len(d)) {
                    unit(rad)
                } else {
                    f.e1
                };
                unit(sub(r, scl(f.a, *t)))
            }
            Geo::Sphere(f, _) => unit(sub(p, f.o)),
            Geo::Torus(f, big, _) => {
                let d = sub(p, f.o);
                let rad = unit(sub(d, scl(f.a, dot(d, f.a))));
                unit(sub(p, add(f.o, scl(rad, *big))))
            }
            Geo::Nurbs(n) => {
                let u = uv[0];
                let v = uv[1];
                n.normal(u, v)
            }
        }
    }

    /// Lengths of one unit of `u` and of `v` at `(u, v)`.
    fn scale_at(&self, u: f64, v: f64) -> P2 {
        match self {
            Geo::Plane(_) => [1.0, 1.0],
            Geo::Cylinder(_, r) => [*r, 1.0],
            Geo::Cone(_, t) => [(v * t).abs().max(1e-9), (1.0 + t * t).sqrt()],
            Geo::Sphere(_, r) => [r * v.cos().abs().max(1e-6), *r],
            Geo::Torus(_, big, small) => [big + small * v.cos(), *small],
            Geo::Nurbs(n) => {
                let (u0, u1, v0, v1) = n.dom;
                let hu = (u1 - u0) * 1e-4;
                let hv = (v1 - v0) * 1e-4;
                let su = dist(n.ev((u + hu).min(u1), v), n.ev((u - hu).max(u0), v))
                    / (((u + hu).min(u1) - (u - hu).max(u0)).max(1e-300));
                let sv = dist(n.ev(u, (v + hv).min(v1)), n.ev(u, (v - hv).max(v0)))
                    / (((v + hv).min(v1) - (v - hv).max(v0)).max(1e-300));
                [su.max(1e-9), sv.max(1e-9)]
            }
        }
    }

    /// Whether the region of a face on this surface is fixed by its loops alone.
    fn geometric(&self) -> bool {
        !matches!(self, Geo::Sphere(..))
    }

    fn needs_interior(&self, has_holes: bool) -> bool {
        match self {
            Geo::Plane(_) => false,
            Geo::Cylinder(..) | Geo::Cone(..) => has_holes,
            _ => true,
        }
    }

    /// Interior sample points of the region's parameter box, at most `cap` of them.
    /// Past the cap the spacing is widened rather than the points truncated, so the
    /// coverage stays even.
    fn steiner(&self, bbox: [f64; 4], angle: f64, chord: f64, cap: usize) -> Vec<P2> {
        let [u0, u1, v0, v1] = bbox;
        let mut out = Vec::new();
        match self {
            Geo::Plane(_) => {}
            Geo::Cylinder(_, r) => {
                let du = theta_for(*r, angle, chord);
                let dv = (r * du).max(1e-9);
                rows(&mut out, bbox, dv, |_| du, cap);
            }
            Geo::Cone(_, t) => {
                let rmax = (t * v1.abs().max(v0.abs())).max(1e-9);
                let du = theta_for(rmax, angle, chord);
                let dv = (t * 0.5 * (v0 + v1).abs() * du).max(1e-9);
                rows(&mut out, bbox, dv, |_| du, cap);
            }
            Geo::Sphere(_, r) => {
                let th = theta_for(*r, angle, chord);
                rows(
                    &mut out,
                    bbox,
                    th,
                    |v| {
                        let n = ((TAU * v.cos().abs()) / th).ceil().max(1.0);
                        TAU / n
                    },
                    cap,
                );
            }
            Geo::Torus(_, big, small) => {
                let th = theta_for(*small, angle, chord);
                rows(
                    &mut out,
                    bbox,
                    th,
                    |v| {
                        let rho = (big + small * v.cos()).abs().max(1e-9);
                        let n = ((TAU * rho) / (small * th)).ceil().max(3.0);
                        TAU / n
                    },
                    cap,
                );
            }
            Geo::Nurbs(n) => {
                let cu = n.s.count_u.max(2);
                let cv = n.s.count_v.max(2);
                let nu = ((cu - 1) * 4).clamp(4, 48);
                let nv = ((cv - 1) * 4).clamp(4, 48);
                for i in 1..nu {
                    for j in 1..nv {
                        out.push([
                            u0 + (u1 - u0) * i as f64 / nu as f64,
                            v0 + (v1 - v0) * j as f64 / nv as f64,
                        ]);
                    }
                }
                out.truncate(cap);
            }
        }
        out
    }
}

/// Rows of points over a box: row spacing `dv`, point spacing along the row
/// from `du_at(v)`, alternate rows staggered half a step. If that would be more
/// than `cap` points, both spacings are widened until it is not.
fn rows(out: &mut Vec<P2>, bbox: [f64; 4], dv: f64, du_at: impl Fn(f64) -> f64, cap: usize) {
    let [u0, u1, v0, v1] = bbox;
    if cap == 0
        || dv.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
        || !(u1 - u0).is_finite()
        || !(v1 - v0).is_finite()
        || u1 <= u0
        || v1 <= v0
    {
        return;
    }
    // Point spacing along the row at `v` for multiplier `m`: once widened, never past
    // half the box, so a row keeps at least two points and the estimate stays honest.
    let col = |v: f64, m: f64| -> f64 {
        let du = (du_at(v) * m).max(1e-12);
        if m > 1.0 { du.min(0.5 * (u1 - u0)) } else { du }
    };
    // Estimated count at spacing multiplier `m`, from up to 64 sample rows.
    let estimate = |m: f64| -> f64 {
        let nrows = ((v1 - v0) / (dv * m)).ceil().clamp(1.0, 1e9);
        let k = nrows.min(64.0) as usize;
        let mut total = 0.0;
        for i in 0..k {
            let v = v0 + (i as f64 + 0.5) * (v1 - v0) / k as f64;
            total += (u1 - u0) / col(v, m) + 1.0;
        }
        total / k as f64 * nrows
    };
    let mut m = 1.0;
    let mut est = estimate(m);
    let mut tries = 0;
    while est > cap as f64 {
        m *= (est / cap as f64).sqrt().max(1.1);
        est = estimate(m);
        tries += 1;
        if tries > 200 {
            return;
        }
    }
    let nrows = ((v1 - v0) / (dv * m)).ceil().max(1.0) as usize;
    for j in 0..nrows {
        let v = v0 + (j as f64 + 0.5) * (v1 - v0) / nrows as f64;
        let du = col(v, m);
        let stagger = (j % 2) as f64 * 0.5;
        let k0 = ((u0 / du) - stagger).floor() as i64;
        let k1 = ((u1 / du) - stagger).ceil() as i64;
        for k in k0..=k1 {
            let u = (k as f64 + stagger) * du;
            if u > u0 && u < u1 {
                if out.len() >= cap {
                    return;
                }
                out.push([u, v]);
            }
        }
    }
}

// ------------------------------------------------------------------------------------------------
// Sphere and cone preparation: the parts of the frame the B-rep does not carry
// ------------------------------------------------------------------------------------------------

fn planar_normal(pts: &[P3]) -> Option<P3> {
    if pts.len() < 3 {
        return None;
    }
    let c = scl(
        pts.iter().fold([0.0; 3], |a, p| add(a, *p)),
        1.0 / pts.len() as f64,
    );
    let mut n = [0.0; 3];
    for i in 0..pts.len() {
        n = add(n, cross(sub(pts[i], c), sub(pts[(i + 1) % pts.len()], c)));
    }
    if len(n) < 1e-12 {
        return None;
    }
    let n = unit(n);
    let size = pts.iter().map(|p| dist(*p, c)).fold(0.0, f64::max);
    let flat = pts
        .iter()
        .map(|p| dot(sub(*p, c), n).abs())
        .fold(0.0, f64::max);
    (flat <= 1e-7 * size.max(1e-12)).then_some(n)
}

fn prepare(def: &SurfDef, loops: &[&[P3]], budget: &Budget) -> Result<Geo, String> {
    Ok(match def {
        SurfDef::Invalid(why) => return Err(why.clone()),
        SurfDef::Plane { o, n } => Geo::Plane(Frame::new(*o, *n)),
        SurfDef::Cylinder { o, a, r } => Geo::Cylinder(Frame::new(*o, *a), *r),
        SurfDef::Torus { c, a, big, small } => Geo::Torus(Frame::new(*c, *a), *big, *small),
        SurfDef::Nurbs(s) => Geo::Nurbs(Box::new(NurbsGeo::new(s.clone(), budget.clone()))),
        SurfDef::Sphere { c, r } => {
            // A loop lying in one plane is a circle on the sphere. Make it a
            // line of latitude: the poles then fall on the axis through it.
            let axis = loops
                .iter()
                .find_map(|l| planar_normal(l))
                .unwrap_or_else(|| {
                    let mut s = [0.0; 3];
                    let mut n = 0usize;
                    for l in loops {
                        for p in *l {
                            s = add(s, unit(sub(*p, *c)));
                            n += 1;
                        }
                    }
                    if n > 0 && len(s) > 0.05 * n as f64 {
                        scl(unit(s), -1.0)
                    } else {
                        [0.0, 0.0, 1.0]
                    }
                });
            Geo::Sphere(Frame::new(*c, axis), *r)
        }
        SurfDef::Cone { apex, a, half } => {
            let t = half.tan().abs().max(1e-9);
            let pts: Vec<P3> = loops.iter().flat_map(|l| l.iter().copied()).collect();
            // v = height from the apex: rho = v * t on the nappe the face is on.
            // Estimate the apex height H from each point under both hypotheses.
            let est = |sign: f64| -> Vec<f64> {
                pts.iter()
                    .map(|p| {
                        let d = sub(*p, *apex);
                        let h = dot(d, *a);
                        let rho = len(sub(d, scl(*a, h)));
                        h - sign * rho / t
                    })
                    .collect()
            };
            let spread = |v: &[f64]| {
                let (lo, hi) = v
                    .iter()
                    .fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(*x), h.max(*x)));
                if v.is_empty() { f64::MAX } else { hi - lo }
            };
            let plus = est(1.0);
            let minus = est(-1.0);
            let opens_along = pts.is_empty() || spread(&plus) <= spread(&minus);
            let chosen = if opens_along { &plus } else { &minus };
            let h_apex = if chosen.is_empty() {
                0.0
            } else {
                chosen.iter().sum::<f64>() / chosen.len() as f64
            };
            let o = add(*apex, scl(*a, h_apex));
            let axis = if opens_along { *a } else { scl(*a, -1.0) };
            Geo::Cone(Frame::new(o, axis), t)
        }
    })
}

// ------------------------------------------------------------------------------------------------
// Loops in parameter space
// ------------------------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug)]
struct Rv {
    u: f64,
    v: f64,
    pos: P3,
}

struct LoopMap {
    ring: Vec<Rv>,
    wu: i32,
    wv: i32,
}

impl LoopMap {
    fn uv(&self) -> Vec<P2> {
        self.ring.iter().map(|r| [r.u, r.v]).collect()
    }
    fn closed(&self) -> bool {
        self.wu == 0 && self.wv == 0
    }
    fn area(&self) -> f64 {
        signed_area(&self.uv())
    }
    fn mean_v(&self) -> f64 {
        self.ring.iter().map(|r| r.v).sum::<f64>() / self.ring.len().max(1) as f64
    }
}

fn map_loop(geo: &Geo, pts: &[P3], scale: f64) -> Result<LoopMap, String> {
    let n = pts.len();
    if n < 2 {
        return Err("a loop has fewer than two points".into());
    }
    let raw: Vec<(f64, f64, Option<i8>)> = pts
        .iter()
        .map(|p| {
            let (u, v) = geo.to_uv(*p);
            (u, v, geo.pole(*p, scale))
        })
        .collect();
    let first = raw
        .iter()
        .position(|r| r.2.is_none())
        .ok_or("a loop lies entirely on a pole")?;
    let mut ring: Vec<Rv> = Vec::with_capacity(n + 4);
    let mut last_u: Option<f64> = None;
    let mut last_v: Option<f64> = None;
    let mut k = 0;
    while k < n {
        let idx = (first + k) % n;
        let (u, v, pole) = raw[idx];
        match pole {
            None => {
                let mut uu = u;
                let mut vv = v;
                if let (Some(per), Some(prev)) = (geo.period_u(), last_u) {
                    uu = wrap_near(u, prev, per);
                }
                if let (Some(per), Some(prev)) = (geo.period_v(), last_v) {
                    vv = wrap_near(v, prev, per);
                }
                ring.push(Rv {
                    u: uu,
                    v: vv,
                    pos: pts[idx],
                });
                last_u = Some(uu);
                last_v = Some(vv);
                k += 1;
            }
            Some(sign) => {
                let mut j = k;
                while j < n && raw[(first + j) % n].2.is_some() {
                    j += 1;
                }
                let next = (first + j) % n;
                let u_prev = last_u.unwrap_or(0.0);
                let mut un = wrap_near(raw[next].0, u_prev, TAU);
                match sign {
                    1 => {
                        while un > u_prev + 1e-9 {
                            un -= TAU;
                        }
                        while un <= u_prev - TAU + 1e-9 {
                            un += TAU;
                        }
                    }
                    -1 => {
                        while un < u_prev - 1e-9 {
                            un += TAU;
                        }
                        while un >= u_prev + TAU - 1e-9 {
                            un -= TAU;
                        }
                    }
                    _ => {}
                }
                let vp = if sign >= 0 && matches!(geo, Geo::Sphere(..)) {
                    PI / 2.0
                } else if matches!(geo, Geo::Sphere(..)) {
                    -PI / 2.0
                } else {
                    0.0
                };
                let pp = pts[(first + k) % n];
                ring.push(Rv {
                    u: u_prev,
                    v: vp,
                    pos: pp,
                });
                ring.push(Rv {
                    u: un,
                    v: vp,
                    pos: pp,
                });
                last_u = Some(un);
                k = j;
            }
        }
    }
    let (f, l) = (ring[0], ring[ring.len() - 1]);
    let wu = if geo.period_u().is_some() {
        ((l.u - f.u) / TAU).round() as i32
    } else {
        0
    };
    let wv = if geo.period_v().is_some() {
        ((l.v - f.v) / TAU).round() as i32
    } else {
        0
    };
    Ok(LoopMap { ring, wu, wv })
}

fn dedupe(ring: &mut Vec<Rv>) {
    ring.dedup_by(|a, b| (a.u - b.u).abs() < 1e-13 && (a.v - b.v).abs() < 1e-13);
    while ring.len() > 1 {
        let (f, l) = (ring[0], ring[ring.len() - 1]);
        if (f.u - l.u).abs() < 1e-13 && (f.v - l.v).abs() < 1e-13 {
            ring.pop();
        } else {
            break;
        }
    }
}

/// A wrapped loop re-cut at its own sample nearest the seam position `u0`. The cut is
/// always at an existing vertex of the loop, never inside a segment: a point invented
/// mid-segment would sit on the true surface but not on the neighbouring face's
/// polyline for the same edge, leaving a crack in the welded mesh. Each loop is
/// therefore cut at its own `u`, and the seam between two loops is a slanted line.
///
/// The result spans `c .. c + 2*pi` (winding +1, ascending) or `c + 2*pi .. c`
/// (winding -1, descending), `c` within a half turn of `u0`, with the cut vertex
/// repeated at both ends.
/// How many times the loop, taken once round from vertex `start`, meets the vertical
/// lines `u = ring[start].u + k * 2*pi`. A loop that stays on one side of its cut meets
/// them exactly once (at the end); more means it overhangs the cut.
fn seam_crossings(l: &LoopMap, start: usize) -> i64 {
    let n = l.ring.len();
    let w = l.wu as f64;
    let c = l.ring[start].u;
    let t = |i: usize| -> f64 {
        let u = l.ring[i % n].u + TAU * w * (i / n) as f64;
        let t = (u - c) / TAU;
        if (t - t.round()).abs() < 1e-9 {
            t.round()
        } else {
            t
        }
    };
    (0..n)
        .map(|i| (t(start + i + 1).floor() - t(start + i).floor()).abs() as i64)
        .sum()
}

fn reseam(l: &LoopMap, u0: f64) -> Vec<Rv> {
    let n = l.ring.len();
    let w = l.wu as f64;
    let at = |i: usize| -> Rv {
        let k = (i / n) as f64;
        let r = l.ring[i % n];
        Rv {
            u: r.u + TAU * w * k,
            ..r
        }
    };
    let circ = |u: f64| -> f64 {
        let d = (u - u0).rem_euclid(TAU);
        d.min(TAU - d)
    };
    // Candidate cut vertices, nearest the seam position first. A cut is only good where
    // the vertical line through it meets the loop nowhere else: a lobe that overhangs
    // the cut would otherwise cross the seam sides and make the region self-intersect.
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|a, b| circ(l.ring[*a].u).total_cmp(&circ(l.ring[*b].u)));
    let tries = (2_000_000 / n.max(1)).clamp(1, 64);
    let start = order
        .iter()
        .take(tries)
        .copied()
        .find(|i| seam_crossings(l, *i) == 1)
        .unwrap_or(order[0]);
    let first = at(start);
    // Whole turns so the seam lies in [u0 - pi, u0 + pi); descending loops start a turn up.
    let c = u0 + (first.u - u0 + PI).rem_euclid(TAU) - PI;
    let target = if l.wu > 0 { c } else { c + TAU };
    let shift = target - first.u;
    let mut out: Vec<Rv> = (0..=n)
        .map(|j| {
            let r = at(start + j);
            Rv {
                u: r.u + shift,
                ..r
            }
        })
        .collect();
    out.dedup_by(|a, b| (a.u - b.u).abs() < 1e-9 && (a.v - b.v).abs() < 1e-9);
    out
}

struct Component {
    outer: Vec<Rv>,
    holes: Vec<Vec<Rv>>,
}

fn pole_line(pos: P3, v: f64, from: f64, to: f64, step: f64) -> Vec<Rv> {
    let n = ((to - from).abs() / step).ceil().max(1.0) as usize;
    (0..=n)
        .map(|i| Rv {
            u: from + (to - from) * i as f64 / n as f64,
            v,
            pos,
        })
        .collect()
}

/// Interior points of a seam line from `lo` to `hi` (a meridian, on a sphere), so the
/// seam's chord deviation stays inside tolerance. Returned as `(u, v, position)` from
/// `lo` towards `hi`. The two copies of a seam (one a turn to the side of the other)
/// must agree on position bit for bit, so both use this one list, positions evaluated
/// at the unshifted `u`.
fn seam_between(geo: &Geo, lo: &Rv, hi: &Rv, step: f64) -> Vec<(f64, f64, P3)> {
    if !matches!(geo, Geo::Sphere(..)) {
        return Vec::new();
    }
    let n = ((hi.v - lo.v).abs() / step).ceil().clamp(1.0, 4096.0) as usize;
    (1..n)
        .map(|i| {
            let t = i as f64 / n as f64;
            let u = lo.u + (hi.u - lo.u) * t;
            let v = lo.v + (hi.v - lo.v) * t;
            (u, v, geo.eval(u, v))
        })
        .collect()
}

/// The seam copy a turn to the right, running up from `lo` to `hi`.
fn seam_up(pts: &[(f64, f64, P3)]) -> impl Iterator<Item = Rv> + '_ {
    pts.iter().map(|&(u, v, pos)| Rv { u: u + TAU, v, pos })
}

/// The seam copy on the left, running down from `hi` to `lo`.
fn seam_down(pts: &[(f64, f64, P3)]) -> impl Iterator<Item = Rv> + '_ {
    pts.iter().rev().map(|&(u, v, pos)| Rv { u, v, pos })
}

/// Assemble loops, already oriented with the face on their left, into regions.
fn assemble(geo: &Geo, maps: &[LoopMap], step: f64) -> Result<Vec<Component>, String> {
    if maps.iter().any(|m| m.wv != 0 || m.wu.abs() > 1) {
        return Err("a loop winds more than once, or round the tube of a torus".into());
    }
    let closed: Vec<&LoopMap> = maps.iter().filter(|m| m.closed()).collect();
    let mut wrapped: Vec<&LoopMap> = maps.iter().filter(|m| m.wu != 0).collect();
    let mut outers: Vec<Vec<Rv>> = Vec::new();
    let mut holes: Vec<Vec<Rv>> = Vec::new();
    for m in &closed {
        if m.area() >= 0.0 {
            outers.push(m.ring.clone());
        } else {
            holes.push(m.ring.clone());
        }
    }

    if wrapped.is_empty() {
        if outers.is_empty() {
            // The region is the whole surface minus the holes: only a sphere is bounded.
            let (Some(lo), Some(hi)) = (geo.pole_low(), geo.pole_high()) else {
                return Err("every loop is a hole and the surface is unbounded".into());
            };
            let u0 = seam_in_gap(&holes);
            let right = u0 + TAU;
            let nv = (PI / step).ceil().max(2.0) as usize;
            let side: Vec<(f64, P3)> = (0..=nv)
                .map(|i| {
                    let v = lo + (hi - lo) * i as f64 / nv as f64;
                    (v, geo.eval(u0, v))
                })
                .collect();
            let mut ring = pole_line(geo.pole_pos(false), lo, u0, right, step);
            for (v, p) in side.iter().skip(1).take(nv - 1) {
                ring.push(Rv {
                    u: right,
                    v: *v,
                    pos: *p,
                });
            }
            let mut top = pole_line(geo.pole_pos(true), hi, right, u0, step);
            ring.append(&mut top);
            for (v, p) in side.iter().rev().skip(1).take(nv - 1) {
                ring.push(Rv {
                    u: u0,
                    v: *v,
                    pos: *p,
                });
            }
            let mut comp = Component {
                outer: ring,
                holes: Vec::new(),
            };
            for h in holes {
                comp.holes.push(shift_into(h, u0));
            }
            return Ok(vec![comp]);
        }
        let mut comps: Vec<Component> = outers
            .into_iter()
            .map(|o| Component {
                outer: o,
                holes: Vec::new(),
            })
            .collect();
        for h in holes {
            place_hole(geo, &mut comps, h)?;
        }
        return Ok(comps);
    }

    // Wrapped loops: strips between consecutive loops, or out to a pole.
    if !outers.is_empty() {
        return Err("a closed outer loop alongside loops that wrap the surface".into());
    }
    wrapped.sort_by(|a, b| a.mean_v().total_cmp(&b.mean_v()));
    let u0 = if holes.is_empty() {
        wrapped[0].ring[0].u
    } else {
        seam_in_gap(&holes)
    };
    let mut comps: Vec<Component> = Vec::new();
    let mut i = 0;
    while i < wrapped.len() {
        let l = wrapped[i];
        if l.wu > 0 {
            let a = reseam(l, u0);
            let (a_first, a_last) = (a[0], a[a.len() - 1]);
            if i + 1 < wrapped.len() && wrapped[i + 1].wu < 0 {
                let b = reseam(wrapped[i + 1], u0);
                let (b_first, b_last) = (b[0], b[b.len() - 1]);
                let seam = seam_between(geo, &a_first, &b_last, step);
                let mut ring = a;
                ring.extend(seam_up(&seam));
                ring.extend(b);
                ring.extend(seam_down(&seam));
                debug_assert!((b_first.u - b_last.u - TAU).abs() < 1e-6 && a_last.u > a_first.u);
                comps.push(Component {
                    outer: ring,
                    holes: Vec::new(),
                });
                i += 2;
            } else {
                let hi = geo
                    .pole_high()
                    .ok_or("a loop wraps the surface with nothing above it")?;
                let top = Rv {
                    u: a_first.u,
                    v: hi,
                    pos: geo.pole_pos(true),
                };
                let seam = seam_between(geo, &a_first, &top, step);
                let mut ring = a;
                ring.extend(seam_up(&seam));
                ring.extend(pole_line(top.pos, hi, a_first.u + TAU, a_first.u, step));
                ring.extend(seam_down(&seam));
                comps.push(Component {
                    outer: ring,
                    holes: Vec::new(),
                });
                i += 1;
            }
        } else {
            let lo = geo
                .pole_low()
                .ok_or("a loop wraps the surface with nothing below it")?;
            let b = reseam(l, u0);
            let b_last = b[b.len() - 1];
            let bottom = Rv {
                u: b_last.u,
                v: lo,
                pos: geo.pole_pos(false),
            };
            let seam = seam_between(geo, &bottom, &b_last, step);
            let mut ring = pole_line(bottom.pos, lo, b_last.u, b_last.u + TAU, step);
            ring.extend(seam_up(&seam));
            ring.extend(b);
            ring.extend(seam_down(&seam));
            comps.push(Component {
                outer: ring,
                holes: Vec::new(),
            });
            i += 1;
        }
    }
    for h in holes {
        place_hole(geo, &mut comps, shift_into(h, u0))?;
    }
    Ok(comps)
}

/// A seam position in the widest empty stretch of `u` among the rings.
fn seam_in_gap(rings: &[Vec<Rv>]) -> f64 {
    let mut us: Vec<f64> = rings
        .iter()
        .flat_map(|r| r.iter().map(|p| p.u.rem_euclid(TAU)))
        .collect();
    if us.is_empty() {
        return -PI;
    }
    us.sort_by(f64::total_cmp);
    let mut best = (0.0, -PI);
    for i in 0..us.len() {
        let a = us[i];
        let b = if i + 1 < us.len() {
            us[i + 1]
        } else {
            us[0] + TAU
        };
        if b - a > best.0 {
            best = (b - a, 0.5 * (a + b));
        }
    }
    best.1
}

/// Shift a ring by whole turns so its mean lies in `(u0, u0 + 2*pi)`.
fn shift_into(mut ring: Vec<Rv>, u0: f64) -> Vec<Rv> {
    let mean = ring.iter().map(|r| r.u).sum::<f64>() / ring.len().max(1) as f64;
    let k = ((mean - u0) / TAU).floor();
    for r in &mut ring {
        r.u -= k * TAU;
    }
    ring
}

/// Whether `p` lies within `tol` of the polygon's boundary.
fn on_boundary(poly: &[P2], p: P2, tol: f64) -> bool {
    (0..poly.len())
        .any(|i| seg_dist_scaled(poly[i], poly[(i + 1) % poly.len()], p, [1.0, 1.0]) <= tol)
}

/// Put a hole in the innermost outer boundary that contains it (the smallest, when
/// islands are nested inside holes). A hole may touch its outer boundary at a point
/// or along a stretch; it only has to have no vertex strictly outside.
fn place_hole(geo: &Geo, comps: &mut [Component], hole: Vec<Rv>) -> Result<(), String> {
    let per = geo.period_u();
    let shifts: &[f64] = if per.is_some() {
        &[0.0, 1.0, -1.0]
    } else {
        &[0.0]
    };
    let mut best: Option<(f64, usize, Vec<Rv>)> = None;
    for (ci, c) in comps.iter().enumerate() {
        let poly: Vec<P2> = c.outer.iter().map(|r| [r.u, r.v]).collect();
        let area = signed_area(&poly).abs();
        if best.as_ref().is_some_and(|b| b.0 <= area) {
            continue;
        }
        let tol = 1e-9 * (1.0 + area.sqrt());
        for s in shifts {
            let shifted: Vec<Rv> = hole
                .iter()
                .map(|r| Rv {
                    u: r.u + s * TAU,
                    ..*r
                })
                .collect();
            let mut strictly_inside = 0usize;
            let mut outside = false;
            for r in &shifted {
                let q = [r.u, r.v];
                if point_in_polygon(&poly, q) {
                    strictly_inside += 1;
                } else if !on_boundary(&poly, q, tol) {
                    outside = true;
                    break;
                }
            }
            if !outside && strictly_inside > 0 {
                best = Some((area, ci, shifted));
                break;
            }
        }
    }
    match best {
        Some((_, ci, shifted)) => {
            comps[ci].holes.push(shifted);
            Ok(())
        }
        None => Err("a hole lies outside every outer boundary".into()),
    }
}

// ------------------------------------------------------------------------------------------------
// Triangulation
// ------------------------------------------------------------------------------------------------

struct Soup<'a> {
    geo: &'a Geo,
    uv: Vec<P2>,
    pos: Vec<P3>,
    tris: Vec<[u32; 3]>,
    alive: Vec<bool>,
    edges: HashMap<(u32, u32), u32>,
    fixed: HashSet<(u32, u32)>,
    /// The face's remaining work allowance.
    work: &'a Cell<u64>,
    /// A triangle near the last insertion, where the next point location starts.
    hint: usize,
}

fn key(a: u32, b: u32) -> (u32, u32) {
    if a < b { (a, b) } else { (b, a) }
}

fn seg_cross(a: P2, b: P2, c: P2, d: P2) -> bool {
    let d1 = orient(a, b, c);
    let d2 = orient(a, b, d);
    let d3 = orient(c, d, a);
    let d4 = orient(c, d, b);
    ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
}

/// Whether `q` lies on the segment `a-b`, not at its ends (`len2` is its squared length).
fn on_open_segment(a: P2, b: P2, q: P2, len2: f64) -> bool {
    let t = ((q[0] - a[0]) * (b[0] - a[0]) + (q[1] - a[1]) * (b[1] - a[1])) / len2;
    if !(1e-9..1.0 - 1e-9).contains(&t) {
        return false;
    }
    let foot = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
    dist2(foot, q) <= 1e-18 * (1.0 + len2)
}

/// Merge each hole into the outer ring through a bridge to a visible vertex.
/// Fails when a hole sees no vertex of the ring (the polygon would otherwise cross
/// itself) or when the work allowance runs out.
fn bridge(
    outer: Vec<u32>,
    holes: Vec<Vec<u32>>,
    uv: &[P2],
    work: &Cell<u64>,
) -> Result<Vec<u32>, String> {
    let mut poly = outer;
    // Rightmost hole first, so earlier bridges do not block later ones.
    let right = |h: &Vec<u32>| {
        h.iter()
            .map(|i| uv[*i as usize][0])
            .fold(f64::MIN, f64::max)
    };
    let mut keyed: Vec<(f64, Vec<u32>)> = holes.into_iter().map(|h| (right(&h), h)).collect();
    keyed.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut pending: Vec<Vec<u32>> = keyed.into_iter().map(|k| k.1).collect();
    while !pending.is_empty() {
        let hole = pending.remove(0);
        let total = poly.len() + hole.len() + pending.iter().map(Vec::len).sum::<usize>();
        if !spend(work, 8 * total as u64) {
            return Err("too many holes to bridge within the work allowance".into());
        }
        // A hole that touches the ring at a vertex is joined there by a bridge of zero
        // length, which keeps the merged ring from pinching with a long sliver.
        let pinch = hole.iter().enumerate().find_map(|(hi, hv)| {
            poly.iter()
                .position(|pv| dist2(uv[*pv as usize], uv[*hv as usize]) < 1e-24)
                .map(|c| (hi, c))
        });
        if let Some((hi, c)) = pinch {
            let mut merged: Vec<u32> = Vec::with_capacity(poly.len() + hole.len() + 2);
            merged.extend_from_slice(&poly[..=c]);
            for k in 0..=hole.len() {
                merged.push(hole[(hi + k) % hole.len()]);
            }
            merged.extend_from_slice(&poly[c..]);
            poly = merged;
            continue;
        }
        // Hole vertex nearest the polygon in +u: the rightmost one.
        let (hi, _) = hole
            .iter()
            .enumerate()
            .max_by(|a, b| uv[*a.1 as usize][0].total_cmp(&uv[*b.1 as usize][0]))
            .ok_or("an empty hole")?;
        let m = hole[hi];
        let mp = uv[m as usize];
        let mut cand: Vec<usize> = (0..poly.len()).collect();
        cand.sort_by(|a, b| {
            let da = dist2(uv[poly[*a] as usize], mp);
            let db = dist2(uv[poly[*b] as usize], mp);
            da.total_cmp(&db)
        });
        let edges_of = |ring: &[u32], out: &mut Vec<(P2, P2)>| {
            for i in 0..ring.len() {
                out.push((
                    uv[ring[i] as usize],
                    uv[ring[(i + 1) % ring.len()] as usize],
                ));
            }
        };
        let mut segs: Vec<(P2, P2)> = Vec::new();
        edges_of(&poly, &mut segs);
        edges_of(&hole, &mut segs);
        for h in &pending {
            edges_of(h, &mut segs);
        }
        let all_rings: Vec<Vec<P2>> = {
            let mut r = vec![poly.iter().map(|i| uv[*i as usize]).collect::<Vec<_>>()];
            r.push(hole.iter().map(|i| uv[*i as usize]).collect());
            for h in &pending {
                r.push(h.iter().map(|i| uv[*i as usize]).collect());
            }
            r
        };
        let mut chosen = None;
        for c in cand {
            let vp = uv[poly[c] as usize];
            if dist2(vp, mp) < 1e-300 {
                continue;
            }
            // A vertex sitting exactly where a hole vertex does (a hole touching the
            // outer boundary) would make the merged ring touch itself.
            if hole.iter().any(|h| dist2(uv[*h as usize], vp) < 1e-24)
                || pending
                    .iter()
                    .flatten()
                    .any(|h| dist2(uv[*h as usize], vp) < 1e-24)
            {
                continue;
            }
            if !spend(work, segs.len() as u64) {
                return Err("too many holes to bridge within the work allowance".into());
            }
            let len2 = dist2(mp, vp);
            let blocked = segs.iter().any(|(a, b)| {
                seg_cross(mp, vp, *a, *b)
                    || [a, b].iter().any(|q| on_open_segment(mp, vp, **q, len2))
            });
            if blocked {
                continue;
            }
            let mid = [(mp[0] + vp[0]) * 0.5, (mp[1] + vp[1]) * 0.5];
            let inside = all_rings
                .iter()
                .filter(|r| point_in_polygon(r, mid))
                .count();
            if inside % 2 == 1 {
                chosen = Some(c);
                break;
            }
        }
        let Some(c) = chosen else {
            return Err("a hole could not be joined to the outer boundary".into());
        };
        // poly[..=c], hole starting at m going round and back to m, poly[c..]
        let mut merged: Vec<u32> = Vec::with_capacity(poly.len() + hole.len() + 2);
        merged.extend_from_slice(&poly[..=c]);
        for k in 0..=hole.len() {
            merged.push(hole[(hi + k) % hole.len()]);
        }
        merged.extend_from_slice(&poly[c..]);
        poly = merged;
    }
    // Zero-length bridges leave neighbouring entries at the same point: keep one.
    poly.dedup_by(|a, b| dist2(uv[*a as usize], uv[*b as usize]) < 1e-24);
    while poly.len() > 1 && dist2(uv[poly[0] as usize], uv[poly[poly.len() - 1] as usize]) < 1e-24 {
        poly.pop();
    }
    Ok(poly)
}

fn dist2(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)
}

fn point_in_tri(a: P2, b: P2, c: P2, p: P2, eps: f64) -> bool {
    orient(a, b, p) >= -eps && orient(b, c, p) >= -eps && orient(c, a, p) >= -eps
}

/// Ear clipping of a counter-clockwise ring that may repeat vertices (bridges).
/// `None` when the work allowance runs out.
///
/// Only reflex vertices can lie inside an ear of a simple polygon, so only those are
/// tested; for a convex-ish ring the whole clip is linear.
fn ear_clip(ring: &[u32], uv: &[P2], eps: f64, work: &Cell<u64>) -> Option<Vec<[u32; 3]>> {
    let m = ring.len();
    let mut out = Vec::with_capacity(m);
    if m < 3 {
        return Some(out);
    }
    let mut prev: Vec<usize> = (0..m).map(|i| (i + m - 1) % m).collect();
    let mut next: Vec<usize> = (0..m).map(|i| (i + 1) % m).collect();
    let mut remaining = m;
    let mut cur = 0usize;
    let p = |i: usize| uv[ring[i] as usize];
    let mut gone = vec![false; m];
    let mut reflex_flag: Vec<bool> = (0..m)
        .map(|i| orient(p(prev[i]), p(i), p(next[i])) <= 0.0)
        .collect();
    let mut reflex: Vec<usize> = (0..m).filter(|i| reflex_flag[*i]).collect();
    let mut stale = 0usize;
    let mut stall = 0usize;
    while remaining > 3 {
        let (a, b) = (prev[cur], next[cur]);
        let (pa, pb, pc) = (p(a), p(cur), p(b));
        let mut ear = orient(pa, pb, pc) > eps;
        if ear {
            if !spend(work, reflex.len() as u64 + 4) {
                return None;
            }
            // No reflex vertex may lie inside the candidate ear.
            for &w in &reflex {
                if gone[w] || !reflex_flag[w] || w == a || w == cur || w == b {
                    continue;
                }
                let q = p(w);
                let coincident = q == pa || q == pb || q == pc;
                if !coincident && point_in_tri(pa, pb, pc, q, 0.0) {
                    ear = false;
                    break;
                }
            }
        }
        if ear {
            out.push([ring[a], ring[cur], ring[b]]);
            gone[cur] = true;
            if reflex_flag[cur] {
                reflex_flag[cur] = false;
                stale += 1;
            }
            next[a] = b;
            prev[b] = a;
            remaining -= 1;
            for x in [a, b] {
                if reflex_flag[x] && orient(p(prev[x]), p(x), p(next[x])) > 0.0 {
                    reflex_flag[x] = false;
                    stale += 1;
                }
            }
            if stale * 2 > reflex.len() {
                reflex.retain(|w| reflex_flag[*w] && !gone[*w]);
                stale = 0;
            }
            cur = b;
            stall = 0;
        } else {
            cur = next[cur];
            stall += 1;
            if stall > remaining {
                // No proper ear: the ring is degenerate or self-touching. Cut off the
                // most convex corner so the loop terminates, and carry on.
                if !spend(work, remaining as u64 + 4) {
                    return None;
                }
                let mut best = cur;
                let mut bv = f64::MIN;
                let mut w = cur;
                for _ in 0..remaining {
                    let o = orient(p(prev[w]), p(w), p(next[w]));
                    if o > bv {
                        bv = o;
                        best = w;
                    }
                    w = next[w];
                }
                let (a, b) = (prev[best], next[best]);
                if bv > 0.0 {
                    out.push([ring[a], ring[best], ring[b]]);
                }
                gone[best] = true;
                reflex_flag[best] = false;
                next[a] = b;
                prev[b] = a;
                remaining -= 1;
                for x in [a, b] {
                    let r = orient(p(prev[x]), p(x), p(next[x])) <= 0.0;
                    if r && !reflex_flag[x] {
                        reflex.push(x);
                    }
                    reflex_flag[x] = r;
                }
                cur = b;
                stall = 0;
            }
        }
    }
    let (a, b, c) = (cur, next[cur], next[next[cur]]);
    if orient(p(a), p(b), p(c)) > 0.0 {
        out.push([ring[a], ring[b], ring[c]]);
    }
    Some(out)
}

impl Soup<'_> {
    fn rebuild_edges(&mut self) {
        self.edges.clear();
        for (t, tri) in self.tris.iter().enumerate() {
            if !self.alive[t] {
                continue;
            }
            for k in 0..3 {
                self.edges.insert((tri[k], tri[(k + 1) % 3]), t as u32);
            }
        }
    }

    /// The interior angle at `at` between `a` and `b`, measured in the surface's own
    /// metric (parameter space scaled to lengths), which is what Delaunay means on a
    /// surface. Chord triangles in 3-D would disagree with the parameter-space
    /// convexity test and leave long thin triangles stuck.
    fn angle_at(&self, at: u32, a: u32, b: u32, scale: P2) -> f64 {
        let o = self.uv[at as usize];
        let u = [
            (self.uv[a as usize][0] - o[0]) * scale[0],
            (self.uv[a as usize][1] - o[1]) * scale[1],
        ];
        let v = [
            (self.uv[b as usize][0] - o[0]) * scale[0],
            (self.uv[b as usize][1] - o[1]) * scale[1],
        ];
        let c = u[0] * v[1] - u[1] * v[0];
        let d = u[0] * v[0] + u[1] * v[1];
        c.abs().atan2(d)
    }

    /// Flip edge `a-b` if it is locally non-Delaunay on the surface. Returns the
    /// four surrounding edges when it flipped.
    fn try_flip(&mut self, a: u32, b: u32, eps: f64) -> Option<[(u32, u32); 4]> {
        if self.fixed.contains(&key(a, b)) {
            return None;
        }
        let t1 = *self.edges.get(&(a, b))? as usize;
        let t2 = *self.edges.get(&(b, a))? as usize;
        let c = *self.tris[t1].iter().find(|v| **v != a && **v != b)?;
        let d = *self.tris[t2].iter().find(|v| **v != a && **v != b)?;
        let (ua, ub, uc, ud) = (
            self.uv[a as usize],
            self.uv[b as usize],
            self.uv[c as usize],
            self.uv[d as usize],
        );
        if orient(ua, ud, uc) <= eps || orient(ud, ub, uc) <= eps {
            return None;
        }
        let mid = [
            (ua[0] + ub[0] + uc[0] + ud[0]) * 0.25,
            (ua[1] + ub[1] + uc[1] + ud[1]) * 0.25,
        ];
        let scale = self.geo.scale_at(mid[0], mid[1]);
        let sum = self.angle_at(c, a, b, scale) + self.angle_at(d, a, b, scale);
        if sum <= PI + 1e-9 {
            return None;
        }
        for (x, y) in [(a, b), (b, c), (c, a)] {
            self.edges.remove(&(x, y));
        }
        for (x, y) in [(b, a), (a, d), (d, b)] {
            self.edges.remove(&(x, y));
        }
        self.tris[t1] = [a, d, c];
        self.tris[t2] = [d, b, c];
        for (t, tri) in [(t1, self.tris[t1]), (t2, self.tris[t2])] {
            for k in 0..3 {
                self.edges.insert((tri[k], tri[(k + 1) % 3]), t as u32);
            }
        }
        Some([(a, d), (d, b), (b, c), (c, a)])
    }

    fn legalize(&mut self, mut stack: Vec<(u32, u32)>, eps: f64, limit: usize) {
        let mut budget = limit;
        while let Some((a, b)) = stack.pop() {
            if budget == 0 || !spend(self.work, 4) {
                break;
            }
            budget -= 1;
            if let Some(more) = self.try_flip(a, b, eps) {
                stack.extend(more);
            }
        }
    }

    /// The triangle containing `p`, found by walking across edges from the last
    /// insertion. Falls back to a scan (charged to the work allowance) if the walk
    /// cycles or leaves the mesh.
    fn locate(&self, p: P2) -> Option<usize> {
        if self.tris.is_empty() {
            return None;
        }
        let mut t = self.hint.min(self.tris.len() - 1);
        let limit = 2 * self.tris.len() + 16;
        'walk: for _ in 0..limit {
            if !spend(self.work, 1) {
                return None;
            }
            let tri = self.tris[t];
            for k in 0..3 {
                let (a, b) = (tri[k], tri[(k + 1) % 3]);
                if orient(self.uv[a as usize], self.uv[b as usize], p) < 0.0 {
                    t = *self.edges.get(&(b, a))? as usize;
                    continue 'walk;
                }
            }
            return Some(t);
        }
        // The walk did not settle: scan.
        if !spend(self.work, self.tris.len() as u64) {
            return None;
        }
        self.tris.iter().position(|tri| {
            let (a, b, c) = (
                self.uv[tri[0] as usize],
                self.uv[tri[1] as usize],
                self.uv[tri[2] as usize],
            );
            orient(a, b, p) >= 0.0 && orient(b, c, p) >= 0.0 && orient(c, a, p) >= 0.0
        })
    }

    /// Insert a point strictly inside a triangle; false when it is too close to an edge.
    fn insert(&mut self, p: P2, pos: P3, eps: f64) -> bool {
        let Some(t) = self.locate(p) else {
            return false;
        };
        let _ = eps;
        let tri = self.tris[t];
        let (a, b, c) = (
            self.uv[tri[0] as usize],
            self.uv[tri[1] as usize],
            self.uv[tri[2] as usize],
        );
        let area = orient(a, b, c);
        if area <= 0.0 {
            return false;
        }
        let margin = 1e-3 * area;
        if !(orient(a, b, p) > margin && orient(b, c, p) > margin && orient(c, a, p) > margin) {
            return false;
        }
        let [a, b, c] = tri;
        let d = self.uv.len() as u32;
        self.uv.push(p);
        self.pos.push(pos);
        for (x, y) in [(a, b), (b, c), (c, a)] {
            self.edges.remove(&(x, y));
        }
        self.tris[t] = [a, b, d];
        self.tris.push([b, c, d]);
        self.tris.push([c, a, d]);
        self.alive.push(true);
        self.alive.push(true);
        for ti in [t, self.tris.len() - 2, self.tris.len() - 1] {
            let tri = self.tris[ti];
            for k in 0..3 {
                self.edges.insert((tri[k], tri[(k + 1) % 3]), ti as u32);
            }
        }
        self.hint = t;
        self.legalize(vec![(a, b), (b, c), (c, a)], 0.0, 2000);
        true
    }
}

// ------------------------------------------------------------------------------------------------
// Output
// ------------------------------------------------------------------------------------------------

struct Builder {
    pos: Vec<P3>,
    map: HashMap<[u64; 3], u32>,
    idx: Vec<u32>,
    nrm: Vec<P3>,
    /// The source face of each triangle.
    tri_face: Vec<u32>,
    /// The face the triangles being added belong to.
    current: u32,
    min_area2: f64,
}

impl Builder {
    fn vertex(&mut self, p: P3) -> u32 {
        let k = [
            if p[0] == 0.0 { 0 } else { p[0].to_bits() },
            if p[1] == 0.0 { 0 } else { p[1].to_bits() },
            if p[2] == 0.0 { 0 } else { p[2].to_bits() },
        ];
        if let Some(i) = self.map.get(&k) {
            return *i;
        }
        let i = self.pos.len() as u32;
        self.pos.push(p);
        self.map.insert(k, i);
        i
    }

    /// Where the output stands, to undo a face's partial output with `rollback`.
    fn mark(&self) -> (usize, usize) {
        (self.pos.len(), self.idx.len())
    }

    /// Drop everything added since `mark`: triangles, their normals, and the vertices
    /// that only they used.
    fn rollback(&mut self, mark: (usize, usize)) {
        for p in self.pos.drain(mark.0..) {
            let k = [
                if p[0] == 0.0 { 0 } else { p[0].to_bits() },
                if p[1] == 0.0 { 0 } else { p[1].to_bits() },
                if p[2] == 0.0 { 0 } else { p[2].to_bits() },
            ];
            self.map.remove(&k);
        }
        self.idx.truncate(mark.1);
        self.nrm.truncate(mark.1);
        self.tri_face.truncate(mark.1 / 3);
    }

    fn triangle(&mut self, p: [P3; 3], n: [P3; 3]) {
        let area2 = {
            let c = cross(sub(p[1], p[0]), sub(p[2], p[0]));
            dot(c, c) * 0.25
        };
        if area2 <= self.min_area2 {
            return;
        }
        let ids = [self.vertex(p[0]), self.vertex(p[1]), self.vertex(p[2])];
        if ids[0] == ids[1] || ids[1] == ids[2] || ids[0] == ids[2] {
            return;
        }
        self.idx.extend_from_slice(&ids);
        self.nrm.extend_from_slice(&n);
        self.tri_face.push(self.current);
    }
}

// ------------------------------------------------------------------------------------------------
// The driver
// ------------------------------------------------------------------------------------------------

struct FaceWork {
    index: usize,
    sigma: f64,
    geo: Geo,
    loops: Vec<LoopWork>,
    /// This face's remaining work allowance (see `FACE_WORK`).
    work: Budget,
    /// The source stated which side of each loop the face is on.
    oriented: bool,
}

struct LoopWork {
    uses: Vec<(usize, bool)>,
    pts: Vec<P3>,
    /// `+1` to use the points as listed, `-1` reversed, such that the face is on the left in `(u, v)`.
    s_eff: i8,
    decided: bool,
}

impl Model {
    /// Why edge `e`'s curve was rejected, if it was.
    fn edge_curve_error(&self, e: usize) -> Option<&str> {
        match self.edges.get(e)?.2.and_then(|c| self.curves.get(c)) {
            Some(CurveF::Invalid(why)) => Some(why),
            _ => None,
        }
    }

    fn sample_edge(&self, e: usize, angle: f64, chord: f64) -> Vec<P3> {
        let (s, t, curve) = self.edges[e];
        let (vs, ve) = (self.verts[s], self.verts[t]);
        match curve.and_then(|c| self.curves.get(c)) {
            Some(CurveF::Circle { c, axis, r }) if *r > 0.0 => {
                let e1 = any_perp(*axis);
                let e2 = cross(*axis, e1);
                let ang = |p: P3| {
                    let d = sub(p, *c);
                    dot(d, e2).atan2(dot(d, e1))
                };
                let full = s == t || dist(vs, ve) < 1e-9 * r.max(1e-12);
                let sweep = if full {
                    TAU
                } else {
                    (ang(ve) - ang(vs)).rem_euclid(TAU)
                };
                let step = theta_for(*r, angle, chord);
                let n = ((sweep / step).ceil() as usize).max(if full { 8 } else { 1 });
                let a0 = ang(vs);
                (0..=n)
                    .map(|k| {
                        if k == 0 {
                            vs
                        } else if k == n {
                            ve
                        } else {
                            let th = a0 + sweep * k as f64 / n as f64;
                            add(*c, scl(add(scl(e1, th.cos()), scl(e2, th.sin())), *r))
                        }
                    })
                    .collect()
            }
            Some(CurveF::Poly(poly)) if poly.len() >= 2 => {
                let near = |p: P3| {
                    poly.iter()
                        .enumerate()
                        .min_by(|a, b| dist(*a.1, p).total_cmp(&dist(*b.1, p)))
                        .map(|x| x.0)
                        .unwrap_or(0)
                };
                let (i, j) = (near(vs), near(ve));
                let n = poly.len();
                let size = len(sub(poly[0], poly[n - 1])).max(0.0);
                let reach = poly.iter().fold(0.0f64, |m, q| m.max(dist(*q, poly[0])));
                let closed_curve = size <= 1e-6 * reach.max(1e-300) && n >= 4;
                let closed_edge = dist(vs, ve) <= 1e-9 * reach.max(1e-12);
                let mut pts = vec![vs];
                if closed_curve && closed_edge {
                    // A closed edge on a closed curve goes all the way round, from the
                    // vertex's place on the curve back to it. Choosing the nearer samples
                    // for both ends would collapse it to a chord.
                    let cyc = n - 1;
                    let i = i % cyc;
                    for k in 1..cyc {
                        pts.push(poly[(i + k) % cyc]);
                    }
                } else if i < j {
                    pts.extend(poly[i + 1..j].iter().copied());
                } else if i > j {
                    pts.extend(poly[j + 1..i].iter().rev().copied());
                }
                pts.push(ve);
                pts
            }
            _ => vec![vs, ve],
        }
    }

    fn run(&self, opts: &TessellationOptions) -> (Builder, TessellationReport) {
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for v in &self.verts {
            for k in 0..3 {
                lo[k] = lo[k].min(v[k]);
                hi[k] = hi[k].max(v[k]);
            }
        }
        // Circles can reach beyond every vertex (a full circle has one), so they
        // count towards the model's size.
        for c in &self.curves {
            if let CurveF::Circle { c, r, .. } = c {
                for k in 0..3 {
                    lo[k] = lo[k].min(c[k] - r);
                    hi[k] = hi[k].max(c[k] + r);
                }
            }
        }
        let diag = if lo[0] > hi[0] {
            1.0
        } else {
            len(sub(hi, lo)).max(1e-12)
        };
        let chord = opts
            .absolute_chord
            .unwrap_or(opts.chord_tolerance * diag)
            .max(1e-12 * diag);
        let angle = opts.angle_tolerance.clamp(0.01, 1.5);
        let mut report = TessellationReport {
            faces: self.faces.len(),
            chord,
            angle,
            ..Default::default()
        };
        let mut builder = Builder {
            pos: Vec::new(),
            map: HashMap::new(),
            idx: Vec::new(),
            nrm: Vec::new(),
            tri_face: Vec::new(),
            current: 0,
            min_area2: (1e-9 * diag).powi(4),
        };

        // Each edge is sampled once, so both faces using it get identical points.
        let polys: Vec<Vec<P3>> = (0..self.edges.len())
            .map(|e| {
                let (s, t, _) = self.edges[e];
                if s >= self.verts.len()
                    || t >= self.verts.len()
                    || self.edge_curve_error(e).is_some()
                {
                    Vec::new()
                } else {
                    self.sample_edge(e, angle, chord)
                }
            })
            .collect();

        let mut works: Vec<FaceWork> = Vec::new();
        // Work spent so far over all faces; past `WORK_BUDGET` the rest are skipped.
        let mut spent: u64 = 0;
        let exhausted = "the tessellation work budget is exhausted";
        for (fi, (si, lis, reversed, oriented)) in self.faces.iter().enumerate() {
            if spent > WORK_BUDGET {
                report.skipped.push((fi, exhausted.into()));
                continue;
            }
            let Some(def) = self.surfaces.get(*si) else {
                report.skipped.push((fi, "dangling surface index".into()));
                continue;
            };
            let mut loops = Vec::new();
            let mut bad: Option<String> = None;
            for li in lis {
                let Some(uses) = self.loops.get(*li) else {
                    bad = Some("dangling loop index".into());
                    break;
                };
                let mut pts: Vec<P3> = Vec::new();
                for (e, rev) in uses {
                    let Some(poly) = polys.get(*e).filter(|p| p.len() >= 2) else {
                        bad = Some(match self.edge_curve_error(*e) {
                            Some(why) => format!("an edge's NURBS curve is invalid: {why}"),
                            None => "a loop uses an edge with no geometry".into(),
                        });
                        break;
                    };
                    let it: Box<dyn Iterator<Item = &P3>> = if *rev {
                        Box::new(poly.iter().rev())
                    } else {
                        Box::new(poly.iter())
                    };
                    let n = poly.len();
                    pts.extend(it.take(n - 1).copied());
                }
                if bad.is_some() {
                    break;
                }
                loops.push(LoopWork {
                    uses: uses.clone(),
                    pts,
                    s_eff: 1,
                    decided: false,
                });
            }
            if let Some(b) = bad {
                report.skipped.push((fi, b));
                continue;
            }
            let ring_total: usize = loops.iter().map(|l| l.pts.len()).sum();
            if ring_total > MAX_RING {
                report.skipped.push((
                    fi,
                    format!("{ring_total} boundary points is more than the {MAX_RING} allowed"),
                ));
                continue;
            }
            let work: Budget = Rc::new(Cell::new(FACE_WORK));
            let refs: Vec<&[P3]> = loops.iter().map(|l| l.pts.as_slice()).collect();
            let geo = match prepare(def, &refs, &work) {
                Ok(g) => g,
                Err(e) => {
                    report.skipped.push((fi, e));
                    continue;
                }
            };
            spent += FACE_WORK - work.get();
            works.push(FaceWork {
                index: fi,
                sigma: if *reversed { -1.0 } else { 1.0 },
                geo,
                loops,
                work,
                oriented: *oriented,
            });
        }

        // Direction of every edge as already used by a decided face: +1 start->end.
        let mut edge_dir: Vec<i8> = vec![0; self.edges.len()];
        let mut failed: HashSet<usize> = HashSet::new();

        // Pass 1: faces whose region the loop geometry fixes.
        for (wi, w) in works.iter_mut().enumerate() {
            if !w.geo.geometric() && !w.oriented {
                continue;
            }
            let before = w.work.get();
            let r = if spent > WORK_BUDGET {
                Err(exhausted.to_string())
            } else {
                decide_geometric(w, diag)
            };
            spent += before - w.work.get();
            match r {
                Ok(()) => register(w, &mut edge_dir),
                Err(e) => {
                    report.skipped.push((w.index, e));
                    failed.insert(wi);
                }
            }
        }
        // Pass 2: spheres take their loop direction from the faces beside them.
        let mut pending: Vec<usize> = works
            .iter()
            .enumerate()
            .filter(|(i, w)| !w.geo.geometric() && !w.oriented && !failed.contains(i))
            .map(|(i, _)| i)
            .collect();
        while !pending.is_empty() {
            let mut progressed = false;
            let mut rest = Vec::new();
            for wi in pending {
                let w = &mut works[wi];
                let all = hint_sphere(w, &edge_dir);
                if all {
                    register(w, &mut edge_dir);
                    progressed = true;
                } else {
                    rest.push(wi);
                }
            }
            pending = rest;
            if !progressed && !pending.is_empty() {
                // Nothing left has a neighbour to ask: decide one by the smaller-side rule.
                let wi = pending.remove(0);
                let w = &mut works[wi];
                default_sphere(w, diag);
                register(w, &mut edge_dir);
            }
        }

        // Mesh each face. A face that fails after writing some triangles has them taken
        // back out, so a failure never leaves a half-drawn face behind.
        let mut failures: Vec<usize> = Vec::new();
        for (wi, w) in works.iter().enumerate() {
            if failed.contains(&wi) {
                failures.push(wi);
                continue;
            }
            let mark = builder.mark();
            builder.current = w.index as u32;
            let before = w.work.get();
            let r = if spent > WORK_BUDGET {
                Err(exhausted.to_string())
            } else {
                mesh_face(w, diag, angle, chord, &mut builder).and_then(|()| starved(w))
            };
            spent += before - w.work.get();
            match r {
                Ok(()) => report.meshed += 1,
                Err(e) => {
                    builder.rollback(mark);
                    report.skipped.push((w.index, e));
                    failures.push(wi);
                }
            }
        }
        // A NURBS face that could not be trimmed is better drawn whole than not at all.
        // It is still reported as skipped, with a note that a stand-in was drawn.
        for wi in failures {
            let w = &works[wi];
            let Geo::Nurbs(n) = &w.geo else { continue };
            let mark = builder.mark();
            builder.current = w.index as u32;
            // The face's own allowance may be gone; the stand-in gets a fresh, small one.
            n.budget.set(FACE_WORK / 4);
            n.starved.set(false);
            let r = untrimmed_nurbs(n, w.sigma, angle, &mut builder);
            if r.is_ok() && !n.starved.get() {
                if let Some(e) = report.skipped.iter_mut().find(|e| e.0 == w.index) {
                    e.1.push_str("; drawn untrimmed instead");
                }
            } else {
                builder.rollback(mark);
            }
        }
        (builder, report)
    }
}

/// Draw a NURBS patch whole, as a grid. Evaluations are charged to the patch's
/// allowance; if it runs dry the caller discards the result.
fn untrimmed_nurbs(n: &NurbsGeo, sigma: f64, angle: f64, b: &mut Builder) -> Result<(), String> {
    let (u0, u1, v0, v1) = n.dom;
    let nu = ((n.s.count_u - 1) * 4)
        .clamp(4, 48)
        .max((PI / angle) as usize / 2)
        .min(256);
    let nv = ((n.s.count_v - 1) * 4)
        .clamp(4, 48)
        .max((PI / angle) as usize / 2)
        .min(256);
    let mut pts: Vec<(P3, P3)> = Vec::with_capacity((nu + 1) * (nv + 1));
    for i in 0..=nu {
        for j in 0..=nv {
            let u = u0 + (u1 - u0) * i as f64 / nu as f64;
            let v = v0 + (v1 - v0) * j as f64 / nv as f64;
            let p = n.ev(u, v);
            let nm = scl(n.normal(u, v), sigma);
            if n.starved.get() {
                return Err("work allowance exhausted".into());
            }
            pts.push((p, nm));
        }
    }
    let at = |i: usize, j: usize| pts[i * (nv + 1) + j];
    for i in 0..nu {
        for j in 0..nv {
            let (a, bb, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            for t in [[a, bb, c], [a, c, d]] {
                let p = [t[0].0, t[1].0, t[2].0];
                let nrm = [t[0].1, t[1].1, t[2].1];
                if sigma < 0.0 {
                    b.triangle([p[0], p[2], p[1]], [nrm[0], nrm[2], nrm[1]]);
                } else {
                    b.triangle(p, nrm);
                }
            }
        }
    }
    Ok(())
}

/// A NURBS face whose evaluations were refused for want of allowance has no valid geometry.
fn starved(w: &FaceWork) -> Result<(), String> {
    if let Geo::Nurbs(n) = &w.geo
        && n.starved.get()
    {
        return Err("the work allowance ran out evaluating a NURBS surface".into());
    }
    Ok(())
}

/// Record the direction each edge was traversed in by a decided face.
fn register(w: &FaceWork, edge_dir: &mut [i8]) {
    let mut count: HashMap<usize, usize> = HashMap::new();
    for l in &w.loops {
        for (e, _) in &l.uses {
            *count.entry(*e).or_default() += 1;
        }
    }
    for l in &w.loops {
        // Net traversal with the face on the left of the outward normal.
        let s = (l.s_eff as f64 * w.sigma) as i8;
        for (e, rev) in &l.uses {
            if count[e] != 1 || edge_dir[*e] != 0 {
                continue;
            }
            edge_dir[*e] = s * if *rev { -1 } else { 1 };
        }
    }
}

fn sign(x: f64) -> i8 {
    if x < 0.0 { -1 } else { 1 }
}

/// Refuse NURBS faces the tessellator cannot trim: patches that wrap round on
/// themselves (the seam would need the periodic handling the analytic surfaces get)
/// and loops that do not lie on the surface (the seam of such a patch crossed, or a bad
/// trimming curve).
fn check_nurbs(geo: &Geo) -> Result<(), String> {
    let Geo::Nurbs(n) = geo else { return Ok(()) };
    if n.starved.get() {
        return Err("the work allowance ran out evaluating a NURBS surface".into());
    }
    if n.closed_u || n.closed_v {
        return Err("a closed or periodic NURBS surface cannot be trimmed".into());
    }
    if n.off_surface.get() > 0 {
        return Err("a loop does not lie on its NURBS surface".into());
    }
    Ok(())
}

fn decide_geometric(w: &mut FaceWork, diag: f64) -> Result<(), String> {
    check_nurbs(&w.geo)?;
    if w.oriented {
        // The source stored every loop with the face on its left seen from outside,
        // so only the face's own sense decides how the loop runs in `(u, v)`.
        let s_eff = if w.sigma < 0.0 { -1 } else { 1 };
        for l in &mut w.loops {
            l.s_eff = s_eff;
            l.decided = true;
        }
        return Ok(());
    }
    let maps: Vec<LoopMap> = w
        .loops
        .iter()
        .map(|l| map_loop(&w.geo, &l.pts, diag))
        .collect::<Result<_, _>>()?;
    check_nurbs(&w.geo)?;
    let wrapped: Vec<usize> = (0..maps.len()).filter(|i| maps[*i].wu != 0).collect();
    if maps.iter().any(|m| m.wv != 0 || m.wu.abs() > 1) {
        return Err("a loop winds more than once, or round the tube of a torus".into());
    }
    if wrapped.is_empty() {
        // Nesting by containment: even depth is an outer boundary, odd a hole.
        let polys: Vec<Vec<P2>> = maps.iter().map(|m| m.uv()).collect();
        let areas: Vec<f64> = polys.iter().map(|p| signed_area(p)).collect();
        let periodic = w.geo.period_u().is_some();
        let boxes: Vec<[f64; 4]> = polys
            .iter()
            .map(|p| {
                p.iter()
                    .fold([f64::MAX, f64::MIN, f64::MAX, f64::MIN], |b, q| {
                        [
                            b[0].min(q[0]),
                            b[1].max(q[0]),
                            b[2].min(q[1]),
                            b[3].max(q[1]),
                        ]
                    })
            })
            .collect();
        for i in 0..maps.len() {
            let mut depth = 0;
            for j in 0..maps.len() {
                if i == j || areas[j].abs() <= areas[i].abs() {
                    continue;
                }
                if !spend(&w.work, 2) {
                    return Err("too many loops to nest within the work allowance".into());
                }
                // A point of loop `i` that is not on loop `j` itself: loops may touch.
                let probe = if periodic || {
                    let b = boxes[j];
                    let q = polys[i][0];
                    q[0] >= b[0] && q[0] <= b[1] && q[1] >= b[2] && q[1] <= b[3]
                } {
                    if !spend(&w.work, (polys[j].len() + polys[i].len().min(8)) as u64) {
                        return Err("too many loops to nest within the work allowance".into());
                    }
                    let tol = 1e-9 * (1.0 + areas[j].abs().sqrt());
                    polys[i]
                        .iter()
                        .take(8)
                        .copied()
                        .find(|q| !on_boundary(&polys[j], *q, tol))
                        .unwrap_or(polys[i][0])
                } else {
                    continue;
                };
                if inside_periodic(&w.geo, &polys[j], probe) {
                    depth += 1;
                }
            }
            let want = if depth % 2 == 0 { 1 } else { -1 };
            w.loops[i].s_eff = want * sign(areas[i]);
            w.loops[i].decided = true;
        }
    } else {
        let mut order = wrapped.clone();
        order.sort_by(|a, b| maps[*a].mean_v().total_cmp(&maps[*b].mean_v()));
        for (k, i) in order.iter().enumerate() {
            let want: i8 = if order.len() == 1 {
                match w.geo {
                    // The apex is below: the face is the cone between the loop and the apex.
                    Geo::Cone(..) => -1,
                    _ => return Err("one loop wraps an unbounded surface".into()),
                }
            } else if k % 2 == 0 {
                1
            } else {
                -1
            };
            w.loops[*i].s_eff = want * sign(maps[*i].wu as f64);
            w.loops[*i].decided = true;
        }
        for (i, map) in maps.iter().enumerate() {
            if map.wu == 0 {
                w.loops[i].s_eff = -sign(map.area());
                w.loops[i].decided = true;
            }
        }
    }
    Ok(())
}

fn inside_periodic(geo: &Geo, poly: &[P2], p: P2) -> bool {
    if point_in_polygon(poly, p) {
        return true;
    }
    if geo.period_u().is_some() {
        for s in [-1.0, 1.0] {
            if point_in_polygon(poly, [p[0] + s * TAU, p[1]]) {
                return true;
            }
        }
    }
    false
}

/// Take each sphere loop's direction from the neighbours across shared edges.
/// Returns whether every loop was decided.
fn hint_sphere(w: &mut FaceWork, edge_dir: &[i8]) -> bool {
    let mut count: HashMap<usize, usize> = HashMap::new();
    for l in &w.loops {
        for (e, _) in &l.uses {
            *count.entry(*e).or_default() += 1;
        }
    }
    let mut all = true;
    for l in &mut w.loops {
        let mut vote = 0i32;
        for (e, rev) in &l.uses {
            if count[e] != 1 || edge_dir[*e] == 0 {
                continue;
            }
            // The neighbour went `edge_dir`; this face must go the other way.
            let net = -edge_dir[*e] as i32;
            vote += net * if *rev { -1 } else { 1 };
        }
        if vote != 0 {
            let s = if vote > 0 { 1 } else { -1 };
            l.s_eff = (s as f64 * w.sigma) as i8;
            l.decided = true;
        } else {
            all = false;
        }
    }
    all
}

/// With no neighbour to ask, take the smaller of the two sides of each loop.
fn default_sphere(w: &mut FaceWork, diag: f64) {
    let maps: Vec<Result<LoopMap, String>> = w
        .loops
        .iter()
        .map(|l| map_loop(&w.geo, &l.pts, diag))
        .collect();
    for (l, m) in w.loops.iter_mut().zip(maps) {
        if l.decided {
            continue;
        }
        let Ok(m) = m else { continue };
        l.s_eff = if m.wu != 0 {
            // Face towards the nearer pole.
            if m.mean_v() >= 0.0 {
                sign(m.wu as f64)
            } else {
                -sign(m.wu as f64)
            }
        } else {
            sign(m.area())
        };
        l.decided = true;
    }
}

fn mesh_face(
    w: &FaceWork,
    diag: f64,
    angle: f64,
    chord: f64,
    out: &mut Builder,
) -> Result<(), String> {
    // Orient each loop so the face is on its left in (u, v); if the face is
    // reversed the loops were chosen with the outward normal, which flips (u, v)
    // handedness, hence the `sigma` in `s_eff` bookkeeping above is already in.
    let maps: Vec<LoopMap> = w
        .loops
        .iter()
        .map(|l| {
            if l.s_eff >= 0 {
                map_loop(&w.geo, &l.pts, diag)
            } else {
                let rev: Vec<P3> = l.pts.iter().rev().copied().collect();
                map_loop(&w.geo, &rev, diag)
            }
        })
        .collect::<Result<_, _>>()?;
    check_nurbs(&w.geo)?;
    let step = match &w.geo {
        Geo::Sphere(_, r) => theta_for(*r, angle, chord),
        Geo::Torus(_, _, s) => theta_for(*s, angle, chord),
        _ => angle,
    };
    let comps = assemble(&w.geo, &maps, step)?;
    for mut comp in comps {
        dedupe(&mut comp.outer);
        for h in &mut comp.holes {
            dedupe(h);
        }
        comp.holes.retain(|h| h.len() >= 3);
        if comp.outer.len() < 3 {
            continue;
        }
        triangulate(w, &comp, angle, chord, out)?;
    }
    Ok(())
}

fn triangulate(
    w: &FaceWork,
    comp: &Component,
    angle: f64,
    chord: f64,
    out: &mut Builder,
) -> Result<(), String> {
    let mut soup = Soup {
        geo: &w.geo,
        uv: Vec::new(),
        pos: Vec::new(),
        tris: Vec::new(),
        alive: Vec::new(),
        edges: HashMap::new(),
        fixed: HashSet::new(),
        work: &w.work,
        hint: 0,
    };
    let ring_ids = |ring: &[Rv], soup: &mut Soup| -> Vec<u32> {
        ring.iter()
            .map(|r| {
                soup.uv.push([r.u, r.v]);
                soup.pos.push(r.pos);
                (soup.uv.len() - 1) as u32
            })
            .collect()
    };
    let outer = ring_ids(&comp.outer, &mut soup);
    let holes: Vec<Vec<u32>> = comp.holes.iter().map(|h| ring_ids(h, &mut soup)).collect();
    for ring in std::iter::once(&outer).chain(holes.iter()) {
        for i in 0..ring.len() {
            soup.fixed.insert(key(ring[i], ring[(i + 1) % ring.len()]));
        }
    }

    let (mut umin, mut umax, mut vmin, mut vmax) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for p in &soup.uv {
        umin = umin.min(p[0]);
        umax = umax.max(p[0]);
        vmin = vmin.min(p[1]);
        vmax = vmax.max(p[1]);
    }
    let extent = (umax - umin).max(vmax - vmin).max(1e-300);
    let eps = 1e-14 * extent * extent;

    let polygon = bridge(outer, holes, &soup.uv, &w.work)?;
    let tris = ear_clip(&polygon, &soup.uv, eps, &w.work)
        .ok_or("the boundary is too complex to triangulate within the work allowance")?;
    if tris.is_empty() {
        return Err("the boundary could not be triangulated".into());
    }
    // The triangles must add up to the region: the outer ring less its holes. A ring
    // that touches itself can fool the clipper into overlapping or missing triangles.
    {
        let area_of =
            |r: &[Rv]| signed_area(&r.iter().map(|p| [p.u, p.v]).collect::<Vec<P2>>()).abs();
        let want = area_of(&comp.outer) - comp.holes.iter().map(|h| area_of(h)).sum::<f64>();
        let got: f64 = tris
            .iter()
            .map(|t| {
                0.5 * orient(
                    soup.uv[t[0] as usize],
                    soup.uv[t[1] as usize],
                    soup.uv[t[2] as usize],
                )
                .max(0.0)
            })
            .sum();
        if (got - want).abs() > 1e-6 * area_of(&comp.outer).max(1e-300) {
            return Err("the boundary touches itself and could not be triangulated".into());
        }
    }
    soup.alive = vec![true; tris.len()];
    soup.tris = tris;
    soup.rebuild_edges();

    let curved = !matches!(w.geo, Geo::Plane(_));
    if w.geo.needs_interior(!comp.holes.is_empty()) {
        let rings: Vec<Vec<P2>> = std::iter::once(&comp.outer)
            .chain(comp.holes.iter())
            .map(|r| r.iter().map(|p| [p.u, p.v]).collect())
            .collect();
        let candidates = w
            .geo
            .steiner([umin, umax, vmin, vmax], angle, chord, MAX_STEINER);
        let ring_total: u64 = rings.iter().map(|r| r.len() as u64).sum();
        // Clearance from the boundary, so no sliver is created beside it.
        let mut inserted = 0usize;
        for c in candidates {
            if inserted > 60_000 {
                break;
            }
            // Each candidate is tested against every boundary segment; when the
            // allowance runs out the mesh simply stays coarser.
            if !spend(&w.work, 2 * ring_total + 8) {
                break;
            }
            let inside = rings.iter().filter(|r| point_in_polygon(r, c)).count() % 2 == 1;
            if !inside {
                continue;
            }
            let sc = w.geo.scale_at(c[0], c[1]);
            // Distance to the nearest boundary edge, measured on the surface.
            let near = rings.iter().any(|r| {
                (0..r.len()).any(|i| {
                    let (a, b) = (r[i], r[(i + 1) % r.len()]);
                    seg_dist_scaled(a, b, c, sc) < 0.35 * step_len(&w.geo, c, angle, chord)
                })
            });
            if near {
                continue;
            }
            let pos = w.geo.eval(c[0], c[1]);
            if soup.insert(c, pos, eps) {
                inserted += 1;
            }
        }
    }
    if curved {
        // Sorted: hash order differs per run, and with a flip budget the order
        // decides the result, so unsorted the same face tessellated differently.
        let mut all: Vec<(u32, u32)> = soup.edges.keys().filter(|(a, b)| a < b).copied().collect();
        all.sort_unstable();
        let limit = 50 * (soup.tris.len() + 16);
        soup.legalize(all, eps, limit);
    }

    for (t, tri) in soup.tris.iter().enumerate() {
        if !soup.alive[t] {
            continue;
        }
        let (a, b, c) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if orient(soup.uv[a], soup.uv[b], soup.uv[c]) <= 0.0 {
            continue;
        }
        let mut ps = [soup.pos[a], soup.pos[b], soup.pos[c]];
        let mut uvs = [soup.uv[a], soup.uv[b], soup.uv[c]];
        if w.sigma < 0.0 {
            ps.swap(1, 2);
            uvs.swap(1, 2);
        }
        let ns = [0, 1, 2].map(|k| scl(w.geo.normal_at(ps[k], uvs[k]), w.sigma));
        out.triangle(ps, ns);
    }
    Ok(())
}

fn step_len(geo: &Geo, c: P2, angle: f64, chord: f64) -> f64 {
    match geo {
        Geo::Sphere(_, r) | Geo::Cylinder(_, r) => r * theta_for(*r, angle, chord),
        Geo::Torus(_, _, s) => s * theta_for(*s, angle, chord),
        Geo::Cone(..) => {
            let s = geo.scale_at(c[0], c[1]);
            s[0] * theta_for(s[0], angle, chord)
        }
        _ => {
            let s = geo.scale_at(c[0], c[1]);
            0.5 * (s[0] + s[1]) * angle
        }
    }
}

/// Distance from `p` to segment `a-b`, with the axes weighted by `scale`.
fn seg_dist_scaled(a: P2, b: P2, p: P2, scale: P2) -> f64 {
    let (ax, ay) = (a[0] * scale[0], a[1] * scale[1]);
    let (bx, by) = (b[0] * scale[0], b[1] * scale[1]);
    let (px, py) = (p[0] * scale[0], p[1] * scale[1]);
    let (dx, dy) = (bx - ax, by - ay);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 {
        (((px - ax) * dx + (py - ay) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    ((ax + t * dx - px).powi(2) + (ay + t * dy - py).powi(2)).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::brep::{BrepEdge, EdgeUse, Face, Loop};

    type B = Brep<f64>;

    fn v(b: &mut B, p: [f64; 3]) -> u32 {
        b.vertices.push(Vec3::new(p[0], p[1], p[2]));
        (b.vertices.len() - 1) as u32
    }

    fn line(b: &mut B, s: u32, e: u32) -> u32 {
        b.edges.push(BrepEdge {
            start: s,
            end: e,
            curve: None,
            material: None,
        });
        (b.edges.len() - 1) as u32
    }

    /// A circle (full or an arc counter-clockwise about `axis`) as an edge.
    fn arc(b: &mut B, c: [f64; 3], axis: [f64; 3], r: f64, s: u32, e: u32) -> u32 {
        b.curves.push(Curve::Circle {
            centre: Vec3::new(c[0], c[1], c[2]),
            axis: Vec3::new(axis[0], axis[1], axis[2]),
            radius: r,
            range: (0.0, TAU),
        });
        b.edges.push(BrepEdge {
            start: s,
            end: e,
            curve: Some((b.curves.len() - 1) as u32),
            material: None,
        });
        (b.edges.len() - 1) as u32
    }

    fn lp(b: &mut B, uses: &[(u32, bool)]) -> u32 {
        b.loops.push(Loop {
            edges: uses
                .iter()
                .map(|(e, r)| EdgeUse {
                    edge: *e,
                    reversed: *r,
                })
                .collect(),
        });
        (b.loops.len() - 1) as u32
    }

    fn face(b: &mut B, surface: Surface<f64>, loops: Vec<u32>, reversed: bool) {
        b.surfaces.push(surface);
        b.faces.push(Face {
            surface: (b.surfaces.len() - 1) as u32,
            loops,
            reversed,
            loops_oriented: false,
            material: None,
        });
    }

    fn area(m: &Mesh<f64>) -> f64 {
        m.surface_area()
    }

    fn normals(m: &Mesh<f64>) -> Vec<Vec3<f64>> {
        m.attributes.vec3(names::NORMAL).unwrap().to_vec()
    }

    /// Mean of (geometric triangle normal . stored corner normal): +1 when the winding
    /// agrees with the analytic normals everywhere.
    fn winding_agreement(m: &Mesh<f64>) -> f64 {
        let n = normals(m);
        let mut acc = 0.0;
        let mut cnt = 0.0;
        for (f, _tri) in m.indices.as_chunks::<3>().0.iter().enumerate() {
            let gn = m.face_normal(f).unwrap();
            for k in 0..3 {
                acc += gn.dot(n[f * 3 + k]);
                cnt += 1.0;
            }
        }
        acc / cnt
    }

    fn square_with_hole(reversed: bool) -> B {
        let mut b = B::new();
        let p = [
            v(&mut b, [0.0, 0.0, 0.0]),
            v(&mut b, [10.0, 0.0, 0.0]),
            v(&mut b, [10.0, 10.0, 0.0]),
            v(&mut b, [0.0, 10.0, 0.0]),
        ];
        let es: Vec<u32> = (0..4).map(|i| line(&mut b, p[i], p[(i + 1) % 4])).collect();
        let outer = lp(&mut b, &es.iter().map(|e| (*e, false)).collect::<Vec<_>>());
        let h = v(&mut b, [7.0, 5.0, 0.0]);
        let he = arc(&mut b, [5.0, 5.0, 0.0], [0.0, 0.0, 1.0], 2.0, h, h);
        let hole = lp(&mut b, &[(he, false)]);
        face(
            &mut b,
            Surface::Plane {
                origin: Vec3::zero(),
                normal: Vec3::unit_z(),
            },
            vec![outer, hole],
            reversed,
        );
        b
    }

    #[test]
    fn a_plane_with_a_circular_hole_has_the_right_area() {
        let b = square_with_hole(false);
        b.validate().unwrap();
        let (m, report) = b.tessellate_with_report(&TessellationOptions::default());
        m.validate().unwrap();
        assert_eq!(report.meshed, 1, "{:?}", report.skipped);
        // The hole is a polygon inscribed in the circle, so a little more is left
        // than the exact 100 - 4 pi; with ~60 segments the difference is under 0.1%.
        let exact = 100.0 - PI * 4.0;
        assert!(
            (area(&m) - exact).abs() < 0.01 * exact,
            "area {} vs {exact}",
            area(&m)
        );
        for p in &m.positions {
            assert!(p.z().abs() < 1e-12);
            let r = ((p.x() - 5.0).powi(2) + (p.y() - 5.0).powi(2)).sqrt();
            assert!(r >= 2.0 - 1e-9 || r > 6.0, "a vertex fell in the hole: {r}");
        }
        assert!(winding_agreement(&m) > 0.97);
        assert!(normals(&m).iter().all(|n| (n.z() - 1.0).abs() < 1e-12));
    }

    #[test]
    fn a_reversed_face_flips_winding_and_normals() {
        let b = square_with_hole(true);
        let m = b.tessellate(&TessellationOptions::default());
        assert!(normals(&m).iter().all(|n| (n.z() + 1.0).abs() < 1e-12));
        assert!(winding_agreement(&m) > 0.97);
    }

    #[test]
    fn loop_listing_order_does_not_change_a_planar_result() {
        // Reversing every edge use and the order of the loops gives the same face.
        let mut b = square_with_hole(false);
        let l = &mut b.loops[0].edges;
        l.reverse();
        for u in l.iter_mut() {
            u.reversed = !u.reversed;
        }
        b.loops[1].edges[0].reversed = true;
        let m = b.tessellate(&TessellationOptions::default());
        let exact = 100.0 - PI * 4.0;
        assert!((area(&m) - exact).abs() < 0.01 * exact);
        assert!(normals(&m).iter().all(|n| (n.z() - 1.0).abs() < 1e-12));
    }

    #[test]
    fn oriented_loops_give_the_same_face_as_inferred_ones() {
        // A face whose loops are stored counter-clockwise as seen from outside, with
        // the flag set, meshes as the inferred face does; for a reversed face the
        // loops run clockwise in the surface's own frame.
        for reversed in [false, true] {
            let mut b = square_with_hole(reversed);
            if reversed {
                let l = &mut b.loops[0].edges;
                l.reverse();
                for u in l.iter_mut() {
                    u.reversed = !u.reversed;
                }
            }
            // The hole runs the other way round from the outer boundary.
            b.loops[1].edges[0].reversed = !reversed;
            let inferred = b.tessellate(&TessellationOptions::default());
            b.faces[0].loops_oriented = true;
            let (oriented, report) = b.tessellate_with_report(&TessellationOptions::default());
            assert_eq!(report.meshed, 1, "{:?}", report.skipped);
            let exact = 100.0 - PI * 4.0;
            assert!((area(&oriented) - exact).abs() < 0.01 * exact);
            assert!((area(&oriented) - area(&inferred)).abs() < 1e-9);
            let z = if reversed { -1.0 } else { 1.0 };
            assert!(normals(&oriented).iter().all(|n| (n.z() - z).abs() < 1e-12));
            assert!(winding_agreement(&oriented) > 0.97);
        }
    }

    #[test]
    fn face_materials_reach_the_triangles() {
        let opts = TessellationOptions::default();
        // No face coloured: no attribute at all, as before.
        let plain = square_with_hole(false).tessellate(&opts);
        assert!(plain.attributes.get(names::MATERIAL).is_none());

        // Two faces on the same surface, one coloured: its triangles carry its index and
        // the other's carry -1.
        let mut b = square_with_hole(false);
        b.faces[0].material = Some(4);
        let mut second = b.faces[0].clone();
        second.material = None;
        b.faces.push(second);
        let (m, report) = b.tessellate_with_report(&opts);
        assert_eq!(report.meshed, 2, "{:?}", report.skipped);
        let AttributeData::Int(v) = &m.attributes.get(names::MATERIAL).unwrap().data else {
            panic!("material is not an integer attribute");
        };
        assert_eq!(
            m.attributes.get(names::MATERIAL).unwrap().domain,
            Domain::Face
        );
        assert_eq!(v.len(), m.num_faces());
        let half = v.len() / 2;
        assert!(v[..half].iter().all(|m| *m == 4), "{v:?}");
        assert!(v[half..].iter().all(|m| *m == -1), "{v:?}");
    }

    #[test]
    fn oriented_curved_faces_mesh_like_inferred_ones() {
        for reversed in [false, true] {
            let mut b = cylinder_band(reversed);
            // Seen from outside the band, the bottom circle runs counter-clockwise
            // about the axis and the top one clockwise; a reversed face is the opposite.
            b.loops[0].edges[0].reversed = reversed;
            b.loops[1].edges[0].reversed = !reversed;
            let inferred = b.tessellate(&TessellationOptions::default());
            b.faces[0].loops_oriented = true;
            let (oriented, report) = b.tessellate_with_report(&TessellationOptions::default());
            assert_eq!(report.meshed, 1, "{:?}", report.skipped);
            assert!((area(&oriented) - area(&inferred)).abs() < 1e-6 * area(&inferred));
            assert!(winding_agreement(&oriented) > 0.97);
        }
    }

    /// A cylinder band between two full circles, with no seam edge (the way
    /// Parasolid-based exporters write one).
    fn cylinder_band(reversed: bool) -> B {
        let (r, h) = (3.0, 5.0);
        let mut b = B::new();
        let a = v(&mut b, [r, 0.0, 0.0]);
        let c = v(&mut b, [r, 0.0, h]);
        let e0 = arc(&mut b, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], r, a, a);
        let e1 = arc(&mut b, [0.0, 0.0, h], [0.0, 0.0, 1.0], r, c, c);
        let l0 = lp(&mut b, &[(e0, false)]);
        let l1 = lp(&mut b, &[(e1, false)]);
        face(
            &mut b,
            Surface::Cylinder {
                origin: Vec3::zero(),
                axis: Vec3::unit_z(),
                radius: r,
            },
            vec![l0, l1],
            reversed,
        );
        b
    }

    #[test]
    fn a_cylinder_between_two_circles_has_area_two_pi_r_h_and_lies_on_the_surface() {
        let b = cylinder_band(false);
        let (m, report) = b.tessellate_with_report(&TessellationOptions::default());
        m.validate().unwrap();
        assert_eq!(report.meshed, 1, "{:?}", report.skipped);
        let exact = TAU * 3.0 * 5.0;
        assert!(
            (area(&m) - exact).abs() < 0.01 * exact,
            "area {} vs {exact}",
            area(&m)
        );
        for p in &m.positions {
            let r = p.x().hypot(p.y());
            assert!((r - 3.0).abs() < 1e-9, "radius {r}");
            assert!(p.z() >= -1e-9 && p.z() <= 5.0 + 1e-9);
        }
        // Outward normals, and a winding that agrees with them.
        for (p, n) in m.indices.iter().zip(normals(&m)) {
            let q = m.positions[*p as usize];
            let radial = Vec3::new(q.x(), q.y(), 0.0).normalize_or(Vec3::unit_x());
            assert!(radial.dot(n) > 0.999);
        }
        assert!(winding_agreement(&m) > 0.97);
    }

    #[test]
    fn a_reversed_cylinder_face_points_inward() {
        let m = cylinder_band(true).tessellate(&TessellationOptions::default());
        for (p, n) in m.indices.iter().zip(normals(&m)) {
            let q = m.positions[*p as usize];
            let radial = Vec3::new(q.x(), q.y(), 0.0).normalize_or(Vec3::unit_x());
            assert!(radial.dot(n) < -0.999);
        }
        assert!(winding_agreement(&m) > 0.97);
    }

    #[test]
    fn a_quarter_cylinder_patch_is_trimmed_to_its_four_edges() {
        let (r, h) = (2.0, 3.0);
        let mut b = B::new();
        let v0 = v(&mut b, [r, 0.0, 0.0]);
        let v1 = v(&mut b, [0.0, r, 0.0]);
        let v2 = v(&mut b, [0.0, r, h]);
        let v3 = v(&mut b, [r, 0.0, h]);
        let bottom = arc(&mut b, [0.0; 3], [0.0, 0.0, 1.0], r, v0, v1);
        let side1 = line(&mut b, v1, v2);
        let top = arc(&mut b, [0.0, 0.0, h], [0.0, 0.0, 1.0], r, v3, v2);
        let side0 = line(&mut b, v0, v3);
        let l = lp(
            &mut b,
            &[(bottom, false), (side1, false), (top, true), (side0, true)],
        );
        face(
            &mut b,
            Surface::Cylinder {
                origin: Vec3::zero(),
                axis: Vec3::unit_z(),
                radius: r,
            },
            vec![l],
            false,
        );
        b.validate().unwrap();
        let m = b.tessellate(&TessellationOptions::default());
        let exact = r * (PI / 2.0) * h;
        assert!(
            (area(&m) - exact).abs() < 0.01 * exact,
            "{} {exact}",
            area(&m)
        );
        for p in &m.positions {
            assert!(p.x() >= -1e-9 && p.y() >= -1e-9, "left the quadrant");
        }
        assert!(winding_agreement(&m) > 0.97);
    }

    #[test]
    fn a_cone_frustum_has_the_lateral_area_of_a_cone() {
        // Apex at the origin, half-angle 30 degrees, between heights 2 and 5.
        let half: f64 = 30f64.to_radians();
        let t = half.tan();
        let mut b = B::new();
        let a = v(&mut b, [2.0 * t, 0.0, 2.0]);
        let c = v(&mut b, [5.0 * t, 0.0, 5.0]);
        let e0 = arc(&mut b, [0.0, 0.0, 2.0], [0.0, 0.0, 1.0], 2.0 * t, a, a);
        let e1 = arc(&mut b, [0.0, 0.0, 5.0], [0.0, 0.0, 1.0], 5.0 * t, c, c);
        let l0 = lp(&mut b, &[(e0, false)]);
        let l1 = lp(&mut b, &[(e1, false)]);
        face(
            &mut b,
            Surface::Cone {
                // As STEP writes it: the axis position at the first circle, not at the apex.
                apex: Vec3::new(0.0, 0.0, 2.0),
                axis: Vec3::unit_z(),
                half_angle: half,
            },
            vec![l0, l1],
            false,
        );
        let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
        assert_eq!(rep.meshed, 1, "{:?}", rep.skipped);
        // Lateral area = pi (r1 + r2) slant; slant = (5 - 2) / cos(half).
        let (r1, r2) = (2.0 * t, 5.0 * t);
        let exact = PI * (r1 + r2) * (3.0 / half.cos());
        assert!(
            (area(&m) - exact).abs() < 0.01 * exact,
            "{} {exact}",
            area(&m)
        );
        for p in &m.positions {
            let rho = p.x().hypot(p.y());
            assert!(
                (rho - p.z() * t).abs() < 1e-9,
                "off the cone: {rho} at z {}",
                p.z()
            );
        }
        assert!(winding_agreement(&m) > 0.97);
    }

    #[test]
    fn a_sphere_cap_bounded_by_one_circle_has_the_analytic_area() {
        // Cap above z = 0.6 of the unit sphere; area 2 pi (1 - 0.6).
        let r = 1.0;
        let z = 0.6;
        let rho = (1.0f64 - z * z).sqrt();
        let mut b = B::new();
        let a = v(&mut b, [rho, 0.0, z]);
        let e = arc(&mut b, [0.0, 0.0, z], [0.0, 0.0, 1.0], rho, a, a);
        let l = lp(&mut b, &[(e, false)]);
        face(
            &mut b,
            Surface::Sphere {
                centre: Vec3::zero(),
                radius: r,
            },
            vec![l],
            false,
        );
        let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
        m.validate().unwrap();
        assert_eq!(rep.meshed, 1, "{:?}", rep.skipped);
        let exact = TAU * r * (1.0 - z);
        assert!(
            (area(&m) - exact).abs() < 0.02 * exact,
            "{} {exact}",
            area(&m)
        );
        for p in &m.positions {
            assert!((len([p.x(), p.y(), p.z()]) - 1.0).abs() < 1e-9);
            assert!(p.z() >= z - 1e-9, "left the cap: z = {}", p.z());
        }
        assert!(winding_agreement(&m) > 0.97);
    }

    /// A sphere hemisphere bounded by two meridian semicircles (the great circle y = 0),
    /// beside a flat disc that closes it, so the sphere's side is fixed by its neighbour.
    #[test]
    fn a_hemisphere_takes_its_side_from_the_face_it_shares_an_edge_with() {
        for flip in [false, true] {
            let r = 2.0;
            let mut b = B::new();
            let s = v(&mut b, [0.0, 0.0, -r]);
            let n = v(&mut b, [0.0, 0.0, r]);
            // Meridian in the plane y = 0 through x > 0 and x < 0, as circles about +-y.
            let east = arc(&mut b, [0.0; 3], [0.0, -1.0, 0.0], r, s, n);
            let west = arc(&mut b, [0.0; 3], [0.0, 1.0, 0.0], r, s, n);
            // The disc y = 0 is bounded by east forward and west reversed.
            let ld = lp(&mut b, &[(east, false), (west, true)]);
            face(
                &mut b,
                Surface::Plane {
                    origin: Vec3::zero(),
                    normal: Vec3::new(0.0, if flip { 1.0 } else { -1.0 }, 0.0),
                },
                vec![ld],
                false,
            );
            // The hemisphere uses the same two edges, with no information about
            // which side it is on.
            let lh = lp(&mut b, &[(east, true), (west, false)]);
            face(
                &mut b,
                Surface::Sphere {
                    centre: Vec3::zero(),
                    radius: r,
                },
                vec![lh],
                false,
            );
            let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
            assert_eq!(rep.meshed, 2, "{:?}", rep.skipped);
            // Exactly one hemisphere (area 2 pi r^2) plus the disc (pi r^2).
            let exact = 2.0 * PI * r * r + PI * r * r;
            assert!(
                (area(&m) - exact).abs() < 0.02 * exact,
                "{} {exact}",
                area(&m)
            );
            // The sphere is on the side the disc's outward normal points *away* from.
            // The sphere's own vertices all share one sign of y.
            let side: Vec<f64> = m
                .positions
                .iter()
                .filter(|p| p.y().abs() > 1e-6)
                .map(|p| p.y().signum())
                .collect();
            assert!(
                side.windows(2).all(|w| w[0] == w[1]),
                "sphere straddles the disc"
            );
            let expect_y = if flip { -1.0 } else { 1.0 };
            assert_eq!(side[0], expect_y, "flip={flip}");
        }
    }

    #[test]
    fn a_torus_patch_lies_on_the_torus_and_has_its_area() {
        // The patch u in [0, pi/2], v in [-pi/4, pi/4] of R = 5, r = 1.
        let (rr, r) = (5.0, 1.0);
        let at = |u: f64, vv: f64| -> [f64; 3] {
            let rho = rr + r * vv.cos();
            [rho * u.cos(), rho * u.sin(), r * vv.sin()]
        };
        let (u0, u1, v0, v1) = (0.0, PI / 2.0, -PI / 4.0, PI / 4.0);
        let mut b = B::new();
        let p00 = v(&mut b, at(u0, v0));
        let p10 = v(&mut b, at(u1, v0));
        let p11 = v(&mut b, at(u1, v1));
        let p01 = v(&mut b, at(u0, v1));
        // u-direction edges are circles about +z; v-direction ones about the tangent.
        let bottom = arc(
            &mut b,
            [0.0, 0.0, r * v0.sin()],
            [0.0, 0.0, 1.0],
            rr + r * v0.cos(),
            p00,
            p10,
        );
        let top = arc(
            &mut b,
            [0.0, 0.0, r * v1.sin()],
            [0.0, 0.0, 1.0],
            rr + r * v1.cos(),
            p01,
            p11,
        );
        // Tube circle at u = 0: centre (R, 0, 0) in the plane y = 0, rotating from +x towards +z
        // when the axis is -y.
        let e_u0 = arc(&mut b, [rr, 0.0, 0.0], [0.0, -1.0, 0.0], r, p00, p01);
        // At u = pi/2: centre (0, R, 0), plane x = 0; rotating from +y towards +z needs axis +x.
        let e_u1 = arc(&mut b, [0.0, rr, 0.0], [1.0, 0.0, 0.0], r, p10, p11);
        let l = lp(
            &mut b,
            &[(bottom, false), (e_u1, false), (top, true), (e_u0, true)],
        );
        face(
            &mut b,
            Surface::Torus {
                centre: Vec3::zero(),
                axis: Vec3::unit_z(),
                major_radius: rr,
                minor_radius: r,
            },
            vec![l],
            false,
        );
        let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
        m.validate().unwrap();
        assert_eq!(rep.meshed, 1, "{:?}", rep.skipped);
        // Area = integral of r (R + r cos v) dv du.
        let exact = (u1 - u0) * r * (rr * (v1 - v0) + r * (v1.sin() - v0.sin()));
        assert!(
            (area(&m) - exact).abs() < 0.02 * exact,
            "{} {exact}",
            area(&m)
        );
        for p in &m.positions {
            let rho = p.x().hypot(p.y());
            let d = ((rho - rr).powi(2) + p.z().powi(2)).sqrt();
            assert!((d - r).abs() < 1e-9, "off the torus: {d}");
        }
        assert!(winding_agreement(&m) > 0.97);
    }

    #[test]
    fn a_trimmed_spline_face_is_cut_to_its_loop() {
        // A flat 10 x 10 bilinear patch trimmed to the square [2, 6] x [2, 6].
        let mut b = B::new();
        let patch = crate::nurbs::NurbsSurface::b_spline(
            1,
            1,
            2,
            2,
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 10.0, 0.0),
                Vec3::new(10.0, 0.0, 0.0),
                Vec3::new(10.0, 10.0, 0.0),
            ],
        )
        .unwrap();
        let p = [
            v(&mut b, [2.0, 2.0, 0.0]),
            v(&mut b, [6.0, 2.0, 0.0]),
            v(&mut b, [6.0, 6.0, 0.0]),
            v(&mut b, [2.0, 6.0, 0.0]),
        ];
        let es: Vec<(u32, bool)> = (0..4)
            .map(|i| (line(&mut b, p[i], p[(i + 1) % 4]), false))
            .collect();
        let l = lp(&mut b, &es);
        face(&mut b, Surface::Nurbs(patch), vec![l], false);
        let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
        assert_eq!(rep.meshed, 1, "{:?}", rep.skipped);
        assert!((area(&m) - 16.0).abs() < 1e-6, "{}", area(&m));
        for q in &m.positions {
            assert!(q.x() >= 2.0 - 1e-9 && q.x() <= 6.0 + 1e-9);
        }
    }

    #[test]
    fn a_closed_box_is_watertight_with_shared_vertices() {
        let mut b = B::new();
        let c: Vec<u32> = (0..8)
            .map(|i| {
                v(
                    &mut b,
                    [
                        (i & 1) as f64 * 2.0,
                        ((i >> 1) & 1) as f64 * 3.0,
                        ((i >> 2) & 1) as f64 * 4.0,
                    ],
                )
            })
            .collect();
        // 12 edges
        let mut e = HashMap::new();
        let mut edge = |b: &mut B, x: u32, y: u32| -> u32 {
            *e.entry(key(x, y)).or_insert_with(|| line(b, x, y))
        };
        // Faces as vertex quads, counter-clockwise seen from outside.
        let quads: [([usize; 4], [f64; 3]); 6] = [
            ([0, 2, 3, 1], [0.0, 0.0, -1.0]),
            ([4, 5, 7, 6], [0.0, 0.0, 1.0]),
            ([0, 1, 5, 4], [0.0, -1.0, 0.0]),
            ([2, 6, 7, 3], [0.0, 1.0, 0.0]),
            ([0, 4, 6, 2], [-1.0, 0.0, 0.0]),
            ([1, 3, 7, 5], [1.0, 0.0, 0.0]),
        ];
        for (q, n) in quads {
            let mut uses = Vec::new();
            for i in 0..4 {
                let (x, y) = (c[q[i]], c[q[(i + 1) % 4]]);
                let ed = edge(&mut b, x, y);
                let fwd = b.edges[ed as usize].start == x;
                uses.push((ed, !fwd));
            }
            let l = lp(&mut b, &uses);
            let o = b.vertices[c[q[0]] as usize];
            face(
                &mut b,
                Surface::Plane {
                    origin: o,
                    normal: Vec3::new(n[0], n[1], n[2]),
                },
                vec![l],
                false,
            );
        }
        let m = b.tessellate(&TessellationOptions::default());
        assert_eq!(m.num_vertices(), 8);
        assert_eq!(m.num_faces(), 12);
        assert!((m.volume().unwrap() - 24.0).abs() < 1e-9);
        assert!((area(&m) - 52.0).abs() < 1e-9);
    }

    #[test]
    fn a_planar_face_with_an_arc_edge_keeps_the_arc() {
        // A half disc: a diameter and the CCW arc above it.
        let mut b = B::new();
        let a = v(&mut b, [-3.0, 0.0, 0.0]);
        let c = v(&mut b, [3.0, 0.0, 0.0]);
        let dia = line(&mut b, a, c);
        // CCW about +z from (3,0) to (-3,0) is the upper half.
        let up = arc(&mut b, [0.0; 3], [0.0, 0.0, 1.0], 3.0, c, a);
        let l = lp(&mut b, &[(dia, false), (up, false)]);
        face(
            &mut b,
            Surface::Plane {
                origin: Vec3::zero(),
                normal: Vec3::unit_z(),
            },
            vec![l],
            false,
        );
        let m = b.tessellate(&TessellationOptions::default());
        let exact = PI * 9.0 / 2.0;
        assert!((area(&m) - exact).abs() < 0.01 * exact);
        assert!(m.positions.iter().all(|p| p.y() >= -1e-12));
    }

    #[test]
    fn finer_tolerances_give_more_triangles() {
        let b = cylinder_band(false);
        let coarse = b.tessellate(&TessellationOptions {
            angle_tolerance: 0.6,
            chord_tolerance: 1.0,
            ..Default::default()
        });
        let fine = b.tessellate(&TessellationOptions {
            angle_tolerance: 0.1,
            chord_tolerance: 1.0,
            ..Default::default()
        });
        assert!(fine.num_faces() > 3 * coarse.num_faces());
    }

    #[test]
    fn the_untrimmed_entry_point_now_trims() {
        let b = square_with_hole(false);
        let m = b.tessellate_untrimmed(16);
        let exact = 100.0 - PI * 4.0;
        assert!((area(&m) - exact).abs() < 0.01 * exact);
    }

    #[test]
    fn garbage_does_not_panic() {
        let mut b = square_with_hole(false);
        b.loops[1].edges.clear();
        let _ = b.tessellate(&TessellationOptions::default());
        let mut b = square_with_hole(false);
        b.faces[0].surface = 77;
        let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
        assert_eq!(m.num_faces(), 0);
        assert_eq!(rep.skipped.len(), 1);
    }

    #[test]
    fn a_fine_sphere_cap_stays_accurate() {
        let z = 0.6;
        let rho = (1.0f64 - z * z).sqrt();
        let mut b = B::new();
        let a = v(&mut b, [rho, 0.0, z]);
        let e = arc(&mut b, [0.0, 0.0, z], [0.0, 0.0, 1.0], rho, a, a);
        let l = lp(&mut b, &[(e, false)]);
        face(
            &mut b,
            Surface::Sphere {
                centre: Vec3::zero(),
                radius: 1.0,
            },
            vec![l],
            false,
        );
        for angle in [0.05, 0.02] {
            let m = b.tessellate(&TessellationOptions {
                angle_tolerance: angle,
                ..Default::default()
            });
            let exact = TAU * (1.0 - z);
            assert!(
                (area(&m) - exact).abs() < 0.01 * exact,
                "angle {angle}: {} vs {exact}",
                area(&m)
            );
        }
    }

    // --------------------------------------------------------------------------------------------
    // Seams, welding and holes
    // --------------------------------------------------------------------------------------------

    /// Undirected edges used by exactly one triangle (the mesh is welded, so shared
    /// positions are shared indices).
    fn boundary_edges(m: &Mesh<f64>) -> Vec<(u32, u32)> {
        let mut count: HashMap<(u32, u32), u32> = HashMap::new();
        for t in m.indices.as_chunks::<3>().0 {
            for k in 0..3 {
                *count.entry(key(t[k], t[(k + 1) % 3])).or_default() += 1;
            }
        }
        let mut out: Vec<(u32, u32)> = count
            .into_iter()
            .filter(|(_, c)| *c == 1)
            .map(|(e, _)| e)
            .collect();
        out.sort_unstable();
        out
    }

    /// A closed can: a cylinder side between two circles, each closed by a plane cap.
    /// The circles start at different angles, so their samples do not line up.
    fn can(bottom_start: f64, top_start: f64, hole: bool) -> B {
        let (r, h) = (3.0, 5.0);
        let mut b = B::new();
        let at = |a: f64, z: f64| [r * a.cos(), r * a.sin(), z];
        let a = v(&mut b, at(bottom_start, 0.0));
        let c = v(&mut b, at(top_start, h));
        let e0 = arc(&mut b, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], r, a, a);
        let e1 = arc(&mut b, [0.0, 0.0, h], [0.0, 0.0, 1.0], r, c, c);
        let side0 = lp(&mut b, &[(e0, false)]);
        let side1 = lp(&mut b, &[(e1, false)]);
        let mut side = vec![side0, side1];
        if hole {
            // A quadrilateral window whose corners lie on the cylinder.
            let corners: Vec<u32> = WINDOW
                .iter()
                .map(|(ang, z)| v(&mut b, at(*ang, *z)))
                .collect();
            let es: Vec<(u32, bool)> = (0..4)
                .map(|i| (line(&mut b, corners[i], corners[(i + 1) % 4]), false))
                .collect();
            side.push(lp(&mut b, &es));
        }
        face(
            &mut b,
            Surface::Cylinder {
                origin: Vec3::zero(),
                axis: Vec3::unit_z(),
                radius: r,
            },
            side,
            false,
        );
        let cap0 = lp(&mut b, &[(e0, false)]);
        face(
            &mut b,
            Surface::Plane {
                origin: Vec3::zero(),
                normal: Vec3::new(0.0, 0.0, -1.0),
            },
            vec![cap0],
            false,
        );
        let cap1 = lp(&mut b, &[(e1, false)]);
        face(
            &mut b,
            Surface::Plane {
                origin: Vec3::new(0.0, 0.0, h),
                normal: Vec3::unit_z(),
            },
            vec![cap1],
            false,
        );
        b
    }

    /// (angle, height) of the corners of the window cut in the can's side.
    const WINDOW: [(f64, f64); 4] = [(1.6, 1.5), (1.9, 1.5), (1.9, 3.0), (1.6, 3.0)];

    #[test]
    fn faces_welded_across_misaligned_circle_starts_leave_no_cracks() {
        // Same start, a quarter turn apart, and an offset that matches no sample.
        for (bottom, top) in [(0.0, 0.0), (0.0, PI / 2.0), (0.3, 2.9), (0.0, 1.234)] {
            let b = can(bottom, top, false);
            let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
            assert_eq!(rep.meshed, 3, "{bottom} {top}: {:?}", rep.skipped);
            let open = boundary_edges(&m);
            assert!(
                open.is_empty(),
                "{bottom} {top}: {} open edges, e.g. {:?}",
                open.len(),
                &open[..open.len().min(4)]
            );
            let exact = TAU * 3.0 * 5.0 + 2.0 * PI * 9.0;
            assert!((area(&m) - exact).abs() < 0.01 * exact, "{}", area(&m));
            let vol = m.volume().unwrap();
            assert!((vol - PI * 9.0 * 5.0).abs() < 0.02 * PI * 45.0, "{vol}");
        }
    }

    #[test]
    fn a_wrapped_face_with_a_hole_has_no_cracks_but_the_hole() {
        for (bottom, top) in [(0.0, 0.0), (0.0, PI / 2.0), (0.3, 2.9)] {
            let b = can(bottom, top, true);
            let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
            assert_eq!(rep.meshed, 3, "{bottom} {top}: {:?}", rep.skipped);
            let open = boundary_edges(&m);
            // Exactly the window's four sides, each a single edge between its corners.
            assert_eq!(open.len(), 4, "{bottom} {top}: {open:?}");
            let corner: Vec<[f64; 3]> = WINDOW
                .iter()
                .map(|(a, z)| [3.0 * f64::cos(*a), 3.0 * f64::sin(*a), *z])
                .collect();
            for (x, y) in open {
                for i in [x, y] {
                    let p = m.positions[i as usize];
                    assert!(
                        corner
                            .iter()
                            .any(|c| dist(*c, [p.x(), p.y(), p.z()]) < 1e-9),
                        "open edge off the window: {p:?}"
                    );
                }
            }
            // The window is missing from the side.
            let full = TAU * 3.0 * 5.0 + 2.0 * PI * 9.0;
            assert!(area(&m) < full - 0.5, "{}", area(&m));
        }
    }

    // --------------------------------------------------------------------------------------------
    // Hostile and malformed input
    // --------------------------------------------------------------------------------------------

    fn bad_surface(kind: usize) -> crate::nurbs::NurbsSurface<f64> {
        let mut s = crate::nurbs::NurbsSurface::b_spline(
            2,
            2,
            3,
            3,
            (0..9)
                .map(|i| Vec3::new((i / 3) as f64, (i % 3) as f64, 0.0))
                .collect(),
        )
        .unwrap();
        match kind {
            0 => s.degree_u = 9,
            1 => s.count_u = 0,
            2 => {
                s.control_points.pop();
            }
            3 => s.knots_v.values.truncate(2),
            4 => s.knots_u.values.reverse(),
            5 => s.degree_v = 0,
            6 => s.count_v = usize::MAX,
            7 => s.control_points[4] = Vec3::new(f64::NAN, 0.0, 0.0),
            8 => s.weights[1] = 0.0,
            9 => {
                s.count_u = 0;
                s.count_v = 0;
                s.control_points.clear();
            }
            10 => s.knots_u.values.fill(0.5),
            _ => s.degree_u = usize::MAX,
        };
        s
    }

    fn square_face_on(b: &mut B, surface: Surface<f64>) {
        let p = [
            v(b, [0.2, 0.2, 0.0]),
            v(b, [1.6, 0.2, 0.0]),
            v(b, [1.6, 1.6, 0.0]),
            v(b, [0.2, 1.6, 0.0]),
        ];
        let es: Vec<(u32, bool)> = (0..4)
            .map(|i| (line(b, p[i], p[(i + 1) % 4]), false))
            .collect();
        let l = lp(b, &es);
        face(b, surface, vec![l], false);
    }

    #[test]
    fn malformed_nurbs_surfaces_are_skipped_not_panicked_on() {
        for kind in 0..12 {
            let mut b = B::new();
            square_face_on(&mut b, Surface::Nurbs(bad_surface(kind)));
            let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
            assert_eq!(rep.skipped.len(), 1, "kind {kind}");
            assert_eq!(rep.meshed, 0, "kind {kind}");
            assert_eq!(m.num_faces(), 0, "kind {kind}: {}", rep.skipped[0].1);
        }
    }

    #[test]
    fn malformed_nurbs_curves_are_skipped_not_panicked_on() {
        let good = crate::nurbs::NurbsCurve::b_spline(
            2,
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 1.0, 0.0),
                Vec3::new(2.0, 0.0, 0.0),
            ],
        )
        .unwrap();
        for kind in 0..6 {
            let mut c = good.clone();
            match kind {
                0 => c.degree = 7,
                1 => c.degree = 0,
                2 => c.knots.values.clear(),
                3 => {
                    c.weights.pop();
                }
                4 => c.control_points[1] = Vec3::new(f64::INFINITY, 0.0, 0.0),
                _ => c.knots.values.fill(1.0),
            };
            let mut b = B::new();
            let a = v(&mut b, [0.0, 0.0, 0.0]);
            let e = v(&mut b, [2.0, 0.0, 0.0]);
            let top = v(&mut b, [1.0, 2.0, 0.0]);
            b.curves.push(Curve::Nurbs(c));
            b.edges.push(BrepEdge {
                start: a,
                end: e,
                curve: Some(0),
                material: None,
            });
            let e1 = line(&mut b, e, top);
            let e2 = line(&mut b, top, a);
            let l = lp(&mut b, &[(0, false), (e1, false), (e2, false)]);
            face(
                &mut b,
                Surface::Plane {
                    origin: Vec3::zero(),
                    normal: Vec3::unit_z(),
                },
                vec![l],
                false,
            );
            let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
            assert_eq!(rep.skipped.len(), 1, "kind {kind}");
            assert!(
                rep.skipped[0].1.contains("NURBS curve"),
                "{}",
                rep.skipped[0].1
            );
            assert_eq!(m.num_faces(), 0);
        }
    }

    #[test]
    fn a_plane_with_a_thousand_holes_finishes_quickly() {
        let mut b = B::new();
        let (nx, ny) = (40usize, 25usize);
        let (w, h) = (nx as f64 * 2.0, ny as f64 * 2.0);
        let corners = [
            v(&mut b, [0.0, 0.0, 0.0]),
            v(&mut b, [w, 0.0, 0.0]),
            v(&mut b, [w, h, 0.0]),
            v(&mut b, [0.0, h, 0.0]),
        ];
        let es: Vec<(u32, bool)> = (0..4)
            .map(|i| (line(&mut b, corners[i], corners[(i + 1) % 4]), false))
            .collect();
        let mut loops = vec![lp(&mut b, &es)];
        for i in 0..nx {
            for j in 0..ny {
                let c = [2.0 * i as f64 + 1.0, 2.0 * j as f64 + 1.0, 0.0];
                let a = v(&mut b, [c[0] + 0.5, c[1], 0.0]);
                let e = arc(&mut b, c, [0.0, 0.0, 1.0], 0.5, a, a);
                loops.push(lp(&mut b, &[(e, true)]));
            }
        }
        face(
            &mut b,
            Surface::Plane {
                origin: Vec3::zero(),
                normal: Vec3::unit_z(),
            },
            loops,
            false,
        );
        let t = std::time::Instant::now();
        let (m, rep) = b.tessellate_with_report(&TessellationOptions::from_samples(30));
        let took = t.elapsed();
        eprintln!(
            "1000 holes: {took:?}, meshed {}, {:?}",
            rep.meshed, rep.skipped
        );
        assert!(took.as_secs_f64() < 60.0, "{took:?}");
        // Either it meshed the lot, or it said why not; it never hangs or lies.
        if rep.meshed == 1 {
            let exact = w * h - 1000.0 * PI * 0.25;
            assert!((area(&m) - exact).abs() < 0.02 * exact, "{}", area(&m));
        } else {
            assert_eq!(rep.skipped.len(), 1);
            assert_eq!(m.num_faces(), 0, "a skipped face leaves nothing behind");
        }
    }

    #[test]
    fn a_huge_sample_count_is_bounded_work() {
        let t = std::time::Instant::now();
        let m = cylinder_band(false).tessellate_untrimmed(100_000);
        assert!(m.num_faces() > 0);
        let mut b = B::new();
        let (z, rho) = (0.5f64, (0.75f64).sqrt());
        let a = v(&mut b, [rho, 0.0, z]);
        let e = arc(&mut b, [0.0, 0.0, z], [0.0, 0.0, 1.0], rho, a, a);
        let l = lp(&mut b, &[(e, false)]);
        face(
            &mut b,
            Surface::Sphere {
                centre: Vec3::zero(),
                radius: 1.0,
            },
            vec![l],
            false,
        );
        let m = b.tessellate_untrimmed(1_000_000);
        assert!(m.num_faces() > 0);
        assert!(t.elapsed().as_secs_f64() < 60.0, "{:?}", t.elapsed());
    }

    #[test]
    fn a_very_long_thin_cylinder_does_not_explode() {
        // A band whose parameter box would take billions of interior points.
        let (r, h) = (0.001, 1.0e6);
        let mut b = B::new();
        let a = v(&mut b, [r, 0.0, 0.0]);
        let c = v(&mut b, [r, 0.0, h]);
        let e0 = arc(&mut b, [0.0; 3], [0.0, 0.0, 1.0], r, a, a);
        let e1 = arc(&mut b, [0.0, 0.0, h], [0.0, 0.0, 1.0], r, c, c);
        let l0 = lp(&mut b, &[(e0, false)]);
        let l1 = lp(&mut b, &[(e1, false)]);
        face(
            &mut b,
            Surface::Cylinder {
                origin: Vec3::zero(),
                axis: Vec3::unit_z(),
                radius: r,
            },
            vec![l0, l1],
            false,
        );
        let t = std::time::Instant::now();
        let opts = TessellationOptions {
            absolute_chord: Some(1e-9),
            angle_tolerance: 0.01,
            ..Default::default()
        };
        let (m, rep) = b.tessellate_with_report(&opts);
        assert!(t.elapsed().as_secs_f64() < 60.0, "{:?}", t.elapsed());
        assert_eq!(rep.skipped.len() + rep.meshed, 1);
        assert!(m.num_faces() < 400_000, "{}", m.num_faces());
    }

    #[test]
    fn the_steiner_grid_is_capped() {
        let geo = Geo::Cylinder(Frame::new([0.0; 3], [0.0, 0.0, 1.0]), 1.0);
        let pts = geo.steiner([0.0, TAU, 0.0, 1.0e6], 0.01, 1e-9, 5_000);
        assert!(pts.len() <= 5_000, "{}", pts.len());
        assert!(!pts.is_empty());
        // Spread over the whole box, not truncated to its first rows.
        assert!(pts.iter().any(|p| p[1] > 5.0e5));
    }

    #[test]
    fn bridging_a_hole_the_ring_cannot_see_is_an_error() {
        let uv: Vec<P2> = vec![
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
            [0.0, 1.0],
            // A hole well outside the outer ring.
            [5.0, 5.0],
            [5.0, 6.0],
            [6.0, 6.0],
            [6.0, 5.0],
        ];
        let work = Cell::new(FACE_WORK);
        let r = bridge(vec![0, 1, 2, 3], vec![vec![4, 5, 6, 7]], &uv, &work);
        assert!(r.is_err());
        // And a hole inside it is joined.
        let uv: Vec<P2> = vec![
            [0.0, 0.0],
            [4.0, 0.0],
            [4.0, 4.0],
            [0.0, 4.0],
            [1.0, 1.0],
            [1.0, 3.0],
            [3.0, 3.0],
            [3.0, 1.0],
        ];
        let ring = bridge(vec![0, 1, 2, 3], vec![vec![4, 5, 6, 7]], &uv, &work).unwrap();
        assert_eq!(ring.len(), 4 + 4 + 2);
        assert_eq!(ear_clip(&ring, &uv, 0.0, &work).unwrap().len(), 8);
    }

    #[test]
    fn work_budgets_refuse_rather_than_spin() {
        let ring: Vec<u32> = (0..4000).collect();
        let uv: Vec<P2> = (0..4000)
            .map(|i| {
                let a = TAU * i as f64 / 4000.0;
                // A star: alternating radii make half the vertices reflex.
                let r = if i % 2 == 0 { 1.0 } else { 0.5 };
                [r * a.cos(), r * a.sin()]
            })
            .collect();
        let tiny = Cell::new(1000);
        assert!(ear_clip(&ring, &uv, 0.0, &tiny).is_none());
        assert_eq!(tiny.get(), 0);
        assert!(!spend(&tiny, 1));
    }

    // --------------------------------------------------------------------------------------------
    // Closed curves, closed surfaces, rollback, nesting
    // --------------------------------------------------------------------------------------------

    #[test]
    fn a_closed_nurbs_edge_goes_all_the_way_round() {
        // A closed degree-1 B-spline square, as one edge from its corner back to itself.
        let pts = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0), (0.0, 0.0)]
            .map(|(x, y)| Vec3::new(x, y, 0.0));
        let curve = crate::nurbs::NurbsCurve::b_spline(1, pts.to_vec()).unwrap();
        let mut b = B::new();
        let a = v(&mut b, [0.0, 0.0, 0.0]);
        b.curves.push(Curve::Nurbs(curve));
        b.edges.push(BrepEdge {
            start: a,
            end: a,
            curve: Some(0),
            material: None,
        });
        let l = lp(&mut b, &[(0, false)]);
        face(
            &mut b,
            Surface::Plane {
                origin: Vec3::zero(),
                normal: Vec3::unit_z(),
            },
            vec![l],
            false,
        );
        let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
        assert_eq!(rep.meshed, 1, "{:?}", rep.skipped);
        assert!((area(&m) - 16.0).abs() < 0.2, "{}", area(&m));
    }

    #[test]
    fn a_closed_nurbs_surface_is_reported_not_meshed_as_garbage() {
        // A degree-1 patch whose first and last columns coincide: a square tube.
        let ring = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0), (0.0, 0.0)];
        let mut cps = Vec::new();
        for (x, y) in ring {
            for z in [0.0, 3.0] {
                cps.push(Vec3::new(x, y, z));
            }
        }
        let tube = crate::nurbs::NurbsSurface::b_spline(1, 1, 5, 2, cps).unwrap();
        let mut b = B::new();
        // A loop that crosses the seam at the tube's first corner.
        let p = [
            v(&mut b, [0.0, 1.0, 1.0]),
            v(&mut b, [1.0, 0.0, 1.0]),
            v(&mut b, [1.0, 0.0, 2.0]),
            v(&mut b, [0.0, 1.0, 2.0]),
        ];
        let es: Vec<(u32, bool)> = (0..4)
            .map(|i| (line(&mut b, p[i], p[(i + 1) % 4]), false))
            .collect();
        let l = lp(&mut b, &es);
        face(&mut b, Surface::Nurbs(tube), vec![l], false);
        let (_, rep) = b.tessellate_with_report(&TessellationOptions::default());
        assert_eq!(rep.meshed, 0);
        assert_eq!(rep.skipped.len(), 1);
        assert!(rep.skipped[0].1.contains("closed"), "{}", rep.skipped[0].1);
    }

    #[test]
    fn a_loop_off_its_nurbs_surface_is_reported() {
        // A flat patch with a trimming loop floating a long way above it.
        let mut b = B::new();
        let patch = crate::nurbs::NurbsSurface::b_spline(
            1,
            1,
            2,
            2,
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 10.0, 0.0),
                Vec3::new(10.0, 0.0, 0.0),
                Vec3::new(10.0, 10.0, 0.0),
            ],
        )
        .unwrap();
        let p = [
            v(&mut b, [2.0, 2.0, 5.0]),
            v(&mut b, [6.0, 2.0, 5.0]),
            v(&mut b, [6.0, 6.0, 5.0]),
            v(&mut b, [2.0, 6.0, 5.0]),
        ];
        let es: Vec<(u32, bool)> = (0..4)
            .map(|i| (line(&mut b, p[i], p[(i + 1) % 4]), false))
            .collect();
        let l = lp(&mut b, &es);
        face(&mut b, Surface::Nurbs(patch), vec![l], false);
        let (_, rep) = b.tessellate_with_report(&TessellationOptions::default());
        assert_eq!(rep.meshed, 0);
        assert!(
            rep.skipped[0].1.contains("does not lie"),
            "{}",
            rep.skipped[0].1
        );
    }

    #[test]
    fn rolling_back_a_face_removes_its_triangles_and_vertices() {
        let n = [0.0, 0.0, 1.0];
        let mut b = Builder {
            pos: Vec::new(),
            map: HashMap::new(),
            idx: Vec::new(),
            nrm: Vec::new(),
            tri_face: Vec::new(),
            current: 0,
            min_area2: 0.0,
        };
        b.triangle(
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            [n, n, n],
        );
        let mark = b.mark();
        b.triangle(
            [[1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            [n, n, n],
        );
        assert_eq!((b.pos.len(), b.idx.len(), b.nrm.len()), (4, 6, 6));
        b.rollback(mark);
        assert_eq!((b.pos.len(), b.idx.len(), b.nrm.len()), (3, 3, 3));
        // The dropped vertex can be added again, and gets the index it would have had.
        b.triangle(
            [[1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            [n, n, n],
        );
        assert_eq!((b.pos.len(), b.idx.len()), (4, 6));
        assert_eq!(b.idx[3..], [1, 3, 2]);
    }

    fn rv(u: f64, v: f64) -> Rv {
        Rv {
            u,
            v,
            pos: [u, v, 0.0],
        }
    }

    fn square(lo: f64, hi: f64, ccw: bool) -> Vec<Rv> {
        let mut r = vec![rv(lo, lo), rv(hi, lo), rv(hi, hi), rv(lo, hi)];
        if !ccw {
            r.reverse();
        }
        r
    }

    #[test]
    fn a_hole_goes_to_the_innermost_outer_that_contains_it() {
        // Island inside a hole inside a plate; the island has a hole of its own.
        let geo = Geo::Plane(Frame::new([0.0; 3], [0.0, 0.0, 1.0]));
        let mut comps = vec![
            Component {
                outer: square(0.0, 10.0, true),
                holes: Vec::new(),
            },
            Component {
                outer: square(3.0, 7.0, true),
                holes: Vec::new(),
            },
        ];
        place_hole(&geo, &mut comps, square(4.0, 6.0, false)).unwrap();
        assert!(comps[0].holes.is_empty());
        assert_eq!(comps[1].holes.len(), 1);
        // A hole inside the plate but outside the island goes to the plate.
        place_hole(&geo, &mut comps, square(1.0, 2.0, false)).unwrap();
        assert_eq!(comps[0].holes.len(), 1);
        // And one nowhere inside is refused.
        assert!(place_hole(&geo, &mut comps, square(20.0, 21.0, false)).is_err());
    }

    #[test]
    fn a_hole_may_touch_its_outer_boundary() {
        let geo = Geo::Plane(Frame::new([0.0; 3], [0.0, 0.0, 1.0]));
        let mut comps = vec![Component {
            outer: square(0.0, 10.0, true),
            holes: Vec::new(),
        }];
        // Sharing a corner, and lying along an edge.
        let corner = vec![rv(0.0, 0.0), rv(0.0, 3.0), rv(3.0, 3.0)];
        place_hole(&geo, &mut comps, corner).unwrap();
        let along = vec![rv(5.0, 10.0), rv(5.0, 7.0), rv(8.0, 7.0), rv(8.0, 10.0)];
        place_hole(&geo, &mut comps, along).unwrap();
        assert_eq!(comps[0].holes.len(), 2);
    }

    #[test]
    fn a_planar_face_whose_hole_touches_the_boundary_is_still_meshed() {
        let mut b = B::new();
        let o = [
            v(&mut b, [0.0, 0.0, 0.0]),
            v(&mut b, [4.0, 0.0, 0.0]),
            v(&mut b, [4.0, 4.0, 0.0]),
            v(&mut b, [0.0, 4.0, 0.0]),
        ];
        let q = [v(&mut b, [2.0, 1.0, 0.0]), v(&mut b, [1.0, 2.0, 0.0])];
        let outer: Vec<(u32, bool)> = (0..4)
            .map(|i| (line(&mut b, o[i], o[(i + 1) % 4]), false))
            .collect();
        let hole = [
            (line(&mut b, o[0], q[0]), false),
            (line(&mut b, q[0], q[1]), false),
            (line(&mut b, q[1], o[0]), false),
        ];
        let l0 = lp(&mut b, &outer);
        let l1 = lp(&mut b, &hole);
        face(
            &mut b,
            Surface::Plane {
                origin: Vec3::zero(),
                normal: Vec3::unit_z(),
            },
            vec![l0, l1],
            false,
        );
        let (m, rep) = b.tessellate_with_report(&TessellationOptions::default());
        assert_eq!(rep.meshed, 1, "{:?}", rep.skipped);
        assert!((area(&m) - (16.0 - 1.5)).abs() < 1e-9, "{}", area(&m));
    }

    /// The shape of cheese.stp's face 5: a sphere patch from the south pole up to a
    /// loop that goes once round and has two lobes, the left one overhanging the
    /// loop's own starting meridian (u runs 0.3466 .. 0.3594 .. back). Cut on the
    /// vertical line through the loop's first vertex, the region crosses itself.
    fn overhanging_loop() -> (Geo, LoopMap) {
        let geo = Geo::Sphere(Frame::new([0.0; 3], [0.0, 0.0, 1.0]), 1.0);
        let uv: [[f64; 2]; 36] = [
            [6.642549184432583, -0.038850332278045026],
            [6.495149709789452, -0.15441827326789628],
            [6.34807349463311, -0.273706612681238],
            [6.196933316505204, -0.3941372227972039],
            [6.036501121814164, -0.5129151198024494],
            [5.860427846216646, -0.6266925225789921],
            [5.661185547035827, -0.7311299378224604],
            [5.4309660267767805, -0.8204227773629817],
            [5.16493528749993, -0.8871514295243311],
            [4.867547449985435, -0.9233230588804207],
            [4.557230510783945, -0.9233230588804207],
            [4.259842673269449, -0.8871514295243311],
            [3.9938119339926006, -0.8204227773629824],
            [3.7635924137335524, -0.7311299378224604],
            [3.564350114552733, -0.6266925225789921],
            [3.388276838955215, -0.5129151198024495],
            [3.227844644264176, -0.39413722279720437],
            [3.076704466136271, -0.2737066126812388],
            [2.929628250979928, -0.1544182732678965],
            [2.7822287763367965, -0.03885033227804501],
            [2.794988720346285, -0.22204645183329852],
            [2.7950414430838446, -0.405677619780051],
            [2.7798287053316844, -0.5888239640678363],
            [2.742750134245641, -0.7701945852223226],
            [2.6685602255756664, -0.9474020611940729],
            [2.5198977844180948, -1.1147936702700885],
            [2.2001591210580767, -1.2555763819953776],
            [1.5707963267948974, -1.3195090783267607],
            [0.9414335325317182, -1.2555763819953776],
            [0.6216948691716988, -1.1147936702700885],
            [0.47303242801412715, -0.9474020611940732],
            [0.3988425193441527, -0.7701945852223231],
            [0.3617639482581092, -0.5888239640678367],
            [0.3465512105059485, -0.4056776197800519],
            [0.34660393324350824, -0.22204645183329882],
            [0.35936387725299657, -0.038850332278045026],
        ];
        let ring: Vec<Rv> = uv
            .iter()
            .map(|p| Rv {
                u: p[0],
                v: p[1],
                pos: geo.eval(p[0], p[1]),
            })
            .collect();
        (
            geo,
            LoopMap {
                ring,
                wu: -1,
                wv: 0,
            },
        )
    }

    fn is_simple(ring: &[Rv]) -> bool {
        let n = ring.len();
        let p = |i: usize| [ring[i % n].u, ring[i % n].v];
        for i in 0..n {
            for j in i + 2..n {
                if i == 0 && j == n - 1 {
                    continue;
                }
                if seg_cross(p(i), p(i + 1), p(j), p(j + 1)) {
                    return false;
                }
            }
        }
        true
    }

    #[test]
    fn a_wrapped_loop_is_cut_where_it_does_not_overhang_the_cut() {
        let (geo, map) = overhanging_loop();
        // The first vertex is on the overhang; the chosen cut must not be.
        assert_ne!(seam_crossings(&map, 0), 1, "the test shape must overhang");
        let comps = assemble(&geo, &[map], 0.2).unwrap();
        assert_eq!(comps.len(), 1);
        assert!(is_simple(&comps[0].outer), "the region crosses itself");
    }

    #[test]
    fn a_sphere_face_with_an_overhanging_loop_meshes_to_its_area() {
        let (geo, map) = overhanging_loop();
        let mut comps = assemble(&geo, &[map], 0.2).unwrap();
        let comp = comps.remove(0);
        let poly: Vec<P2> = comp.outer.iter().map(|r| [r.u, r.v]).collect();
        let work = Cell::new(FACE_WORK);
        let ids: Vec<u32> = (0..poly.len() as u32).collect();
        let tris = ear_clip(&ids, &poly, 0.0, &work).unwrap();
        let got: f64 = tris
            .iter()
            .map(|t| {
                0.5 * orient(
                    poly[t[0] as usize],
                    poly[t[1] as usize],
                    poly[t[2] as usize],
                )
            })
            .sum();
        let want = signed_area(&poly);
        assert!((got - want).abs() < 1e-9 * want.abs(), "{got} vs {want}");
    }

    #[test]
    fn the_whole_overhanging_face_goes_through_the_driver() {
        // Same shape, end to end: sphere face bounded by a many-sided loop of line edges
        // whose vertices are the lobes' points on the unit sphere.
        let (geo, map) = overhanging_loop();
        let mut b = B::new();
        let vs: Vec<u32> = map.ring.iter().map(|r| v(&mut b, r.pos)).collect();
        // The loop as listed has the face on its right; list it the other way round.
        let n = vs.len();
        let es: Vec<(u32, bool)> = (0..n)
            .map(|i| (line(&mut b, vs[i], vs[(i + 1) % n]), false))
            .collect();
        let l = lp(&mut b, &es);
        face(
            &mut b,
            Surface::Sphere {
                centre: Vec3::zero(),
                radius: 1.0,
            },
            vec![l],
            false,
        );
        let _ = geo;
        let (_, rep) = b.tessellate_with_report(&TessellationOptions::default());
        // A face this model can only guess the side of must still never be reported as
        // a self-touching boundary.
        for (_, why) in &rep.skipped {
            assert!(!why.contains("touches itself"), "{why}");
        }
    }
}
