//! NURBS curves and surfaces.
//!
//! ## Why the engine carries exact surfaces at all
//!
//! Because the programs on either side of it disagree about what a model *is*.
//! A renderer, a physics engine and a slicer want triangles. A CAD kernel, a
//! CMM inspection routine and a CNC toolpath generator want the exact surface,
//! and tessellating before handing it over throws away the only thing they can
//! work with. An engine that converted everything to triangles on import would
//! be a lossy gate between the two halves of its own users.
//!
//! So a document can hold both, tessellation is an explicit operation with a
//! stated tolerance, and the exact surface survives a round trip.
//!
//! ## Differentiability
//!
//! Evaluation is de Boor's algorithm, which is a fixed sequence of linear
//! interpolations once the knot span is known. The span is found by comparison,
//! so it does not record on the tape; everything after it does. That means the
//! derivative of a surface point with respect to its control points and weights
//! falls out of the same code that evaluates it — and control points are exactly
//! the handles a generative model or a shape optimiser wants to move.

use crate::mesh::Mesh;
use igc_autodiff::Scalar;
use igc_core::{IronError, Result, Vec3};
use serde::{Deserialize, Serialize};

/// A non-decreasing knot vector.
///
/// Stored as plain numbers with validation at construction rather than as an
/// opaque type, because every CAD format writes them out verbatim and a reader
/// that cannot express what the file contains is of no use.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct KnotVector<S: Scalar = f64> {
    pub values: Vec<S>,
}

impl<S: Scalar> KnotVector<S> {
    /// Validate and wrap a knot sequence.
    pub fn new(values: Vec<S>) -> Result<Self> {
        if values.windows(2).any(|w| w[1].value() < w[0].value()) {
            return Err(IronError::invalid_geometry(
                "knot vector must be non-decreasing",
            ));
        }
        if values.iter().any(|k| !k.is_finite()) {
            return Err(IronError::invalid_geometry(
                "knot vector contains a non-finite value",
            ));
        }
        Ok(Self { values })
    }

    /// The clamped uniform knot vector for `count` control points of `degree`.
    ///
    /// Clamped — the first and last knots repeated `degree + 1` times — because
    /// that is what makes the curve pass through its end control points, which
    /// is what every interchange format and every user expects. An unclamped
    /// curve starts somewhere in the middle of its own control polygon.
    pub fn clamped_uniform(count: usize, degree: usize) -> Self {
        let total = count + degree + 1;
        // `degree + 1` clamped knots at each end, and the remaining
        // `count - degree - 1` spread evenly across the open interval.
        let interior = count.saturating_sub(degree + 1);
        let spans = interior + 1;

        let mut values = Vec::with_capacity(total);
        // Clamped at `total` so that an under-specified control net — fewer
        // points than the degree needs — still yields a well-formed,
        // non-decreasing vector of the right length. It describes no valid
        // curve, and `NurbsCurve::validate` says so with a message about the
        // control points, which is the actual mistake; panicking here would
        // report it as a knot problem instead.
        values.extend(std::iter::repeat_n(S::ZERO, (degree + 1).min(total)));
        for i in 1..=interior {
            values.push(S::from_f64(i as f64 / spans as f64));
        }
        while values.len() < total {
            values.push(S::ONE);
        }
        values.truncate(total);
        Self { values }
    }

    pub fn len(&self) -> usize {
        self.values.len()
    }

    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// The parameter interval on which the curve is defined.
    pub fn domain(&self, degree: usize) -> (S, S) {
        let last = self.values.len() - degree - 1;
        (self.values[degree], self.values[last])
    }

    /// Index of the span containing `t`.
    ///
    /// Binary search, clamped into the valid range. Because the result is an
    /// index rather than a number, it contributes nothing to the tape — the
    /// derivative that follows is the derivative of the polynomial piece `t`
    /// actually landed in, which is correct everywhere except exactly on a knot.
    pub fn span(&self, degree: usize, t: S) -> usize {
        let n = self.values.len() - degree - 1;
        let t = t.value();
        if t >= self.values[n].value() {
            return n - 1;
        }
        if t <= self.values[degree].value() {
            return degree;
        }
        let (mut lo, mut hi) = (degree, n);
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if t < self.values[mid].value() {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        lo
    }
}

/// A NURBS curve.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NurbsCurve<S: Scalar = f64> {
    pub degree: usize,
    pub control_points: Vec<Vec3<S>>,
    /// One weight per control point. All ones gives a plain B-spline.
    pub weights: Vec<S>,
    pub knots: KnotVector<S>,
}

impl<S: Scalar> NurbsCurve<S> {
    /// A curve with explicit weights.
    pub fn new(
        degree: usize,
        control_points: Vec<Vec3<S>>,
        weights: Vec<S>,
        knots: KnotVector<S>,
    ) -> Result<Self> {
        let curve = Self {
            degree,
            control_points,
            weights,
            knots,
        };
        curve.validate()?;
        Ok(curve)
    }

    /// A non-rational B-spline through the given control polygon.
    pub fn b_spline(degree: usize, control_points: Vec<Vec3<S>>) -> Result<Self> {
        let n = control_points.len();
        let knots = KnotVector::clamped_uniform(n, degree);
        Self::new(degree, control_points, vec![S::ONE; n], knots)
    }

    pub fn validate(&self) -> Result<()> {
        let n = self.control_points.len();
        if self.degree == 0 {
            return Err(IronError::invalid_geometry(
                "curve degree must be at least 1",
            ));
        }
        if n <= self.degree {
            return Err(IronError::invalid_geometry(format!(
                "a degree-{} curve needs more than {} control points, found {n}",
                self.degree, self.degree
            )));
        }
        if self.weights.len() != n {
            return Err(IronError::invalid_geometry(format!(
                "{n} control points but {} weights",
                self.weights.len()
            )));
        }
        if self.weights.iter().any(|w| w.value() <= 0.0) {
            // A zero or negative weight puts a pole in the rational basis: the
            // curve shoots to infinity at some parameter rather than merely
            // bulging, and every tessellation of it is garbage.
            return Err(IronError::invalid_geometry(
                "NURBS weights must be strictly positive",
            ));
        }
        if self.knots.len() != n + self.degree + 1 {
            return Err(IronError::invalid_geometry(format!(
                "a degree-{} curve with {n} control points needs {} knots, found {}",
                self.degree,
                n + self.degree + 1,
                self.knots.len()
            )));
        }
        Ok(())
    }

    pub fn domain(&self) -> (S, S) {
        self.knots.domain(self.degree)
    }

    /// Evaluate the curve at parameter `t`.
    ///
    /// De Boor's algorithm on homogeneous control points, then a perspective
    /// divide. Working in homogeneous coordinates is what makes the rational
    /// case cost the same as the polynomial one, and — more to the point here —
    /// keeps the whole evaluation to multiplies, adds and one divide, all of
    /// which differentiate cleanly.
    pub fn evaluate(&self, t: S) -> Vec3<S> {
        let (point, w) = self.evaluate_homogeneous(t);
        if w.value().abs() > 0.0 {
            point / w
        } else {
            point
        }
    }

    /// The curve at `t` in homogeneous form: the weighted point and its
    /// weight, before the projective divide. A rational surface combines rows
    /// in this form, so weights that vary across rows still count.
    fn evaluate_homogeneous(&self, t: S) -> (Vec3<S>, S) {
        let p = self.degree;
        let span = self.knots.span(p, t);
        let knots = &self.knots.values;

        // Homogeneous control points for the active span.
        let mut d: Vec<(Vec3<S>, S)> = (0..=p)
            .map(|j| {
                let i = span - p + j;
                let w = self.weights[i];
                (self.control_points[i] * w, w)
            })
            .collect();

        for r in 1..=p {
            for j in (r..=p).rev() {
                let i = span - p + j;
                let denom = knots[i + p + 1 - r] - knots[i];
                let a = if denom.value().abs() > 0.0 {
                    (t - knots[i]) / denom
                } else {
                    // A repeated knot collapses the interval. The limit is the
                    // right-hand control point, which is what a zero alpha
                    // selects — and which is how a clamped curve reaches its
                    // endpoint exactly.
                    S::ZERO
                };
                let (prev, prev_w) = d[j - 1];
                let (cur, cur_w) = d[j];
                d[j] = (prev.lerp(cur, a), prev_w.lerp(cur_w, a));
            }
        }

        d[p]
    }

    /// First derivative with respect to the curve parameter, by finite
    /// difference on the parameter only.
    ///
    /// The analytic derivative of a rational curve needs the quotient rule over
    /// separately differentiated numerator and denominator — correct, but a
    /// second algorithm to keep in step with the first. A central difference in
    /// `t` is exact to within the step for the smooth interior, and — this is
    /// the part that matters here — it is *still* exactly differentiable with
    /// respect to the control points and weights, because it is a difference of
    /// two recorded evaluations.
    pub fn tangent(&self, t: S) -> Vec3<S> {
        let (lo, hi) = self.domain();
        let h = S::from_f64((hi.value() - lo.value()).abs().max(1.0) * 1e-6);
        let a = self.evaluate((t - h).max(lo));
        let b = self.evaluate((t + h).min(hi));
        let span = (t + h).min(hi) - (t - h).max(lo);
        if span.value().abs() > 0.0 {
            (b - a) / span
        } else {
            Vec3::zero()
        }
    }

    /// Sample the curve into a polyline of `samples` points.
    pub fn tessellate(&self, samples: usize) -> Vec<Vec3<S>> {
        let samples = samples.max(2);
        let (lo, hi) = self.domain();
        (0..samples)
            .map(|i| {
                let u = S::from_f64(i as f64 / (samples - 1) as f64);
                self.evaluate(lo.lerp(hi, u))
            })
            .collect()
    }
}

/// A NURBS surface: a tensor product of two curve bases.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NurbsSurface<S: Scalar = f64> {
    pub degree_u: usize,
    pub degree_v: usize,
    /// Control net, `count_u * count_v` points in row-major `u`-major order.
    pub control_points: Vec<Vec3<S>>,
    pub weights: Vec<S>,
    pub count_u: usize,
    pub count_v: usize,
    pub knots_u: KnotVector<S>,
    pub knots_v: KnotVector<S>,
}

impl<S: Scalar> NurbsSurface<S> {
    pub fn validate(&self) -> Result<()> {
        let expected = self.count_u * self.count_v;
        if self.control_points.len() != expected {
            return Err(IronError::invalid_geometry(format!(
                "a {}x{} control net needs {expected} points, found {}",
                self.count_u,
                self.count_v,
                self.control_points.len()
            )));
        }
        if self.weights.len() != expected {
            return Err(IronError::invalid_geometry(
                "surface weights must match the control net",
            ));
        }
        if self.knots_u.len() != self.count_u + self.degree_u + 1
            || self.knots_v.len() != self.count_v + self.degree_v + 1
        {
            return Err(IronError::invalid_geometry(
                "surface knot vectors do not match their control counts",
            ));
        }
        Ok(())
    }

    /// A non-rational surface over a regular control net.
    pub fn b_spline(
        degree_u: usize,
        degree_v: usize,
        count_u: usize,
        count_v: usize,
        control_points: Vec<Vec3<S>>,
    ) -> Result<Self> {
        let s = Self {
            degree_u,
            degree_v,
            weights: vec![S::ONE; control_points.len()],
            control_points,
            count_u,
            count_v,
            knots_u: KnotVector::clamped_uniform(count_u, degree_u),
            knots_v: KnotVector::clamped_uniform(count_v, degree_v),
        };
        s.validate()?;
        Ok(s)
    }

    fn row(&self, i: usize) -> NurbsCurve<S> {
        let start = i * self.count_v;
        NurbsCurve {
            degree: self.degree_v,
            control_points: self.control_points[start..start + self.count_v].to_vec(),
            weights: self.weights[start..start + self.count_v].to_vec(),
            knots: self.knots_v.clone(),
        }
    }

    /// Evaluate the surface at `(u, v)`.
    ///
    /// By evaluating each `u`-row as a curve in `v`, then a curve through those
    /// results in `u`. Slower than a direct basis-function evaluation, and
    /// chosen anyway: it reuses one tested evaluator instead of maintaining a
    /// second.
    ///
    /// The rows are combined in homogeneous form: each row's weighted point and
    /// weight become a control point and weight of the curve in `u`. Dividing
    /// within each row first and then combining unweighted, as this once did,
    /// is right only when the weights do not vary along `u`, and puts a
    /// rational patch curved in `u` (an arc swept along `v`) off its surface.
    pub fn evaluate(&self, u: S, v: S) -> Vec3<S> {
        let mut control_points = Vec::with_capacity(self.count_u);
        let mut weights = Vec::with_capacity(self.count_u);
        for i in 0..self.count_u {
            let (point, w) = self.row(i).evaluate_homogeneous(v);
            if w.value().abs() > 0.0 {
                control_points.push(point / w);
                weights.push(w);
            } else {
                // A zero weight has no projective point; keep the row's
                // weighted point unweighted rather than divide by zero.
                control_points.push(point);
                weights.push(S::ONE);
            }
        }
        let spine = NurbsCurve {
            degree: self.degree_u,
            weights,
            control_points,
            knots: self.knots_u.clone(),
        };
        spine.evaluate(u)
    }

    pub fn domain_u(&self) -> (S, S) {
        self.knots_u.domain(self.degree_u)
    }

    pub fn domain_v(&self) -> (S, S) {
        self.knots_v.domain(self.degree_v)
    }

    /// Unit surface normal at `(u, v)`, or `None` at a degenerate point such as
    /// the apex of a collapsed patch.
    pub fn normal(&self, u: S, v: S) -> Option<Vec3<S>> {
        let (u0, u1) = self.domain_u();
        let (v0, v1) = self.domain_v();
        let hu = S::from_f64((u1.value() - u0.value()).abs().max(1.0) * 1e-5);
        let hv = S::from_f64((v1.value() - v0.value()).abs().max(1.0) * 1e-5);

        let du = self.evaluate((u + hu).min(u1), v) - self.evaluate((u - hu).max(u0), v);
        let dv = self.evaluate(u, (v + hv).min(v1)) - self.evaluate(u, (v - hv).max(v0));
        du.cross(dv).try_normalize(S::from_f64(1e-20))
    }

    /// Tessellate into a quad mesh of `(nu + 1) x (nv + 1)` vertices.
    ///
    /// A uniform grid in parameter space, not in arc length. Adaptive
    /// tessellation to a chord-height tolerance is a genuinely better answer and
    /// belongs in `igc-ops`, where it can see the tolerance the document is
    /// working to; this is the predictable one that a caller can reason about.
    pub fn tessellate(&self, nu: usize, nv: usize) -> Mesh<S> {
        let nu = nu.max(1);
        let nv = nv.max(1);
        let (u0, u1) = self.domain_u();
        let (v0, v1) = self.domain_v();

        let mut positions = Vec::with_capacity((nu + 1) * (nv + 1));
        for i in 0..=nu {
            let u = u0.lerp(u1, S::from_f64(i as f64 / nu as f64));
            for j in 0..=nv {
                let v = v0.lerp(v1, S::from_f64(j as f64 / nv as f64));
                positions.push(self.evaluate(u, v));
            }
        }

        let at = |i: usize, j: usize| (i * (nv + 1) + j) as u32;
        let mut indices = Vec::with_capacity(nu * nv * 4);
        for i in 0..nu {
            for j in 0..nv {
                indices.extend_from_slice(&[
                    at(i, j),
                    at(i + 1, j),
                    at(i + 1, j + 1),
                    at(i, j + 1),
                ]);
            }
        }
        Mesh::from_polygons(positions, indices, &vec![4u32; nu * nv]).with_name("nurbs_surface")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_autodiff::{Tape, Var};

    fn approx(a: Vec3<f64>, b: Vec3<f64>, tol: f64) {
        assert!((a - b).length() < tol, "{a:?} != {b:?}");
    }

    #[test]
    fn a_clamped_curve_interpolates_its_end_points() {
        let pts = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 2.0, 0.0),
            Vec3::new(3.0, 2.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
        ];
        let curve = NurbsCurve::b_spline(3, pts.clone()).unwrap();
        let (lo, hi) = curve.domain();
        approx(curve.evaluate(lo), pts[0], 1e-12);
        approx(curve.evaluate(hi), pts[3], 1e-12);
    }

    #[test]
    fn a_degree_one_curve_is_its_control_polygon() {
        let pts = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        ];
        let curve = NurbsCurve::b_spline(1, pts.clone()).unwrap();
        let (lo, hi) = curve.domain();
        approx(curve.evaluate(lo.lerp(hi, 0.5)), pts[1], 1e-12);
        approx(
            curve.evaluate(lo.lerp(hi, 0.25)),
            Vec3::new(0.5, 0.0, 0.0),
            1e-12,
        );
    }

    #[test]
    fn a_rational_quarter_circle_is_exactly_circular() {
        // The standard weighted representation: a degree-2 curve with a corner
        // control point weighted by cos(45 degrees) traces an exact arc, which a
        // polynomial spline cannot do at all.
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let curve = NurbsCurve::new(
            2,
            vec![
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(1.0, 1.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            ],
            vec![1.0, w, 1.0],
            KnotVector::new(vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]).unwrap(),
        )
        .unwrap();

        for i in 0..=10 {
            let t = i as f64 / 10.0;
            let p = curve.evaluate(t);
            assert!(
                (p.length() - 1.0).abs() < 1e-12,
                "t = {t} gave radius {}",
                p.length()
            );
        }
    }

    /// A quarter cylinder of radius 1 and height 1, its arc along `u` when
    /// `arc_in_u`, along `v` otherwise.
    fn quarter_cylinder(arc_in_u: bool) -> NurbsSurface<f64> {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let arc = [(1.0, 0.0, 1.0), (1.0, 1.0, w), (0.0, 1.0, 1.0)];
        let mut control_points = Vec::new();
        let mut weights = Vec::new();
        if arc_in_u {
            for &(x, y, wt) in &arc {
                for z in [0.0, 1.0] {
                    control_points.push(Vec3::new(x, y, z));
                    weights.push(wt);
                }
            }
        } else {
            for z in [0.0, 1.0] {
                for &(x, y, wt) in &arc {
                    control_points.push(Vec3::new(x, y, z));
                    weights.push(wt);
                }
            }
        }
        let quadratic = KnotVector::new(vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]).unwrap();
        let linear = KnotVector::new(vec![0.0, 0.0, 1.0, 1.0]).unwrap();
        let (degree_u, degree_v, count_u, count_v, knots_u, knots_v) = if arc_in_u {
            (2, 1, 3, 2, quadratic, linear)
        } else {
            (1, 2, 2, 3, linear, quadratic)
        };
        let surface = NurbsSurface {
            degree_u,
            degree_v,
            control_points,
            weights,
            count_u,
            count_v,
            knots_u,
            knots_v,
        };
        surface.validate().unwrap();
        surface
    }

    #[test]
    fn a_rational_surface_is_exact_whichever_way_its_weights_vary() {
        // Weights varying along `u` once evaluated wrongly: each `v` row was
        // divided by its own weight before the rows were combined unweighted.
        for arc_in_u in [true, false] {
            let s = quarter_cylinder(arc_in_u);
            for i in 0..=8 {
                for j in 0..=8 {
                    let (a, b) = (i as f64 / 8.0, j as f64 / 8.0);
                    let p = s.evaluate(a, b);
                    let r = (p.x() * p.x() + p.y() * p.y()).sqrt();
                    assert!(
                        (r - 1.0).abs() < 1e-12,
                        "arc_in_u {arc_in_u}: ({a}, {b}) gave radius {r}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_non_positive_weight_is_rejected() {
        let err = NurbsCurve::new(
            2,
            vec![Vec3::zero(); 3],
            vec![1.0, 0.0, 1.0],
            KnotVector::new(vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]).unwrap(),
        )
        .unwrap_err();
        assert!(err.to_string().contains("positive"), "{err}");
    }

    #[test]
    fn a_decreasing_knot_vector_is_rejected() {
        let err = KnotVector::new(vec![0.0, 1.0, 0.5]).unwrap_err();
        assert!(err.to_string().contains("non-decreasing"), "{err}");
    }

    #[test]
    fn too_few_control_points_for_the_degree_is_rejected() {
        let err = NurbsCurve::b_spline(3, vec![Vec3::<f64>::zero(); 3]).unwrap_err();
        assert!(err.to_string().contains("control points"), "{err}");
    }

    #[test]
    fn a_planar_control_net_produces_a_planar_surface() {
        let mut pts = Vec::new();
        for i in 0..4 {
            for j in 0..4 {
                pts.push(Vec3::new(i as f64, 0.0, j as f64));
            }
        }
        let s = NurbsSurface::b_spline(3, 3, 4, 4, pts).unwrap();

        for i in 0..=4 {
            for j in 0..=4 {
                let p = s.evaluate(i as f64 / 4.0, j as f64 / 4.0);
                assert!(p.y().abs() < 1e-12, "{p:?} left the plane");
            }
        }
        let n = s.normal(0.5, 0.5).unwrap();
        assert!((n.y().abs() - 1.0).abs() < 1e-6, "{n:?}");
    }

    #[test]
    fn tessellating_a_surface_gives_a_valid_quad_mesh() {
        let mut pts = Vec::new();
        for i in 0..4 {
            for j in 0..4 {
                // A saddle, so the mesh is genuinely curved.
                let (x, z) = (i as f64, j as f64);
                pts.push(Vec3::new(x, x * z * 0.2, z));
            }
        }
        let s = NurbsSurface::b_spline(3, 3, 4, 4, pts).unwrap();
        let mesh = s.tessellate(6, 6);

        mesh.validate().unwrap();
        assert_eq!(mesh.num_faces(), 36);
        assert!(!mesh.is_triangulated(), "quads are preserved");
        assert!(mesh.surface_area() > 0.0);
        assert!(mesh.triangulated().validate().is_ok());
    }

    #[test]
    fn a_surface_point_is_differentiable_with_respect_to_its_control_points() {
        // The property that makes this usable as a generative representation:
        // move a control point, see where the surface goes.
        let _scope = Tape::scope();
        let mut pts: Vec<Vec3<Var>> = Vec::new();
        let mut handle = None;
        for i in 0..4 {
            for j in 0..4 {
                let y = if (i, j) == (1, 1) {
                    let v = Var::variable(0.0);
                    handle = Some(v);
                    v
                } else {
                    Var::constant(0.0)
                };
                pts.push(Vec3::new(
                    Var::constant(i as f64),
                    y,
                    Var::constant(j as f64),
                ));
            }
        }
        let handle = handle.unwrap();
        let s = NurbsSurface::b_spline(3, 3, 4, 4, pts).unwrap();

        let g = s
            .evaluate(Var::constant(0.3), Var::constant(0.3))
            .y()
            .backward();
        let influence = g.wrt(handle);
        assert!(
            influence > 0.05,
            "a nearby control point should visibly move the surface, got {influence}"
        );

        // And a point far away in parameter space is barely affected, because
        // the B-spline basis has local support.
        let g_far = s
            .evaluate(Var::constant(0.95), Var::constant(0.95))
            .y()
            .backward();
        assert!(
            g_far.wrt(handle).abs() < influence * 0.05,
            "basis support is not local: {} vs {influence}",
            g_far.wrt(handle)
        );
    }

    #[test]
    fn tangent_points_along_a_straight_curve() {
        let curve =
            NurbsCurve::b_spline(1, vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0)])
                .unwrap();
        let t = curve.tangent(0.5).normalize_or(Vec3::zero());
        approx(t, Vec3::unit_x(), 1e-6);
    }
}
