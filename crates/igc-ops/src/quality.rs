//! Element quality: whether a mesh is fit for a solver.
//!
//! ## Why watertight is not enough
//!
//! A mesh can be closed, manifold, consistently wound and still useless to an
//! FEA or CFD solver. What those need is *element quality*: a sliver triangle
//! with a one-degree angle produces a stiffness matrix row that is orders of
//! magnitude out of scale with its neighbours, and the solve either fails to
//! converge or converges to something wrong. A CFD mesh with high skewness
//! produces spurious diffusion at exactly the cells where the gradient matters.
//!
//! Neither shows up in a topology report, and neither is visible by looking at
//! the model. So this module measures it.
//!
//! ## The metrics, and why these ones
//!
//! Every metric here is **normalised**, so a number means the same thing
//! whatever the model's size — the same reasoning as
//! [`igc_core::Tolerance`]. Raw edge lengths would not be comparable between a
//! bridge and a MEMS die.
//!
//! - [`TriangleQuality::shape`] is the mean ratio, `1` for an equilateral
//!   triangle and approaching `0` as it degenerates. It is smooth, which is what
//!   lets it be an optimisation target rather than only a report.
//! - [`TriangleQuality::skewness`] is equiangle skew, `0` for equilateral and
//!   `1` for degenerate. It is what CFD practitioners actually quote, and its
//!   thresholds are widely agreed.
//! - [`TriangleQuality::aspect_ratio`] is `1` for equilateral and grows without
//!   bound. It is what structural codes quote.
//!
//! All are generic over the scalar type, so mesh quality can be *optimised*, not
//! merely measured. See [`quality_energy`].

use igc_autodiff::{Scalar, scalar::stable_sum};
use igc_core::{Result, Vec3};
use igc_geom::Mesh;

/// How good one triangle is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TriangleQuality<S: Scalar = f64> {
    /// Mean ratio: `1` for equilateral, approaching `0` as it degenerates.
    ///
    /// `4√3·A / (a² + b² + c²)`. Smooth everywhere a triangle has area, which
    /// is what makes it usable as a loss term.
    pub shape: S,
    /// Longest edge over the equilateral equivalent: `1` at best, unbounded.
    pub aspect_ratio: S,
    /// Smallest interior angle, in radians.
    pub min_angle: S,
    /// Largest interior angle, in radians.
    pub max_angle: S,
    /// Equiangle skew: `0` for equilateral, `1` for degenerate.
    pub skewness: S,
    pub area: S,
}

/// The angle at each corner, and the side lengths opposite them.
fn triangle_measures<S: Scalar>(t: &[Vec3<S>; 3]) -> ([S; 3], [S; 3], S) {
    let sides = [
        (t[2] - t[1]).length(), // opposite corner 0
        (t[0] - t[2]).length(),
        (t[1] - t[0]).length(),
    ];

    let mut angles = [S::ZERO; 3];
    for corner in 0..3 {
        let a = t[(corner + 1) % 3] - t[corner];
        let b = t[(corner + 2) % 3] - t[corner];
        let lengths = a.length() * b.length();
        angles[corner] = if lengths.value() > 1e-30 {
            // Clamped before `acos`: rounding can push a dot product a hair
            // outside [-1, 1], and `acos` of that is NaN — which would then
            // propagate into every summary statistic.
            (a.dot(b) / lengths).clamp(-S::ONE, S::ONE).acos()
        } else {
            S::ZERO
        };
    }

    let area = (t[1] - t[0]).cross(t[2] - t[0]).length() * S::half();
    (sides, angles, area)
}

/// Measure one triangle.
pub fn triangle_quality<S: Scalar>(t: &[Vec3<S>; 3]) -> TriangleQuality<S> {
    let (sides, angles, area) = triangle_measures(t);
    let sum_of_squares = sides[0] * sides[0] + sides[1] * sides[1] + sides[2] * sides[2];

    let shape = if sum_of_squares.value() > 1e-30 {
        area * S::from_f64(4.0 * 3f64.sqrt()) / sum_of_squares
    } else {
        S::ZERO
    };

    let longest = sides[0].max(sides[1]).max(sides[2]);
    // The inradius is `area / semi-perimeter`; `2·r·√3` is the side an
    // equilateral triangle with that inradius would have, so the ratio is 1 at
    // best and grows as the triangle stretches.
    let semi_perimeter = (sides[0] + sides[1] + sides[2]) * S::half();
    let equivalent = if semi_perimeter.value() > 1e-30 {
        area / semi_perimeter * S::from_f64(2.0 * 3f64.sqrt())
    } else {
        S::ZERO
    };
    let aspect_ratio = if equivalent.value() > 1e-30 {
        longest / equivalent
    } else {
        // A degenerate triangle has no meaningful ratio; reporting a large
        // finite number keeps summary statistics usable where infinity would
        // make every mean and histogram useless.
        S::from_f64(1e6)
    };

    let min_angle = angles[0].min(angles[1]).min(angles[2]);
    let max_angle = angles[0].max(angles[1]).max(angles[2]);

    // Equiangle skew, against the 60 degrees an equilateral triangle has.
    let ideal = S::from_f64(std::f64::consts::FRAC_PI_3);
    let pi = S::from_f64(std::f64::consts::PI);
    let above = (max_angle - ideal) / (pi - ideal);
    let below = (ideal - min_angle) / ideal;
    let skewness = above.max(below).clamp(S::ZERO, S::ONE);

    TriangleQuality {
        shape,
        aspect_ratio,
        min_angle,
        max_angle,
        skewness,
        area,
    }
}

/// What kind of bad a triangle is.
///
/// Worth distinguishing, because the three have different causes and different
/// fixes. A needle usually comes from a tessellator following a thin feature; a
/// cap from a vertex that should have been welded; a sliver from a boolean or a
/// projection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Defect {
    /// One angle near 180 degrees: a flat triangle with a vertex on its own
    /// opposite edge.
    Cap,
    /// One edge far longer than the others: a long thin triangle.
    Needle,
    /// Almost no area at all.
    Sliver,
}

impl<S: Scalar> TriangleQuality<S> {
    /// The defect this triangle has, if any, at the given quality threshold.
    pub fn defect(&self, threshold: f64) -> Option<Defect> {
        if self.shape.value() >= threshold {
            return None;
        }
        // Ordered by how conclusive each test is: a near-degenerate triangle
        // can satisfy more than one, and the area test is the least ambiguous.
        if self.area.value() <= 1e-20 {
            Some(Defect::Sliver)
        } else if self.max_angle.value() > 2.8 {
            // Above about 160 degrees.
            Some(Defect::Cap)
        } else {
            Some(Defect::Needle)
        }
    }

    pub fn min_angle_degrees(&self) -> f64 {
        self.min_angle.value().to_degrees()
    }

    pub fn max_angle_degrees(&self) -> f64 {
        self.max_angle.value().to_degrees()
    }
}

/// What a whole mesh's element quality looks like.
#[derive(Debug, Clone, PartialEq)]
pub struct QualityReport {
    pub faces: usize,
    /// The worst element's shape quality. This is the number that decides
    /// whether a solve converges, so it leads.
    pub worst_shape: f64,
    pub mean_shape: f64,
    pub worst_skewness: f64,
    pub worst_aspect_ratio: f64,
    pub min_angle_degrees: f64,
    pub max_angle_degrees: f64,
    /// Elements below the threshold the report was taken at.
    pub poor: usize,
    pub threshold: f64,
    pub caps: usize,
    pub needles: usize,
    pub slivers: usize,
    /// How many elements fall in each tenth of the shape-quality range.
    pub histogram: [usize; 10],
}

impl QualityReport {
    /// Whether the mesh is fit to hand to a solver at this report's threshold.
    pub fn is_solver_ready(&self) -> bool {
        self.poor == 0 && self.faces > 0
    }

    /// The fraction of elements that are poor.
    pub fn poor_fraction(&self) -> f64 {
        if self.faces == 0 {
            return 0.0;
        }
        self.poor as f64 / self.faces as f64
    }

    /// A sentence naming the problem, or confirming there is none.
    pub fn summary(&self) -> String {
        if self.faces == 0 {
            return "no elements to measure".to_string();
        }
        if self.is_solver_ready() {
            return format!(
                "{} elements, all above quality {:.2}; worst {:.3}, smallest angle {:.1} degrees",
                self.faces, self.threshold, self.worst_shape, self.min_angle_degrees
            );
        }

        let mut kinds = Vec::new();
        if self.slivers > 0 {
            kinds.push(format!("{} sliver(s)", self.slivers));
        }
        if self.caps > 0 {
            kinds.push(format!("{} cap(s)", self.caps));
        }
        if self.needles > 0 {
            kinds.push(format!("{} needle(s)", self.needles));
        }

        format!(
            "{} of {} elements ({:.1}%) are below quality {:.2}: {}. \
             Worst {:.3}, smallest angle {:.1} degrees, worst skewness {:.2}",
            self.poor,
            self.faces,
            self.poor_fraction() * 100.0,
            self.threshold,
            kinds.join(", "),
            self.worst_shape,
            self.min_angle_degrees,
            self.worst_skewness
        )
    }
}

/// The quality threshold below which most solvers begin to struggle.
///
/// Not a law. Different solvers and different physics tolerate different
/// things, and a structural solve on linear elements is far more forgiving than
/// a CFD solve on the same mesh. It is stated as a constant so that the default
/// is visible and arguable rather than buried in a call.
pub const DEFAULT_THRESHOLD: f64 = 0.3;

/// Measure every element of a mesh.
///
/// Triangulates first, because the metrics are defined for triangles; a quad
/// mesh is therefore reported as the triangles a solver would see.
pub fn quality_report<S: Scalar>(mesh: &Mesh<S>, threshold: f64) -> QualityReport {
    let triangulated = mesh.triangulated();

    let mut report = QualityReport {
        faces: 0,
        worst_shape: 1.0,
        mean_shape: 0.0,
        worst_skewness: 0.0,
        worst_aspect_ratio: 1.0,
        min_angle_degrees: 180.0,
        max_angle_degrees: 0.0,
        poor: 0,
        threshold,
        caps: 0,
        needles: 0,
        slivers: 0,
        histogram: [0; 10],
    };

    let mut total = 0.0f64;
    for f in 0..triangulated.num_faces() {
        let Some(t) = triangulated.triangle(f) else {
            continue;
        };
        let quality = triangle_quality(&t);
        let shape = quality.shape.value();

        report.faces += 1;
        total += shape;
        report.worst_shape = report.worst_shape.min(shape);
        report.worst_skewness = report.worst_skewness.max(quality.skewness.value());
        report.worst_aspect_ratio = report.worst_aspect_ratio.max(quality.aspect_ratio.value());
        report.min_angle_degrees = report.min_angle_degrees.min(quality.min_angle_degrees());
        report.max_angle_degrees = report.max_angle_degrees.max(quality.max_angle_degrees());

        let bucket = ((shape * 10.0) as usize).min(9);
        report.histogram[bucket] += 1;

        match quality.defect(threshold) {
            Some(Defect::Cap) => {
                report.caps += 1;
                report.poor += 1;
            }
            Some(Defect::Needle) => {
                report.needles += 1;
                report.poor += 1;
            }
            Some(Defect::Sliver) => {
                report.slivers += 1;
                report.poor += 1;
            }
            None => {}
        }
    }

    if report.faces > 0 {
        report.mean_shape = total / report.faces as f64;
    } else {
        report.worst_shape = 0.0;
        report.min_angle_degrees = 0.0;
    }
    report
}

/// A differentiable penalty on poor element quality.
///
/// The sum of `(1 - shape)²` over every element, so an equilateral mesh scores
/// zero and a degenerate one scores its element count.
///
/// ## Why squared, and why not the worst element alone
///
/// Minimising the *worst* element is what a mesher really wants, but `max` has
/// a gradient only at the single element attaining it, so an optimiser fixes
/// one triangle at a time and moves nothing else. Squaring the whole population
/// gives every poor element a gradient proportional to how poor it is, which
/// moves them all at once and converges far faster. The worst element is still
/// what [`QualityReport`] reports, because that is what a solver cares about.
pub fn quality_energy<S: Scalar>(mesh: &Mesh<S>) -> S {
    let triangulated = mesh.triangulated();
    stable_sum((0..triangulated.num_faces()).filter_map(|f| {
        let t = triangulated.triangle(f)?;
        let deficit = S::ONE - triangle_quality(&t).shape;
        Some(deficit * deficit)
    }))
}

/// Improve element quality by moving vertices, without changing topology.
///
/// A convenience over [`crate::minimize`] for the common case. The boundary is
/// pinned, because moving it would change the shape rather than the mesh — and
/// changing the shape to please a solver is a decision the caller should make
/// explicitly, not a side effect of asking for better elements.
pub fn improve_quality(
    mesh: &mut Mesh<f64>,
    iterations: usize,
    smoothness: f64,
) -> Result<crate::OptimizeReport> {
    let constraints = crate::Constraints::pinning_boundary(mesh);
    let settings = crate::AdamSettings {
        iterations: iterations.max(1),
        relative_step: 2e-3,
        ..Default::default()
    };

    crate::minimize(mesh, settings, &constraints, |m| {
        let quality = quality_energy(m);
        // A little smoothing alongside: quality alone can be improved by
        // making the surface lumpy in a way that happens to equalise the
        // triangles, and the smoothness term is what stops that.
        let smooth = crate::smooth::laplacian_energy(m);
        Ok(quality + smooth * igc_autodiff::Var::constant(smoothness))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use igc_autodiff::{Tape, Var};
    use igc_geom::primitives;

    fn equilateral() -> [Vec3<f64>; 3] {
        let h = 3f64.sqrt() / 2.0;
        [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.5, h, 0.0),
        ]
    }

    #[test]
    fn an_equilateral_triangle_is_perfect_by_every_metric() {
        let q = triangle_quality(&equilateral());

        assert!((q.shape - 1.0).abs() < 1e-12, "shape {}", q.shape);
        assert!(
            (q.aspect_ratio - 1.0).abs() < 1e-12,
            "aspect {}",
            q.aspect_ratio
        );
        assert!(q.skewness < 1e-12, "skewness {}", q.skewness);
        assert!((q.min_angle_degrees() - 60.0).abs() < 1e-9);
        assert!((q.max_angle_degrees() - 60.0).abs() < 1e-9);
        assert_eq!(q.defect(DEFAULT_THRESHOLD), None);
    }

    #[test]
    fn scaling_a_triangle_does_not_change_its_quality() {
        // The property that makes these numbers comparable between a bridge and
        // a MEMS die.
        let base = equilateral();
        for scale in [1e-6, 1.0, 1e6] {
            let scaled = [base[0] * scale, base[1] * scale, base[2] * scale];
            let q = triangle_quality(&scaled);
            assert!(
                (q.shape - 1.0).abs() < 1e-9,
                "at scale {scale}: {}",
                q.shape
            );
            assert!((q.aspect_ratio - 1.0).abs() < 1e-9);
        }
    }

    #[test]
    fn a_needle_is_recognised_as_a_needle() {
        // A thin wedge. The apex angle is small and no angle is near 180, which
        // is what separates a needle from a cap: the third vertex is off the
        // end of the long edge rather than sitting on the middle of it.
        let needle = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(100.0, 0.0, 0.0),
            Vec3::new(100.0, 1.0, 0.0),
        ];
        let q = triangle_quality(&needle);

        assert!(q.shape < 0.1, "shape {}", q.shape);
        assert!(q.aspect_ratio > 10.0, "aspect {}", q.aspect_ratio);
        assert!(q.min_angle_degrees() < 2.0);
        assert!(
            q.max_angle_degrees() < 160.0,
            "not a cap: {}",
            q.max_angle_degrees()
        );
        assert_eq!(q.defect(DEFAULT_THRESHOLD), Some(Defect::Needle));
    }

    #[test]
    fn a_cap_is_recognised_as_a_cap() {
        // A vertex sitting almost on its own opposite edge.
        let cap = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(5.0, 0.02, 0.0),
        ];
        let q = triangle_quality(&cap);

        assert!(
            q.max_angle_degrees() > 160.0,
            "max angle {}",
            q.max_angle_degrees()
        );
        assert_eq!(q.defect(DEFAULT_THRESHOLD), Some(Defect::Cap));
    }

    #[test]
    fn a_degenerate_triangle_produces_finite_numbers() {
        // Collinear points, which a boolean or a projection produces routinely.
        // Every metric must stay finite or the summary statistics are ruined.
        let flat = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
        ];
        let q = triangle_quality(&flat);

        assert!(q.shape.is_finite() && q.shape < 1e-9);
        assert!(q.aspect_ratio.is_finite());
        assert!(q.skewness.is_finite() && q.skewness <= 1.0);
        assert!(q.min_angle.is_finite() && q.max_angle.is_finite());
        assert_eq!(q.defect(DEFAULT_THRESHOLD), Some(Defect::Sliver));
    }

    #[test]
    fn a_coincident_triangle_does_not_produce_nan() {
        let point = [Vec3::<f64>::zero(); 3];
        let q = triangle_quality(&point);
        assert!(q.shape.is_finite());
        assert!(q.min_angle.is_finite());
        assert!(q.skewness.is_finite());
    }

    #[test]
    fn skewness_runs_from_zero_to_one() {
        assert!(triangle_quality(&equilateral()).skewness < 1e-12);

        let bad = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.5, 1e-9, 0.0),
        ];
        assert!(triangle_quality(&bad).skewness > 0.99);
    }

    #[test]
    fn a_report_names_what_is_wrong_and_what_is_right() {
        let good = primitives::sphere_mesh::<f64>(1.0, 24, 12);
        let report = quality_report(&good, DEFAULT_THRESHOLD);

        assert_eq!(report.faces, good.triangulated().num_faces());
        assert!(report.mean_shape > 0.5, "{}", report.summary());
        assert!(report.histogram.iter().sum::<usize>() == report.faces);
        assert!(report.min_angle_degrees > 0.0);
    }

    #[test]
    fn a_mesh_with_slivers_is_reported_as_not_solver_ready() {
        let mut mesh = primitives::plane_mesh::<f64>(10.0, 10.0, 4, 4);
        // Drag one vertex almost onto its neighbour, creating needles around it.
        mesh.positions[6] = mesh.positions[7] + Vec3::new(1e-4, 0.0, 0.0);

        let report = quality_report(&mesh, DEFAULT_THRESHOLD);

        assert!(!report.is_solver_ready(), "{}", report.summary());
        assert!(report.poor > 0);
        assert!(report.worst_shape < DEFAULT_THRESHOLD);
        assert!(
            report.summary().contains("below quality"),
            "{}",
            report.summary()
        );
    }

    #[test]
    fn a_clean_mesh_is_solver_ready() {
        let plane = primitives::plane_mesh::<f64>(4.0, 4.0, 4, 4);
        let report = quality_report(&plane, DEFAULT_THRESHOLD);

        assert!(report.is_solver_ready(), "{}", report.summary());
        assert_eq!(report.poor, 0);
        assert!(
            report.summary().contains("all above"),
            "{}",
            report.summary()
        );
    }

    #[test]
    fn an_empty_mesh_reports_nothing_rather_than_dividing_by_zero() {
        let report = quality_report(&Mesh::<f64>::new(), DEFAULT_THRESHOLD);
        assert_eq!(report.faces, 0);
        assert_eq!(report.summary(), "no elements to measure");
        assert!(!report.is_solver_ready());
        assert_eq!(report.poor_fraction(), 0.0);
    }

    #[test]
    fn quality_is_differentiable() {
        // The property that lets element quality be an optimisation target
        // rather than only a report.
        let _scope = Tape::scope();
        let mut source = primitives::plane_mesh::<f64>(4.0, 4.0, 4, 4);
        source.positions[12] += Vec3::new(0.9, 0.0, 0.9);

        let (mesh, params) = source.as_variables();
        let energy: Var = quality_energy(&mesh);

        assert!(energy.value() > 0.0);
        let gradients = energy.backward();
        assert!(gradients.is_finite());
        assert!(
            gradients.norm(&params) > 0.0,
            "a distorted mesh must have a non-zero quality gradient"
        );
    }

    #[test]
    fn optimisation_improves_the_worst_element() {
        // End to end: a distorted grid, improved until a solver would accept it.
        let mut mesh = primitives::plane_mesh::<f64>(10.0, 10.0, 6, 6);
        let mut state = 0x5DEECE66Du64;
        for p in &mut mesh.positions {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            let jitter = (state >> 33) as f64 / (1u64 << 31) as f64 - 1.0;
            p.c[0] += jitter * 0.7;
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            let jitter = (state >> 33) as f64 / (1u64 << 31) as f64 - 1.0;
            p.c[2] += jitter * 0.7;
        }

        let before = quality_report(&mesh, DEFAULT_THRESHOLD);
        let report = improve_quality(&mut mesh, 150, 0.05).unwrap();
        let after = quality_report(&mesh, DEFAULT_THRESHOLD);

        assert!(
            report.final_loss < report.initial_loss,
            "{}",
            report.summary()
        );
        assert!(
            after.worst_shape > before.worst_shape,
            "worst element {} -> {}",
            before.worst_shape,
            after.worst_shape
        );
        assert!(after.mean_shape > before.mean_shape);
        assert!(after.poor <= before.poor);
        mesh.validate().unwrap();
    }

    #[test]
    fn improving_quality_holds_the_boundary() {
        // Otherwise "better elements" is achieved by shrinking the part.
        let mut mesh = primitives::plane_mesh::<f64>(8.0, 8.0, 5, 5);
        mesh.positions[7] += Vec3::new(0.6, 0.0, 0.6);
        let before = mesh.bounds();

        improve_quality(&mut mesh, 60, 0.05).unwrap();

        let after = mesh.bounds();
        assert!((after.extents().x() - before.extents().x()).abs() < 1e-9);
        assert!((after.extents().z() - before.extents().z()).abs() < 1e-9);
    }

    #[test]
    fn quads_are_measured_as_the_triangles_a_solver_would_see() {
        let quads = primitives::box_quads::<f64>(Vec3::splat(1.0));
        let report = quality_report(&quads, DEFAULT_THRESHOLD);
        assert_eq!(report.faces, 12, "six quads become twelve triangles");
    }
}
