//! Boundary representation: the exact-solid model CAD kernels work in.
//!
//! ## What this is and is not
//!
//! It is a faithful *container* for B-rep topology — the vertex/edge/loop/face/
//! shell/solid hierarchy that STEP, IGES, Parasolid and OpenCASCADE all encode —
//! together with the checks that say whether what was read is self-consistent.
//!
//! It is not a solid modelling kernel. There is no boolean operation here, no
//! filleting, no surface-surface intersection. Those are years of work and
//! several existing implementations do them well; the point of this engine is to
//! be the layer *between* such a kernel and everything else, which means the
//! job is to carry B-rep data without losing it and to tessellate it on demand.
//!
//! ## Why carry it at all rather than tessellate on import
//!
//! Because the tessellation is a lossy, one-way projection and the information
//! it discards is the information manufacturing needs. A cylindrical hole is a
//! cylinder with a radius, a tolerance and an axis; tessellated, it is
//! forty-eight planar facets from which the radius can only be re-estimated and
//! the tolerance never recovered. Every CAM, CMM and GD&T workflow downstream
//! depends on the former.

use crate::mesh::Mesh;
use crate::nurbs::{NurbsCurve, NurbsSurface};
use igc_autodiff::Scalar;
use igc_core::{Aabb3, EntityId, IronError, Result, Vec3};
use serde::{Deserialize, Serialize};

/// An analytic surface, kept in closed form where the source file had one.
///
/// STEP distinguishes a plane from a degree-1 NURBS patch, and so does every
/// tool that reads it: a hole recognised as a cylinder can be drilled, the same
/// hole delivered as a spline patch has to be machined. Collapsing these into
/// NURBS on import would be simpler and would throw that away.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Surface<S: Scalar = f64> {
    Plane {
        origin: Vec3<S>,
        normal: Vec3<S>,
    },
    Cylinder {
        origin: Vec3<S>,
        axis: Vec3<S>,
        radius: S,
    },
    Cone {
        apex: Vec3<S>,
        axis: Vec3<S>,
        /// Half-angle at the apex, in radians.
        half_angle: S,
    },
    Sphere {
        centre: Vec3<S>,
        radius: S,
    },
    Torus {
        centre: Vec3<S>,
        axis: Vec3<S>,
        major_radius: S,
        minor_radius: S,
    },
    Nurbs(NurbsSurface<S>),
}

impl<S: Scalar> Surface<S> {
    pub fn kind(&self) -> &'static str {
        match self {
            Self::Plane { .. } => "plane",
            Self::Cylinder { .. } => "cylinder",
            Self::Cone { .. } => "cone",
            Self::Sphere { .. } => "sphere",
            Self::Torus { .. } => "torus",
            Self::Nurbs(_) => "nurbs",
        }
    }

    /// Whether the surface has a closed-form description a machinist can use.
    pub fn is_analytic(&self) -> bool {
        !matches!(self, Self::Nurbs(_))
    }
}

/// A curve in space, analytic where possible.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Curve<S: Scalar = f64> {
    Line {
        start: Vec3<S>,
        end: Vec3<S>,
    },
    Circle {
        centre: Vec3<S>,
        axis: Vec3<S>,
        radius: S,
        /// Start and end angle in radians; a full circle spans `0..TAU`.
        range: (S, S),
    },
    Nurbs(NurbsCurve<S>),
}

impl<S: Scalar> Curve<S> {
    pub fn kind(&self) -> &'static str {
        match self {
            Self::Line { .. } => "line",
            Self::Circle { .. } => "circle",
            Self::Nurbs(_) => "nurbs",
        }
    }

    /// Sample into a polyline.
    pub fn tessellate(&self, samples: usize) -> Vec<Vec3<S>> {
        let samples = samples.max(2);
        match self {
            Self::Line { start, end } => (0..samples)
                .map(|i| start.lerp(*end, S::from_f64(i as f64 / (samples - 1) as f64)))
                .collect(),
            Self::Circle {
                centre,
                axis,
                radius,
                range,
            } => {
                let n = axis.normalize_or(Vec3::unit_z());
                let u = n.any_perpendicular();
                let v = n.cross(u);
                (0..samples)
                    .map(|i| {
                        let t = S::from_f64(i as f64 / (samples - 1) as f64);
                        let a = range.0.lerp(range.1, t);
                        *centre + (u * a.cos() + v * a.sin()) * *radius
                    })
                    .collect()
            }
            Self::Nurbs(c) => c.tessellate(samples),
        }
    }
}

/// A directed use of an edge within a loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct EdgeUse {
    pub edge: u32,
    /// Whether the loop traverses the edge from its start vertex to its end.
    pub reversed: bool,
}

/// A topological edge, bounded by two vertices and lying on a curve.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BrepEdge {
    pub start: u32,
    pub end: u32,
    /// Index into [`Brep::curves`], or `None` for an edge whose geometry the
    /// source file did not supply.
    pub curve: Option<u32>,
    /// The edge's material, as an index into the owning document's material
    /// table, when the source file coloured its curves: STEP's `CURVE_STYLE`,
    /// for one. It colours the edge when the model is drawn as wires, and is
    /// separate from the faces' colours, which a file may set differently.
    /// `None` leaves the edge uncoloured.
    #[serde(default)]
    pub material: Option<u32>,
}

/// A closed circuit of edges bounding part of a face.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Loop {
    pub edges: Vec<EdgeUse>,
}

/// A bounded region of a surface.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Face {
    /// Index into [`Brep::surfaces`].
    pub surface: u32,
    /// The outer boundary, then any inner boundaries — the holes.
    ///
    /// Ordering matters and is the convention STEP uses: the first loop is the
    /// outer one. A face whose loops are permuted describes the complement of
    /// itself, which is how a part comes out of a converter as an infinite plane
    /// with a part-shaped hole in it.
    pub loops: Vec<u32>,
    /// Whether the face's outward normal opposes the surface's own.
    pub reversed: bool,
    /// The face's material, as an index into the owning document's material
    /// table, when the source file coloured it. Tessellation turns it into the
    /// per-face `material` attribute of the mesh (`-1` where a face has none).
    /// `None` leaves the face to its node's material, as before.
    #[serde(default)]
    pub material: Option<u32>,
    /// Whether every loop is stored in the direction that keeps the face on its
    /// left when seen from the outward side (counter-clockwise for an outer
    /// loop, clockwise for a hole). STEP says this through `FACE_BOUND`'s
    /// orientation flag, and a reader that has it reverses the loops that need
    /// it and sets this, so a tessellator need not infer which side of a loop
    /// the face is on. `false` (also what older serialised data reads back as)
    /// means the direction is unknown and has to be inferred from geometry.
    #[serde(default)]
    pub loops_oriented: bool,
}

/// A connected set of faces.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Shell {
    pub faces: Vec<u32>,
    /// Whether the shell is closed — an enclosing boundary rather than an open
    /// sheet.
    pub closed: bool,
}

/// A solid: one outer shell and any number of internal voids.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Solid {
    pub outer_shell: u32,
    pub voids: Vec<u32>,
}

/// A boundary-representation model.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Brep<S: Scalar = f64> {
    pub id: EntityId,
    pub name: String,
    pub vertices: Vec<Vec3<S>>,
    pub curves: Vec<Curve<S>>,
    pub surfaces: Vec<Surface<S>>,
    pub edges: Vec<BrepEdge>,
    pub loops: Vec<Loop>,
    pub faces: Vec<Face>,
    pub shells: Vec<Shell>,
    pub solids: Vec<Solid>,
}

impl<S: Scalar> Default for Brep<S> {
    fn default() -> Self {
        Self::new()
    }
}

impl<S: Scalar> Brep<S> {
    pub fn new() -> Self {
        Self {
            id: EntityId::NONE,
            name: String::new(),
            vertices: Vec::new(),
            curves: Vec::new(),
            surfaces: Vec::new(),
            edges: Vec::new(),
            loops: Vec::new(),
            faces: Vec::new(),
            shells: Vec::new(),
            solids: Vec::new(),
        }
    }

    pub fn with_name(mut self, name: impl Into<String>) -> Self {
        self.name = name.into();
        self
    }

    pub fn bounds(&self) -> Aabb3<S> {
        Aabb3::from_points(self.vertices.iter().copied())
    }

    /// How many faces sit on a closed-form surface rather than a spline.
    ///
    /// A useful single number for reporting import fidelity: a STEP file that
    /// arrives with every face a NURBS patch has usually been through a
    /// converter that discarded the analytic forms, and downstream CAM will be
    /// worse for it.
    pub fn analytic_face_count(&self) -> usize {
        self.faces
            .iter()
            .filter(|f| {
                self.surfaces
                    .get(f.surface as usize)
                    .is_some_and(Surface::is_analytic)
            })
            .count()
    }

    /// Check every index and every structural invariant.
    ///
    /// Worth doing eagerly on import. A STEP file with one dangling reference
    /// produces a model that looks fine until the face with the bad loop is
    /// tessellated, at which point the failure is attributed to whatever
    /// operation happened to reach it first.
    pub fn validate(&self) -> Result<()> {
        let check = |what: &str, index: u32, len: usize| -> Result<()> {
            if index as usize >= len {
                Err(IronError::invalid_geometry(format!(
                    "{what} index {index} is out of range (there are {len})"
                )))
            } else {
                Ok(())
            }
        };

        for (i, e) in self.edges.iter().enumerate() {
            check("edge start vertex", e.start, self.vertices.len())?;
            check("edge end vertex", e.end, self.vertices.len())?;
            if let Some(c) = e.curve {
                check("edge curve", c, self.curves.len())?;
            }
            if e.start == e.end && e.curve.is_none() {
                // A closed edge — a full circle — is legitimate, but only when
                // a curve says what path it takes. Without one it is a point
                // pretending to be a boundary.
                return Err(IronError::invalid_geometry(format!(
                    "edge {i} starts and ends at the same vertex but has no curve"
                )));
            }
        }

        for (i, l) in self.loops.iter().enumerate() {
            if l.edges.is_empty() {
                return Err(IronError::invalid_geometry(format!("loop {i} is empty")));
            }
            for use_ in &l.edges {
                check("loop edge", use_.edge, self.edges.len())?;
            }
            self.check_loop_closes(i)?;
        }

        for (i, f) in self.faces.iter().enumerate() {
            check("face surface", f.surface, self.surfaces.len())?;
            if f.loops.is_empty() {
                return Err(IronError::invalid_geometry(format!(
                    "face {i} has no bounding loop"
                )));
            }
            for l in &f.loops {
                check("face loop", *l, self.loops.len())?;
            }
        }

        for s in &self.shells {
            for f in &s.faces {
                check("shell face", *f, self.faces.len())?;
            }
        }

        for s in &self.solids {
            check("solid outer shell", s.outer_shell, self.shells.len())?;
            for v in &s.voids {
                check("solid void shell", *v, self.shells.len())?;
            }
            if !self.shells[s.outer_shell as usize].closed {
                return Err(IronError::invalid_geometry(
                    "a solid's outer shell must be closed, or it encloses no volume",
                ));
            }
        }

        Ok(())
    }

    /// Verify that a loop's edges join end to end and return to the start.
    fn check_loop_closes(&self, index: usize) -> Result<()> {
        let l = &self.loops[index];
        let endpoints = |use_: &EdgeUse| {
            let e = &self.edges[use_.edge as usize];
            if use_.reversed {
                (e.end, e.start)
            } else {
                (e.start, e.end)
            }
        };

        let (first_start, mut cursor) = endpoints(&l.edges[0]);
        for use_ in &l.edges[1..] {
            let (start, end) = endpoints(use_);
            if start != cursor {
                return Err(IronError::invalid_geometry(format!(
                    "loop {index} is broken: an edge starts at vertex {start} but the previous one ended at {cursor}"
                )));
            }
            cursor = end;
        }
        if cursor != first_start {
            return Err(IronError::invalid_geometry(format!(
                "loop {index} does not close: it ends at vertex {cursor} but began at {first_start}"
            )));
        }
        Ok(())
    }

    /// Mesh the model with faces clipped to their boundary loops.
    ///
    /// The name is historical: this used to mesh each face's whole underlying
    /// surface and ignore its loops. It is now [`Brep::tessellate`] with the
    /// angular density `samples` implies, so an analytic face is a bounded,
    /// correctly oriented patch rather than nothing, and a NURBS face is trimmed to
    /// its loops. New code should call [`Brep::tessellate`] directly, which also
    /// exposes the tolerances and a report of the faces that could not be meshed.
    ///
    /// `samples` is an angular density, not a point count: the angle tolerance is
    /// `PI / samples` (that many segments per half circle), clamped to at least 0.01
    /// rad, so a huge `samples` costs bounded work. The chord tolerance still
    /// applies as well, so a large `samples` does not make the mesh coarser.
    pub fn tessellate_untrimmed(&self, samples: usize) -> Mesh<S> {
        self.tessellate(&crate::tessellate::TessellationOptions::from_samples(
            samples,
        ))
    }

    /// Counts of each element kind, for reporting.
    pub fn statistics(&self) -> BrepStatistics {
        BrepStatistics {
            vertices: self.vertices.len(),
            edges: self.edges.len(),
            loops: self.loops.len(),
            faces: self.faces.len(),
            shells: self.shells.len(),
            solids: self.solids.len(),
            analytic_faces: self.analytic_face_count(),
        }
    }
}

/// Element counts of a B-rep model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct BrepStatistics {
    pub vertices: usize,
    pub edges: usize,
    pub loops: usize,
    pub faces: usize,
    pub shells: usize,
    pub solids: usize,
    pub analytic_faces: usize,
}

impl BrepStatistics {
    pub fn summary(&self) -> String {
        format!(
            "{} solid(s), {} shell(s), {} face(s) ({} analytic), {} edge(s), {} vertices",
            self.solids, self.shells, self.faces, self.analytic_faces, self.edges, self.vertices
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A square face: four vertices, four edges, one loop, one planar surface.
    fn square() -> Brep<f64> {
        let mut b = Brep::new().with_name("square");
        b.vertices = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ];
        b.surfaces.push(Surface::Plane {
            origin: Vec3::zero(),
            normal: Vec3::unit_z(),
        });
        for i in 0..4u32 {
            b.edges.push(BrepEdge {
                start: i,
                end: (i + 1) % 4,
                curve: None,
                material: None,
            });
        }
        b.loops.push(Loop {
            edges: (0..4)
                .map(|e| EdgeUse {
                    edge: e,
                    reversed: false,
                })
                .collect(),
        });
        b.faces.push(Face {
            surface: 0,
            loops: vec![0],
            reversed: false,
            loops_oriented: false,
            material: None,
        });
        b
    }

    #[test]
    fn a_consistent_model_validates() {
        square().validate().unwrap();
    }

    #[test]
    fn a_loop_that_does_not_close_is_rejected() {
        let mut b = square();
        b.loops[0].edges.pop();
        let err = b.validate().unwrap_err();
        assert!(err.to_string().contains("does not close"), "{err}");
    }

    #[test]
    fn a_loop_with_a_gap_names_the_vertices_that_do_not_meet() {
        let mut b = square();
        // Swap two edges so the chain jumps.
        b.loops[0].edges.swap(1, 2);
        let err = b.validate().unwrap_err();
        let msg = err.to_string();
        assert!(msg.contains("broken"), "{msg}");
        assert!(msg.contains("vertex"), "{msg}");
    }

    #[test]
    fn a_reversed_edge_use_closes_the_loop_correctly() {
        let mut b = square();
        // Traverse the last edge backwards, which requires reordering: the loop
        // 0->1->2->3 followed by edge (3,0) reversed would be (0,3), so instead
        // build 0->1, 1->2, 2->3 and then use edge 3 (3->0) forward. Flip edge 3
        // itself and mark the use reversed: the loop must still close.
        b.edges[3] = BrepEdge {
            start: 0,
            end: 3,
            curve: None,
            material: None,
        };
        b.loops[0].edges[3] = EdgeUse {
            edge: 3,
            reversed: true,
        };
        b.validate().unwrap();
    }

    #[test]
    fn dangling_indices_are_caught() {
        let mut b = square();
        b.faces[0].surface = 9;
        assert!(
            b.validate()
                .unwrap_err()
                .to_string()
                .contains("out of range")
        );

        let mut b = square();
        b.edges[0].start = 42;
        assert!(
            b.validate()
                .unwrap_err()
                .to_string()
                .contains("out of range")
        );
    }

    #[test]
    fn a_solid_on_an_open_shell_is_rejected() {
        let mut b = square();
        b.shells.push(Shell {
            faces: vec![0],
            closed: false,
        });
        b.solids.push(Solid {
            outer_shell: 0,
            voids: vec![],
        });
        let err = b.validate().unwrap_err();
        assert!(err.to_string().contains("closed"), "{err}");
    }

    #[test]
    fn analytic_surfaces_are_counted_separately_from_splines() {
        let b = square();
        assert_eq!(b.analytic_face_count(), 1);
        assert!(b.statistics().summary().contains("1 analytic"));

        let mut spline = square();
        let patch = NurbsSurface::b_spline(
            1,
            1,
            2,
            2,
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(1.0, 1.0, 0.0),
            ],
        )
        .unwrap();
        spline.surfaces[0] = Surface::Nurbs(patch);
        assert_eq!(spline.analytic_face_count(), 0);
    }

    #[test]
    fn tessellating_a_spline_face_produces_geometry() {
        let mut b = square();
        b.surfaces[0] = Surface::Nurbs(
            NurbsSurface::b_spline(
                1,
                1,
                2,
                2,
                vec![
                    Vec3::new(0.0, 0.0, 0.0),
                    Vec3::new(0.0, 1.0, 0.0),
                    Vec3::new(1.0, 0.0, 0.0),
                    Vec3::new(1.0, 1.0, 0.0),
                ],
            )
            .unwrap(),
        );
        let mesh = b.tessellate_untrimmed(4);
        mesh.validate().unwrap();
        assert!((mesh.surface_area() - 1.0).abs() < 1e-9);
    }

    #[test]
    fn a_circle_tessellates_onto_its_own_radius() {
        let c = Curve::<f64>::Circle {
            centre: Vec3::new(1.0, 2.0, 3.0),
            axis: Vec3::unit_z(),
            radius: 5.0,
            range: (0.0, std::f64::consts::TAU),
        };
        for p in c.tessellate(32) {
            let r = (p - Vec3::new(1.0, 2.0, 3.0)).length();
            assert!((r - 5.0).abs() < 1e-12, "radius drifted to {r}");
            assert!((p.z() - 3.0).abs() < 1e-12, "left the circle's plane");
        }
    }
}
