//! The iron B-rep of one exact stream.
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `brep/emit.rs`. One face is written per
//! face region (spec 8.19). Surfaces come from [`super::carrier`]; loops,
//! sides and vertices from [`super::topology`]. A neutral loop runs with the
//! stored coedge order of a face, or against it when the face is turned (see
//! [`super::topology::resolve`]). The code was modified:
//!
//! - the target is one `igc_geom::brep::Brep` (vertices, curves, surfaces,
//!   edges, loops, faces, shells, solids) rather than cadmpeg's model with its
//!   annotations, and no pcurve is written: the iron B-rep has none. A face
//!   is `reversed` when the loops, run in their written order, circulate
//!   against the surface normal, and `loops_oriented` when its region is
//!   classified (the holes then run against the outer loop);
//! - the side of a face against its surface is read from the surface normals
//!   at the face's boundary samples, where cadmpeg takes the sign of its
//!   parameter map for an analytic surface and votes only for the secondary
//!   domain;
//! - coedges on a collapsed edge, and on an edge with no curve whose ends
//!   are one vertex, are left out of their loops (a loop of nothing else is
//!   left out of its face), and a loop whose junction is open is closed with
//!   a straight edge, so that the result is a valid B-rep;
//! - a solid is made of each closed shell; cadmpeg writes a body per kind.

use super::carrier::{self, MILLIMETRES_PER_METRE, Refusal};
use super::eval::{dot, scale};
use super::model::{ExactModel, SurfaceGeometry, Vec2};
use super::resolve::{ENDPOINT_TOLERANCE, PcurveSlot, domain_point, signed_area};
use super::topology::{self, Topology};
use crate::common::xf::{p3, vec3};
use crate::iges::orient::canonical_normal;
use crate::pvz::cursor::{Budget, Res, bad};
use igc_geom::TessellationOptions;
use igc_geom::brep::{Brep, BrepEdge, Curve, EdgeUse, Face, Loop, Shell, Solid, Surface};
use std::collections::{BTreeMap, BTreeSet};

/// Loop samples of a face that vote on its side against its surface.
const SIDE_SAMPLES: usize = 16;
/// Smallest `|n.n'|` of two unit normals that votes on the side.
const SIDE_AGREEMENT: f64 = 0.5;

/// What one exact stream gave.
pub(crate) struct Emitted {
    pub(crate) brep: Brep<f64>,
    /// What was not carried, for the document's provenance.
    pub(crate) notes: Vec<String>,
}

/// Counts that become one note each.
#[derive(Default)]
struct Tally(BTreeMap<&'static str, usize>);

impl Tally {
    fn add(&mut self, what: &'static str, count: usize) {
        if count > 0 {
            *self.0.entry(what).or_default() += count;
        }
    }

    fn into_notes(self) -> Vec<String> {
        self.0
            .into_iter()
            .map(|(what, count)| format!("{count} {what}"))
            .collect()
    }
}

/// The surface of one face and the sign of its domain normal against it.
struct Carrier {
    surface: Surface<f64>,
    side: f64,
}

/// Writes the B-rep of `exact` as `name`. A stream without a face that has a
/// loop gives a B-rep with no face.
pub(crate) fn emit(read: &Budget, exact: &ExactModel, name: &str) -> Res<Emitted> {
    emit_with_work(read, exact, name, topology::work_limit(exact))
}

/// [`emit`] with the derived-search work limit `work`.
pub(crate) fn emit_with_work(
    read: &Budget,
    exact: &ExactModel,
    name: &str,
    work: usize,
) -> Res<Emitted> {
    let mut tally = Tally::default();
    tally.add(
        "exact-stream records of undefined type were not interpreted",
        exact.opaque.len(),
    );
    let unbounded = exact
        .faces
        .iter()
        .filter(|face| face.loops.is_empty())
        .count();
    tally.add("exact faces without a loop were not transferred", unbounded);
    let mut brep = Brep::new().with_name(name);
    if unbounded == exact.faces.len() {
        return Ok(Emitted {
            brep,
            notes: tally.into_notes(),
        });
    }
    let topology = topology::resolve(read, exact, work)?;
    let mut writer = Writer {
        exact,
        topology: &topology,
        tally,
        dropped: BTreeSet::new(),
        vertex_of: BTreeMap::new(),
        edge_of: BTreeMap::new(),
        brep: &mut brep,
    };
    writer.write(read)?;
    let notes = writer.tally.into_notes();
    brep.validate().map_err(|e| {
        bad(format!(
            "the exact stream's topology did not form a valid B-rep: {e}"
        ))
    })?;
    Ok(Emitted { brep, notes })
}

struct Writer<'w> {
    exact: &'w ExactModel,
    topology: &'w Topology,
    tally: Tally,
    /// Coedges left out of their loops, keyed by loop and position.
    dropped: BTreeSet<(usize, usize)>,
    /// B-rep vertex of each topology vertex.
    vertex_of: BTreeMap<usize, u32>,
    /// B-rep edge of each written edge record.
    edge_of: BTreeMap<usize, u32>,
    brep: &'w mut Brep<f64>,
}

impl Writer<'_> {
    fn write(&mut self, read: &Budget) -> Res<()> {
        let carriers = self.carriers(read)?;
        self.dropped = self.omitted_coedges(&carriers);
        self.tally.add(
            "coedges on collapsed or curveless edges were left out of their loops",
            self.dropped.len(),
        );
        let faces = self.write_faces(read, &carriers)?;
        self.write_shells(&faces);
        let (moved, unresolved) = fix_cones(self.brep);
        self.tally.add(
            "cones bounded by one circle had their reference point moved along the axis, \n             as the tessellator cannot tell the nappe of such a cone",
            moved,
        );
        self.tally.add(
            "cones bounded by one circle may be meshed on the wrong nappe",
            unresolved,
        );
        self.tally
            .add("open loop junctions", self.topology.split_junctions);
        self.tally.add(
            "face sides could not be derived from a closed component",
            self.topology
                .faces
                .iter()
                .filter(|face| !face.side_derived)
                .count(),
        );
        self.tally.add(
            "derived searches were stopped by the work limit",
            self.topology.work_exhausted,
        );
        Ok(())
    }

    /// The surface of every face with a loop. A face without a loop bounds no
    /// region and has none.
    fn carriers(&mut self, read: &Budget) -> Res<Vec<Option<Carrier>>> {
        let mut carriers = Vec::with_capacity(self.exact.faces.len());
        for (index, face) in self.exact.faces.iter().enumerate() {
            if face.loops.is_empty() {
                carriers.push(None);
                continue;
            }
            read.charge(1, std::mem::size_of::<Surface<f64>>(), "exact surfaces")?;
            carriers.push(self.carrier(index));
        }
        Ok(carriers)
    }

    /// Chooses the surface of a face.
    fn carrier(&mut self, index: usize) -> Option<Carrier> {
        let face = &self.exact.faces[index];
        let slot = self.topology.faces[index].slot;
        let embedded = || face.surface.embedded.as_ref().map(carrier::bspline_surface);
        let edgeless = face.loops.iter().any(|loop_index| {
            self.exact.loops[*loop_index]
                .coedges
                .iter()
                .any(|coedge| coedge.edge.is_none())
        });
        match (&face.surface.geometry, slot) {
            (SurfaceGeometry::Undefined { .. }, _) => {
                self.tally.add("faces on a surface of undefined type", 1);
                None
            }
            (SurfaceGeometry::Bspline(surface), _) => match carrier::bspline_surface(surface) {
                Ok(surface) => Some(Carrier { surface, side: 1.0 }),
                Err(_) => {
                    self.tally
                        .add("faces on a B-spline surface that was refused", 1);
                    None
                }
            },
            (geometry, Some(slot @ PcurveSlot::Native)) => match carrier::analytic(geometry) {
                Ok(surface) => {
                    let side = self.side(index, slot, &surface);
                    Some(Carrier { surface, side })
                }
                Err(refusal) => self.embedded_fallback(refusal, embedded()),
            },
            (geometry, Some(slot @ PcurveSlot::Secondary)) => {
                if edgeless {
                    return self.embedded_fallback(Refusal::Untyped, embedded());
                }
                if let SurfaceGeometry::Torus(torus) = geometry
                    && super::eval::norm(torus.major_cos) <= super::eval::norm(torus.minor_cos)
                {
                    return self.embedded_fallback(
                        Refusal::Frame("the torus is a horn or spindle torus"),
                        embedded(),
                    );
                }
                match carrier::analytic(geometry) {
                    Ok(surface) => {
                        let side = self.side(index, slot, &surface);
                        Some(Carrier { surface, side })
                    }
                    Err(refusal) => self.embedded_fallback(refusal, embedded()),
                }
            }
            (geometry, None) => match carrier::analytic(geometry) {
                Ok(surface) => Some(Carrier { surface, side: 1.0 }),
                Err(_) => {
                    self.tally.add("faces on a surface that was refused", 1);
                    None
                }
            },
        }
    }

    /// The embedded B-spline as the surface of the face.
    fn embedded_fallback(
        &mut self,
        refusal: Refusal,
        embedded: Option<Result<Surface<f64>, Refusal>>,
    ) -> Option<Carrier> {
        match embedded {
            Some(Ok(surface)) => {
                if refusal != Refusal::Untyped {
                    self.tally
                        .add("analytic faces written as their embedded B-spline", 1);
                }
                Some(Carrier { surface, side: 1.0 })
            }
            _ => {
                self.tally.add("faces on a surface that was refused", 1);
                None
            }
        }
    }

    /// Sign of the domain normal of face `index` against the normal of
    /// `surface`: the majority over up to [`SIDE_SAMPLES`] loop samples where
    /// both normals exist and agree or disagree by at least
    /// [`SIDE_AGREEMENT`]. A sample where a normal vanishes, such as a cone
    /// apex, does not vote.
    fn side(&self, index: usize, slot: PcurveSlot, surface: &Surface<f64>) -> f64 {
        let face = &self.exact.faces[index];
        let points: Vec<Vec2> = self.topology.faces[index]
            .loops
            .iter()
            .filter_map(|loop_| loop_.polygon.as_ref())
            .flat_map(|polygon| polygon.points.iter().copied())
            .collect();
        let step = points.len().div_ceil(SIDE_SAMPLES).max(1);
        let mut votes = 0_i64;
        for uv in points.iter().step_by(step) {
            let (Some(point), Some(normal)) = (
                domain_point(face, slot, *uv),
                topology::domain_normal(self.exact, index, slot, *uv),
            ) else {
                continue;
            };
            let Some(neutral) = canonical_normal(surface, scale(point, MILLIMETRES_PER_METRE))
            else {
                continue;
            };
            let agreement = dot(normal, neutral);
            if agreement >= SIDE_AGREEMENT {
                votes += 1;
            } else if agreement <= -SIDE_AGREEMENT {
                votes -= 1;
            }
        }
        if votes < 0 { -1.0 } else { 1.0 }
    }

    /// Coedges that no loop keeps: on a collapsed singular edge whose ends
    /// are one vertex, or on an edge that has no curve and whose ends are one
    /// vertex. A loop of nothing else loses all of them.
    fn omitted_coedges(&self, carriers: &[Option<Carrier>]) -> BTreeSet<(usize, usize)> {
        let mut dropped = BTreeSet::new();
        for (face, carrier) in self.topology.faces.iter().zip(carriers) {
            if carrier.is_none() {
                continue;
            }
            for loop_topology in &face.loops {
                let record = &self.exact.loops[loop_topology.index];
                for (position, coedge) in record.coedges.iter().enumerate() {
                    let Some(edge) = coedge.edge else {
                        continue;
                    };
                    let (written, _) = self.topology.written_edge(edge);
                    let one_vertex = self.topology.slot_vertex.get(2 * written)
                        == self.topology.slot_vertex.get(2 * written + 1);
                    let curveless =
                        carrier::edge_segment(&self.exact.edges[written].geometry).is_err();
                    if one_vertex
                        && (self.topology.singular_edges.contains(&edge)
                            || self.topology.singular_edges.contains(&written)
                            || curveless)
                    {
                        dropped.insert((loop_topology.index, position));
                    }
                }
            }
        }
        dropped
    }

    /// The B-rep vertex of topology vertex `vertex`.
    fn vertex(&mut self, vertex: usize) -> u32 {
        if let Some(index) = self.vertex_of.get(&vertex) {
            return *index;
        }
        let point = scale(self.topology.vertices[vertex], MILLIMETRES_PER_METRE);
        self.brep.vertices.push(vec3(point));
        let index = u32::try_from(self.brep.vertices.len() - 1).unwrap_or(u32::MAX);
        self.vertex_of.insert(vertex, index);
        index
    }

    /// The B-rep edge of written edge record `written`.
    fn edge(&mut self, written: usize) -> u32 {
        if let Some(index) = self.edge_of.get(&written) {
            return *index;
        }
        let start = self.vertex(self.topology.slot_vertex[2 * written]);
        let end = self.vertex(self.topology.slot_vertex[2 * written + 1]);
        let curve = carrier::edge_curve(&self.exact.edges[written].geometry).ok();
        let curve = curve.map(|curve| {
            self.brep.curves.push(curve);
            u32::try_from(self.brep.curves.len() - 1).unwrap_or(u32::MAX)
        });
        self.brep.edges.push(BrepEdge {
            start,
            end,
            curve,
            material: None,
        });
        let index = u32::try_from(self.brep.edges.len() - 1).unwrap_or(u32::MAX);
        self.edge_of.insert(written, index);
        index
    }

    /// The B-rep edge of a coedge on no edge record: a free edge between the
    /// vertices of its slots.
    fn free_edge(&mut self, base: usize) -> Option<u32> {
        let start = self.vertex(*self.topology.slot_vertex.get(base)?);
        let end = self.vertex(*self.topology.slot_vertex.get(base + 1)?);
        if start == end {
            return None;
        }
        let (a, b) = (
            self.brep.vertices[start as usize],
            self.brep.vertices[end as usize],
        );
        self.brep.curves.push(Curve::Line { start: a, end: b });
        let curve = u32::try_from(self.brep.curves.len() - 1).ok()?;
        self.brep.edges.push(BrepEdge {
            start,
            end,
            curve: Some(curve),
            material: None,
        });
        u32::try_from(self.brep.edges.len() - 1).ok()
    }

    /// Writes loops and faces; returns the B-rep faces of each face record.
    fn write_faces(&mut self, read: &Budget, carriers: &[Option<Carrier>]) -> Res<Vec<u32>> {
        let mut written = Vec::new();
        let mut open_loops = 0;
        let mut bridged = 0;
        let mut empty_faces = 0;
        let mut seams = 0;
        for (index, carrier) in carriers.iter().enumerate() {
            let Some(carrier) = carrier else {
                continue;
            };
            let face_topology = &self.topology.faces[index];
            let reversed = face_topology.reversed;
            let traversal = if reversed { -1.0 } else { 1.0 };
            let forward = traversal * face_topology.winding * carrier.side > 0.0;
            let regions: Vec<(Vec<usize>, bool)> = if face_topology.regions.is_empty() {
                vec![(Vec::new(), false)]
            } else {
                face_topology
                    .regions
                    .iter()
                    .map(|region| (region.loops.clone(), region.classified))
                    .collect()
            };
            let mut surface_index = None;
            for (members, classified) in regions {
                let outer_area = members
                    .first()
                    .and_then(|position| face_topology.loops.get(*position))
                    .and_then(|loop_| loop_.polygon.as_ref())
                    .map(|polygon| signed_area(&polygon.points));
                let mut loops = Vec::new();
                let mut wrapped = false;
                for (rank, position) in members.iter().enumerate() {
                    let loop_topology = &face_topology.loops[*position];
                    if loop_topology.gap.is_none_or(|gap| gap > ENDPOINT_TOLERANCE) {
                        open_loops += 1;
                    }
                    let count = loop_topology.coedges.len();
                    let order: Vec<usize> = if reversed {
                        (0..count).rev().collect()
                    } else {
                        (0..count).collect()
                    };
                    let mut uses: Vec<EdgeUse> = Vec::new();
                    for coedge_position in order {
                        if self
                            .dropped
                            .contains(&(loop_topology.index, coedge_position))
                        {
                            continue;
                        }
                        let source =
                            &self.exact.loops[loop_topology.index].coedges[coedge_position];
                        let (edge, same) = match source.edge {
                            Some(edge) => {
                                let (written, same) = self.topology.written_edge(edge);
                                (Some(self.edge(written)), same)
                            }
                            None => {
                                let base = self
                                    .topology
                                    .free_slots
                                    .get(&(loop_topology.index, coedge_position))
                                    .copied();
                                (base.and_then(|base| self.free_edge(base)), true)
                            }
                        };
                        let Some(edge) = edge else {
                            continue;
                        };
                        let along = (loop_topology.along[coedge_position] != reversed) == same;
                        uses.push(EdgeUse {
                            edge,
                            reversed: !along,
                        });
                    }
                    if uses.is_empty() {
                        continue;
                    }
                    let before = uses.len();
                    remove_seams(&mut uses);
                    let seamed = uses.len() != before;
                    wrapped |= seamed;
                    seams += (before - uses.len()) / 2;
                    if uses.is_empty() {
                        continue;
                    }
                    // A hole runs against the outer loop of its region.
                    let hole_area = loop_topology
                        .polygon
                        .as_ref()
                        .map(|polygon| signed_area(&polygon.points));
                    if classified
                        && rank > 0
                        && let (Some(outer), Some(hole)) = (outer_area, hole_area)
                        && outer * hole > 0.0
                    {
                        uses.reverse();
                        for use_ in &mut uses {
                            use_.reversed = !use_.reversed;
                        }
                    }
                    let pieces = if seamed {
                        split_closed(self.brep, uses)
                    } else {
                        vec![uses]
                    };
                    for mut piece in pieces {
                        bridged += self.close(&mut piece);
                        self.brep.loops.push(Loop { edges: piece });
                        loops.push(u32::try_from(self.brep.loops.len() - 1).unwrap_or(u32::MAX));
                    }
                }
                if loops.is_empty() {
                    empty_faces += 1;
                    continue;
                }
                let surface = match surface_index {
                    Some(surface) => surface,
                    None => {
                        read.charge(1, std::mem::size_of::<Surface<f64>>(), "face surfaces")?;
                        self.brep.surfaces.push(carrier.surface.clone());
                        let surface =
                            u32::try_from(self.brep.surfaces.len() - 1).unwrap_or(u32::MAX);
                        surface_index = Some(surface);
                        surface
                    }
                };
                self.brep.faces.push(Face {
                    surface,
                    loops,
                    reversed: !forward,
                    material: None,
                    // A loop that wraps a periodic surface has no side of its
                    // own: the tessellator reads such a face from its geometry.
                    loops_oriented: classified && !wrapped,
                });
                written.push(u32::try_from(self.brep.faces.len() - 1).unwrap_or(u32::MAX));
            }
        }
        self.tally.add(
            "seam edges were left out of their loops (the tessellator wraps periodic surfaces without them)",
            seams,
        );
        self.tally.add("open loops", open_loops);
        self.tally.add(
            "open loop junctions were closed with a straight edge",
            bridged,
        );
        self.tally.add(
            "face regions had no loop left and were not transferred",
            empty_faces,
        );
        Ok(written)
    }

    /// Closes the junctions of a loop that do not meet at one vertex with
    /// straight edges. Returns how many were added.
    fn close(&mut self, uses: &mut Vec<EdgeUse>) -> usize {
        let ends = |brep: &Brep<f64>, use_: &EdgeUse| {
            let edge = &brep.edges[use_.edge as usize];
            if use_.reversed {
                (edge.end, edge.start)
            } else {
                (edge.start, edge.end)
            }
        };
        let mut closed: Vec<EdgeUse> = Vec::with_capacity(uses.len());
        let mut added = 0;
        for (position, use_) in uses.iter().enumerate() {
            closed.push(*use_);
            let (_, end) = ends(self.brep, use_);
            let next = uses[(position + 1) % uses.len()];
            let (start, _) = ends(self.brep, &next);
            if end != start {
                let (a, b) = (
                    self.brep.vertices[end as usize],
                    self.brep.vertices[start as usize],
                );
                self.brep.curves.push(Curve::Line { start: a, end: b });
                let curve = u32::try_from(self.brep.curves.len() - 1).unwrap_or(u32::MAX);
                self.brep.edges.push(BrepEdge {
                    start: end,
                    end: start,
                    curve: Some(curve),
                    material: None,
                });
                closed.push(EdgeUse {
                    edge: u32::try_from(self.brep.edges.len() - 1).unwrap_or(u32::MAX),
                    reversed: false,
                });
                added += 1;
            }
        }
        *uses = closed;
        added
    }

    /// Groups faces into shells by shared edges, and makes a solid of each
    /// closed shell.
    fn write_shells(&mut self, faces: &[u32]) {
        let count = faces.len();
        let mut parent: Vec<usize> = (0..count).collect();
        let mut edge_faces: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
        for (position, face) in faces.iter().enumerate() {
            for loop_ in &self.brep.faces[*face as usize].loops {
                for use_ in &self.brep.loops[*loop_ as usize].edges {
                    edge_faces.entry(use_.edge).or_default().push(position);
                }
            }
        }
        for list in edge_faces.values() {
            for pair in list.windows(2) {
                join(&mut parent, pair[0], pair[1]);
            }
        }
        let mut shell_of_root: BTreeMap<usize, usize> = BTreeMap::new();
        let mut members: Vec<Vec<usize>> = Vec::new();
        for position in 0..count {
            let root = root(&mut parent, position);
            let shell = *shell_of_root.entry(root).or_insert_with(|| {
                members.push(Vec::new());
                members.len() - 1
            });
            members[shell].push(position);
        }
        let mut shell_of_face = vec![0_usize; count];
        for (shell, list) in members.iter().enumerate() {
            for position in list {
                shell_of_face[*position] = shell;
            }
        }
        let mut edge_count = vec![0_usize; members.len()];
        let mut open = vec![false; members.len()];
        for uses in edge_faces.values() {
            let shells: BTreeSet<usize> = uses.iter().map(|face| shell_of_face[*face]).collect();
            for shell in &shells {
                edge_count[*shell] += 1;
                if uses.len() != 2 || shells.len() != 1 {
                    open[*shell] = true;
                }
            }
        }
        for (shell, list) in members.iter().enumerate() {
            let closed = edge_count[shell] > 0 && !open[shell];
            self.brep.shells.push(Shell {
                faces: list.iter().map(|position| faces[*position]).collect(),
                closed,
            });
            if closed {
                self.brep.solids.push(Solid {
                    outer_shell: u32::try_from(self.brep.shells.len() - 1).unwrap_or(u32::MAX),
                    voids: Vec::new(),
                });
            }
        }
    }
}

/// Takes out of `uses` every edge that the loop uses once in each direction:
/// a seam of a periodic surface. The tessellator wraps a loop round a periodic
/// surface without its seam.
fn remove_seams(uses: &mut Vec<EdgeUse>) {
    let mut counts: BTreeMap<u32, (usize, usize)> = BTreeMap::new();
    for use_ in uses.iter() {
        let entry = counts.entry(use_.edge).or_default();
        if use_.reversed {
            entry.1 += 1;
        } else {
            entry.0 += 1;
        }
    }
    uses.retain(|use_| {
        counts
            .get(&use_.edge)
            .is_none_or(|(a, b)| !(*a == 1 && *b == 1))
    });
}

/// Cuts a run of edge uses into closed loops: each ends where its first use
/// starts. What is left over at the end is one more, open, run.
fn split_closed(brep: &Brep<f64>, uses: Vec<EdgeUse>) -> Vec<Vec<EdgeUse>> {
    let mut out = Vec::new();
    let mut current: Vec<EdgeUse> = Vec::new();
    let mut first = None;
    for use_ in uses {
        let edge = &brep.edges[use_.edge as usize];
        let (start, end) = if use_.reversed {
            (edge.end, edge.start)
        } else {
            (edge.start, edge.end)
        };
        if current.is_empty() {
            first = Some(start);
        }
        current.push(use_);
        if first == Some(end) {
            out.push(std::mem::take(&mut current));
        }
    }
    if !current.is_empty() {
        out.push(current);
    }
    out
}

fn root(parent: &mut [usize], index: usize) -> usize {
    let mut current = index;
    while parent[current] != current {
        parent[current] = parent[parent[current]];
        current = parent[current];
    }
    current
}

fn join(parent: &mut [usize], a: usize, b: usize) {
    let (a, b) = (root(parent, a), root(parent, b));
    if a != b {
        parent[a.max(b)] = a.min(b);
    }
}

/// A cone bounded by one circle has two nappes the tessellator cannot tell
/// apart: it refits the apex from the boundary and, with nothing but a circle,
/// picks by rounding noise. Each such face is tessellated alone; if the mesh
/// does not end at the loop on the apex's side (it was meshed on the mirror
/// nappe), the cone's reference point is moved along its axis, which describes
/// the same cone, until the mesh is right. Returns the cones moved and the
/// cones left as they were because no reference point worked.
fn fix_cones(brep: &mut Brep<f64>) -> (usize, usize) {
    let (mut moved, mut unresolved) = (0, 0);
    for face_index in 0..brep.faces.len() {
        let face = &brep.faces[face_index];
        if face.loops.len() != 1 {
            continue;
        }
        let surface_index = face.surface as usize;
        let Surface::Cone {
            apex,
            axis,
            half_angle,
        } = brep.surfaces[surface_index].clone()
        else {
            continue;
        };
        let mini = face_brep(brep, face_index);
        if mini.vertices.is_empty() {
            continue;
        }
        let (apex, open) = (p3(apex), p3(axis));
        let along = |p: [f64; 3]| {
            let d = [p[0] - apex[0], p[1] - apex[1], p[2] - apex[2]];
            dot(d, open)
        };
        let loop_height =
            mini.vertices.iter().map(|v| along(p3(*v))).sum::<f64>() / mini.vertices.len() as f64;
        if !(loop_height.is_finite() && loop_height > 0.0) {
            continue;
        }
        let reach = 100.0 * (loop_height + 1.0);
        let mut chosen = None;
        for shift in [0.0, -reach, reach, -4.0 * reach] {
            let mut trial = mini.clone();
            trial.surfaces[0] = Surface::Cone {
                apex: vec3([
                    apex[0] + open[0] * shift,
                    apex[1] + open[1] * shift,
                    apex[2] + open[2] * shift,
                ]),
                axis: vec3(open),
                half_angle,
            };
            let (mesh, report) = trial.tessellate_with_report(&TessellationOptions::default());
            if !report.skipped.is_empty() || mesh.positions.is_empty() {
                continue;
            }
            let heights: Vec<f64> = mesh.positions.iter().map(|p| along(p3(*p))).collect();
            let top = heights.iter().copied().fold(f64::MIN, f64::max);
            let bottom = heights.iter().copied().fold(f64::MAX, f64::min);
            if top <= loop_height * 1.02 && bottom >= -loop_height * 0.02 {
                chosen = Some(shift);
                break;
            }
        }
        match chosen {
            Some(0.0) => {}
            Some(shift) => {
                brep.surfaces[surface_index] = Surface::Cone {
                    apex: vec3([
                        apex[0] + open[0] * shift,
                        apex[1] + open[1] * shift,
                        apex[2] + open[2] * shift,
                    ]),
                    axis: vec3(open),
                    half_angle,
                };
                moved += 1;
            }
            None => unresolved += 1,
        }
    }
    (moved, unresolved)
}

/// The face `face_index` of `brep` with only what it uses.
fn face_brep(brep: &Brep<f64>, face_index: usize) -> Brep<f64> {
    let face = &brep.faces[face_index];
    let mut mini = Brep::new();
    let mut vertices: BTreeMap<u32, u32> = BTreeMap::new();
    let mut edges: BTreeMap<u32, u32> = BTreeMap::new();
    let mut loops = Vec::new();
    for loop_index in &face.loops {
        let mut uses = Vec::new();
        for use_ in &brep.loops[*loop_index as usize].edges {
            let edge_index = *edges.entry(use_.edge).or_insert_with(|| {
                let edge = &brep.edges[use_.edge as usize];
                let mut vertex = |v: u32| {
                    *vertices.entry(v).or_insert_with(|| {
                        mini.vertices.push(brep.vertices[v as usize]);
                        (mini.vertices.len() - 1) as u32
                    })
                };
                let (start, end) = (vertex(edge.start), vertex(edge.end));
                let curve = edge.curve.map(|c| {
                    mini.curves.push(brep.curves[c as usize].clone());
                    (mini.curves.len() - 1) as u32
                });
                mini.edges.push(BrepEdge {
                    start,
                    end,
                    curve,
                    material: None,
                });
                (mini.edges.len() - 1) as u32
            });
            uses.push(EdgeUse {
                edge: edge_index,
                reversed: use_.reversed,
            });
        }
        mini.loops.push(Loop { edges: uses });
        loops.push((mini.loops.len() - 1) as u32);
    }
    mini.surfaces
        .push(brep.surfaces[face.surface as usize].clone());
    mini.faces.push(Face {
        surface: 0,
        loops,
        reversed: face.reversed,
        material: None,
        loops_oriented: face.loops_oriented,
    });
    mini
}
