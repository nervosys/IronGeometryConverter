//! TLV records of the exact-geometry stream (spec 8.2 to 8.16).
//!
//! Follows cadmpeg-codec-pvz 0.6.12 `brep/records.rs`. The code was modified:
//! `Cursor`, `Fault` and `Budget` take the place of cadmpeg's `View`,
//! `CodecError` and `DecodeContext`; offsets in messages are payload offsets.

use super::model::{
    BsplineCurve, BsplineSurface, Coedge, Conic, CurveGeometry, EdgeCurve, ExactModel, Face, Loop,
    OpaqueRecord, Pcurve, Precision, SingularUse, SurfaceGeometry, SurfaceRecord, Torus, Vec2,
};
use crate::pvz::cursor::{Budget, Cursor, Fault, Res, bad, filled, index_from_u32};
use crate::pvz::layout::token::{
    EXACT_COEDGE, EXACT_EDGE_CURVE, EXACT_LOOP, EXACT_PCURVE, EXACT_SINGULAR_USE, EXACT_SURFACE,
    STREAM_EDGE_TESSELLATION as TAG_STREAM_INDEX, STREAM_EXACT_F32, STREAM_EXACT_F64,
};
use crate::pvz::layout::{coedge_record, loop_record};

/// Loop and singular-use terminator (8.14).
const TAG_TERMINATOR: u32 = 0;

/// Loop marker of an outer loop (8.11).
const LOOP_OUTER: i32 = -2;
/// Index value that names no record.
const NO_INDEX: u32 = u32::MAX;
/// Stream index record payload length.
const STREAM_INDEX_LEN: usize = 4;
/// Largest admitted B-spline degree of a surface, curve, or pcurve record.
pub(crate) const MAX_BSPLINE_DEGREE: usize = 20;

/// Surface `flags` bit that adds the u-range pair.
const SURFACE_U_RANGE: u8 = 0x80;
/// B-spline surface `flags` bit that makes the surface periodic in u.
const SURFACE_U_PERIODIC: u8 = 0x08;
/// B-spline surface `flags` bit that makes the surface periodic in v.
const SURFACE_V_PERIODIC: u8 = 0x10;
/// Surface `marker` bit that adds the v-range pair.
const SURFACE_V_RANGE: u8 = 0x01;
/// Curve and pcurve `flags` bit that adds a parameter-range pair.
const CURVE_RANGE: u8 = 0x08;
/// Byte that ends a record.
const RECORD_END: u8 = 0x00;

/// Surface type codes (8.3).
const SURFACE_CONE: u8 = 1;
const SURFACE_CYLINDER: u8 = 2;
const SURFACE_BSPLINE: u8 = 4;
const SURFACE_PLANE: u8 = 5;
const SURFACE_SPHERE: u8 = 8;
const SURFACE_TORUS: u8 = 9;

/// Curve type codes (8.15, 8.16).
const CURVE_CIRCLE: u8 = 1;
const CURVE_COMPOSITE: u8 = 2;
const CURVE_POINT: u8 = 3;
const CURVE_ELLIPSE: u8 = 4;
const CURVE_LINE: u8 = 5;
const CURVE_BSPLINE: u8 = 6;
const CURVE_POLYLINE: u8 = 7;

/// Section of the stream that the next record belongs to (8.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Section {
    Faces,
    Curves,
}

/// Reads one exact-geometry stream payload.
pub(crate) fn read_stream(budget: &Budget, stream_id: u32, payload: &[u8]) -> Res<ExactModel> {
    let precision = match stream_id {
        STREAM_EXACT_F32 => Precision::Single,
        STREAM_EXACT_F64 => Precision::Double,
        other => {
            return Err(bad(format!(
                "stream {other:#010x} is not an exact-geometry stream"
            )));
        }
    };
    let mut cursor = Cursor::new(payload);
    let mut builder = StreamBuilder::new(precision);
    let (tag, _, body) = next_record(&mut cursor)?;
    if tag != TAG_STREAM_INDEX || body.len() != STREAM_INDEX_LEN {
        return Err(bad(format!(
            "exact stream {stream_id:#010x} does not open with its stream index record"
        )));
    }
    let version = Cursor::new(body).u32()?;
    if version != precision.version() {
        return Err(bad(format!(
            "exact stream {stream_id:#010x} stores exact version {version}, not {}",
            precision.version()
        )));
    }
    while !cursor.is_empty() {
        let (tag, offset, body) = next_record(&mut cursor)?;
        builder.record(budget, tag, offset, body)?;
    }
    builder.finish(budget)
}

/// Splits the next TLV record off `cursor`: tag, payload offset, payload.
fn next_record<'a>(cursor: &mut Cursor<'a>) -> Res<(u32, usize, &'a [u8])> {
    let tag = cursor.u32()?;
    let length = index_from_u32(cursor.u32()?);
    let offset = cursor.position();
    let body = cursor.take(length)?;
    Ok((tag, offset, body))
}

/// Record scope that the next terminator closes (8.14).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Scope {
    /// The loop with this global index.
    Loop(usize),
    /// A singular edge use.
    SingularUse,
}

/// Accumulates records and enforces the record order of 8.2.
struct StreamBuilder {
    model: ExactModel,
    section: Section,
    open: Option<Scope>,
    ended: bool,
}

impl StreamBuilder {
    fn new(precision: Precision) -> Self {
        Self {
            model: ExactModel {
                precision,
                faces: Vec::new(),
                loops: Vec::new(),
                edges: Vec::new(),
                pcurves: Vec::new(),
                opaque: Vec::new(),
            },
            section: Section::Faces,
            open: None,
            ended: false,
        }
    }

    fn precision(&self) -> Precision {
        self.model.precision
    }

    fn record(&mut self, budget: &Budget, tag: u32, offset: usize, body: &[u8]) -> Res<()> {
        if self.ended {
            return Err(bad(format!(
                "exact-stream record {tag:#x} at offset {offset} follows the stream terminator"
            )));
        }
        match tag {
            tag if tag == u32::from(EXACT_SURFACE) => {
                self.require_face_section(tag, offset)?;
                let surface = read_surface(budget, self.precision(), offset, body)?;
                budget.entity(1)?;
                budget.charge(1, std::mem::size_of::<Face>(), "exact faces")?;
                self.model.faces.push(Face {
                    surface,
                    loops: Vec::new(),
                    singular_uses: Vec::new(),
                    offset,
                });
            }
            EXACT_LOOP => self.open_loop(budget, offset, body)?,
            tag if tag == u32::from(EXACT_COEDGE) => self.coedge(budget, offset, body)?,
            EXACT_SINGULAR_USE => self.singular_use(budget, offset, body)?,
            TAG_TERMINATOR if body.is_empty() => {
                if self.open.take().is_none() {
                    self.ended = true;
                }
            }
            tag if tag == u32::from(EXACT_EDGE_CURVE) => {
                self.enter(Section::Curves, tag, offset)?;
                let geometry = read_curve::<3>(budget, self.precision(), offset, body)?;
                budget.entity(1)?;
                budget.charge(1, std::mem::size_of::<EdgeCurve>(), "exact edges")?;
                self.model.edges.push(EdgeCurve { geometry, offset });
            }
            tag if tag == u32::from(EXACT_PCURVE) => {
                self.enter(Section::Curves, tag, offset)?;
                let geometry = read_curve::<2>(budget, self.precision(), offset, body)?;
                budget.entity(1)?;
                budget.charge(1, std::mem::size_of::<Pcurve>(), "exact pcurves")?;
                self.model.pcurves.push(Pcurve { geometry, offset });
            }
            _ => {
                if matches!(self.open, Some(Scope::Loop(_))) {
                    return Err(bad(format!(
                        "exact-stream record {tag:#x} at offset {offset} is inside a loop"
                    )));
                }
                budget.entity(1)?;
                self.model.opaque.push(OpaqueRecord { tag });
            }
        }
        Ok(())
    }

    fn require_face_section(&self, tag: u32, offset: usize) -> Res<()> {
        if self.section != Section::Faces || self.open.is_some() {
            return Err(bad(format!(
                "exact-stream record {tag:#x} at offset {offset} is outside the face section \
                 or inside an open loop"
            )));
        }
        Ok(())
    }

    fn enter(&mut self, section: Section, tag: u32, offset: usize) -> Res<()> {
        if section < self.section || self.open.is_some() {
            return Err(bad(format!(
                "exact-stream record {tag:#x} at offset {offset} breaks the section order"
            )));
        }
        self.section = section;
        Ok(())
    }

    fn current_face(&self, tag: u32, offset: usize) -> Res<usize> {
        self.model.faces.len().checked_sub(1).ok_or_else(|| {
            bad(format!(
                "exact-stream record {tag:#x} at offset {offset} precedes every surface record"
            ))
        })
    }

    fn open_loop(&mut self, budget: &Budget, offset: usize, body: &[u8]) -> Res<()> {
        self.require_face_section(EXACT_LOOP, offset)?;
        let face = self.current_face(EXACT_LOOP, offset)?;
        if body.len() != loop_record::LEN {
            return Err(record_length(EXACT_LOOP, offset));
        }
        let marker = Cursor::new(body).i32()?;
        let index = self.model.loops.len();
        let inner = marker != LOOP_OUTER;
        if inner {
            let first = self
                .model
                .faces
                .get(face)
                .and_then(|record| record.loops.first().copied());
            if first.is_none() || usize::try_from(marker).ok() != first {
                return Err(bad(format!(
                    "loop marker {marker} at offset {offset} does not name the first loop of its \
                     face"
                )));
            }
        }
        budget.entity(1)?;
        budget.charge(1, std::mem::size_of::<Loop>(), "exact loops")?;
        self.model.loops.push(Loop {
            face,
            inner,
            coedges: Vec::new(),
            offset,
        });
        if let Some(record) = self.model.faces.get_mut(face) {
            record.loops.push(index);
        }
        self.open = Some(Scope::Loop(index));
        Ok(())
    }

    fn coedge(&mut self, budget: &Budget, offset: usize, body: &[u8]) -> Res<()> {
        let Some(Scope::Loop(open)) = self.open else {
            return Err(bad(format!(
                "coedge record at offset {offset} is outside a loop"
            )));
        };
        if body.len() != coedge_record::LEN {
            return Err(record_length(u32::from(EXACT_COEDGE), offset));
        }
        let mut body = Cursor::new(body);
        let edge = optional_index(body.u32()?);
        let orientation = body.u8()?;
        let pcurve = optional_index(body.u32()?);
        let secondary = optional_index(body.u32()?);
        budget.entity(1)?;
        budget.charge(1, std::mem::size_of::<Coedge>(), "exact coedges")?;
        if let Some(record) = self.model.loops.get_mut(open) {
            record.coedges.push(Coedge {
                edge,
                orientation,
                pcurve,
                secondary,
                offset,
            });
        }
        Ok(())
    }

    fn singular_use(&mut self, budget: &Budget, offset: usize, body: &[u8]) -> Res<()> {
        self.require_face_section(EXACT_SINGULAR_USE, offset)?;
        let face = self.current_face(EXACT_SINGULAR_USE, offset)?;
        let mut fields = Fields::new(body, self.precision());
        let edge = index_from_u32(fields.view.u32()?);
        fields.pair()?;
        fields.finish_bare(EXACT_SINGULAR_USE, offset)?;
        budget.entity(1)?;
        if let Some(record) = self.model.faces.get_mut(face) {
            record.singular_uses.push(SingularUse { edge, offset });
        }
        self.open = Some(Scope::SingularUse);
        Ok(())
    }

    fn finish(self, budget: &Budget) -> Res<ExactModel> {
        if !self.ended {
            return Err(bad("exact stream does not end with its stream terminator"));
        }
        let mut model = self.model;
        check_indexes(&model)?;
        resolve_edge_indexes(&mut model)?;
        super::flatten::composites(budget, &mut model)?;
        Ok(model)
    }
}

fn optional_index(value: u32) -> Option<usize> {
    (value != NO_INDEX).then(|| index_from_u32(value))
}

fn record_length(tag: u32, offset: usize) -> Fault {
    bad(format!(
        "exact-stream record {tag:#x} at offset {offset} has the wrong payload length"
    ))
}

/// Replaces the edge index of every coedge and singular use, an ordinal
/// among the edge records that no composite lists (8.2), with the ordinal
/// of its record among all edge records.
fn resolve_edge_indexes(model: &mut ExactModel) -> Res<()> {
    let members: std::collections::BTreeSet<usize> = model
        .edges
        .iter()
        .filter_map(|curve| match &curve.geometry {
            CurveGeometry::Composite(members) => Some(members.iter().copied()),
            _ => None,
        })
        .flatten()
        .collect();
    let listed: Vec<usize> = (0..model.edges.len())
        .filter(|index| !members.contains(index))
        .collect();
    let resolve = |what: &str, index: usize, offset: usize| {
        listed.get(index).copied().ok_or_else(|| {
            bad(format!(
                "{what} index {index} at offset {offset} is outside the {} edges that no \
                 composite lists",
                listed.len()
            ))
        })
    };
    for record in &mut model.loops {
        for coedge in &mut record.coedges {
            if let Some(edge) = coedge.edge {
                coedge.edge = Some(resolve("coedge edge", edge, coedge.offset)?);
            }
        }
    }
    // A singular use names an edge that a coedge of its face also names, so
    // its index is read in the coedge space.
    for face in &mut model.faces {
        for singular in &mut face.singular_uses {
            singular.edge = resolve("singular-use edge", singular.edge, singular.offset)?;
        }
    }
    Ok(())
}

/// Checks every pcurve index and composite member index against the target
/// section count.
fn check_indexes(model: &ExactModel) -> Res<()> {
    let edges = model.edges.len();
    let pcurves = model.pcurves.len();
    let out_of_range = |what: &str, index: usize, offset: usize| {
        bad(format!(
            "{what} index {index} at offset {offset} is outside its section"
        ))
    };
    for record in &model.loops {
        for coedge in &record.coedges {
            for pcurve in [coedge.pcurve, coedge.secondary].into_iter().flatten() {
                if pcurve >= pcurves {
                    return Err(out_of_range("coedge pcurve", pcurve, coedge.offset));
                }
            }
        }
    }
    for curve in &model.edges {
        if let CurveGeometry::Composite(members) = &curve.geometry
            && let Some(member) = members.iter().find(|member| **member >= edges)
        {
            return Err(out_of_range("composite edge member", *member, curve.offset));
        }
    }
    for curve in &model.pcurves {
        if let CurveGeometry::Composite(members) = &curve.geometry
            && let Some(member) = members.iter().find(|member| **member >= pcurves)
        {
            return Err(out_of_range(
                "composite pcurve member",
                *member,
                curve.offset,
            ));
        }
    }
    Ok(())
}

/// Scalar field reader over one record payload.
struct Fields<'a> {
    view: Cursor<'a>,
    precision: Precision,
}

impl<'a> Fields<'a> {
    fn new(body: &'a [u8], precision: Precision) -> Self {
        Self {
            view: Cursor::new(body),
            precision,
        }
    }

    fn scalar(&mut self) -> Res<f64> {
        match self.precision {
            Precision::Single => self.view.f32().map(f64::from),
            Precision::Double => self.view.f64(),
        }
    }

    fn vector<const N: usize>(&mut self) -> Res<[f64; N]> {
        let mut value = [0.0; N];
        for slot in &mut value {
            *slot = self.scalar()?;
        }
        Ok(value)
    }

    fn pair(&mut self) -> Res<Vec2> {
        self.vector::<2>()
    }

    fn optional_pair(&mut self, present: bool) -> Res<Option<Vec2>> {
        if present {
            self.pair().map(Some)
        } else {
            Ok(None)
        }
    }

    /// A `u32` element count whose elements of `scalars` scalars each must
    /// fit in the unread payload.
    fn count(&mut self, scalars: usize, what: &str) -> Res<usize> {
        let offset = self.view.position();
        let count = self.view.u32()?;
        let width = scalars
            .checked_mul(self.precision.width())
            .ok_or_else(|| bad(format!("{what} element width overflows")))?;
        self.view
            .counted(u64::from(count), width.max(1))
            .ok_or_else(|| {
                bad(format!(
                    "{what} count {count} at offset {offset} exceeds its record"
                ))
            })
    }

    fn scalars(&mut self, budget: &Budget, count: usize, what: &str) -> Res<Vec<f64>> {
        let mut values = filled(budget, count, 0.0, what)?;
        for value in &mut values {
            *value = self.scalar()?;
        }
        Ok(values)
    }

    /// Reads the record end byte and requires the payload to end there.
    fn finish(mut self, tag: u32, offset: usize) -> Res<()> {
        if self.view.u8()? != RECORD_END || !self.view.is_empty() {
            return Err(record_length(tag, offset));
        }
        Ok(())
    }

    /// Requires the payload to end here, with no end byte.
    fn finish_bare(self, tag: u32, offset: usize) -> Res<()> {
        if self.view.is_empty() {
            Ok(())
        } else {
            Err(record_length(tag, offset))
        }
    }
}

fn read_surface(
    budget: &Budget,
    precision: Precision,
    offset: usize,
    body: &[u8],
) -> Res<SurfaceRecord> {
    let mut fields = Fields::new(body, precision);
    let surface_type = fields.view.u8()?;
    let flags = fields.view.u8()?;
    let marker = fields.view.u8()?;
    let has_u = flags & SURFACE_U_RANGE != 0;
    let has_v = marker & SURFACE_V_RANGE != 0;
    let geometry = match surface_type {
        SURFACE_PLANE => SurfaceGeometry::Plane {
            origin: fields.vector()?,
            u_axis: fields.vector()?,
            v_axis: fields.vector()?,
            normal: fields.vector()?,
        },
        SURFACE_CYLINDER => SurfaceGeometry::Cylinder {
            origin: fields.vector()?,
            x: fields.vector()?,
            y: fields.vector()?,
            axis: fields.vector()?,
        },
        SURFACE_CONE => SurfaceGeometry::Cone {
            origin: fields.vector()?,
            x: fields.vector()?,
            y: fields.vector()?,
            axis: fields.vector()?,
            a: fields.scalar()?,
            b: fields.scalar()?,
        },
        SURFACE_SPHERE => SurfaceGeometry::Sphere {
            center: fields.vector()?,
            x: fields.vector()?,
            y: fields.vector()?,
            z: fields.vector()?,
        },
        SURFACE_TORUS => SurfaceGeometry::Torus(Torus {
            origin: fields.vector()?,
            major_cos: fields.vector()?,
            major_sin: fields.vector()?,
            axis: fields.vector()?,
            minor_cos: fields.vector()?,
            minor_axial: fields.vector()?,
            minor_sin: fields.vector()?,
        }),
        SURFACE_BSPLINE => {
            let rational = read_rational(&mut fields, offset)?;
            let mut surface = read_bspline_body(budget, &mut fields, rational, offset)?;
            surface.periodic = [
                flags & SURFACE_U_PERIODIC != 0,
                flags & SURFACE_V_PERIODIC != 0,
            ];
            fields.optional_pair(has_u)?;
            fields.optional_pair(has_v)?;
            fields.finish(u32::from(EXACT_SURFACE), offset)?;
            return Ok(SurfaceRecord {
                geometry: SurfaceGeometry::Bspline(surface),
                embedded: None,
            });
        }
        surface_type => {
            return Ok(SurfaceRecord {
                geometry: SurfaceGeometry::Undefined { surface_type },
                embedded: None,
            });
        }
    };
    fields.optional_pair(has_u)?;
    fields.optional_pair(has_v)?;
    let embedded = read_analytic_tail(budget, fields, offset)?;
    Ok(SurfaceRecord { geometry, embedded })
}

/// Reads the tail of an analytic surface record: one end byte, or an
/// embedded B-spline that ends at the end of the payload (8.10).
fn read_analytic_tail(
    budget: &Budget,
    mut fields: Fields<'_>,
    offset: usize,
) -> Res<Option<BsplineSurface>> {
    if fields.view.remaining() == 1 {
        fields.finish(u32::from(EXACT_SURFACE), offset)?;
        return Ok(None);
    }
    let head = [fields.view.u8()?, fields.view.u8()?, fields.view.u8()?];
    if head != [SURFACE_BSPLINE, 0, 0] {
        return Err(bad(format!(
            "analytic surface record at offset {offset} has an embedded head {head:02x?}"
        )));
    }
    let rational = read_rational(&mut fields, offset)?;
    let surface = read_bspline_body(budget, &mut fields, rational, offset)?;
    fields.finish_bare(u32::from(EXACT_SURFACE), offset)?;
    Ok(Some(surface))
}

fn read_rational(fields: &mut Fields<'_>, offset: usize) -> Res<bool> {
    match fields.view.u8()? {
        0 => Ok(false),
        1 => Ok(true),
        other => Err(bad(format!(
            "B-spline record at offset {offset} has rational byte {other}"
        ))),
    }
}

/// Order and knot vector of one parameter direction.
fn read_knot_axis(
    budget: &Budget,
    fields: &mut Fields<'_>,
    offset: usize,
) -> Res<(usize, Vec<f64>)> {
    let order = index_from_u32(fields.view.u32()?);
    let count = fields.count(1, "knot")?;
    let knots = read_knots(budget, fields, order, count, offset)?;
    Ok((order, knots))
}

/// Reads `count` knots of a B-spline of `order` after checking the order
/// against [`MAX_BSPLINE_DEGREE`] and the count against the order. The knots
/// are finite and do not decrease.
fn read_knots(
    budget: &Budget,
    fields: &mut Fields<'_>,
    order: usize,
    count: usize,
    offset: usize,
) -> Res<Vec<f64>> {
    if order == 0 || count <= order {
        return Err(bad(format!(
            "B-spline record at offset {offset} has order {order} and {count} knots"
        )));
    }
    if order - 1 > MAX_BSPLINE_DEGREE {
        return Err(bad(format!(
            "B-spline record at offset {offset} has degree {}, above {MAX_BSPLINE_DEGREE}",
            order - 1
        )));
    }
    let knots = fields.scalars(budget, count, "exact knots")?;
    let ordered = knots.iter().all(|knot| knot.is_finite())
        && knots.windows(2).all(|pair| pair[0] <= pair[1]);
    if !ordered {
        return Err(bad(format!(
            "B-spline record at offset {offset} has a non-finite or decreasing knot"
        )));
    }
    Ok(knots)
}

fn read_bspline_body(
    budget: &Budget,
    fields: &mut Fields<'_>,
    rational: bool,
    offset: usize,
) -> Res<BsplineSurface> {
    let (u_order, u_knots) = read_knot_axis(budget, fields, offset)?;
    let (v_order, v_knots) = read_knot_axis(budget, fields, offset)?;
    let u_count = index_from_u32(fields.view.u32()?);
    let v_count = index_from_u32(fields.view.u32()?);
    if u_knots.len().checked_sub(u_order) != Some(u_count)
        || v_knots.len().checked_sub(v_order) != Some(v_count)
    {
        return Err(bad(format!(
            "B-spline surface at offset {offset} has a pole grid that does not follow its knots"
        )));
    }
    let total = u_count
        .checked_mul(v_count)
        .and_then(|total| u64::try_from(total).ok())
        .ok_or_else(|| bad("B-spline surface pole count overflows"))?;
    let width = fields
        .precision
        .width()
        .checked_mul(4)
        .ok_or_else(|| bad("B-spline surface pole width overflows"))?;
    let total = fields.view.counted(total, width).ok_or_else(|| {
        bad(format!(
            "B-spline surface at offset {offset} has more poles than bytes"
        ))
    })?;
    let mut poles = filled(budget, total, [0.0; 4], "exact surface poles")?;
    for pole in &mut poles {
        *pole = fields.vector()?;
    }
    Ok(BsplineSurface {
        rational,
        u_order,
        v_order,
        u_knots,
        v_knots,
        u_count,
        v_count,
        poles,
        periodic: [false, false],
    })
}

/// Reads one edge-curve (`N` = 3) or pcurve (`N` = 2) record.
fn read_curve<const N: usize>(
    budget: &Budget,
    precision: Precision,
    offset: usize,
    body: &[u8],
) -> Res<CurveGeometry<N>> {
    let tag = u32::from(if N == 3 {
        EXACT_EDGE_CURVE
    } else {
        EXACT_PCURVE
    });
    let edge_curve = N == 3;
    let mut fields = Fields::new(body, precision);
    let curve_type = fields.view.u8()?;
    let flags = fields.view.u8()?;
    let ranged = flags & CURVE_RANGE != 0;
    let geometry = match curve_type {
        CURVE_CIRCLE if edge_curve => CurveGeometry::Circle(read_conic(&mut fields, ranged)?),
        CURVE_ELLIPSE => CurveGeometry::Ellipse(read_conic(&mut fields, ranged)?),
        CURVE_POINT if edge_curve => CurveGeometry::Point(fields.vector()?),
        CURVE_LINE => CurveGeometry::Line {
            origin: fields.vector()?,
            direction: fields.vector()?,
        },
        CURVE_COMPOSITE => {
            let count = fields.view.u32()?;
            let count = fields
                .view
                .counted(u64::from(count), 4)
                .ok_or_else(|| record_length(tag, offset))?;
            let mut members = filled(budget, count, 0_usize, "exact composite members")?;
            for member in &mut members {
                *member = index_from_u32(fields.view.u32()?);
            }
            CurveGeometry::Composite(members)
        }
        CURVE_BSPLINE => {
            let rational = read_rational(&mut fields, offset)?;
            let order = index_from_u32(fields.view.u32()?);
            let knot_count = fields.count(1, "knot")?;
            let knots = read_knots(budget, &mut fields, order, knot_count, offset)?;
            let pole_count = fields.count(N + 1, "pole")?;
            if knot_count.checked_sub(order) != Some(pole_count) {
                return Err(bad(format!(
                    "B-spline curve at offset {offset} has {pole_count} poles for {knot_count} \
                     knots of order {order}"
                )));
            }
            let mut weighted = filled(budget, pole_count, [0.0; N], "exact curve poles")?;
            let mut weights = filled(budget, pole_count, 0.0, "exact curve weights")?;
            for (point, weight) in weighted.iter_mut().zip(weights.iter_mut()) {
                *point = fields.vector()?;
                *weight = fields.scalar()?;
            }
            let range = fields.optional_pair(ranged && !edge_curve)?;
            CurveGeometry::Bspline(BsplineCurve {
                rational,
                order,
                knots,
                weighted,
                weights,
                range,
            })
        }
        CURVE_POLYLINE => {
            let count = fields.count(N, "polyline point")?;
            let mut points = filled(budget, count, [0.0; N], "exact polyline")?;
            for point in &mut points {
                *point = fields.vector()?;
            }
            CurveGeometry::Polyline(points)
        }
        curve_type => return Ok(CurveGeometry::Undefined { curve_type }),
    };
    fields.finish(tag, offset)?;
    Ok(geometry)
}

fn read_conic<const N: usize>(fields: &mut Fields<'_>, ranged: bool) -> Res<Conic<N>> {
    Ok(Conic {
        center: fields.vector()?,
        x: fields.vector()?,
        y: fields.vector()?,
        range: fields.optional_pair(ranged)?,
    })
}
