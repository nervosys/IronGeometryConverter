//! Composite curves as polylines.
//!
//! New in this port; cadmpeg-codec-pvz 0.6.12 keeps a composite edge curve
//! (spec 8.15, type 2: member indexes of the same section) as a record it
//! cannot evaluate, so its coedges have no derived sense and its edge has no
//! carrier. The iron B-rep holds one curve per edge, so the members are
//! chained into one sampled polyline here, once the stream is read, and every
//! later step (sense, vertices, the edge's curve) sees an ordinary polyline.
//! A composite that cannot be chained (a member that is itself a composite,
//! a member that cannot be evaluated, fewer than two distinct points) becomes
//! an undefined curve, as cadmpeg treats it.

use super::eval::{curve_interval, curve_point, distance};
use super::model::{CurveGeometry, ExactModel};
use crate::pvz::cursor::{Budget, Res};

/// The curve type code of a composite record (8.15).
const CURVE_COMPOSITE: u8 = 2;
/// Samples of a B-spline member per pole, within the bounds below.
const SAMPLES_PER_POLE: usize = 8;
/// Fewest and most samples of one member.
const MIN_SAMPLES: usize = 8;
const MAX_SAMPLES: usize = 2048;
/// Angular step of an arc member, in radians.
const ARC_STEP: f64 = std::f64::consts::PI / 32.0;

/// Replaces every composite edge curve and pcurve of `model` by a polyline.
pub(super) fn composites(budget: &Budget, model: &mut ExactModel) -> Res<()> {
    let edges = chain_all(budget, model.edges.iter().map(|edge| &edge.geometry))?;
    for (edge, flat) in model.edges.iter_mut().zip(edges) {
        if let Some(geometry) = flat {
            edge.geometry = geometry;
        }
    }
    let pcurves = chain_all(budget, model.pcurves.iter().map(|pcurve| &pcurve.geometry))?;
    for (pcurve, flat) in model.pcurves.iter_mut().zip(pcurves) {
        if let Some(geometry) = flat {
            pcurve.geometry = geometry;
        }
    }
    Ok(())
}

/// For each curve of a section, the curve that replaces it, if it is a
/// composite.
fn chain_all<'a, const N: usize>(
    budget: &Budget,
    section: impl Iterator<Item = &'a CurveGeometry<N>>,
) -> Res<Vec<Option<CurveGeometry<N>>>> {
    let curves: Vec<&CurveGeometry<N>> = section.collect();
    let mut out = Vec::with_capacity(curves.len());
    for curve in &curves {
        let CurveGeometry::Composite(members) = curve else {
            out.push(None);
            continue;
        };
        out.push(Some(chain(budget, &curves, members)?));
    }
    Ok(out)
}

fn chain<const N: usize>(
    budget: &Budget,
    curves: &[&CurveGeometry<N>],
    members: &[usize],
) -> Res<CurveGeometry<N>> {
    let undefined = CurveGeometry::Undefined {
        curve_type: CURVE_COMPOSITE,
    };
    let mut pieces: Vec<Vec<[f64; N]>> = Vec::new();
    for member in members {
        let Some(curve) = curves.get(*member) else {
            return Ok(undefined);
        };
        let Some(points) = sample(budget, curve)? else {
            return Ok(undefined);
        };
        if !points.is_empty() {
            pieces.push(points);
        }
    }
    let mut points: Vec<[f64; N]> = Vec::new();
    for (index, piece) in pieces.iter().enumerate() {
        let (Some(first), Some(last)) = (piece.first(), piece.last()) else {
            continue;
        };
        // Which way the piece runs: the end that meets the chain so far, or
        // for the first piece the end that lies nearer the second.
        let anchor = match (points.last(), pieces.get(index + 1)) {
            (Some(end), _) => Some((*end, true)),
            (None, Some(next)) => next.first().zip(next.last()).map(|(a, b)| {
                let near = |p: &[f64; N]| distance(*p, *a).min(distance(*p, *b));
                (
                    if near(first) < near(last) {
                        *first
                    } else {
                        *last
                    },
                    false,
                )
            }),
            (None, None) => None,
        };
        let forward = match anchor {
            Some((point, true)) => distance(point, *first) <= distance(point, *last),
            Some((point, false)) => point == *last,
            None => true,
        };
        let run: Box<dyn Iterator<Item = &[f64; N]>> = if forward {
            Box::new(piece.iter())
        } else {
            Box::new(piece.iter().rev())
        };
        for point in run {
            if points.last().is_none_or(|end| distance(*end, *point) > 0.0) {
                points.push(*point);
            }
        }
    }
    Ok(
        if points.len() >= 2 && points.iter().all(|p| p.iter().all(|v| v.is_finite())) {
            CurveGeometry::Polyline(points)
        } else {
            undefined
        },
    )
}

/// Points along one member, or `None` for a member that cannot be sampled.
fn sample<const N: usize>(budget: &Budget, curve: &CurveGeometry<N>) -> Res<Option<Vec<[f64; N]>>> {
    let count = match curve {
        CurveGeometry::Line { .. } => 2,
        CurveGeometry::Point(_) => 1,
        CurveGeometry::Polyline(points) => points.len(),
        CurveGeometry::Circle(conic) | CurveGeometry::Ellipse(conic) => {
            let [low, high] = conic.range.unwrap_or([0.0, std::f64::consts::TAU]);
            let turn = (high - low).abs();
            if !turn.is_finite() {
                return Ok(None);
            }
            ((turn / ARC_STEP).ceil() as usize).clamp(2, MAX_SAMPLES) + 1
        }
        CurveGeometry::Bspline(spline) => {
            (spline.weights.len() * SAMPLES_PER_POLE).clamp(MIN_SAMPLES, MAX_SAMPLES) + 1
        }
        CurveGeometry::Composite(_) | CurveGeometry::Undefined { .. } => return Ok(None),
    };
    budget.charge(count, N * 8, "composite curve samples")?;
    let points = match curve {
        CurveGeometry::Polyline(points) => points.clone(),
        CurveGeometry::Point(point) => vec![*point],
        _ => {
            let Some([low, high]) = curve_interval(curve) else {
                return Ok(None);
            };
            let steps = count.saturating_sub(1).max(1);
            let mut points = Vec::with_capacity(count);
            for step in 0..count {
                let t = low + (high - low) * (step as f64) / (steps as f64);
                let Some(point) = curve_point(curve, t) else {
                    return Ok(None);
                };
                points.push(point);
            }
            points
        }
    };
    Ok(Some(points))
}
