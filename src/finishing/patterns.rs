//! XY scan patterns for drop-cutter surface finishing: spiral, radial and
//! curves projected onto the surface (the usual Spiral, Radial and Project
//! strategies of commercial CAM). Each pattern yields XY polylines; the
//! surface finishing plan lifts every vertex onto the protected surface and
//! certifies every chord between them (path error and continuous clearance).
use crate::motion::MIN_LINE_MM;
use crate::trace::{TracePath, TraceSegment};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

/// How the cutter covers the surface.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum FinishPattern {
    /// Straight rows along `axis`, `stepover_mm` apart, entered from outside
    /// the stock.
    #[default]
    Raster,
    /// One Archimedean spiral about `center_mm` with ring pitch `stepover_mm`.
    Spiral {
        center_mm: [f64; 2],
        #[serde(default)]
        inner_radius_mm: f64,
        /// Default: reach every point of the stock (plus the cutter radius).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        outer_radius_mm: Option<f64>,
        /// Start at the inner radius and work outward (default inward).
        #[serde(default)]
        outward: bool,
        /// Clockwise seen from +Z (default counter-clockwise).
        #[serde(default)]
        clockwise: bool,
    },
    /// Straight spokes from `center_mm`, `angular_step_deg` apart.
    Radial {
        center_mm: [f64; 2],
        angular_step_deg: f64,
        #[serde(default)]
        inner_radius_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        outer_radius_mm: Option<f64>,
        /// Angle of the first spoke, counter-clockwise from +X.
        #[serde(default)]
        start_angle_deg: f64,
        /// Alternate spoke direction (outward, inward, ...) to shorten links;
        /// otherwise every spoke runs outward.
        #[serde(default = "yes")]
        alternate: bool,
        /// The most the spokes may be apart, measured along the surface
        /// (#41): shorter spokes are added between them from where they
        /// are farther apart than this (`radial_bounded`). None: the spokes
        /// of `angular_step_deg` alone, as far apart as the radius makes
        /// them.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_stepover_mm: Option<f64>,
    },
    /// Given XY curves, followed on the surface (tool tip on the offset
    /// surface; the curves are not offset by the tool radius).
    Project { paths: Vec<TracePath> },
    /// Passes morphed between two XY guide curves (both followed from their
    /// start), at most `stepover_mm` apart: blends between two edges or rails.
    Morph {
        from: TracePath,
        to: TracePath,
        /// Leave a pass out over the stretches where the passes either
        /// side of it are within a stepover of each other (the paths close
        /// in): see `morph`.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        skip_crowded_passes: bool,
        /// Side curves for a region with four boundaries: from the start
        /// of `from` to the start of `to`, and from their ends. The passes
        /// then start on the first and end on the second (a Coons patch:
        /// see `morph`). Both or neither.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        start_side: Option<TracePath>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        end_side: Option<TracePath>,
    },
    /// Concave creases where the ball touches two faces at once (inside
    /// corners, valleys): contact normals across a crease differ by at least
    /// `min_angle_deg`.
    /// Constant stepover: offsets of the stock outline (grown by the tool
    /// radius) measured along the surface, `stepover_mm` apart.
    Scallop,
    /// Scallop guides from the boundary distance on a triangulated
    /// ball-centre grid, without the eight-direction graph restriction.
    ScallopIntrinsic,
    /// Constant stepover measured along the part's surface from a seed:
    /// iso-lines of the geodesic distance, `stepover_mm` apart, the spacing
    /// measured and the scallop reported (#12).
    Geodesic {
        seed: GeodesicSeed,
        /// Tool-centre mode (#119): the stepover measured along the surface
        /// the ball's centre moves on, not the part's surface.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        tool_centre: bool,
    },
    Pencil {
        #[serde(default = "pencil_angle")]
        min_angle_deg: f64,
        /// Detection grid spacing. Default: a quarter of the tool radius.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        sample_mm: Option<f64>,
        /// Spacing of the optional stock-guided flanking passes.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rest_stepover_mm: Option<f64>,
        /// Flanking passes on each side of a crease, `rest_stepover_mm`
        /// apart (1 when not given).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rest_passes: Option<u32>,
    },
}
/// Where geodesic passes start: the distance along the surface is measured
/// from here.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum GeodesicSeed {
    /// The region's boundary (the stock outline grown by the tool radius):
    /// passes work inward.
    Boundary,
    /// A point (XY): rings around it, the first half a stepover out.
    Point { xy_mm: [f64; 2] },
    /// A curve (XY polyline), itself the first pass: passes parallel to it
    /// along the surface.
    Curve { points_mm: Vec<[f64; 2]> },
}
fn pencil_angle() -> f64 {
    20.
}
fn yes() -> bool {
    true
}
impl FinishPattern {
    pub fn is_raster(&self) -> bool {
        matches!(self, Self::Raster)
    }
    pub fn name(&self) -> &'static str {
        match self {
            Self::Raster => "parallel",
            Self::Spiral { .. } => "spiral",
            Self::Radial { .. } => "radial",
            Self::Project { .. } => "project",
            Self::Morph { .. } => "morph",
            Self::Pencil { .. } => "pencil",
            Self::Scallop | Self::ScallopIntrinsic => "scallop",
            Self::Geodesic { .. } => "geodesic",
        }
    }
}

/// Angle step whose chord stays within `sagitta` of a circle of `radius`.
fn arc_step(radius: f64, sagitta: f64) -> f64 {
    if radius <= sagitta {
        PI / 8.
    } else {
        (2. * metallic::acos(1. - sagitta / radius)).clamp(1e-6, PI / 8.)
    }
}

/// The curve a pattern polyline was chorded from, chorded again finer
/// (`fit_arcs`, #23): the same curve from the same start to the same end.
/// The two are one pass chorded twice, so no finer pass is ever matched up
/// with a coarser one: `locate` says which stretch of the curve is cut, and
/// `stretch` gives that stretch in the finer chords.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Finer {
    pub points: Vec<[f64; 2]>,
    /// Where each point is along the coarser polyline: the number of the
    /// vertex before it plus the part of that vertex's chord up to it.
    pub at: Vec<f64>,
}
impl Finer {
    /// The same curve run the other way; its coarser polyline has
    /// `vertices` vertices.
    fn reversed(mut self, vertices: usize) -> Self {
        let last = vertices.saturating_sub(1) as f64;
        self.points.reverse();
        self.at.reverse();
        for at in &mut self.at {
            *at = last - *at;
        }
        self
    }
    /// The point of the finer polyline at a place along the coarser one.
    fn place(&self, at: f64) -> [f64; 2] {
        let last = self.points.len() - 1;
        let k = self.at.partition_point(|&a| a <= at).clamp(1, last);
        let (a, b) = (self.points[k - 1], self.points[k]);
        let (from, to) = (self.at[k - 1], self.at[k]);
        let t = if to > from {
            ((at - from) / (to - from)).clamp(0., 1.)
        } else {
            1.
        };
        if t == 1. {
            b
        } else {
            [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
        }
    }
    /// The finer polyline between two places along the coarser one.
    ///
    /// `bounds`: the rectangle the coarser passes were clipped to. The curve
    /// bulges past its chord by up to the path error, so an end that was
    /// clipped can lie as much outside it; such an end is drawn back along
    /// the curve to the rectangle, no farther than the clipped chord goes.
    pub fn stretch(
        &self,
        from: f64,
        to: f64,
        bounds: Option<([f64; 2], [f64; 2])>,
    ) -> Vec<[f64; 2]> {
        let first = self.at.partition_point(|&a| a <= from);
        let last = self.at.partition_point(|&a| a < to).max(first);
        let mut run = Vec::with_capacity(last - first + 2);
        run.push((from, self.place(from)));
        run.extend((first..last).map(|k| (self.at[k], self.points[k])));
        run.push((to, self.place(to)));
        let mut kept = 0..run.len();
        if let Some((lo, hi)) = bounds {
            let inside = |p: [f64; 2]| (0..2).all(|k| p[k] >= lo[k] && p[k] <= hi[k]);
            // Where the way from `a` (inside) to `b` (outside) leaves.
            let edge = |a: [f64; 2], b: [f64; 2]| {
                let mut t = 1f64;
                for k in 0..2 {
                    if b[k] < lo[k] {
                        t = t.min((lo[k] - a[k]) / (b[k] - a[k]));
                    } else if b[k] > hi[k] {
                        t = t.min((hi[k] - a[k]) / (b[k] - a[k]));
                    }
                }
                [0, 1].map(|k| (a[k] + t * (b[k] - a[k])).clamp(lo[k], hi[k]))
            };
            while kept.len() > 1 && !inside(run[kept.start].1) {
                let (at, next) = run[kept.start + 1];
                if at > from.ceil() {
                    break;
                }
                if inside(next) {
                    run[kept.start].1 = edge(next, run[kept.start].1);
                    break;
                }
                kept.start += 1;
            }
            while kept.len() > 1 && !inside(run[kept.end - 1].1) {
                let (at, before) = run[kept.end - 2];
                if at < to.floor() {
                    break;
                }
                if inside(before) {
                    run[kept.end - 1].1 = edge(before, run[kept.end - 1].1);
                    break;
                }
                kept.end -= 1;
            }
        }
        let mut points: Vec<[f64; 2]> = Vec::with_capacity(kept.len());
        for &(_, p) in &run[kept] {
            push_apart(&mut points, p);
        }
        points
    }
}

/// A curve's points, and the same curve in finer chords where asked for.
pub(crate) type Chorded = (Vec<[f64; 2]>, Option<Finer>);

/// Add a point unless it is the last one again, to within what is no move.
pub(crate) fn push_apart(points: &mut Vec<[f64; 2]>, p: [f64; 2]) {
    let apart = |q: &[f64; 2]| metallic::hypot(p[0] - q[0], p[1] - q[1]) >= MIN_LINE_MM;
    if points.last().is_none_or(apart) {
        points.push(p);
    }
}

/// Which stretch of `curve` the pass is, at or after `from` (a place along
/// it, as `Finer::at` counts): `clip` and `air_runs` keep a pattern's order
/// and direction, and only cut its chords, so a pass is a run of the
/// curve's own vertices, the same to the bit, between two points on its
/// chords. None where the pass is not that.
pub(crate) fn locate(pass: &[[f64; 2]], curve: &[[f64; 2]], from: f64) -> Option<(f64, f64)> {
    // The part of the way from `a` to `b` a point on that chord is.
    let along = |p: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        let d = [b[0] - a[0], b[1] - a[1]];
        let v = [p[0] - a[0], p[1] - a[1]];
        let ll = d[0] * d[0] + d[1] * d[1];
        let t = if ll > 0. {
            ((v[0] * d[0] + v[1] * d[1]) / ll).clamp(0., 1.)
        } else {
            0.
        };
        (metallic::hypot(v[0] - t * d[0], v[1] - t * d[1]) <= 1e-9).then_some(t)
    };
    let chords = pass.len().checked_sub(1).filter(|&n| n > 0)?;
    let start = from.max(0.) as usize;
    for first in start.. {
        // The chords of the curve the pass starts and ends on.
        let last = first + chords - 1;
        if last + 1 >= curve.len() {
            return None;
        }
        if pass[1..chords] != curve[first + 1..=last] {
            continue;
        }
        if let (Some(a), Some(b)) = (
            along(pass[0], curve[first], curve[first + 1]),
            along(pass[chords], curve[last], curve[last + 1]),
        ) {
            let (a, b) = (first as f64 + a, last as f64 + b);
            if a >= from - 1e-9 && b > a {
                return Some((a, b));
            }
        }
    }
    None
}

fn check_points(count: f64, what: &str) -> Result<(), String> {
    if !count.is_finite() || count > u32::MAX as f64 {
        return Err(format!("{what} needs too many vertices ({count:.0})"));
    }
    crate::resources::check_memory(count as u128 * 16, what)
}

fn push_spiral_point(
    points: &mut Vec<[f64; 2]>,
    point: [f64; 2],
    limit: usize,
) -> Result<(), String> {
    if points.len() >= limit {
        return Err(
            "spiral pattern exhausted its checked point buffer; increase pitch or chord tolerance"
                .into(),
        );
    }
    points.push(point);
    Ok(())
}

/// Default outer radius: the farthest corner of the region from the center.
pub(crate) fn reach(center: [f64; 2], lo: [f64; 2], hi: [f64; 2]) -> f64 {
    [lo[0], hi[0]]
        .iter()
        .flat_map(|x| [lo[1], hi[1]].map(|y| metallic::hypot(x - center[0], y - center[1])))
        .fold(0., f64::max)
}

/// A spiral's points from their radii and angles, the angles growing from 0.
///
/// These vertices are clipped and swept into stock. Even a last-bit host
/// trig difference can change a clipped endpoint (#353).
fn place_turns(turns: &mut [[f64; 2]], center: [f64; 2], clockwise: bool) {
    let sign = if clockwise { -1. } else { 1. };
    for turn in turns {
        let [r, theta] = *turn;
        let (sin, cos) = metallic::sincos(sign * theta);
        *turn = [center[0] + r * cos, center[1] + r * sin];
    }
}

/// The spiral through `turns` (radii and growing angles, the radius linear
/// in the angle between them) chorded within `sagitta`: its own radii and
/// angles, and where each is along `turns`.
fn finer_turns(turns: &[[f64; 2]], sagitta: f64) -> Result<Finer, String> {
    let ([mut r, mut theta], [outer, total]) = (turns[0], turns[turns.len() - 1]);
    let max_points = ((total - theta) / arc_step(outer, sagitta)).ceil() + 2.;
    // Each point has its place along the coarser turns too.
    check_points(1.5 * max_points, "spiral pattern")?;
    let max_points = max_points as usize;
    let mut points = Vec::with_capacity(max_points);
    let mut at = Vec::with_capacity(max_points);
    push_spiral_point(&mut points, [r, theta], max_points)?;
    at.push(0.);
    let mut k = 0;
    while theta < total {
        theta = (theta + arc_step(r, sagitta)).min(total);
        while k + 2 < turns.len() && turns[k + 1][1] <= theta {
            k += 1;
        }
        let ([r0, from], [r1, to]) = (turns[k], turns[k + 1]);
        let t = if theta < to {
            (theta - from) / (to - from)
        } else {
            1.
        };
        r = if t == 1. { r1 } else { r0 + t * (r1 - r0) };
        push_spiral_point(&mut points, [r, theta], max_points)?;
        at.push(k as f64 + t);
    }
    Ok(Finer { points, at })
}

/// `finer`: also the same spiral chorded within that sagitta.
#[allow(clippy::too_many_arguments)]
pub(crate) fn spiral(
    center: [f64; 2],
    inner: f64,
    outer: f64,
    pitch: f64,
    outward: bool,
    clockwise: bool,
    sagitta: f64,
    finer: Option<f64>,
) -> Result<Chorded, String> {
    let turns = (outer - inner) / pitch;
    let total = TAU * turns;
    // Every angular increment is at least the outer radius's step. Bound the
    // whole interval before allocating, including the start and final point.
    let max_points = (total / arc_step(outer, sagitta)).ceil() + 2.;
    check_points(max_points, "spiral pattern")?;
    let max_points = max_points as usize;
    let point = |theta: f64| [inner + pitch * theta / TAU, theta];
    let mut points = Vec::with_capacity(max_points);
    push_spiral_point(&mut points, point(0.), max_points)?;
    let mut theta = 0.;
    while theta < total {
        let r = inner + pitch * theta / TAU;
        theta = (theta + arc_step(r, sagitta)).min(total);
        // Floating-point accumulation can exceed the mathematical count bound.
        // Never let Vec grow beyond the allocation that passed the preflight.
        push_spiral_point(&mut points, point(theta), max_points)?;
    }
    let finer = finer.map(|s| finer_turns(&points, s)).transpose()?;
    Ok(placed_spiral(points, finer, center, outward, clockwise))
}

/// A spiral's turns, and its finer ones, as points in the order they are cut.
fn placed_spiral(
    mut points: Vec<[f64; 2]>,
    mut finer: Option<Finer>,
    center: [f64; 2],
    outward: bool,
    clockwise: bool,
) -> Chorded {
    place_turns(&mut points, center, clockwise);
    if let Some(finer) = &mut finer {
        place_turns(&mut finer.points, center, clockwise);
    }
    if !outward {
        points.reverse();
        finer = finer.map(|f| f.reversed(points.len()));
    }
    (points, finer)
}

pub(crate) fn radial(
    center: [f64; 2],
    inner: f64,
    outer: f64,
    step_rad: f64,
    start_rad: f64,
    alternate: bool,
) -> Vec<Vec<[f64; 2]>> {
    let spokes = (TAU / step_rad - 1e-9).ceil().max(1.) as usize;
    let step = TAU / spokes as f64;
    (0..spokes)
        .map(|k| {
            let angle = start_rad + k as f64 * step;
            let (s, c) = metallic::sincos(angle);
            let a = [center[0] + inner * c, center[1] + inner * s];
            let b = [center[0] + outer * c, center[1] + outer * s];
            if alternate && k % 2 == 1 {
                vec![b, a]
            } else {
                vec![a, b]
            }
        })
        .collect()
}

/// A facet as the patterns about a centre see it: the angles it spans from
/// the centre (from, span) and its unit normal.
type PolarFacet = (f64, f64, [f64; 3]);

/// The upward facets of `triangles` by the rings about `center` they reach
/// (`rings` of `width` from `inner`), each grown by `reach`: the cutter's
/// radius, as the ball's contact lies within it of the cutter's axis.
#[allow(clippy::too_many_arguments)]
fn polar_facets(
    center: [f64; 2],
    inner: f64,
    width: f64,
    rings: usize,
    triangles: &[[[f64; 3]; 3]],
    reach: f64,
    what: &str,
    cancel: &impl crate::stock::CancelSignal,
) -> Result<Vec<Vec<PolarFacet>>, String> {
    let cancelled = || -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err(format!("{what} cancelled"));
        }
        Ok(())
    };
    // Per ring, the facets that reach it: the angles they span (from, span)
    // and their unit normal. A facet over or within `reach` of the centre
    // spans every angle.
    crate::resources::check_memory(triangles.len() as u128 * 48, what)?;
    let mut facets: Vec<Vec<(f64, f64, [f64; 3])>> = vec![vec![]; rings];
    for (k, tri) in triangles.iter().enumerate() {
        if k % 4096 == 0 {
            cancelled()?;
        }
        let [a, b, c] = *tri;
        let (u, v) = (
            [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
            [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
        );
        let n = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        // A facet that faces sideways or down has no area the ball rests
        // on from above (as for the slope-aware rows of a raster).
        if l == 0. || n[2] <= 0. {
            continue;
        }
        let n = [n[0] / l, n[1] / l, n[2] / l];
        let xy = [a, b, c].map(|p| [p[0] - center[0], p[1] - center[1]]);
        let far = xy.iter().map(|p| p[0].hypot(p[1])).fold(0., f64::max);
        // The least distance from the centre to the facet in plan: 0 when
        // the centre is in it.
        let side = |p: [f64; 2], q: [f64; 2]| p[0] * q[1] - p[1] * q[0];
        let signs = [side(xy[0], xy[1]), side(xy[1], xy[2]), side(xy[2], xy[0])];
        let holds = signs.iter().all(|&s| s >= 0.) || signs.iter().all(|&s| s <= 0.);
        let near = if holds {
            0.
        } else {
            (0..3)
                .map(|i| {
                    let (p, q) = (xy[i], xy[(i + 1) % 3]);
                    let d = [q[0] - p[0], q[1] - p[1]];
                    let ll = d[0] * d[0] + d[1] * d[1];
                    let t = if ll > 0. {
                        (-(p[0] * d[0] + p[1] * d[1]) / ll).clamp(0., 1.)
                    } else {
                        0.
                    };
                    (p[0] + t * d[0]).hypot(p[1] + t * d[1])
                })
                .fold(f64::INFINITY, f64::min)
        };
        let (from, span) = if near <= reach {
            (0., TAU)
        } else {
            // The facet does not hold the centre: its corners' angles lie
            // within half a turn of the first one's.
            let first = xy[0][1].atan2(xy[0][0]);
            let (mut lo, mut hi) = (0f64, 0f64);
            for p in &xy[1..] {
                let mut d = p[1].atan2(p[0]) - first;
                if d > PI {
                    d -= TAU;
                } else if d < -PI {
                    d += TAU;
                }
                lo = lo.min(d);
                hi = hi.max(d);
            }
            let halo = (reach / near).min(1.).asin();
            (first + lo - halo, (hi - lo + 2. * halo).min(TAU))
        };
        let k0 = (((near - reach - inner) / width).floor().max(0.)) as usize;
        let k1 = ((far + reach - inner) / width).floor();
        if k1 < 0. {
            continue;
        }
        for ring in facets
            .iter_mut()
            .take((k1 as usize + 1).min(rings))
            .skip(k0)
        {
            ring.push((from, span, n));
        }
    }
    Ok(facets)
}

/// A spiral whose turns are no farther apart than `pitch` along the
/// surface (#40): `spiral`, with the pitch at each radius the given one
/// times the least cosine of the surface's slope along the radius there
/// (the direction from one turn to the next).
///
/// The slope is taken from the part's facets and never under-estimated:
/// over rings a `pitch` wide, a ring's cosine is the least of the facets
/// that reach it, each grown by `reach` (the cutter's radius), with the
/// facet's slope along the radius taken at the angle it is greatest over
/// the angles the facet spans. The pitch at a radius uses the least cosine
/// of its ring and the rings either side, so every part of the way from
/// one turn to the next (at most a `pitch`, so at most two rings) was
/// advanced at no more than the least cosine of the rings it crosses.
///
/// Returns the points, the same turns chorded within the sagitta `finer`
/// (where given) and the least pitch used. A surface so steep along the
/// radius that the pitch falls to `guard` is refused.
#[allow(clippy::too_many_arguments)]
pub(crate) fn spiral_sloped(
    center: [f64; 2],
    inner: f64,
    outer: f64,
    pitch: f64,
    outward: bool,
    clockwise: bool,
    sagitta: f64,
    finer: Option<f64>,
    triangles: &[[[f64; 3]; 3]],
    reach: f64,
    guard: f64,
    cancel: &impl crate::stock::CancelSignal,
) -> Result<(Chorded, f64), String> {
    let rings = (((outer - inner) / pitch).ceil() as usize).clamp(1, 4096);
    let width = (outer - inner) / rings as f64;
    let facets = polar_facets(
        center,
        inner,
        width,
        rings,
        triangles,
        reach,
        "spiral slopes",
        cancel,
    )?;
    let cosines: Vec<f64> = facets
        .iter()
        .map(|ring| {
            ring.iter().fold(1f64, |least, &(from, span, n)| {
                // The normal's part along the radius at angle t is
                // nx cos t + ny sin t = A cos(t - phi); greatest in size
                // over the facet's angles at an end, or A where they hold
                // phi or phi + pi.
                let amplitude = n[0].hypot(n[1]);
                let phi = n[1].atan2(n[0]);
                let along = if span >= TAU || (phi - from).rem_euclid(PI) <= span {
                    amplitude
                } else {
                    amplitude
                        * (from - phi)
                            .cos()
                            .abs()
                            .max((from + span - phi).cos().abs())
                };
                least.min(n[2] / n[2].hypot(along))
            })
        })
        .collect();
    let pitch_at = |r: f64| {
        let k = (((r - inner) / width).floor().max(0.) as usize).min(rings - 1);
        let least = cosines[k.saturating_sub(1)..=(k + 1).min(rings - 1)]
            .iter()
            .fold(1f64, |m, &c| m.min(c));
        pitch * least
    };
    let least = cosines.iter().fold(1f64, |m, &c| m.min(c)) * pitch;
    if least.is_nan() || least <= guard {
        return Err(format!(
            "slope-aware spiral stepover falls below the planning tolerance (the surface is too steep along the spiral's radius: a pitch of {least:.2e} mm); finish that area with a waterline or steep-and-shallow pass, or bound the slope with slope_to_deg"
        ));
    }
    // No more points than the tightest pitch all the way would take.
    let max_points = (TAU * (outer - inner) / least / arc_step(outer, sagitta)).ceil() + 2.;
    check_points(max_points, "spiral pattern")?;
    let max_points = max_points as usize;
    let mut points = vec![];
    let (mut r, mut theta) = (inner, 0f64);
    push_spiral_point(&mut points, [r, theta], max_points)?;
    while r < outer {
        if points.len() % 4096 == 0 && cancel.is_cancelled() {
            return Err("spiral planning cancelled".into());
        }
        let step = arc_step(r, sagitta);
        let advance = pitch_at(r) * step / TAU;
        if r + advance >= outer {
            // The last stretch ends on the outer radius.
            theta += step * (outer - r) / advance;
            r = outer;
        } else {
            theta += step;
            r += advance;
        }
        push_spiral_point(&mut points, [r, theta], max_points)?;
    }
    let finer = finer.map(|s| finer_turns(&points, s)).transpose()?;
    let placed = placed_spiral(points, finer, center, outward, clockwise);
    Ok((placed, least))
}

/// The ratio of the radii the spokes of `radial_bounded` start and end on:
/// a spoke runs at most this many times farther in than it needs.
const RADIAL_LADDER: f64 = 1.189_207_115_002_721;

/// How far apart, at most, `radial_bounded` halves the angle between two
/// spokes: 2^16 spokes in place of one. A wedge that needs more has a
/// surface too steep across the spokes for them.
const RADIAL_HALVINGS: usize = 16;

/// Spokes as XY polylines, and what was made of them.
type Spokes = (Vec<Vec<[f64; 2]>>, RadialSpokes);

/// A wedge still to look at (`radial_bounded`): its two angles, the runs of
/// rings its middle spoke could be wanted on, and how often it was halved.
type Wedge = (f64, f64, Vec<(usize, usize)>, usize);

/// What `radial_bounded` made.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct RadialSpokes {
    /// The spokes of the angular step, from the inner to the outer radius.
    pub base: usize,
    /// The shorter spokes added between them.
    pub added: usize,
    /// The most a wedge was halved.
    pub halvings: usize,
}

/// Radial spokes no farther apart than `max_gap` along the surface (#41).
///
/// The spokes of `step_rad` run from `inner` to `outer`, as `radial` gives
/// them. Two neighbours an angle `w` apart are `rho w` apart in plan at
/// radius `rho`, and along the surface that over the cosine of its slope
/// across the spokes there (the direction from one spoke to the next: the
/// tangent of the circle). Where that is more than `max_gap`, a spoke is
/// added half way between them, over just those radii, and the two halves
/// are treated the same way.
///
/// The slope is taken from the part's facets, never under-estimated: over
/// rings a `max_gap` wide, a wedge's cosine in a ring is the least of the
/// facets that reach the ring and the wedge, each grown by `reach` (the
/// cutter's radius: the ball's contact lies within it of the spoke), with
/// the facet's slope across the spokes taken at the angle of the wedge
/// where it is greatest. A ring's gap is taken at its outer radius.
///
/// So neighbouring spokes are nowhere more than `max_gap` apart along the
/// surface, and an added spoke starts where its neighbours are between
/// half of that and all of it apart (to within a ring): spokes are not
/// crowded where few are needed. With `alternate` the spokes are one
/// path, cut band by band of the radius; without it each runs outward on
/// its own. A facet so steep across the spokes that
/// a wedge would be halved more than `RADIAL_HALVINGS` times is refused.
#[allow(clippy::too_many_arguments)]
pub(crate) fn radial_bounded(
    center: [f64; 2],
    inner: f64,
    outer: f64,
    step_rad: f64,
    start_rad: f64,
    alternate: bool,
    max_gap: f64,
    triangles: &[[[f64; 3]; 3]],
    reach: f64,
    cancel: &impl crate::stock::CancelSignal,
) -> Result<Spokes, String> {
    let cancelled = || -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("radial planning cancelled".into());
        }
        Ok(())
    };
    let base = (TAU / step_rad - 1e-9).ceil().max(1.) as usize;
    let step = TAU / base as f64;
    // Rings: a max_gap wide, or wider where that would be more than 4096.
    let rings = (((outer - inner) / max_gap).ceil() as usize).clamp(1, 4096);
    let width = (outer - inner) / rings as f64;
    let facets = polar_facets(
        center,
        inner,
        width,
        rings,
        triangles,
        reach,
        "radial spoke slopes",
        cancel,
    )?;
    // The least cosine of the slope across the spokes over a wedge in a ring.
    let cosine = |a: f64, b: f64, ring: usize| -> f64 {
        let mut least = 1f64;
        for &(from, span, n) in &facets[ring] {
            // Whether [from, from + span] meets [a, b], whatever turn each
            // is written in.
            let d = (a - from).rem_euclid(TAU);
            if span < TAU && d > span && d + (b - a) < TAU {
                continue;
            }
            // The normal's part across the spokes at angle t is
            // -nx sin t + ny cos t = A cos(t - phi); greatest in size over
            // [a, b] at an end, or A where the wedge holds phi or phi + pi.
            let amplitude = n[0].hypot(n[1]);
            let phi = (-n[0]).atan2(n[1]);
            let d = (phi - a).rem_euclid(PI);
            let across = if d <= b - a {
                amplitude
            } else {
                amplitude * (a - phi).cos().abs().max((b - a + a - phi).cos().abs())
            };
            least = least.min(n[2] / n[2].hypot(across));
        }
        least
    };
    // (angle, from radius, to radius)
    let mut pieces: Vec<(f64, f64, f64)> = vec![];
    let mut made = RadialSpokes {
        base,
        ..Default::default()
    };
    // Wedges still to look at: its two angles, the rings its middle spoke
    // could be wanted on (those both its sides run on), how often halved.
    let mut stack: Vec<Wedge> = (0..base)
        .rev()
        .map(|k| {
            let a = start_rad + k as f64 * step;
            (a, a + step, vec![(0, rings)], 0)
        })
        .collect();
    for k in 0..base {
        pieces.push((start_rad + k as f64 * step, inner, outer));
    }
    while let Some((a, b, runs, depth)) = stack.pop() {
        cancelled()?;
        let mut wanted: Vec<(usize, usize)> = vec![];
        for &(k0, k1) in &runs {
            for ring in k0..k1 {
                let radius = inner + (ring + 1) as f64 * width;
                if radius * (b - a) > max_gap * cosine(a, b, ring) {
                    match wanted.last_mut() {
                        Some(last) if last.1 == ring => last.1 = ring + 1,
                        _ => wanted.push((ring, ring + 1)),
                    }
                }
            }
        }
        if wanted.is_empty() {
            continue;
        }
        if depth == RADIAL_HALVINGS {
            return Err(format!(
                "radial finishing: the surface is too steep across the spokes near {:.3} degrees for max_stepover_mm {max_gap} (a spoke every {:.2e} degrees would still be too far apart along it); finish that area with a waterline or steep-and-shallow pass, or bound the slope with slope_to_deg",
                (0.5 * (a + b)).to_degrees().rem_euclid(360.),
                (b - a).to_degrees() / 2.
            ));
        }
        let middle = 0.5 * (a + b);
        for &(k0, k1) in &wanted {
            pieces.push((
                middle,
                inner + k0 as f64 * width,
                (inner + k1 as f64 * width).min(outer),
            ));
        }
        made.added += wanted.len();
        made.halvings = made.halvings.max(depth + 1);
        crate::resources::check_memory(pieces.len() as u128 * 64, "radial spokes")?;
        stack.push((middle, b, wanted.clone(), depth + 1));
        stack.push((a, middle, wanted, depth + 1));
    }
    pieces.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.total_cmp(&q.1)));
    let ends = |&(angle, r0, r1): &(f64, f64, f64)| {
        let (s, c) = metallic::sincos(angle);
        (
            [center[0] + r0 * c, center[1] + r0 * s],
            [center[0] + r1 * c, center[1] + r1 * s],
        )
    };
    if !alternate {
        // Every spoke on its own, outward.
        let spokes = pieces
            .iter()
            .map(|piece| {
                let (a, b) = ends(piece);
                vec![a, b]
            })
            .collect();
        return Ok((spokes, made));
    }
    // One path, in bands: the radii are cut into bands whose ends are a
    // ladder of radii in a fixed ratio (`RADIAL_LADDER`), every spoke is
    // made to start and end on the ladder (starting lower and ending higher
    // than it needs: more spoke, never less), and each band is cut out along
    // one of its spokes, across to the next at the band's outer end, in
    // along it, across at its inner end, and so on round, the next band
    // back the other way. The crossings are between neighbours, so no
    // longer than the bound; the spokes each on their own would be a
    // retract, a rapid and a plunge apiece, and joined end to end across
    // their different lengths they cut twice their own length (measured).
    let mut ladder = vec![inner];
    let mut rung = if inner > 0. {
        inner
    } else {
        max_gap.min(outer)
    };
    while rung < outer {
        if rung > inner {
            ladder.push(rung);
        }
        rung *= RADIAL_LADDER;
    }
    ladder.push(outer);
    let low = |r: f64| ladder.partition_point(|&l| l <= r + 1e-12 * outer).max(1) - 1;
    let high = |r: f64| {
        ladder
            .partition_point(|&l| l < r - 1e-12 * outer)
            .min(ladder.len() - 1)
    };
    // Per band, the angles of the spokes that run through it, in order.
    let mut bands: Vec<Vec<f64>> = vec![vec![]; ladder.len() - 1];
    for &(angle, r0, r1) in &pieces {
        for band in bands.iter_mut().take(high(r1)).skip(low(r0)) {
            if band.last() != Some(&angle) {
                band.push(angle);
            }
        }
    }
    let mut path: Vec<[f64; 2]> = vec![];
    let mut forward = true;
    for (j, angles) in bands.iter().enumerate() {
        cancelled()?;
        if angles.is_empty() {
            continue;
        }
        crate::resources::check_memory(
            (path.len() + 2 * angles.len()) as u128 * 16,
            "radial spokes",
        )?;
        let (r0, r1) = (ladder[j], ladder[j + 1]);
        let order: Box<dyn Iterator<Item = &f64>> = if forward {
            Box::new(angles.iter())
        } else {
            Box::new(angles.iter().rev())
        };
        // Out first where the path is at this band's inner end (or starts),
        // in first where it is at its outer end.
        let mut out = path.last().is_none_or(|p| {
            let rho = (p[0] - center[0]).hypot(p[1] - center[1]);
            (rho - r0).abs() <= (rho - r1).abs()
        });
        for &angle in order {
            let (a, b) = ends(&(angle, r0, r1));
            for p in if out { [a, b] } else { [b, a] } {
                if path.last() != Some(&p) {
                    path.push(p);
                }
            }
            out = !out;
        }
        forward = !forward;
    }
    Ok((vec![path], made))
}

/// Flatten one path to XY vertices; arcs within `sagitta`. `finer`: also the
/// same path with its arcs within that sagitta.
pub(crate) fn flatten(
    path: &TracePath,
    index: usize,
    sagitta: f64,
    finer: Option<f64>,
    guard: f64,
) -> Result<Chorded, String> {
    let mut points = vec![path.start_mm];
    let mut finer = finer.map(|sagitta| {
        let start = Finer {
            points: vec![path.start_mm],
            at: vec![0.],
        };
        (sagitta, start)
    });
    let mut at = path.start_mm;
    if !at.iter().all(|v| v.is_finite()) {
        return Err(format!("path {index}: start must be finite"));
    }
    if path.segments.is_empty() {
        return Err(format!("path {index} needs at least one segment"));
    }
    for (i, segment) in path.segments.iter().enumerate() {
        match *segment {
            TraceSegment::Line { end_mm } => {
                if !end_mm.iter().all(|v| v.is_finite())
                    || metallic::hypot(end_mm[0] - at[0], end_mm[1] - at[1]) <= guard
                {
                    return Err(format!(
                        "path {index}, segment {i}: line needs a finite end away from its start"
                    ));
                }
                points.push(end_mm);
                if let Some((_, finer)) = &mut finer {
                    finer.points.push(end_mm);
                    finer.at.push((points.len() - 1) as f64);
                }
                at = end_mm;
            }
            TraceSegment::Arc {
                center_mm,
                sweep_rad,
            } => {
                let radius = metallic::hypot(at[0] - center_mm[0], at[1] - center_mm[1]);
                if !center_mm.iter().all(|v| v.is_finite())
                    || !sweep_rad.is_finite()
                    || sweep_rad == 0.
                    || sweep_rad.abs() > TAU
                    || radius <= guard
                {
                    return Err(format!(
                        "path {index}, segment {i}: arc needs a finite center away from its start and a sweep within (0, 2*pi] radians"
                    ));
                }
                let count = (sweep_rad.abs() / arc_step(radius, sagitta)).ceil();
                check_points(count, "projected arc")?;
                let start = metallic::atan2(at[1] - center_mm[1], at[0] - center_mm[0]);
                let point = |k: usize, count: f64| {
                    let angle = start + sweep_rad * k as f64 / count;
                    [
                        center_mm[0] + radius * metallic::cos(angle),
                        center_mm[1] + radius * metallic::sin(angle),
                    ]
                };
                let before = (points.len() - 1) as f64;
                points.extend((1..=count as usize).map(|k| point(k, count)));
                at = *points.last().unwrap();
                if let Some((sagitta, finer)) = &mut finer {
                    let fine = (sweep_rad.abs() / arc_step(radius, *sagitta)).ceil();
                    // Each point has its place along the coarser arc too.
                    check_points(1.5 * fine, "projected arc")?;
                    for k in 1..fine as usize {
                        finer.points.push(point(k, fine));
                        finer.at.push(before + k as f64 * count / fine);
                    }
                    finer.points.push(at);
                    finer.at.push(before + count);
                }
            }
        }
    }
    Ok((points, finer.map(|(_, finer)| finer)))
}

/// The ball's centre resting on the part over a point, and its unit
/// contact normal (from the contact to the centre).
pub(crate) type Touch<'a> = &'a mut dyn FnMut([f64; 2]) -> Result<([f64; 3], [f64; 3]), String>;
pub(crate) type Curves = Vec<Vec<[f64; 2]>>;
/// The two side curves of a morph with four boundaries.
pub(crate) type Sides<'a> = (&'a [[f64; 2]], &'a [[f64; 2]]);
/// The same, each turned to run from the first path to the second.
type SideCurves = (Vec<[f64; 2]>, Vec<[f64; 2]>);
type Path<'a> = &'a [[f64; 2]];
/// A morph's two paths and its side curves in finer chords.
pub(crate) type FinerPaths<'a> = (Path<'a>, Path<'a>, Option<Sides<'a>>);
/// A contact normal turning by more than this (radians) between two
/// samples of a cross line is a jump of the ball to another face.
const MORPH_JUMP: f64 = 0.25;

/// What `morph` made beyond the plain blend (#43).
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Morphed {
    /// Blended curves from one path to the other, both included.
    pub levels: usize,
    /// Length (mm, in plan) of the stretches left out where the passes
    /// crowd.
    pub left_out_mm: f64,
    /// Stretches left out.
    pub left_out: usize,
}

/// Passes between two polylines: both resampled at the same arc-length
/// fractions, then interpolated so that neighbouring passes are at most
/// `stepover` apart everywhere; alternate passes are reversed (zigzag).
///
/// The lines joining the paths' matching points are the cross lines: a pass
/// is the points the same fraction of the way along each of them.
///
/// `touch` (slope-aware, #43) gives the ball (of radius `reach`) resting on
/// the part over a point. The stepover is then measured along the part:
/// along each cross line, the length of the polyline through the ball's
/// contacts at points half a `spacing` apart. The passes' fractions are taken one
/// after another, each the farthest at which no cross line has gone more
/// than the step along the part since the last, and the step is the largest
/// not above `stepover` that takes the same number of passes, so the last
/// gap is as wide as the others. Without `touch` the distance is the one in
/// plan and the passes are evenly spaced fractions.
///
/// `sides`: two more boundaries, see `at` below.
///
/// `thin`: where the paths close in, the passes crowd (they are the stepover
/// apart only where the paths are farthest apart). A pass is then left out
/// over the stretches where the passes that stay either side of it are no
/// more than a stepover apart, on a ladder of two: every other pass first
/// (its two neighbours within a stepover of each other), then every other
/// of those that remain (the passes two away on both sides within a
/// stepover), and so on. What is cut is nowhere more than a stepover from
/// the next pass, and nowhere less than half of one, except beside the
/// second path where the count of passes is not a power of two. The paths
/// themselves are always cut whole. Stretches less than two stepovers long
/// between kept ones are kept.
///
/// `finer`: the same paths and sides in finer chords. The second list of
/// passes is then the same passes blended from those: the same fractions,
/// cross lines and stretches kept, point for point, so that either chording
/// of a pass can be cut beside either chording of the next. (Blended on
/// their own, the finer paths can be a hair closer together than the
/// coarser ones and take a pass less, all of them elsewhere, #23.) Empty
/// without it.
#[allow(clippy::too_many_arguments)]
pub(crate) fn morph(
    a: &[[f64; 2]],
    b: &[[f64; 2]],
    stepover: f64,
    spacing: f64,
    sides: Option<Sides<'_>>,
    finer: Option<FinerPaths<'_>>,
    mut touch: Option<Touch<'_>>,
    reach: f64,
    thin: bool,
    guard: f64,
    cancel: &impl crate::stock::CancelSignal,
) -> Result<(Curves, Curves, Morphed), String> {
    let length = |p: &[[f64; 2]]| {
        p.windows(2)
            .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
            .sum::<f64>()
    };
    let n = ((length(a).max(length(b)) / spacing).ceil() as usize).max(1);
    let resample = |p: &[[f64; 2]]| -> Vec<[f64; 2]> {
        let total = length(p);
        let mut out = Vec::with_capacity(n + 1);
        let (mut i, mut acc) = (0, 0.);
        for k in 0..=n {
            let target = total * k as f64 / n as f64;
            while i + 2 < p.len() {
                let seg = (p[i + 1][0] - p[i][0]).hypot(p[i + 1][1] - p[i][1]);
                if acc + seg >= target {
                    break;
                }
                acc += seg;
                i += 1;
            }
            let seg = (p[i + 1][0] - p[i][0]).hypot(p[i + 1][1] - p[i][1]);
            let t = if seg > 0. {
                ((target - acc) / seg).clamp(0., 1.)
            } else {
                0.
            };
            out.push([
                p[i][0] + t * (p[i + 1][0] - p[i][0]),
                p[i][1] + t * (p[i + 1][1] - p[i][1]),
            ]);
        }
        out
    };
    let (ra, rb) = (resample(a), resample(b));
    let width: Vec<f64> = ra
        .iter()
        .zip(&rb)
        .map(|(p, q)| (q[0] - p[0]).hypot(q[1] - p[1]))
        .collect();
    // A point a fraction of the way along a polyline.
    let along = |p: &[[f64; 2]], t: f64| -> [f64; 2] {
        let target = length(p) * t.clamp(0., 1.);
        let mut acc = 0.;
        for w in p.windows(2) {
            let seg = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
            if acc + seg >= target && seg > 0. {
                let f = (target - acc) / seg;
                return [
                    w[0][0] + f * (w[1][0] - w[0][0]),
                    w[0][1] + f * (w[1][1] - w[0][1]),
                ];
            }
            acc += seg;
        }
        p[p.len() - 1]
    };
    // The side curves, each from the first path to the second: the first
    // joins the paths' starts, the second their ends. Either may be given
    // running the other way.
    let d2 = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    let turned = |sides: Option<Sides<'_>>, ra: Path<'_>, rb: Path<'_>| {
        let Some((first, second)) = sides else {
            return Ok(None);
        };
        let mut turned = vec![];
        for (name, side, from, to) in [
            ("start_side_path", first, ra[0], rb[0]),
            ("end_side_path", second, ra[n], rb[n]),
        ] {
            let (head, tail) = (side[0], side[side.len() - 1]);
            let mut side = side.to_vec();
            if d2(head, from) > guard || d2(tail, to) > guard {
                side.reverse();
                if d2(tail, from) > guard || d2(head, to) > guard {
                    return Err(format!(
                        "invalid morph parameters: {name} must join the two paths' {}: it runs from {head:?} to {tail:?}, and they are at {from:?} (from_path) and {to:?} (to_path)",
                        if name == "start_side_path" {
                            "starts"
                        } else {
                            "ends"
                        },
                    ));
                }
            }
            turned.push(side);
        }
        let second = turned.pop().unwrap();
        Ok(Some((turned.pop().unwrap(), second)))
    };
    let sides = turned(sides, &ra, &rb)?;
    let fine = match finer {
        None => None,
        Some((a, b, sides)) => {
            let (ra, rb) = (resample(a), resample(b));
            let sides = turned(sides, &ra, &rb)?;
            Some((ra, rb, sides))
        }
    };
    let widest = width
        .iter()
        .copied()
        .chain(sides.iter().flat_map(|(c, d)| [length(c), length(d)]))
        .fold(0., f64::max);
    // The point of cross line `j` a fraction `s` of the way from the first
    // path to the second: on the straight line between the paths' matching
    // points or, with side curves, on the bilinearly blended Coons patch of
    // the four boundaries (S. A. Coons, Surfaces for Computer-Aided Design
    // of Space Forms, MIT MAC-TR-41, 1967): the straight line moved by what
    // each side curve is off the straight line between its own ends,
    // weighted by how near the cross line is to that side. A pass (one `s`)
    // then starts on the first side curve and ends on the second, and the
    // passes at 0 and 1 are the two paths.
    let blend = |ra: Path<'_>, rb: Path<'_>, sides: &Option<SideCurves>, j: usize, s: f64| {
        let mut point = [
            ra[j][0] + s * (rb[j][0] - ra[j][0]),
            ra[j][1] + s * (rb[j][1] - ra[j][1]),
        ];
        if let Some((c, d)) = sides {
            let u = j as f64 / n as f64;
            let (pc, pd) = (along(c, s), along(d, s));
            for k in 0..2 {
                point[k] += (1. - u) * (pc[k] - (ra[0][k] + s * (rb[0][k] - ra[0][k])))
                    + u * (pd[k] - (ra[n][k] + s * (rb[n][k] - ra[n][k])));
            }
        }
        point
    };
    let at = |j: usize, s: f64| blend(&ra, &rb, &sides, j, s);
    // Distance along each cross line from the first path, at `steps + 1`
    // evenly spaced fractions: along the part (slope-aware) or, with side
    // curves, seen from above along the curved cross line.
    let mut table: Vec<Vec<f64>> = vec![];
    let steps = ((widest / (spacing / 2.)).ceil() as usize).max(1);
    if touch.is_some() || sides.is_some() {
        check_points((n + 1) as f64 * (steps + 1) as f64, "morph spacing")?;
        for (j, &wide) in width.iter().enumerate() {
            if cancel.is_cancelled() {
                return Err("morph planning cancelled".into());
            }
            let mut centres = Vec::with_capacity(steps + 1);
            let mut normals = Vec::with_capacity(steps + 1);
            for i in 0..=steps {
                let p = at(j, i as f64 / steps as f64);
                let (centre, normal) = match touch.as_mut() {
                    Some(touch) => touch(p)?,
                    None => ([p[0], p[1], 0.], [0., 0., 1.]),
                };
                centres.push(centre);
                normals.push(normal);
            }
            // The ball has jumped between two samples where its contact
            // normal turns by more than `MORPH_JUMP` between them: it came
            // to rest against another face, at a crease or a wall. The part
            // between the two contacts is not the ball's to cut, so a jump
            // adds no distance.
            let jumped = |i: usize| {
                (0..3)
                    .map(|k| normals[i][k] * normals[i + 1][k])
                    .sum::<f64>()
                    < MORPH_JUMP.cos()
            };
            // On a triangle mesh the contact normal turns in steps, from
            // facet to facet (in a hollow the ball rests in the edges
            // between them), so the contacts hop, and the way through them
            // is longer than the way along the part (measured: up to a
            // quarter longer on a 12 mm hollow meshed to 0.01 mm). The
            // contact is taken with the mean of the normals over half the
            // ball's radius either side along the line (less next to a jump
            // or the line's end, the same on both sides), which is the
            // normal of the surface the facets stand for.
            let window = if wide > 0. {
                (((reach / 2.) / (wide / steps as f64)).ceil() as usize).min(steps)
            } else {
                0
            };
            let mut sums = Vec::with_capacity(steps + 2);
            sums.push([0f64; 3]);
            for normal in &normals {
                let last = *sums.last().unwrap();
                sums.push([0, 1, 2].map(|k| last[k] + normal[k]));
            }
            let mut contacts: Vec<[f64; 3]> = Vec::with_capacity(steps + 1);
            let mut start = 0;
            for end in 0..=steps {
                if end < steps && !jumped(end) {
                    continue;
                }
                for i in start..=end {
                    let w = window.min(i - start).min(end - i);
                    let mean = [0, 1, 2].map(|k| sums[i + w + 1][k] - sums[i - w][k]);
                    let size = mean.iter().map(|v| v * v).sum::<f64>().sqrt();
                    let normal = if size > 0. {
                        mean.map(|v| v / size)
                    } else {
                        normals[i]
                    };
                    contacts.push([0, 1, 2].map(|k| centres[i][k] - reach * normal[k]));
                }
                start = end + 1;
            }
            let mut row = Vec::with_capacity(steps + 1);
            let mut sum = 0.;
            row.push(0.);
            for i in 1..=steps {
                if !jumped(i - 1) {
                    sum += (0..3)
                        .map(|k| (contacts[i][k] - contacts[i - 1][k]).powi(2))
                        .sum::<f64>()
                        .sqrt();
                }
                row.push(sum);
            }
            table.push(row);
        }
    }
    // Distance along cross line `j` at fraction `s`, and the fraction at a
    // distance (infinite past the line's end).
    let measure = |j: usize, s: f64| -> f64 {
        if table.is_empty() {
            return s * width[j];
        }
        let x = s.clamp(0., 1.) * steps as f64;
        let i = (x.floor() as usize).min(steps - 1);
        table[j][i] + (x - i as f64) * (table[j][i + 1] - table[j][i])
    };
    let fraction = |j: usize, d: f64| -> f64 {
        let row = &table[j];
        if d >= row[steps] {
            return f64::INFINITY;
        }
        let i = row.partition_point(|&v| v <= d).clamp(1, steps);
        let (lo, hi) = (row[i - 1], row[i]);
        let t = if hi > lo { (d - lo) / (hi - lo) } else { 0. };
        (i as f64 - 1. + t) / steps as f64
    };
    let levels: Vec<f64> = if table.is_empty() {
        let passes = ((widest / stepover).ceil() as usize).max(1);
        (0..=passes).map(|k| k as f64 / passes as f64).collect()
    } else {
        let walk = |step: f64| -> Result<Vec<f64>, String> {
            let mut out = vec![0f64];
            loop {
                if cancel.is_cancelled() {
                    return Err("morph planning cancelled".into());
                }
                let s = *out.last().unwrap();
                let next = (0..=n)
                    .map(|j| fraction(j, measure(j, s) + step))
                    .fold(f64::INFINITY, f64::min);
                if next >= 1. {
                    out.push(1.);
                    return Ok(out);
                }
                if (next - s) * widest <= guard {
                    return Err(format!(
                        "morph: the surface is so steep across the passes that passes {stepover} mm apart along it are closer than the planning tolerance seen from above; leave slope_aware_stepover off here, or keep the paths off the wall"
                    ));
                }
                check_points(out.len() as f64 * (n + 1) as f64, "morph passes")?;
                out.push(next);
            }
        };
        let most = walk(stepover)?;
        // The largest step not above the stepover that takes as many passes.
        let (mut lo, mut hi) = (stepover / 2., stepover);
        let mut best = most.clone();
        for _ in 0..24 {
            let mid = 0.5 * (lo + hi);
            let found = walk(mid)?;
            if found.len() <= most.len() {
                best = found;
                hi = mid;
            } else {
                lo = mid;
            }
        }
        best
    };
    let last = levels.len() - 1;
    let mut made = Morphed {
        levels: levels.len(),
        ..Morphed::default()
    };
    let mut out = vec![];
    let mut out_fine = vec![];
    // Kept stretches no closer than this many points are kept as one.
    let bridge = (2. * stepover / (length(a).max(length(b)) / n as f64)).ceil() as usize;
    for (k, &s) in levels.iter().enumerate() {
        if cancel.is_cancelled() {
            return Err("morph planning cancelled".into());
        }
        let mut keep = vec![true; n + 1];
        if thin && k > 0 && k < last {
            let half = 1usize << k.trailing_zeros();
            let (low, high) = (levels[k - half], levels[(k + half).min(last)]);
            for (j, kept) in keep.iter_mut().enumerate() {
                *kept = measure(j, high) - measure(j, low) > stepover * (1. + 1e-9);
            }
            // Short gaps between kept stretches are kept.
            let mut j = 0;
            while j <= n {
                if keep[j] {
                    j += 1;
                    continue;
                }
                let start = j;
                while j <= n && !keep[j] {
                    j += 1;
                }
                if start > 0 && j <= n && j - start < bridge {
                    keep[start..j].fill(true);
                }
            }
            // A kept point alone takes a neighbour: a pass is a line.
            for j in 0..=n {
                let alone = keep[j] && (j == 0 || !keep[j - 1]) && (j == n || !keep[j + 1]);
                if alone {
                    keep[if j < n { j + 1 } else { j - 1 }] = true;
                }
            }
        }
        let mut runs: Vec<Vec<[f64; 2]>> = vec![];
        let mut fine_runs: Vec<Vec<[f64; 2]>> = vec![];
        let mut j = 0;
        while j <= n {
            let start = j;
            while j <= n && keep[j] == keep[start] {
                j += 1;
            }
            if keep[start] {
                runs.push((start..j).map(|i| at(i, s)).collect());
                if let Some((ra, rb, sides)) = &fine {
                    let points = (start..j).map(|i| blend(ra, rb, sides, i, s));
                    fine_runs.push(points.collect());
                }
            } else {
                // With the step on to the kept point either side.
                let from = start.saturating_sub(1);
                let to = j.min(n);
                made.left_out_mm += (from..to)
                    .map(|i| {
                        let (p, q) = (at(i, s), at(i + 1, s));
                        (q[0] - p[0]).hypot(q[1] - p[1])
                    })
                    .sum::<f64>();
                made.left_out += 1;
            }
        }
        if k % 2 == 1 {
            for runs in [&mut runs, &mut fine_runs] {
                runs.reverse();
                for run in runs {
                    run.reverse();
                }
            }
        }
        out.extend(runs);
        out_fine.extend(fine_runs);
    }
    Ok((out, out_fine, made))
}
/// Clip a polyline to the rectangle `lo..hi`; each visible run is one pass.
pub(crate) fn clip(points: &[[f64; 2]], lo: [f64; 2], hi: [f64; 2]) -> Vec<Vec<[f64; 2]>> {
    let mut passes = vec![];
    let mut current: Vec<[f64; 2]> = vec![];
    let inside = |p: [f64; 2]| (0..2).all(|k| p[k] >= lo[k] && p[k] <= hi[k]);
    let close = |current: &mut Vec<[f64; 2]>, passes: &mut Vec<Vec<[f64; 2]>>| {
        if current.len() >= 2 {
            passes.push(std::mem::take(current));
        } else {
            current.clear();
        }
    };
    let push = |current: &mut Vec<[f64; 2]>, p: [f64; 2]| {
        if current.last() != Some(&p) {
            current.push(p);
        }
    };
    if points.len() == 1 && inside(points[0]) {
        return vec![];
    }
    for w in points.windows(2) {
        let (p, q) = (w[0], w[1]);
        let d = [q[0] - p[0], q[1] - p[1]];
        // Liang-Barsky.
        let (mut t0, mut t1) = (0f64, 1f64);
        let mut visible = true;
        for k in 0..2 {
            for (num, den) in [(p[k] - lo[k], -d[k]), (hi[k] - p[k], d[k])] {
                if den == 0. {
                    if num < 0. {
                        visible = false;
                    }
                } else {
                    let t = num / den;
                    if den < 0. {
                        t0 = t0.max(t);
                    } else {
                        t1 = t1.min(t);
                    }
                }
            }
        }
        if !visible || t0 > t1 {
            close(&mut current, &mut passes);
            continue;
        }
        let at = |t: f64| {
            if t == 0. {
                p
            } else if t == 1. {
                q
            } else {
                [p[0] + t * d[0], p[1] + t * d[1]]
            }
        };
        if t0 > 0. {
            close(&mut current, &mut passes);
        }
        push(&mut current, at(t0));
        push(&mut current, at(t1));
        if t1 < 1. {
            close(&mut current, &mut passes);
        }
    }
    close(&mut current, &mut passes);
    passes
}

#[cfg(test)]
mod tests {
    use super::*;

    // A pattern as it is chorded without `fit_arcs`.
    fn spiral(
        center: [f64; 2],
        inner: f64,
        outer: f64,
        pitch: f64,
        outward: bool,
        clockwise: bool,
        sagitta: f64,
    ) -> Result<Vec<[f64; 2]>, String> {
        super::spiral(
            center,
            inner,
            outer,
            pitch,
            outward,
            clockwise,
            sagitta,
            None,
        )
        .map(|(points, _)| points)
    }

    #[allow(clippy::too_many_arguments)]
    fn spiral_sloped(
        center: [f64; 2],
        inner: f64,
        outer: f64,
        pitch: f64,
        outward: bool,
        clockwise: bool,
        sagitta: f64,
        triangles: &[[[f64; 3]; 3]],
        reach: f64,
        guard: f64,
        cancel: &impl crate::stock::CancelSignal,
    ) -> Result<(Vec<[f64; 2]>, f64), String> {
        super::spiral_sloped(
            center,
            inner,
            outer,
            pitch,
            outward,
            clockwise,
            sagitta,
            None,
            triangles,
            reach,
            guard,
            cancel,
        )
        .map(|((points, _), least)| (points, least))
    }

    #[allow(clippy::too_many_arguments)]
    fn morph(
        a: &[[f64; 2]],
        b: &[[f64; 2]],
        stepover: f64,
        spacing: f64,
        sides: Option<Sides<'_>>,
        touch: Option<Touch<'_>>,
        reach: f64,
        thin: bool,
        guard: f64,
        cancel: &impl crate::stock::CancelSignal,
    ) -> Result<(Curves, Morphed), String> {
        super::morph(
            a,
            b,
            stepover,
            spacing,
            sides,
            None,
            touch,
            reach,
            thin,
            guard,
            cancel,
        )
        .map(|(passes, _, made)| (passes, made))
    }

    #[test]
    fn pattern_reach_and_chord_step_match_high_precision_geometry() {
        // Correctly rounded hypot and acos, evaluated at 100 decimal digits.
        assert_eq!(
            reach([0., 0.], [0., 0.], [1.1435546875, 1.1484375]),
            1.6206868959516743
        );
        assert_eq!(arc_step(6., 0.0068359375), 0.09547939359692625);
    }

    /// Radius 10 about the origin, one coarse chord from 0 to 30 degrees and
    /// three finer ones of 10 degrees: a third of the coarse chord each.
    fn thirty_degrees() -> Finer {
        let on = |deg: f64| [10. * deg.to_radians().cos(), 10. * deg.to_radians().sin()];
        Finer {
            points: vec![on(0.), on(10.), on(20.), on(30.)],
            at: vec![0., 1. / 3., 2. / 3., 1.],
        }
    }

    #[test]
    fn a_stretch_of_the_finer_chords_ends_where_it_is_asked_or_at_the_edge() {
        let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-5;
        let finer = thirty_degrees();
        assert_eq!(finer.stretch(0., 1., None), finer.points);
        // Half way: the middle of the chord from 10 to 20 degrees, at 15
        // degrees and 10 cos 5 = 9.96195 from the centre: (9.62250, 2.57834).
        let half = finer.stretch(0.5, 1., None);
        assert_eq!(half.len(), 3);
        assert!(near(half[0], [9.62250, 2.57834]), "{half:?}");
        assert_eq!(half[1..], finer.points[2..]);
        // Clipped at the X of the coarse chord's middle, 10 (1 + cos 30) / 2
        // = 9.33013: the half way point is outside, and so is the point at
        // 20 degrees (9.39693, 3.42020). From (8.66025, 5) at 30 degrees the
        // last chord leaves at (9.33013 - 8.66025) / (9.39693 - 8.66025) =
        // 0.90932 of the way to it: Y 5 - 0.90932 x 1.57980 = 3.56346.
        let bounds = Some(([-20., -20.], [9.33013, 20.]));
        let edge = finer.stretch(0.5, 1., bounds);
        assert_eq!(edge.len(), 2);
        assert!(near(edge[0], [9.33013, 3.56346]), "{edge:?}");
        assert_eq!(edge[1], finer.points[3]);
        // The same at a pass's end, the curve run the other way.
        let mut back = finer.reversed(2).stretch(0., 0.5, bounds);
        back.reverse();
        assert_eq!(back.len(), 2);
        assert!(near(back[0], edge[0]) && near(back[1], edge[1]), "{back:?}");
    }

    #[test]
    fn a_clipped_pass_is_found_on_its_curve_by_its_own_vertices() {
        let curve = [[0., 0.], [1., 0.], [2., 1.], [3., 1.]];
        assert_eq!(locate(&curve, &curve, 0.), Some((0., 3.)));
        let pass = [[0.5, 0.], [1., 0.], [2., 1.], [2.5, 1.]];
        assert_eq!(locate(&pass, &curve, 0.), Some((0.5, 2.5)));
        // Not before the end of the pass cut from the curve before it.
        assert_eq!(locate(&pass, &curve, 0.75), None);
        // Within one chord, no vertex of the curve in it.
        assert_eq!(
            locate(&[[2.25, 1.], [2.75, 1.]], &curve, 0.),
            Some((2.25, 2.75))
        );
        // The other way, or beside the curve, it is no pass of it.
        assert_eq!(locate(&[[2.75, 1.], [2.25, 1.]], &curve, 0.), None);
        assert_eq!(locate(&[[2.25, 1.1], [2.75, 1.1]], &curve, 0.), None);
        // A line cut there, back and there again: the first time over, and
        // after that the second.
        let again = [[0., 0.], [1., 0.], [0., 0.], [1., 0.]];
        let there = [[0., 0.], [1., 0.]];
        assert_eq!(locate(&there, &again, 0.), Some((0., 1.)));
        assert_eq!(locate(&there, &again, 1.), Some((2., 3.)));
    }

    /// The two chordings of a spiral lie on one curve: each vertex of either
    /// is within the other's own chord error of it, also where the pitch
    /// follows the slope (a cone of 45 degrees inside radius 12, flat
    /// outside: the pitch changes there from 0.35 to 0.5 mm).
    #[test]
    fn a_finer_spiral_is_the_same_spiral() {
        let s = 0.002;
        let rim = |k: usize, r: f64| {
            let a = TAU * (k % 90) as f64 / 90.;
            [r * a.cos(), r * a.sin(), 0.]
        };
        let mut mesh = vec![];
        for k in 0..90 {
            let (a, b, c, d) = (rim(k, 12.), rim(k + 1, 12.), rim(k + 1, 30.), rim(k, 30.));
            mesh.extend([[[0., 0., 12.], a, b], [a, d, c], [a, c, b]]);
        }
        let never = || false;
        let plain = |outward| super::spiral([0., 0.], 0., 8., 0.5, outward, true, s, Some(s / 4.));
        let (sloped, _) = super::spiral_sloped(
            [0., 0.],
            4.,
            16.,
            0.5,
            false,
            false,
            s,
            Some(s / 4.),
            &mesh,
            1.,
            1e-9,
            &never,
        )
        .unwrap();
        for (own, finer) in [plain(true).unwrap(), plain(false).unwrap(), sloped] {
            let finer = finer.unwrap();
            assert_eq!(finer.points.len(), finer.at.len());
            // Chords of a quarter of the height above the chord are half as
            // long: twice as many, but for the first turn's.
            let ratio = finer.points.len() as f64 / own.len() as f64;
            assert!((1.9..=2.1).contains(&ratio), "{ratio}");
            assert_eq!(finer.points.first(), own.first());
            assert_eq!(finer.points.last(), own.last());
            assert_eq!(finer.at[0], 0.);
            assert_eq!(finer.at.last(), Some(&((own.len() - 1) as f64)));
            assert!(finer.at.windows(2).all(|w| w[0] < w[1]));
            // Against the stretch it says it is on. The radius grows along a
            // chord, so a chord is a little higher at its far end than at
            // the radius its step was taken for: 1.1 covers it (but for the
            // first turn, where the radius grows by its own size: 2).
            for (p, at) in finer.points.iter().zip(&finer.at) {
                let k = (*at as usize).min(own.len() - 2);
                let most = if p[0].hypot(p[1]) > 1. { 1.1 } else { 2. };
                assert!(off(*p, &own[k..=k + 1]) <= most * s, "{at}");
            }
            for (k, p) in own.iter().enumerate() {
                let next = finer.at.partition_point(|&a| a <= k as f64);
                let next = next.clamp(1, finer.at.len() - 1);
                let most = if p[0].hypot(p[1]) > 1. { 1.1 } else { 2. };
                let chord = &finer.points[next - 1..=next];
                assert!(off(*p, chord) <= most * s / 4., "{k}");
            }
        }
    }

    /// Between arcs of radius 33 and 37.998 mm over 21 degrees, a stepover
    /// of 1 mm and a path error of 0.005 mm. The paths' own chords are 11 and
    /// 12 (steps of 2 acos(1 - 0.005 / R) = 0.034817 and 0.032445 rad in
    /// 0.366519), so half way along the inner path is in the middle of a
    /// chord, 33 (1 - cos 0.016660) = 0.00458 inside its circle, and the
    /// outer one at a vertex: 5.00258 mm apart, 6 gaps, 7 passes. The finer
    /// paths (0.0009375 mm) are at most 4.998 + 0.00094 = 4.99894 mm apart:
    /// 5 gaps, 6 passes, elsewhere. Blended as one morph they are the same 7,
    /// 4.998 / 6 = 0.833 mm apart, point for point.
    #[test]
    fn a_morph_in_finer_chords_has_the_same_passes() {
        let never = || false;
        let sweep = 21f64.to_radians();
        let path = |r: f64, index: usize| {
            let start = PI / 2. + sweep / 2.;
            let arc = TracePath {
                start_mm: [r * start.cos(), r * start.sin()],
                segments: vec![TraceSegment::Arc {
                    center_mm: [0., 0.],
                    sweep_rad: -sweep,
                }],
            };
            let (own, finer) = flatten(&arc, index, 0.005, Some(0.0009375), 1e-4).unwrap();
            (own, finer.unwrap())
        };
        let ((a, fine_a), (b, fine_b)) = (path(33., 0), path(37.998, 1));
        assert_eq!((a.len(), b.len()), (12, 13));
        let count = |a: &[[f64; 2]], b: &[[f64; 2]]| {
            let (passes, _) = morph(a, b, 1., 0.5, None, None, 2., false, 1e-4, &never).unwrap();
            passes.len()
        };
        assert_eq!(count(&a, &b), 7);
        assert_eq!(count(&fine_a.points, &fine_b.points), 6);
        let finer = Some((fine_a.points.as_slice(), fine_b.points.as_slice(), None));
        let (own, finer, made) =
            super::morph(&a, &b, 1., 0.5, None, finer, None, 2., false, 1e-4, &never).unwrap();
        assert_eq!((own.len(), finer.len(), made.levels), (7, 7, 7));
        for (k, (own, finer)) in own.iter().zip(&finer).enumerate() {
            assert_eq!(own.len(), finer.len());
            let circle = 33. + k as f64 * 0.833;
            for (pass, error) in [(own, 0.005), (finer, 0.0009375)] {
                for p in pass {
                    // On the chords, so within their error inside the circle.
                    let inside = circle - p[0].hypot(p[1]);
                    assert!((-1e-6..=error + 1e-6).contains(&inside), "{k}: {inside}");
                }
            }
        }
    }

    #[test]
    fn spiral_partial_turns_end_at_reproducible_polar_coordinates() {
        // Reference values use the binary64 terminal angles from the pitch
        // and turn count, with sin and cos evaluated to 100 decimal digits
        // and rounded to binary64 before multiplication by the radius.
        for (outer, pitch, xy) in [
            (2.17578125, 1., [0.9782559008500616, 1.943460686585555]),
            (2.3154296875, 0.75, [1.976205250452715, 1.206576746767263]),
        ] {
            let ccw = spiral([0., 0.], 0., outer, pitch, true, false, 0.005).unwrap();
            assert_eq!(ccw.last(), Some(&xy));
            let cw = spiral([0., 0.], 0., outer, pitch, false, true, 0.005).unwrap();
            assert_eq!(cw[0], [xy[0], -xy[1]]);
        }
    }

    #[test]
    fn spiral_checked_buffer_refuses_growth_before_reallocation() {
        let mut points = Vec::with_capacity(2);
        push_spiral_point(&mut points, [0., 0.], 2).unwrap();
        push_spiral_point(&mut points, [1., 0.], 2).unwrap();
        let capacity = points.capacity();
        let error = push_spiral_point(&mut points, [2., 0.], 2).unwrap_err();
        assert!(error.contains("checked point buffer"));
        assert_eq!(points, [[0., 0.], [1., 0.]]);
        assert_eq!(points.capacity(), capacity);
    }

    #[test]
    fn spiral_refuses_a_budget_below_its_growing_radius_buffer() {
        let result = crate::resources::with_memory_budget(50_000, || {
            spiral([0., 0.], 1., 10., 0.1, true, false, 0.01)
        });
        let Err(error) = result else {
            panic!("over-budget spiral must be refused");
        };
        assert!(error.contains("spiral pattern needs"));
    }

    #[test]
    fn spiral_reserved_buffer_fits_the_checked_budget() {
        let points = crate::resources::with_memory_budget(110_000, || {
            spiral([0., 0.], 1., 10., 0.1, true, false, 0.01)
        })
        .unwrap();
        assert!(points.len() > 1);
        assert!(points.capacity() * std::mem::size_of::<[f64; 2]>() <= 110_000);
        assert_eq!(points[0], [1., 0.]);
        let last = points.last().unwrap();
        assert!((last[0].hypot(last[1]) - 10.).abs() < 1e-9);
    }

    #[test]
    fn short_spiral_checks_only_the_angle_it_traverses() {
        let points = crate::resources::with_memory_budget(256, || {
            spiral([0., 0.], 1., 1.001, 0.1, true, false, 0.00001)
        })
        .unwrap();
        assert!(points.len() > 1);
        assert!(points.capacity() * std::mem::size_of::<[f64; 2]>() <= 256);
        let last = points.last().unwrap();
        assert!((last[0].hypot(last[1]) - 1.001).abs() < 1e-9);
    }

    #[test]
    fn spiral_pitch_and_chords() {
        let s = 0.001;
        let points = spiral([0., 0.], 0., 10., 1., true, false, s).unwrap();
        assert_eq!(points[0], [0., 0.]);
        let last = points.last().unwrap();
        assert!((last[0].hypot(last[1]) - 10.).abs() < 1e-9);
        // Radius grows by exactly the pitch per turn and never decreases.
        let mut r = 0.;
        for p in &points {
            let q = p[0].hypot(p[1]);
            assert!(q >= r - 1e-12);
            r = q;
        }
        let inward = spiral([0., 0.], 0., 10., 1., false, true, s).unwrap();
        assert_eq!(inward.last().unwrap(), &[0., 0.]);
    }

    #[test]
    fn clipping_splits_runs() {
        let passes = clip(
            &[[-5., 0.], [5., 0.], [5., 10.], [0., 10.], [0., 20.]],
            [-1., -1.],
            [6., 11.],
        );
        assert_eq!(
            passes,
            vec![vec![[-1., 0.], [5., 0.], [5., 10.], [0., 10.], [0., 11.]]]
        );
        let passes = clip(
            &[[0., 0.], [10., 0.], [10., 2.], [0., 2.]],
            [2., -1.],
            [8., 3.],
        );
        assert_eq!(
            passes,
            vec![vec![[2., 0.], [8., 0.]], vec![[8., 2.], [2., 2.]]]
        );
    }

    /// A plane through the origin rising `slope` (radians) along +Y, as
    /// two triangles over +-100 mm.
    fn sloping_plane(slope: f64) -> Vec<[[f64; 3]; 3]> {
        let z = |y: f64| y * slope.tan();
        let p = |x: f64, y: f64| [x, y, z(y)];
        vec![
            [p(-100., -100.), p(100., -100.), p(100., 100.)],
            [p(-100., -100.), p(100., 100.), p(-100., 100.)],
        ]
    }

    /// For spokes each on their own (not alternated): at each of a set of
    /// radii, the angles of the spokes that run there, in order.
    fn at_radius(spokes: &[Vec<[f64; 2]>], radius: f64) -> Vec<f64> {
        let mut angles: Vec<f64> = spokes
            .iter()
            .filter(|s| s[0][0].hypot(s[0][1]) <= radius && s[1][0].hypot(s[1][1]) >= radius)
            .map(|s| s[1][1].atan2(s[1][0]).rem_euclid(TAU))
            .collect();
        angles.sort_by(f64::total_cmp);
        angles
    }

    #[test]
    fn bounded_spokes_are_no_farther_apart_than_asked_and_not_crowded() {
        let never = || false;
        for slope_deg in [0f64, 30., 60.] {
            let slope = slope_deg.to_radians();
            let plane = sloping_plane(slope);
            let (spokes, made) = radial_bounded(
                [0., 0.],
                0.,
                40.,
                (60f64).to_radians(),
                0.1,
                false,
                0.5,
                &plane,
                3.,
                &never,
            )
            .unwrap();
            assert_eq!(made.base, 6);
            assert_eq!(spokes.len(), made.base + made.added);
            assert!(made.added > 300, "{made:?}");
            let mut widest = 0f64;
            let mut narrowest = f64::INFINITY;
            for k in 1..400 {
                let radius = 0.1 * k as f64;
                let angles = at_radius(&spokes, radius);
                for i in 0..angles.len() {
                    let (a, b) = (angles[i], angles[(i + 1) % angles.len()]);
                    let b = if b <= a { b + TAU } else { b };
                    // The distance along the plane between the two spokes'
                    // points at this radius: across the spokes the plane
                    // rises with the points' Y.
                    let (p, q) = (
                        [radius * a.cos(), radius * a.sin()],
                        [radius * b.cos(), radius * b.sin()],
                    );
                    let gap = (q[0] - p[0])
                        .hypot(q[1] - p[1])
                        .hypot((q[1] - p[1]) * slope.tan());
                    widest = widest.max(gap);
                    // Beyond where the six spokes alone are near enough.
                    if radius > 2. {
                        narrowest = narrowest.min(gap);
                    }
                }
            }
            // Never more than the bound. And not crowded: a spoke is added
            // where its neighbours would be more than the bound apart, so
            // half of it apart is the least on the flat; on the slope the
            // steepest angle of a wedge stands for all of it, and a ring
            // is decided at its outer radius, which is where the rest of
            // the margin to 0.12 goes.
            assert!(widest <= 0.5 + 1e-9, "{slope_deg}: {widest}");
            assert!(narrowest >= 0.12, "{slope_deg}: {narrowest}");
        }
    }

    #[test]
    fn bounded_spokes_alternated_are_one_path_little_longer_than_the_spokes() {
        let never = || false;
        let plane = sloping_plane(0.);
        let args = ([0., 0.], 0., 40., (60f64).to_radians(), 0.1);
        let (apart, made) = radial_bounded(
            args.0, args.1, args.2, args.3, args.4, false, 0.5, &plane, 3., &never,
        )
        .unwrap();
        let (joined, same) = radial_bounded(
            args.0, args.1, args.2, args.3, args.4, true, 0.5, &plane, 3., &never,
        )
        .unwrap();
        assert_eq!(made, same);
        assert_eq!(joined.len(), 1);
        let length = |path: &[[f64; 2]]| -> f64 {
            path.windows(2)
                .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
                .sum()
        };
        let spokes: f64 = apart.iter().map(|s| length(s)).sum();
        let path = length(&joined[0]);
        // Every spoke is in the path (it is at least as long), and the
        // crossings and the ladder add under a third (measured: 23%).
        assert!(path >= spokes && path < 1.33 * spokes, "{spokes} {path}");
        // No step of the path is longer than a band, and none leaves the
        // disk.
        for w in joined[0].windows(2) {
            assert!(
                (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])
                    <= 40. * (1. - 1. / RADIAL_LADDER) + 1e-9
            );
            assert!(w[1][0].hypot(w[1][1]) <= 40. + 1e-9);
        }
    }

    #[test]
    fn a_surface_too_steep_across_the_spokes_is_refused_by_name() {
        let never = || false;
        let wall = sloping_plane(89.9999f64.to_radians());
        let refusal = radial_bounded(
            [0., 0.],
            1.,
            40.,
            (60f64).to_radians(),
            0.,
            false,
            0.5,
            &wall,
            3.,
            &never,
        )
        .unwrap_err();
        assert!(refusal.contains("too steep across the spokes"), "{refusal}");
        assert!(refusal.contains("max_stepover_mm 0.5"), "{refusal}");
        // And cancelling stops it.
        assert!(
            radial_bounded(
                [0., 0.],
                0.,
                40.,
                1.,
                0.,
                true,
                0.5,
                &sloping_plane(0.),
                3.,
                &|| true
            )
            .is_err()
        );
    }

    /// A cone about the Z axis, its apex up at the origin's height `top`,
    /// falling `slope` (radians) all round, as a fan of `n` triangles out to
    /// radius 60.
    fn cone(slope: f64, n: usize) -> Vec<[[f64; 3]; 3]> {
        let rim = |k: usize| {
            let a = TAU * (k % n) as f64 / n as f64;
            [60. * a.cos(), 60. * a.sin(), 100. - 60. * slope.tan()]
        };
        (0..n)
            .map(|k| [[0., 0., 100.], rim(k), rim(k + 1)])
            .collect()
    }

    #[test]
    fn a_sloped_spiral_keeps_its_turns_the_pitch_apart_along_the_surface() {
        let never = || false;
        for slope_deg in [0f64, 30., 60.] {
            let slope = slope_deg.to_radians();
            let (points, least) = spiral_sloped(
                [0., 0.],
                5.,
                40.,
                0.5,
                true,
                false,
                0.001,
                &cone(slope, 720),
                3.,
                1e-9,
                &never,
            )
            .unwrap();
            // The pitch in plan is the pitch along the cone times the
            // cosine of its slope, everywhere here (the facets' own slope
            // is a little less than the cone's, by their chords).
            assert!(
                (least - 0.5 * slope.cos()).abs() < 2e-4,
                "{slope_deg}: {least}"
            );
            assert_eq!(points[0], [5., 0.]);
            let last = points[points.len() - 1];
            assert!((last[0].hypot(last[1]) - 40.).abs() < 1e-9);
            // From each point, the radius a turn later: the radius where
            // the path next crosses the same ray. Along the cone that
            // distance over the slope's cosine is the pitch, never more.
            let radius: Vec<f64> = points.iter().map(|p| p[0].hypot(p[1])).collect();
            let mut angle = 0f64;
            let mut turned = vec![0f64];
            for w in points.windows(2) {
                let d = (w[0][0] * w[1][1] - w[0][1] * w[1][0])
                    .atan2(w[0][0] * w[1][0] + w[0][1] * w[1][1]);
                angle += d;
                turned.push(angle);
            }
            let mut j = 0;
            let (mut widest, mut narrowest) = (0f64, f64::INFINITY);
            for i in 0..points.len() {
                while j < points.len() && turned[j] < turned[i] + TAU {
                    j += 1;
                }
                if j == points.len() {
                    break;
                }
                // Between j - 1 and j the path passes a whole turn on.
                let t = (turned[i] + TAU - turned[j - 1]) / (turned[j] - turned[j - 1]);
                let next = radius[j - 1] + t * (radius[j] - radius[j - 1]);
                let gap = (next - radius[i]) / slope.cos();
                widest = widest.max(gap);
                narrowest = narrowest.min(gap);
            }
            assert!(widest <= 0.5 + 1e-6, "{slope_deg}: {widest}");
            assert!(narrowest >= 0.5 - 1e-3, "{slope_deg}: {narrowest}");
        }
    }

    #[test]
    fn a_sloped_spiral_on_a_flat_is_the_plain_spiral_and_a_wall_is_refused() {
        let never = || false;
        let flat = sloping_plane(0.);
        let (sloped, least) = spiral_sloped(
            [1., 2.],
            0.,
            20.,
            0.75,
            false,
            true,
            0.002,
            &flat,
            2.,
            1e-9,
            &never,
        )
        .unwrap();
        let plain = spiral([1., 2.], 0., 20., 0.75, false, true, 0.002).unwrap();
        assert_eq!(least, 0.75);
        assert_eq!(sloped.len(), plain.len());
        for (p, q) in sloped.iter().zip(&plain) {
            assert!((p[0] - q[0]).hypot(p[1] - q[1]) < 1e-9, "{p:?} {q:?}");
        }
        let refusal = spiral_sloped(
            [0., 0.],
            5.,
            40.,
            0.5,
            true,
            false,
            0.001,
            &cone(89.999_999_9f64.to_radians(), 90),
            3.,
            1e-5,
            &never,
        )
        .unwrap_err();
        assert!(
            refusal.contains("too steep along the spiral's radius"),
            "{refusal}"
        );
        assert!(
            spiral_sloped(
                [0., 0.],
                0.,
                20.,
                0.75,
                true,
                false,
                0.002,
                &flat,
                2.,
                1e-9,
                &|| true
            )
            .is_err()
        );
    }

    #[test]
    fn radial_spokes_alternate() {
        let spokes = radial([0., 0.], 1., 5., PI / 2., 0., true);
        assert_eq!(spokes.len(), 4);
        assert_eq!(spokes[0], vec![[1., 0.], [5., 0.]]);
        assert!((spokes[1][0][1] - 5.).abs() < 1e-12 && (spokes[1][1][1] - 1.).abs() < 1e-12);
    }

    /// The Y of each pass where it crosses X = x (passes along X).
    fn crossing(passes: &[Vec<[f64; 2]>], x: f64) -> Vec<f64> {
        let mut ys = vec![];
        for pass in passes {
            for w in pass.windows(2) {
                let (a, b) = (w[0], w[1]);
                if a[0] != b[0] && (a[0] - x) * (b[0] - x) <= 0. {
                    ys.push(a[1] + (x - a[0]) / (b[0] - a[0]) * (b[1] - a[1]));
                    break;
                }
            }
        }
        ys.sort_by(f64::total_cmp);
        ys
    }

    #[test]
    fn a_plain_morph_is_evenly_spaced_blends_cut_to_and_fro() {
        let cancel = std::sync::atomic::AtomicBool::new(false);
        let a = [[0., 0.], [10., 0.]];
        let b = [[0., 4.], [10., 6.]];
        let (passes, made) =
            morph(&a, &b, 0.5, 0.25, None, None, 1., false, 1e-4, &cancel).unwrap();
        // 6 mm at the widest: 12 gaps.
        assert_eq!((passes.len(), made.levels, made.left_out), (13, 13, 0));
        assert_eq!(passes[0].first(), Some(&[0., 0.]));
        assert_eq!(passes[1].first().map(|p| p[0]), Some(10.));
        let ys = crossing(&passes, 10.);
        assert!(
            ys.windows(2).all(|w| (w[1] - w[0] - 0.5).abs() < 1e-9),
            "{ys:?}"
        );
    }

    #[test]
    fn a_slope_aware_morph_is_spaced_along_the_surface_and_not_across_a_jump() {
        let cancel = std::sync::atomic::AtomicBool::new(false);
        let a = [[0., 0.], [10., 0.]];
        let b = [[0., 6.], [10., 6.]];
        // A plane rising 1 in 1 across the passes: the contact of the ball
        // moves root 2 for each 1 seen from above.
        let r = 1.;
        let n = [0., -(0.5f64.sqrt()), 0.5f64.sqrt()];
        let mut plane = |p: [f64; 2]| Ok(([p[0], p[1], p[1] + r / n[2]], n));
        let (passes, made) = morph(
            &a,
            &b,
            0.5,
            0.25,
            None,
            Some(&mut plane),
            r,
            false,
            1e-4,
            &cancel,
        )
        .unwrap();
        // 6 root 2 = 8.49 mm along the plane: 17 gaps, each 0.499.
        assert_eq!((passes.len(), made.levels), (18, 18));
        let ys = crossing(&passes, 5.);
        for w in ys.windows(2) {
            let along = (w[1] - w[0]) * 2f64.sqrt();
            assert!(along <= 0.5 + 1e-9 && along > 0.49, "{along}");
        }
        // A flat floor up to a wall at Y = 3 and a flat top 5 mm above from
        // there on. The ball is on the floor until its centre is its radius
        // from the wall (Y = 2); there it jumps to rest on the top's edge,
        // which it rolls over until Y = 3, and then it is on the top. Its
        // contact goes 2 mm along the floor, jumps to the edge, stays there,
        // and goes 3 mm along the top: 5 mm, 10 gaps. The jump is no
        // distance: the 5.1 mm between the two contacts would have made 10
        // more passes, crowded at the wall.
        let mut step = |p: [f64; 2]| {
            Ok(if p[1] < 2. {
                ([p[0], p[1], r], [0., 0., 1.])
            } else if p[1] < 3. {
                let (dy, dz) = (p[1] - 3., (1. - (p[1] - 3.).powi(2)).sqrt());
                ([p[0], p[1], 5. + dz], [0., dy, dz])
            } else {
                ([p[0], p[1], 5. + r], [0., 0., 1.])
            })
        };
        let (passes, made) = morph(
            &a,
            &b,
            0.5,
            0.25,
            None,
            Some(&mut step),
            r,
            false,
            1e-4,
            &cancel,
        )
        .unwrap();
        assert!((11..=13).contains(&made.levels), "{}", made.levels);
        assert_eq!(passes.len(), made.levels);
    }

    #[test]
    fn crowded_passes_are_left_out_on_a_ladder_of_two() {
        let cancel = std::sync::atomic::AtomicBool::new(false);
        let a = [[0., 0.], [40., 0.]];
        let b = [[0., 1.], [40., 8.]];
        let (whole, plain) =
            morph(&a, &b, 0.5, 0.25, None, None, 1., false, 1e-4, &cancel).unwrap();
        let (thinned, made) =
            morph(&a, &b, 0.5, 0.25, None, None, 1., true, 1e-4, &cancel).unwrap();
        assert_eq!((plain.levels, plain.left_out, made.levels), (17, 0, 17));
        assert!(made.left_out >= 8 && made.left_out_mm > 100., "{made:?}");
        let length = |passes: &[Vec<[f64; 2]>]| -> f64 {
            passes
                .iter()
                .flat_map(|p| p.windows(2))
                .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
                .sum()
        };
        assert!((length(&whole) - length(&thinned) - made.left_out_mm).abs() < 1e-6);
        for k in 0..=80 {
            let x = 0.5 * k as f64;
            let (before, after) = (crossing(&whole, x), crossing(&thinned, x));
            // Both paths are cut whole.
            assert_eq!(before.len(), 17);
            assert!((after[0] - before[0]).abs() < 1e-12);
            assert!((after[after.len() - 1] - before[16]).abs() < 1e-12);
            let gaps: Vec<f64> = after.windows(2).map(|w| w[1] - w[0]).collect();
            // Never more than the stepover from the next pass.
            assert!(gaps.iter().all(|g| *g <= 0.5 + 1e-9), "{x} {gaps:?}");
            // Not closer than half of it, but where a short stretch was
            // kept between two kept ones (within two stepovers along).
            let close = gaps.iter().filter(|g| **g < 0.25 - 1e-9).count();
            assert!(close <= 4, "{x} {gaps:?}");
        }
        // Where the paths are 1 mm apart, 3 passes are left of 17.
        assert_eq!(crossing(&thinned, 0.).len(), 3);
    }

    /// Distance from a point to a polyline.
    fn off(p: [f64; 2], line: &[[f64; 2]]) -> f64 {
        line.windows(2)
            .map(|w| {
                let (d, v) = (
                    [w[1][0] - w[0][0], w[1][1] - w[0][1]],
                    [p[0] - w[0][0], p[1] - w[0][1]],
                );
                let t = ((v[0] * d[0] + v[1] * d[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0., 1.);
                (v[0] - t * d[0]).hypot(v[1] - t * d[1])
            })
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn side_curves_bound_the_passes_of_a_morph_with_four_boundaries() {
        let cancel = std::sync::atomic::AtomicBool::new(false);
        let a = [[0., 0.], [10., 0.]];
        let b = [[0., 6.], [10., 6.]];
        // The sides bulge outward: 2 mm at the start, 1 mm at the end.
        let c = [[0., 0.], [-2., 3.], [0., 6.]];
        let d = [[10., 0.], [11., 3.], [10., 6.]];
        let (passes, made) = morph(
            &a,
            &b,
            0.5,
            0.25,
            Some((&c, &d)),
            None,
            1.,
            false,
            1e-4,
            &cancel,
        )
        .unwrap();
        // The two paths are the first and last passes.
        assert_eq!(passes[0].first(), Some(&[0., 0.]));
        assert_eq!(passes[0].last(), Some(&[10., 0.]));
        let last = &passes[passes.len() - 1];
        assert!(off(last[0], &b) < 1e-12 && off(last[last.len() - 1], &b) < 1e-12);
        // The longest way across is a side, 7.2 mm long: 15 gaps.
        assert_eq!((passes.len(), made.levels), (16, 16));
        for (k, pass) in passes.iter().enumerate() {
            // Every pass runs from one side curve to the other.
            let (start, end) = if k % 2 == 0 {
                (pass[0], pass[pass.len() - 1])
            } else {
                (pass[pass.len() - 1], pass[0])
            };
            assert!(off(start, &c) < 1e-9 && off(end, &d) < 1e-9, "{k}");
            // No point of a pass is more than the stepover from the next.
            if let Some(next) = passes.get(k + 1) {
                let most = pass.iter().map(|p| off(*p, next)).fold(0., f64::max);
                assert!(most <= 0.5 + 1e-9, "{k} {most}");
                assert!(most > 0.4, "{k} {most}");
            }
        }
        // A side given the other way round is the same morph.
        let turned = [[0., 6.], [-2., 3.], [0., 0.]];
        let (same, _) = morph(
            &a,
            &b,
            0.5,
            0.25,
            Some((&turned, &d)),
            None,
            1.,
            false,
            1e-4,
            &cancel,
        )
        .unwrap();
        assert_eq!(same, passes);
        // A side that does not join the paths is refused by name.
        let loose = [[0., 0.5], [-2., 3.], [0., 6.]];
        let error = morph(
            &a,
            &b,
            0.5,
            0.25,
            Some((&loose, &d)),
            None,
            1.,
            false,
            1e-4,
            &cancel,
        )
        .unwrap_err();
        assert!(
            error.contains("start_side_path must join the two paths' starts"),
            "{error}"
        );
    }
}
