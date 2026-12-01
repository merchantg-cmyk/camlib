//! A lower bound on the distance between two plane curve pieces, each a
//! straight segment or a circular arc (issue #451).
//!
//! The clearance proofs of `verification` bisect a motion and bound each
//! piece by its midpoint's distance to the region less the piece's half
//! length (the distance is 1-Lipschitz). A path that runs a small, constant
//! margin from a boundary (a kerf path beside its part, a lead tangent into
//! it) needs pieces shorter than twice that margin all along, so the work
//! grows with the path's length over the margin. This module bounds the
//! distance between a whole piece and one boundary segment instead, so such
//! a piece is decided at once.
//!
//! Over two compact smooth curves the least distance is attained at an end
//! of one of them (the distance from a point to the other curve, exact
//! below) or at an interior pair of points where the joining segment is
//! normal to both, or it is zero where they cross. So the bound is the least
//! of: the four end-to-curve distances, the distances at every interior
//! normal pair that may lie on both pieces, and zero when the pieces may
//! cross. "May" is decided with the slack `g` (lengths) and `g / radius`
//! (angles) on the side of including the candidate, so rounding can only
//! lower the bound. A misjudged crossing (rounding near a touching point)
//! leaves an end or normal pair within rounding of the other curve, so the
//! bound is then about zero as well.
use std::f64::consts::TAU;

type P = [f64; 2];

/// A line segment from `a` to `b`, or the arc of the circle (`center`,
/// `radius`) from `angle` over the signed `sweep` (radians), from `a` to `b`.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Piece {
    Line {
        a: P,
        b: P,
    },
    Arc {
        a: P,
        b: P,
        center: P,
        radius: f64,
        angle: f64,
        sweep: f64,
    },
}

fn sub(p: P, q: P) -> P {
    [p[0] - q[0], p[1] - q[1]]
}
fn dot(p: P, q: P) -> f64 {
    p[0] * q[0] + p[1] * q[1]
}
fn cross(p: P, q: P) -> f64 {
    p[0] * q[1] - p[1] * q[0]
}
fn norm(p: P) -> f64 {
    p[0].hypot(p[1])
}

impl Piece {
    /// An arc from its circle, start angle and signed sweep; its ends are
    /// the circle's points there.
    pub(crate) fn arc(center: P, radius: f64, angle: f64, sweep: f64) -> Self {
        let at = |t: f64| [center[0] + radius * t.cos(), center[1] + radius * t.sin()];
        Self::Arc {
            a: at(angle),
            b: at(angle + sweep),
            center,
            radius,
            angle,
            sweep,
        }
    }
    fn ends(&self) -> [P; 2] {
        match *self {
            Self::Line { a, b } | Self::Arc { a, b, .. } => [a, b],
        }
    }
    /// A box holding the piece (an arc's whole circle).
    pub(crate) fn bounds(&self) -> [P; 2] {
        match *self {
            Self::Line { a, b } => [
                [a[0].min(b[0]), a[1].min(b[1])],
                [a[0].max(b[0]), a[1].max(b[1])],
            ],
            Self::Arc { center, radius, .. } => [
                [center[0] - radius, center[1] - radius],
                [center[0] + radius, center[1] + radius],
            ],
        }
    }
    /// Whether the direction from an arc's center at `theta` may lie on the
    /// arc (`slack` in radians).
    fn may_hold(angle: f64, sweep: f64, theta: f64, slack: f64) -> bool {
        if sweep.abs() + slack >= TAU {
            return true;
        }
        let travel = if sweep > 0. {
            (theta - angle).rem_euclid(TAU)
        } else {
            (angle - theta).rem_euclid(TAU)
        };
        travel <= sweep.abs() + slack || TAU - travel <= slack
    }
    /// The distance from `p` to the piece (exact up to rounding; where the
    /// arc's angle is in doubt the smaller value).
    fn point_distance(&self, p: P, g: f64) -> f64 {
        match *self {
            Self::Line { a, b } => {
                let (d, w) = (sub(b, a), sub(p, a));
                let l2 = dot(d, d);
                let t = if l2 == 0. {
                    0.
                } else {
                    (dot(w, d) / l2).clamp(0., 1.)
                };
                norm(sub(p, [a[0] + t * d[0], a[1] + t * d[1]]))
            }
            Self::Arc {
                a,
                b,
                center,
                radius,
                angle,
                sweep,
            } => {
                let w = sub(p, center);
                let r = norm(w);
                let ends = norm(sub(p, a)).min(norm(sub(p, b)));
                if r <= g || Self::may_hold(angle, sweep, w[1].atan2(w[0]), g / radius) {
                    ends.min((r - radius).abs())
                } else {
                    ends
                }
            }
        }
    }
}

/// A lower bound on the least distance between `p` and `q` (see the module
/// documentation); `g` is the length slack.
pub(crate) fn lower_distance(p: &Piece, q: &Piece, g: f64) -> f64 {
    let mut best = f64::INFINITY;
    for e in p.ends() {
        best = best.min(q.point_distance(e, g));
    }
    for e in q.ends() {
        best = best.min(p.point_distance(e, g));
    }
    let interior = match (p, q) {
        (Piece::Line { a, b }, Piece::Line { a: c, b: d }) => line_line(*a, *b, *c, *d),
        (Piece::Line { a, b }, arc) | (arc, Piece::Line { a, b }) => line_arc(*a, *b, arc, g),
        (p, q) => arc_arc(p, q, g),
    };
    best.min(interior)
}

/// Two segments: zero when they may cross (or touch), else no interior
/// candidate (the least distance of two disjoint segments is at an end).
fn line_line(a: P, b: P, c: P, d: P) -> f64 {
    let (u, v) = (sub(b, a), sub(d, c));
    let (s1, s2) = (cross(u, sub(c, a)), cross(u, sub(d, a)));
    let (s3, s4) = (cross(v, sub(a, c)), cross(v, sub(b, c)));
    if s1 * s2 <= 0. && s3 * s4 <= 0. {
        0.
    } else {
        f64::INFINITY
    }
}

/// A segment and an arc: zero where the segment's line may meet the arc on
/// both pieces, and the distance at the normal pair (the circle's point
/// nearest the line, above the foot of the center on it).
fn line_arc(a: P, b: P, arc: &Piece, g: f64) -> f64 {
    let Piece::Arc {
        center,
        radius,
        angle,
        sweep,
        ..
    } = *arc
    else {
        unreachable!("line_arc takes an arc");
    };
    let d = sub(b, a);
    let length = norm(d);
    if length <= g {
        // A point: its distance is an end distance already.
        return f64::INFINITY;
    }
    let unit = [d[0] / length, d[1] / length];
    let s = dot(sub(center, a), unit);
    let foot = [a[0] + s * unit[0], a[1] + s * unit[1]];
    let n = sub(foot, center);
    let h = norm(n);
    let on_line = |t: f64| t >= -g && t <= length + g;
    let on_arc = |p: P| {
        let w = sub(p, center);
        Piece::may_hold(angle, sweep, w[1].atan2(w[0]), g / radius)
    };
    let mut best = f64::INFINITY;
    // Crossings of the line with the circle.
    if h <= radius + g {
        let half = (radius * radius - h * h).max(0.).sqrt();
        for t in [s - half, s + half] {
            if on_line(t) && on_arc([a[0] + t * unit[0], a[1] + t * unit[1]]) {
                return 0.;
            }
        }
    }
    // The normal pair: the foot of the center, and the circle's point in
    // its direction. A line through the center (no direction) keeps the
    // smaller value of any pair, |h - radius| at most.
    if on_line(s) {
        if h <= g {
            best = best.min((radius - h).max(0.));
        } else {
            let p = [center[0] + radius * n[0] / h, center[1] + radius * n[1] / h];
            if on_arc(p) {
                best = best.min((h - radius).abs());
            }
        }
    }
    best
}

/// Two arcs: zero where their circles may cross on both, and the distances
/// at the normal pairs, which lie on the line of the centers. Nearly
/// concentric circles (no line of centers) keep the bound of any two of
/// their points, |r1 - r2| less the centers' distance.
fn arc_arc(p: &Piece, q: &Piece, g: f64) -> f64 {
    let (
        Piece::Arc {
            center: c1,
            radius: r1,
            angle: a1,
            sweep: w1,
            ..
        },
        Piece::Arc {
            center: c2,
            radius: r2,
            angle: a2,
            sweep: w2,
            ..
        },
    ) = (*p, *q)
    else {
        unreachable!("arc_arc takes two arcs");
    };
    let d = sub(c2, c1);
    let distance = norm(d);
    if distance <= g {
        return ((r1 - r2).abs() - distance).max(0.);
    }
    let u = [d[0] / distance, d[1] / distance];
    let on = |c: P, r: f64, angle: f64, sweep: f64, x: P| {
        let w = sub(x, c);
        Piece::may_hold(angle, sweep, w[1].atan2(w[0]), g / r)
    };
    // Crossings of the circles.
    if distance <= r1 + r2 + g && distance + g >= (r1 - r2).abs() {
        let along = (distance * distance + r1 * r1 - r2 * r2) / (2. * distance);
        let half = (r1 * r1 - along * along).max(0.).sqrt();
        for side in [-1., 1.] {
            let x = [
                c1[0] + along * u[0] - side * half * u[1],
                c1[1] + along * u[1] + side * half * u[0],
            ];
            if on(c1, r1, a1, w1, x) && on(c2, r2, a2, w2, x) {
                return 0.;
            }
        }
    }
    let mut best = f64::INFINITY;
    for s1 in [-1., 1.] {
        let x = [c1[0] + s1 * r1 * u[0], c1[1] + s1 * r1 * u[1]];
        if !on(c1, r1, a1, w1, x) {
            continue;
        }
        for s2 in [-1., 1.] {
            let y = [c2[0] + s2 * r2 * u[0], c2[1] + s2 * r2 * u[1]];
            if on(c2, r2, a2, w2, y) {
                // Both on the line of the centers: their distance along it.
                best = best.min((s1 * r1 - s2 * r2 - distance).abs());
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    /// The least distance by dense sampling of both pieces (an upper bound
    /// of the true least distance, within the sampling step of it).
    fn sampled(p: &Piece, q: &Piece) -> f64 {
        let points = |piece: &Piece| -> Vec<P> {
            (0..=2000)
                .map(|k| {
                    let t = k as f64 / 2000.;
                    match *piece {
                        Piece::Line { a, b } => {
                            [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
                        }
                        Piece::Arc {
                            center,
                            radius,
                            angle,
                            sweep,
                            ..
                        } => {
                            let th = angle + t * sweep;
                            [center[0] + radius * th.cos(), center[1] + radius * th.sin()]
                        }
                    }
                })
                .collect()
        };
        let (a, b) = (points(p), points(q));
        let mut best = f64::INFINITY;
        for x in &a {
            for y in &b {
                best = best.min(norm(sub(*x, *y)));
            }
        }
        best
    }

    fn check(p: Piece, q: Piece) {
        let bound = lower_distance(&p, &q, 1e-9);
        let truth = sampled(&p, &q);
        // Never above the true distance; close to it (within the sampling).
        assert!(
            bound <= truth + 1e-9,
            "{p:?} {q:?}: bound {bound} > sampled {truth}"
        );
        assert!(
            bound >= truth - 0.02,
            "{p:?} {q:?}: bound {bound} far below sampled {truth}"
        );
    }

    #[test]
    fn the_bound_never_exceeds_the_distance_and_is_tight() {
        let line = |a: P, b: P| Piece::Line { a, b };
        // Parallel, crossing, skew and touching segments.
        check(line([0., 0.], [10., 0.]), line([0., 1.], [10., 1.]));
        check(line([0., 0.], [10., 0.]), line([5., -1.], [5., 1.]));
        check(line([0., 0.], [10., 0.]), line([12., 3.], [15., 8.]));
        check(line([0., 0.], [10., 0.]), line([10., 0.], [10., 5.]));
        // A segment beside, through and tangent to arcs.
        let quarter = Piece::arc([0., 0.], 3., 0., FRAC_PI_2);
        check(line([4., -5.], [4., 5.]), quarter);
        check(line([-5., 2.], [5., 2.]), quarter);
        check(line([-5., 3.], [5., 3.]), quarter);
        check(line([-5., -1.], [-1., -1.]), quarter);
        check(
            line([-5., -5.], [5., 5.]),
            Piece::arc([0., 0.], 3., PI, -FRAC_PI_2),
        );
        // Arcs: apart, nested, crossing, concentric, the far sides.
        check(quarter, Piece::arc([8., 0.], 2., PI / 2., PI));
        check(quarter, Piece::arc([0.5, 0.5], 1., 0., TAU - 0.1));
        check(quarter, Piece::arc([3., 3.], 3., PI, FRAC_PI_2));
        check(quarter, Piece::arc([0., 0.], 3.905, -0.3, 2.));
        // Concentric arcs facing apart keep the bound of their circles
        // (sound, not tight).
        let apart = Piece::arc([0., 0.], 3.905, PI, 1.);
        let bound = lower_distance(&quarter, &apart, 1e-9);
        assert!(bound <= sampled(&quarter, &apart));
        assert!((bound - 0.905).abs() < 1e-9, "{bound}");
        check(quarter, Piece::arc([6.5, 0.], 2., FRAC_PI_2, PI));
        check(quarter, Piece::arc([-6.5, 0.], 2., -FRAC_PI_2, PI));
    }

    #[test]
    fn a_lead_tangent_to_a_kerf_path_keeps_the_kerf_offset() {
        // A quarter-turn lead of radius 3 ending tangent to a straight
        // kerf path along y = 0, which runs 0.905 above the part's edge
        // y = -0.905: their distance is that offset, at the tangent point.
        let lead = Piece::arc([0., 3.], 3., PI, FRAC_PI_2);
        let edge = Piece::Line {
            a: [-50., -0.905],
            b: [50., -0.905],
        };
        let d = lower_distance(&lead, &edge, 1e-9);
        assert!((d - 0.905).abs() < 1e-9, "{d}");
        // Inside a hole of radius 6 (kerf path radius 5.095): the lead's
        // circle touches the path's from inside, 0.905 from the wall.
        let lead = Piece::arc([0., -2.095], 3., -FRAC_PI_2, FRAC_PI_2);
        let wall = Piece::arc([0., 0.], 6., 0., PI);
        let wall2 = Piece::arc([0., 0.], 6., PI, PI);
        let d = lower_distance(&lead, &wall, 1e-9).min(lower_distance(&lead, &wall2, 1e-9));
        assert!((d - 0.905).abs() < 1e-9, "{d}");
    }
}
