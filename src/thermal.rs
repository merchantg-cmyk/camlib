//! Thermal profile cutting (plasma, laser) of sheet parts.
//!
//! Each part (a component of `parts`: an outer boundary with holes) is cut
//! out along its kerf-compensated profile: the beam center runs half a kerf
//! (plus the boundary margin) outside the part. A loop is entered from a
//! pierce point in the scrap over an optional straight lead and a tangent arc
//! lead, cut once around (plus an optional overcut), and left over a tangent
//! arc and straight lead into the scrap again.
//!
//! Order: holes of a part before its outline, and parts that lie inside a
//! hole of another part before that hole, so nothing is cut free before its
//! inner features. Every lead and cut is proven not to touch any part, and
//! every pierce point to keep `pierce_clearance_mm` from every part.
//!
//! With `common_line`, parts exactly one kerf path apart share one cut along
//! their common straight edge (`common_line.rs`).
use crate::{
    contour::{Boundaries, Compensation},
    motion::{CompensationSide, Curve, Event, Motion, MoveKind, Plane, Vec3},
    planar::{Component, ConstructionOptions, PlanarRegion},
    pocket::{ResidualStatus, Stroke},
    stock::{CancelSignal, Stock, StockSpec},
    tool::{Cutter, CutterShape, ToolAssembly, valid_id},
    verification,
};
use serde::{Deserialize, Serialize};
use std::f64::consts::{FRAC_PI_2, PI};

mod bridges;
mod common_line;
mod control;
mod corners;
mod lead_placement;
mod leads;
mod reach;
mod sheet;
mod skeleton;
mod tip_up;
pub use bridges::{BridgeReport, Bridges};
pub use common_line::{CommonLine, CommonLineReport};
pub use corners::{CornerLoops, CornerSlowdown, loop_reach_mm};
pub use lead_placement::{LeadPlacement, LeadPreference};
pub use skeleton::SkeletonCutUp;
pub use tip_up::AvoidCutParts;

/// How the torch or head height is controlled.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HeightMode {
    /// The program holds one Z (the cut height); the controller or a fixed
    /// focus handles pierce height and height control (QtPlasmaC, lasers).
    #[default]
    Fixed,
    /// The program moves Z: travel height, down to the pierce height, beam
    /// on, pierce delay, down to the cut height at the plunge feed.
    Program,
}

/// A lead: a straight part of `length_mm` and a tangent arc of `radius_mm`
/// (either may be zero), always on the scrap side. Without `sweep_deg` or
/// `angle_deg` the straight part is square to the edge and the arc a
/// quarter turn; `sweep_deg` sets the arc's sweep (the straight part then
/// tangent to the arc), and `angle_deg` makes it a straight lead alone at
/// that angle to the edge's tangent (0: in line with the edge, 90: square to
/// it; for a lead-out, above 90 up to below 180 turns back into the scrap as
/// a dogleg). See `thermal/leads.rs`.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Lead {
    #[serde(default)]
    pub length_mm: f64,
    #[serde(default)]
    pub radius_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sweep_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle_deg: Option<f64>,
}

/// Small holes: a reduced feed and, by default, height control off
/// (Hypertherm hole-quality guidance: slower speed, THC locked out).
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SmallHoles {
    /// Holes up to this diameter (by their perimeter) count as small.
    /// Default: 1.5 x the sheet thickness (Hypertherm's definition).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_diameter_mm: Option<f64>,
    /// Feed in small holes, percent of `feed_mm_min`.
    pub feed_percent: f64,
    #[serde(default = "yes")]
    pub height_control_off: bool,
}
fn yes() -> bool {
    true
}
fn full_power() -> f64 {
    100.
}
fn boundary_tolerance() -> f64 {
    0.01
}

/// Micro-joints: short uncut bridges that keep a part in the sheet. The
/// beam turns off over each joint and fires again after it (no pierce
/// clearance there: suited to lasers and thin plasma work).
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MicroJoints {
    /// Uncut width along the part edge.
    pub width_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub count: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spacing_mm: Option<f64>,
    /// Also on holes (default: outlines only).
    #[serde(default)]
    pub holes: bool,
}

/// Which part is cut next. Whatever the choice, a part nested in another
/// part's hole is cut before that part, a part's holes before its outline,
/// and parts joined by common lines as one group: only the order of parts
/// at the same nesting depth is chosen here.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum PartOrder {
    /// The part whose outline starts nearest to where the last loop
    /// started: the shortest travel, and the most heat in one place.
    #[default]
    Nearest,
    /// The parts in the order they are given in `parts`.
    Given,
    /// Spread the heat: the nearest part whose outline starts at least
    /// `min_distance_mm` from where the last loop started, so consecutive
    /// parts are not neighbours; when every remaining part is nearer than
    /// that, the farthest of them. The distance is the shop's (plate
    /// thickness, material and how much it moves); none is assumed.
    Spread { min_distance_mm: f64 },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ThermalCutOperation {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<crate::limits::Limits>,
    pub id: String,
    /// A beam tool: its cutter diameter is the kerf width.
    pub tool: String,
    /// The parts to keep, each an outer boundary with holes.
    pub parts: PlanarRegion,
    pub feed_mm_min: f64,
    /// Nozzle (or focus) height above the sheet top while cutting.
    pub cut_height_mm: f64,
    #[serde(default)]
    pub height_mode: HeightMode,
    /// Program height mode: pierce and travel heights above the sheet top,
    /// and the feed from the pierce height down to the cut height.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pierce_height_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub travel_height_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plunge_mm_min: Option<f64>,
    /// Dwell after the beam turns on, before moving.
    #[serde(default)]
    pub pierce_delay_s: f64,
    /// Beam power while cutting (laser power, percent).
    #[serde(default = "full_power")]
    pub power_percent: f64,
    pub lead_in: Lead,
    pub lead_out: Lead,
    /// Keep cutting this far past the loop start before the lead-out; a
    /// negative value starts the lead-out that far before the loop closes
    /// (negative overburn, recommended for holes with an arc lead-in).
    #[serde(default)]
    pub overcut_mm: f64,
    /// Smallest distance from a pierce point to any part, beyond half the
    /// kerf (the pierce crater). Default: the kerf width.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pierce_clearance_mm: Option<f64>,
    /// Torch height control on while cutting each loop (off over leads).
    #[serde(default)]
    pub height_control: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub small_holes: Option<SmallHoles>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub micro_joints: Option<MicroJoints>,
    /// Cut the shared straight edge of two parts placed exactly one kerf
    /// path apart once (see `thermal/common_line.rs`). Off unless set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub common_line: Option<CommonLine>,
    /// Default: outlines clockwise and holes counter-clockwise (the part on
    /// the right of travel, the good side of a plasma arc with clockwise
    /// swirl). True reverses both.
    #[serde(default)]
    pub reverse: bool,
    /// Which part is cut next (default: the nearest).
    #[serde(default)]
    pub part_order: PartOrder,
    /// Keep rapids clear of parts and slugs already cut free, which can
    /// tip up between the slats (see `thermal/tip_up.rs`). Off unless set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub avoid_cut_parts: Option<AvoidCutParts>,
    /// Edges that must not carry a lead, and where leads are preferred
    /// (see `thermal/lead_placement.rs`). Off unless set. Boxed, as
    /// `skeleton` is, to keep the operation's size near its neighbours' in
    /// `pocket::Operation`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_placement: Option<Box<LeadPlacement>>,
    /// Loops into the scrap at the parts' outside corners, so both edges
    /// are cut straight through the corner (see `thermal/corners.rs`). Off
    /// unless set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_loops: Option<CornerLoops>,
    /// A reduced feed either side of corners (see `thermal/corners.rs`).
    /// Off unless set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_slowdown: Option<CornerSlowdown>,
    /// Start loops where the material is already open, without a pierce.
    /// Off unless set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edge_starts: Option<EdgeStarts>,
    /// Keep neighbouring parts joined to each other by an uncut strip (see
    /// `thermal/bridges.rs`). Off unless set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bridges: Option<Bridges>,
    /// Join the outlines of neighbouring parts by cuts through the scrap,
    /// one pierce for the chain. Off unless set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chain: Option<ChainCutting>,
    /// Cut the lace into pieces after every part is cut (see
    /// `thermal/skeleton.rs`). Off unless set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub skeleton: Option<Box<SkeletonCutUp>>,
    /// A last cut that frees the usable offcut from the skeleton. Off unless
    /// set.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crop: Option<CropCut>,
    /// "wear": the same beam-center path posted with G41/G42 so the operator
    /// can trim the kerf at the controller (turned on over the straight
    /// lead-in, off over the straight lead-out).
    #[serde(default)]
    pub compensation: Compensation,
    #[serde(default = "boundary_tolerance")]
    pub boundary_tolerance_mm: f64,
    pub tolerance_mm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
}

/// Chain cutting: the outlines of parts cut one after the other are joined
/// by a straight cut through the scrap, from the end of one outline's
/// lead-out to the start of the next one's lead-in, so the beam stays on and
/// the second part needs no pierce (Amada AP100US, "Chain and Bridge
/// Cutting": one continuous cut processes the part boundaries, holes are cut
/// on their own, "Max Chain Length" bounds the cut between parts; Voortman
/// knowledge base, "V303: Chain Cutting": several parts in one continuous
/// motion, fewer pierces). A link is cut only where it is no longer than
/// `max_link_mm` and its kerf is proven clear of every part; otherwise the
/// next outline is pierced as usual.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChainCutting {
    pub max_link_mm: f64,
}

/// Edge starts: a loop is started where the material is already open,
/// beside the sheet's edge or over a kerf cut earlier, so nothing is pierced
/// there (Hypertherm, "Thick metal cutting techniques", white paper 807850:
/// the torch at the cut height with its centre line off the workpiece's
/// edge, the edge in line with the shield's face, a motion delay, then into
/// the plate; its cut charts mark the thicknesses that can only be edge
/// started. US 10,195,682 describes starting "positioned over a previously
/// cut path" the same way). The sheet's edge is the stock's box. A loop's
/// straight lead-in is lengthened until its far end is open: `run_on_mm`
/// beyond the edge, or on the centre line of an earlier straight kerf. The
/// start with the shortest such lead is taken, if it is no longer than
/// `max_lead_mm` and the lead is clear of every part; otherwise the loop is
/// pierced as usual.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EdgeStarts {
    /// How far beyond the sheet's edge the beam's centre stands when it
    /// fires.
    pub run_on_mm: f64,
    /// The longest straight lead from there to the loop.
    pub max_lead_mm: f64,
    /// Also start over straight kerfs cut earlier in this operation.
    #[serde(default)]
    pub from_kerfs: bool,
    /// The pause after the beam fires, before it moves (the motion delay).
    #[serde(default)]
    pub delay_s: f64,
}

/// The crop cut: a straight cut (two points) or an L (three), in the
/// sheet's coordinates, made after every part is cut. The beam is pierced at
/// the first point and follows the points at the cut's feed and height, with
/// no leads and no kerf offset: the points are the kerf's centre line.
/// Nothing is assumed about the sheet's edges: the caller places the ends
/// (on the edge, or past it by the run-off the shop uses).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CropCut {
    pub points_mm: Vec<[f64; 2]>,
}

#[derive(Debug, Serialize)]
pub struct ThermalCutReport {
    pub strategy: &'static str,
    pub geometric_residual_status: ResidualStatus,
    pub kerf_mm: f64,
    pub applied_offset_mm: f64,
    pub parts: usize,
    pub loops: usize,
    pub small_holes: usize,
    pub pierces: usize,
    pub micro_joints: usize,
    pub cut_length_mm: f64,
    /// Loop order: (part index, hole index or None for the outline).
    pub order: Vec<(usize, Option<usize>)>,
    pub part_order: PartOrder,
    /// The least distance between the starts of two parts cut one after the
    /// other (absent with fewer than two parts).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_part_step_mm: Option<f64>,
    /// Travel between cuts with the beam off, in the sheet's plane.
    pub rapid_length_mm: f64,
    /// Loops started somewhere other than their own start to satisfy
    /// `lead_placement`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub leads_moved: Option<usize>,
    /// Loops cut at corners (`corner_loops`); their length is in
    /// `cut_length_mm`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub corner_loops: Option<usize>,
    /// Stretches cut at the reduced feed (`corner_slowdown`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub corner_slowdowns: Option<usize>,
    /// Loops started in open material instead of pierced (`edge_starts`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub edge_starts: Option<usize>,
    /// Outlines started through a chain link instead of a pierce (`chain`),
    /// and the links' total length (leads, not in `cut_length_mm`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub chain_links: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub chain_length_mm: Option<f64>,
    /// The skeleton cut-up's cuts and their length (in `cut_length_mm` too;
    /// each is one of `pierces`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub skeleton_cuts: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub skeleton_length_mm: Option<f64>,
    /// The crop cut's length (in `cut_length_mm` too; its pierce is one of
    /// `pierces`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub crop_length_mm: Option<f64>,
    /// Every fed move (plunges, leads, cuts) at its programmed feed, in
    /// seconds: nominal, without acceleration or the controller's own
    /// corner and height-control behaviour.
    pub feed_seconds: f64,
    /// The pierce delays the program dwells for, in seconds.
    pub dwell_seconds: f64,
    /// Rapids taken round parts already cut free (`avoid_cut_parts`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rerouted_rapids: Option<usize>,
    pub loops_completed: usize,
    /// The bridges that keep parts joined (empty unless `bridges`), and the
    /// groups of parts they join.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub bridges: Vec<BridgeReport>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub bridged_groups: Vec<Vec<usize>>,
    /// The common lines, in cutting order (empty unless `common_line`).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub common_lines: Vec<CommonLineReport>,
    /// The loops a negative `overcut_mm` leaves the beam off before they
    /// close, and how much of each loop's path is not cut (empty unless the
    /// overcut is negative).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub stopped_short: Vec<StoppedShort>,
    pub diagnostics: Vec<String>,
}

/// A loop cut short by a negative overcut: its path's last `uncut_mm` is
/// not cut (the arc ramping down closes it, within a kerf of the start).
#[derive(Clone, Debug, Serialize)]
pub struct StoppedShort {
    pub part: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hole: Option<usize>,
    pub uncut_mm: f64,
}

enum Step {
    Move(Curve, MoveKind, Option<f64>),
    Event(Event),
    /// The beam is about to start here without a pierce: the stock as it
    /// stands must be open at this point (off the sheet, or cut through).
    Open([f64; 2]),
    /// A loop is complete (for the report).
    Done,
}

pub struct ThermalCutPlan {
    id: String,
    tool: String,
    work_offset: u8,
    tool_number: u32,
    length_register: u32,
    initial: Vec3,
    spec: StockSpec,
    steps: std::collections::VecDeque<Step>,
    events: Vec<Event>,
    next_id: u64,
    expected_generation: Option<u64>,
    drained: bool,
    tolerance: f64,
    report: ThermalCutReport,
}

/// The point at length fraction t of an XY line or arc.
fn point_at(c: &Curve, t: f64) -> Vec3 {
    if t <= 0. {
        return c.start();
    }
    if t >= 1. {
        return c.end();
    }
    match *c {
        Curve::Line { start, end } => std::array::from_fn(|i| start[i] + t * (end[i] - start[i])),
        Curve::Arc {
            start,
            center,
            sweep_rad,
            ..
        }
        | Curve::Helix {
            start,
            center,
            sweep_rad,
            ..
        } => {
            let r = (start[0] - center[0]).hypot(start[1] - center[1]);
            let a = (start[1] - center[1]).atan2(start[0] - center[0]) + t * sweep_rad;
            [center[0] + r * a.cos(), center[1] + r * a.sin(), start[2]]
        }
    }
}
/// The part of an XY line or arc between length fractions t0 and t1.
fn part_of(c: &Curve, t0: f64, t1: f64) -> Curve {
    let (start, end) = (point_at(c, t0), point_at(c, t1));
    match *c {
        Curve::Line { .. } => Curve::Line { start, end },
        Curve::Arc {
            center,
            plane,
            sweep_rad,
            ..
        }
        | Curve::Helix {
            center,
            plane,
            sweep_rad,
            ..
        } => Curve::Arc {
            start,
            end,
            center,
            plane,
            sweep_rad: sweep_rad * (t1 - t0),
        },
    }
}

/// Where the cut leaves a loop for its lead-out, and its direction there:
/// the loop's close, on round it by a positive `overcut` or back from it by
/// a negative one, as the loop's cut is built in `ThermalCutPlan::prepare`
/// (the same arithmetic), so the lead-out is measured on the sheet where it
/// is cut (#485).
fn loop_end(strokes: &[Stroke], overcut: f64, guard: f64) -> ([f64; 2], [f64; 2]) {
    let length: f64 = strokes.iter().map(crate::profiles::stroke_length).sum();
    let mut end = (strokes[0].a, strokes[0].tangent(false));
    // A negative overcut stops that far before the loop closes.
    let mut short = (-overcut).clamp(0., 0.5 * length);
    let mut kept = strokes.len();
    while short > guard && kept > 0 {
        let stroke_length = crate::profiles::stroke_length(&strokes[kept - 1]);
        if stroke_length > short + guard {
            break;
        }
        short -= stroke_length;
        kept -= 1;
    }
    if kept > 0 {
        let s = strokes[kept - 1];
        end = if short > guard {
            let f = 1. - short / crate::profiles::stroke_length(&s);
            let e = crate::profiles::stroke_point(&s, f);
            (
                e,
                Stroke {
                    a: e,
                    b: s.b,
                    arc: s.arc,
                }
                .tangent(false),
            )
        } else {
            (s.b, s.tangent(true))
        };
    }
    // Overcut: on around the loop from its start.
    let mut left = overcut.clamp(0., length);
    for s in strokes {
        if left <= guard {
            break;
        }
        let stroke_length = crate::profiles::stroke_length(s);
        let f = (left / stroke_length).min(1.);
        let e = crate::profiles::stroke_point(s, f);
        let tangent = if f >= 1. {
            s.tangent(true)
        } else {
            Stroke {
                a: e,
                b: s.b,
                arc: s.arc,
            }
            .tangent(false)
        };
        end = (e, tangent);
        left -= stroke_length * f;
    }
    end
}

fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn rot_left(v: [f64; 2]) -> [f64; 2] {
    [-v[1], v[0]]
}
fn add(p: [f64; 2], v: [f64; 2], k: f64) -> [f64; 2] {
    [p[0] + k * v[0], p[1] + k * v[1]]
}

/// A lead's arc as it is cut: one arc, or with `split` (the controller
/// offsets it, `compensation="control"`) pieces of at most a quarter turn
/// each, like the loop's own arcs there (`thermal/control.rs`).
fn lead_arcs(
    from: [f64; 2],
    to: [f64; 2],
    center: [f64; 2],
    sweep_rad: f64,
    z: f64,
    split: bool,
) -> Vec<Curve> {
    let pieces = if split {
        (sweep_rad.abs() / FRAC_PI_2 - 1e-9).ceil().max(1.) as usize
    } else {
        1
    };
    let u = [from[0] - center[0], from[1] - center[1]];
    let at = |k: usize| {
        if k == pieces {
            return to;
        }
        let angle = sweep_rad * k as f64 / pieces as f64;
        let (c, s) = (angle.cos(), angle.sin());
        [
            center[0] + c * u[0] - s * u[1],
            center[1] + s * u[0] + c * u[1],
        ]
    };
    (0..pieces)
        .map(|k| {
            let (a, b) = (if k == 0 { from } else { at(k) }, at(k + 1));
            Curve::Arc {
                start: [a[0], a[1], z],
                end: [b[0], b[1], z],
                center: [center[0], center[1], z],
                plane: Plane::Xy,
                sweep_rad: sweep_rad / pieces as f64,
            }
        })
        .collect()
}

/// The refusal of a kerf, lead or pierce point the clearance proof did not
/// prove clear of a part, in words (#451): which part, where, what the proof
/// found (a cut into it, a pass too close to separate, or no decision within
/// its work budget) and what to change.
fn kerf_refusal(
    what: &str,
    motion: &Motion,
    check: &verification::Report,
    component: Option<usize>,
) -> String {
    let whose = component.map_or("the parts".to_string(), |p| format!("part {p}"));
    let finding = check.findings.first();
    let at = finding
        .and_then(|f| {
            f.witness.as_ref().map(|w| w.tip_mm).or_else(|| {
                let mid = (f.fraction_interval[0] + f.fraction_interval[1]) / 2.;
                motion.curve.prepare(1e-6).ok()?.position(mid).ok()
            })
        })
        .map_or(String::new(), |p| {
            format!(" near ({:.3}, {:.3})", p[0], p[1])
        });
    let change = match what {
        "lead" | "lead-in" | "lead-out" => {
            "move the loop's start (lead_placement) or shorten the lead"
        }
        "pierce point" => "move the loop's start (lead_placement) or reduce pierce_clearance_mm",
        "kerf path" => "nest the parts at least a kerf and boundary_tolerance_mm apart",
        _ => "move it or give it more room",
    };
    let budget =
        check.stats.budget_exhausted && finding.is_none_or(|f| f.detail.starts_with("Work budget"));
    let found = match finding {
        Some(f) if f.status == verification::Status::Violation => match &f.witness {
            Some(w) => format!(
                "it cuts into it{at}, at least {:.6} mm deep",
                w.margin_lower_mm
            ),
            None => format!("it cuts into it{at}"),
        },
        _ if budget => format!(
            "the proof's work budget ({} boundary tests) ran out{at} before it could decide",
            check.stats.boundary_tests
        ),
        _ => {
            format!("it passes{at} closer than the boundary tolerance, too close to prove it clear")
        }
    };
    if budget {
        format!(
            "the {what} is not proven clear of {whose}: {found}; {change}, or give the part's curved edges as arcs rather than many short lines"
        )
    } else {
        format!("the {what} is not proven clear of {whose}: {found}; {change}")
    }
}

/// A flat cylinder tool used only to prove clearance from the parts.
fn probe_tool(diameter: f64, reach: f64) -> ToolAssembly {
    ToolAssembly {
        id: "kerf-probe".into(),
        cutter: Cutter {
            id: "kerf-probe".into(),
            name: String::new(),
            shape: CutterShape::Flat,
            diameter_mm: diameter,
            cutting_length_mm: reach,
            overall_length_mm: reach + 4.,
            shank_diameter_mm: diameter,
            flutes: 1,
            center_cutting: true,
            material: String::new(),
            neck: None,
        },
        stickout_mm: reach + 1.,
        gauge_length_mm: reach + 3.,
        // The probe's holder is the same cylinder: anything above the
        // cutting length is still the kerf (no wider body is claimed).
        holders: vec![crate::tool::HolderSection {
            z_min_mm: reach + 1.,
            z_max_mm: reach + 3.,
            radius_min_mm: diameter / 2.,
            radius_max_mm: diameter / 2.,
        }],
    }
}

impl ThermalCutPlan {
    pub fn prepare(
        op: ThermalCutOperation,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        if cancel.is_cancelled() {
            return Err("thermal cut planning cancelled".into());
        }
        spec.grid()?;
        let tool = assembly.prepare()?;
        let cutter = tool.cutter().definition();
        let kerf = cutter.diameter_mm;
        let top = spec.max_mm[2];
        let guard = 16. * op.tolerance_mm;
        let program = op.height_mode == HeightMode::Program;
        let pierce_h = op.pierce_height_mm.unwrap_or(op.cut_height_mm);
        let travel_h = op.travel_height_mm.unwrap_or(pierce_h);
        let lead_ok = |l: &Lead| {
            l.length_mm.is_finite()
                && l.radius_mm.is_finite()
                && l.length_mm >= 0.
                && l.radius_mm >= 0.
        };
        crate::heights::require(
            "thermal cut",
            [
                (valid_id(&op.id), format!("id {:?} is not a valid identifier", op.id)),
                (
                    op.tool == assembly.id,
                    format!("tool {:?} does not match the assembly {:?}", op.tool, assembly.id),
                ),
                (
                    matches!(cutter.shape, CutterShape::Beam),
                    "thermal cutting needs a beam tool (camlib.tools.Torch or LaserHead): its diameter is the kerf".into(),
                ),
                (
                    (1e-7..=0.01).contains(&op.tolerance_mm)
                        && (0.0001..=0.1).contains(&op.boundary_tolerance_mm)
                        && op.tolerance_mm <= op.boundary_tolerance_mm / 64.,
                    "tolerance_mm must be within 1e-7..0.01 and at most boundary_tolerance_mm (0.0001..0.1) / 64".into(),
                ),
                (
                    op.feed_mm_min.is_finite() && op.feed_mm_min > 0.,
                    format!("feed_mm_min {} must be positive", op.feed_mm_min),
                ),
                (
                    op.cut_height_mm.is_finite() && op.cut_height_mm > guard && op.cut_height_mm <= 1000.,
                    format!("cut_height_mm {} must be positive (the nozzle stays above the sheet)", op.cut_height_mm),
                ),
                (
                    program || (op.pierce_height_mm.is_none() && op.travel_height_mm.is_none() && op.plunge_mm_min.is_none()),
                    "pierce_height_mm, travel_height_mm and plunge_mm_min need height_mode=\"program\" (the controller sets them in fixed mode)".into(),
                ),
                (
                    !program
                        || (pierce_h.is_finite()
                            && travel_h.is_finite()
                            && op.cut_height_mm <= pierce_h
                            && pierce_h <= travel_h
                            && travel_h <= 1000.
                            && op.plunge_mm_min.is_some_and(|f| f.is_finite() && f > 0.)),
                    "program heights need cut_height_mm <= pierce_height_mm <= travel_height_mm and a positive plunge_mm_min".into(),
                ),
                (
                    // Numeric safety only: nonnegative and finite. The
                    // control's dwell range is its dialect's declaration
                    // (GCodeDialect.dwell_max_s), checked when the dwell is
                    // written.
                    op.pierce_delay_s.is_finite() && op.pierce_delay_s >= 0.,
                    format!(
                        "{}: pierce_delay_s {} must be a finite, nonnegative time in seconds",
                        op.id, op.pierce_delay_s
                    ),
                ),
                (
                    op.power_percent.is_finite() && op.power_percent > 0. && op.power_percent <= 100.,
                    format!("power_percent {} must be in (0, 100]", op.power_percent),
                ),
                (
                    lead_ok(&op.lead_in) && lead_ok(&op.lead_out) && op.overcut_mm.is_finite(),
                    "lead lengths and radii must not be negative".into(),
                ),
                (
                    op.compensation == Compensation::Computer
                        || (op.lead_in.length_mm > guard && op.lead_out.length_mm > guard),
                    "cutter compensation (wear or control) turns G41/G42 on over the straight lead-in and off over the straight lead-out: set both lead length_mm (a lead with a straight part: Lead(length_mm, radius_mm), Lead.line or Lead.line_arc / Lead.arc_line; Lead.arc has none)".into(),
                ),
                (
                    op.compensation == Compensation::Computer || !op.lead_out.is_dogleg(),
                    "cutter compensation (wear or control) does not allow a dogleg lead-out (Lead.line with angle_deg above 90): the lead-out turns back past the scrap normal while cancelling the offset; use an angle up to 90, Lead.arc_line or compensation=\"computer\"".into(),
                ),
                (
                    op.compensation != Compensation::Control
                        || (op.lead_in.radius_mm > guard && op.lead_out.radius_mm > guard),
                    "compensation=\"control\" turns the controller's offset on and off over straight leads that run tangent into the cut: set both lead radius_mm (where a controller ends its start-up at a corner differs between controllers; a Lead.line meets the cut at its angle, with no arc: use Lead(length_mm, radius_mm) or Lead.line_arc / Lead.arc_line)".into(),
                ),
                (
                    op.compensation != Compensation::Control || op.edge_starts.is_none(),
                    "compensation=\"control\" pierces on the written path, half a kerf beside the planned lead: edge_starts is not planned with it".into(),
                ),
                (
                    op.pierce_clearance_mm.is_none_or(|c| c.is_finite() && c >= 0.),
                    "pierce_clearance_mm must not be negative".into(),
                ),
                (
                    op.small_holes.is_none_or(|s| {
                        s.max_diameter_mm.is_none_or(|d| d.is_finite() && d > 0.)
                            && s.feed_percent.is_finite()
                            && s.feed_percent > 0.
                            && s.feed_percent <= 100.
                    }),
                    "small_holes needs a positive max_diameter_mm and feed_percent in (0, 100]".into(),
                ),
                (
                    op.crop.as_ref().is_none_or(|c| {
                        (2..=3).contains(&c.points_mm.len())
                            && c.points_mm.iter().flatten().all(|v| v.is_finite() && v.abs() <= 1e6)
                            && c.points_mm.windows(2).all(|w| {
                                (w[0][0] - w[1][0]).hypot(w[0][1] - w[1][1]) > kerf
                            })
                    }),
                    "crop needs two points (a straight cut) or three (an L), each more than a kerf from the next".into(),
                ),
                (
                    op.micro_joints.is_none_or(|j| {
                        j.width_mm.is_finite()
                            && j.width_mm > 0.
                            && j.count.is_some() != j.spacing_mm.is_some()
                            && j.count.is_none_or(|n| (1..=1000).contains(&n))
                            && j.spacing_mm.is_none_or(|s| s.is_finite() && s > 0.)
                    }),
                    "micro_joints need a positive width_mm and either a count (1..1000) or a spacing_mm".into(),
                ),
                (
                    op.micro_joints.is_none() || op.compensation == Compensation::Computer,
                    "micro-joints turn the beam off and on inside the loop, which cutter compensation does not allow".into(),
                ),
                (
                    op.common_line.is_none_or(|c| c.min_length_mm.is_finite() && c.min_length_mm > 0.),
                    "common_line min_length_mm must be positive".into(),
                ),
                (
                    op.common_line.is_none() || op.compensation == Compensation::Computer,
                    "a common line has a part on both sides, so the controller cannot trim its kerf: common_line needs compensation=\"computer\"".into(),
                ),
                (
                    op.common_line.is_none() || op.micro_joints.is_none(),
                    "common_line with micro_joints is not supported: use one of them".into(),
                ),
                ((1..=9).contains(&op.work_offset), format!("work_offset {} must be 1..9", op.work_offset)),
                (
                    op.tool_number > 0 && op.length_register > 0,
                    "tool_number and length_register must be positive".into(),
                ),
                (
                    initial.iter().all(|n| n.is_finite() && n.abs() <= 1e6) && first_id > 0,
                    "start position must be finite".into(),
                ),
            ],
        )?;
        for (which, lead) in [("lead_in", &op.lead_in), ("lead_out", &op.lead_out)] {
            lead.validate(which)
                .map_err(|e| format!("thermal cut {}: {e}", op.id))?;
        }
        let z_cut = top + op.cut_height_mm;
        let (z_pierce, z_travel) = if program {
            (top + pierce_h, top + travel_h)
        } else {
            (z_cut, z_cut)
        };
        let options = ConstructionOptions {
            tolerance_mm: op.tolerance_mm,
        };
        let source = op.parts.prepare(options)?;
        let error = source.summary().boundary_error_mm;
        let margin = op.boundary_tolerance_mm / 2.;
        if 2. * error + margin + guard > op.boundary_tolerance_mm {
            // The budget: twice the source error, half the tolerance as the
            // kerf margin and the planning guard (16 x tolerance_mm) must fit
            // in boundary_tolerance_mm (#489: name the values and the change).
            let needed = 2. * (2. * error + guard);
            let raise = if needed <= 0.1 {
                format!(
                    "raise boundary_tolerance_mm to at least {needed:.4} (it may be at most 0.1, and tolerance_mm at most a 64th of it), or "
                )
            } else {
                String::new()
            };
            return Err(format!(
                "thermal cut {}: the parts' boundary error {error:.4} mm (how far the drawn boundary may be from the true one: the CAD export's max_error_mm, or the largest gap a DXF join_tolerance_mm closed) needs a boundary_tolerance_mm of at least {needed:.4} mm (twice the error twice, the kerf margin of half the tolerance and 16 x tolerance_mm), and it is {} mm: {raise}give the parts with a smaller error (export with a smaller max_error_mm, close the drawing's gaps)",
                op.id, op.boundary_tolerance_mm
            ));
        }
        let offset = kerf / 2. + error + margin;
        let definition = source.definition().clone();
        // Common lines: parts whose kerf paths coincide are offset one by
        // one (the offset of the whole region cannot represent paths that
        // touch). Without any, the region is offset as a whole as always.
        let split = match op.common_line {
            Some(_) => Some(common_line::part_profiles(
                &definition,
                offset,
                options,
                cancel,
            )?)
            .filter(|p| common_line::any(p, op.tolerance_mm)),
            None => None,
        };
        let shared = split.is_some();
        let prepared = match split {
            Some(p) => p,
            None => crate::profiles::offset_profiles(
                &source,
                offset,
                Boundaries::All,
                false,
                options,
                cancel,
            )
            .map_err(|e| match op.common_line {
                Some(_) => format!(
                    "{e} (common_line: no two parts are exactly {} mm apart, twice the applied offset, along a complete straight edge of both)",
                    2. * offset
                ),
                None => e,
            })?,
        };
        // Nesting depth: how many holes of other parts contain each part.
        let holes: Vec<(usize, crate::planar::PreparedRegion)> = definition
            .components
            .iter()
            .enumerate()
            .flat_map(|(i, c)| c.holes.iter().map(move |h| (i, h)))
            .map(|(i, h)| {
                PlanarRegion {
                    version: 1,
                    units: "mm".into(),
                    source: serde_json::Value::Null,
                    name: "hole".into(),
                    components: vec![Component {
                        outer: h.clone(),
                        holes: vec![],
                    }],
                    boundary_error_mm: definition.boundary_error_mm,
                }
                .prepare(options)
                .map(|r| (i, r))
            })
            .collect::<Result<_, _>>()?;
        let depth = definition
            .components
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let v = c.outer.vertices[0];
                let mut d = 0;
                for (owner, hole) in &holes {
                    if *owner != i
                        && hole.query([v[0], v[1]])?.signed_clearance_mm.unwrap_or(-1.) > 0.
                    {
                        d += 1;
                    }
                }
                Ok(d)
            })
            .collect::<Result<Vec<usize>, String>>()?;
        // Loops: the part on the right of travel unless reversed.
        struct Loop {
            strokes: Vec<Stroke>,
            part: usize,
            hole: Option<usize>,
            length: f64,
            /// compensation="control": the corners the controller joins.
            joins: Vec<control::Join>,
        }
        // A loop in refusals: "part 3 hole 2", "part 3 outline".
        let loop_name = |lp: &Loop| {
            format!(
                "part {} {}",
                lp.part,
                lp.hole.map_or("outline".into(), |h| format!("hole {h}"))
            )
        };
        let mut loops = vec![];
        for p in prepared.loops {
            let mut strokes = p.strokes;
            let mut area = 0.;
            for s in &strokes {
                let c = s.curve(0.);
                let mid = c.prepare(op.tolerance_mm)?.position(0.5)?;
                for (a, b) in [(c.start(), mid), (mid, c.end())] {
                    area += a[0] * b[1] - b[0] * a[1];
                }
            }
            // Counter-clockwise (area > 0) puts the inside on the left: the
            // part is inside an outline, outside a hole loop.
            let part_left = (area > 0.) == p.hole.is_none();
            if part_left != op.reverse {
                strokes = strokes.into_iter().rev().map(Stroke::reversed).collect();
            }
            let length = strokes.iter().map(crate::profiles::stroke_length).sum();
            loops.push(Loop {
                strokes,
                part: p.component,
                hole: p.hole,
                length,
                joins: vec![],
            });
        }
        if loops.is_empty() {
            return Err("thermal cut has no part loops".into());
        }
        // Every loop reaches its whole boundary (#487): a notch or slot
        // narrower than the kerf keeps the offset loop and its topology, but
        // the loop runs across its mouth and leaves it uncut. Measured on
        // the boundary itself, against the loop's path; the kerf's own
        // rounding of inside corners is expected (see `reach.rs`).
        for lp in &loops {
            if cancel.is_cancelled() {
                return Err("thermal cut planning cancelled".into());
            }
            let component = &definition.components[lp.part];
            let boundary = Stroke::from_boundary(match lp.hole {
                Some(h) => &component.holes[h],
                None => &component.outer,
            });
            if let Some(u) = reach::unreached(
                &boundary,
                lp.hole.is_some(),
                &lp.strokes,
                offset,
                op.boundary_tolerance_mm,
                (kerf / 8.).max(guard),
            ) {
                return Err(format!(
                    "thermal cut {}: {}: the {kerf} mm kerf cannot reach {:.3} mm of it near ({:.3}, {:.3}), where {:.3} mm of material would be left: a notch, slot or gap narrower than the kerf (its opening is {:.3} mm), which the kerf path crosses instead of entering. Widen it in the drawing to at least {:.3} mm (the kerf and twice boundary_tolerance_mm), leave it out of the drawing, or cut with a narrower kerf",
                    op.id,
                    loop_name(lp),
                    u.length_mm,
                    u.at[0],
                    u.at[1],
                    u.left_mm,
                    u.opening_mm,
                    kerf + 2. * op.boundary_tolerance_mm,
                ));
            }
        }
        // Every loop's cut lies on the sheet with its kerf (#517), as its
        // pierce and leads do (#485, `thermal/sheet.rs`): an edge of a part
        // drawn on the sheet's edge has its kerf path half a kerf beyond it,
        // so the whole kerf runs off the plate with the beam on (a plasma
        // arc loses its transfer there, a laser cuts the table). Refused
        // before any move, naming the loop, the point furthest out, the
        // edge and how far to move the part in.
        let sheet_rim = sheet::Sheet::new(spec, kerf, op.tolerance_mm);
        for lp in &loops {
            let mut worst: Option<sheet::Off> = None;
            for s in &lp.strokes {
                if let Err(off) = sheet_rim.curve(&s.curve(0.))
                    && worst.as_ref().is_none_or(|w| off.by_mm > w.by_mm)
                {
                    worst = Some(off);
                }
            }
            if let Some(off) = worst {
                return Err(format!(
                    "thermal cut {}: {}: {}",
                    op.id,
                    loop_name(lp),
                    off.refusal_with(
                        "cut",
                        &format!(
                            "the kerf path runs half a kerf outside the part, so an edge drawn on the sheet's edge is cut with its kerf off the plate. Move the part at least {:.3} mm in from that edge, so the whole kerf lands on the plate, or use a larger sheet",
                            off.by_mm
                        )
                    )
                ));
            }
        }
        // Common lines: each group of parts joined by them gets one
        // outline, and each shared edge one open cut.
        let mut common = common_line::Plan::default();
        if let Some(c) = op.common_line.filter(|_| shared) {
            let rings = loops
                .into_iter()
                .map(|l| (l.part, l.hole, l.strokes))
                .collect();
            // Every part's own boundary, for the proof that no kerf path
            // runs inside another part's allowance.
            let boundaries: Vec<(usize, Vec<Stroke>)> = definition
                .components
                .iter()
                .enumerate()
                .flat_map(|(i, c)| {
                    std::iter::once(&c.outer)
                        .chain(&c.holes)
                        .map(move |b| (i, Stroke::from_boundary(b)))
                })
                .collect();
            let (rings, plan) = common_line::plan(
                rings,
                c,
                kerf,
                offset,
                op.tolerance_mm,
                op.reverse,
                &boundaries,
            )?;
            loops = rings
                .into_iter()
                .map(|(part, hole, strokes)| Loop {
                    length: strokes.iter().map(crate::profiles::stroke_length).sum(),
                    strokes,
                    part,
                    hole,
                    joins: vec![],
                })
                .collect();
            common = plan;
        }
        // Bridges: the outlines of the parts they join become one loop each.
        let mut bridge_groups: Vec<Vec<usize>> = vec![];
        let mut bridge_reports: Vec<BridgeReport> = vec![];
        if let Some(b) = op.bridges.as_ref().filter(|_| op.common_line.is_none()) {
            let (outlines, holes): (Vec<Loop>, Vec<Loop>) =
                loops.into_iter().partition(|l| l.hole.is_none());
            let planned = bridges::plan(
                outlines
                    .into_iter()
                    .map(|l| bridges::Outline {
                        part: l.part,
                        depth: depth[l.part],
                        strokes: l.strokes,
                    })
                    .collect(),
                b,
                kerf,
                offset,
                !op.reverse,
                guard,
            );
            loops = holes;
            loops.extend(planned.outlines.into_iter().map(|o| Loop {
                length: o.strokes.iter().map(crate::profiles::stroke_length).sum(),
                strokes: o.strokes,
                part: o.part,
                hole: None,
                joins: vec![],
            }));
            bridge_groups = planned.groups;
            bridge_reports = planned.bridges;
        }
        // compensation="control": each loop as the controller cuts it from
        // its part side (see `thermal/control.rs`).
        if op.compensation == Compensation::Control {
            let scrap = if op.reverse { -1. } else { 1. };
            for l in &mut loops {
                let (strokes, joins) = control::beam_path(
                    &l.strokes,
                    scrap,
                    kerf / 2.,
                    offset,
                    guard,
                    op.tolerance_mm,
                )
                .map_err(|e| {
                    format!(
                        "thermal cut {}: part {} {}: {e}",
                        op.id,
                        l.part,
                        l.hole.map_or("outline".into(), |h| format!("hole {h}"))
                    )
                })?;
                l.length = strokes.iter().map(crate::profiles::stroke_length).sum();
                l.strokes = strokes;
                l.joins = joins;
            }
        }
        let mut common_diagnostics = std::mem::take(&mut common.diagnostics);
        // The parts cut as one group with `part`: joined by bridges, or by
        // common lines.
        let members_of = |part: usize| -> Vec<usize> {
            bridge_groups
                .iter()
                .find(|g| g.contains(&part))
                .cloned()
                .unwrap_or_else(|| common.members(part))
        };
        // Order: deepest parts first; within a part its holes, then its
        // outline; parts of equal depth as `part_order` says.
        if let PartOrder::Spread { min_distance_mm } = op.part_order
            && !(min_distance_mm.is_finite() && min_distance_mm > 0. && min_distance_mm <= 1e6)
        {
            return Err(format!(
                "thermal cut part_order spread: min_distance_mm {min_distance_mm} must be positive (how far apart the starts of two parts cut one after the other should be)"
            ));
        }
        if op.lead_placement.is_some() && op.common_line.is_some() {
            return Err("thermal cut: lead_placement is not planned together with common_line (a common line's leads are placed by the shared cut); use one of them".into());
        }
        if let Some(c) = &op.corner_loops {
            c.validate()
                .map_err(|e| format!("thermal cut {}: {e}", op.id))?;
            if op.common_line.is_some() {
                return Err(format!(
                    "thermal cut {}: corner_loops is not planned together with common_line (a shared edge has a part on both sides of its corners); use one of them",
                    op.id
                ));
            }
            if op.compensation != Compensation::Computer {
                return Err(format!(
                    "thermal cut {}: corner_loops is not planned together with wear compensation or control compensation (a controller's cutter compensation is not proven along a path that crosses itself); use compensation=\"computer\"",
                    op.id
                ));
            }
        }
        if let Some(c) = &op.corner_slowdown {
            c.validate()
                .map_err(|e| format!("thermal cut {}: {e}", op.id))?;
            if op.common_line.is_some() {
                return Err(format!(
                    "thermal cut {}: corner_slowdown is not planned together with common_line; use one of them",
                    op.id
                ));
            }
        }
        if let Some(b) = &op.bridges {
            b.validate()
                .map_err(|e| format!("thermal cut {}: {e}", op.id))?;
            if op.common_line.is_some() {
                return Err(format!(
                    "thermal cut {}: bridges are not planned together with common_line (parts on a common line already share an edge); use one of them",
                    op.id
                ));
            }
        }
        if let Some(k) = &op.skeleton {
            k.validate()
                .map_err(|e| format!("thermal cut {}: {e}", op.id))?;
        }
        if let Some(e) = &op.edge_starts {
            if !(e.run_on_mm.is_finite()
                && (0. ..=1e3).contains(&e.run_on_mm)
                && e.max_lead_mm.is_finite()
                && e.max_lead_mm > 0.
                && e.max_lead_mm <= 1e4)
            {
                return Err(format!(
                    "thermal cut {}: edge_starts needs run_on_mm of zero or more (how far beyond the sheet's edge the beam stands when it fires) and a positive max_lead_mm (the longest lead from there to the loop)",
                    op.id
                ));
            }
            // Numeric safety only: nonnegative and finite. The control's dwell
            // range is its dialect's declaration (GCodeDialect.dwell_max_s),
            // checked when the dwell is written.
            if !(e.delay_s.is_finite() && e.delay_s >= 0.) {
                return Err(format!(
                    "thermal cut {}: edge_starts.delay_s {} must be a finite, nonnegative time in seconds",
                    op.id, e.delay_s
                ));
            }
        }
        if let Some(chain) = &op.chain {
            if !(chain.max_link_mm.is_finite()
                && chain.max_link_mm > 0.
                && chain.max_link_mm <= 1e6)
            {
                return Err(format!(
                    "thermal cut {}: chain max_link_mm {} must be positive (the longest cut through the scrap from one part to the next)",
                    op.id, chain.max_link_mm
                ));
            }
            if op.common_line.is_some() {
                return Err(format!(
                    "thermal cut {}: chain is not planned together with common_line (a common line's parts are already cut as one group); use one of them",
                    op.id
                ));
            }
        }
        if let Some(avoid) = &op.avoid_cut_parts {
            if !(avoid.clearance_mm.is_finite()
                && avoid.clearance_mm > 0.
                && avoid.clearance_mm <= 1e4)
            {
                return Err(format!(
                    "thermal cut avoid_cut_parts: clearance_mm {} must be positive (the distance rapids keep from parts already cut free, from the beam centre: include the torch body's radius)",
                    avoid.clearance_mm
                ));
            }
            if op.common_line.is_some() {
                return Err("thermal cut: avoid_cut_parts is not planned together with common_line (the travel to a common line's pierce is not routed); use one of them".into());
            }
        }
        let mut order = vec![];
        let mut part_sequence = vec![];
        let mut remaining: Vec<usize> = (0..definition.components.len()).collect();
        let mut at = [initial[0], initial[1]];
        while !remaining.is_empty() {
            let deepest = remaining.iter().map(|&i| depth[i]).max().unwrap();
            let candidates = remaining
                .iter()
                .enumerate()
                .filter(|(_, i)| depth[**i] == deepest)
                .map(|(k, &i)| {
                    let v = definition.components[i].outer.vertices[0];
                    (k, (v[0] - at[0]).hypot(v[1] - at[1]))
                });
            let (k, _) = match op.part_order {
                PartOrder::Nearest => candidates.min_by(|a, b| a.1.total_cmp(&b.1)),
                // `remaining` keeps the given order.
                PartOrder::Given => candidates.min_by_key(|c| c.0),
                PartOrder::Spread { min_distance_mm } => {
                    let all: Vec<(usize, f64)> = candidates.collect();
                    all.iter()
                        .copied()
                        .filter(|c| c.1 >= min_distance_mm || part_sequence.is_empty())
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .or_else(|| all.iter().copied().max_by(|a, b| a.1.total_cmp(&b.1)))
                }
            }
            .unwrap();
            let part = remaining.remove(k);
            part_sequence.push(part);
            // Parts joined by common lines are cut as one group.
            let members = members_of(part);
            remaining.retain(|p| !members.contains(p));
            let mut own: Vec<usize> = (0..loops.len())
                .filter(|&l| members.contains(&loops[l].part))
                .collect();
            // Holes nearest first, the outline last.
            let mut ordered = vec![];
            while let Some((k, _)) = own
                .iter()
                .enumerate()
                .filter(|(_, l)| loops[**l].hole.is_some())
                .map(|(k, &l)| {
                    let s = loops[l].strokes[0].a;
                    (k, (s[0] - at[0]).hypot(s[1] - at[1]))
                })
                .min_by(|a, b| a.1.total_cmp(&b.1))
            {
                let l = own.remove(k);
                at = loops[l].strokes[0].a;
                ordered.push(l);
            }
            // Common lines after the holes and before the outline (entries
            // past the loops).
            ordered.extend(common.cuts_of(part).into_iter().map(|c| loops.len() + c));
            ordered.extend(own);
            if let Some(&l) = ordered.last() {
                at = loops[l].strokes[0].a;
            }
            order.extend(ordered);
        }
        // Chain cutting: parts cut one after the other, equally deep, whose
        // outlines start within a link's length of each other form a group;
        // the group's holes are cut first, then its outlines one after the
        // other, so a link can join them. Every hole is still cut before its
        // own outline, and deeper parts before the parts round them.
        if let Some(chain) = &op.chain {
            let outline_of = |part: usize| {
                order
                    .iter()
                    .copied()
                    .find(|&l| loops[l].part == part && loops[l].hole.is_none())
            };
            let mut regrouped = Vec::with_capacity(order.len());
            let mut outlines: Vec<usize> = vec![];
            let mut previous: Option<usize> = None;
            for &part in &part_sequence {
                let near = previous.is_some_and(|before| {
                    depth[before] == depth[part]
                        && match (outline_of(before), outline_of(part)) {
                            (Some(a), Some(b)) => {
                                let (a, b) = (loops[a].strokes[0].a, loops[b].strokes[0].a);
                                (a[0] - b[0]).hypot(a[1] - b[1]) <= chain.max_link_mm
                            }
                            _ => false,
                        }
                });
                if !near {
                    regrouped.append(&mut outlines);
                }
                for &l in order.iter().filter(|&&l| loops[l].part == part) {
                    if loops[l].hole.is_some() {
                        regrouped.push(l);
                    } else {
                        outlines.push(l);
                    }
                }
                previous = Some(part);
            }
            regrouped.append(&mut outlines);
            order = regrouped;
        }
        // Proofs: the kerf (with the boundary margin) never touches a part,
        // and each pierce crater stays clear of every part.
        let thickness = top - spec.min_mm[2];
        let z_check = spec.min_mm[2];
        // Checked part by part (only the parts a probe can reach).
        let scenes = verification::ComponentScenes::new(
            "thermal-parts",
            &op.id,
            "parts",
            &definition,
            [spec.min_mm[2], top],
            verification::Options {
                tolerance_mm: op.tolerance_mm,
                spatial_resolution_mm: (op.boundary_tolerance_mm / 16.).max(op.tolerance_mm),
                ..Default::default()
            },
        )?;
        let kerf_probe = probe_tool(kerf, thickness + 1.).prepare()?;
        let pierce_clearance = op.pierce_clearance_mm.unwrap_or(kerf);
        let crater_probe = probe_tool(kerf + 2. * pierce_clearance, thickness + 1.).prepare()?;
        // The sheet the pierces and leads must lie on (#485).
        let sheet = sheet::Sheet::new(spec, kerf, op.tolerance_mm);
        let probe = |tool: &crate::tool::PreparedAssembly,
                     curve: Curve,
                     what: &str|
         -> Result<(), String> {
            let motion = Motion {
                id: first_id,
                operation: op.id.clone(),
                tool: "kerf-probe".into(),
                curve,
                kind: MoveKind::Cut,
                feed_mm_min: Some(op.feed_mm_min),
            };
            let checked = scenes.verify_motion(tool, &motion, cancel)?;
            if let Some(check) = &checked.unclear {
                return Err(kerf_refusal(what, &motion, check, checked.component));
            }
            Ok(())
        };
        let at_z = |p: [f64; 2], z: f64| [p[0], p[1], z];
        let mut steps = std::collections::VecDeque::new();
        let mut pos = initial;
        let mut report_order = vec![];
        let mut small = 0;
        let mut micro_joints = 0;
        let mut cut_length = 0.;
        let mut diagnostics = prepared.diagnostics;
        diagnostics.append(&mut common_diagnostics);
        if op.common_line.is_some() && !shared {
            diagnostics.push(
                "common_line: no two parts are exactly one kerf path apart; nothing is shared"
                    .into(),
            );
        }
        let power = op.power_percent;
        let line = |a: Vec3, b: Vec3| Curve::Line { start: a, end: b };
        let push_move = |steps: &mut std::collections::VecDeque<Step>,
                         end: Vec3,
                         pos: &mut Vec3,
                         kind,
                         feed| {
            if *pos != end {
                steps.push_back(Step::Move(line(*pos, end), kind, feed));
                *pos = end;
            }
        };
        if !program && pos[2] != z_cut {
            push_move(
                &mut steps,
                [pos[0], pos[1], z_cut],
                &mut pos,
                MoveKind::Rapid,
                None,
            );
        }
        let mut common_lines: Vec<CommonLineReport> = vec![];
        // Pieces cut free so far, the piece the last loop freed, and per
        // completed loop the piece it freed (for the check of the rapids).
        let mut freed = tip_up::Freed::default();
        let mut leaving: Option<usize> = None;
        let mut freed_by_loop: Vec<Option<usize>> = vec![];
        let mut rerouted = 0;
        let mut leads_moved = 0;
        let (mut corner_loops, mut corner_slowdowns) = (0, 0);
        let lead_rules = op
            .lead_placement
            .as_ref()
            .map(|placement| lead_placement::Prepared::new(placement, offset, guard))
            .transpose()
            .map_err(|e| format!("thermal cut {}: {e}", op.id))?;
        // What each pierce cuts, for the refusals of the kerf checks.
        let mut pierced = vec![];
        // Chain cutting: the beam was left on at the end of the last outline,
        // for a link to this one.
        let mut pending_link = false;
        let (mut chain_links, mut chain_length) = (0usize, 0.);
        // Edge starts: how many, and the straight kerfs cut so far (centre
        // lines), which a later loop may start over.
        let mut edge_starts = 0usize;
        let mut stopped_short = vec![];
        let mut cut_kerfs: Vec<([f64; 2], [f64; 2])> = vec![];
        for (index, &l) in order.iter().enumerate() {
            if l >= loops.len() {
                let [a, b] = common.cut(l - loops.len()).parts;
                pierced.push(format!("the common line between parts {a} and {b}"));
                let emit = common_line::Emit {
                    probe: &probe,
                    kerf_probe: &kerf_probe,
                    crater_probe: &crater_probe,
                    sheet: &sheet,
                    lead_mm: op.lead_in.length_mm,
                    top,
                    z_check,
                    z_cut,
                    z_pierce,
                    z_travel,
                    program,
                    power_percent: power,
                    pierce_delay_s: op.pierce_delay_s,
                    plunge_mm_min: op.plunge_mm_min,
                    feed_mm_min: op.feed_mm_min,
                    height_control: op.height_control,
                };
                let (cut, line, length) = common.cut(l - loops.len()).steps(&emit, &mut pos)?;
                steps.extend(cut);
                common_lines.push(line);
                cut_length += length;
                continue;
            }
            let lp = &loops[l];
            report_order.push((lp.part, lp.hole));
            if lp.hole.is_none() {
                // A bridged group's one outline is every member's.
                report_order.extend(
                    bridge_groups
                        .iter()
                        .filter(|g| g.contains(&lp.part))
                        .flatten()
                        .filter(|&&p| p != lp.part)
                        .map(|&p| (p, None)),
                );
            }
            pierced.push(match lp.hole {
                Some(h) => format!("hole {h} of part {}", lp.part),
                None => match members_of(lp.part).as_slice() {
                    [_] => format!("the outline of part {}", lp.part),
                    group => format!("the outline of parts {group:?}"),
                },
            });
            let is_small = lp.hole.is_some()
                && op.small_holes.is_some_and(|s| {
                    lp.length / PI + kerf <= s.max_diameter_mm.unwrap_or(1.5 * thickness)
                });
            small += usize::from(is_small);
            let feed = if is_small {
                op.feed_mm_min * op.small_holes.unwrap().feed_percent / 100.
            } else {
                op.feed_mm_min
            };
            let thc =
                op.height_control && !(is_small && op.small_holes.unwrap().height_control_off);
            // Leads inside a hole stay well inside it.
            let limit = if lp.hole.is_some() {
                0.45 * lp.length / (2. * PI)
            } else {
                f64::INFINITY
            };
            let lead = |l: Lead| Lead {
                length_mm: l.length_mm.min(limit),
                radius_mm: l.radius_mm.min(limit),
                ..l
            };
            let (mut lin, lout) = (lead(op.lead_in), lead(op.lead_out));
            if lin.length_mm < op.lead_in.length_mm || lin.radius_mm < op.lead_in.radius_mm {
                diagnostics.push(format!(
                    "part {} hole {:?}: leads shortened to fit the hole",
                    lp.part, lp.hole
                ));
            }
            let side = if op.reverse { -1. } else { 1. };
            // Scrap side: left of travel unless reversed.
            let scrap = |t: [f64; 2]| {
                let n = rot_left(t);
                [side * n[0], side * n[1]]
            };
            // compensation="control": the pierce and the lead-out's end are
            // where the written straight leads start and end, half a kerf to
            // the part side of the planned ones (the controller is off
            // there), so that the written leads run along the planned ones
            // and tangent into the cut. Elsewhere: the point itself.
            let control = op.compensation == Compensation::Control;
            let beside = |p: [f64; 2], d: [f64; 2]| {
                if control {
                    add(p, scrap(d), -kerf / 2.)
                } else {
                    p
                }
            };
            // Where the loop starts: its own start, unless the leads (or the
            // pierce) there are not clear of the parts. Then the middle of
            // its longest straight stroke whose leads are: a loop starting at a
            // corner (a straight-edged hole) sends the tangent lead back
            // past the corner, out of the scrap.
            let mut strokes = lp.strokes.clone();
            // An in-line lead-in at a corner of the kerf path comes in along
            // the next edge's extension: the loop starts where the corner's
            // arc ends (`thermal/leads.rs`).
            let settle = |strokes: &[Stroke], lin: &Lead| -> Option<Vec<Stroke>> {
                lin.in_line()
                    .then(|| leads::corner(strokes, offset, guard))
                    .flatten()
            };
            // An in-line lead-out after an in-line lead-in at a corner: the
            // corner's arc (the loop's last stroke) is not cut, the lead-out
            // runs on along the previous edge's extension and the two
            // straight kerfs cross beyond the corner. Each must run on half a
            // kerf past where they meet, so the corner is cut through.
            let skips = |strokes: &[Stroke], lin: &Lead| {
                lin.in_line() && lout.in_line() && leads::ends_at_corner(strokes, offset, guard)
            };
            let crossing = |round: &Stroke, lin: &Lead| -> Result<(), String> {
                if op.compensation != Compensation::Computer {
                    return Err("in-line leads at a corner cross each other beyond it, which cutter compensation (wear or control) is not proven over: start the loop on an edge, or use compensation=\"computer\"".into());
                }
                if op.overcut_mm != 0. {
                    return Err(format!(
                        "an in-line lead-out at a corner is itself the overrun, along the previous edge's extension: overcut_mm {} would cut on round the corner instead; set overcut_mm to 0, or start the loop on an edge",
                        op.overcut_mm
                    ));
                }
                let Some((x, from_start, from_end)) =
                    leads::crossing(round.a, round.tangent(false), round.b, round.tangent(true))
                else {
                    return Err("the edges at the corner the in-line leads start at are too near parallel for their extensions to cross".into());
                };
                if lin.length_mm < from_start + kerf / 2. || lout.length_mm < from_end + kerf / 2. {
                    return Err(format!(
                        "the in-line leads at the corner near ({:.3}, {:.3}) must each run half a kerf past where the two edges' kerf paths meet, {:.3} mm from the start along the lead-in and {:.3} mm from the end along the lead-out, so the corner is cut through: lengthen them to at least {:.3} and {:.3} mm",
                        x[0],
                        x[1],
                        from_start,
                        from_end,
                        from_start + kerf / 2.,
                        from_end + kerf / 2.
                    ));
                }
                Ok(())
            };
            let clear_with = |strokes: &[Stroke], lin: Lead, crater: bool| -> Result<(), String> {
                let settled = settle(strokes, &lin);
                let strokes = settled.as_deref().unwrap_or(strokes);
                let (start, t) = (strokes[0].a, strokes[0].tangent(false));
                let n = scrap(t);
                let lead = leads::lead_in(start, t, n, &lin);
                let (center, a) = (lead.center, lead.a);
                let pierce = beside(lead.pierce, lead.dir);
                let low = |p: [f64; 2]| at_z(p, z_check);
                // In-line leads at a corner: first that they cross.
                let skip = skips(strokes, &lin);
                if skip {
                    crossing(&strokes[strokes.len() - 1], &lin)?;
                }
                if crater {
                    probe(
                        &crater_probe,
                        line(at_z(pierce, top + 1.), low(pierce)),
                        "pierce point",
                    )?;
                }
                if lin.length_mm > 0. {
                    probe(&kerf_probe, line(low(pierce), low(a)), "lead")?;
                }
                if lin.radius_mm > 0. {
                    let arc = Curve::Arc {
                        start: low(a),
                        end: low(start),
                        center: low(center),
                        plane: Plane::Xy,
                        sweep_rad: side * lin.sweep_rad(),
                    };
                    probe(&kerf_probe, arc, "lead")?;
                }
                // The lead-out from the loop's close (without overcut): where
                // the corner's arc begins when it is not cut.
                let last = strokes[strokes.len() - 1];
                let (close, te) = if skip {
                    (last.a, last.tangent(false))
                } else {
                    (start, last.tangent(true))
                };
                let ne = scrap(te);
                let out = leads::lead_out(close, te, ne, &lout);
                let b = out.b;
                if lout.radius_mm > 0. {
                    let arc = Curve::Arc {
                        start: low(close),
                        end: low(b),
                        center: low(out.center),
                        plane: Plane::Xy,
                        sweep_rad: side * lout.sweep_rad(),
                    };
                    probe(&kerf_probe, arc, "lead")?;
                }
                if lout.length_mm > 0. {
                    probe(
                        &kerf_probe,
                        line(low(b), low(beside(out.q, out.dir))),
                        "lead",
                    )?;
                }
                Ok(())
            };
            // The pierce point and the leads on the sheet, with their kerf
            // (#485, `thermal/sheet.rs`); the lead-out where it leaves the
            // loop, after the overcut. `edge`: an edge start, whose straight
            // lead-in begins beyond the sheet's edge on purpose and fires
            // without a pierce.
            let on_sheet = |strokes: &[Stroke], lin: Lead, edge: bool| -> Result<(), String> {
                let settled = settle(strokes, &lin);
                let strokes = settled.as_deref().unwrap_or(strokes);
                let (start, t) = (strokes[0].a, strokes[0].tangent(false));
                let lead = leads::lead_in(start, t, scrap(t), &lin);
                let pierce = beside(lead.pierce, lead.dir);
                let flat = |p: [f64; 2]| at_z(p, z_cut);
                if !edge {
                    sheet.point(pierce).map_err(|o| o.refusal("pierce point"))?;
                    if lin.length_mm > 0. {
                        sheet
                            .curve(&line(flat(pierce), flat(lead.a)))
                            .map_err(|o| o.refusal("lead-in"))?;
                    }
                }
                if lin.radius_mm > 0. {
                    sheet
                        .curve(&Curve::Arc {
                            start: flat(lead.a),
                            end: flat(start),
                            center: flat(lead.center),
                            plane: Plane::Xy,
                            sweep_rad: side * lin.sweep_rad(),
                        })
                        .map_err(|o| o.refusal("lead-in"))?;
                }
                let (e, te) = if skips(strokes, &lin) {
                    let last = strokes[strokes.len() - 1];
                    (last.a, last.tangent(false))
                } else {
                    loop_end(strokes, op.overcut_mm, guard)
                };
                let out = leads::lead_out(e, te, scrap(te), &lout);
                if lout.radius_mm > 0. {
                    sheet
                        .curve(&Curve::Arc {
                            start: flat(e),
                            end: flat(out.b),
                            center: flat(out.center),
                            plane: Plane::Xy,
                            sweep_rad: side * lout.sweep_rad(),
                        })
                        .map_err(|o| o.refusal("lead-out"))?;
                }
                if lout.length_mm > 0. {
                    sheet
                        .curve(&line(flat(out.b), flat(beside(out.q, out.dir))))
                        .map_err(|o| o.refusal("lead-out"))?;
                }
                Ok(())
            };
            let clear_at = |strokes: &[Stroke]| {
                clear_with(strokes, lin, true).and_then(|()| on_sheet(strokes, lin, false))
            };
            // Chain cutting, the beam still on from the last outline: this
            // outline starts where a link reaches it, the shortest first.
            // Its possible starts are its stroke ends and the middles of
            // its straight strokes, less those on edges kept free of
            // leads; one is taken when its leads and pierce point are clear
            // as for any start and the link to its lead-in is no longer
            // than declared, clear of every part and off the pieces
            // already cut free. Otherwise the start is chosen as usual
            // (and the outline pierced unless the link to it is clear).
            // A declared start (a nest that kept room for the leads at that
            // place only): the loop starts there or the cut is refused.
            let declared = lead_rules
                .as_ref()
                .and_then(|rules| rules.declared(&strokes));
            if let Some((point, at)) = &declared {
                clear_at(at).map_err(|e| {
                    format!(
                        "thermal cut {}: part {} {}: the leads at the declared start ({:.3}, {:.3}) are not clear ({e}); the nest kept room for the leads planned with it (the same lead_in, lead_out, overcut and pierce clearance): cut with those, or nest again for this cut",
                        op.id,
                        lp.part,
                        lp.hole.map_or("outline".into(), |h| format!("hole {h}")),
                        point[0],
                        point[1]
                    )
                })?;
            }
            let mut chain_start = false;
            if declared.is_none()
                && pending_link
                && let Some(chain) = &op.chain
            {
                use lead_placement::Start;
                let from = [pos[0], pos[1]];
                let n = strokes.len();
                let lead_in_start = |r: &[Stroke]| {
                    let settled = settle(r, &lin);
                    let r = settled.as_deref().unwrap_or(r);
                    let (start, t) = (r[0].a, r[0].tangent(false));
                    let lead = leads::lead_in(start, t, scrap(t), &lin);
                    beside(lead.pierce, lead.dir)
                };
                let mut reachable: Vec<(f64, Vec<Stroke>)> = (0..n)
                    .map(Start::End)
                    .chain(
                        (0..n)
                            .filter(|&k| strokes[k].arc.is_none())
                            .map(Start::Middle),
                    )
                    .filter(|start| {
                        lead_rules
                            .as_ref()
                            .is_none_or(|rules| !rules.kept_off(start.point(&strokes)))
                    })
                    .map(|start| {
                        let r = start.rotate(&strokes);
                        let p = lead_in_start(&r);
                        ((p[0] - from[0]).hypot(p[1] - from[1]), r)
                    })
                    .filter(|(length, _)| *length <= chain.max_link_mm)
                    .collect();
                reachable.sort_by(|a, b| a.0.total_cmp(&b.0));
                for (length, r) in reachable.into_iter().take(16) {
                    let p = lead_in_start(&r);
                    if clear_at(&r).is_ok()
                        && op.avoid_cut_parts.as_ref().is_none_or(|avoid| {
                            freed
                                .blocked(freed.len(), from, p, avoid.clearance_mm, leaving)
                                .is_none()
                        })
                        && (length <= guard
                            || probe(
                                &kerf_probe,
                                line(at_z(from, z_check), at_z(p, z_check)),
                                "chain link",
                            )
                            .is_ok())
                    {
                        if lead_rules.is_some() {
                            leads_moved += usize::from(r[0].a != strokes[0].a);
                        }
                        strokes = r;
                        chain_start = true;
                        break;
                    }
                }
            }
            // Edge starts: of the loop's possible starts (the declared one
            // alone, where there is one), the one whose straight lead-in,
            // lengthened along its own line, soonest ends in open material:
            // beyond the sheet's edge by the run-on, or on the centre line
            // of a straight kerf cut earlier. Not while a chain link to
            // this outline is still open (the beam is on).
            let mut edge_lead: Option<(f64, Vec<Stroke>)> = None;
            if let Some(edge) = op
                .edge_starts
                .as_ref()
                .filter(|_| !pending_link && !chain_start)
            {
                use lead_placement::Start;
                let candidates: Vec<Vec<Stroke>> = match &declared {
                    Some((_, at)) => vec![at.clone()],
                    None => {
                        let n = strokes.len();
                        (0..n)
                            .map(Start::End)
                            .chain(
                                (0..n)
                                    .filter(|&k| strokes[k].arc.is_none())
                                    .map(Start::Middle),
                            )
                            .filter(|start| {
                                lead_rules
                                    .as_ref()
                                    .is_none_or(|rules| !rules.kept_off(start.point(&strokes)))
                            })
                            .map(|start| start.rotate(&strokes))
                            .collect()
                    }
                };
                let sheet = [
                    spec.min_mm[0],
                    spec.min_mm[1],
                    spec.max_mm[0],
                    spec.max_mm[1],
                ];
                for r in candidates {
                    let settled = settle(&r, &lin);
                    let at = settled.as_deref().unwrap_or(&r);
                    let (start, t) = (at[0].a, at[0].tangent(false));
                    // The straight part, from the arc's start outward.
                    let lead = leads::lead_in(start, t, scrap(t), &lin);
                    let normal = [-lead.dir[0], -lead.dir[1]];
                    let from = lead.a;
                    // Along the lead's line to the sheet's edge, and on by
                    // the run-on measured square to that edge.
                    let mut reach = f64::INFINITY;
                    for axis in 0..2 {
                        let d = normal[axis];
                        if d.abs() > 1e-12 {
                            let edge_at = if d > 0. { sheet[axis + 2] } else { sheet[axis] };
                            let l = ((edge_at - from[axis]) / d).max(0.) + edge.run_on_mm / d.abs();
                            reach = reach.min(l);
                        }
                    }
                    if edge.from_kerfs {
                        for &(p, q) in &cut_kerfs {
                            let (e, w) =
                                ([q[0] - p[0], q[1] - p[1]], [p[0] - from[0], p[1] - from[1]]);
                            let denominator = cross(normal, e);
                            let length = e[0].hypot(e[1]);
                            // Not along the kerf: across it.
                            if denominator.abs() <= 0.5 * length {
                                continue;
                            }
                            let l = cross(w, e) / denominator;
                            let u = cross(w, normal) / denominator;
                            // Inside the kerf's length, a kerf from its ends.
                            if l > kerf && u * length >= kerf && (1. - u) * length >= kerf {
                                reach = reach.min(l);
                            }
                        }
                    }
                    let edge_in = Lead {
                        length_mm: reach,
                        ..lin
                    };
                    if reach <= edge.max_lead_mm
                        && edge_lead
                            .as_ref()
                            .is_none_or(|(best, _)| reach < *best - guard)
                        && clear_with(&r, edge_in, false).is_ok()
                        && on_sheet(&r, edge_in, true).is_ok()
                    {
                        edge_lead = Some((reach, r));
                    }
                }
            }
            let edge_start = edge_lead.is_some();
            if let Some((reach, at)) = edge_lead {
                leads_moved += usize::from(lead_rules.is_some() && at[0].a != strokes[0].a);
                strokes = at;
                lin.length_mm = reach;
            } else if let Some((_, at)) = declared {
                leads_moved += usize::from(at[0].a != strokes[0].a);
                strokes = at;
            } else if chain_start {
                // Settled above.
            } else if let Some(rules) = &lead_rules {
                // The first start, in the preferred order, that is off the
                // kept-off edges and whose leads and pierce are clear; one
                // that is only off them is taken to the checks below (a
                // hole's centre pierce, or the refusal that names the lead).
                let candidates = rules.candidates(&strokes, 1e-6);
                let mut allowed = candidates
                    .iter()
                    .filter(|start| !rules.kept_off(start.point(&strokes)));
                let Some(first) = allowed.next() else {
                    return Err(format!(
                        "thermal cut {}: part {} {}: every place the loop could start is on an edge kept free of leads (lead_placement.keep_off); free part of an edge or reduce keep_off_distance_mm",
                        op.id,
                        lp.part,
                        lp.hole.map_or("outline".into(), |h| format!("hole {h}"))
                    ));
                };
                let mut chosen = first.rotate(&strokes);
                if clear_at(&chosen).is_err() {
                    // Clear of the parts but not on the sheet: say why the
                    // start that would have been taken was not.
                    let off_sheet = clear_with(&chosen, lin, true).is_ok();
                    for start in allowed {
                        let r = start.rotate(&strokes);
                        if clear_at(&r).is_ok() {
                            if off_sheet {
                                diagnostics.push(format!(
                                    "{}: the leads at the first start lead_placement allows are off the sheet; started at the next one, where they are on it",
                                    loop_name(lp)
                                ));
                            }
                            chosen = r;
                            break;
                        }
                    }
                }
                leads_moved += usize::from(chosen[0].a != strokes[0].a);
                strokes = chosen;
            } else if clear_at(&strokes).is_err() {
                // The loop's own start clear of the parts: it was moved for
                // the sheet (#485).
                let where_ = if clear_with(&strokes, lin, true).is_ok() {
                    "clear of the parts and on the sheet"
                } else {
                    "clear of the parts"
                };
                // Straight strokes only: a hole bounded by arcs keeps the
                // center pierce below (small round holes).
                let mut by_length: Vec<usize> = (0..strokes.len())
                    .filter(|&k| strokes[k].arc.is_none())
                    .collect();
                by_length.sort_by(|&i, &j| {
                    crate::profiles::stroke_length(&strokes[j])
                        .total_cmp(&crate::profiles::stroke_length(&strokes[i]))
                        .then(i.cmp(&j))
                });
                let rotated = |k: usize| {
                    let s = strokes[k];
                    let mid = crate::profiles::stroke_point(&s, 0.5);
                    let half = |sweep: f64| sweep / 2.;
                    let mut r = vec![Stroke {
                        a: mid,
                        b: s.b,
                        arc: s.arc.map(|(c, w)| (c, half(w))),
                    }];
                    r.extend_from_slice(&strokes[k + 1..]);
                    r.extend_from_slice(&strokes[..k]);
                    r.push(Stroke {
                        a: s.a,
                        b: mid,
                        arc: s.arc.map(|(c, w)| (c, half(w))),
                    });
                    r
                };
                // An in-line lead-in belongs at a corner (on an edge its
                // pierce is on the kerf path): the loop's corners first.
                let n = strokes.len();
                let at_corner = if lin.in_line() {
                    (0..n)
                        .map(|k| lead_placement::Start::End(k).rotate(&strokes))
                        .filter(|r| leads::corner(r, offset, guard).is_some())
                        .take(16)
                        .find(|r| clear_at(r).is_ok())
                } else {
                    None
                };
                let found = at_corner.as_ref().map_or_else(
                    || {
                        by_length
                            .iter()
                            .take(16)
                            .map(|&k| rotated(k))
                            .find(|r| clear_at(r).is_ok())
                    },
                    |_| None,
                );
                let fallback = (found.is_none() && at_corner.is_none() && lp.hole.is_some())
                    .then(|| by_length.first().map(|&k| rotated(k)))
                    .flatten();
                if let Some(r) = at_corner {
                    strokes = r;
                    diagnostics.push(format!(
                        "part {} hole {:?}: in-line leads moved from the loop's start to a corner, where they are {where_}",
                        lp.part, lp.hole
                    ));
                } else if let Some(r) = found {
                    strokes = r;
                    diagnostics.push(format!(
                        "part {} hole {:?}: leads moved from the loop's start to the middle of an edge, where they are {where_}",
                        lp.part, lp.hole
                    ));
                } else if let Some(r) = fallback {
                    // No edge middle clears the leads: pierce at the hole's
                    // center below, from the middle of its longest edge.
                    strokes = r;
                }
            }
            if let Some(at) = settle(&strokes, &lin) {
                strokes = at;
            }
            // Corner loops, once the start is settled (the corner the loop
            // starts at keeps its leads instead).
            let mut in_loop = vec![false; strokes.len()];
            if let Some(c) = &op.corner_loops {
                let (with, flags, count) = corners::with_loops(&strokes, c, offset, side, guard);
                (strokes, in_loop) = (with, flags);
                corner_loops += count;
            }
            // In-line leads at a corner: the corner's arc, last, is not cut.
            let mut loop_length = lp.length;
            if skips(&strokes, &lin) {
                let round = strokes[strokes.len() - 1];
                crossing(&round, &lin).map_err(|e| {
                    format!(
                        "thermal cut {}: part {} {}: {e}",
                        op.id,
                        lp.part,
                        lp.hole.map_or("outline".into(), |h| format!("hole {h}"))
                    )
                })?;
                strokes.pop();
                in_loop.pop();
                loop_length -= crate::profiles::stroke_length(&round);
            }
            let s0 = strokes[0];
            let start = s0.a;
            let t = s0.tangent(false);
            let n = scrap(t);
            let geometry = |l: Lead| {
                let lead = leads::lead_in(start, t, n, &l);
                (lead.center, lead.a, beside(lead.pierce, lead.dir))
            };
            let crater = |p: [f64; 2]| line(at_z(p, top + 1.), at_z(p, z_check));
            let (mut center, mut a, mut pierce) = geometry(lin);
            // An edge start has no crater: there is nothing to pierce.
            let first = if edge_start {
                Ok(())
            } else {
                probe(&crater_probe, crater(pierce), "pierce point")
                    .and_then(|()| sheet.point(pierce).map_err(|o| o.refusal("pierce point")))
            };
            if let Err(error) = first {
                // In a hole: pierce at its center instead (Hypertherm's
                // small-hole practice), with a smaller arc if needed.
                let reach = lp.length / (2. * PI);
                // Only for the plain lead: a shape of its own is placed as
                // declared, or refused.
                if !lin.plain() && lp.hole.is_some() {
                    return Err(format!(
                        "thermal cut {}: part {} {}: {error}; this lead_in shape does not fit here (a hole too small for it): shorten it, or use Lead(length_mm, radius_mm), which pierces a small hole at its centre",
                        op.id,
                        lp.part,
                        lp.hole.map_or("outline".into(), |h| format!("hole {h}"))
                    ));
                }
                let fallback = lp.hole.and_then(|_| {
                    [0.45, 0.25, 0.1, 0.]
                        .into_iter()
                        .map(|k| {
                            let r = lin.radius_mm.min(k * reach);
                            Lead {
                                radius_mm: r,
                                length_mm: (reach - r).max(0.),
                                sweep_deg: None,
                                angle_deg: None,
                            }
                        })
                        .find(|l| {
                            let pierce = geometry(*l).2;
                            probe(&crater_probe, crater(pierce), "pierce point").is_ok()
                                && sheet.point(pierce).is_ok()
                        })
                });
                let Some(l) = fallback else {
                    return Err(format!("thermal cut {}: {}: {error}", op.id, loop_name(lp)));
                };
                diagnostics.push(format!(
                    "part {} hole {:?}: pierced at the hole center (lead {:.3} mm, arc radius {:.3} mm)",
                    lp.part, lp.hole, l.length_mm, l.radius_mm
                ));
                lin = l;
                (center, a, pierce) = geometry(l);
            }
            // Chain cutting: straight through the scrap from where the last
            // outline's lead-out ended to this lead-in's start, the beam
            // on, where that is short enough, its kerf is clear of every
            // part and it keeps off the pieces already cut free. Otherwise
            // the beam goes off and this outline is pierced.
            let mut linked = false;
            if std::mem::take(&mut pending_link) {
                let from = [pos[0], pos[1]];
                let length = (pierce[0] - from[0]).hypot(pierce[1] - from[1]);
                linked = op.chain.is_some_and(|chain| length <= chain.max_link_mm)
                    && op.avoid_cut_parts.as_ref().is_none_or(|avoid| {
                        freed
                            .blocked(freed.len(), from, pierce, avoid.clearance_mm, leaving)
                            .is_none()
                    })
                    && (length <= guard
                        || probe(
                            &kerf_probe,
                            line(at_z(from, z_check), at_z(pierce, z_check)),
                            "chain link",
                        )
                        .is_ok());
                if linked {
                    push_move(
                        &mut steps,
                        at_z(pierce, z_cut),
                        &mut pos,
                        MoveKind::Lead,
                        Some(op.feed_mm_min),
                    );
                    chain_links += 1;
                    chain_length += length;
                } else {
                    steps.push_back(Step::Event(Event::Beam { power_percent: 0. }));
                    if program {
                        push_move(
                            &mut steps,
                            [pos[0], pos[1], z_travel],
                            &mut pos,
                            MoveKind::Rapid,
                            None,
                        );
                    }
                }
            }
            if !linked {
                // Travel to the pierce point and pierce: round the pieces
                // already cut free where that is asked for.
                let detour = match &op.avoid_cut_parts {
                    Some(avoid) => freed
                        .route([pos[0], pos[1]], pierce, avoid.clearance_mm, leaving)
                        .map_err(|e| format!("thermal cut {}: {e}", op.id))?,
                    None => vec![],
                };
                rerouted += usize::from(!detour.is_empty());
                if program {
                    push_move(
                        &mut steps,
                        [pos[0], pos[1], z_travel.max(pos[2])],
                        &mut pos,
                        MoveKind::Rapid,
                        None,
                    );
                }
                for p in detour {
                    let z = pos[2];
                    push_move(&mut steps, at_z(p, z), &mut pos, MoveKind::Rapid, None);
                }
                if program {
                    push_move(
                        &mut steps,
                        at_z(pierce, pos[2]),
                        &mut pos,
                        MoveKind::Rapid,
                        None,
                    );
                    push_move(
                        &mut steps,
                        // An edge start fires at the cut height.
                        at_z(pierce, if edge_start { z_cut } else { z_pierce }),
                        &mut pos,
                        MoveKind::Rapid,
                        None,
                    );
                } else {
                    push_move(
                        &mut steps,
                        at_z(pierce, z_cut),
                        &mut pos,
                        MoveKind::Rapid,
                        None,
                    );
                }
                if edge_start {
                    edge_starts += 1;
                    steps.push_back(Step::Open(pierce));
                    steps.push_back(Step::Event(Event::BeamStart {
                        power_percent: power,
                    }));
                    let delay = op.edge_starts.map_or(0., |e| e.delay_s);
                    if delay > 0. {
                        steps.push_back(Step::Event(Event::Dwell { seconds: delay }));
                    }
                } else {
                    steps.push_back(Step::Event(Event::Beam {
                        power_percent: power,
                    }));
                    if op.pierce_delay_s > 0. {
                        steps.push_back(Step::Event(Event::Dwell {
                            seconds: op.pierce_delay_s,
                        }));
                    }
                    push_move(
                        &mut steps,
                        at_z(pierce, z_cut),
                        &mut pos,
                        MoveKind::Plunge,
                        op.plunge_mm_min,
                    );
                }
            }
            // Wear or control: the controller's offset goes to the scrap
            // side, the left of travel unless reversed (the part is on the
            // right).
            let wear = op.compensation != Compensation::Computer;
            let comp_side = if op.reverse {
                CompensationSide::Right
            } else {
                CompensationSide::Left
            };
            let amount = control.then_some(kerf / 2.);
            if control && (lin.radius_mm <= guard || lin.angle_deg.is_some()) {
                return Err(format!(
                    "thermal cut {}: part {} {}: the lead-in has no arc here (a hole too small for one): compensation=\"control\" needs the straight lead to run tangent into the cut; use compensation=\"computer\" or a larger hole",
                    op.id,
                    lp.part,
                    lp.hole.map_or("outline".into(), |h| format!("hole {h}"))
                ));
            }
            // The controller's corners: both joins clear of every part.
            for j in &lp.joins {
                for piece in &j.extensions {
                    probe(&kerf_probe, piece.curve(z_check), "corner join").map_err(|e| {
                        format!(
                            "the controller joins the edges at the corner near ({:.3}, {:.3}) at their intersection, {:.3} mm from the written corner (r / sin(theta/2)), and that is not clear of the parts: {e}; round the corner, give it room or use compensation=\"computer\"",
                            j.tip[0], j.tip[1], j.reach_mm
                        )
                    })?;
                }
                probe(&kerf_probe, j.arc_join.curve(z_check), "corner arc join").map_err(|e| {
                    format!(
                        "a controller joining the corner near ({:.3}, {:.3}) with an arc is not clear of the parts: {e}",
                        j.tip[0], j.tip[1]
                    )
                })?;
            }
            // Lead-in: straight, then the tangent arc onto the loop.
            let mut cuts: Vec<(Curve, MoveKind)> = vec![];
            // Per move of `cuts` (absent: none): part of a corner loop, and
            // cut at the corner feed.
            const LOOP: u8 = 1;
            const SLOW: u8 = 2;
            let mut tags: Vec<u8> = vec![];
            if lin.length_mm > 0. {
                cuts.push((line(at_z(pierce, z_cut), at_z(a, z_cut)), MoveKind::Lead));
            }
            if lin.radius_mm > 0. {
                for arc in lead_arcs(a, start, center, side * lin.sweep_rad(), z_cut, control) {
                    cuts.push((arc, MoveKind::Lead));
                }
            }
            let lead_in_moves = cuts.len();
            // A negative overcut stops that far before the loop closes.
            let mut short = (-op.overcut_mm).clamp(0., 0.5 * loop_length);
            let mut end = (start, t);
            let mut kept = strokes.len();
            while short > guard && kept > 0 {
                let s = &strokes[kept - 1];
                let length = crate::profiles::stroke_length(s);
                if length > short + guard {
                    break;
                }
                short -= length;
                kept -= 1;
            }
            for (k, s) in strokes[..kept].iter().enumerate() {
                if k + 1 == kept && short > guard {
                    let length = crate::profiles::stroke_length(s);
                    let f = 1. - short / length;
                    cuts.push((
                        crate::profiles::sub_curve(s, 0., f, z_cut, z_cut),
                        MoveKind::Cut,
                    ));
                    let e = crate::profiles::stroke_point(s, f);
                    end = (
                        e,
                        Stroke {
                            a: e,
                            b: s.b,
                            arc: s.arc,
                        }
                        .tangent(false),
                    );
                } else {
                    cuts.push((s.curve(z_cut), MoveKind::Cut));
                    end = (s.b, s.tangent(true));
                }
                tags.resize(cuts.len() - 1, 0);
                tags.push(if in_loop[k] { LOOP } else { 0 });
            }
            // A negative overcut turns the beam off before the kerf
            // crossing so that the slug drops as the arc ramps down
            // (Hypertherm, "Techniques to improve small hole cut quality on
            // carbon steel with a CNC plasma system", 2001, "Kerf crossing
            // point": "the plasma off command is issued before crossing the
            // kerf ... ideally the center slug should drop at the same
            // moment that the arc extinguishes"). It is bounded by the kerf
            // already cut at the loop's start: the beam stops where its kerf
            // still meets the lead-in's (or the start's), so the loop is cut
            // through by geometry alone (#487). Stopping further short leaves
            // material joining the part to the scrap: a tab, which this does
            // not make (micro_joints do, checked and reported).
            let stopped = (-op.overcut_mm).max(0.);
            if stopped > guard {
                let stop = end.0;
                let mut gap = (stop[0] - start[0]).hypot(stop[1] - start[1]);
                for (c, _) in &cuts[..lead_in_moves] {
                    let length = match *c {
                        Curve::Arc {
                            start,
                            center,
                            sweep_rad,
                            ..
                        } => (start[0] - center[0]).hypot(start[1] - center[1]) * sweep_rad.abs(),
                        _ => (c.end()[0] - c.start()[0]).hypot(c.end()[1] - c.start()[1]),
                    };
                    let n = (length / op.boundary_tolerance_mm).ceil().max(1.) as usize;
                    for i in 0..=n {
                        let p = point_at(c, i as f64 / n as f64);
                        gap = gap.min((p[0] - stop[0]).hypot(p[1] - stop[1]));
                    }
                }
                let bound = kerf - op.boundary_tolerance_mm;
                if stopped >= 0.5 * loop_length || gap > bound {
                    return Err(format!(
                        "thermal cut {}: part {} {}: overcut_mm {} stops the beam {stopped} mm before the loop closes, where its kerf is {gap:.3} mm from the kerf cut at the loop's start: it must stop within {bound:.3} mm of it (the {kerf} mm kerf less boundary_tolerance_mm) so the loop is cut through. A negative overcut turns the beam off just before the kerf crossing; it does not leave tabs: for parts held in the sheet use micro_joints, or set overcut_mm between -{:.3} and 0",
                        op.id,
                        lp.part,
                        lp.hole.map_or("outline".into(), |h| format!("hole {h}")),
                        op.overcut_mm,
                        // At most the bound along the loop always meets it.
                        bound,
                    ));
                }
                stopped_short.push(StoppedShort {
                    part: lp.part,
                    hole: lp.hole,
                    uncut_mm: stopped,
                });
            }
            // Overcut: on around the loop from its start.
            let mut left = op.overcut_mm.clamp(0., loop_length);
            for s in &strokes {
                if left <= guard {
                    break;
                }
                let length = crate::profiles::stroke_length(s);
                let f = (left / length).min(1.);
                cuts.push((
                    crate::profiles::sub_curve(s, 0., f, z_cut, z_cut),
                    MoveKind::Cut,
                ));
                let e = crate::profiles::stroke_point(s, f);
                let tangent = if f >= 1. {
                    s.tangent(true)
                } else {
                    let probe_s = Stroke {
                        a: e,
                        b: s.b,
                        arc: s.arc,
                    };
                    probe_s.tangent(false)
                };
                end = (e, tangent);
                left -= length * f;
            }
            let mut cut_moves = cuts.len();
            tags.resize(cut_moves, 0);
            // The corner feed: the loop's cut moves split where it begins
            // and ends. A small hole is cut at its own reduced feed.
            if let Some(slow) = op.corner_slowdown.as_ref().filter(|_| !is_small) {
                let curves: Vec<Curve> = cuts[lead_in_moves..]
                    .iter()
                    .map(|(c, _)| c.clone())
                    .collect();
                let (pieces, count) = corners::slow_down(
                    &curves,
                    &strokes,
                    &in_loop,
                    slow,
                    offset,
                    guard,
                    op.tolerance_mm,
                )?;
                corner_slowdowns += count;
                let old = tags.split_off(lead_in_moves);
                cuts.truncate(lead_in_moves);
                for piece in pieces {
                    cuts.push((piece.curve, MoveKind::Cut));
                    tags.push(old[piece.source] | if piece.slowed { SLOW } else { 0 });
                }
                cut_moves = cuts.len();
            }
            // Lead-out: the tangent arc, then straight into the scrap.
            let (e, te) = end;
            let ne = scrap(te);
            let out = leads::lead_out(e, te, ne, &lout);
            let (c_out, b) = (out.center, out.b);
            let q = beside(out.q, out.dir);
            // A dogleg lead-out turns back towards the lead-in: it may cross
            // the same loop's lead-in kerf, but not run along it, and must end
            // in uncut skeleton, off the lead-in's kerf and the pierce crater
            // (#486, `thermal/leads.rs`). Nothing else changes, so a cut
            // without a dogleg is planned as before.
            if lout.is_dogleg() {
                let own = leads::OwnLeadIn {
                    pierce: (!edge_start && !linked).then_some(pierce),
                    line: (lin.length_mm > 0.).then_some((pierce, a)),
                    arc: (lin.radius_mm > 0.).then_some((
                        a,
                        start,
                        center,
                        side * lin.sweep_rad() > 0.,
                    )),
                };
                if let Some(fault) = leads::dogleg_fault(
                    e,
                    &out,
                    &lout,
                    kerf,
                    kerf / 2. + pierce_clearance,
                    &own,
                    op.tolerance_mm,
                ) {
                    use leads::DoglegFault;
                    let found = match fault {
                        DoglegFault::Along {
                            from,
                            to,
                            inside_mm,
                            crossings,
                        } => format!(
                            "from ({:.3}, {:.3}) to ({:.3}, {:.3}) it runs {inside_mm:.3} mm inside the lead-in's kerf {}, over the open kerf instead of across it",
                            from[0],
                            from[1],
                            to[0],
                            to[1],
                            if crossings == 0 {
                                "without crossing it".to_string()
                            } else {
                                format!("crossing its centre line {crossings} times")
                            }
                        ),
                        DoglegFault::Long {
                            at,
                            inside_mm,
                            allowed_mm,
                            angle_deg,
                        } => format!(
                            "it crosses the lead-in at ({:.3}, {:.3}) at {angle_deg:.1} degrees but stays {inside_mm:.3} mm inside its kerf, more than the {allowed_mm:.3} mm the crossing takes",
                            at[0], at[1]
                        ),
                        DoglegFault::End {
                            what,
                            distance_mm,
                            needed_mm,
                        } => format!(
                            "its last kerf width ends {distance_mm:.3} mm from this loop's {what}, inside {} (it must end {needed_mm:.3} mm or more from it, in uncut skeleton)",
                            if what == "pierce point" {
                                "the pierce crater (half a kerf and pierce_clearance_mm)"
                            } else {
                                "the lead-in's kerf"
                            }
                        ),
                    };
                    return Err(format!(
                        "thermal cut {}: {}: the dogleg lead-out (Lead.line {} mm at {} degrees) from ({:.3}, {:.3}) to ({:.3}, {:.3}) runs back over the loop's own lead-in: {found}; a dogleg turns into the skeleton and ends there, crossing the lead-in's kerf at most once (Hypertherm, Thick metal cutting techniques, white paper 807850 r2, pp. 3-6): change the lead-out's angle_deg or length_mm, or the lead-in's angle so that the lead-out crosses it into the skeleton",
                        op.id,
                        loop_name(lp),
                        lout.length_mm,
                        lout.angle_deg.unwrap_or_default(),
                        e[0],
                        e[1],
                        out.q[0],
                        out.q[1],
                    ));
                }
            }
            if lout.radius_mm > 0. {
                for arc in lead_arcs(e, b, c_out, side * lout.sweep_rad(), z_cut, control) {
                    cuts.push((arc, MoveKind::Lead));
                }
            }
            if lout.length_mm > 0. {
                cuts.push((line(at_z(b, z_cut), at_z(q, z_cut)), MoveKind::Lead));
            }
            // Micro-joints: gaps along the loop, the beam off over each.
            let mut joints = 0;
            if let Some(j) = op.micro_joints.filter(|j| lp.hole.is_none() || j.holes) {
                let n = j.count.map_or_else(
                    || (loop_length / j.spacing_mm.unwrap()).round().max(1.) as usize,
                    |n| n as usize,
                );
                let half = (j.width_mm + kerf) / 2.;
                if loop_length / (2. * n as f64) <= half + guard {
                    return Err(format!(
                        "{n} micro-joints of width {} do not fit a loop {:.3} mm long",
                        j.width_mm, loop_length
                    ));
                }
                let gaps: Vec<(f64, f64)> = (0..n)
                    .map(|k| {
                        let c = (k as f64 + 0.5) * loop_length / n as f64;
                        (c - half, c + half)
                    })
                    .collect();
                let mut split = vec![];
                let mut split_tags = vec![];
                let mut along = 0.;
                let mut touched = vec![false; gaps.len()];
                for (k, (curve, kind)) in cuts.into_iter().enumerate() {
                    let tag = tags.get(k).copied().unwrap_or(0);
                    // A corner loop lies in the scrap: no joint there, and
                    // its length is not the outline's.
                    if kind != MoveKind::Cut || k >= cut_moves || tag & LOOP != 0 {
                        split.push((curve, kind));
                        split_tags.push(tag);
                        continue;
                    }
                    let length = curve.prepare(op.tolerance_mm)?.length_mm();
                    let (s0, s1) = (along, along + length);
                    along = s1;
                    let mut t = 0.;
                    for (gi, &(g0, g1)) in gaps.iter().enumerate() {
                        if g1 <= s0 || g0 >= s1 {
                            continue;
                        }
                        touched[gi] = true;
                        let a = ((g0 - s0) / length).clamp(0., 1.);
                        let b = ((g1 - s0) / length).clamp(0., 1.);
                        if a > t {
                            split.push((part_of(&curve, t, a), MoveKind::Cut));
                            split_tags.push(tag);
                        }
                        let from = point_at(&curve, a.max(t));
                        let to = point_at(&curve, b);
                        split.push((line(from, to), MoveKind::Rapid));
                        split_tags.push(0);
                        t = b;
                    }
                    if t < 1. {
                        split.push((
                            if t == 0. {
                                curve
                            } else {
                                part_of(&curve, t, 1.)
                            },
                            MoveKind::Cut,
                        ));
                        split_tags.push(tag);
                    }
                }
                joints = touched.iter().filter(|t| **t).count();
                cut_moves = split
                    .iter()
                    .enumerate()
                    .skip(lead_in_moves)
                    .find(|(_, (_, k))| *k == MoveKind::Lead)
                    .map_or(split.len(), |(i, _)| i);
                cuts = split;
                tags = split_tags;
            }
            // A loop's run-on continues the edge before it and its run-back
            // the edge after it: one line each, where the feed is the same.
            if in_loop.iter().any(|f| *f) {
                let mut joined: Vec<(Curve, MoveKind)> = Vec::with_capacity(cuts.len());
                let mut joined_tags: Vec<u8> = Vec::with_capacity(cuts.len());
                let mut removed_before_leads = 0;
                for (k, (curve, kind)) in cuts.into_iter().enumerate() {
                    let tag = tags.get(k).copied().unwrap_or(0);
                    if k > lead_in_moves
                        && k < cut_moves
                        && kind == MoveKind::Cut
                        && let Some((Curve::Line { start, end }, MoveKind::Cut)) = joined.last()
                        && let Curve::Line { start: s2, end: e2 } = &curve
                        && let Some(&last_tag) = joined_tags.last()
                        && (last_tag | tag) & LOOP != 0
                        && (last_tag ^ tag) & SLOW == 0
                        && end == s2
                    {
                        let (u, v) = (
                            [end[0] - start[0], end[1] - start[1]],
                            [e2[0] - s2[0], e2[1] - s2[1]],
                        );
                        let (lu, lv) = (u[0].hypot(u[1]), v[0].hypot(v[1]));
                        if lu > 0.
                            && lv > 0.
                            && (u[0] * v[1] - u[1] * v[0]).abs() <= 1e-12 * lu * lv
                            && u[0] * v[0] + u[1] * v[1] > 0.
                        {
                            let merged = Curve::Line {
                                start: *start,
                                end: *e2,
                            };
                            *joined.last_mut().unwrap() = (merged, MoveKind::Cut);
                            *joined_tags.last_mut().unwrap() = last_tag & tag;
                            removed_before_leads += 1;
                            continue;
                        }
                    }
                    joined.push((curve, kind));
                    joined_tags.push(tag);
                }
                cut_moves -= removed_before_leads;
                (cuts, tags) = (joined, joined_tags);
            }
            let hold = op
                .corner_slowdown
                .is_some_and(|slow| slow.height_control_off);
            let corner_feed = op
                .corner_slowdown
                .map_or(feed, |slow| feed * slow.feed_percent / 100.);
            // Whether height control is on, as the events so far leave it.
            let mut thc_on = false;
            for (k, (curve, kind)) in cuts.into_iter().enumerate() {
                let slowed = tags.get(k).copied().unwrap_or(0) & SLOW != 0;
                if kind == MoveKind::Rapid {
                    // Over a joint: beam off, across, fire again.
                    if thc_on {
                        steps.push_back(Step::Event(Event::HeightControl { on: false }));
                        thc_on = false;
                    }
                    steps.push_back(Step::Event(Event::Beam { power_percent: 0. }));
                    pos = curve.end();
                    steps.push_back(Step::Move(curve, MoveKind::Rapid, None));
                    steps.push_back(Step::Event(Event::Beam {
                        power_percent: power,
                    }));
                    if op.pierce_delay_s > 0. {
                        steps.push_back(Step::Event(Event::Dwell {
                            seconds: op.pierce_delay_s,
                        }));
                    }
                    continue;
                }
                let mut check = curve.clone();
                for p in match &mut check {
                    Curve::Line { start, end } => vec![start, end],
                    Curve::Arc {
                        start, end, center, ..
                    }
                    | Curve::Helix {
                        start, end, center, ..
                    } => {
                        vec![start, end, center]
                    }
                } {
                    p[2] = z_check;
                }
                probe(
                    &kerf_probe,
                    check,
                    if kind == MoveKind::Cut {
                        "kerf path"
                    } else if k < lead_in_moves {
                        "lead-in"
                    } else {
                        "lead-out"
                    },
                )
                .map_err(|e| {
                    let e = format!("thermal cut {}: {}: {e}", op.id, loop_name(lp));
                    if kind == MoveKind::Cut && op.corner_loops.is_some() {
                        format!(
                            "{e}. With corner_loops the loops need room beside the parts: nest for this cut (Nest.for_cut keeps it) or reduce overshoot_mm"
                        )
                    } else {
                        e
                    }
                })?;
                // Every lead on the sheet with its kerf (#485), but the
                // straight lead-in of an edge start, which begins beyond the
                // sheet's edge on purpose.
                if kind == MoveKind::Lead && !(edge_start && k == 0 && lin.length_mm > 0.) {
                    sheet.curve(&curve).map_err(|o| {
                        format!(
                            "thermal cut {}: {}: {}",
                            op.id,
                            loop_name(lp),
                            o.refusal(if k < lead_in_moves {
                                "lead-in"
                            } else {
                                "lead-out"
                            })
                        )
                    })?;
                }
                if wear && k == 0 {
                    steps.push_back(Step::Event(Event::CutterCompensation {
                        side: comp_side,
                        plane: crate::motion::Plane::Xy,
                        amount_mm: amount,
                    }));
                }
                // Height control: on over the loop's cut, off over the
                // leads and, where asked, over a corner's reduced feed.
                let wanted = thc && k >= lead_in_moves && k < cut_moves && !(slowed && hold);
                if wanted != thc_on {
                    steps.push_back(Step::Event(Event::HeightControl { on: wanted }));
                    thc_on = wanted;
                }
                if wear
                    && kind == MoveKind::Lead
                    && k >= cut_moves
                    && matches!(curve, Curve::Line { .. })
                {
                    steps.push_back(Step::Event(Event::CutterCompensation {
                        side: CompensationSide::Off,
                        plane: crate::motion::Plane::Xy,
                        amount_mm: None,
                    }));
                }
                if kind == MoveKind::Cut {
                    cut_length += curve.prepare(op.tolerance_mm)?.length_mm();
                }
                if let Curve::Line { start, end } = &curve {
                    cut_kerfs.push(([start[0], start[1]], [end[0], end[1]]));
                }
                pos = curve.end();
                steps.push_back(Step::Move(
                    curve,
                    kind,
                    Some(if slowed { corner_feed } else { feed }),
                ));
            }
            if thc_on {
                steps.push_back(Step::Event(Event::HeightControl { on: false }));
            }
            // Chain cutting: the next outline may be reached by a link, so
            // the beam stays on until that is decided at its start.
            pending_link = op.chain.is_some()
                && lp.hole.is_none()
                && order
                    .get(index + 1)
                    .is_some_and(|&next| next < loops.len() && loops[next].hole.is_none());
            if !pending_link {
                steps.push_back(Step::Event(Event::Beam { power_percent: 0. }));
            }
            steps.push_back(Step::Done);
            micro_joints += joints;
            // What this loop cut free: the hole's slug or the part, unless
            // micro-joints hold it.
            leaving = (op.avoid_cut_parts.is_some() && joints == 0).then(|| {
                let c = &definition.components[lp.part];
                match lp.hole {
                    Some(h) => freed.add(&c.holes[h]),
                    None => {
                        // A bridged group comes free as one: every member,
                        // the one the torch stands beside last (it is the
                        // piece the next rapid leaves).
                        let mut group = members_of(lp.part);
                        let beside = |part: usize| {
                            Stroke::from_boundary(&definition.components[part].outer)
                                .iter()
                                .map(|s| (s.a[0] - pos[0]).hypot(s.a[1] - pos[1]))
                                .fold(f64::INFINITY, f64::min)
                        };
                        group.sort_by(|a, b| beside(*b).total_cmp(&beside(*a)).then(a.cmp(b)));
                        let mut last = 0;
                        for part in group {
                            last = freed.add(&definition.components[part].outer);
                        }
                        last
                    }
                }
            });
            freed_by_loop.push(leaving);
            if program && !pending_link {
                push_move(
                    &mut steps,
                    [pos[0], pos[1], z_travel],
                    &mut pos,
                    MoveKind::Rapid,
                    None,
                );
            }
        }
        // The crop cut, last: every part is cut, so nothing it frees can be a
        // part. Its pierce crater and its kerf are proven clear of every
        // part as a lead's are.
        // The cuts made after every part: the skeleton cut-up, then the
        // crop cut. Each is pierced at its first point and follows its
        // points with no leads and no offset; its pierce crater and its
        // kerf are proven clear of every part.
        let mut crop_length_mm = None;
        let (mut skeleton_cuts, mut skeleton_length) = (0usize, 0.);
        let mut last_cuts: Vec<(Vec<[f64; 2]>, &str, bool)> = vec![];
        if let Some(rules) = &op.skeleton {
            let step = (kerf / 16.).clamp(0.02, 0.25);
            let reach = skeleton::Reach {
                // Samples that far apart both clear leave everything
                // between them clear by half a step less.
                cut: offset + rules.part_clearance_mm + step,
                pierce: offset + pierce_clearance + step,
                min_length: 2. * kerf,
                step,
            };
            let cuts = skeleton::plan(
                rules,
                &reach,
                |p| {
                    if cancel.is_cancelled() {
                        return Err("thermal cut planning cancelled".into());
                    }
                    // Over a hole there is no plate under the torch.
                    for (_, hole) in &holes {
                        if hole.query(p)?.signed_clearance_mm.unwrap_or(-1.) > -reach.cut {
                            return Ok(None);
                        }
                    }
                    let signed = source
                        .query(p)?
                        .signed_clearance_mm
                        .unwrap_or(-f64::INFINITY);
                    Ok((signed < 0.).then_some(-signed))
                },
                |p| {
                    // Every part is cut free by now: a pierce the torch cannot
                    // travel to is no pierce.
                    op.avoid_cut_parts.as_ref().is_none_or(|avoid| {
                        freed
                            .blocked(freed.len(), p, p, avoid.clearance_mm, None)
                            .is_none()
                    })
                },
            )
            .map_err(|e| format!("thermal cut {}: {e}", op.id))?;
            last_cuts.extend(
                cuts.into_iter()
                    .map(|c| (vec![c.from, c.to], "skeleton cut", false)),
            );
        }
        if let Some(crop) = &op.crop {
            last_cuts.push((crop.points_mm.clone(), "crop cut", op.height_control));
        }
        for (points, what, thc) in &last_cuts {
            let (what, thc) = (*what, *thc);
            let low = |p: [f64; 2]| at_z(p, z_check);
            probe(
                &crater_probe,
                line(at_z(points[0], top + 1.), low(points[0])),
                &format!("{what}'s pierce point"),
            )?;
            for w in points.windows(2) {
                probe(&kerf_probe, line(low(w[0]), low(w[1])), what)?;
            }
            let detour = match &op.avoid_cut_parts {
                Some(avoid) => freed
                    .route([pos[0], pos[1]], points[0], avoid.clearance_mm, leaving)
                    .map_err(|e| format!("thermal cut {}: {what}: {e}", op.id))?,
                None => vec![],
            };
            rerouted += usize::from(!detour.is_empty());
            if program {
                push_move(
                    &mut steps,
                    [pos[0], pos[1], z_travel.max(pos[2])],
                    &mut pos,
                    MoveKind::Rapid,
                    None,
                );
            }
            for p in detour {
                let z = pos[2];
                push_move(&mut steps, at_z(p, z), &mut pos, MoveKind::Rapid, None);
            }
            if program {
                let z = pos[2];
                push_move(
                    &mut steps,
                    at_z(points[0], z),
                    &mut pos,
                    MoveKind::Rapid,
                    None,
                );
                push_move(
                    &mut steps,
                    at_z(points[0], z_pierce),
                    &mut pos,
                    MoveKind::Rapid,
                    None,
                );
            } else {
                push_move(
                    &mut steps,
                    at_z(points[0], z_cut),
                    &mut pos,
                    MoveKind::Rapid,
                    None,
                );
            }
            steps.push_back(Step::Event(Event::Beam {
                power_percent: power,
            }));
            if op.pierce_delay_s > 0. {
                steps.push_back(Step::Event(Event::Dwell {
                    seconds: op.pierce_delay_s,
                }));
            }
            push_move(
                &mut steps,
                at_z(points[0], z_cut),
                &mut pos,
                MoveKind::Plunge,
                op.plunge_mm_min,
            );
            if thc {
                steps.push_back(Step::Event(Event::HeightControl { on: true }));
            }
            let mut length = 0.;
            for w in points.windows(2) {
                length += (w[0][0] - w[1][0]).hypot(w[0][1] - w[1][1]);
                push_move(
                    &mut steps,
                    at_z(w[1], z_cut),
                    &mut pos,
                    MoveKind::Cut,
                    Some(op.feed_mm_min),
                );
            }
            if thc {
                steps.push_back(Step::Event(Event::HeightControl { on: false }));
            }
            steps.push_back(Step::Event(Event::Beam { power_percent: 0. }));
            if program {
                push_move(
                    &mut steps,
                    [pos[0], pos[1], z_travel],
                    &mut pos,
                    MoveKind::Rapid,
                    None,
                );
            }
            cut_length += length;
            if what == "crop cut" {
                crop_length_mm = Some(length);
            } else {
                skeleton_cuts += 1;
                skeleton_length += length;
            }
            // A cut-up line frees nothing the next rapid must leave, and
            // ends where the torch can travel from.
            leaving = None;
        }
        if common.len() > 0 {
            common_line::check_kerfs(steps.iter(), &pierced, kerf, op.tolerance_mm)?;
        }
        // Validate the complete outline before emitting any beam-on event.
        // A clipped thermal outline would no longer produce the requested part.
        if let Some(limits) = op.limits.as_ref().filter(|l| !l.is_empty()) {
            let prepared = crate::limits::PreparedLimits::new(limits, kerf / 2., op.tolerance_mm)?;
            for step in &steps {
                if let Step::Move(curve, kind, _) = step {
                    let cutting = !kind.is_rapid();
                    let checked = if cutting {
                        // The beam reaches the sheet bottom even when the nozzle
                        // stays above the top of an avoid area.
                        let lower = |mut p: Vec3| {
                            p[2] = spec.min_mm[2];
                            p
                        };
                        match curve {
                            Curve::Line { start, end } => Curve::Line {
                                start: lower(*start),
                                end: lower(*end),
                            },
                            Curve::Arc {
                                start,
                                end,
                                center,
                                plane,
                                sweep_rad,
                            } => Curve::Arc {
                                start: lower(*start),
                                end: lower(*end),
                                center: lower(*center),
                                plane: *plane,
                                sweep_rad: *sweep_rad,
                            },
                            Curve::Helix { .. } => {
                                return Err("thermal limits: unexpected helical path".into());
                            }
                        }
                    } else {
                        curve.clone()
                    };
                    // A vertical pierce becomes a stationary beam footprint
                    // when projected to the sheet bottom.
                    let allowed = if checked.start() == checked.end()
                        && matches!(checked, Curve::Line { .. })
                    {
                        let p = checked.start();
                        prepared.margin([p[0], p[1]], p[2], cutting)? >= 0.
                    } else {
                        prepared.allows_curve(&checked, cutting)?
                    };
                    if !allowed {
                        return Err(format!(
                            "thermal cut {}: a {kind:?} move reaches an avoid area or leaves containment; change the limits or part placement",
                            op.id
                        ));
                    }
                }
            }
        }
        // Events before the first move are handed out before it.
        let mut events = vec![];
        while let Some(Step::Event(_) | Step::Open(_)) = steps.front() {
            match steps.pop_front() {
                Some(Step::Event(e)) => events.push(e),
                Some(Step::Open(p)) => {
                    // No move has run yet, so there is no earlier kerf in this
                    // operation. An initial edge start must be outside the box;
                    // this proof also holds for mesh stock contained in it.
                    if (0..2).all(|k| p[k] >= spec.min_mm[k] && p[k] <= spec.max_mm[k]) {
                        return Err(format!(
                            "thermal cut {}: an initial edge start must be outside the sheet",
                            op.id
                        ));
                    }
                }
                _ => unreachable!(),
            }
        }
        // The order's rules, checked on the order as it will be cut, apart
        // from how it was chosen: a part's holes before its outline, and no
        // part before one nested deeper (a part in a hole goes first).
        let mut outline_at = vec![usize::MAX; definition.components.len()];
        let mut last_depth = usize::MAX;
        for (k, &(part, hole)) in report_order.iter().enumerate() {
            match hole {
                None => {
                    outline_at[part] = k;
                    if depth[part] > last_depth {
                        return Err(format!(
                            "thermal cut {}: the cut order puts part {part}, nested in another part's hole, after a part outside it; this is a planner defect: report it",
                            op.id
                        ));
                    }
                    last_depth = depth[part];
                }
                Some(h) if outline_at[part] != usize::MAX => {
                    return Err(format!(
                        "thermal cut {}: the cut order puts hole {h} of part {part} after its outline; this is a planner defect: report it",
                        op.id
                    ));
                }
                Some(_) => {}
            }
        }
        // The rapids as they will be run, checked against the pieces cut
        // free before each: apart from the routing that chose them.
        if let Some(avoid) = &op.avoid_cut_parts {
            let (mut count, mut done, mut exempt) = (0, 0, None);
            for step in &steps {
                match step {
                    Step::Done => {
                        exempt = freed_by_loop[done];
                        if let Some(i) = exempt {
                            count = i + 1;
                        }
                        done += 1;
                    }
                    Step::Move(curve, MoveKind::Rapid, _) => {
                        let (a, b) = (curve.start(), curve.end());
                        if a[0] == b[0] && a[1] == b[1] {
                            continue;
                        }
                        if let Some((piece, distance)) = freed.blocked(
                            count,
                            [a[0], a[1]],
                            [b[0], b[1]],
                            avoid.clearance_mm,
                            exempt,
                        ) {
                            return Err(format!(
                                "thermal cut {}: a rapid from ({:.3}, {:.3}) to ({:.3}, {:.3}) passes {distance:.3} mm from freed piece {piece}, nearer than avoid_cut_parts allows; this is a planner defect: report it",
                                op.id, a[0], a[1], b[0], b[1]
                            ));
                        }
                        exempt = None;
                    }
                    _ => {}
                }
            }
            debug_assert!(freed.len() >= freed_by_loop.iter().flatten().count());
        }
        let start_of = |part: usize| {
            let v = definition.components[part].outer.vertices[0];
            [v[0], v[1]]
        };
        let min_part_step_mm = part_sequence
            .windows(2)
            .map(|w| {
                let (a, b) = (start_of(w[0]), start_of(w[1]));
                (a[0] - b[0]).hypot(a[1] - b[1])
            })
            .min_by(f64::total_cmp);
        let rapid_length_mm: f64 = steps
            .iter()
            .map(|s| match s {
                Step::Move(curve, MoveKind::Rapid, _) => {
                    let (a, b) = (curve.start(), curve.end());
                    (a[0] - b[0]).hypot(a[1] - b[1])
                }
                _ => 0.,
            })
            .sum();
        let mut feed_seconds = 0.;
        let mut dwell_seconds: f64 = events
            .iter()
            .filter_map(|event| match event {
                Event::Dwell { seconds } => Some(*seconds),
                _ => None,
            })
            .sum();
        for step in &steps {
            match step {
                Step::Move(curve, kind, Some(feed)) if !kind.is_rapid() => {
                    feed_seconds += curve.prepare(op.tolerance_mm)?.length_mm() / feed * 60.;
                }
                Step::Event(Event::Dwell { seconds }) => dwell_seconds += seconds,
                _ => {}
            }
        }
        if !dwell_seconds.is_finite() {
            return Err(format!(
                "thermal cut {}: total dwell time exceeds the finite seconds range; check pierce_delay_s and edge start delay_s",
                op.id
            ));
        }
        let report = ThermalCutReport {
            strategy: "thermal_cut",
            geometric_residual_status: ResidualStatus::Pending,
            kerf_mm: kerf,
            applied_offset_mm: offset,
            parts: definition.components.len(),
            loops: order.len() - common.len(),
            small_holes: small,
            pierces: order.len() + usize::from(op.crop.is_some()) + skeleton_cuts
                - chain_links
                - edge_starts,
            edge_starts: op.edge_starts.map(|_| edge_starts),
            skeleton_cuts: op.skeleton.as_ref().map(|_| skeleton_cuts),
            skeleton_length_mm: op.skeleton.as_ref().map(|_| skeleton_length),
            chain_links: op.chain.map(|_| chain_links),
            chain_length_mm: op.chain.map(|_| chain_length),
            micro_joints,
            cut_length_mm: cut_length,
            order: report_order,
            part_order: op.part_order,
            min_part_step_mm,
            rapid_length_mm,
            leads_moved: op.lead_placement.as_ref().map(|_| leads_moved),
            corner_loops: op.corner_loops.map(|_| corner_loops),
            corner_slowdowns: op.corner_slowdown.map(|_| corner_slowdowns),
            crop_length_mm,
            feed_seconds,
            dwell_seconds,
            rerouted_rapids: op.avoid_cut_parts.map(|_| rerouted),
            loops_completed: 0,
            bridges: bridge_reports,
            bridged_groups: bridge_groups.clone(),
            common_lines,
            stopped_short,
            diagnostics,
        };
        Ok(Self {
            id: op.id,
            tool: op.tool,
            work_offset: op.work_offset,
            tool_number: op.tool_number,
            length_register: op.length_register,
            initial,
            spec: spec.clone(),
            steps,
            events,
            next_id: first_id,
            expected_generation: None,
            drained: false,
            tolerance: op.tolerance_mm,
            report,
        })
    }
    pub fn report(&self) -> &ThermalCutReport {
        &self.report
    }
    pub fn take_events(&mut self) -> Vec<Event> {
        std::mem::take(&mut self.events)
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        vec![
            Event::WorkOffset {
                number: self.work_offset,
            },
            Event::ToolChange {
                tool: self.tool.clone(),
                number: self.tool_number,
                length_register: self.length_register,
                position_after_mm: self.initial,
            },
        ]
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        vec![]
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("thermal cut report cancelled".into());
        }
        if !self.drained {
            return Err("drain committed thermal cut motions first".into());
        }
        self.report.geometric_residual_status = ResidualStatus::Estimated;
        Ok(())
    }
    fn check_open(&self, p: [f64; 2], stock: &Stock) -> Result<(), String> {
        // Off the sheet (the stock's box), or cut through.
        let spec = stock.spec();
        let inside = (0..2).all(|k| p[k] >= spec.min_mm[k] && p[k] <= spec.max_mm[k]);
        if inside {
            let [nx, ny] = stock.dimensions();
            let [wx, wy] = stock.cell_widths_mm();
            let i = (((p[0] - spec.min_mm[0]) / wx) as usize).min(nx - 1);
            let j = (((p[1] - spec.min_mm[1]) / wy) as usize).min(ny - 1);
            let upper = stock.cells()[j * nx + i].upper_mm;
            if upper > spec.min_mm[2] {
                return Err(format!(
                    "thermal cut {}: the edge start at ({:.3}, {:.3}) is not proven open: the stock is not cut through there (its upper bound is Z{upper:.3}); use a positive run_on_mm to start outside the sheet, or refine the stock grid to prove an earlier kerf open",
                    self.id, p[0], p[1]
                ));
            }
        }
        Ok(())
    }
    pub fn next_motion_with_stock(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        if stock.spec() != &self.spec
            || self
                .expected_generation
                .is_some_and(|g| g != stock.generation())
        {
            return Err("commit preceding thermal cut motion to matching stock".into());
        }
        if cancel.is_cancelled() {
            return Err("thermal cut cancelled".into());
        }
        while let Some(step) = self.steps.pop_front() {
            match step {
                Step::Event(e) => self.events.push(e),
                Step::Done => self.report.loops_completed += 1,
                Step::Open(p) => self.check_open(p, stock)?,
                Step::Move(curve, kind, feed) => {
                    curve.prepare(self.tolerance)?;
                    let m = Motion {
                        id: self.next_id,
                        operation: self.id.clone(),
                        tool: self.tool.clone(),
                        curve,
                        kind,
                        feed_mm_min: if kind.is_rapid() { None } else { feed },
                    };
                    self.next_id += 1;
                    self.expected_generation = Some(stock.generation() + 1);
                    // Events due right after this move stay queued until the
                    // next call hands them out with take_events.
                    while let Some(Step::Event(_) | Step::Done | Step::Open(_)) = self.steps.front()
                    {
                        match self.steps.pop_front() {
                            Some(Step::Event(e)) => self.events.push(e),
                            Some(Step::Done) => self.report.loops_completed += 1,
                            // Checking the stock before this move is conservative:
                            // a committed move can only remove material. In the
                            // usual case this is the rapid to the start, which
                            // removes nothing. Check before exposing BeamStart.
                            Some(Step::Open(p)) => self.check_open(p, stock)?,
                            _ => unreachable!(),
                        }
                    }
                    return Ok(Some(m));
                }
            }
        }
        self.drained = true;
        Ok(None)
    }
}
