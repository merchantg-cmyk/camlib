//! Issue #485: a thermal cut's pierce points and leads lie on the sheet (the
//! setup's stock box), kerf included, or the cut is refused before any move.
//! A part placed by hand nearer the sheet's edge than its lead reaches was
//! released with the torch fired off the plate.
//!
//! The check here is the test's own: it walks the planned events, knows when
//! the beam is on, and measures every beam-on point against the sheet's box.
use camlib::{
    motion::*,
    planar::{Boundary, Component, PlanarRegion},
    stock::*,
    thermal::{ThermalCutOperation, ThermalCutPlan},
    tool::{Cutter, CutterShape, HolderSection, ToolAssembly},
};
use serde_json::json;
use std::sync::atomic::AtomicBool;

/// 3 mm mild steel at 45 A (Hypertherm, Powermax45 cut charts 810050 r0,
/// p. 6: kerf 1.4 mm).
const KERF: f64 = 1.4;
/// The kerf path's offset: half a kerf and half the boundary tolerance.
const OFFSET: f64 = KERF / 2. + 0.005;

fn torch() -> ToolAssembly {
    ToolAssembly {
        id: "torch".into(),
        cutter: Cutter {
            id: "nozzle".into(),
            name: String::new(),
            shape: CutterShape::Beam,
            diameter_mm: KERF,
            cutting_length_mm: 1.,
            overall_length_mm: 40.,
            shank_diameter_mm: 8.,
            flutes: 1,
            center_cutting: true,
            material: String::new(),
            neck: None,
        },
        stickout_mm: 30.,
        gauge_length_mm: 60.,
        holders: vec![HolderSection {
            z_min_mm: 30.,
            z_max_mm: 60.,
            radius_min_mm: 15.,
            radius_max_mm: 15.,
        }],
    }
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Boundary {
    Boundary {
        vertices: vec![[x0, y0, 0.], [x1, y0, 0.], [x1, y1, 0.], [x0, y1, 0.]],
    }
}
fn circle(c: [f64; 2], r: f64) -> Boundary {
    Boundary {
        vertices: vec![[c[0] + r, c[1], 1.], [c[0] - r, c[1], 1.]],
    }
}

/// A sheet `x` by `y`, its corner at the origin.
fn sheet(x: f64, y: f64) -> StockSpec {
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0., 0., 0.],
        max_mm: [x, y, 3.],
        cell_size_mm: 0.5,
        max_cells: 1 << 22,
    }
}

fn region(components: Vec<Component>) -> PlanarRegion {
    PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: "parts".into(),
        boundary_error_mm: 0.,
        components,
        source: serde_json::Value::Null,
    }
}
fn plate(x0: f64, y0: f64, x1: f64, y1: f64) -> PlanarRegion {
    region(vec![Component {
        outer: rect(x0, y0, x1, y1),
        holes: vec![],
    }])
}

fn operation(parts: PlanarRegion, extra: serde_json::Value) -> ThermalCutOperation {
    let mut value = json!({
        "id": "profile", "tool": "torch", "parts": parts, "feed_mm_min": 3960.,
        "cut_height_mm": 1.5, "pierce_delay_s": 0.,
        "lead_in": {"length_mm": 2., "radius_mm": 2.},
        "lead_out": {"length_mm": 1., "radius_mm": 1.},
        "tolerance_mm": 1e-5, "work_offset": 1, "tool_number": 1, "length_register": 1
    });
    for (k, v) in extra.as_object().unwrap() {
        value[k] = v.clone();
    }
    serde_json::from_value(value).unwrap()
}

/// The planned events of the cut on the sheet, or its refusal.
fn run(op: ThermalCutOperation, spec: &StockSpec) -> Result<(Vec<Event>, ThermalCutPlan), String> {
    let cancel = AtomicBool::new(false);
    let tool = torch();
    let prepared = tool.prepare().unwrap();
    let mut stock = Stock::new(spec.clone()).unwrap();
    let mut plan = ThermalCutPlan::prepare(op, &tool, spec, [0., 0., 40.], 1, &cancel)?;
    let mut events = plan.prefix_events();
    events.extend(plan.take_events());
    while let Some(m) = plan.next_motion_with_stock(&stock, &cancel)? {
        let d = stock
            .preview_sweep(&prepared, &m, 1., SweepOptions::default(), &cancel)
            .unwrap();
        stock.apply_delta(&d).unwrap();
        events.push(Event::Motion { motion: m });
        events.extend(plan.take_events());
    }
    events.extend(plan.suffix_events());
    Ok((events, plan))
}

/// Points along a line or an arc of the XY plane.
fn samples(c: &Curve) -> Vec<[f64; 2]> {
    (0..=256)
        .map(|k| {
            let f = k as f64 / 256.;
            match c {
                Curve::Line { start, end } => [
                    start[0] + f * (end[0] - start[0]),
                    start[1] + f * (end[1] - start[1]),
                ],
                Curve::Arc {
                    start,
                    center,
                    sweep_rad,
                    ..
                } => {
                    let (s, co) = (f * sweep_rad).sin_cos();
                    let u = [start[0] - center[0], start[1] - center[1]];
                    [
                        center[0] + co * u[0] - s * u[1],
                        center[1] + s * u[0] + co * u[1],
                    ]
                }
                Curve::Helix { .. } => unreachable!(),
            }
        })
        .collect()
}

/// How far inside the sheet `p` is: the least distance to an edge, negative
/// outside.
fn inside(p: [f64; 2], spec: &StockSpec) -> f64 {
    (p[0] - spec.min_mm[0])
        .min(spec.max_mm[0] - p[0])
        .min(p[1] - spec.min_mm[1])
        .min(spec.max_mm[1] - p[1])
}

/// What the beam does on the sheet, measured from the events alone: the
/// pierce points (where the beam fires), and the least distance to the
/// sheet's edge of every pierce and lead (their kerf must fit: half a kerf)
/// and of every point the beam is on at all.
struct Burn {
    pierces: Vec<[f64; 2]>,
    leads_inside: f64,
    beam_inside: f64,
}
fn burn(events: &[Event], spec: &StockSpec) -> Burn {
    let mut out = Burn {
        pierces: vec![],
        leads_inside: f64::INFINITY,
        beam_inside: f64::INFINITY,
    };
    let (mut on, mut at) = (false, [0., 0.]);
    for e in events {
        match e {
            Event::Beam { power_percent } => {
                if *power_percent > 0. && !on {
                    out.pierces.push(at);
                    out.leads_inside = out.leads_inside.min(inside(at, spec));
                    out.beam_inside = out.beam_inside.min(inside(at, spec));
                }
                on = *power_percent > 0.;
            }
            Event::Motion { motion } => {
                if on {
                    assert!(!motion.kind.is_rapid(), "a rapid with the beam on: {motion:?}");
                    for p in samples(&motion.curve) {
                        out.beam_inside = out.beam_inside.min(inside(p, spec));
                        if motion.kind == MoveKind::Lead {
                            out.leads_inside = out.leads_inside.min(inside(p, spec));
                        }
                    }
                }
                let end = motion.curve.end();
                at = [end[0], end[1]];
            }
            _ => {}
        }
    }
    out
}

/// The released cut keeps every pierce and lead, with its kerf, on the
/// sheet, and every beam-on point on it.
fn assert_on_sheet(events: &[Event], spec: &StockSpec) -> Burn {
    let b = burn(events, spec);
    assert!(!b.pierces.is_empty());
    assert!(
        b.leads_inside >= KERF / 2. - 1e-9,
        "a pierce or lead is {} mm from the sheet's edge (kerf {KERF}): pierces {:?}",
        b.leads_inside,
        b.pierces
    );
    assert!(b.beam_inside >= 0., "the beam is on {} mm off the sheet", -b.beam_inside);
    b
}

#[test]
fn a_pierce_that_fits_nowhere_on_the_sheet_is_refused_naming_the_point_and_the_edge() {
    // A 120 x 80 part with 3 mm of plate all round: the 2 + 2 mm lead-in
    // puts the pierce 4.705 mm from the part, 1.705 mm off the plate, on
    // every side. Released before #485 with the torch fired at (5, -1.705).
    let spec = sheet(126., 86.);
    let error = run(operation(plate(3., 3., 123., 83.), json!({})), &spec)
        .err()
        .unwrap();
    assert!(error.starts_with("thermal cut profile: part 0 outline: "), "{error}");
    assert!(error.contains("pierce point at (5.000, -1.705)"), "{error}");
    assert!(error.contains("off the sheet"), "{error}");
    assert!(error.contains("edge Y = 0.000"), "{error}");
    // The kerf's rim, 0.7 mm beyond the pierce's centre.
    assert!(error.contains("2.405 mm past"), "{error}");
    for change in ["lead_placement", "shorten the lead", "larger sheet"] {
        assert!(error.contains(change), "{change}: {error}");
    }
    // The part the size of the sheet.
    let error = run(operation(plate(0., 0., 300., 200.), json!({})), &sheet(300., 200.))
        .err()
        .unwrap();
    assert!(error.contains("part 0 outline") && error.contains("off the sheet"), "{error}");
    // A part in the sheet's corner, 2 mm from both edges (no room for the
    // leads there; released before #485 with the pierce off the plate): its
    // leads go to a side with room, on the sheet. (A part drawn on the
    // sheet's very edge is refused for its cut: #517, below.)
    let spec = sheet(100., 80.);
    let (events, _) = run(operation(plate(2., 2., 62., 42.), json!({})), &spec).unwrap();
    let b = assert_on_sheet(&events, &spec);
    assert!(b.pierces[0][0] > 62. || b.pierces[0][1] > 42., "{:?}", b.pierces);
    // A laser's narrow kerf is held to the same rule.
    let error = run(
        operation(
            plate(0., 0., 100., 80.),
            json!({"lead_in": {"length_mm": 1., "radius_mm": 1.}, "lead_out": {"length_mm": 0.5, "radius_mm": 0.5}}),
        ),
        &sheet(100., 80.),
    )
    .err()
    .unwrap();
    assert!(error.contains("off the sheet"), "{error}");
}

#[test]
fn the_start_moves_to_a_side_of_the_loop_where_the_leads_are_on_the_sheet() {
    // 2 mm of plate below the part, room on the other three sides: the
    // loop's own start (its first vertex, on the bottom edge) would pierce
    // at (22, -2.705). The planner starts on another edge instead.
    let spec = sheet(100., 80.);
    let part = [20., 2., 80., 42.];
    let (events, plan) = run(operation(plate(part[0], part[1], part[2], part[3]), json!({})), &spec).unwrap();
    let b = assert_on_sheet(&events, &spec);
    assert_eq!(b.pierces.len(), 1);
    // Not below the part.
    assert!(b.pierces[0][1] > part[1], "{:?}", b.pierces);
    assert!(
        plan.report().diagnostics.iter().any(|d| d.contains("on the sheet")),
        "{:?}",
        plan.report().diagnostics
    );
    // The same with the lead-out the one that does not fit: 6 mm of plate
    // below takes the lead-in (pierce 1.295 mm from the edge) but not an
    // 8 mm lead-out square to the edge.
    let part = [20., 6., 80., 46.];
    let long_out = json!({"lead_out": {"length_mm": 8., "angle_deg": 90.}});
    let (events, _) = run(operation(plate(part[0], part[1], part[2], part[3]), long_out.clone()), &spec).unwrap();
    let b = assert_on_sheet(&events, &spec);
    assert!(b.pierces[0][1] > part[1], "{:?}", b.pierces);
    // With an overcut the lead-out leaves the loop further along it. 6 mm of
    // plate left of the part: from the loop's own start (its lower left
    // corner, cut towards -x) the lead-out without an overcut would run
    // down, on the sheet; 3 mm on round the corner it leaves the left edge
    // and runs 2.7 mm off the plate. The start is chosen for where the
    // lead-out really is.
    let mut with_overcut = long_out.clone();
    with_overcut["overcut_mm"] = json!(3.);
    let (events, _) = run(operation(plate(6., 20., 66., 60.), with_overcut), &spec).unwrap();
    assert_on_sheet(&events, &spec);
    // 6 mm all round: the lead-out fits nowhere, and is named.
    let error = run(operation(plate(6., 6., 94., 74.), long_out), &spec).err().unwrap();
    assert!(error.contains("part 0 outline: the lead-out"), "{error}");
    assert!(error.contains("off the sheet") && error.contains("past the sheet's edge"), "{error}");
}

#[test]
fn lead_placement_starts_only_where_the_leads_are_on_the_sheet() {
    let spec = sheet(100., 80.);
    let part = plate(20., 2., 80., 42.);
    // Preferred toward the tight side: the first allowed start there is
    // off the sheet, so the next in the preferred order is taken.
    let toward = json!({"lead_placement": {"keep_off_distance_mm": 0., "prefer": {"kind": "toward", "direction": [0., -1.]}}});
    let (events, _) = run(operation(part.clone(), toward), &spec).unwrap();
    let b = assert_on_sheet(&events, &spec);
    assert!(b.pierces[0][1] > 2., "{:?}", b.pierces);
    // A declared start is the only one allowed: refused there, by name.
    let declared = json!({"lead_placement": {"keep_off_distance_mm": 0., "starts": [[50., 2.]]}});
    let error = run(operation(part.clone(), declared), &spec).err().unwrap();
    assert!(error.contains("declared start (50.000, 2.000)"), "{error}");
    assert!(error.contains("off the sheet") && error.contains("edge Y = 0.000"), "{error}");
    // Every edge but the tight one kept free of leads: no start is left
    // that is on the sheet.
    let keep_off = json!({"lead_placement": {"keep_off_distance_mm": 1., "keep_off": [
        {"start_mm": [80., 2.], "segments": [{"kind": "line", "end_mm": [80., 42.]}, {"kind": "line", "end_mm": [20., 42.]}, {"kind": "line", "end_mm": [20., 2.]}]}
    ]}});
    let error = run(operation(part, keep_off), &spec).err().unwrap();
    assert!(error.contains("part 0 outline") && error.contains("off the sheet"), "{error}");
}

#[test]
fn leads_whose_kerf_reaches_the_edge_exactly_are_on_the_sheet() {
    // The pierce is 4 mm below the kerf path (2 + 2 mm), its kerf's rim
    // another 0.7: a part 4.705 + 0.7 mm above the sheet's edge puts the
    // rim on the edge. A hundredth nearer, it is past it.
    let reach = OFFSET + 4. + KERF / 2.;
    let spec = sheet(100., 100.);
    let at_edge = |gap: f64| {
        // Only the bottom edge may carry the leads.
        let top = 60. + gap;
        json!({
            "parts": plate(20., gap, 80., top),
            "lead_placement": {"keep_off_distance_mm": 0., "starts": [[50., gap]]},
        })
    };
    let (events, _) = run(operation(plate(0., 0., 1., 1.), at_edge(reach)), &spec).unwrap();
    let b = assert_on_sheet(&events, &spec);
    assert!((b.leads_inside - KERF / 2.).abs() < 1e-9, "{}", b.leads_inside);
    let error = run(operation(plate(0., 0., 1., 1.), at_edge(reach - 0.01)), &spec)
        .err()
        .unwrap();
    assert!(error.contains("0.010 mm past the sheet's edge Y = 0.000"), "{error}");
}

#[test]
fn cuts_with_their_leads_on_the_sheet_are_what_they_were() {
    // The plate with 10 mm all round and a hole: every start as drawn, no
    // lead moved, the pierces where the leads put them.
    let spec = sheet(140., 100.);
    let parts = region(vec![Component {
        outer: rect(10., 10., 130., 90.),
        holes: vec![circle([70., 50.], 15.)],
    }]);
    let (events, plan) = run(operation(parts, json!({})), &spec).unwrap();
    let b = assert_on_sheet(&events, &spec);
    let diagnostics = &plan.report().diagnostics;
    assert!(
        !diagnostics.iter().any(|d| d.contains("moved") || d.contains("sheet")),
        "{diagnostics:?}"
    );
    assert_eq!(b.pierces.len(), 2);
    // The outline's start is its first vertex's place on the kerf path,
    // (10, 10 - offset), cut towards -x with the scrap below: the pierce
    // 2 mm back along the cut and 4 mm out.
    let outline = b.pierces[1];
    assert!((outline[0] - 12.).abs() < 1e-9 && (outline[1] - (10. - OFFSET - 4.)).abs() < 1e-9, "{outline:?}");
}

#[test]
fn edge_starts_still_begin_beyond_the_sheets_edge() {
    // An edge start is fired beyond the edge on purpose (the material is
    // open there): its lead-in is not held to the sheet, its lead-out is.
    let spec = sheet(100., 80.);
    let op = operation(
        plate(20., 8., 80., 48.),
        json!({
            "lead_in": {"length_mm": 2., "angle_deg": 90.},
            "edge_starts": {"run_on_mm": 2., "max_lead_mm": 20.},
        }),
    );
    let (events, plan) = run(op, &spec).unwrap();
    assert_eq!(plan.report().edge_starts, Some(1));
    let start = events
        .iter()
        .scan([0., 0.], |at, e| {
            if let Event::Motion { motion } = e {
                let end = motion.curve.end();
                *at = [end[0], end[1]];
            }
            Some((*at, e))
        })
        .find_map(|(at, e)| matches!(e, Event::BeamStart { .. }).then_some(at))
        .unwrap();
    assert!(inside(start, &spec) < 0., "{start:?}");
    // The lead-out, after the last cut, with its kerf on the sheet.
    let mut cut = false;
    for e in &events {
        if let Event::Motion { motion } = e {
            cut |= motion.kind == MoveKind::Cut;
            if cut && motion.kind == MoveKind::Lead {
                for p in samples(&motion.curve) {
                    assert!(inside(p, &spec) >= KERF / 2. - 1e-9, "{p:?}");
                }
            }
        }
    }
}

#[test]
fn a_common_lines_pierce_is_on_the_sheet_too() {
    // Two parts one kerf path apart share a cut along their common edge,
    // pierced on its extension a lead_in length beyond one end. 2 mm of
    // plate below the parts: the line is pierced beyond its upper end. (The
    // parts' widths differ, so the outline, moved off the bottom edge, does
    // not start where the common line meets it.)
    let spacing = 2. * OFFSET;
    let pair = |y0: f64, y1: f64| {
        region(vec![
            Component {
                outer: rect(20., y0, 60., y1),
                holes: vec![],
            },
            Component {
                outer: rect(60. + spacing, y0, 140. + spacing, y1),
                holes: vec![],
            },
        ])
    };
    let common = json!({"common_line": {"min_length_mm": 5.}});
    let spec = sheet(180., 80.);
    let (events, plan) = run(operation(pair(2., 50.), common.clone()), &spec).unwrap();
    assert_eq!(plan.report().common_lines.len(), 1);
    let b = assert_on_sheet(&events, &spec);
    // The common line's pierce, beyond the line's upper end.
    let x = 60. + OFFSET;
    assert!(
        b.pierces.iter().any(|p| (p[0] - x).abs() < 1e-9 && p[1] > 50.),
        "{:?}",
        b.pierces
    );
    // 2 mm at both ends: refused by name.
    let error = run(operation(pair(2., 78.), common), &spec).err().unwrap();
    assert!(error.contains("common line between parts 0 and 1"), "{error}");
    assert!(error.contains("is not on the sheet") && error.contains("off the sheet"), "{error}");
}

#[test]
fn an_outline_on_the_sheets_edge_is_refused_with_how_far_to_move_the_part_in() {
    // #517: a 60 x 40 plate with a hole, its corner on the sheet's corner.
    // The kerf path runs OFFSET outside the part, so along the two edges on
    // the sheet's edges the whole kerf (and its rim another half kerf) is
    // off the plate. Released before #517 with `G1 X0 Y-0.705`.
    let spec = sheet(100., 80.);
    let parts = |x: f64, y: f64| {
        region(vec![Component {
            outer: rect(x, y, x + 60., y + 40.),
            holes: vec![circle([x + 30., y + 20.], 8.)],
        }])
    };
    let error = run(operation(parts(0., 0.), json!({})), &spec).err().unwrap();
    let reach = OFFSET + KERF / 2.;
    assert!(error.starts_with("thermal cut profile: part 0 outline: the cut at ("), "{error}");
    assert!(error.contains("is off the sheet"), "{error}");
    assert!(error.contains(&format!("{reach:.3} mm past the sheet's edge")), "{error}");
    assert!(
        error.contains(&format!("Move the part at least {reach:.3} mm in from that edge")),
        "{error}"
    );
    // On one edge only: named by that edge.
    let error = run(operation(parts(20., 0.), json!({})), &spec).err().unwrap();
    assert!(error.contains("edge Y = 0.000"), "{error}");
    let error = run(operation(parts(40., 20.), json!({})), &spec).err().unwrap();
    assert!(error.contains("edge X = 100.000"), "{error}");
    // Moved in by what the refusal says, the kerf's rim is on the edge and
    // the cut is released, every beam-on point on the plate.
    let (events, _) = run(operation(parts(reach, reach), json!({})), &spec).unwrap();
    let b = assert_on_sheet(&events, &spec);
    assert!(b.beam_inside >= KERF / 2. - 1e-9, "{}", b.beam_inside);
    // A hundredth less, refused.
    let error = run(operation(parts(reach - 0.01, 20.), json!({})), &spec)
        .err()
        .unwrap();
    assert!(error.contains("0.010 mm past the sheet's edge X = 0.000"), "{error}");
}
