//! Issue #486: a dogleg lead-out (`Lead.line` above 90 degrees) turns back
//! into the scrap, towards the loop's own lead-in. Hypertherm's dogleg
//! (white paper 807850 r2, pp. 3-7) turns into the skeleton, may cross the
//! lead-in's kerf, and ends in skeleton. One that ran back along the
//! lead-in's open kerf to the pierce point was released; it is refused by
//! name. Doglegs that cross the lead-in and end in skeleton are released,
//! and their ends measured here from the planned moves alone.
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

fn spec() -> StockSpec {
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0., 0., 0.],
        max_mm: [160., 120., 3.],
        cell_size_mm: 0.5,
        max_cells: 1 << 22,
    }
}

/// The 120 x 80 plate of the issue's cases, with its corner at (20, 20).
fn plate() -> PlanarRegion {
    let (x0, y0, x1, y1) = (20., 20., 140., 100.);
    PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: "parts".into(),
        boundary_error_mm: 0.,
        components: vec![Component {
            outer: Boundary {
                vertices: vec![[x0, y0, 0.], [x1, y0, 0.], [x1, y1, 0.], [x0, y1, 0.]],
            },
            holes: vec![],
        }],
        source: serde_json::Value::Null,
    }
}

fn operation(extra: serde_json::Value) -> ThermalCutOperation {
    let mut value = json!({
        "id": "profile", "tool": "torch", "parts": plate(), "feed_mm_min": 3960.,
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

fn run(op: ThermalCutOperation) -> Result<Vec<Event>, String> {
    let cancel = AtomicBool::new(false);
    let tool = torch();
    let prepared = tool.prepare().unwrap();
    let mut stock = Stock::new(spec()).unwrap();
    let mut plan = ThermalCutPlan::prepare(op, &tool, &spec(), [0., 0., 40.], 1, &cancel)?;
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
    Ok(events)
}

fn line(length: f64, angle: f64) -> serde_json::Value {
    json!({"length_mm": length, "angle_deg": angle})
}

/// Points of a line or an XY arc, `n` + 1 of them, evenly along it.
fn samples(c: &Curve, n: usize) -> Vec<[f64; 2]> {
    (0..=n)
        .map(|k| {
            let f = k as f64 / n as f64;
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

fn dist(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// Each loop as the events cut it: where the beam fired, the lead-in, the
/// loop's cut and the lead-out (lead moves before the first cut and after
/// the last).
struct Loop {
    pierce: [f64; 2],
    lead_in: Vec<Curve>,
    cut: Vec<Curve>,
    lead_out: Vec<Curve>,
}
fn loops(events: &[Event]) -> Vec<Loop> {
    let mut out: Vec<Loop> = vec![];
    let mut at = [0., 0.];
    let mut on = false;
    for e in events {
        match e {
            Event::Beam { power_percent } => {
                if *power_percent > 0. && !on {
                    out.push(Loop {
                        pierce: at,
                        lead_in: vec![],
                        cut: vec![],
                        lead_out: vec![],
                    });
                }
                on = *power_percent > 0.;
            }
            Event::Motion { motion } => {
                if on {
                    let l = out.last_mut().unwrap();
                    match motion.kind {
                        MoveKind::Lead if l.cut.is_empty() => l.lead_in.push(motion.curve.clone()),
                        MoveKind::Lead => l.lead_out.push(motion.curve.clone()),
                        MoveKind::Cut => l.cut.push(motion.curve.clone()),
                        _ => {}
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

/// Points of the curves, at most `step` apart along each.
fn points(curves: &[Curve], step: f64) -> Vec<[f64; 2]> {
    curves
        .iter()
        .flat_map(|c| {
            let chord = dist([c.start()[0], c.start()[1]], [c.end()[0], c.end()[1]]);
            // An arc of at most a half turn is at most pi / 2 times its
            // chord: four times the chord's samples are enough.
            samples(c, ((4. * chord / step).ceil() as usize).max(4))
        })
        .collect()
}

/// Where the lead-out's last kerf width lies: its least distance to the
/// lead-in's centre line, to the pierce point and to the loop's cut, sampled
/// every `step` mm or closer (the true least distances are at most half a
/// step smaller).
fn end_reach(l: &Loop, step: f64) -> (f64, f64, f64) {
    let lead_out = points(&l.lead_out, step);
    let mut along = 0.;
    let mut last = vec![*lead_out.last().unwrap()];
    for w in lead_out.windows(2).rev() {
        along += dist(w[0], w[1]);
        if along > KERF {
            break;
        }
        last.push(w[0]);
    }
    let (lead_in, cut) = (points(&l.lead_in, step), points(&l.cut, step));
    let nearest = |p: [f64; 2], to: &[[f64; 2]]| to.iter().map(|q| dist(p, *q)).fold(f64::INFINITY, f64::min);
    last.iter().fold((f64::INFINITY, f64::INFINITY, f64::INFINITY), |(a, b, c), p| {
        (a.min(nearest(*p, &lead_in)), b.min(dist(*p, l.pierce)), c.min(nearest(*p, &cut)))
    })
}

#[test]
fn a_dogleg_back_along_its_own_lead_in_is_refused_by_name() {
    // The issue's cases, released before #486, from the loop's own start
    // (the plate's lower left corner, cut towards -x there).
    for (case, lead_in, lead_out) in [
        // 60 degrees in, 120 out, both 8 mm: the lead-out is the lead-in cut
        // backwards and ends on the pierce point.
        ("60/120", line(8., 60.), line(8., 120.)),
        // 45 in, 135 out and longer: along the lead-in, through the pierce
        // point and 4 mm on.
        ("45/135", line(8., 45.), line(12., 135.)),
    ] {
        let error = run(operation(json!({"lead_in": lead_in, "lead_out": lead_out})))
            .err()
            .unwrap_or_else(|| panic!("{case}: released"));
        assert!(error.starts_with("thermal cut profile: part 0 outline: the dogleg lead-out"), "{case}: {error}");
        assert!(error.contains("runs back over the loop's own lead-in"), "{case}: {error}");
        assert!(error.contains("inside the lead-in's kerf without crossing it"), "{case}: {error}");
        for change in ["angle_deg", "length_mm", "the lead-in's angle"] {
            assert!(error.contains(change), "{case} {change}: {error}");
        }
    }
    // A dogleg that crosses the lead-in but ends in its kerf: 60 in, 150
    // out, 3 mm on along the edge first, only 6 mm long.
    let error = run(operation(json!({
        "lead_in": line(8., 60.), "lead_out": line(6., 150.), "overcut_mm": 3.,
        "lead_placement": {"keep_off_distance_mm": 0., "starts": [[80., 20.]]}
    })))
    .err()
    .unwrap();
    assert!(error.contains("its last kerf width ends") && error.contains("lead-in's kerf"), "{error}");
}

#[test]
fn a_dogleg_that_crosses_its_lead_in_into_the_skeleton_is_released() {
    let middle = json!({"keep_off_distance_mm": 0., "starts": [[80., 20.]]});
    for (case, values) in [
        // Hypertherm p. 3: as the cut reaches the lead-in, turn about 120
        // degrees into the skeleton. Here from the loop's start, over the
        // plain lead-in (2 + 2 mm), across its straight part.
        ("120 from the start", json!({"lead_out": line(8., 120.)})),
        // Hypertherm pp. 4-7: past the lead-in by an overshoot, then the
        // acute 60-degree turn (120 to the edge) back across the lead-in's
        // kerf into the skeleton. A square 4 mm lead-in, 1 mm overshoot.
        (
            "overshoot, then across",
            json!({"lead_in": line(4., 90.), "lead_out": line(8., 120.), "overcut_mm": 1., "lead_placement": middle.clone()}),
        ),
        // The issue's third case (its adversarial run: 60 in, 150 out of
        // 10 mm, 3 mm on): it crosses the lead-in's kerf once, at 30
        // degrees, and ends in skeleton.
        (
            "60/150",
            json!({"lead_in": line(8., 60.), "lead_out": line(10., 150.), "overcut_mm": 3., "lead_placement": middle.clone()}),
        ),
    ] {
        let events = run(operation(values)).unwrap_or_else(|e| panic!("{case}: {e}"));
        let cut = loops(&events);
        assert_eq!(cut.len(), 1, "{case}");
        let step = 0.01;
        let (to_lead_in, to_pierce, to_cut) = end_reach(&cut[0], step);
        // In uncut skeleton: off the lead-in's kerf and the loop's, and out
        // of the pierce crater (half a kerf and the pierce clearance, one
        // kerf by default).
        assert!(to_lead_in - step / 2. >= KERF / 2., "{case}: {to_lead_in}");
        assert!(to_cut - step / 2. >= KERF / 2., "{case}: {to_cut}");
        assert!(to_pierce - step / 2. >= KERF / 2. + KERF, "{case}: {to_pierce}");
    }
}

#[test]
fn leads_that_are_not_doglegs_are_not_held_to_it() {
    // A square lead-out beside a square lead-in shares its line (not a
    // dogleg: #486 is about doglegs; the shapes as before).
    let events = run(operation(json!({"lead_in": line(4., 90.), "lead_out": line(2., 90.)}))).unwrap();
    let cut = loops(&events);
    assert_eq!(cut.len(), 1);
    let (a, b) = (&cut[0].lead_in[0], &cut[0].lead_out[0]);
    assert!(dist([a.end()[0], a.end()[1]], [b.start()[0], b.start()[1]]) < 1e-9);
}
