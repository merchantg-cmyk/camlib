//! A second chucking (#418): the jaws on the part itself.
//!
//! Jobs are read from their wire form, as a stream manifest's are, so these
//! tests exercise what an application sends.
use crate::{
    motion::{Curve, Event, Motion, MoveKind},
    turning::{
        ops::{TurnPlan, TurnReplay, TurningJob, material_report, plan},
        stock::{TurnSide, TurnStock},
        tool::{Hand, Holder, Insert},
    },
};
use serde_json::{Value, json};
use std::sync::atomic::AtomicBool;

/// An 80 degree insert on a 95 degree holder (the turning tests' tool).
fn cnmg() -> Value {
    rhombic("cnmg", 12., 0.8, 20.)
}

/// An 80 degree insert (`edge` long, nose radius `nose`) on a 95 degree
/// right-hand holder `width` square.
fn rhombic(id: &str, edge: f64, nose: f64, width: f64) -> Value {
    rhombic_at(id, 80., 95., edge, nose, width)
}

/// An `included` degree insert on an `approach` degree right-hand holder.
fn rhombic_at(id: &str, included: f64, approach: f64, edge: f64, nose: f64, width: f64) -> Value {
    let insert = Insert::iso_turning(included, approach, edge, nose).unwrap();
    let holder = Holder::rectangle(&insert, nose, TurnSide::Outer, width, 100., 0.).unwrap();
    json!({
        "tool": {
            "id": id,
            "insert": insert,
            "nose_radius_mm": nose,
            "side": TurnSide::Outer,
            "hand": Hand::Right,
            "holder": holder,
            "body": {
                "insert": {
                    "insert_thickness_mm": 3.0,
                    "insert_clearance_deg": 7.0,
                    "rake_deg": 0.0,
                    "inclination_deg": 0.0,
                    "edge_deg": 5.0,
                },
                "holder_y_mm": [-10.0, 2.0],
                "bar_axis_y_mm": 0.0,
            },
        },
        "number": 1,
        "offset": 1,
    })
}

/// A sawn bar: 32 mm diameter, 64 mm long, 2 mm to face off each end.
fn bar() -> Value {
    json!({
        "version": 1, "units": "mm", "z_min_mm": -62.0, "z_max_mm": 2.0,
        "outer_radius_mm": 16.0, "cell_mm": 0.25, "max_cells": 10000,
    })
}

pub(super) fn job(
    stock: Value,
    profile: &[[f64; 3]],
    chuck: f64,
    grip: Option<[f64; 2]>,
    operations: Value,
) -> TurningJob {
    job_with(cnmg(), stock, profile, chuck, grip, operations)
}

/// `job` with another tool.
fn job_with(
    tool: Value,
    stock: Value,
    profile: &[[f64; 3]],
    chuck: f64,
    grip: Option<[f64; 2]>,
    operations: Value,
) -> TurningJob {
    let mut job = json!({
        "id": "shaft",
        "stock": stock,
        "part": {"points": profile},
        "chuck_z_mm": chuck,
        "tools": [tool],
        "operations": operations,
        "initial_position_mm": [30.0, 20.0],
        "clearance_mm": 2.0,
        "tolerance_mm": 1e-3,
    });
    if let Some([length, radius]) = grip {
        job["grip"] = json!({"length_mm": length, "radius_mm": radius});
    }
    serde_json::from_value(job).unwrap()
}

pub(super) fn face() -> Value {
    json!({"kind": "face", "id": "face", "tool": "cnmg", "z_mm": 0.0, "stepdown_mm": 1.0,
           "feed_mm_rev": 0.15, "rpm": 1200.0})
}
pub(super) fn rough() -> Value {
    json!({"kind": "rough", "id": "rough", "tool": "cnmg", "depth_of_cut_mm": 2.0,
           "allowance_mm": 0.3, "feed_mm_rev": 0.25, "rpm": 1200.0})
}
pub(super) fn finish() -> Value {
    json!({"kind": "finish", "id": "finish", "tool": "cnmg", "feed_mm_rev": 0.1, "rpm": 1500.0})
}

pub(super) fn planned(job: &TurningJob) -> Result<TurnPlan, String> {
    plan(job, &AtomicBool::new(false))
}

/// A shaft 60 mm long whose 30 mm diameter runs on to its chuck-side end.
const LONG: [[f64; 3]; 5] = [
    [0., 0., 0.],
    [10., 0., 0.],
    [10., -20., 0.],
    [15., -20., 0.],
    [15., -60., 0.],
];

/// Every cell of `stock` between z0 and z1 has the outer radius `r`.
fn radius_is(stock: &TurnStock, z0: f64, z1: f64, r: f64) {
    let mut seen = 0;
    for (i, c) in stock.cells().iter().enumerate() {
        let [a, b] = stock.bin(i);
        if a >= z0 && b <= z1 {
            seen += 1;
            assert!(
                (c.outer.upper_mm - r).abs() < 1e-6 && (c.outer.lower_mm - r).abs() < 1e-6,
                "z {a}..{b}: {c:?}, expected r {r}"
            );
        }
    }
    assert!(seen > 0, "no cell between z {z0} and z {z1}");
}

#[test]
fn a_chuck_face_along_the_part_needs_a_declared_grip() {
    // The jaws hold the bar from z -62 to -44; the part runs to z -60.
    let operations = json!([face(), rough(), finish()]);
    let undeclared = job(bar(), &LONG, -44., None, operations.clone());
    let error = planned(&undeclared).err().unwrap();
    assert!(
        error.contains("in front of the chuck face") && error.contains("TurningJob.grip"),
        "{error}"
    );
    // Declared: planned to the clearance in front of the chuck face, and
    // not a hair further.
    let held = job(bar(), &LONG, -44., Some([18., 16.]), operations);
    let plan = planned(&held).unwrap();
    radius_is(&plan.stock, -18.5, -1.5, 10.);
    radius_is(&plan.stock, -41., -21.5, 15.);
    // Behind the chuck face the bar is as it was: nothing was machined.
    radius_is(&plan.stock, -62., -44., 16.);
    // No move's programmed point (the tool tip, the nose's own extreme
    // toward the chuck) is behind the clearance in front of the face.
    let mut cuts = 0;
    for event in &plan.events {
        let Event::Motion { motion } = event else {
            continue;
        };
        let (Curve::Line { start, end } | Curve::Arc { start, end, .. }) = motion.curve else {
            panic!("{motion:?}");
        };
        assert!(start[2].min(end[2]) >= -42. - 0.8 - 1e-9, "{motion:?}");
        cuts += usize::from(motion.kind == MoveKind::Cut);
    }
    assert!(cuts > 10);
    // The finish ran to the clearance exactly (its nose centre at z -42).
    let last_cut = plan
        .events
        .iter()
        .filter_map(|e| match e {
            Event::Motion { motion }
                if motion.operation == "finish" && motion.kind == MoveKind::Cut =>
            {
                Some(motion)
            }
            _ => None,
        })
        .next_back()
        .unwrap();
    let Curve::Line { end, .. } = last_cut.curve else {
        panic!("{last_cut:?}");
    };
    assert!(
        (end[2] + 42.8).abs() < 1e-9 && (end[0] - 15.).abs() < 1e-9,
        "{end:?}"
    );
    // What the jaws hold is reported as left for another setup, by the
    // operations and by the material check (leftover, not a failure).
    for report in &plan.reports[1..] {
        assert_eq!(
            report.left_for_another_setup_z_mm,
            vec![[-60., -42.]],
            "{}",
            report.id
        );
    }
    assert!(plan.reports[0].left_for_another_setup_z_mm.is_empty());
    let material = material_report(&held, &plan.stock).unwrap();
    assert_eq!(material["held"]["z_mm"], json!([-62., -44.]));
    assert!(
        material["held"]["definite_cells"].as_u64().unwrap() > 50,
        "{}",
        material["held"]
    );
    assert_eq!(material["gouge"]["definite_cells"], 0);
    for finding in material["findings"].as_array().unwrap() {
        let z0 = finding["z_mm"][0].as_f64().unwrap();
        assert_eq!(
            finding.get("behind_chuck_face").is_some(),
            z0 < -44.,
            "{finding}"
        );
    }
}

#[test]
fn a_cut_that_would_reach_the_jaws_is_refused_by_name() {
    let held = |operations: Value| job(bar(), &LONG, -44., Some([18., 16.]), operations);
    // An operation whose own target is behind the chuck face.
    let groove = json!({"kind": "groove", "id": "groove", "tool": "cnmg", "z_from_mm": -47.0,
        "z_to_mm": -50.0, "bottom_radius_mm": 12.0, "feed_mm_rev": 0.05, "rpm": 800.0});
    let error = planned(&held(json!([face(), groove]))).err().unwrap();
    assert!(
        error.starts_with("groove: ")
            && error.contains("behind the chuck face (z -44)")
            && error.contains("jaws hold"),
        "{error}"
    );
    let deep_face = json!({"kind": "face", "id": "face", "tool": "cnmg", "z_mm": -45.0,
        "stepdown_mm": 1.0, "feed_mm_rev": 0.15, "rpm": 1200.0});
    let error = planned(&held(json!([deep_face]))).err().unwrap();
    assert!(
        error.contains("behind the chuck face") && error.contains("jaws hold"),
        "{error}"
    );
    // A move (as a posted program read back gives it) that would take the
    // tool behind the chuck face: the move kernel names the jaws.
    let j = held(json!([face(), rough(), finish()]));
    let mut replay = TurnReplay::new(j.clone()).unwrap();
    let into = |z: f64| Motion {
        id: 1,
        operation: "finish".into(),
        tool: "cnmg".into(),
        curve: Curve::Line {
            start: [20., 0., 5.],
            end: [20., 0., z],
        },
        kind: MoveKind::Rapid,
        feed_mm_min: None,
    };
    let error = replay.motion(&into(-44.5)).unwrap_err();
    assert!(
        error.contains("reach the chuck")
            && error.contains("jaws hold the work")
            && error.contains("18 mm"),
        "{error}"
    );
    // In front of the face the same move is taken.
    replay.motion(&into(-40.)).unwrap();
    // Without a grip the chuck's refusal reads as it always did.
    let mut plain = job(bar(), &LONG[..4], -44., None, json!([face()]));
    plain.part.points.push([15., -40., 0.]);
    let mut replay = TurnReplay::new(plain).unwrap();
    let error = replay.motion(&into(-44.5)).unwrap_err();
    assert!(
        error.contains("reach the chuck") && !error.contains("jaws"),
        "{error}"
    );
}

#[test]
fn a_grip_is_checked_against_the_stock_and_the_part() {
    let with = |chuck: f64, grip: [f64; 2]| {
        planned(&job(bar(), &LONG, chuck, Some(grip), json!([face()])))
    };
    // The jaws close on the bar's own radius, not another.
    let error = with(-44., [18., 15.]).err().unwrap();
    assert!(
        error.contains("parallel diameter") && error.contains("a radius between 16 and 16"),
        "{error}"
    );
    // Not past the end of the stock.
    let error = with(-44., [30., 16.]).err().unwrap();
    assert!(error.contains("the stock ends at z -62"), "{error}");
    // Something of the part is in front of the chuck clearance.
    let error = with(-1., [18., 16.]).err().unwrap();
    assert!(error.contains("in front of the chuck clearance"), "{error}");
    // A part larger, inside the jaws, than the diameter they close on.
    let mut fat = job(bar(), &LONG, -44., Some([18., 16.]), json!([face()]));
    fat.part.points[3][0] = 16.5;
    fat.part.points[4][0] = 16.5;
    let error = planned(&fat).err().unwrap();
    assert!(
        error.contains("the jaws would be inside the part"),
        "{error}"
    );
    for bad in [[0., 16.], [18., 0.], [-3., 16.]] {
        assert!(with(-44., bad).err().unwrap().contains("must be positive"));
    }
}

/// The same shaft turned around: its 30 mm diameter first, then the 20 mm
/// diameter the first chucking finished.
const LONG_TURNED: [[f64; 3]; 5] = [
    [0., 0., 0.],
    [15., 0., 0.],
    [15., -40., 0.],
    [10., -40., 0.],
    [10., -60., 0.],
];

#[test]
fn the_second_chucking_starts_from_the_stock_the_first_left() {
    let operations = json!([face(), rough(), finish()]);
    // First chucking: the bar held by 18 mm, turned to z -42.
    let first = job(bar(), &LONG, -44., Some([18., 16.]), operations.clone());
    let left = planned(&first).unwrap().stock;
    // Turned end for end: the part's chuck-side end (z -60) becomes the
    // front face (z 0), the 2 mm of bar behind it the stock to face off.
    let spec = left.carried(true, -60.).unwrap();
    assert_eq!([spec.z_min_mm, spec.z_max_mm], [-60., 2.]);
    assert_eq!([spec.bore_radius_mm, spec.outer_radius_mm], [0., 16.]);
    // It is what the first left, cell for cell, in the other order (less
    // the faced-off front, which holds nothing).
    let material: Vec<_> = left
        .cells()
        .iter()
        .filter(|c| c.outer.upper_mm > c.inner.lower_mm)
        .rev()
        .copied()
        .collect();
    let stock = TurnStock::new(spec.clone()).unwrap();
    assert_eq!(stock.cells(), &material[..]);
    radius_is(&stock, -17., 2., 16.); // the bar the jaws held
    radius_is(&stock, -39.5, -18.5, 15.); // turned in the first chucking
    radius_is(&stock, -59.5, -41.5, 10.);
    // Second chucking: gripped on the finished 20 mm diameter by 18 mm, the
    // jaw face 2 mm (the clearance) behind the shoulder.
    let carried = serde_json::to_value(&spec).unwrap();
    let second = job(
        carried.clone(),
        &LONG_TURNED,
        -42.,
        Some([18., 10.]),
        operations.clone(),
    );
    let plan = planned(&second).unwrap();
    // The stock against the part, independently of the planner: the whole
    // part is at size, both ends, and no more material is left than the
    // 0.8 mm nose's fillet at the shoulder.
    radius_is(&plan.stock, -39.5, -0.5, 15.);
    radius_is(&plan.stock, -59.5, -41.5, 10.);
    let part = std::f64::consts::PI * (15f64.powi(2) * 40. + 10f64.powi(2) * 20.);
    let [lower, upper] = plan.stock.volume();
    // (The certain bound loses the cell at each faced end and shoulder,
    // the possible bound holds the nose's fillets.)
    assert!(
        lower <= part && lower > 0.985 * part && upper >= part && upper < part + 25.,
        "{lower} {upper} {part}"
    );
    let material = material_report(&second, &plan.stock).unwrap();
    assert_eq!(material["gouge"]["definite_cells"], 0);
    assert_eq!(
        material["held"],
        json!({"z_mm": [-60., -42.], "definite_cells": 0, "possible_only_cells": 0})
    );
    let leftover: Vec<&Value> = material["findings"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|f| f["residual"] == "definite_excess")
        .collect();
    assert!(!leftover.is_empty());
    for finding in leftover {
        let z = [
            finding["z_mm"][0].as_f64().unwrap(),
            finding["z_mm"][1].as_f64().unwrap(),
        ];
        assert!(z[0] >= -41.05 && z[1] <= -40., "{finding}");
    }
    // The held end is this chucking's to leave alone, and says so.
    assert_eq!(
        plan.reports[2].left_for_another_setup_z_mm,
        vec![[-60., -40.]]
    );
    // Every planned move replays on the carried stock (as a posted program
    // read back does) and ends with the planned stock.
    let mut replay = TurnReplay::new(second.clone()).unwrap();
    let mut replayed = TurnStock::new(spec).unwrap();
    for event in &plan.events {
        if let Event::Motion { motion } = event {
            let delta = replay.motion(motion).unwrap();
            replayed.apply_move(&delta.changes, &delta.rings).unwrap();
        }
    }
    assert_eq!(replayed.cells(), plan.stock.cells());
    // A wrong stock model is refused, not planned around. The untouched
    // bar where the first chucking's stock should be: the jaws would close
    // on 32 mm, not on the 20 mm declared.
    let mut blank = bar();
    blank["z_min_mm"] = json!(-60.0);
    let error = planned(&job(
        blank,
        &LONG_TURNED,
        -42.,
        Some([18., 10.]),
        operations.clone(),
    ))
    .err()
    .unwrap();
    assert!(
        error.contains("jaws hold a parallel diameter")
            && error.contains("a radius between 16 and 16"),
        "{error}"
    );
    // A chuck face set onto the shoulder: the jaws would be on its fillet
    // and on the 30 mm diameter.
    let error = planned(&job(
        carried,
        &LONG_TURNED,
        -39.,
        Some([18., 10.]),
        operations,
    ))
    .err()
    .unwrap();
    assert!(error.contains("jaws hold a parallel diameter"), "{error}");
}

#[test]
fn a_declared_stepped_blank_is_the_stock() {
    // A forging: 34 mm diameter for 22 mm, then 24 mm.
    let blank = json!({
        "version": 1, "units": "mm", "z_min_mm": -62.0, "z_max_mm": 2.0,
        "outer_radius_mm": 17.0, "cell_mm": 0.25, "max_cells": 10000,
        "sections": [
            {"z_mm": [-62.0, -20.0], "outer_mm": [17.0, 17.0], "inner_mm": [0.0, 0.0]},
            {"z_mm": [-20.0, 2.0], "outer_mm": [12.0, 12.0], "inner_mm": [0.0, 0.0]},
        ],
    });
    let shaft = &LONG[..4];
    let mut profile = shaft.to_vec();
    profile.push([15., -40., 0.]);
    let forged = job(
        blank,
        &profile,
        -50.,
        None,
        json!([face(), rough(), finish()]),
    );
    let plan = planned(&forged).unwrap();
    radius_is(&plan.stock, -18.5, -1.5, 10.);
    radius_is(&plan.stock, -38.5, -21.5, 15.);
    // The stock started as the blank, not as a bar of its largest
    // diameter: less was there to remove.
    let mut on_bar = bar();
    on_bar["outer_radius_mm"] = json!(17.0);
    let bar_job = job(
        on_bar,
        &profile,
        -50.,
        None,
        json!([face(), rough(), finish()]),
    );
    let bar_plan = planned(&bar_job).unwrap();
    assert_eq!(plan.stock.cells()[100..], bar_plan.stock.cells()[100..]);
    let removed = |job: &TurningJob, plan: &TurnPlan| {
        TurnStock::new(job.stock.clone()).unwrap().volume()[1] - plan.stock.volume()[1]
    };
    assert!(removed(&forged, &plan) < 0.7 * removed(&bar_job, &bar_plan));
}

/// A shaft 60 mm long: a 20 mm diameter, a 30 mm collar and a 24 mm
/// diameter, 20 mm each. The collar's far shoulder faces away from the
/// tool, whichever end is held.
const A_SIDE: [[f64; 3]; 7] = [
    [0., 0., 0.],
    [10., 0., 0.],
    [10., -20., 0.],
    [15., -20., 0.],
    [15., -40., 0.],
    [12., -40., 0.],
    [12., -60., 0.],
];
/// The same shaft turned around (z becomes -60 - z).
const B_SIDE: [[f64; 3]; 7] = [
    [0., 0., 0.],
    [12., 0., 0.],
    [12., -20., 0.],
    [15., -20., 0.],
    [15., -40., 0.],
    [10., -40., 0.],
    [10., -60., 0.],
];

/// An operation with the stretch of the profile it turns.
fn between(mut operation: Value, z_from: Option<f64>, z_to: Option<f64>) -> Value {
    if let Some(z) = z_from {
        operation["z_from_mm"] = json!(z);
    }
    if let Some(z) = z_to {
        operation["z_to_mm"] = json!(z);
    }
    operation
}

/// The programmed points (x = radius, z) of an operation's moves of `kind`.
fn ends(plan: &TurnPlan, operation: &str, kind: MoveKind) -> Vec<[f64; 2]> {
    plan.events
        .iter()
        .filter_map(|e| match e {
            Event::Motion { motion } if motion.operation == operation && motion.kind == kind => {
                let (Curve::Line { end, .. } | Curve::Arc { end, .. }) = motion.curve else {
                    panic!("{motion:?}");
                };
                Some([end[0], end[2]])
            }
            _ => None,
        })
        .collect()
}

#[test]
fn roughing_and_finishing_turn_the_stretch_of_the_profile_they_are_given() {
    let held = |operations: Value| job(bar(), &A_SIDE, -44., Some([18., 16.]), operations);
    // The whole profile as the target: the insert's trailing edge cannot
    // follow the collar's far shoulder down. The finish was refused there
    // (it cut into the part); since #458 it bridges the shoulder at the
    // trailing edge's 5 degrees to the chuck clearance, and reports the
    // profile under the bridge as left for another tool, apart from what
    // the jaws hold.
    let whole = held(json!([face(), rough(), finish()]));
    let plan = planned(&whole).unwrap();
    replays(&whole, &plan);
    let report = &plan.reports[2];
    assert_eq!(report.left_for_another_setup_z_mm, vec![[-60., -42.]]);
    assert_eq!(report.left_for_another_tool_z_mm, vec![[-42., -40.]]);
    // Told to turn as far as that shoulder, both operations plan.
    let to_collar = json!([
        face(),
        between(rough(), None, Some(-40.)),
        between(finish(), None, Some(-40.))
    ]);
    let plan = planned(&held(to_collar)).unwrap();
    radius_is(&plan.stock, -18.5, -1.5, 10.);
    radius_is(&plan.stock, -39.5, -21.5, 15.);
    // Behind the bound (and the nose radius that reaches past it) the bar
    // is as it was.
    radius_is(&plan.stock, -62., -41., 16.);
    // Every pass and the finishing path end at the bound, exactly: the
    // tool tip one nose radius behind the nose centre.
    let rough_cuts = ends(&plan, "rough", MoveKind::Cut);
    assert!(
        rough_cuts.iter().all(|p| p[1] >= -40.8 - 1e-9),
        "{rough_cuts:?}"
    );
    assert!(
        rough_cuts.iter().any(|p| (p[1] + 40.8).abs() < 1e-9),
        "{rough_cuts:?}"
    );
    let last = *ends(&plan, "finish", MoveKind::Cut).last().unwrap();
    assert!(
        (last[0] - 15.).abs() < 1e-9 && (last[1] + 40.8).abs() < 1e-9,
        "{last:?}"
    );
    // The rest is reported as left for another setup: not a failure.
    for report in &plan.reports[1..] {
        assert_eq!(
            report.left_for_another_setup_z_mm,
            vec![[-60., -40.]],
            "{}",
            report.id
        );
    }
    // Refused by name: a bound behind the chuck clearance (where the jaws
    // are), bounds the wrong way round, a bound in front of the part.
    let refused = |z_from: Option<f64>, z_to: Option<f64>| {
        planned(&held(json!([face(), between(finish(), z_from, z_to)])))
            .err()
            .unwrap()
    };
    let error = refused(None, Some(-43.));
    assert!(
        error.starts_with(
            "finish: z_to_mm -43 lies behind the clearance in front of the chuck face (z -42"
        ) && error.contains("jaws hold the work"),
        "{error}"
    );
    assert!(refused(Some(-30.), Some(-20.)).contains("z_from_mm -30 must be in front of"));
    assert!(refused(None, Some(0.5)).contains("must be behind the part's front face"));
    let error = planned(&held(json!([face(), between(rough(), Some(-50.), None)])))
        .err()
        .unwrap();
    assert!(
        error.starts_with("rough: z_from_mm -50 must be in front of"),
        "{error}"
    );
}

#[test]
fn an_operation_starts_at_a_front_bound_inside_the_profile() {
    // The 20 mm end is roughed first; then the 30 mm diameter behind the
    // shoulder is roughed and finished on its own.
    let operations = json!([
        face(),
        between(rough(), None, Some(-20.)),
        {"kind": "rough", "id": "rough30", "tool": "cnmg", "depth_of_cut_mm": 2.0, "allowance_mm": 0.3,
         "feed_mm_rev": 0.25, "rpm": 1200.0, "z_from_mm": -20.0},
        between(finish(), Some(-20.), None),
    ]);
    let plan = planned(&job(bar(), &LONG, -44., Some([18., 16.]), operations)).unwrap();
    // The diameter behind the bound is finished to the chuck clearance;
    // the end in front of it keeps its roughing allowance.
    radius_is(&plan.stock, -41., -21., 15.);
    radius_is(&plan.stock, -17.5, -1.5, 10.3);
    // The second roughing's passes start a clearance in front of its
    // bound, not in front of the stock.
    let rapids = ends(&plan, "rough30", MoveKind::Rapid);
    assert!(
        rapids.iter().any(|p| (p[1] - (-18. - 0.8)).abs() < 1e-9),
        "{rapids:?}"
    );
    let cuts = ends(&plan, "rough30", MoveKind::Cut);
    assert!(
        !cuts.is_empty() && cuts.iter().all(|p| (p[1] + 42.8).abs() < 1e-9),
        "{cuts:?}"
    );
    // The finish feeds in radially at its bound and follows the path from
    // there: its first cut ends at the chuck clearance, on the diameter.
    let entry = ends(&plan, "finish", MoveKind::Plunge);
    assert_eq!(entry.len(), 1);
    assert!(
        (entry[0][0] - 15.).abs() < 1e-9 && (entry[0][1] + 20.8).abs() < 1e-9,
        "{entry:?}"
    );
    let cuts = ends(&plan, "finish", MoveKind::Cut);
    assert!(
        cuts.iter()
            .all(|p| (p[0] - 15.).abs() < 1e-9 && p[1] >= -42.8 - 1e-9),
        "{cuts:?}"
    );
    // Both ends of the profile it did not turn are reported.
    assert_eq!(
        plan.reports[3].left_for_another_setup_z_mm,
        vec![[-60., -42.], [-20., 0.]]
    );
    assert_eq!(
        plan.reports[1].left_for_another_setup_z_mm,
        vec![[-60., -20.]]
    );
    // A bounded operation reports what it left without a grip too.
    let mut short = LONG[..4].to_vec();
    short.push([15., -40., 0.]);
    let plain = job(
        bar(),
        &short,
        -50.,
        None,
        json!([face(), between(rough(), None, Some(-30.))]),
    );
    assert_eq!(
        planned(&plain).unwrap().reports[1].left_for_another_setup_z_mm,
        vec![[-40., -30.]]
    );
}

#[test]
fn a_stepped_shaft_is_turned_in_two_chuckings() {
    // First chucking: the sawn bar in the jaws by 18 mm. Faced, then the
    // 20 mm end and the collar roughed and finished as far as the collar's
    // far shoulder.
    let first = job(
        bar(),
        &A_SIDE,
        -44.,
        Some([18., 16.]),
        json!([
            face(),
            between(rough(), None, Some(-40.)),
            between(finish(), None, Some(-40.))
        ]),
    );
    let first_plan = planned(&first).unwrap();
    let after_first = material_report(&first, &first_plan.stock).unwrap();
    assert_eq!(after_first["gouge"]["definite_cells"], 0);
    // The other end is still the bar: leftover, behind the chuck face.
    assert!(
        after_first["held"]["definite_cells"].as_u64().unwrap() > 50,
        "{}",
        after_first["held"]
    );
    // Second chucking: the part turned around (the old z -60 is the new
    // front face), its stock what the first left, gripped on the finished
    // 20 mm diameter by 15 mm with 5 mm of it in front of the jaws.
    let left = first_plan.stock.carried(true, -60.).unwrap();
    let stock = TurnStock::new(left.clone()).unwrap();
    let material: Vec<_> = first_plan
        .stock
        .cells()
        .iter()
        .filter(|c| c.outer.upper_mm > c.inner.lower_mm)
        .rev()
        .copied()
        .collect();
    assert_eq!(stock.cells(), &material[..]);
    let second = job(
        serde_json::to_value(&left).unwrap(),
        &B_SIDE,
        -45.,
        Some([15., 10.]),
        json!([
            face(),
            between(rough(), None, Some(-20.)),
            between(finish(), None, Some(-20.))
        ]),
    );
    let plan = planned(&second).unwrap();
    // Faced to length and the other end turned: the stock is the part,
    // end to end, checked here against the drawing's own numbers.
    for (i, c) in plan.stock.cells().iter().enumerate() {
        assert!(
            plan.stock.bin(i)[0] < 0. || c.outer.upper_mm == 0.,
            "faced to length: {c:?}"
        );
    }
    radius_is(&plan.stock, -18.5, -0.5, 12.);
    radius_is(&plan.stock, -39.5, -20.5, 15.);
    radius_is(&plan.stock, -59.5, -41.5, 10.);
    let part = std::f64::consts::PI * 20. * (12f64.powi(2) + 15f64.powi(2) + 10f64.powi(2));
    let [lower, upper] = plan.stock.volume();
    // (The certain bound loses the cell at each faced end and shoulder,
    // the possible bound holds the nose's fillets.)
    assert!(
        lower <= part && lower > 0.985 * part && upper >= part && upper < part + 100.,
        "{lower} {upper} {part}"
    );
    // The material check agrees: no gouge, and leftover only in the two
    // fillets the 0.8 mm nose leaves at the shoulders it cut toward; none
    // of it behind the chuck face.
    let report = material_report(&second, &plan.stock).unwrap();
    assert_eq!(report["gouge"]["definite_cells"], 0);
    assert_eq!(
        report["held"],
        json!({"z_mm": [-60., -45.], "definite_cells": 0, "possible_only_cells": 0})
    );
    for finding in report["findings"].as_array().unwrap() {
        if finding["residual"] != "definite_excess" {
            continue;
        }
        let z = [
            finding["z_mm"][0].as_f64().unwrap(),
            finding["z_mm"][1].as_f64().unwrap(),
        ];
        assert!(
            (z[0] >= -41.05 && z[1] <= -40.) || (z[0] >= -20. && z[1] <= -18.95),
            "{finding}"
        );
    }
    // No programmed point of the second chucking is behind the clearance
    // in front of the jaws (z -43), and none of its cuts behind its bound.
    for operation in ["face", "rough", "finish"] {
        for kind in [
            MoveKind::Rapid,
            MoveKind::Cut,
            MoveKind::Plunge,
            MoveKind::Retract,
        ] {
            for p in ends(&plan, operation, kind) {
                assert!(p[1] >= -20.8 - 1e-9, "{operation} {kind:?} {p:?}");
            }
        }
    }
    // A cut that would reach the jaws is refused by name: turning on to
    // the diameter they hold, and a groove under them.
    let reach = |operations: Value| {
        planned(&job(
            serde_json::to_value(&left).unwrap(),
            &B_SIDE,
            -45.,
            Some([15., 10.]),
            operations,
        ))
        .err()
        .unwrap()
    };
    let error = reach(json!([face(), between(finish(), None, Some(-44.))]));
    assert!(
        error.contains("z_to_mm -44 lies behind the clearance in front of the chuck face")
            && error.contains("jaws hold the work"),
        "{error}"
    );
    let groove = json!({"kind": "groove", "id": "groove", "tool": "cnmg", "z_from_mm": -50.0,
        "z_to_mm": -53.0, "bottom_radius_mm": 8.0, "feed_mm_rev": 0.05, "rpm": 800.0});
    let error = reach(json!([groove]));
    assert!(
        error.contains("behind the chuck face (z -45)") && error.contains("jaws hold"),
        "{error}"
    );
}

/// A bar `radius` thick for the collar shaft: 2 mm to face off, 17 mm
/// behind the part for the jaws (the chuck face at z -67).
fn shelf_bar(radius: f64) -> Value {
    json!({
        "version": 1, "units": "mm", "z_min_mm": -77.0, "z_max_mm": 2.0,
        "outer_radius_mm": radius, "cell_mm": 0.25, "max_cells": 10000,
    })
}

/// An operation's motions, in order.
fn motions<'a>(plan: &'a TurnPlan, operation: &str) -> Vec<&'a Motion> {
    plan.events
        .iter()
        .filter_map(|e| match e {
            Event::Motion { motion } if motion.operation == operation => Some(motion),
            _ => None,
        })
        .collect()
}

/// A straight motion's programmed ends, each (x = radius, z).
fn line(motion: &Motion) -> [[f64; 2]; 2] {
    let Curve::Line { start, end } = motion.curve else {
        panic!("{motion:?}");
    };
    [[start[0], start[2]], [end[0], end[2]]]
}

#[test]
fn a_finish_that_ends_against_standing_stock_feeds_out_along_x() {
    // The collar shaft's first chucking from the bar on the shelf: 45 mm
    // for a 30 mm collar (#425). Roughing to the collar's far shoulder
    // leaves a wall 7.5 mm high at the bound.
    let to_collar = || {
        json!([
            face(),
            between(rough(), None, Some(-40.)),
            between(finish(), None, Some(-40.))
        ])
    };
    let first = job(shelf_bar(22.5), &A_SIDE, -67., None, to_collar());
    let plan = planned(&first).unwrap();
    // The finishing path ends at the bound on the collar; from there one
    // feed move, along X only, to the safe radius: the tool tip a
    // clearance (2 mm) above the bar. It is a cutting move at the
    // operation's feed (0.1 mm/rev at 1500 rpm), not a rapid.
    let finish_moves = motions(&plan, "finish");
    let at = finish_moves
        .iter()
        .position(|m| m.kind == MoveKind::Retract)
        .unwrap();
    let out = finish_moves[at];
    assert_eq!(finish_moves[at - 1].kind, MoveKind::Cut);
    let [from, to] = line(out);
    assert!(
        (from[0] - 15.).abs() < 1e-9 && (from[1] + 40.8).abs() < 1e-9,
        "{out:?}"
    );
    assert!(
        to[1] == from[1] && (to[0] - 24.5).abs() < 1e-9,
        "the feed out goes straight up the wall to 2 mm above the bar: {out:?}"
    );
    assert!(
        (out.feed_mm_min.unwrap() - 150.).abs() < 1e-9,
        "at the finishing feed: {out:?}"
    );
    assert_eq!(
        finish_moves
            .iter()
            .filter(|m| m.kind == MoveKind::Retract)
            .count(),
        1
    );
    // Only then the rapids, and every one of them stays a clearance above
    // the bar it was (22.5 mm): none runs along the wall. Stated from the
    // bar's own radius, not from the planner's stock.
    let after = &finish_moves[at + 1..];
    assert!(!after.is_empty() && after.iter().all(|m| m.kind == MoveKind::Rapid));
    for rapid in after {
        for p in line(rapid) {
            assert!(p[0] >= 24.5 - 1e-9, "{rapid:?}");
        }
    }
    // No rapid of the program goes behind the bound, where the bar stands.
    for event in &plan.events {
        let Event::Motion { motion } = event else {
            continue;
        };
        if motion.kind == MoveKind::Rapid {
            for p in line(motion) {
                assert!(p[1] >= -40.8 - 1e-9, "{motion:?}");
            }
        }
    }
    // What is left: the two diameters at size, the bar behind the bound as
    // it was (the feed out took nothing off it), no gouge.
    radius_is(&plan.stock, -18.5, -1.5, 10.);
    radius_is(&plan.stock, -39.5, -21.5, 15.);
    radius_is(&plan.stock, -77., -41., 22.5);
    let report = material_report(&first, &plan.stock).unwrap();
    assert_eq!(report["gouge"]["definite_cells"], 0);
    assert_eq!(
        plan.reports[2].left_for_another_setup_z_mm,
        vec![[-60., -40.]]
    );

    // The second chucking starts from that stock: turned around, held on
    // the finished 20 mm diameter, the 17 mm the jaws held faced off and
    // the 24 mm end turned up to the collar.
    let left = plan.stock.carried(true, -60.).unwrap();
    let second = job(
        serde_json::to_value(&left).unwrap(),
        &B_SIDE,
        -45.,
        Some([15., 10.]),
        json!([
            face(),
            between(rough(), None, Some(-20.)),
            between(finish(), None, Some(-20.))
        ]),
    );
    let turned = planned(&second).unwrap();
    radius_is(&turned.stock, -18.5, -0.5, 12.);
    radius_is(&turned.stock, -39.5, -20.5, 15.);
    radius_is(&turned.stock, -59.5, -41.5, 10.);
    let report = material_report(&second, &turned.stock).unwrap();
    assert_eq!(report["gouge"]["definite_cells"], 0);
    assert_eq!(
        report["held"],
        json!({"z_mm": [-60., -45.], "definite_cells": 0, "possible_only_cells": 0})
    );

    // Where no stock stands beside the nose a clearance out, the exit is
    // the one clearance it always was: a bar 1 mm over the collar, and an
    // operation without bounds.
    for (stock, operations) in [
        (shelf_bar(16.), to_collar()),
        (shelf_bar(22.5), json!([face(), rough(), finish()])),
    ] {
        let short = [A_SIDE[0], A_SIDE[1], A_SIDE[2], A_SIDE[3], A_SIDE[4]];
        let bounded = operations[2].get("z_to_mm").is_some();
        let profile: &[[f64; 3]] = if bounded { &A_SIDE } else { &short };
        let plan = planned(&job(stock, profile, -67., None, operations)).unwrap();
        let retracts: Vec<_> = motions(&plan, "finish")
            .into_iter()
            .filter(|m| m.kind == MoveKind::Retract)
            .collect();
        assert_eq!(retracts.len(), 1);
        let [from, to] = line(retracts[0]);
        assert!(
            to[1] == from[1] && (from[0] - 15.).abs() < 1e-9 && (to[0] - 17.).abs() < 1e-9,
            "{:?}",
            retracts[0]
        );
    }

    // Without bounds too: the jaws on a bar well over the part, the path
    // ending at the chuck clearance against the bar that stands there.
    let held = job(
        json!({
            "version": 1, "units": "mm", "z_min_mm": -62.0, "z_max_mm": 2.0,
            "outer_radius_mm": 22.5, "cell_mm": 0.25, "max_cells": 10000,
        }),
        &LONG,
        -44.,
        Some([18., 22.5]),
        json!([face(), rough(), finish()]),
    );
    let plan = planned(&held).unwrap();
    let retract = motions(&plan, "finish")
        .into_iter()
        .find(|m| m.kind == MoveKind::Retract)
        .unwrap();
    let [from, to] = line(retract);
    assert!(
        (from[1] + 42.8).abs() < 1e-9 && to[1] == from[1] && (to[0] - 24.5).abs() < 1e-9,
        "{retract:?}"
    );
}

/// The collar shaft's bar from #425: 45 mm diameter, 79 mm long.
fn bar45() -> Value {
    json!({
        "version": 1, "units": "mm", "z_min_mm": -77.0, "z_max_mm": 2.0,
        "outer_radius_mm": 22.5, "cell_mm": 0.25, "max_cells": 10000,
    })
}

#[test]
fn a_front_bound_behind_stock_not_turned_is_refused_by_name_before_any_move() {
    // #427: the collar shaft from a 45 mm bar, faced, then roughed from
    // z -20 to z -40 with the 20 mm end in front of z -20 not turned.
    let collar = |operations: Value| job(bar45(), &A_SIDE, -67., None, operations);
    let rough30 = || {
        let mut op = between(rough(), Some(-20.), Some(-40.));
        op["id"] = json!("rough30");
        op
    };
    let error = planned(&collar(json!([face(), rough30()]))).err().unwrap();
    // Its first pass (the nose centre one depth of cut under the bar's
    // top, at r 21.3) is the one refused; the bar stands at 22.5 from the
    // bound to the faced front.
    assert!(
        error.starts_with(
            "rough30: the roughing pass at radius 21.300 (the nose centre) behind z_from_mm -20 cannot be reached: the stock in front of z_from_mm stands up to radius 22.500 between z -20 and z 0,"
        ),
        "{error}"
    );
    assert!(
        error.contains("at z -18, and is reached by a rapid down to its level")
            && error.ends_with(
                "Rough the stretch in front of z -20 first (a TurnRough with z_to_mm -20 before this one), or give a z_from_mm where the stock in front is already turned down"
            ),
        "{error}"
    );
    // Partly turned in front (to z -10): the stock still standing is named.
    let error = planned(&collar(json!([
        face(),
        between(rough(), None, Some(-10.)),
        rough30()
    ])))
    .err()
    .unwrap();
    assert!(
        error.starts_with("rough30: the roughing pass at radius 21.300")
            && error.contains("stands up to radius 22.500 between z -20 and z -10.75,"),
        "{error}"
    );
    // Roughed in front first, as the refusal says: the same operation plans,
    // and its passes start a clearance in front of the bound.
    let plan = planned(&collar(json!([
        face(),
        between(rough(), None, Some(-20.)),
        rough30()
    ])))
    .unwrap();
    let rapids = ends(&plan, "rough30", MoveKind::Rapid);
    assert!(
        rapids.iter().any(|p| (p[1] - (-18. - 0.8)).abs() < 1e-9),
        "{rapids:?}"
    );
    radius_is(&plan.stock, -39.5, -21.5, 15.3);
}

#[test]
fn a_front_bound_at_a_larger_diameter_leaves_what_lies_below_it() {
    // The 24 mm end behind the 30 mm collar, roughed from the collar's far
    // shoulder after the collar was turned: the collar itself stands in
    // front of the passes that would reach the 24 mm diameter, within the
    // clearance in front of the bound where the passes start (#447). Those
    // passes cannot enter the window without crossing the collar and are
    // not cut; the ones above the collar are. What lies below the collar
    // is reported left for another tool (#458: before, it was joined with
    // the rest of the profile in front, left for another operation).
    let operations = json!([
        face(),
        between(rough(), None, Some(-40.)),
        {"kind": "rough", "id": "rough24", "tool": "cnmg", "depth_of_cut_mm": 2.0, "allowance_mm": 0.3,
         "feed_mm_rev": 0.25, "rpm": 1200.0, "z_from_mm": -40.0},
    ]);
    let j = job(bar45(), &A_SIDE, -67., None, operations);
    let plan = planned(&j).unwrap();
    let cuts = ends(&plan, "rough24", MoveKind::Cut);
    // The collar's offset: 15 + 0.3 + 0.8, the tool tip 0.8 inside it.
    assert!(
        !cuts.is_empty() && cuts.iter().all(|p| p[0] >= 15.3 - 1e-6),
        "{cuts:?}"
    );
    replays(&j, &plan);
    assert_eq!(
        plan.reports[2].left_for_another_setup_z_mm,
        vec![[-40., 0.]]
    );
    assert_eq!(
        plan.reports[2].left_for_another_tool_z_mm,
        vec![[-60., -40.]]
    );
}

#[test]
fn a_front_bound_behind_a_larger_diameter_names_the_part_in_front() {
    // The same 24 mm end roughed from 5 mm behind the collar: the passes
    // start in front of the bound on the 24 mm diameter, behind the
    // collar, and the stock the first roughing left there (it could not
    // reach under the collar) stands above the pass that reaches the
    // diameter. Its rapid down is refused by name, the collar named as the
    // part standing in front.
    let operations = json!([
        face(),
        between(rough(), None, Some(-45.)),
        {"kind": "rough", "id": "rough24", "tool": "cnmg", "depth_of_cut_mm": 2.0, "allowance_mm": 0.3,
         "feed_mm_rev": 0.25, "rpm": 1200.0, "z_from_mm": -45.0},
    ]);
    let error = planned(&job(bar45(), &A_SIDE, -67., None, operations))
        .err()
        .unwrap();
    assert!(
        error.starts_with("rough24: the roughing pass at radius ")
            && error.contains("behind z_from_mm -45 cannot be reached")
            && error.contains(
                "and the part itself stands there up to radius 15 (15.300 with allowance_mm 0.3): no axial pass from the front reaches behind it. Turn that stretch from the part's other end (a second chucking), or groove it (TurnGroove)"
            ),
        "{error}"
    );
}

/// A barrel tapered toward the chuck (#447): radius 14 at its front face
/// (z 0), 11 at z -75, r = 14 + 0.04 z.
const BARREL: [[f64; 3]; 3] = [[0., 0., 0.], [14., 0., 0.], [11., -75., 0.]];

/// The barrel's bar (30 mm, z -92 to 2) and job: chuck face at z -82, an
/// 80 degree insert with a 0.4 mm nose, faced to z 0 and then roughed.
fn barrel(rough: Value) -> TurningJob {
    let bar = json!({
        "version": 1, "units": "mm", "z_min_mm": -92.0, "z_max_mm": 2.0,
        "outer_radius_mm": 15.0, "cell_mm": 0.25, "max_cells": 10000,
    });
    let mut face = face();
    face["tool"] = json!("ccmt");
    let mut rough = rough;
    rough["tool"] = json!("ccmt");
    job_with(
        rhombic("ccmt", 9.7, 0.4, 16.),
        bar,
        &BARREL,
        -82.,
        None,
        json!([face, rough]),
    )
}

/// The plan's moves replayed independently on the setup's stock: each is
/// taken, and the replayed stock is the planned one, with no gouge.
fn replays(j: &TurningJob, plan: &TurnPlan) {
    let mut replay = TurnReplay::new(j.clone()).unwrap();
    let mut replayed = TurnStock::new(j.stock.clone()).unwrap();
    for event in &plan.events {
        if let Event::Motion { motion } = event {
            let delta = replay.motion(motion).unwrap();
            replayed.apply_move(&delta.changes, &delta.rings).unwrap();
        }
    }
    assert_eq!(replayed.cells(), plan.stock.cells());
    let material = material_report(j, &replayed).unwrap();
    assert_eq!(material["gouge"]["definite_cells"], 0, "{material}");
}

/// How far the stock stands over the barrel (r = 14 + 0.04 z) between z0
/// and z1, at most: each bin's outer bound less the part's largest radius
/// over the bin (at its front end).
fn over_barrel(stock: &TurnStock, z0: f64, z1: f64) -> f64 {
    let mut worst = f64::NEG_INFINITY;
    for (i, c) in stock.cells().iter().enumerate() {
        let [a, b] = stock.bin(i);
        if a >= z0 && b <= z1 {
            worst = worst.max(c.outer.upper_mm - (14. + 0.04 * b));
        }
    }
    assert!(worst.is_finite(), "no bins between z {z0} and z {z1}");
    worst
}

/// The rough's moves: kind, then the tool tip's radius and z from -> to.
fn listed(plan: &TurnPlan, operation: &str) -> Vec<String> {
    motions(plan, operation)
        .iter()
        .map(|m| {
            let [from, to] = line(m);
            format!(
                "{:?} {:.6} {:.6} -> {:.6} {:.6}",
                m.kind, from[0], from[1], to[0], to[1]
            )
        })
        .collect()
}

#[test]
fn the_barrel_is_roughed_behind_its_front_face() {
    // #450: the passes below the front corner (nose centre 13.4 and 11.7)
    // were stopped at the front face's offset and left the bar over the
    // whole taper (up to 15 - 11 = 4 mm). Each now goes on along the
    // profile, over the corner and down the taper to its level (a stock
    // removal cycle of type II), then along its level to the chuck
    // clearance.
    let j = barrel(rough());
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    assert!(plan.reports[1].left_for_another_setup_z_mm.is_empty());
    assert_eq!(plan.reports[1].passes, 2);
    // At most the allowance plus one depth of cut over the taper; in fact
    // the second pass follows the taper to its end, so the allowance (and
    // the stock model's bin) is all that is left.
    let over = over_barrel(&plan.stock, -75., 0.);
    assert!(over <= 0.3 + 2. + 1e-6, "{over}");
    assert!(over <= 0.3 + 0.04 * 0.25 + 1e-6, "{over}");
    // Every pass starts as before: down at the clearance in front of the
    // stock, cut to the front face's offset (z 0.7, the tip at 0.3).
    let moves = listed(&plan, "rough");
    assert_eq!(moves[..4], BARREL_ROUGH[..4]);
    let ends = ends(&plan, "rough", MoveKind::Cut);
    // ...then up the face, over the corner, down the taper to the pass
    // (the nose centre at 13.4, where the taper's offset 14.7006 + 0.04 z
    // is: z -32.514; the tip 0.4 lower and 0.4 toward the chuck) and along
    // it to the chuck clearance (z -80, the tip at -80.4).
    assert!(
        ends.iter()
            .any(|p| (p[0] - 13.).abs() < 1e-9 && (p[1] + 32.914).abs() < 0.01),
        "{ends:?}"
    );
    assert!(
        ends.iter()
            .any(|p| (p[0] - 13.).abs() < 1e-9 && (p[1] + 80.4).abs() < 1e-9),
        "{ends:?}"
    );
    // Its way down is at feed along the path, never a rapid into the
    // stock: every rapid of the rough is in front of the stock, above the
    // bar, or straight out from where a pass retracted (the move checks and
    // the replay above refuse a rapid that touches the stock).
    for m in motions(&plan, "rough") {
        if m.kind == MoveKind::Rapid {
            let [from, to] = line(m);
            assert!(
                [from, to].iter().all(|p| p[0] >= 15. || p[1] >= 2.)
                    || (from[1] == to[1] && to[0] > from[0]),
                "{m:?}"
            );
        }
    }
}

#[test]
fn a_bounded_rough_behind_a_larger_front_goes_over_it_along_the_profile() {
    // #447 left the window's taper (below the front corner's offset, 14.7)
    // unturned and reported it; its one pass (the nose centre at
    // r(-10) + 0.3 + 0.4 = 14.3) now goes over the corner and down the
    // taper to the window's end (#450).
    for (z_from, left) in [
        (0., vec![[-75., -10.]]),
        (-1., vec![[-75., -10.], [-1., 0.]]),
    ] {
        let j = barrel(between(rough(), Some(z_from), Some(-10.)));
        let plan = planned(&j).unwrap_or_else(|e| panic!("z_from {z_from}: {e}"));
        assert_eq!(plan.reports[1].passes, 1, "z_from {z_from}");
        replays(&j, &plan);
        let over = over_barrel(&plan.stock, -9.75, 0.);
        assert!(over <= 0.3 + 2. + 1e-6, "z_from {z_from}: {over}");
        assert_eq!(
            plan.reports[1].left_for_another_setup_z_mm, left,
            "z_from {z_from}"
        );
    }
    // Ending at -10 only: the same, from in front of the stock.
    let j = barrel(between(rough(), None, Some(-10.)));
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    assert!(over_barrel(&plan.stock, -9.75, 0.) <= 0.3 + 2. + 1e-6);
    assert_eq!(
        plan.reports[1].left_for_another_setup_z_mm,
        vec![[-75., -10.]]
    );
}

/// The barrel's job with another profile and tool.
fn cone(profile: &[[f64; 3]], tool: Value, rough: Value) -> TurningJob {
    let mut j = barrel(rough);
    let tool: crate::turning::ops::TurnToolSetting = serde_json::from_value(tool).unwrap();
    j.tools = vec![tool];
    j.part = serde_json::from_value(json!({"points": profile})).unwrap();
    j
}

#[test]
fn a_descent_steeper_than_the_insert_follows_is_left_and_a_sharper_insert_roughs_it() {
    // A cone falling 30 degrees toward the chuck behind its front face
    // (r 14 to 11 over z 0 to -5.196), then a diameter. The 80 degree
    // insert on its 95 degree holder trails the nose at 180 - 95 - 80 = 5
    // degrees: it cannot follow that cone down, so no pass goes over the
    // front (planning one would cut into the part). The passes stop at the
    // front face as type I passes do, and what lies behind it is left for
    // another tool: reported, with bounds or without (#458). Stopped in
    // front of the faced end they cut nothing, and are not made (#468:
    // each was once fed from the clearance to the face's allowance, in
    // air).
    let profile = [
        [0., 0., 0.],
        [14., 0., 0.],
        [11., -5.196, 0.],
        [11., -60., 0.],
    ];
    let j = cone(&profile, rhombic("ccmt", 9.7, 0.4, 16.), rough());
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    let moves = listed(&plan, "rough");
    assert!(ends(&plan, "rough", MoveKind::Cut).is_empty(), "{moves:?}");
    assert_eq!(plan.reports[1].passes, 0);
    assert_eq!(plan.reports[1].left_for_another_tool_z_mm, vec![[-60., 0.]]);
    let j = cone(
        &profile,
        rhombic("ccmt", 9.7, 0.4, 16.),
        between(rough(), None, Some(-60.)),
    );
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    // Left for another tool (#458), not another chucking: the window is
    // the whole profile.
    assert!(plan.reports[1].left_for_another_setup_z_mm.is_empty());
    assert_eq!(plan.reports[1].left_for_another_tool_z_mm, vec![[-60., 0.]]);
    // A 35 degree insert on a 93 degree holder trails at 52 degrees: the
    // same cone is roughed down to its allowance plus one depth of cut.
    let j = cone(
        &profile,
        rhombic_at("ccmt", 35., 93., 11., 0.4, 16.),
        rough(),
    );
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    for (i, c) in plan.stock.cells().iter().enumerate() {
        let [a, b] = plan.stock.bin(i);
        if a >= -60. && b <= 0. {
            let part = if b >= -5.196 {
                14. + 3. / 5.196 * b
            } else {
                11.
            };
            assert!(c.outer.upper_mm - part <= 2.3 + 1e-6, "z {a}..{b}: {c:?}");
        }
    }
}

/// The unbounded barrel rough's first moves (kind, then the tool tip's
/// radius and z from -> to) before #450: the first pass (nose centre at
/// 13.4, below the front corner's 14.7) stops where it meets the front
/// face's offset, at z 0.7 (the tip at 0.3). The pass still starts so.
const BARREL_ROUGH: [&str; 4] = [
    "Rapid -0.400000 2.000000 -> 17.000000 2.000000",
    "Rapid 17.000000 2.000000 -> 17.000000 3.600000",
    "Rapid 17.000000 3.600000 -> 13.000000 3.600000",
    "Cut 13.000000 3.600000 -> 13.000000 0.300000",
];

/// The barrel with a round groove (#458): a circle of radius 1 about r 13,
/// z -35 cut out of it, between where the circle meets the taper.
fn grooved_barrel() -> Vec<[f64; 3]> {
    // Where r = 14 + 0.04 z meets the circle: w = z + 35 solves
    // w^2 + (0.04 w - 0.4)^2 = 1.
    let (a, b, c) = (1. + 0.04f64.powi(2), -2. * 0.04 * 0.4, 0.4f64.powi(2) - 1.);
    let root = (b * b - 4. * a * c).sqrt();
    let front = -35. + (-b + root) / (2. * a);
    let back = -35. + (-b - root) / (2. * a);
    let r = |z: f64| 14. + 0.04 * z;
    // Clockwise (in (z, r)) under the circle's centre, from the front edge
    // to the back one.
    let angle = |z: f64| (r(z) - 13.).atan2(z + 35.);
    let sweep = angle(back) - angle(front);
    vec![
        [0., 0., 0.],
        [14., 0., 0.],
        [r(front), front, (sweep / 4.).tan()],
        [r(back), back, 0.],
        [11., -75., 0.],
    ]
}

/// The barrel's bar and chuck with `profile`, faced, roughed and finished
/// by `tool` (its id "t").
fn turned_with(profile: &[[f64; 3]], tool: Value) -> TurningJob {
    let bar = json!({
        "version": 1, "units": "mm", "z_min_mm": -92.0, "z_max_mm": 2.0,
        "outer_radius_mm": 15.0, "cell_mm": 0.25, "max_cells": 10000,
    });
    let mut operations = vec![face(), rough(), finish()];
    for op in &mut operations {
        op["tool"] = json!("t");
    }
    job_with(tool, bar, profile, -82., None, json!(operations))
}

/// CCMT 09T304 (80 degrees, 9.7 mm edge, 0.4 mm nose) in an SCLCR holder
/// (95 degrees).
fn sclcr() -> Value {
    rhombic_at("t", 80., 95., 9.7, 0.4, 16.)
}

/// DCMT 11T304 (55 degrees, 11.6 mm edge, 0.4 mm nose) in an SDJCR holder
/// (93 degrees).
fn sdjcr() -> Value {
    rhombic_at("t", 55., 93., 11.6, 0.4, 16.)
}

#[test]
fn a_groove_the_insert_cannot_follow_is_bridged_and_left_for_another_tool() {
    let profile = grooved_barrel();
    let segments = crate::turning::profile::TurnProfile {
        points: profile.clone(),
    }
    .segments()
    .unwrap();
    let crate::turning::profile::Seg::Arc { c, .. } = segments[2] else {
        panic!("{segments:?}");
    };
    assert!(
        (c[0] + 35.).abs() < 1e-9 && (c[1] - 13.).abs() < 1e-9,
        "{c:?}"
    );
    let [front, back] = [profile[2][1], profile[3][1]];
    let mut left = vec![];
    for tool in [sclcr(), sdjcr()] {
        let j = turned_with(&profile, tool);
        // #458: the finish followed the whole nose-centre offset, down into
        // the groove where the insert cannot follow, and was refused.
        let plan = planned(&j).unwrap();
        replays(&j, &plan);
        let report = &plan.reports[2];
        assert_eq!(report.id, "finish");
        // Nothing is left for another chucking; the groove is left for
        // another tool: from its front edge, where the bridge leaves the
        // profile, to where the bridge comes down on it again.
        assert!(report.left_for_another_setup_z_mm.is_empty());
        let groove = report.left_for_another_tool_z_mm.clone();
        assert_eq!(groove.len(), 1, "{groove:?}");
        let [lo, hi] = groove[0];
        assert!((hi - front).abs() < 1e-9, "{groove:?}");
        assert!(lo > back - 1. && lo < front, "{groove:?}");
        // The rest of the taper is finished: in front of the groove and
        // behind it, the bar stands over the part by no more than the
        // taper's rise over one stock bin.
        let over = |z0: f64, z1: f64| over_barrel(&plan.stock, z0, z1);
        assert!(
            over(front + 0.5, -0.5) <= 0.04 * 0.25 + 2e-3,
            "{}",
            over(front + 0.5, -0.5)
        );
        assert!(
            over(-74.5, back - 1.5) <= 0.04 * 0.25 + 2e-3,
            "{}",
            over(-74.5, back - 1.5)
        );
        left.push([lo, hi]);
    }
    // The sharper insert leaves no more of the groove than the CCMT.
    assert!(
        left[1][0] >= left[0][0] && left[1][1] <= left[0][1],
        "{left:?}"
    );
}

/// FNV-1a of an operation's motions as their exact debug text, and how
/// many there are: a plan's fingerprint.
fn fingerprint(plan: &TurnPlan) -> (usize, u64) {
    let mut hash = 0xcbf29ce484222325u64;
    let mut n = 0;
    for event in &plan.events {
        if let Event::Motion { motion } = event {
            n += 1;
            for byte in format!("{} {:?} {:?}", motion.operation, motion.kind, motion.curve).bytes()
            {
                hash ^= u64::from(byte);
                hash = hash.wrapping_mul(0x100000001b3);
            }
        }
    }
    (n, hash)
}

#[test]
fn a_profile_the_insert_follows_wholly_is_planned_as_before() {
    // #458 only changes a path the insert cannot follow: these plans'
    // moves are, bit for bit, what they were before it.
    let cases = [
        ("barrel sclcr", turned_with(&BARREL, sclcr())),
        ("barrel sdjcr", turned_with(&BARREL, sdjcr())),
        (
            "long cnmg",
            job(bar(), &LONG, -70., None, json!([face(), rough(), finish()])),
        ),
        (
            "a side to the collar",
            job(
                bar(),
                &A_SIDE,
                -44.,
                Some([18., 16.]),
                json!([
                    face(),
                    between(rough(), None, Some(-40.)),
                    between(finish(), None, Some(-40.))
                ]),
            ),
        ),
    ];
    let mut got = vec![];
    for (name, j) in &cases {
        let plan = planned(j).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert!(
            plan.reports
                .iter()
                .all(|r| r.left_for_another_tool_z_mm.is_empty()),
            "{name}"
        );
        got.push((*name, fingerprint(&plan)));
    }
    // The fingerprints hash the moves' f64 bits, recorded on Linux x86-64
    // before #458. Other platforms' maths libraries may round the
    // planner's trigonometry differently in the last bits (Windows gives
    // other values), so the recorded values are held there only.
    // Everywhere, a path the
    // insert follows wholly is returned by `finish_reach` as the very
    // segments it was given (its early return), and nothing is left.
    if cfg!(all(target_os = "linux", target_arch = "x86_64")) {
        assert_eq!(got, AS_BEFORE);
    }
}

/// The fingerprints of the plans above, from before #458.
const AS_BEFORE: [(&str, (usize, u64)); 4] = [
    ("barrel sclcr", (98, 5128824428424117692)),
    ("barrel sdjcr", (98, 5128824428424117692)),
    ("long cnmg", (38, 8449726938701209623)),
    ("a side to the collar", (38, 11280587137284529687)),
];

/// The barrel's stock left over the part's offset by the allowance, at
/// most, between z0 and z1, outside the z ranges `skip`: each bin's outer
/// bound less the cone's radius at its front end and the allowance.
fn over_allowance(stock: &TurnStock, z0: f64, z1: f64, skip: &[[f64; 2]]) -> f64 {
    let mut worst = f64::NEG_INFINITY;
    for (i, c) in stock.cells().iter().enumerate() {
        let [a, b] = stock.bin(i);
        if a >= z0 && b <= z1 && !skip.iter().any(|s| b > s[0] && a < s[1]) {
            worst = worst.max(c.outer.upper_mm - (14. + 0.04 * b) - 0.3);
        }
    }
    assert!(worst.is_finite(), "no bins between z {z0} and z {z1}");
    worst
}

#[test]
fn the_barrel_is_roughed_down_its_taper_and_nothing_is_reported_left() {
    // #463's barrel with its tool as named there: a CCMT 09T304 (80
    // degrees, 0.4 mm nose) in an SCLCR holder (95 degrees, trailing at 5
    // degrees), depth of cut 2, allowance 0.3. The taper falls at 2.3
    // degrees: roughed (#450), and not reported left.
    let j = cone(
        &BARREL,
        rhombic_at("ccmt", 80., 95., 9.7, 0.4, 16.),
        rough(),
    );
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    let report = &plan.reports[1];
    assert!(report.left_for_another_tool_z_mm.is_empty(), "{report:?}");
    assert!(report.left_for_another_setup_z_mm.is_empty(), "{report:?}");
    let over = over_allowance(&plan.stock, -75., 0., &[]);
    assert!(over <= 2. + 1e-6, "{over}");
}

#[test]
fn a_groove_behind_the_front_is_bridged_and_the_taper_behind_it_roughed() {
    // #463: the barrel with an R1 groove at z -35. The insert cannot follow
    // the groove's front wall down (it falls far more steeply than 5
    // degrees). Before, the pass below the groove's offset (nose centre
    // 11.7) gave up its whole descent at it: it stopped at the front face,
    // the bar was left at r 13.02 (the first pass's level) over the taper
    // in front of the groove's offset level, and everything behind the
    // front corner was reported left: [[-75, 0]]. Now that pass goes down
    // the taper, over the groove on the line falling at the insert's 5
    // degrees, and on down the taper behind it: only the groove is left.
    let profile = grooved_barrel();
    let [front, back] = [profile[2][1], profile[3][1]];
    let j = cone(
        &profile,
        rhombic_at("ccmt", 80., 95., 9.7, 0.4, 16.),
        rough(),
    );
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    let report = &plan.reports[1];
    assert_eq!(report.passes, 2, "{report:?}");
    assert!(report.left_for_another_setup_z_mm.is_empty(), "{report:?}");
    let left = report.left_for_another_tool_z_mm.clone();
    assert_eq!(left.len(), 1, "{left:?}");
    let [lo, hi] = left[0];
    // From the groove's front edge (where the bridge leaves the path, over
    // the corner) to where the bridge comes down on its back wall.
    assert!((hi - front).abs() < 1e-3, "{left:?} front {front}");
    assert!(lo > back - 1e-3 && lo < front - 1., "{left:?} back {back}");
    // In front of the groove and behind it, at most the allowance plus one
    // depth of cut stands over the part: in fact the allowance and the
    // taper's rise over a stock bin.
    let over = over_allowance(&plan.stock, -75., 0., &[[lo, hi]]);
    assert!(over <= 2. + 1e-6, "{over}");
    assert!(over <= 0.04 * 0.25 + 1e-3, "{over}");
}

#[test]
fn a_taper_steeper_than_the_insert_follows_is_still_left_and_reported() {
    // A cone falling 10 degrees toward the chuck behind its front face, then
    // a diameter: the 80 degree insert on its 95 degree holder trails at 5
    // degrees and cannot follow it down. It is a descent, not a dip (the
    // line falling at 5 degrees from its top comes down on the diameter,
    // not on a wall rising out of a recess), so nothing changes: the passes
    // stop at the front face (where, in front of the faced end, they cut
    // nothing and are not made, #468) and the rest is left for another
    // tool.
    let drop = 3. / 10f64.to_radians().tan();
    let profile = [
        [0., 0., 0.],
        [14., 0., 0.],
        [11., -drop, 0.],
        [11., -60., 0.],
    ];
    let j = cone(
        &profile,
        rhombic_at("ccmt", 80., 95., 9.7, 0.4, 16.),
        rough(),
    );
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    assert!(
        ends(&plan, "rough", MoveKind::Cut).is_empty(),
        "{:?}",
        listed(&plan, "rough")
    );
    assert_eq!(plan.reports[1].left_for_another_tool_z_mm, vec![[-60., 0.]]);
}

/// A shaft with a square groove (3 mm wide, 3 deep) in a collar behind a
/// smaller front, as the lathe-groove benchmark turns it.
const GROOVED_COLLAR: [[f64; 3]; 9] = [
    [0., 0., 0.],
    [10., 0., 0.],
    [10., -20., 0.],
    [15., -20., 0.],
    [15., -25., 0.],
    [12., -25., 0.],
    [12., -28., 0.],
    [15., -28., 0.],
    [15., -40., 0.],
];

#[test]
fn a_dip_a_pass_cannot_come_down_behind_is_planned_as_before() {
    // The passes below the collar (between the groove's bottom and the
    // collar) stop at its front shoulder. The groove's wall is a dip the
    // insert cannot follow, but behind it the collar stands above those
    // passes to its end: a pass riding the bridge would never come down to
    // its level, so none does (#463), and the plan is what it was. Its
    // report was the whole stretch behind the collar's front shoulder
    // ([-40, -19.98]); the passes over the collar turn it, and only the
    // groove under them is left (#468).
    let j = job(bar(), &GROOVED_COLLAR, -50., None, json!([face(), rough()]));
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    let got = (
        fingerprint(&plan),
        plan.reports[1].left_for_another_tool_z_mm.clone(),
    );
    if cfg!(all(target_os = "linux", target_arch = "x86_64")) {
        assert_eq!(got.0, GROOVED_COLLAR_BEFORE);
    }
    assert_eq!(got.1, vec![[-28., -25.]]);
}

/// The plan above's fingerprint, from before #463.
const GROOVED_COLLAR_BEFORE: (usize, u64) = (28, 16027074422406403039);

/// #466's shaft: r 17 from the front to a collar with 45 degree sides up
/// to r 20 (z -33 to -36) and back down to r 17 at z -39, there a step
/// down to r 15, on to a front-facing shoulder at z -85 up to r 21, which
/// runs on to z -120.
const COLLAR_SHOULDER: [[f64; 3]; 10] = [
    [0., 0., 0.],
    [17., 0., 0.],
    [17., -30., 0.],
    [20., -33., 0.],
    [20., -36., 0.],
    [17., -39., 0.],
    [15., -39., 0.],
    [15., -85., 0.],
    [21., -85., 0.],
    [21., -120., 0.],
];

/// The same family (#466): r 17 from the front to a convex collar (an
/// R7.5 arc about r 12.5, z -36, peaking at r 20) from z -30 to -42, a
/// back taper down to r 15 at z -85, and the same shoulder.
const BALL_SHOULDER: [[f64; 3]; 7] = [
    [0., 0., 0.],
    [17., 0., 0.],
    [17., -30., 0.5],
    [17., -42., 0.],
    [15., -85., 0.],
    [21., -85., 0.],
    [21., -120., 0.],
];

/// CCMT 09T304 from its ISO code, as `TurningInsert.iso_code` gives it
/// (an application's tool): the whole insert outlined, the code's
/// worst-case thickness and clearance (4.13 mm, 7 degrees) and its class
/// M size tolerance, on an SCLCR (95 degree) holder.
fn ccmt_by_code() -> Value {
    let code = "CCMT09T304";
    let (insert, nose) = Insert::iso_code(code, 95.).unwrap();
    let holder = Holder::rectangle(&insert, nose, TurnSide::Outer, 16., 100., 0.).unwrap();
    let (thickness, clearance) = crate::turning::body::iso_insert_body(code).unwrap();
    let tolerance = crate::turning::size::iso_size_tolerance(code)
        .unwrap()
        .unwrap();
    json!({
        "tool": {
            "id": "t",
            "insert": insert,
            "nose_radius_mm": nose,
            "side": TurnSide::Outer,
            "hand": Hand::Right,
            "holder": holder,
            "body": {
                "insert": {
                    "insert_thickness_mm": thickness,
                    "insert_clearance_deg": clearance,
                    "rake_deg": 0.0,
                    "inclination_deg": 0.0,
                    "edge_deg": 5.0,
                    "size_tolerance": {"d_mm": tolerance.d_mm, "m_mm": tolerance.m_mm},
                },
                "holder_y_mm": [-10.0, 2.0],
                "bar_axis_y_mm": 0.0,
            },
        },
        "number": 1,
        "offset": 1,
    })
}

/// `profile` from a bar of radius 25 (z -140 to 2, the chuck face at
/// -130), faced and roughed by `tool` (its id "t"): depth of cut 1.5,
/// allowance 0.3 (#466).
fn on_r25(profile: &[[f64; 3]], tool: Value) -> TurningJob {
    let bar = json!({
        "version": 1, "units": "mm", "z_min_mm": -140.0, "z_max_mm": 2.0,
        "outer_radius_mm": 25.0, "cell_mm": 0.25, "max_cells": 10000,
    });
    let mut face = face();
    face["tool"] = json!("t");
    let mut rough = rough();
    rough["tool"] = json!("t");
    rough["depth_of_cut_mm"] = json!(1.5);
    job_with(tool, bar, profile, -130., None, json!([face, rough]))
}

#[test]
fn a_shoulder_behind_a_collar_is_roughed_as_before_where_the_bridge_is_refused() {
    // #466: below the collar (nose centre 20.7 at its top) the passes at
    // 19.2 and 17.7 are stopped at its front side. Behind it the 45 degree
    // side falls more steeply than the insert's 5 degrees, and the line
    // falling at 5 degrees from its top (#463) comes down on the shoulder
    // at z -84.3: a dip, bridged. On the bridge the pass at 17.7 came down
    // to its level at z -70.32 and went on along it to the shoulder. That
    // move's very start was refused: the descent along the line at
    // exactly the insert's trailing angle leaves the stock, as the stock
    // model holds it (each 0.25 mm bin at its highest), up to
    // 0.25 tan 5 = 0.022 mm above the line behind the nose, and the
    // largest insert the code's tolerance allows has its body under the
    // trailing side on that line: 0.0208 mm into it. Now a bridged pass
    // with a refused move is planned on its plain path, as before #463:
    // the plan is the one camlib made before (820b813), move for move,
    // less its last two passes (8 moves), which stopped in front of the
    // faced end and cut nothing (#468). Left: the profile behind the
    // collar's top, which the pass over the collar stays above, to the
    // shoulder (820b813 reported the nose's reach, [-84.3, -32.98]).
    let j = on_r25(&COLLAR_SHOULDER, ccmt_by_code());
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    let got = (
        fingerprint(&plan),
        plan.reports[1].left_for_another_tool_z_mm.clone(),
    );
    if cfg!(all(target_os = "linux", target_arch = "x86_64")) {
        assert_eq!(got.0, COLLAR_SHOULDER_PLAN);
    }
    assert_eq!(got.1, vec![[-85., -36.]]);
    let cuts = ends(&plan, "rough", MoveKind::Cut);
    assert!(cuts.iter().all(|p| p[1] < 0.), "{cuts:?}");
    // The tool as the other tests declare it (3 mm thick, its outline at
    // its nominal size) clears there: both passes below the collar come
    // down behind it on the bridge and run to the shoulder (the tip 0.4 in
    // front of the nose centre's z -84.3). Before, the pass at 19.2 was
    // not given the bridge: its end and the bridge's on the shoulder
    // differed in the last bit, and the pass at 17.7 then took both depths
    // of cut at once there.
    let j = on_r25(&COLLAR_SHOULDER, sclcr());
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    let ends = ends(&plan, "rough", MoveKind::Cut);
    for tip in [18.8, 17.3] {
        assert!(
            ends.iter()
                .any(|p| (p[0] - tip).abs() < 1e-9 && (p[1] + 84.7).abs() < 1e-9),
            "{tip}: {:?}",
            listed(&plan, "rough")
        );
    }
}

/// The plan above's fingerprint: 820b813's (before #463: 44 moves,
/// 11590133541700855555) less the two passes in air.
const COLLAR_SHOULDER_PLAN: (usize, u64) = (36, 6432016612452224865);

#[test]
fn a_shoulder_behind_a_ball_collar_and_a_back_taper_is_roughed_at_least_as_before() {
    // #466's family: a convex collar, a back taper behind it and a
    // shoulder facing the front. The line falling at 5 degrees from where
    // the ball's back side falls too steeply comes down on the shoulder: a
    // dip, bridged. Before this was fixed the pass at 18.7 came down it to
    // its level and was refused at the start of its run along it, as
    // above. Now that pass and the one at 17.7 are planned as before #463:
    // they stop at the ball's front side. The pass at 20.2, over the top
    // of the ball, rides the bridge down to its level at z -42.08 and on
    // to the shoulder, every move checked: before #463 it stopped at the
    // ball too and left the bar at the pass above it (the nose at 21.7,
    // the tip at 21.3) all the way to the shoulder.
    let segments = crate::turning::profile::TurnProfile {
        points: BALL_SHOULDER.to_vec(),
    }
    .segments()
    .unwrap();
    let crate::turning::profile::Seg::Arc { c, .. } = segments[2] else {
        panic!("{segments:?}");
    };
    assert!(
        (c[0] + 36.).abs() < 1e-9 && (c[1] - 12.5).abs() < 1e-9,
        "{c:?}"
    );
    let j = on_r25(&BALL_SHOULDER, ccmt_by_code());
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    let ends = ends(&plan, "rough", MoveKind::Cut);
    // The two passes below the ball's top stop at its front side, as
    // before (the tip 0.4 in front of the nose centre).
    for (tip, z) in [(18.3, -31.033436), (17.3, -30.059653)] {
        assert!(
            ends.iter()
                .any(|p| (p[0] - tip).abs() < 1e-9 && (p[1] - z).abs() < 1e-6),
            "{tip}: {:?}",
            listed(&plan, "rough")
        );
        assert!(
            !ends
                .iter()
                .any(|p| (p[0] - tip).abs() < 1e-9 && p[1] < -40.),
            "{tip}: {:?}",
            listed(&plan, "rough")
        );
    }
    // Behind the ball the bar is down to the pass at 20.2 (the tip at
    // 19.8), not left at 21.3 as before; in front of it, at the
    // allowance.
    for (i, cell) in plan.stock.cells().iter().enumerate() {
        let [a, b] = plan.stock.bin(i);
        if a >= -84. && b <= -43. {
            assert!(cell.outer.upper_mm <= 19.8 + 1e-9, "z {a}..{b}: {cell:?}");
        }
        if a >= -29.5 && b <= -0.5 {
            assert!(cell.outer.upper_mm <= 17.3 + 1e-9, "z {a}..{b}: {cell:?}");
        }
    }
    // Left for another tool: the profile from the ball's top to the
    // shoulder's foot. From where the nose centre is lower than over the
    // ball's top (z -36) by more than the tolerance: 0.124 behind it
    // (#468; before, from the nose's reach in front of the top, -35.946).
    let left = &plan.reports[1].left_for_another_tool_z_mm;
    assert_eq!(left.len(), 1, "{left:?}");
    assert_eq!(left[0][0], -85., "{left:?}");
    assert!((left[0][1] + 36.124).abs() < 1e-3, "{left:?}");
}

/// #467: r 24 from the front to z -115, a 0.05 mm step down, r 23.95 on to
/// the back at z -120.
const LOW_STEP: [[f64; 3]; 5] = [
    [0., 0., 0.],
    [24., 0., 0.],
    [24., -115., 0.],
    [23.95, -115., 0.],
    [23.95, -120., 0.],
];

/// #467: r 23 with a groove 1.6 mm wide and 4 mm deep at z -104 to -105.6.
const NARROW_GROOVE: [[f64; 3]; 7] = [
    [0., 0., 0.],
    [23., 0., 0.],
    [23., -104., 0.],
    [19., -104., 0.],
    [19., -105.6, 0.],
    [23., -105.6, 0.],
    [23., -120., 0.],
];

/// Face, rough (the allowance given) and finish with the one tool.
fn roughed_and_finished(profile: &[[f64; 3]], allowance: f64, to: Option<f64>) -> TurningJob {
    let mut j = on_r25(profile, ccmt_by_code());
    let mut operations = serde_json::to_value(&j.operations).unwrap();
    operations[1]["allowance_mm"] = json!(allowance);
    let mut finish = finish();
    finish["tool"] = json!("t");
    if let Some(to) = to {
        operations[1]["z_to_mm"] = json!(to);
        finish["z_to_mm"] = json!(to);
    }
    operations.as_array_mut().unwrap().push(finish);
    j.operations = serde_json::from_value(operations).unwrap();
    j
}

#[test]
fn a_step_lower_than_the_nose_does_not_stop_roughing_or_finishing() {
    // #467: the step's wall (0.05 mm) is lower than the nose (0.4, with the
    // rough's allowance 0.7), so its foot had no nose-centre point and
    // both operations were refused whole ("the concave corner ... is too
    // tight"), wherever they worked. The nose now rolls round the step's
    // edge onto the lower diameter, and the stretch it lands past is
    // reported.
    let landing = |d: f64| -115. - (d * d - (d - 0.05) * (d - 0.05)).sqrt();
    let j = roughed_and_finished(&LOW_STEP, 0.3, None);
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    // (The rough's range is joined with what its own passes leave behind
    // the front; the finish's with the fall from the step's edge its
    // insert cannot follow, #458.)
    let covers = |got: &[[f64; 2]], want: [f64; 2]| {
        got.iter()
            .any(|r| r[0] <= want[0] + 1e-9 && r[1] >= want[1] - 1e-9)
    };
    let rough = &plan.reports[1].left_for_another_tool_z_mm;
    assert!(covers(rough, [landing(0.7), -115.]), "{rough:?}");
    let finish = &plan.reports[2].left_for_another_tool_z_mm;
    assert_eq!(finish.len(), 1, "{finish:?}");
    assert!(covers(finish, [landing(0.4), -115.]), "{finish:?}");
    assert!(finish[0][0] > -116. && finish[0][1] == -115., "{finish:?}");
    // The finish turned both diameters to size.
    for (i, cell) in plan.stock.cells().iter().enumerate() {
        let [a, b] = plan.stock.bin(i);
        if a >= -114. && b <= -1. {
            assert!(cell.outer.upper_mm <= 24. + 1e-6, "z {a}..{b}: {cell:?}");
        }
        if a >= -119. && b <= -116. {
            assert!(cell.outer.upper_mm <= 23.95 + 1e-6, "z {a}..{b}: {cell:?}");
        }
    }
    // Stopped in front of the step, the operations report nothing of it.
    let j = roughed_and_finished(&LOW_STEP, 0.3, Some(-40.));
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    for report in &plan.reports[1..] {
        assert!(report.left_for_another_tool_z_mm.is_empty(), "{report:?}");
    }
}

#[test]
fn a_groove_narrower_than_the_nose_does_not_stop_roughing_or_finishing() {
    // #467: with the rough's allowance 0.5 the nose centre needs 1.8 mm,
    // and the groove is 1.6 wide: no pass goes into it. The rough was
    // refused whole; it now passes over the groove and reports it. The
    // finish's nose (0.4) fits, but its insert cannot follow the wall
    // down: bridged and reported as before (#458).
    let j = roughed_and_finished(&NARROW_GROOVE, 0.5, None);
    let plan = planned(&j).unwrap();
    replays(&j, &plan);
    for report in &plan.reports[1..] {
        let left = &report.left_for_another_tool_z_mm;
        assert_eq!(left.len(), 1, "{report:?}");
        assert!(
            left[0][0] <= -105.6 + 1e-9 && left[0][1] >= -104. - 1e-9,
            "{left:?}"
        );
    }
    let finish = &plan.reports[2].left_for_another_tool_z_mm;
    assert!(finish[0][0] > -112. && finish[0][1] < -103., "{finish:?}");
    // Behind the groove the bar is turned to size.
    for (i, cell) in plan.stock.cells().iter().enumerate() {
        let [a, b] = plan.stock.bin(i);
        if (a >= -103. && b <= -1.) || (a >= -119. && b <= -113.) {
            assert!(cell.outer.upper_mm <= 23. + 1e-6, "z {a}..{b}: {cell:?}");
        }
    }
}
