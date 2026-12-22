//! Spiral, radial and project surface finishing on the hemisphere fixture,
//! checked against the mesh independently of the planner's own proofs.
use camlib::{
    finishing::{FinishPattern, ParallelOperation, ParallelPlan},
    motion::{Motion, MoveKind},
    pocket::Operation,
    stock::Stock,
    stream::StreamManifest,
    surface::segment_triangle_sq,
    trace::{TracePath, TraceSegment},
};
use std::{f64::consts::PI, sync::atomic::AtomicBool};

fn fixture() -> StreamManifest {
    let m: StreamManifest =
        serde_json::from_str(include_str!("../fixtures/operations/hemisphere.json")).unwrap();
    m.validate().unwrap();
    m
}
fn operation(m: &StreamManifest, pattern: FinishPattern) -> ParallelOperation {
    let mut op = match &m.operations[0] {
        Operation::Parallel(p) => p.clone(),
        _ => panic!("fixture"),
    };
    if !matches!(
        pattern,
        FinishPattern::Raster | FinishPattern::Spiral { .. }
    ) {
        op.stepover_mm = 0.;
    }
    op.pattern = pattern;
    // Passes entered inside the part under stock are ramped in by a
    // declared entry (a plunge there would cut into the stock).
    op.entry = Some(
        serde_json::from_value(serde_json::json!({
            "kind": "ramp",
            "angle_rad": 10f64.to_radians(),
            "min_length_mm": 1.0
        }))
        .unwrap(),
    );
    op
}

/// The fixture's dome roughed to 0.1 mm over its surface (and its floor at
/// Z2): the stock a finishing pattern meets after roughing. Each cell is
/// certain up to the lowest point of the blank over it and may hold material
/// up to the highest.
fn roughed_stock(m: &StreamManifest) -> Stock {
    let mut spec = m.stock.height().unwrap().clone();
    // Finer cells than the fresh-stock fixture: the dome's edge is steep.
    spec.cell_size_mm = 0.05;
    let blank = Stock::new(spec.clone()).unwrap();
    let [nx, ny] = blank.dimensions();
    let [sx, sy] = blank.cell_widths_mm();
    // Dome: 2 + sqrt(16 - r^2) about (8, 8), r <= 4; the blank adds 0.1.
    let height = |x: f64, y: f64| {
        let r2 = (x - 8.).powi(2) + (y - 8.).powi(2);
        2.1 + if r2 < 16. { (16. - r2).sqrt() } else { 0. }
    };
    let mut bounds = Vec::with_capacity(nx * ny);
    for j in 0..ny {
        for i in 0..nx {
            let (x0, y0) = (spec.min_mm[0] + i as f64 * sx, spec.min_mm[1] + j as f64 * sy);
            let mut lo = f64::MAX;
            let mut hi = f64::MIN;
            // The dome is monotone in the distance to its axis: its extremes
            // over a cell lie at the cell's nearest and farthest points.
            let near = (8f64.clamp(x0, x0 + sx), 8f64.clamp(y0, y0 + sy));
            let far = (
                if (8. - x0).abs() > (8. - x0 - sx).abs() { x0 } else { x0 + sx },
                if (8. - y0).abs() > (8. - y0 - sy).abs() { y0 } else { y0 + sy },
            );
            for (x, y) in [near, far] {
                let h = height(x, y);
                lo = lo.min(h);
                hi = hi.max(h);
            }
            bounds.push(camlib::stock::HeightBounds { lower_mm: lo, upper_mm: hi });
        }
    }
    let initial = camlib::stock::InitialStock {
        source_id: "roughed-dome".into(),
        revision: "1".into(),
        source_sha256: "0".repeat(64),
        source_to_setup: camlib::motion::WorkFrame::identity(),
        uncertainty_mm: 0.,
        representation: "whole_cell_top_down".into(),
        bounds,
    };
    Stock::from_initial(spec, &initial).unwrap()
}

/// Run the plan with stock and check, independently, that every feed move
/// keeps the ball (radius 2) clear of every triangle and above the floor.
fn run(m: &StreamManifest, op: ParallelOperation) -> (Vec<Motion>, ParallelPlan, Stock) {
    let cancel = AtomicBool::new(false);
    let floor = op.floor_z_mm;
    let triangles = op.surface.triangles.clone();
    let mut stock = roughed_stock(m);
    let mut plan = ParallelPlan::prepare(
        op,
        &m.tools[0],
        stock.spec(),
        m.initial_position_mm,
        1,
        &cancel,
    )
    .unwrap();
    let tool = m.tools[0].prepare().unwrap();
    let mut position = m.initial_position_mm;
    let mut motions = vec![];
    while let Some(motion) = plan.next_motion_with_stock(&stock, &cancel).unwrap() {
        assert_eq!(motion.curve.start(), position, "continuous motion");
        position = motion.curve.end();
        if motion.kind == MoveKind::Rapid {
            assert!(
                motion.curve.start()[2] >= m.stock.height().unwrap().max_mm[2]
                    && motion.curve.end()[2] >= m.stock.height().unwrap().max_mm[2],
                "rapid below the stock top: {:?}",
                motion.curve
            );
        } else {
            let lift = |p: [f64; 3]| [p[0], p[1], p[2] + 2.];
            let (a, b) = (lift(motion.curve.start()), lift(motion.curve.end()));
            assert!(a[2].min(b[2]) >= floor + 2. - 1e-9, "below the floor");
            for t in triangles.iter() {
                let d = segment_triangle_sq(a, b, *t).sqrt();
                assert!(d >= 2. - 1e-7, "gouge {d} on {:?}", motion.curve);
            }
        }
        let d = stock
            .preview_sweep(&tool, &motion, 1., m.sweep, &cancel)
            .unwrap();
        stock.apply_delta(&d).unwrap();
        motions.push(motion);
    }
    plan.finish_report(&cancel).unwrap();
    assert_eq!(position[2], 10., "ends at clearance");
    (motions, plan, stock)
}

#[test]
fn spiral_covers_the_dome_without_gouging() {
    let m = fixture();
    let op = operation(
        &m,
        FinishPattern::Spiral {
            center_mm: [8., 8.],
            inner_radius_mm: 0.,
            outer_radius_mm: None,
            outward: false,
            clockwise: false,
        },
    );
    let (motions, plan, stock) = run(&m, op);
    let report = plan.report();
    assert_eq!(report.strategy, "spiral");
    assert_eq!(report.rows_completed, report.rows);
    assert!(report.max_certified_path_excess_mm.unwrap() <= 0.005);
    // The 0.1 mm blank over the 100 mm2 dome holds about 10 mm3 (measured 11.7).
    assert!(stock.volume().removed_lower_mm3 > 8.);
    // Inward: the last cut ends at the center.
    let last = motions
        .iter()
        .rev()
        .find(|m| m.kind == MoveKind::Cut)
        .unwrap()
        .curve
        .end();
    assert!((last[0] - 8.).abs() < 1e-9 && (last[1] - 8.).abs() < 1e-9);
    // Successive cuts stay in one pass between entries: few plunges.
    let plunges = motions
        .iter()
        .filter(|m| m.kind == MoveKind::Plunge)
        .count();
    assert_eq!(plunges, report.rows);
}

#[test]
fn radial_spokes_and_project_curves() {
    let m = fixture();
    let op = operation(
        &m,
        FinishPattern::Radial {
            center_mm: [8., 8.],
            angular_step_deg: 10.,
            inner_radius_mm: 0.5,
            outer_radius_mm: Some(9.),
            start_angle_deg: 0.,
            alternate: true,
            max_stepover_mm: None,
        },
    );
    let (_, plan, stock) = run(&m, op);
    assert_eq!(plan.report().strategy, "radial");
    assert_eq!(plan.report().rows, 36);
    assert!(stock.volume().removed_lower_mm3 > 5.);

    // A circle of radius 5 projected onto the dome, cut as one closed pass.
    let op = operation(
        &m,
        FinishPattern::Project {
            paths: vec![TracePath {
                start_mm: [13., 8.],
                segments: vec![TraceSegment::Arc {
                    center_mm: [8., 8.],
                    sweep_rad: 2. * PI,
                }],
            }],
        },
    );
    let (motions, plan, _) = run(&m, op);
    assert_eq!(plan.report().strategy, "project");
    assert_eq!(plan.report().rows, 1);
    for motion in motions.iter().filter(|m| m.kind == MoveKind::Cut) {
        for p in [motion.curve.start(), motion.curve.end()] {
            let r = (p[0] - 8.).hypot(p[1] - 8.);
            assert!(
                (r - 5.).abs() < 0.005 + 1e-9,
                "off the projected circle: {r}"
            );
        }
    }
}

#[test]
fn a_project_path_may_end_within_a_cutter_radius_outside_the_stock() {
    // #595: a contact line along a sloped face that runs to the stock's edge
    // lies just outside the stock seen from above. Such a path was refused
    // whole ("is outside the stock XY"); the other patterns' passes have
    // always run to a cutter radius outside the stock.
    let m = fixture();
    let op = operation(
        &m,
        FinishPattern::Project {
            paths: vec![TracePath {
                start_mm: [8., 8.],
                segments: vec![TraceSegment::Line { end_mm: [17.5, 8.] }],
            }],
        },
    );
    let (motions, plan, _) = run(&m, op);
    assert_eq!(plan.report().rows_completed, 1);
    let reach = motions
        .iter()
        .filter(|m| m.kind == MoveKind::Cut)
        .map(|m| m.curve.end()[0])
        .fold(f64::NEG_INFINITY, f64::max);
    assert!((reach - 17.5).abs() < 1e-9, "the cut ends at X{reach}");
    for motion in motions.iter().filter(|m| m.kind == MoveKind::Cut) {
        for p in [motion.curve.start(), motion.curve.end()] {
            assert!((p[1] - 8.).abs() < 1e-9, "off the path: {p:?}");
        }
    }
}

#[test]
fn pattern_parameters_fail_precisely() {
    let m = fixture();
    let cancel = AtomicBool::new(false);
    let error = |op: ParallelOperation| {
        ParallelPlan::prepare(
            op,
            &m.tools[0],
            m.stock.height().unwrap(),
            m.initial_position_mm,
            1,
            &cancel,
        )
        .err()
        .unwrap()
    };
    let radial = FinishPattern::Radial {
        center_mm: [8., 8.],
        angular_step_deg: 10.,
        inner_radius_mm: 0.,
        outer_radius_mm: None,
        start_angle_deg: 0.,
        alternate: true,
        max_stepover_mm: None,
    };
    let mut op = operation(&m, radial.clone());
    op.stepover_mm = 0.5;
    assert!(error(op).contains("stepover_mm 0.5 is not used by the radial pattern"));
    let mut op = operation(
        &m,
        FinishPattern::Spiral {
            center_mm: [8., 8.],
            inner_radius_mm: 3.,
            outer_radius_mm: Some(2.),
            outward: true,
            clockwise: false,
        },
    );
    assert!(error(op.clone()).contains("outer_radius_mm 2 must be finite and greater"));
    op.reverse = true;
    assert!(error(op).contains("reverse applies to the raster pattern only"));
    let op = operation(
        &m,
        FinishPattern::Project {
            paths: vec![TracePath {
                start_mm: [1., 1.],
                segments: vec![TraceSegment::Line { end_mm: [20., 1.] }],
            }],
        },
    );
    let refused = error(op);
    assert!(
        refused.contains("path 0 point [20.0, 1.0] is more than the cutter's radius"),
        "{refused}"
    );
    assert!(refused.contains("outside the stock XY"), "{refused}");
    let FinishPattern::Radial { .. } = radial else {
        unreachable!()
    };
    let op = operation(
        &m,
        FinishPattern::Radial {
            center_mm: [8., 8.],
            angular_step_deg: 0.,
            inner_radius_mm: 0.,
            outer_radius_mm: None,
            start_angle_deg: 0.,
            alternate: true,
            max_stepover_mm: None,
        },
    );
    assert!(error(op).contains("angular_step_deg 0 must be within (0, 180]"));
}

#[test]
fn slope_limits_split_shallow_and_steep_areas_of_the_dome() {
    // Dome of radius 4 about (8, 8, 2), ball radius 2: the ball center lies
    // on the contact normal, at XY distance 6 sin(angle) from the axis.
    let m = fixture();
    let distance = |p: [f64; 3]| (p[0] - 8.).hypot(p[1] - 8.);
    let mut shallow = operation(&m, FinishPattern::Raster);
    shallow.slope_to_deg = 30.;
    let (motions, plan, _) = run(&m, shallow);
    assert!(plan.report().rows > 0);
    let cuts: Vec<_> = motions.iter().filter(|m| m.kind == MoveKind::Cut).collect();
    assert!(!cuts.is_empty());
    for cut in &cuts {
        for p in [cut.curve.start(), cut.curve.end()] {
            let d = distance(p);
            assert!(
                !(3.6..5.5).contains(&d),
                "shallow cut on the steep flank at {d}"
            );
        }
    }
    let mut steep = operation(&m, FinishPattern::Raster);
    steep.slope_from_deg = 30.;
    let (motions, _, _) = run(&m, steep);
    let cuts: Vec<_> = motions.iter().filter(|m| m.kind == MoveKind::Cut).collect();
    assert!(!cuts.is_empty());
    for cut in &cuts {
        for p in [cut.curve.start(), cut.curve.end()] {
            let d = distance(p);
            assert!((2.4..6.1).contains(&d), "steep cut off the flank at {d}");
        }
    }
    let mut bad = operation(&m, FinishPattern::Raster);
    bad.slope_from_deg = 50.;
    bad.slope_to_deg = 40.;
    let error = ParallelPlan::prepare(
        bad,
        &m.tools[0],
        m.stock.height().unwrap(),
        m.initial_position_mm,
        1,
        &AtomicBool::new(false),
    )
    .err()
    .unwrap();
    assert!(
        error.contains("slope_from_deg 50 and slope_to_deg 40 must satisfy"),
        "{error}"
    );
}

#[test]
fn scallop_offsets_cover_the_dome_without_gouging() {
    let m = fixture();
    let mut op = operation(&m, FinishPattern::Scallop);
    op.stepover_mm = 0.5;
    let (motions, plan, stock) = run(&m, op);
    assert_eq!(plan.report().strategy, "scallop");
    // The offsets are linked along the part into few paths (one here), so
    // the rows no longer count them; the levels do (#44).
    let levels = plan.report().geodesic.as_ref().map(|g| g.levels);
    assert!(levels.is_some_and(|n| n > 10), "{levels:?}");
    assert!(plan.report().rows >= 1);
    assert_eq!(plan.report().rows_completed, plan.report().rows);
    assert!(motions.iter().any(|m| m.kind == MoveKind::Cut));
    // The dome's 0.1 mm skin comes off (the roughed stock's cells hold it
    // between their certain and possible heights, so it is the possible
    // volume that falls). The skin on the machining base round the dome
    // stays: the passes are offsets on the surface, which has no faces
    // there, where the offsets of the stock's outline also cut the base
    // (the certain volume fell by more than 8 mm3 then).
    let volume = stock.volume();
    assert!(volume.removed_upper_mm3 > 8., "{volume:?}");
    assert!(volume.removed_lower_mm3 < 1., "{volume:?}");
}

/// Cutting length turning clockwise and counter-clockwise about the dome's
/// axis (8, 8), seen from above: each cut's start-to-end chord against the
/// axis. A chord nearly through the axis (a step between passes) counts as
/// neither.
fn turning_about_the_dome(motions: &[Motion]) -> (f64, f64) {
    let (mut clockwise, mut counter) = (0., 0.);
    for motion in motions.iter().filter(|m| m.kind == MoveKind::Cut) {
        let (a, b) = (motion.curve.start(), motion.curve.end());
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = dx.hypot(dy);
        let (rx, ry) = (a[0] - 8., a[1] - 8.);
        let r = rx.hypot(ry);
        if length == 0. || r == 0. {
            continue;
        }
        let sine = (rx * dy - ry * dx) / (r * length);
        if sine < -0.2 {
            clockwise += length;
        } else if sine > 0.2 {
            counter += length;
        }
    }
    (clockwise, counter)
}

#[test]
fn scallop_passes_are_climb_by_default_and_conventional_when_asked() {
    // The passes work inward round the dome: the stock still to cut is
    // inside each pass, so climb (it on the cutter's right, clockwise
    // spindle) runs clockwise and conventional counter-clockwise (#618).
    // Before, each pass ran whichever way its contour was traced.
    let m = fixture();
    let mut op = operation(&m, FinishPattern::Scallop);
    op.stepover_mm = 0.5;
    let (climb, _, _) = run(&m, op.clone());
    let (clockwise, counter) = turning_about_the_dome(&climb);
    assert!(clockwise > 100. && counter < 0.01 * clockwise, "{clockwise} {counter}");
    op.cutting_sense = Some(camlib::adaptive::CuttingSense::Climb);
    let (stated, _, _) = run(&m, op.clone());
    assert_eq!(turning_about_the_dome(&stated), (clockwise, counter));
    op.cutting_sense = Some(camlib::adaptive::CuttingSense::Conventional);
    let (conventional, _, _) = run(&m, op.clone());
    let (cw, ccw) = turning_about_the_dome(&conventional);
    assert!(ccw > 100. && cw < 0.01 * ccw, "{cw} {ccw}");
    // The intrinsic field is turned the same way.
    op.pattern = FinishPattern::ScallopIntrinsic;
    op.cutting_sense = None;
    let (intrinsic, _, _) = run(&m, op);
    let (cw, ccw) = turning_about_the_dome(&intrinsic);
    assert!(cw > 100. && ccw < 0.01 * cw, "{cw} {ccw}");
}

#[test]
fn cutting_sense_is_refused_on_patterns_that_set_their_own_direction() {
    let m = fixture();
    for pattern in [
        FinishPattern::Raster,
        FinishPattern::Spiral {
            center_mm: [8., 8.],
            inner_radius_mm: 0.,
            outer_radius_mm: None,
            outward: false,
            clockwise: false,
        },
    ] {
        let mut op = operation(&m, pattern);
        op.cutting_sense = Some(camlib::adaptive::CuttingSense::Climb);
        let cancel = AtomicBool::new(false);
        let error = ParallelPlan::prepare(
            op,
            &m.tools[0],
            m.stock.height().unwrap(),
            m.initial_position_mm,
            1,
            &cancel,
        )
        .err()
        .expect("refused");
        assert!(
            error.contains("cutting_sense applies to the scallop pattern only"),
            "{error}"
        );
    }
}

#[test]
fn rest_finishing_cuts_only_where_the_stock_still_stands_above_the_target() {
    // First finish only the shallow cap of the dome (contact angle up to
    // 30 degrees, ball centers within 3 mm of the axis); the flanks keep the
    // stock. Rest finishing then cuts where stock remains: the flanks.
    let m = fixture();
    let cancel = AtomicBool::new(false);
    let tool = m.tools[0].prepare().unwrap();
    let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
    let mut position = m.initial_position_mm;
    let drive = |plan: &mut ParallelPlan, stock: &mut Stock, position: &mut [f64; 3]| {
        let mut cuts = vec![];
        while let Some(motion) = plan.next_motion_with_stock(stock, &cancel).unwrap() {
            let d = stock
                .preview_sweep(&tool, &motion, 1., m.sweep, &cancel)
                .unwrap();
            stock.apply_delta(&d).unwrap();
            *position = motion.curve.end();
            if motion.kind == MoveKind::Cut {
                cuts.push(motion);
            }
        }
        plan.finish_report(&cancel).unwrap();
        cuts
    };
    let mut cap = operation(&m, FinishPattern::Raster);
    cap.slope_to_deg = 30.;
    let mut plan =
        ParallelPlan::prepare_with_stock(cap, &m.tools[0], &stock, position, 1, &cancel).unwrap();
    drive(&mut plan, &mut stock, &mut position);
    let mut rest = operation(&m, FinishPattern::Raster);
    rest.rest_threshold_mm = Some(0.05);
    let mut plan = ParallelPlan::prepare_with_stock(
        rest.clone(),
        &m.tools[0],
        &stock,
        position,
        100_000,
        &cancel,
    )
    .unwrap();
    let cuts = drive(&mut plan, &mut stock, &mut position);
    assert!(!cuts.is_empty());
    for cut in &cuts {
        for p in [cut.curve.start(), cut.curve.end()] {
            let d = (p[0] - 8.).hypot(p[1] - 8.);
            assert!(d > 2., "rest cut on the finished cap at {d}");
        }
    }
    // Without the stock there is nothing to compare with.
    let error = ParallelPlan::prepare(
        rest,
        &m.tools[0],
        m.stock.height().unwrap(),
        m.initial_position_mm,
        1,
        &cancel,
    )
    .err()
    .unwrap();
    assert!(error.contains("rest finishing needs the stock"), "{error}");
}

/// A dish in the fixture's 16 x 16 x 8 stock: its flat rim is the stock top (Z8) all round a pocket whose walls slope
/// from the 8 mm opening at Z8 to a 4 mm floor at Z4. Facets counter-clockwise seen from above.
fn dish() -> camlib::surface::SurfaceMesh {
    let quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| [[a, b, c], [a, c, d]];
    let outer = [[0., 0., 8.], [16., 0., 8.], [16., 16., 8.], [0., 16., 8.]];
    let top = [[4., 4., 8.], [12., 4., 8.], [12., 12., 8.], [4., 12., 8.]];
    let floor = [[6., 6., 4.], [10., 6., 4.], [10., 10., 4.], [6., 10., 4.]];
    let mut triangles = Vec::new();
    for i in 0..4 {
        let j = (i + 1) % 4;
        triangles.extend(quad(outer[i], outer[j], top[j], top[i]));
        triangles.extend(quad(top[i], top[j], floor[j], floor[i]));
    }
    triangles.extend(quad(floor[0], floor[1], floor[2], floor[3]));
    camlib::surface::SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: std::sync::Arc::new(triangles),
        surface_error_mm: 0.,
        source: serde_json::json!({"model": "dish", "revision": "1"}),
    }
}

/// Run a finishing plan on fresh stock of the given top; the motions, the report and the stock it leaves.
fn run_on_block(m: &StreamManifest, op: ParallelOperation, top: f64) -> (Vec<Motion>, serde_json::Value, Stock) {
    let cancel = AtomicBool::new(false);
    let mut spec = m.stock.height().unwrap().clone();
    spec.max_mm[2] = top;
    let mut stock = Stock::new(spec).unwrap();
    let mut plan = ParallelPlan::prepare(op, &m.tools[0], stock.spec(), m.initial_position_mm, 1, &cancel).unwrap();
    let tool = m.tools[0].prepare().unwrap();
    let mut motions = vec![];
    while let Some(motion) = plan.next_motion_with_stock(&stock, &cancel).unwrap() {
        let d = stock.preview_sweep(&tool, &motion, 1., m.sweep, &cancel).unwrap();
        stock.apply_delta(&d).unwrap();
        motions.push(motion);
    }
    plan.finish_report(&cancel).unwrap();
    (motions, serde_json::to_value(plan.report()).unwrap(), stock)
}

fn fed_mm(motions: &[Motion]) -> f64 {
    motions.iter().filter(|m| m.kind == MoveKind::Cut).map(|m| {
        let (a, b) = (m.curve.start(), m.curve.end());
        ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt()
    }).sum()
}

/// #613: parallel finishing a dish whose rim is the stock top, leaving 0.3 mm: the ball runs 0.3 mm above the stock
/// over the rim, so those stretches are left out. Independently of the planner's proof, the stock left is the same,
/// cell for cell, as with every pass kept: nothing left out removed material. With a 0.05 mm skin above the finished
/// height every move is kept.
#[test]
fn passes_over_a_rim_that_is_the_stock_top_are_left_out_and_cut_nothing() {
    let m = fixture();
    let mut op = operation(&m, FinishPattern::Raster);
    op.surface = dish();
    op.stock_to_leave_mm = 0.3;
    let (omitted, report, left) = run_on_block(&m, op.clone(), 8.);
    let (kept, kept_report, kept_left) = run_on_block(&m, ParallelOperation { omit_empty_cuts: Some(false), ..op.clone() }, 8.);
    assert!(kept_report.get("empty_cut_mm").is_none(), "{kept_report}");
    let air = report["empty_cut_mm"].as_f64().unwrap();
    // The rim is three quarters of the stock in plan. The rows are longer over the pocket's sloped walls, and their
    // ends run a cutter radius past the stock, where no facet proves anything, so a little less of their length.
    assert!(air > 0.4 * fed_mm(&kept), "{air} of {}", fed_mm(&kept));
    assert!(fed_mm(&omitted) < 0.6 * fed_mm(&kept), "{} vs {}", fed_mm(&omitted), fed_mm(&kept));
    // Material a left-out stretch removed would stand higher without it: the cells' upper bounds (the most material
    // that may remain) agree within the path's own error. The lower bounds (how deep a sweep may have cut) are the
    // sweeps' conservative envelopes, and a run that now starts at the rim's edge is lifted onto the slope beside it in
    // other chords, so they may differ within the same error.
    assert_eq!(left.cells().len(), kept_left.cells().len());
    let band = op.path_error_mm + op.safety_margin_mm;
    let (mut upper, mut lower) = (0f64, 0f64);
    for (a, b) in left.cells().iter().zip(kept_left.cells()) {
        upper = upper.max((a.upper_mm - b.upper_mm).abs());
        lower = lower.max((a.lower_mm - b.lower_mm).abs());
    }
    eprintln!("stock bounds with and without the left-out stretches: upper differ by at most {upper}, lower by {lower}");
    assert!(upper <= band, "upper bounds differ by {upper} (lower by {lower}), more than {band}");
    // A 0.05 mm skin above the finished rim (Z8.3): the ball cuts it, so nothing is left out.
    let (skin, skin_report, _) = run_on_block(&m, op.clone(), 8.35);
    let (skin_kept, _, _) = run_on_block(&m, ParallelOperation { omit_empty_cuts: Some(false), ..op }, 8.35);
    assert!(skin_report.get("empty_cut_mm").is_none(), "{skin_report}");
    assert_eq!(skin.len(), skin_kept.len());
}

/// #626: a spiral is one pass of short chords, much shorter than the cutter radius. Over the dish's rim (the stock top,
/// leaving 0.3 mm) its outer turns run above the stock, and those stretches are left out although no single chord is
/// as long as the shortest stretch worth a retract. The stock left is the same as with every pass kept.
#[test]
fn spiral_turns_over_a_rim_that_is_the_stock_top_are_left_out() {
    let m = fixture();
    let mut op = operation(
        &m,
        FinishPattern::Spiral {
            center_mm: [8., 8.],
            inner_radius_mm: 0.,
            outer_radius_mm: None,
            outward: false,
            clockwise: false,
        },
    );
    op.surface = dish();
    op.stock_to_leave_mm = 0.3;
    let (omitted, report, left) = run_on_block(&m, op.clone(), 8.);
    let (kept, kept_report, kept_left) = run_on_block(&m, ParallelOperation { omit_empty_cuts: Some(false), ..op.clone() }, 8.);
    assert!(kept_report.get("empty_cut_mm").is_none(), "{kept_report}");
    let longest = kept
        .iter()
        .filter(|m| m.kind == MoveKind::Cut)
        .map(|m| {
            let (a, b) = (m.curve.start(), m.curve.end());
            (b[0] - a[0]).hypot(b[1] - a[1])
        })
        .fold(0., f64::max);
    // The fixture's ball has radius 2, the shortest air stretch left out.
    assert!(longest < 2., "longest spiral chord {longest} mm");
    let air = report["empty_cut_mm"].as_f64().unwrap_or(0.);
    // The rim is three quarters of the stock in plan; the spiral's outermost turns also reach past the stock.
    assert!(air > 0.4 * fed_mm(&kept), "{air} of {}", fed_mm(&kept));
    assert!(fed_mm(&omitted) < 0.6 * fed_mm(&kept), "{} vs {}", fed_mm(&omitted), fed_mm(&kept));
    assert_eq!(left.cells().len(), kept_left.cells().len());
    let band = op.path_error_mm + op.safety_margin_mm;
    let upper = left
        .cells()
        .iter()
        .zip(kept_left.cells())
        .map(|(a, b)| (a.upper_mm - b.upper_mm).abs())
        .fold(0., f64::max);
    assert!(upper <= band, "upper bounds differ by {upper}, more than {band}");
}

/// #23: keeping unfitted (full path-error) chords alongside the fine
/// (`FINE_CHORD`) chords means `fit_arcs=True` never adds cut moves on
/// passes where no arc or helix pays for the finer chords (sloping roof
/// for Spiral, Project, and Morph), while preserving arc fitting on level
/// faces.
#[test]
fn fit_arcs_costs_no_moves_on_sloping_roof_for_spiral_project_and_morph() {
    let m = fixture();
    // Two sloping planes meeting at a ridge (X = 8, Z = 6; eaves Z = 2).
    let (a, b, c, d, e, f) = (
        [0., 0., 2.],
        [8., 0., 6.],
        [16., 0., 2.],
        [16., 16., 2.],
        [8., 16., 6.],
        [0., 16., 2.],
    );
    let roof = camlib::surface::SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: std::sync::Arc::new(vec![[a, b, e], [a, e, f], [b, c, d], [b, d, e]]),
        surface_error_mm: 0.,
        source: serde_json::json!({"model": "roof", "revision": "1"}),
    };
    let flat_top = camlib::surface::SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: std::sync::Arc::new(vec![
            [[0., 0., 6.], [16., 0., 6.], [16., 16., 6.]],
            [[0., 0., 6.], [16., 16., 6.], [0., 16., 6.]],
        ]),
        surface_error_mm: 0.,
        source: serde_json::json!({"model": "flat", "revision": "1"}),
    };
    let cut_count = |motions: &[Motion]| motions.iter().filter(|m| m.kind == MoveKind::Cut).count();

    // 1. Spiral on the sloping roof: neither fit_arcs nor fit_helices adds moves.
    let mut spiral = operation(
        &m,
        FinishPattern::Spiral {
            center_mm: [8., 8.],
            inner_radius_mm: 0.,
            outer_radius_mm: Some(7.),
            outward: false,
            clockwise: false,
        },
    );
    spiral.surface = roof.clone();
    spiral.stepover_mm = 1.0;
    let (sp_off, _, _) = run_on_block(&m, spiral.clone(), 8.);
    let (sp_on, _, _) = run_on_block(
        &m,
        ParallelOperation { fit_arcs: true, ..spiral.clone() },
        8.,
    );
    let (sp_hel, _, _) = run_on_block(
        &m,
        ParallelOperation { fit_arcs: true, fit_helices: true, ..spiral },
        8.,
    );
    assert!(
        cut_count(&sp_on) <= cut_count(&sp_off),
        "spiral fit_arcs added moves on roof: {} > {}",
        cut_count(&sp_on),
        cut_count(&sp_off),
    );
    assert!(
        cut_count(&sp_hel) <= cut_count(&sp_off),
        "spiral fit_helices added moves on roof: {} > {}",
        cut_count(&sp_hel),
        cut_count(&sp_off),
    );

    // 2. Project a circle onto the sloping roof (no arcs -> no extra moves)
    //    and onto a flat top (arcs fitted -> drastic reduction).
    let circle = TracePath {
        start_mm: [12., 8.],
        segments: vec![
            TraceSegment::Arc { center_mm: [8., 8.], sweep_rad: PI },
            TraceSegment::Arc { center_mm: [8., 8.], sweep_rad: PI },
        ],
    };
    let mut project = operation(&m, FinishPattern::Project { paths: vec![circle] });
    project.surface = roof.clone();
    let (pr_off, _, _) = run_on_block(&m, project.clone(), 8.);
    let (pr_on, _, _) = run_on_block(
        &m,
        ParallelOperation { fit_arcs: true, ..project.clone() },
        8.,
    );
    assert!(
        cut_count(&pr_on) <= cut_count(&pr_off),
        "project fit_arcs added moves on roof: {} > {}",
        cut_count(&pr_on),
        cut_count(&pr_off),
    );
    project.surface = flat_top;
    let (fl_off, _, _) = run_on_block(&m, project.clone(), 8.);
    let (fl_on, fl_report, _) = run_on_block(
        &m,
        ParallelOperation { fit_arcs: true, ..project },
        8.,
    );
    assert!(fl_report["fitted_arcs"].as_u64().unwrap_or(0) >= 2, "{fl_report}");
    assert!(
        cut_count(&fl_on) * 5 < cut_count(&fl_off),
        "flat circle did not collapse to arcs: {} vs {}",
        cut_count(&fl_on),
        cut_count(&fl_off),
    );

    // 3. Morph between two curved arcs on the sloping roof: no extra moves.
    let from = TracePath {
        start_mm: [3., 3.],
        segments: vec![TraceSegment::Arc { center_mm: [8., 3.], sweep_rad: PI }],
    };
    let to = TracePath {
        start_mm: [3., 11.],
        segments: vec![TraceSegment::Arc { center_mm: [8., 11.], sweep_rad: PI }],
    };
    let mut morph = operation(
        &m,
        FinishPattern::Morph {
            from,
            to,
            skip_crowded_passes: false,
            start_side: None,
            end_side: None,
        },
    );
    morph.surface = roof;
    morph.stepover_mm = 2.0;
    let (mo_off, _, _) = run_on_block(&m, morph.clone(), 8.);
    let (mo_on, _, _) = run_on_block(
        &m,
        ParallelOperation { fit_arcs: true, ..morph },
        8.,
    );
    assert!(
        cut_count(&mo_on) <= cut_count(&mo_off),
        "morph fit_arcs added moves on roof: {} > {}",
        cut_count(&mo_on),
        cut_count(&mo_off),
    );
}

/// Quads (corners counter-clockwise seen from above) as a surface with no error of its own.
fn sheet(model: &str, quads: &[[[f64; 3]; 4]]) -> camlib::surface::SurfaceMesh {
    camlib::surface::SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: std::sync::Arc::new(quads.iter().flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]]).collect()),
        surface_error_mm: 0.,
        source: serde_json::json!({"model": model, "revision": "1"}),
    }
}

/// A plane rising 1 in 4 along X, from Z2 to Z6: no run of a curved pass over it is level.
fn rising() -> camlib::surface::SurfaceMesh {
    sheet("rising", &[[[0., 0., 2.], [16., 0., 6.], [16., 16., 6.], [0., 16., 2.]]])
}

fn level() -> camlib::surface::SurfaceMesh {
    sheet("level", &[[[0., 0., 6.], [16., 0., 6.], [16., 16., 6.], [0., 16., 6.]]])
}

/// The centre of `arc_rails`.
const RAILS: [f64; 2] = [8., -27.];

/// A morph, 1 mm stepover, between arcs of radius 33 and 37.998 mm over 21 degrees. With the fixture's path error of
/// 0.005 mm the arcs are 11 and 12 chords (steps of 2 acos(1 - 0.005 / R) = 0.034817 and 0.032445 rad in 0.366519).
/// Half way along, the inner path is in the middle of a chord, 33 (1 - cos 0.016660) = 0.00458 mm inside its circle,
/// and the outer one at a vertex: 5.00258 mm apart, so 6 gaps and 7 passes, 4.998 / 6 = 0.833 mm apart. Chorded at
/// 3/16 of the path error, 0.0009375 mm, the two are at most 4.998 + 0.00094 = 4.99894 mm apart: 5 gaps and 6 passes,
/// 0.9996 mm apart. The finer passes and the others are then at other radii.
fn arc_rails(m: &StreamManifest, surface: camlib::surface::SurfaceMesh) -> ParallelOperation {
    let start = (90f64 + 21. / 2.).to_radians();
    let arc = |r: f64| TracePath {
        start_mm: [RAILS[0] + r * start.cos(), RAILS[1] + r * start.sin()],
        segments: vec![TraceSegment::Arc { center_mm: RAILS, sweep_rad: -21f64.to_radians() }],
    };
    let mut op = operation(
        m,
        FinishPattern::Morph {
            from: arc(33.),
            to: arc(37.998),
            skip_crowded_passes: false,
            start_side: None,
            end_side: None,
        },
    );
    op.surface = surface;
    op.stepover_mm = 1.;
    assert_eq!(op.path_error_mm, 0.005);
    op
}

/// The passes cut (runs of cuts with nothing else between them): the least and the greatest distance of their moves'
/// ends from the centre of `arc_rails`, and whether an arc is among them.
fn cut_radii(motions: &[Motion]) -> Vec<(f64, f64, bool)> {
    motions
        .split(|m| m.kind != MoveKind::Cut)
        .filter(|cuts| !cuts.is_empty())
        .map(|cuts| {
            let radii = cuts
                .iter()
                .flat_map(|m| [m.curve.start(), m.curve.end()])
                .map(|p| (p[0] - RAILS[0]).hypot(p[1] - RAILS[1]));
            let (low, high) = radii.fold((f64::INFINITY, 0f64), |(low, high), r| (low.min(r), high.max(r)));
            let arcs = cuts.iter().any(|m| matches!(m.curve, camlib::motion::Curve::Arc { .. }));
            (low, high, arcs)
        })
        .collect()
}

/// #23: a morph whose finer chords would make another number of passes (`arc_rails`), on a slope where no arc fits.
/// Matched by their ends, finer pass to nearest other, the passes were cut at 0, 0.83, 1.67, 2.50, 4.00 and 5.00 mm:
/// 1.5 mm apart where 1 mm was asked. They are the 7 passes cut without the option, move for move.
#[test]
fn a_morph_falls_back_to_all_its_passes_where_the_finer_chords_would_make_fewer() {
    let m = fixture();
    let op = arc_rails(&m, rising());
    let (off, _, _) = run_on_block(&m, op.clone(), 8.);
    let (on, report, _) = run_on_block(&m, ParallelOperation { fit_arcs: true, ..op }, 8.);
    assert_eq!(report["rows"], 7, "{report}");
    let passes = cut_radii(&on);
    assert_eq!(passes.len(), 7, "{passes:?}");
    for (k, (low, high, _)) in passes.iter().enumerate() {
        // Every end is on the chords, so at most the path error inside the pass's circle.
        let circle = 33. + 0.833 * k as f64;
        assert!(*low > circle - 0.005 && *high < circle + 1e-6, "pass {k}: {low}..{high}");
    }
    assert_eq!(on, off);
}

/// The same morph over a level that rises 1 in 5 beyond Y8.5: the first three passes (Y up to 34.666 - 27 = 7.67) are
/// level and cut as arcs, the last three (Y from 36.332 cos 10.5 - 27 = 8.72) climb and are cut in their own chords.
/// Arcs beside chords, the passes are still 0.833 mm apart, to within the path error, and nowhere more than asked.
#[test]
fn passes_cut_as_arcs_are_as_far_from_unfitted_ones_as_from_each_other() {
    let m = fixture();
    let bent = sheet(
        "bent",
        &[
            [[0., 0., 6.], [16., 0., 6.], [16., 8.5, 6.], [0., 8.5, 6.]],
            [[0., 8.5, 6.], [16., 8.5, 6.], [16., 16., 7.5], [0., 16., 7.5]],
        ],
    );
    let op = arc_rails(&m, bent);
    let (off, _, _) = run_on_block(&m, op.clone(), 8.);
    let (on, report, _) = run_on_block(&m, ParallelOperation { fit_arcs: true, ..op }, 8.);
    let passes = cut_radii(&on);
    assert_eq!(passes.len(), 7, "{report}");
    for (k, (low, high, arcs)) in passes.iter().enumerate() {
        match k {
            0..=2 => assert!(*arcs, "pass {k} is level"),
            4..=6 => assert!(!arcs, "pass {k} climbs"),
            _ => {}
        }
        let circle = 33. + 0.833 * k as f64;
        assert!(*low > circle - 0.005 && *high < circle + 0.005, "pass {k}: {low}..{high}");
    }
    for w in passes.windows(2) {
        let gap = w[1].1 - w[0].0;
        assert!(gap <= 1., "{gap} mm between passes");
    }
    let cuts = |motions: &[Motion]| motions.iter().filter(|m| m.kind == MoveKind::Cut).count();
    assert!(cuts(&on) < cuts(&off), "{} of {}", cuts(&on), cuts(&off));
}

/// #23: where no arc fits, `fit_arcs` changes nothing at all: the same moves, not only as many. So the path error is
/// spent once, on the chords, as without the option: none of it goes to fitting or merging those chords again.
#[test]
fn where_no_arc_fits_the_moves_are_those_without_the_option() {
    let m = fixture();
    let mut spiral = operation(
        &m,
        FinishPattern::Spiral {
            center_mm: [8., 8.],
            inner_radius_mm: 0.,
            outer_radius_mm: Some(6.),
            outward: false,
            clockwise: true,
        },
    );
    spiral.stepover_mm = 1.;
    let sloped = ParallelOperation { slope_aware_stepover: true, ..spiral.clone() };
    let circle = TracePath {
        start_mm: [12., 8.],
        segments: vec![TraceSegment::Arc { center_mm: [8., 8.], sweep_rad: 2. * PI }],
    };
    let project = operation(&m, FinishPattern::Project { paths: vec![circle] });
    for op in [spiral, sloped, project] {
        let op = ParallelOperation { surface: rising(), ..op };
        let (off, _, _) = run_on_block(&m, op.clone(), 8.);
        let (on, report, _) = run_on_block(&m, ParallelOperation { fit_arcs: true, ..op }, 8.);
        assert_eq!(report["fitted_arcs"].as_u64().unwrap_or(0), 0, "{report}");
        assert_eq!(on, off, "{}", report["strategy"]);
    }
}

/// A flat end mill has no arcs fitted, so its passes have only their own chords, at the whole path error. They were
/// merged as finer ones, by another 13/16 of it: the 0.5 mm chords of a 33 mm radius pass turn by 0.013 rad on average,
/// so two of them have their middle vertex 0.25 x 0.013 = 0.003 mm off one, within the 0.0041 mm that allowed.
#[test]
fn a_flat_end_mill_does_not_spend_the_path_error_twice() {
    let mut m = fixture();
    m.tools[0].cutter.shape = camlib::tool::CutterShape::Flat;
    let op = arc_rails(&m, level());
    let (off, _, _) = run_on_block(&m, op.clone(), 8.);
    let (on, _, _) = run_on_block(&m, ParallelOperation { fit_arcs: true, ..op }, 8.);
    assert_eq!(on, off);
}

/// A spiral clipped to the stock (grown by the cutter's radius) leaves its corners in many passes. They are the passes
/// cut without the option, in place and number, each in the chords that take fewer moves.
#[test]
fn a_clipped_spiral_has_the_same_passes_with_arcs() {
    let m = fixture();
    let mut op = operation(
        &m,
        FinishPattern::Spiral {
            center_mm: [8., 8.],
            inner_radius_mm: 0.,
            outer_radius_mm: None,
            outward: true,
            clockwise: false,
        },
    );
    op.surface = level();
    op.floor_z_mm = 5.9;
    op.stepover_mm = 1.;
    let (off, off_report, _) = run_on_block(&m, op.clone(), 8.);
    let (on, on_report, _) = run_on_block(&m, ParallelOperation { fit_arcs: true, ..op }, 8.);
    assert!(off_report["rows"].as_u64().unwrap() > 10, "{off_report}");
    assert_eq!(on_report["rows"], off_report["rows"]);
    assert!(on_report["fitted_arcs"].as_u64().unwrap() > 10, "{on_report}");
    let passes = |motions: &[Motion]| -> Vec<Vec<Motion>> {
        motions
            .split(|m| m.kind == MoveKind::Rapid)
            .map(|run| run.iter().filter(|m| m.kind == MoveKind::Cut).cloned().collect::<Vec<_>>())
            .filter(|cuts| !cuts.is_empty())
            .collect()
    };
    let (on, off) = (passes(&on), passes(&off));
    assert_eq!(on.len(), off.len());
    for (k, (on, off)) in on.iter().zip(&off).enumerate() {
        assert!(on.len() <= off.len(), "pass {k}: {} of {}", on.len(), off.len());
        // The clipped ends are on the edge, where the curve or its chord crosses it. The two are at most 0.005 mm
        // apart, and no pass here meets the edge at less than 1 in 20 (3 degrees): within 0.1 mm along it.
        let (a, b) = (on[0].curve.start(), off[0].curve.start());
        let shift = (a[0] - b[0]).hypot(a[1] - b[1]);
        assert!(shift < 0.1, "pass {k} starts {shift} mm away");
        for p in on.iter().flat_map(|m| [m.curve.start(), m.curve.end()]) {
            assert!((0..2).all(|i| p[i] > -2.005 && p[i] < 18.005), "pass {k}: {p:?}");
        }
    }
}
