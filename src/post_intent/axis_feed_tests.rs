//! #518: a move that feeds one machine axis faster than the machine's limit
//! for it is refused in an operator's words: the operation, the kind of
//! move, the axis's feed and its limit in mm/min, and which feed to lower
//! and below what. The number said is checked against the check itself: at
//! it the move passes, 0.1 mm/min over it is refused.
use super::normal_limit_tests::initialize;
use super::*;
use crate::motion::{Curve, Motion, MoveKind, SpindleDirection};

/// A machine whose Z axis is slower than X and Y (synthetic values).
fn slow_z() -> (IntentChecker, Vec<Event>) {
    let manifest: crate::stream::StreamManifest = serde_json::from_str(include_str!(
        "../../fixtures/operations/adaptive-pocket.json"
    ))
    .unwrap();
    let initial = [2., 0., 5.];
    let header = Program {
        version: 1,
        id: "axis-feed".into(),
        revision: "1".into(),
        units: "mm".into(),
        tolerance_mm: 1e-6,
        frame: WorkFrame::identity(),
        tools: manifest.tools,
        initial_position_mm: initial,
        events: vec![],
    };
    let settings: Settings = serde_json::from_value(serde_json::json!({
        "capabilities":{"id":"plain_machine","planes":["xy","xz","yz"],"arcs":true,"helices":true,"max_sweep_rad":100.,"max_feed_mm_min":10000.,"max_spindle_rpm":30000.,"max_tool_number":99999,"max_length_register":99999,"max_work_offset":9,"tool_changes":true,"flood":true,"mist":true},
        "tolerance_mm":0.01,"feed_tolerance_mm_min":0.1,"work_to_machine":WorkFrame::identity(),"tip_travel_mm":null,
        "definition":{"plain":"machine"},"run_id":"axis-feed","decoded_initial_position_mm":initial,
        "max_axis_feed_mm_min":[5000., 5000., 2286.]
    }))
    .unwrap();
    let (mut checker, _) = IntentChecker::begin(&header, settings, &["BEGIN".into()]).unwrap();
    let init = vec![
        Event::WorkOffset { number: 1 },
        Event::ToolChange {
            tool: "t1".into(),
            number: 1,
            length_register: 1,
            position_after_mm: initial,
        },
        Event::Spindle {
            rpm: 1000.,
            direction: SpindleDirection::Cw,
        },
    ];
    initialize(&mut checker, &init, false);
    (checker, init)
}

fn moving(kind: MoveKind, end: Vec3, feed: f64) -> Event {
    Event::Motion {
        motion: Motion {
            id: 3,
            operation: "face".into(),
            tool: "t1".into(),
            kind,
            curve: Curve::Line {
                start: [2., 0., 5.],
                end,
            },
            feed_mm_min: Some(feed),
        },
    }
}

fn post(checker: &mut IntentChecker, source: &Event, decoded: &Event) -> Result<Output, String> {
    let Event::Motion { motion } = decoded else {
        unreachable!()
    };
    let [x, y, z] = motion.curve.end();
    let f = motion.feed_mm_min.unwrap();
    checker.consume(
        std::slice::from_ref(source),
        &[vec![decoded.clone()]],
        &[vec![format!("G1 X{x} Y{y} Z{z} F{f}")]],
        &|| false,
    )
}

#[test]
fn a_plunge_over_the_z_axis_limit_says_the_operation_the_feeds_and_what_to_lower() {
    let (mut checker, _) = slow_z();
    let plunge = moving(MoveKind::Plunge, [2., 0., 0.], 2600.);
    let e = post(&mut checker, &plunge, &plunge).err().unwrap();
    assert_eq!(
        e,
        "face: a plunge or ramp (move 3) feeds Z at 2600 mm/min, faster than the machine's Z axis allows (at most 2286 mm/min, Machine.max_axis_feed_mm_min): lower its plunge or ramp feed (plunge_mm_min, or the entry's own feed) below 2286 mm/min"
    );
    for word in ["source motion", "nominal", "Exceeded", "no batch committed"] {
        assert!(!e.contains(word), "{e}");
    }
    // The number said is right: a plunge at it passes.
    let (mut checker, _) = slow_z();
    let plunge = moving(MoveKind::Plunge, [2., 0., 0.], 2285.9);
    post(&mut checker, &plunge, &plunge).unwrap();
}

#[test]
fn a_steep_ramp_names_the_programmed_feed_that_keeps_z_within_its_limit() {
    // Z falls 5 over a length of sqrt(26): Z feeds at 2600 x 5 / sqrt(26).
    let end = [3., 0., 0.];
    let z = 2600. * 5. / 26f64.sqrt();
    let below = 2600. * 2286. / z;
    let (mut checker, _) = slow_z();
    let ramp = moving(MoveKind::Plunge, end, 2600.);
    let e = post(&mut checker, &ramp, &ramp).err().unwrap();
    let said = format!("{}", (below * 10.).floor() / 10.);
    assert!(
        e.contains(&format!(
            "feeds Z at {} mm/min",
            (z * 1000.).round() / 1000.
        )),
        "{e}"
    );
    assert!(e.ends_with(&format!("below {said} mm/min")), "{e}");
    // At the feed said the ramp passes; 0.1 mm/min more is refused.
    let at: f64 = said.parse().unwrap();
    let (mut checker, _) = slow_z();
    let ramp = moving(MoveKind::Plunge, end, at);
    post(&mut checker, &ramp, &ramp).unwrap();
    let (mut checker, _) = slow_z();
    let ramp = moving(MoveKind::Plunge, end, at + 0.1);
    assert!(post(&mut checker, &ramp, &ramp).is_err());
}

#[test]
fn each_kind_of_move_names_the_feed_that_set_it() {
    for (kind, what, setting) in [
        (MoveKind::Cut, "a cutting move", "its cutting feed"),
        (
            MoveKind::Lead,
            "a lead-in or lead-out",
            "the feed its leads run at",
        ),
        (MoveKind::Retract, "a retract", "the feed it retracts at"),
    ] {
        let (mut checker, _) = slow_z();
        let end = if kind == MoveKind::Retract {
            [2., 0., 10.]
        } else {
            [2., 0., 0.]
        };
        let event = moving(kind, end, 3000.);
        let e = post(&mut checker, &event, &event).err().unwrap();
        assert!(
            e.starts_with(&format!("face: {what} (move 3) feeds Z at 3000 mm/min")),
            "{e}"
        );
        assert!(
            e.contains(&format!("lower {setting} below 2286 mm/min")),
            "{e}"
        );
    }
}

#[test]
fn a_posted_move_faster_than_planned_says_it_is_the_written_words() {
    let (mut checker, _) = slow_z();
    let planned = moving(MoveKind::Plunge, [2., 0., 0.], 2285.95);
    let written = moving(MoveKind::Plunge, [2., 0., 0.], 2286.04);
    let e = post(&mut checker, &planned, &written).err().unwrap();
    assert!(
        e.starts_with("face: as the post wrote it, a plunge or ramp (move 3) feeds Z at 2286.04 mm/min, faster than the machine's Z axis allows (at most 2286 mm/min"),
        "{e}"
    );
    assert!(e.contains("rounded to the output's decimals"), "{e}");
    assert!(e.ends_with("or write more decimals"), "{e}");
}

#[test]
fn a_feed_on_the_limit_is_refused_as_too_close_to_show_within() {
    let (mut checker, _) = slow_z();
    let plunge = moving(MoveKind::Plunge, [2., 0., 0.], 2286.);
    let e = post(&mut checker, &plunge, &plunge).err().unwrap();
    assert!(
        e.contains("on the limit of the machine's Z axis (2286 mm/min, Machine.max_axis_feed_mm_min), too close to show it within"),
        "{e}"
    );
    assert!(e.ends_with("below 2286 mm/min"), "{e}");
}
