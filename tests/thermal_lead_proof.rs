//! Issue #451: the kerf clearance proof of a thermal cut over a full sheet of
//! nested plate parts. A kerf path runs half a kerf and half the boundary
//! tolerance (0.005 mm) from its part along its whole length, and a lead
//! ends tangent to it. Bisected with the midpoint's clearance alone, such a
//! path needs pieces shorter than twice that margin all along, each
//! charged every boundary segment of the part, so a long edge of a part
//! with many holes ran out of the proof's work budget and the cut was
//! refused undecided. The proof now bounds a whole piece's distance to each
//! boundary segment, and decides it.
use camlib::{
    motion::{Curve, Motion, MoveKind, Plane},
    planar::{Boundary, Component, PlanarRegion},
    stock::StockSpec,
    thermal::{ThermalCutOperation, ThermalCutPlan},
    tool::{Cutter, CutterShape, HolderSection, ToolAssembly},
    verification::{ComponentScenes, Options, Status},
};
use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::atomic::AtomicBool;

const KERF: f64 = 1.8;
const INCH: f64 = 25.4;
/// A 4 x 8 ft sheet of 3 mm plate.
const SHEET: [f64; 2] = [4. * 12. * INCH, 8. * 12. * INCH];
const THICKNESS: f64 = 3.;
/// The kerf path's offset from its part: half the kerf and half the default
/// boundary tolerance.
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
/// A slot `w` wide from `a` to `b`, round ends.
fn slot(a: [f64; 2], b: [f64; 2], w: f64) -> Boundary {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let n = dx.hypot(dy);
    let (nx, ny) = (-dy / n * w / 2., dx / n * w / 2.);
    Boundary {
        vertices: vec![
            [a[0] - nx, a[1] - ny, 0.],
            [b[0] - nx, b[1] - ny, 1.],
            [b[0] + nx, b[1] + ny, 0.],
            [a[0] + nx, a[1] + ny, 1.],
        ],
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

fn spec() -> StockSpec {
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0., 0., 0.],
        max_mm: [SHEET[0], SHEET[1], THICKNESS],
        cell_size_mm: 1.,
        max_cells: 1 << 23,
    }
}

/// One plate part at `(x0, y0)`, `w` x `h`: columns of small holes 3 mm
/// from its long edges and 2 to 3 mm apart, and rows of slots 3 mm from its
/// short edges and from each other.
fn plate(x0: f64, y0: f64, w: f64, h: f64) -> Component {
    let mut holes = vec![];
    for k in 0..((h - 20.) / 11.) as usize {
        let y = y0 + 10. + 11. * k as f64;
        holes.push(circle([x0 + 3. + 4., y], 4.));
        holes.push(circle([x0 + w - 3. - 4.5, y], 4.5));
    }
    for k in 0..((w - 50.) / 40.) as usize {
        let x = x0 + 20. + 40. * k as f64;
        holes.push(slot([x, y0 + 9.], [x + 22., y0 + 9.], 12.));
        holes.push(slot([x, y0 + 25.], [x + 22., y0 + 25.], 14.));
        holes.push(slot([x + 8., y0 + h - 11.], [x + 8., y0 + h - 31.], 16.));
    }
    Component {
        outer: rect(x0, y0, x0 + w, y0 + h),
        holes,
    }
}

/// 23 plate parts nested an inch apart on the sheet.
fn sheet() -> PlanarRegion {
    let (cols, rows) = (4, 6);
    let w = (SHEET[0] - (cols + 1) as f64 * INCH) / cols as f64;
    let h = (SHEET[1] - (rows + 1) as f64 * INCH) / rows as f64;
    region(
        (0..rows)
            .flat_map(|j| (0..cols).map(move |i| (i, j)))
            .take(23)
            .map(|(i, j)| plate(INCH + i as f64 * (w + INCH), INCH + j as f64 * (h + INCH), w, h))
            .collect(),
    )
}

fn operation(parts: PlanarRegion, extra: serde_json::Value) -> ThermalCutOperation {
    let mut value = serde_json::json!({
        "id": "plasma", "tool": "torch", "parts": parts, "feed_mm_min": 2500.,
        "cut_height_mm": 1.5, "pierce_delay_s": 0.,
        "lead_in": {"length_mm": 3., "radius_mm": 3.},
        "lead_out": {"length_mm": 3.04, "radius_mm": 3.04},
        "compensation": "control",
        "tolerance_mm": 1e-5, "work_offset": 1, "tool_number": 1, "length_register": 1
    });
    for (k, v) in extra.as_object().unwrap() {
        value[k] = v.clone();
    }
    serde_json::from_value(value).unwrap()
}

fn prepare(op: ThermalCutOperation) -> Result<ThermalCutPlan, String> {
    ThermalCutPlan::prepare(op, &torch(), &spec(), [0., 0., 10.], 1, &AtomicBool::new(false))
}

#[test]
fn a_full_sheet_of_plate_parts_is_decided() {
    // Before #451: "Work budget exhausted; interval remains unchecked" on
    // the kerf path along a plate's long edge, which needed about 65,000
    // bisected pieces of 192 boundary tests each (10 million allowed).
    // Now every loop is cut, each lead and kerf proven clear.
    let parts = sheet();
    let plan = prepare(operation(parts.clone(), serde_json::json!({}))).unwrap();
    let loops: usize = parts.components.iter().map(|c| 1 + c.holes.len()).sum();
    assert_eq!(plan.report().loops, loops);
    assert_eq!(plan.report().order.len(), loops);
}

/// The kerf probe: a cylinder the kerf wide through the plate.
fn probe() -> ToolAssembly {
    ToolAssembly {
        id: "kerf-probe".into(),
        cutter: Cutter {
            id: "kerf-probe".into(),
            name: String::new(),
            shape: CutterShape::Flat,
            diameter_mm: KERF,
            cutting_length_mm: THICKNESS + 1.,
            overall_length_mm: THICKNESS + 5.,
            shank_diameter_mm: KERF,
            flutes: 1,
            center_cutting: true,
            material: String::new(),
            neck: None,
        },
        stickout_mm: THICKNESS + 2.,
        gauge_length_mm: THICKNESS + 4.,
        holders: vec![HolderSection {
            z_min_mm: THICKNESS + 2.,
            z_max_mm: THICKNESS + 4.,
            radius_min_mm: KERF / 2.,
            radius_max_mm: KERF / 2.,
        }],
    }
}

fn polygon_circle(c: [f64; 2], r: f64, n: usize) -> Boundary {
    Boundary {
        vertices: (0..n)
            .map(|k| {
                let a = TAU * k as f64 / n as f64;
                [c[0] + r * a.cos(), c[1] + r * a.sin(), 0.]
            })
            .collect(),
    }
}

/// The centres of the round holes of the many-segment plate.
const NEAR: [f64; 2] = [30., 100.];
const TOUCH: [f64; 2] = [30., 200.];

/// A circle as four quarter arcs (as a drawing may give it).
fn quarters(c: [f64; 2], r: f64) -> Boundary {
    let bulge = (FRAC_PI_2 / 4.).tan();
    Boundary {
        vertices: vec![
            [c[0] + r, c[1], bulge],
            [c[0], c[1] + r, bulge],
            [c[0] - r, c[1], bulge],
            [c[0], c[1] - r, bulge],
        ],
    }
}

fn motion(curve: Curve) -> Motion {
    Motion {
        id: 1,
        operation: "plasma".into(),
        tool: "kerf-probe".into(),
        curve,
        kind: MoveKind::Cut,
        feed_mm_min: Some(2500.),
    }
}

/// A quarter-turn lead of radius 3 from the scrap below, ending tangent to
/// the straight kerf path `gap` below the plate's bottom edge (y = 0) at
/// x = 150.
fn lead(gap: f64) -> Curve {
    let c = [150., -gap - 3., 0.];
    Curve::Arc {
        start: [147., c[1], 0.],
        end: [150., -gap, 0.],
        center: c,
        plane: Plane::Xy,
        sweep_rad: -FRAC_PI_2,
    }
}

#[test]
fn a_lead_tangent_into_its_kerf_beside_a_part_with_many_segments_is_decided() {
    // A plate whose hundred holes come as 400-sided polygons (as from a
    // drawing with arcs written as lines): 40,008 boundary segments, so a
    // bisection of 10 million boundary tests had 250 pieces. A lead near a
    // hole's wall and the kerf path along the edge each needed far more (a
    // lead tangent into its kerf about 75).
    let mut holes: Vec<Boundary> = (0..100)
        .map(|k| polygon_circle([60. + 20. * (k % 10) as f64, 60. + 20. * (k / 10) as f64], 4., 400))
        .collect();
    // Two round holes (each four arcs) a lead of radius 3 runs round
    // inside, concentric:
    // 0.4 microns clear of the kerf's edge, and 1 nanometre clear.
    holes.push(quarters(NEAR, 3. + KERF / 2. + 4e-4));
    holes.push(quarters(TOUCH, 3. + KERF / 2. + 1e-6));
    let parts = region(vec![Component {
        outer: rect(0., 0., 300., 300.),
        holes,
    }]);
    let options = Options {
        tolerance_mm: 1e-5,
        spatial_resolution_mm: 0.01 / 16.,
        ..Default::default()
    };
    let scenes = ComponentScenes::new("thermal-parts", "plasma", "parts", &parts, [0., THICKNESS], options).unwrap();
    let tool = probe().prepare().unwrap();
    let cancel = AtomicBool::new(false);
    let status = |curve: Curve| {
        let check = scenes.verify_motion(&tool, &motion(curve), &cancel).unwrap();
        (check.unclear.as_ref().map_or(Status::Clear, |r| r.status), check)
    };
    // A lead running 0.4 microns from the hole's wall along its whole
    // quarter turn: bisected to that clearance, about 16,000 pieces (the
    // reported "Work budget exhausted" on a lead); now clear at once. One
    // nanometre from it is within the proof's guards: never clear.
    let round = |c: [f64; 2]| Curve::Arc {
        start: [c[0] + 3., c[1], 0.],
        end: [c[0], c[1] + 3., 0.],
        center: [c[0], c[1], 0.],
        plane: Plane::Xy,
        sweep_rad: FRAC_PI_2,
    };
    let (s, check) = status(round(NEAR));
    assert_eq!(s, Status::Clear, "{:?}", check.unclear.map(|r| r.findings));
    assert!(check.nodes <= 8, "{} nodes", check.nodes);
    let (s, _) = status(round(TOUCH));
    assert_ne!(s, Status::Clear);
    // The lead and the kerf path on along the edge: clear, at once.
    let edge = Curve::Line {
        start: [150., -OFFSET, 0.],
        end: [300., -OFFSET, 0.],
    };
    for curve in [lead(OFFSET), edge] {
        let (s, check) = status(curve.clone());
        assert_eq!(s, Status::Clear, "{curve:?}: {:?}", check.unclear.map(|r| r.findings));
        assert!(check.nodes <= 8, "{curve:?}: {} nodes", check.nodes);
    }
    // Never clear when the kerf reaches the plate: a lead 0.01 mm into it
    // is a gouge with a witness, and one touching its edge undecided.
    let (s, check) = status(lead(KERF / 2. - 0.01));
    assert_eq!(s, Status::Violation);
    assert!(check.unclear.unwrap().findings[0].witness.is_some());
    let (s, _) = status(lead(KERF / 2.));
    assert_ne!(s, Status::Clear);
    // A straight kerf touching the edge, and one through a hole's wall.
    let (s, _) = status(Curve::Line {
        start: [150., -KERF / 2., 0.],
        end: [300., -KERF / 2., 0.],
    });
    assert_ne!(s, Status::Clear);
    let (s, _) = status(Curve::Line {
        start: [50., 50., 0.],
        end: [70., 70., 0.],
    });
    assert_eq!(s, Status::Violation);
}

#[test]
fn a_kerf_the_proof_cannot_clear_is_refused_in_words() {
    // A plate part in the hole of a frame part, an inch all round; leads
    // longer than that reach the other part from every start.
    let parts = region(vec![
        Component {
            outer: rect(30., 30., 230., 230.),
            holes: vec![rect(70., 70., 190., 190.)],
        },
        Component {
            outer: rect(70. + INCH, 70. + INCH, 190. - INCH, 190. - INCH),
            holes: vec![],
        },
    ]);
    let err = prepare(operation(
        parts,
        serde_json::json!({"lead_in": {"length_mm": 30., "radius_mm": 3.}, "lead_out": {"length_mm": 30., "radius_mm": 3.}}),
    ))
    .err()
    .unwrap();
    // The operation, the loop, the move and the part it meets, where, and
    // what to change; no Rust Debug of the finding.
    assert!(err.starts_with("thermal cut plasma: part "), "{err}");
    assert!(err.contains(" outline: the ") || err.contains(" hole 0: the "), "{err}");
    assert!(err.contains(" is not proven clear of part "), "{err}");
    assert!(err.contains("cuts into it near ("), "{err}");
    assert!(err.contains("; move the loop's start (lead_placement)"), "{err}");
    for debug in ["Finding", "Some(", "Uncertain", "Violation", "fraction_interval"] {
        assert!(!err.contains(debug), "{err}");
    }
}
