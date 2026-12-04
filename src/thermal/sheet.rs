//! Whether a pierce point or a lead lies on the sheet (#485).
//!
//! The sheet is the setup's stock box, as it is for edge starts. A pierce
//! needs the plate under the torch: Hypertherm, *Thick metal cutting
//! techniques*, white paper 807850 r2, p. 8 ("Stationary piercing"):
//! "Position the torch over the pierce location and command the torch lifter
//! to perform the initial height routine", then "The arc will extend from the
//! torch and transfer to the surface of the plate". Beyond the sheet's edge
//! the height sensing finds no plate at the sheet's level and the arc has
//! nothing to transfer to. The one start that is not over the plate is the
//! edge start of the same paper (p. 2, "Edge start": "Place the torch
//! center-line about 0.25 inches (6 mm) from the workpiece edge"), which is
//! not a pierce and is `edge_starts` here.
//!
//! So a pierce point and every lead must lie on the sheet with their kerf:
//! half a kerf from each edge. Nests keep that room and more (the kerf, the
//! leads' reach and the edge margin: `nesting.rs`); parts placed by hand are
//! held to it here. The loop's start is chosen among the places whose leads
//! are on the sheet, and a loop with none is refused before any move.
use crate::{motion::Curve, stock::StockSpec};
use std::f64::consts::{FRAC_PI_2, TAU};

type P2 = [f64; 2];

pub(crate) struct Sheet {
    min: P2,
    max: P2,
    /// Half the kerf: how far a centre line stays inside every edge.
    half_kerf: f64,
    /// What a kerf's rim may stand past an edge and still be on it: the
    /// operation's geometric tolerance (the rim of a lead a nest put exactly
    /// at the edge is on it within rounding).
    slack: f64,
}

/// Where a kerf leaves the sheet: the centre-line point furthest out, the
/// edge it crosses and how far its rim stands past it.
#[derive(Debug, PartialEq)]
pub(crate) struct Off {
    pub at: P2,
    pub axis: char,
    pub edge_mm: f64,
    pub by_mm: f64,
}

impl Sheet {
    pub(crate) fn new(spec: &StockSpec, kerf: f64, slack: f64) -> Self {
        Self {
            min: [spec.min_mm[0], spec.min_mm[1]],
            max: [spec.max_mm[0], spec.max_mm[1]],
            half_kerf: kerf / 2.,
            slack,
        }
    }

    /// How far the kerf round `p` stands past the edge of the sheet it is
    /// furthest out over (negative: inside every edge), and that edge.
    fn past(&self, p: P2) -> (f64, char, f64) {
        // A point that is not a number is not on the sheet.
        if !(p[0].is_finite() && p[1].is_finite()) {
            return (f64::INFINITY, 'X', self.min[0]);
        }
        let mut worst = (f64::NEG_INFINITY, 'X', 0.);
        for (k, axis) in ['X', 'Y'].into_iter().enumerate() {
            for (by, edge) in [
                (self.min[k] - (p[k] - self.half_kerf), self.min[k]),
                (p[k] + self.half_kerf - self.max[k], self.max[k]),
            ] {
                if by > worst.0 {
                    worst = (by, axis, edge);
                }
            }
        }
        worst
    }

    /// The kerf round the point `p` (a pierce) is on the sheet.
    pub(crate) fn point(&self, p: P2) -> Result<(), Off> {
        self.points([p])
    }

    /// The kerf along a line or an arc of the XY plane is on the sheet. The
    /// sheet is a box, so a line is on it when both its ends are, and an arc
    /// when its ends and the points where it runs parallel to an edge are.
    pub(crate) fn curve(&self, curve: &Curve) -> Result<(), Off> {
        let xy = |p: [f64; 3]| [p[0], p[1]];
        match *curve {
            Curve::Line { start, end } => self.points([xy(start), xy(end)]),
            Curve::Arc {
                start,
                end,
                center,
                sweep_rad,
                ..
            }
            | Curve::Helix {
                start,
                end,
                center,
                sweep_rad,
                ..
            } => {
                let radius = (start[0] - center[0]).hypot(start[1] - center[1]);
                let from = (start[1] - center[1]).atan2(start[0] - center[0]);
                let mut points = vec![xy(start), xy(end)];
                for quarter in 0..4 {
                    let angle = quarter as f64 * FRAC_PI_2;
                    // The angle from the arc's start to this one, along the
                    // arc's direction.
                    let along = if sweep_rad >= 0. {
                        (angle - from).rem_euclid(TAU)
                    } else {
                        (from - angle).rem_euclid(TAU)
                    };
                    if along <= sweep_rad.abs() {
                        let unit = [[1., 0.], [0., 1.], [-1., 0.], [0., -1.]][quarter];
                        points.push([center[0] + radius * unit[0], center[1] + radius * unit[1]]);
                    }
                }
                self.points(points)
            }
        }
    }

    fn points(&self, points: impl IntoIterator<Item = P2>) -> Result<(), Off> {
        let mut worst: Option<Off> = None;
        for p in points {
            let (by, axis, edge) = self.past(p);
            if by > self.slack && worst.as_ref().is_none_or(|w| by > w.by_mm) {
                worst = Some(Off {
                    at: p,
                    axis,
                    edge_mm: edge,
                    by_mm: by,
                });
            }
        }
        worst.map_or(Ok(()), Err)
    }
}

impl Off {
    /// The refusal of `what` ("pierce point", "lead-in", "lead-out"), in
    /// words: where, which edge, by how much, and what to change.
    pub(crate) fn refusal(&self, what: &str) -> String {
        self.refusal_with(
            what,
            "move the loop's start to where the leads are on the sheet (lead_placement), shorten the lead or use a larger sheet",
        )
    }

    /// The same, with what to change.
    pub(crate) fn refusal_with(&self, what: &str, change: &str) -> String {
        format!(
            "the {what} at ({:.3}, {:.3}) is off the sheet: its kerf reaches {:.3} mm past the sheet's edge {} = {:.3} (the sheet is the setup's stock); {change}",
            self.at[0], self.at[1], self.by_mm, self.axis, self.edge_mm
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::Plane;

    fn sheet() -> Sheet {
        Sheet {
            min: [0., 0.],
            max: [100., 80.],
            half_kerf: 0.5,
            slack: 1e-5,
        }
    }
    fn arc(center: P2, radius: f64, from_deg: f64, sweep_deg: f64) -> Curve {
        let at = |deg: f64| {
            let a = deg.to_radians();
            [
                center[0] + radius * a.cos(),
                center[1] + radius * a.sin(),
                0.,
            ]
        };
        Curve::Arc {
            start: at(from_deg),
            end: at(from_deg + sweep_deg),
            center: [center[0], center[1], 0.],
            plane: Plane::Xy,
            sweep_rad: sweep_deg.to_radians(),
        }
    }

    #[test]
    fn a_kerf_is_on_the_sheet_up_to_its_rim() {
        let s = sheet();
        // Half a kerf from an edge: the rim on the edge.
        assert!(s.point([0.5, 40.]).is_ok() && s.point([99.5, 79.5]).is_ok());
        let off = s.point([0.25, 40.]).unwrap_err();
        assert_eq!((off.axis, off.edge_mm), ('X', 0.));
        assert!((off.by_mm - 0.25).abs() < 1e-12);
        let off = s.point([50., 81.]).unwrap_err();
        assert_eq!((off.axis, off.edge_mm), ('Y', 80.));
        assert!((off.by_mm - 1.5).abs() < 1e-12);
        assert!(s.point([f64::NAN, 1.]).is_err());
        // A line by its ends; the end furthest out is the one named.
        let line = |a: P2, b: P2| Curve::Line {
            start: [a[0], a[1], 0.],
            end: [b[0], b[1], 0.],
        };
        assert!(s.curve(&line([1., 1.], [99., 79.])).is_ok());
        let off = s.curve(&line([-1., 10.], [50., -3.])).unwrap_err();
        assert_eq!((off.at, off.axis), ([50., -3.], 'Y'));
        assert!(off.refusal("lead-in").contains(
            "the lead-in at (50.000, -3.000) is off the sheet: its kerf reaches 3.500 mm past the sheet's edge Y = 0.000"
        ));
    }

    #[test]
    fn an_arc_is_measured_where_it_runs_along_an_edge() {
        let s = sheet();
        // Both ends inside, the middle of the arc bulging past the lower
        // edge: from 225 to 315 degrees about (50, 5), radius 6.
        let off = s.curve(&arc([50., 5.], 6., 225., 90.)).unwrap_err();
        assert_eq!((off.axis, off.edge_mm), ('Y', 0.));
        assert!((off.at[0] - 50.).abs() < 1e-12 && (off.at[1] + 1.).abs() < 1e-12);
        assert!((off.by_mm - 1.5).abs() < 1e-12);
        // The same arc the other way round, and the part of the circle that
        // stays inside.
        assert!(s.curve(&arc([50., 5.], 6., 315., -90.)).is_err());
        assert!(s.curve(&arc([50., 5.], 4., 225., 90.)).is_ok());
        assert!(s.curve(&arc([50., 5.], 6., 0., 180.)).is_ok());
        // Clockwise through the top, against the upper edge.
        let off = s.curve(&arc([50., 75.], 6., 135., -90.)).unwrap_err();
        assert_eq!((off.axis, off.edge_mm), ('Y', 80.));
    }
}
